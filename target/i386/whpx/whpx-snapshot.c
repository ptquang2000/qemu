/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * WHPX save/restore of the state that only the hypervisor holds
 *
 * whpx_get_registers() copies the architectural registers into CPUX86State.
 * The Hyper-V enlightenments, the interruptibility and activity state, the
 * MTRRs and the partition clock have no home there, or lose detail on the way.
 * They are carried here as raw hypervisor values.
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/memalign.h"
#include "cpu.h"
#include "migration/vmstate.h"
#include "system/runstate.h"
#include "system/whpx.h"
#include "system/whpx-internal.h"
#include "system/whpx-common.h"
#include "whpx-i386.h"

/* Partition-wide registers: the hypervisor takes them through any vCPU. */
static const WHV_REGISTER_NAME partition_regs[] = {
    /* The guest OS ID must be set before the hypercall page is accepted. */
    WHvRegisterGuestOsId,
    WHvX64RegisterHypercall,
    WHvRegisterReferenceTsc,
};

/* The SynIC must be configured before its pages and timers are written. */
static const WHV_REGISTER_NAME synic_regs[] = {
    WHvRegisterVpAssistPage,
    WHvRegisterScontrol,
    WHvRegisterSiefp,
    WHvRegisterSimp,
    WHvRegisterSint0,  WHvRegisterSint1,  WHvRegisterSint2,  WHvRegisterSint3,
    WHvRegisterSint4,  WHvRegisterSint5,  WHvRegisterSint6,  WHvRegisterSint7,
    WHvRegisterSint8,  WHvRegisterSint9,  WHvRegisterSint10, WHvRegisterSint11,
    WHvRegisterSint12, WHvRegisterSint13, WHvRegisterSint14, WHvRegisterSint15,
};

static const WHV_REGISTER_NAME vcpu_regs[] = {
    /*
     * The task priority. WHvVirtualProcessorStateTypeInterruptControllerState2
     * does not have it, so the APIC state does not bring it back. Without it,
     * a guest that masks interrupts at the time of the save gets them.
     */
    WHvX64RegisterCr8,
    WHvX64RegisterTscAux,
    WHvX64RegisterSpecCtrl,
    WHvX64RegisterDr0,
    WHvX64RegisterDr1,
    WHvX64RegisterDr2,
    WHvX64RegisterDr3,
    WHvX64RegisterDr6,
    WHvX64RegisterDr7,
    WHvX64RegisterMsrMtrrDefType,
    WHvX64RegisterMsrMtrrPhysBase0, WHvX64RegisterMsrMtrrPhysMask0,
    WHvX64RegisterMsrMtrrPhysBase1, WHvX64RegisterMsrMtrrPhysMask1,
    WHvX64RegisterMsrMtrrPhysBase2, WHvX64RegisterMsrMtrrPhysMask2,
    WHvX64RegisterMsrMtrrPhysBase3, WHvX64RegisterMsrMtrrPhysMask3,
    WHvX64RegisterMsrMtrrPhysBase4, WHvX64RegisterMsrMtrrPhysMask4,
    WHvX64RegisterMsrMtrrPhysBase5, WHvX64RegisterMsrMtrrPhysMask5,
    WHvX64RegisterMsrMtrrPhysBase6, WHvX64RegisterMsrMtrrPhysMask6,
    WHvX64RegisterMsrMtrrPhysBase7, WHvX64RegisterMsrMtrrPhysMask7,
    WHvX64RegisterMsrMtrrFix64k00000,
    WHvX64RegisterMsrMtrrFix16k80000,
    WHvX64RegisterMsrMtrrFix16kA0000,
    WHvX64RegisterMsrMtrrFix4kC0000,
    WHvX64RegisterMsrMtrrFix4kC8000,
    WHvX64RegisterMsrMtrrFix4kD0000,
    WHvX64RegisterMsrMtrrFix4kD8000,
    WHvX64RegisterMsrMtrrFix4kE0000,
    WHvX64RegisterMsrMtrrFix4kE8000,
    WHvX64RegisterMsrMtrrFix4kF0000,
    WHvX64RegisterMsrMtrrFix4kF8000,
    /* Needs the TSC and the APIC mode, which are restored earlier. */
    WHvX64RegisterTscDeadline,
    WHvRegisterPendingInterruption,
    WHvRegisterPendingEvent,
    WHvX64RegisterPendingDebugException,
    WHvRegisterInterruptState,
    /*
     * Last. A reset parks each AP in wait-for-SIPI; without this register, a
     * vCPU that ran at the time of the save never runs again.
     */
    WHvRegisterInternalActivityState,
};

typedef struct WhpxRawReg {
    bool present;
    uint64_t low;
    uint64_t high;
} WhpxRawReg;

#define SYNIC_PAGE_SIZE 4096
/* HV_SYNTHETIC_TIMERS_STATE: 4 timers of 40 bytes and 40 reserved bytes */
#define SYNIC_TIMERS_SIZE 200
#define SYNIC_TIMERS 4

typedef struct SynicTimer {
    uint64_t flags;
    uint64_t config;
    uint64_t count;
    uint64_t adjustment;
    uint64_t undelivered_expiration_time;
} SynicTimer;

#define STIMER_ENABLED      (1ULL << 0)
#define STIMER_PERIODIC     (1ULL << 1)
#define STIMER_AUTO_ENABLE  (1ULL << 3)
#define STIMER_SINT(config) (((config) >> 16) & 0xf)
#define SYNIC_MESSAGE_SIZE  256

typedef struct WhpxVcpuSnapshot {
    CPUState *cpu;
    uint64_t tsc;
    WhpxRawReg synic[ARRAY_SIZE(synic_regs)];
    WhpxRawReg regs[ARRAY_SIZE(vcpu_regs)];
    uint8_t message_page[SYNIC_PAGE_SIZE];
    uint8_t event_page[SYNIC_PAGE_SIZE];
    uint8_t timers[SYNIC_TIMERS_SIZE];
} WhpxVcpuSnapshot;

typedef struct WhpxPartitionSnapshot {
    bool hyperv;
    uint64_t reference_time;
    WhpxRawReg regs[ARRAY_SIZE(partition_regs)];
} WhpxPartitionSnapshot;

static WhpxPartitionSnapshot partition_snapshot;
static GPtrArray *vcpu_snapshots;

/* Loaded, and not yet handed to the hypervisor: that waits for the start. */
static bool restore_pending;

static void read_regs(CPUState *cpu, const WHV_REGISTER_NAME *names,
                      WhpxRawReg *regs, size_t count)
{
    for (size_t i = 0; i < count; i++) {
        WHV_REGISTER_VALUE value = {};
        HRESULT hr = whp_dispatch.WHvGetVirtualProcessorRegisters(
            whpx_global.partition, cpu->cpu_index, &names[i], 1, &value);

        /* The host CPU or the partition features can lack a register. */
        regs[i].present = SUCCEEDED(hr);
        regs[i].low = value.Reg128.Low64;
        regs[i].high = value.Reg128.High64;
    }
}

static void write_regs(CPUState *cpu, const WHV_REGISTER_NAME *names,
                       const WhpxRawReg *regs, size_t count)
{
    for (size_t i = 0; i < count; i++) {
        WHV_REGISTER_VALUE value = {};
        HRESULT hr;

        if (!regs[i].present) {
            continue;
        }
        value.Reg128.Low64 = regs[i].low;
        value.Reg128.High64 = regs[i].high;
        hr = whp_dispatch.WHvSetVirtualProcessorRegisters(
            whpx_global.partition, cpu->cpu_index, &names[i], 1, &value);
        if (FAILED(hr)) {
            error_report("WHPX: vCPU %d: failed to restore register %08x "
                         "(%016" PRIx64 "), hr=%08lx",
                         cpu->cpu_index, names[i], regs[i].low, hr);
        }
    }
}

/* The hypervisor wants a page-aligned buffer for each of these states. */
static int read_state(CPUState *cpu, WHV_VIRTUAL_PROCESSOR_STATE_TYPE type,
                      void *data, size_t size)
{
    void *page = qemu_memalign(SYNIC_PAGE_SIZE, SYNIC_PAGE_SIZE);
    UINT32 written = 0;
    HRESULT hr;

    memset(page, 0, SYNIC_PAGE_SIZE);
    hr = whp_dispatch.WHvGetVirtualProcessorState(
        whpx_global.partition, cpu->cpu_index, type, page, size, &written);
    memcpy(data, page, size);
    qemu_vfree(page);
    if (FAILED(hr)) {
        error_report("WHPX: vCPU %d: failed to save state %08x, hr=%08lx",
                     cpu->cpu_index, type, hr);
        return -EIO;
    }
    return 0;
}

static void write_state(CPUState *cpu, WHV_VIRTUAL_PROCESSOR_STATE_TYPE type,
                        const void *data, size_t size)
{
    void *page = qemu_memalign(SYNIC_PAGE_SIZE, SYNIC_PAGE_SIZE);
    HRESULT hr;

    memcpy(page, data, size);
    hr = whp_dispatch.WHvSetVirtualProcessorState(
        whpx_global.partition, cpu->cpu_index, type, page, size);
    qemu_vfree(page);
    if (FAILED(hr)) {
        error_report("WHPX: vCPU %d: failed to restore state %08x, hr=%08lx",
                     cpu->cpu_index, type, hr);
    }
}

static bool has_synic(void)
{
    return whpx_global.hyperv_enlightenments_enabled &&
           whpx_irqchip_in_kernel();
}

static void suspend_partition_time(void)
{
    HRESULT hr = whp_dispatch.WHvSuspendPartitionTime(whpx_global.partition);

    if (FAILED(hr)) {
        error_report("WHPX: Failed to suspend partition time, hr=%08lx", hr);
    }
}

static int vcpu_pre_save(void *opaque)
{
    WhpxVcpuSnapshot *s = opaque;
    WHV_REGISTER_VALUE tsc = {};

    if (restore_pending) {
        /* Never ran since the load: the loaded values are the state. */
        return 0;
    }

    whpx_get_reg(s->cpu, WHvX64RegisterTsc, &tsc);
    s->tsc = tsc.Reg64;
    read_regs(s->cpu, vcpu_regs, s->regs, ARRAY_SIZE(vcpu_regs));
    if (!has_synic()) {
        return 0;
    }
    read_regs(s->cpu, synic_regs, s->synic, ARRAY_SIZE(synic_regs));
    if (read_state(s->cpu, WHvVirtualProcessorStateTypeSynicMessagePage,
                   s->message_page, sizeof(s->message_page)) ||
        read_state(s->cpu, WHvVirtualProcessorStateTypeSynicEventFlagPage,
                   s->event_page, sizeof(s->event_page)) ||
        read_state(s->cpu, WHvVirtualProcessorStateTypeSynicTimerState,
                   s->timers, sizeof(s->timers))) {
        return -EIO;
    }
    return 0;
}

static int partition_pre_save(void *opaque)
{
    WhpxPartitionSnapshot *s = opaque;
    UINT32 written;
    HRESULT hr;

    if (restore_pending) {
        return 0;
    }

    s->hyperv = whpx_global.hyperv_enlightenments_enabled;
    if (!s->hyperv) {
        return 0;
    }
    read_regs(first_cpu, partition_regs, s->regs, ARRAY_SIZE(partition_regs));
    hr = whp_dispatch.WHvGetPartitionProperty(
        whpx_global.partition, WHvPartitionPropertyCodeReferenceTime,
        &s->reference_time, sizeof(s->reference_time), &written);
    if (FAILED(hr)) {
        error_report("WHPX: Failed to save the reference time, hr=%08lx", hr);
        return -EIO;
    }
    return 0;
}

static int partition_post_load(void *opaque, int version_id)
{
    WhpxPartitionSnapshot *s = opaque;

    if (s->hyperv != whpx_global.hyperv_enlightenments_enabled) {
        error_report("WHPX: the snapshot was made with hyperv=%s",
                     s->hyperv ? "on" : "off");
        return -EINVAL;
    }
    restore_pending = true;
    return 0;
}

/*
 * The vCPUs stop before the partition time does. A one-shot timer that expires
 * in between is disabled already, but its message waits in the hypervisor,
 * where no API shows it. Arm such a timer again: it expires at once. If the
 * guest did get the message, it sees one more timer interrupt.
 */
static void rearm_expired_timers(WhpxVcpuSnapshot *s, uint64_t now)
{
    for (int i = 0; i < SYNIC_TIMERS; i++) {
        SynicTimer t;
        uint32_t message_type;

        memcpy(&t, s->timers + i * sizeof(t), sizeof(t));
        memcpy(&message_type,
               s->message_page + STIMER_SINT(t.config) * SYNIC_MESSAGE_SIZE,
               sizeof(message_type));
        if ((t.config & (STIMER_ENABLED | STIMER_PERIODIC)) ||
            !(t.config & STIMER_AUTO_ENABLE) ||
            !t.count || t.count > now || message_type) {
            continue;
        }
        t.config |= STIMER_ENABLED;
        memcpy(s->timers + i * sizeof(t), &t, sizeof(t));
    }
}

static void restore_all(void)
{
    WhpxPartitionSnapshot *p = &partition_snapshot;

    suspend_partition_time();

    /* All TSCs first: the reference TSC page is derived from them. */
    for (int i = 0; i < vcpu_snapshots->len; i++) {
        WhpxVcpuSnapshot *s = g_ptr_array_index(vcpu_snapshots, i);

        whpx_set_reg(s->cpu, WHvX64RegisterTsc,
                     (WHV_REGISTER_VALUE) { .Reg64 = s->tsc });
    }

    if (p->hyperv) {
        HRESULT hr = whp_dispatch.WHvSetPartitionProperty(
            whpx_global.partition, WHvPartitionPropertyCodeReferenceTime,
            &p->reference_time, sizeof(p->reference_time));

        if (FAILED(hr)) {
            error_report("WHPX: Failed to restore the reference time, "
                         "hr=%08lx", hr);
        }
        write_regs(first_cpu, partition_regs, p->regs,
                   ARRAY_SIZE(partition_regs));
    }

    for (int i = 0; i < vcpu_snapshots->len; i++) {
        WhpxVcpuSnapshot *s = g_ptr_array_index(vcpu_snapshots, i);

        if (has_synic()) {
            write_regs(s->cpu, synic_regs, s->synic, ARRAY_SIZE(synic_regs));
            write_state(s->cpu, WHvVirtualProcessorStateTypeSynicMessagePage,
                        s->message_page, sizeof(s->message_page));
            write_state(s->cpu, WHvVirtualProcessorStateTypeSynicEventFlagPage,
                        s->event_page, sizeof(s->event_page));
            rearm_expired_timers(s, p->reference_time);
            write_state(s->cpu, WHvVirtualProcessorStateTypeSynicTimerState,
                        s->timers, sizeof(s->timers));
        }
        write_regs(s->cpu, vcpu_regs, s->regs, ARRAY_SIZE(vcpu_regs));
    }
}

/*
 * Runs with all vCPUs stopped. The hypervisor starts the partition time again
 * by itself when the first vCPU runs.
 */
static void vm_state_changed(void *opaque, bool running, RunState state)
{
    if (!running) {
        /* The clocks and all the TSCs must be read at one point in time. */
        suspend_partition_time();
    } else if (restore_pending) {
        restore_all();
        restore_pending = false;
    }
}

static const VMStateDescription vmstate_raw_reg = {
    .name = "whpx/reg",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(present, WhpxRawReg),
        VMSTATE_UINT64(low, WhpxRawReg),
        VMSTATE_UINT64(high, WhpxRawReg),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_vcpu = {
    .name = "whpx/vcpu",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = vcpu_pre_save,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64(tsc, WhpxVcpuSnapshot),
        VMSTATE_STRUCT_ARRAY(synic, WhpxVcpuSnapshot, ARRAY_SIZE(synic_regs),
                             1, vmstate_raw_reg, WhpxRawReg),
        VMSTATE_STRUCT_ARRAY(regs, WhpxVcpuSnapshot, ARRAY_SIZE(vcpu_regs),
                             1, vmstate_raw_reg, WhpxRawReg),
        VMSTATE_UINT8_ARRAY(message_page, WhpxVcpuSnapshot, SYNIC_PAGE_SIZE),
        VMSTATE_UINT8_ARRAY(event_page, WhpxVcpuSnapshot, SYNIC_PAGE_SIZE),
        VMSTATE_UINT8_ARRAY(timers, WhpxVcpuSnapshot, SYNIC_TIMERS_SIZE),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_partition = {
    .name = "whpx/partition",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = partition_pre_save,
    .post_load = partition_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(hyperv, WhpxPartitionSnapshot),
        VMSTATE_UINT64(reference_time, WhpxPartitionSnapshot),
        VMSTATE_STRUCT_ARRAY(regs, WhpxPartitionSnapshot,
                             ARRAY_SIZE(partition_regs),
                             1, vmstate_raw_reg, WhpxRawReg),
        VMSTATE_END_OF_LIST()
    }
};

bool whpx_snapshot_supported(void)
{
    return whp_dispatch.WHvGetVirtualProcessorState &&
           whp_dispatch.WHvSetVirtualProcessorState &&
           whp_dispatch.WHvSuspendPartitionTime;
}

void whpx_snapshot_discard(void)
{
    restore_pending = false;
}

void whpx_snapshot_init_vcpu(CPUState *cpu)
{
    WhpxVcpuSnapshot *s;

    if (!whpx_snapshot_supported()) {
        return;
    }
    if (!vcpu_snapshots) {
        vcpu_snapshots = g_ptr_array_new();
        vmstate_register(NULL, 0, &vmstate_partition, &partition_snapshot);
        qemu_add_vm_change_state_handler(vm_state_changed, NULL);
    }
    s = g_new0(WhpxVcpuSnapshot, 1);
    s->cpu = cpu;
    g_ptr_array_add(vcpu_snapshots, s);
    vmstate_register(NULL, cpu->cpu_index, &vmstate_vcpu, s);
}
