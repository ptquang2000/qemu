/*
 * QTest testcase for VirtIO Serial
 *
 * Copyright (c) 2014 SUSE LINUX Products GmbH
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "libqtest-single.h"
#include "qemu/module.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "libqos/virtio-serial.h"
#include "standard-headers/linux/virtio_console.h"
#include "standard-headers/linux/virtio_ids.h"

#define CTL_BUF 64
#define TIMEOUT_US (30 * G_USEC_PER_SEC)

typedef struct Ctl {
    QVirtioDevice *dev;
    QGuestAllocator *alloc;
    QVirtQueue *in, *out;
    uint64_t buf[4], msg;
} Ctl;

/* Start the device as a driver with more than one port does. */
static void ctl_start(Ctl *c, QVirtioDevice *dev, QGuestAllocator *alloc)
{
    c->dev = dev;
    c->alloc = alloc;
    qvirtio_start_device(dev);
    qvirtio_set_features(dev, qvirtio_get_features(dev) &
                         ((1ull << VIRTIO_CONSOLE_F_MULTIPORT) |
                          (1ull << VIRTIO_F_VERSION_1)));
    c->in = qvirtqueue_setup(dev, alloc, 2);
    c->out = qvirtqueue_setup(dev, alloc, 3);
    qvirtio_set_driver_ok(dev);

    c->msg = guest_alloc(alloc, sizeof(struct virtio_console_control));
    for (int i = 0; i < ARRAY_SIZE(c->buf); i++) {
        c->buf[i] = guest_alloc(alloc, CTL_BUF);
    }
}

static void ctl_stop(Ctl *c)
{
    for (int i = 0; i < ARRAY_SIZE(c->buf); i++) {
        guest_free(c->alloc, c->buf[i]);
    }
    guest_free(c->alloc, c->msg);
    qvirtqueue_cleanup(c->dev->bus, c->in, c->alloc);
    qvirtqueue_cleanup(c->dev->bus, c->out, c->alloc);
}

/* Give the device buffer i for its next message. */
static void ctl_give(Ctl *c, int i)
{
    uint32_t head = qvirtqueue_add(global_qtest, c->in, c->buf[i], CTL_BUF,
                                   true, false);

    qvirtqueue_kick(global_qtest, c->dev, c->in, head);
}

/* The device answers this with one PORT_ADD for each port. */
static void ctl_ready(Ctl *c)
{
    struct virtio_console_control m = {
        .event = cpu_to_le16(VIRTIO_CONSOLE_DEVICE_READY),
        .value = cpu_to_le16(1),
    };
    uint32_t head;

    qtest_memwrite(global_qtest, c->msg, &m, sizeof(m));
    head = qvirtqueue_add(global_qtest, c->out, c->msg, sizeof(m),
                          false, false);
    qvirtqueue_kick(global_qtest, c->dev, c->out, head);
    qvirtio_wait_used_elem(global_qtest, c->dev, c->out, head, NULL,
                           TIMEOUT_US);
}

static bool ctl_got(Ctl *c)
{
    return qvirtqueue_get_buf(global_qtest, c->in, NULL, NULL);
}

static void ctl_wait(Ctl *c)
{
    gint64 end = g_get_monotonic_time() + TIMEOUT_US;

    while (!ctl_got(c)) {
        g_assert_cmpint(g_get_monotonic_time(), <, end);
        g_usleep(1000);
    }
}

/* The next control message waits until the guest gave the last buffer back. */
static void control_order(void *obj, void *data, QGuestAllocator *alloc)
{
    QVirtioSerial *serial = obj;
    Ctl c;

    ctl_start(&c, serial->vdev, alloc);
    ctl_give(&c, 0);
    ctl_give(&c, 1);

    ctl_ready(&c);
    ctl_wait(&c);
    g_assert_false(ctl_got(&c));

    ctl_give(&c, 2);
    ctl_wait(&c);
    g_assert_false(ctl_got(&c));

    ctl_stop(&c);
}

/* A kick with no new buffer, as at each start of the VM, changes nothing. */
static void control_kick(void *obj, void *data, QGuestAllocator *alloc)
{
    QVirtioSerial *serial = obj;
    Ctl c;

    ctl_start(&c, serial->vdev, alloc);
    ctl_give(&c, 0);
    ctl_give(&c, 1);

    ctl_ready(&c);
    ctl_wait(&c);
    c.dev->bus->virtqueue_kick(c.dev, c.in);
    g_assert_false(ctl_got(&c));

    ctl_give(&c, 2);
    ctl_wait(&c);

    ctl_stop(&c);
}

/* A guest that gives no buffer back gets the messages too, only later. */
static void control_timeout(void *obj, void *data, QGuestAllocator *alloc)
{
    QVirtioSerial *serial = obj;
    Ctl c;

    ctl_start(&c, serial->vdev, alloc);
    for (int i = 0; i < ARRAY_SIZE(c.buf); i++) {
        ctl_give(&c, i);
    }

    /* Three answers of two messages: the waiting ones do not pile up. */
    for (int i = 0; i < 3; i++) {
        ctl_ready(&c);
    }
    ctl_wait(&c);
    for (int i = 0; i < 2; i++) {
        qtest_clock_step(global_qtest, 8 * NANOSECONDS_PER_SECOND);
        g_assert_false(ctl_got(&c));
        qtest_clock_step(global_qtest, 2 * NANOSECONDS_PER_SECOND);
        ctl_wait(&c);
    }
    qtest_clock_step(global_qtest, 20 * NANOSECONDS_PER_SECOND);
    g_assert_false(ctl_got(&c));

    ctl_stop(&c);
}

static void virtio_serial_nop(void *obj, void *data, QGuestAllocator *alloc)
{
    /* no operation */
}

static void serial_hotplug(void *obj, void *data, QGuestAllocator *alloc)
{
    qtest_qmp_device_add(global_qtest, "virtserialport", "hp-port", "{}");
    qtest_qmp_device_del(global_qtest, "hp-port");
}

/* A waiting message is a part of the saved state. */
static void control_saved(void *obj, void *data, QGuestAllocator *alloc)
{
    QVirtioSerial *serial = obj;
    struct virtio_console_control want, got;
    QVirtQueue in;
    Ctl c;
    char *out;

    ctl_start(&c, serial->vdev, alloc);
    ctl_give(&c, 0);
    ctl_give(&c, 1);
    ctl_ready(&c);
    ctl_wait(&c);
    in = *c.in;
    out = qtest_hmp(global_qtest, "savevm point");
    g_assert_cmpstr(out, ==, "");
    g_free(out);

    ctl_give(&c, 2);
    ctl_wait(&c);
    qtest_memread(global_qtest, c.buf[1], &want, sizeof(want));

    out = qtest_hmp(global_qtest, "loadvm point");
    g_assert_cmpstr(out, ==, "");
    g_free(out);
    *c.in = in;
    g_assert_false(ctl_got(&c));
    ctl_give(&c, 2);
    ctl_wait(&c);
    qtest_memread(global_qtest, c.buf[1], &got, sizeof(got));
    g_assert_cmpmem(&want, sizeof(want), &got, sizeof(got));

    ctl_stop(&c);
}

static void rm_image(void *path)
{
    unlink(path);
    g_free(path);
}

static void *saved_setup(GString *cmd_line, void *arg)
{
    char *path;
    int fd = g_file_open_tmp("qtest-vser.XXXXXX", &path, NULL);

    g_assert_cmpint(fd, >=, 0);
    close(fd);
    g_assert_true(mkimg(path, "qcow2", 64));
    g_test_queue_destroy(rm_image, path);
    g_string_append_printf(cmd_line, " -drive if=none,id=vmstate,"
                           "format=qcow2,file=%s ", path);
    return arg;
}

static void register_virtio_serial_test(void)
{
    QOSGraphTestOptions opts = { };

    opts.edge.before_cmd_line = "-device virtconsole,bus=vser0.0";
    qos_add_test("console-nop", "virtio-serial", virtio_serial_nop, &opts);

    opts.edge.before_cmd_line = "-device virtserialport,bus=vser0.0";
    qos_add_test("serialport-nop", "virtio-serial", virtio_serial_nop, &opts);

    /* No ioeventfd: a kick is then done when the write of the guest is. */
    opts.edge.before_cmd_line = "-global virtio-pci.ioeventfd=off "
                                "-device virtserialport,bus=vser0.0 "
                                "-device virtserialport,bus=vser0.0";
    qos_add_test("control-order", "virtio-serial", control_order, &opts);
    qos_add_test("control-kick", "virtio-serial", control_kick, &opts);
    qos_add_test("control-timeout", "virtio-serial", control_timeout, &opts);

    if (have_qemu_img()) {
        opts.before = saved_setup;
        qos_add_test("control-saved", "virtio-serial", control_saved, &opts);
    }

    qos_add_test("hotplug", "virtio-serial", serial_hotplug, NULL);
}
libqos_init(register_virtio_serial_test);
