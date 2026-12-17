/*
 * STM32G4 FDCAN. RM0440 rev 9, Figure 670, Tables 411, 412, 417 and 418.
 * Cold start, one standard filter, blocking FIFO 0 and silent monitoring.
 * Source events represent whole received frames. No line timing or TX.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/qdev-clock.h"
#include "hw/net/stm32g4_fdcan.h"
#include "trace.h"

#define DBTP           0x0c
#define CCCR           0x18
#define NBTP           0x1c
#define RXGFC          0x80
#define RXF0S          0x90
#define RXF0A          0x94

#define INIT           BIT(0)
#define CONFIG         (INIT | BIT(1))
#define FD_BRS_MON     (BIT(9) | BIT(8) | BIT(5))
#define GLOBAL_FILTER  0x0001002b
#define STD_FILTER     0x880107ff
#define RX_FIFO0       0xb0
#define FIFO_ONE       0x00010001
#define FIFO_TWO       0x00020002
#define FIFO_DRAINED   0x00010100
#define RF0L           BIT(25)

static void fdcan_receive(STM32G4FDCAN *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    unsigned count = s->fault == G4_FDCAN_DUPLICATE ? 2 : 1;

    if (!s->generation) {
        return;
    }

    /* The next boot's stimulus can change before this FIFO entry drains. */
    s->r.received_generation = s->generation;
    s->r.nwords = s->dlc == 3 ? 3 : 6;
    s->r.words[0] = s->id << 18;
    s->r.words[1] = BIT(21) | BIT(20) | (s->dlc << 16);
    memcpy(&s->r.words[2], s->data, sizeof(s->data));
    for (unsigned slot = 0; slot < count; slot++) {
        for (unsigned i = 0; i < s->r.nwords; i++) {
            trace_stm32g4_fdcan_word(now, s->r.received_generation, slot, i,
                                     s->r.words[i]);
        }
    }
    if (s->id != 1 || !s->r.connected) {
        return;
    }
    s->r.rxf0s = count == 1 ? FIFO_ONE : FIFO_TWO;
    if (s->fault == G4_FDCAN_LOSS) {
        /* Force a latched loss flag without modelling the earlier traffic. */
        s->r.rxf0s |= RF0L;
    } else if (s->fault == G4_FDCAN_CORRUPT) {
        s->r.words[2] ^= BIT(16);
    }
}

static MemTxResult fdcan_read(void *opaque, hwaddr offset, uint64_t *data,
                              unsigned size, MemTxAttrs attrs)
{
    STM32G4FDCAN *s = opaque;

    if (!s->r.clocked) {
        return MEMTX_ERROR;
    }
    switch (offset) {
    case CCCR:
        *data = s->r.cccr;
        break;
    case DBTP:
        *data = s->r.dbtp;
        break;
    case NBTP:
        *data = s->r.nbtp;
        break;
    case RXGFC:
        *data = s->r.rxgfc;
        break;
    case RXF0S:
        *data = s->r.rxf0s;
        break;
    case RXF0A:
        /* Only slot zero is eligible for acknowledgement. */
        *data = 0;
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static MemTxResult fdcan_write(void *opaque, hwaddr offset, uint64_t value,
                               unsigned size, MemTxAttrs attrs)
{
    STM32G4FDCAN *s = opaque;

    if (!s->r.clocked) {
        return MEMTX_ERROR;
    }
    if (offset == CCCR) {
        if (s->r.cccr == INIT && value == CONFIG) {
            s->r.cccr = value;
        } else if (s->r.cccr == CONFIG && value == (CONFIG | FD_BRS_MON)) {
            s->r.cccr = value;
        } else if (s->r.cccr == FD_BRS_MON && value == (FD_BRS_MON | INIT)) {
            s->r.cccr = value;
        } else if (s->r.cccr == (CONFIG | FD_BRS_MON) && value == FD_BRS_MON &&
                   s->r.nbtp == 0x02000b02 && s->r.dbtp == 0x410 &&
                   s->r.rxgfc == GLOBAL_FILTER && s->r.filter == STD_FILTER) {
            s->r.cccr = value;
            fdcan_receive(s);
        } else {
            return MEMTX_ERROR;
        }
        return MEMTX_OK;
    }
    if (offset == RXF0A) {
        /* Strict test contract. Real hardware trusts the written index. */
        if (s->r.cccr != FD_BRS_MON || value || s->r.rxf0s != FIFO_ONE ||
            s->r.copied != s->r.nwords) {
            return MEMTX_ERROR;
        }
        s->r.rxf0s = FIFO_DRAINED;
        trace_stm32g4_fdcan_ack(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                                s->r.received_generation, 0);
        return MEMTX_OK;
    }
    if ((s->r.cccr & CONFIG) != CONFIG) {
        return MEMTX_ERROR;
    }
    switch (offset) {
    case NBTP:
        s->r.nbtp = value;
        break;
    case DBTP:
        s->r.dbtp = value;
        break;
    case RXGFC:
        s->r.rxgfc = value;
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static MemTxResult fdcan_ram_read(void *opaque, hwaddr offset, uint64_t *data,
                                  unsigned size, MemTxAttrs attrs)
{
    STM32G4FDCAN *s = opaque;

    if (!s->r.clocked) {
        return MEMTX_ERROR;
    }
    if (!offset) {
        *data = s->r.filter;
        return MEMTX_OK;
    }
    if (s->r.cccr != FD_BRS_MON || s->r.rxf0s != FIFO_ONE ||
        s->r.copied >= s->r.nwords ||
        offset != RX_FIFO0 + 4 * s->r.copied) {
        return MEMTX_ERROR;
    }
    *data = s->r.words[s->r.copied++];
    return MEMTX_OK;
}

static MemTxResult fdcan_ram_write(void *opaque, hwaddr offset, uint64_t value,
                                   unsigned size, MemTxAttrs attrs)
{
    STM32G4FDCAN *s = opaque;

    if (!s->r.clocked || offset || (s->r.cccr & CONFIG) != CONFIG) {
        return MEMTX_ERROR;
    }
    s->r.filter = value;
    return MEMTX_OK;
}

static const MemoryRegionOps fdcan_ops = {
    .read_with_attrs = fdcan_read,
    .write_with_attrs = fdcan_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps fdcan_ram_ops = {
    .read_with_attrs = fdcan_ram_read,
    .write_with_attrs = fdcan_ram_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void fdcan_input(void *opaque, int n, int level)
{
    STM32G4FDCAN *s = opaque;

    if (n == 0) {
        s->r.clocked = level;
    } else {
        s->r.connected = level;
    }
}

static void fdcan_reset(Object *obj, ResetType type)
{
    STM32G4FDCAN *s = STM32G4_FDCAN(obj);

    memset(&s->r, 0, sizeof(s->r));
    s->r.cccr = INIT;
    s->r.dbtp = 0xa33;
    s->r.nbtp = 0x06000a03;
}

static void fdcan_init(Object *obj)
{
    STM32G4FDCAN *s = STM32G4_FDCAN(obj);

    s->generation = 1;
    s->id = 1;
    s->dlc = 3;
    s->data[0] = 1;
    s->pclk = qdev_init_clock_in(DEVICE(s), "pclk", NULL, NULL, 0);
    qdev_init_gpio_in(DEVICE(s), fdcan_input, 2);
    memory_region_init_io(&s->regs, obj, &fdcan_ops, s, TYPE_STM32G4_FDCAN,
                          0x400);
    memory_region_init_io(&s->ram, obj, &fdcan_ram_ops, s,
                          TYPE_STM32G4_FDCAN "-ram", 0x350);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->regs);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->ram);
}

static void fdcan_realize(DeviceState *dev, Error **errp)
{
    STM32G4FDCAN *s = STM32G4_FDCAN(dev);

    if (!clock_has_source(s->pclk) || clock_get_hz(s->pclk) != 16000000 ||
        s->fault > G4_FDCAN_PRECLOCKED || s->id > 0x7ff ||
        (s->dlc != 3 && s->dlc != 10) ||
        (s->dlc == 3 && ((s->data[0] >> 24) || s->data[1] ||
                         s->data[2] || s->data[3]))) {
        error_setg(errp, "Invalid STM32G4 FDCAN clock, frame or fault");
    }
}

static void fdcan_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->desc = "STM32G4 FDCAN polled monitor subset";
    dc->realize = fdcan_realize;
    dc->user_creatable = false;
    rc->phases.enter = fdcan_reset;
}

static const TypeInfo fdcan_info = {
    .name = TYPE_STM32G4_FDCAN,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(STM32G4FDCAN),
    .instance_init = fdcan_init,
    .class_init = fdcan_class_init,
};

static void fdcan_register_types(void)
{
    type_register_static(&fdcan_info);
}

type_init(fdcan_register_types);
