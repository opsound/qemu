/*
 * STM32G4 32-bit general-purpose timer, RM0440 rev 9 section 30.5.
 * Internal clock, buffered prescaler, edge-aligned upcount, one pulse or
 * free-running. No output, DMA or interrupt can be enabled here.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-clock.h"
#include "hw/timer/stm32g4_tim.h"
#include "trace.h"

#define CR1          0x00
#define CR2          0x04
#define SMCR         0x08
#define DIER         0x0c
#define SR           0x10
#define EGR          0x14
#define CCMR1        0x18
#define CCMR2        0x1c
#define CCER         0x20
#define CNT          0x24
#define PSC          0x28
#define ARR          0x2c

#define CEN          BIT(0)
#define OPM          BIT(3)
#define MMS_ENABLE   BIT(4)
#define MMS_UPDATE   (2u << 4)
#define UIF          BIT(0)
#define CCIF         (0xf << 1)

static int64_t tim_delay(STM32G4Tim *s, uint64_t ticks)
{
    int64_t ns = clock_ticks_to_ns(s->timclk, ticks);

    /* Round fractional nanoseconds up, so a clock edge is never early. */
    return ns + (clock_ns_to_ticks(s->timclk, ns) < ticks);
}

static void tim_update(void *opaque)
{
    STM32G4Tim *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    /* PSC is buffered even with ARPE clear. */
    if (!s->skip_reload) {
        s->r.active_psc = s->r.psc;
    }
    /* All four reset compare values match CNT = 0 on wrap. */
    s->r.sr |= UIF | CCIF;
    if ((s->r.cr1 & OPM) && s->fault != G4_TIM_CEN_STUCK) {
        s->r.cr1 &= ~CEN;
    }
    trace_stm32g4_tim_update(now, s->r.due, s->r.sr, s->r.cr1);
    if (s->r.cr2 == MMS_UPDATE) {
        trace_stm32g4_tim_trgo(now);
        qemu_irq_pulse(s->trgo);
    }
    if (s->periodic && !(s->r.cr1 & OPM)) {
        /* Round once from CEN, without accumulating dispatch delays. */
        s->r.deadline_ticks += ((uint64_t)s->r.arr + 1) *
                               (1 + s->r.active_psc);
        s->r.due = s->r.start + tim_delay(s, s->r.deadline_ticks);
        timer_mod(&s->overflow, s->r.due);
    } else if (s->fault == G4_TIM_REPEAT && !s->r.repeated) {
        s->r.repeated = true;
        s->r.due += tim_delay(s, ((uint64_t)s->r.arr + 1) *
                              (1 + s->r.active_psc));
        timer_mod(&s->overflow, s->r.due);
    }
}

static void tim_start(STM32G4Tim *s, int64_t now)
{
    uint64_t ticks = ((uint64_t)s->r.arr + 1) * (1 + s->r.active_psc);

    if (s->fault == G4_TIM_EARLY) {
        ticks /= 2;
    } else if (s->fault == G4_TIM_LATE) {
        ticks += ticks / 2;
    }
    s->r.start = now;
    s->r.deadline_ticks = ticks;
    s->r.due = now + tim_delay(s, ticks);
    s->r.repeated = false;
    trace_stm32g4_tim_start(now, s->r.arr, s->r.active_psc, s->r.due);
    if (s->fault != G4_TIM_STALLED) {
        timer_mod(&s->overflow, s->r.due);
    }
}

static uint32_t tim_count(STM32G4Tim *s, int64_t now)
{
    uint64_t ticks;

    if (!(s->r.cr1 & CEN)) {
        return s->r.stopped_count;
    }
    ticks = clock_ns_to_ticks(s->timclk, now - s->r.start) /
            (1 + s->r.active_psc);
    if (s->fault == G4_TIM_STALLED) {
        return MIN(ticks, ((uint64_t)s->r.arr + 1) / 2);
    }
    if (s->periodic && !(s->r.cr1 & OPM)) {
        return ticks % ((uint64_t)s->r.arr + 1);
    }
    return MIN(ticks, s->r.arr);
}

static MemTxResult tim_read(void *opaque, hwaddr offset, uint64_t *data,
                            unsigned size, MemTxAttrs attrs)
{
    STM32G4Tim *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    /* C1 also uses halfword reads of PSC (RM0440 section 30.5). */
    if (!s->r.clocked || now < s->r.available ||
        (size != 4 && offset != PSC)) {
        return MEMTX_ERROR;
    }
    switch (offset) {
    case CR1:
        *data = s->r.cr1;
        break;
    case CR2:
        *data = s->r.cr2;
        break;
    case SMCR:
    case CCMR1:
    case CCMR2:
        *data = 0;
        break;
    case PSC:
        *data = s->r.psc;
        break;
    case DIER:
        *data = s->fault == G4_TIM_DIRTY_DIER;
        break;
    case CCER:
        *data = s->fault == G4_TIM_DIRTY_CCER;
        break;
    case SR:
        *data = s->r.sr;
        break;
    case CNT:
        *data = tim_count(s, now);
        trace_stm32g4_tim_count(now, *data);
        break;
    case ARR:
        *data = s->r.arr;
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static MemTxResult tim_write(void *opaque, hwaddr offset, uint64_t data,
                             unsigned size, MemTxAttrs attrs)
{
    STM32G4Tim *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (size != (offset == PSC ? 2 : 4) ||
        !s->r.clocked || now < s->r.available ||
        ((s->r.cr1 & CEN) &&
         !(s->periodic && (offset == SR || (offset == CR1 && !data))))) {
        return MEMTX_ERROR;
    }
    switch (offset) {
    case CR1:
        if (s->periodic && !data) {
            s->r.stopped_count = tim_count(s, now);
            timer_del(&s->overflow);
            s->r.cr1 = 0;
            trace_stm32g4_tim_stop(now, s->r.stopped_count);
            break;
        }
        if (s->periodic ? (data != CEN || s->r.cr2 != MMS_UPDATE ||
                           s->r.stopped_count || !s->r.active_psc) :
                          (data != OPM && data != (OPM | CEN))) {
            return MEMTX_ERROR;
        }
        s->r.cr1 = data;
        if (data & CEN) {
            tim_start(s, now);
        }
        break;
    case CR2:
        if (data != MMS_UPDATE && !(s->periodic && data == MMS_ENABLE)) {
            return MEMTX_ERROR;
        }
        s->r.cr2 = data;
        break;
    case EGR:
        /* Allow UG only with CEN clear and TRGO sourced from CNT_EN. */
        if (!s->periodic || data != 1 || s->r.cr2 != MMS_ENABLE) {
            return MEMTX_ERROR;
        }
        s->r.active_psc = s->r.psc;
        s->r.stopped_count = 0;
        s->r.sr |= UIF;
        trace_stm32g4_tim_load(now, s->r.active_psc);
        break;
    case ARR:
        if (!data) {
            return MEMTX_ERROR;
        }
        s->r.arr = s->fault == G4_TIM_BAD_ARR ? data ^ 1 : data;
        break;
    case PSC:
        if (!s->drop_psc) {
            s->r.psc = data;
        }
        break;
    case SR:
        if (s->fault != G4_TIM_CLEAR_LOST) {
            s->r.sr &= data;
        }
        trace_stm32g4_tim_clear(now, s->r.sr);
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static const MemoryRegionOps tim_ops = {
    .read_with_attrs = tim_read,
    .write_with_attrs = tim_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 2, .max_access_size = 4 },
    .impl = { .min_access_size = 2, .max_access_size = 4 },
};

static void tim_gate(void *opaque, int n, int level)
{
    STM32G4Tim *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!level) {
        timer_del(&s->overflow);
    }
    s->r.clocked = level;
    s->r.available = now + tim_delay(s, 2);
    trace_stm32g4_tim_gate(now, level);
}

static void tim_reset(Object *obj, ResetType type)
{
    STM32G4Tim *s = STM32G4_TIM(obj);

    timer_del(&s->overflow);
    memset(&s->r, 0, sizeof(s->r));
    s->r.arr = UINT32_MAX;
    if (s->fault == G4_TIM_STALE) {
        s->r.sr = UIF;
    }
}

static void tim_init(Object *obj)
{
    STM32G4Tim *s = STM32G4_TIM(obj);

    timer_init_ns(&s->overflow, QEMU_CLOCK_VIRTUAL, tim_update, s);
    s->timclk = qdev_init_clock_in(DEVICE(s), "timclk", NULL, NULL, 0);
    qdev_init_gpio_in(DEVICE(s), tim_gate, 1);
    qdev_init_gpio_out_named(DEVICE(s), &s->trgo, "trgo", 1);
    memory_region_init_io(&s->io, obj, &tim_ops, s, TYPE_STM32G4_TIM, 0x400);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->io);
}

static void tim_realize(DeviceState *dev, Error **errp)
{
    STM32G4Tim *s = STM32G4_TIM(dev);

    if (!clock_has_source(s->timclk) || s->fault > G4_TIM_PRECLOCKED) {
        error_setg(errp, "Invalid STM32G4 timer clock or fault selection");
    }
}

static void tim_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->desc = "STM32G4 internal update timer";
    dc->realize = tim_realize;
    dc->user_creatable = false;
    rc->phases.enter = tim_reset;
}

static const TypeInfo tim_info = {
    .name = TYPE_STM32G4_TIM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(STM32G4Tim),
    .instance_init = tim_init,
    .class_init = tim_class_init,
};

static void tim_register_types(void)
{
    type_register_static(&tim_info);
}

type_init(tim_register_types);
