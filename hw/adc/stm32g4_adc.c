/*
 * STM32G4 single-ended regular ADC, polled, synchronous HCLK/2.
 * RM0440 rev 9 ch. 21, DS12288 ADC characteristics, ES0430 rev 10 2.7.9.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/adc/stm32g4_adc.h"
#include "hw/core/qdev-clock.h"
#include "trace.h"

#define ISR     0x00
#define CR      0x08
#define SMPR1   0x14
#define SQR1    0x30
#define DR      0x40
#define CCR     0x108

#define ADEN    BIT(0)
#define START   BIT(2)
#define REG     BIT(28)
#define DEEP    BIT(29)
#define CAL     BIT(31)

#define RDY     BIT(0)
#define EOSMP   BIT(1)
#define EOC     BIT(2)
#define EOS     BIT(3)
#define OVR     BIT(4)

/*
 * The clock continues to advance between polls. This device has no IRQ
 * or DMA outputs, so materialize the elapsed transitions on each access.
 * At HCLK/2 one HCLK tick is one half of an ADC cycle.
 */
static void adc_update(STM32G4ADC *s, int64_t now)
{
    if ((s->r.cr & CAL) && now >= s->r.calibrated) {
        s->r.cr &= ~CAL;
        s->r.last = s->r.calibrated;
    }
    if (s->r.ready && now >= s->r.ready) {
        s->r.isr |= RDY;
        if (s->fault == ADC_STALE_READY) {
            s->r.isr |= EOS | EOC;
        }
        s->r.ready = 0;
    }
    if (!(s->r.cr & START)) {
        return;
    }
    if (now >= s->r.sample) {
        s->r.isr |= EOSMP;
    }
    if (now >= s->r.complete) {
        s->r.cr &= ~START;
        if ((s->r.isr & EOC) ||
            (s->fault == ADC_SECOND_OVERRUN && s->r.count == 2)) {
            /* OVRMOD reset value preserves unread data. */
            s->r.isr |= OVR;
        } else {
            s->r.dr = s->r.held;
        }
        s->r.isr |= EOS | EOC;
        s->r.last = s->r.complete;
    }
}

static MemTxResult adc_read(void *opaque, hwaddr offset, uint64_t *value,
                            unsigned size, MemTxAttrs attrs)
{
    STM32G4ADC *s = opaque;

    if (!s->clocked) {
        return MEMTX_ERROR;
    }
    adc_update(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    switch (offset) {
    case ISR:
        *value = s->r.isr;
        break;
    case CR:
        *value = s->r.cr;
        break;
    case SMPR1:
        *value = s->r.smpr;
        break;
    case SQR1:
        *value = s->r.sqr;
        break;
    case DR:
        *value = s->r.dr;
        if (s->fault != ADC_EOC_STUCK) {
            s->r.isr &= ~EOC;
        }
        break;
    case CCR:
        *value = s->r.ccr;
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static void adc_convert(STM32G4ADC *s, int64_t now)
{
    static const int half_cycles[] = { 5, 13, 25, 49, 95, 185, 495, 1281 };
    unsigned sample = half_cycles[extract32(s->r.smpr, 6, 3)];

    s->r.cr |= START;
    s->r.count++;
    /*
     * Hold each input constant for one acquisition. ES0430 allows a
     * distinct first value after more than a millisecond of inactivity.
     */
    s->r.held = now - s->r.last > 1000000 ? s->first : s->code;
    if ((s->fault == ADC_FIRST_STUCK && s->r.count == 1) ||
        (s->fault == ADC_SECOND_STUCK && s->r.count == 2)) {
        s->r.sample = INT64_MAX;
        s->r.complete = INT64_MAX;
        return;
    }
    /*
     * Conservatively round 2.25 ADC clocks of trigger latency up to five
     * HCLK ticks. The 12-bit successive approximation takes 12.5 cycles.
     */
    s->r.sample = now + clock_ticks_to_ns(s->hclk, 5 + sample);
    s->r.complete = now + clock_ticks_to_ns(s->hclk, 5 + sample + 25);
    if (s->fault == ADC_SECOND_SLOW && s->r.count == 2) {
        s->r.complete += 850000;
    }
}

/*
 * Reject unsupported configurations. A prematurely issued calibration
 * or enable is ignored so software must observe progress or time out.
 */
static MemTxResult adc_control(STM32G4ADC *s, int64_t now, uint32_t value)
{
    switch (value) {
    case 0:
        if (s->r.cr != DEEP) {
            return MEMTX_ERROR;
        }
        s->r.cr = 0;
        break;
    case REG:
        if (s->r.cr) {
            return MEMTX_ERROR;
        }
        s->r.cr = REG;
        s->r.regulator = now + 20000;
        trace_stm32g4_adc_regulator(now);
        break;
    case REG | CAL:
        if (s->r.cr != REG || !s->r.ccr) {
            return MEMTX_ERROR;
        }
        if (now >= s->r.regulator) {
            s->r.cr |= CAL;
            s->r.calibrated = s->fault == ADC_CAL_STUCK ? INT64_MAX :
                now + clock_ticks_to_ns(s->hclk, 232);
        }
        break;
    case REG | ADEN:
        if (s->r.cr == REG && s->r.calibrated &&
            now - s->r.calibrated >= clock_ticks_to_ns(s->hclk, 8)) {
            s->r.cr |= ADEN;
            /* Stabilization budget: one default 12-bit conversion. */
            s->r.ready = s->fault == ADC_READY_STUCK ? INT64_MAX :
                now + clock_ticks_to_ns(s->hclk, 30);
        }
        break;
    case REG | START:
    case REG | ADEN | START:
        /* Writing ADEN=0 does not disable an already enabled ADC. */
        if (s->r.cr != (REG | ADEN) || s->r.ready ||
            s->r.sqr != (2 << 6)) {
            return MEMTX_ERROR;
        }
        adc_convert(s, now);
        trace_stm32g4_adc_trigger(s->r.count, now, s->r.sample, s->r.complete,
                                  s->r.held);
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static MemTxResult adc_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size, MemTxAttrs attrs)
{
    STM32G4ADC *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!s->clocked) {
        return MEMTX_ERROR;
    }
    adc_update(s, now);
    switch (offset) {
    case ISR:
        s->r.isr &= ~(value & 0x1f);
        break;
    case CR:
        return adc_control(s, now, value);
    case SMPR1:
        if ((s->r.cr & START) || (value & ~(7u << 6))) {
            return MEMTX_ERROR;
        }
        s->r.smpr = value;
        break;
    case SQR1:
        if ((s->r.cr & START) || value != (2 << 6)) {
            return MEMTX_ERROR;
        }
        s->r.sqr = value;
        break;
    case CCR:
        if ((s->r.cr & (CAL | ADEN)) || value != (2 << 16)) {
            return MEMTX_ERROR;
        }
        s->r.ccr = value;
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static const MemoryRegionOps adc_ops = {
    .read_with_attrs = adc_read,
    .write_with_attrs = adc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void adc_reset(Object *obj, ResetType type)
{
    STM32G4ADC *s = STM32G4_ADC(obj);

    memset(&s->r, 0, sizeof(s->r));
    s->r.cr = DEEP;
    s->clocked = false;
}

static void adc_gate(void *opaque, int pin, int level)
{
    STM32G4ADC *s = opaque;

    s->clocked = level != 0;
}

static void adc_init(Object *obj)
{
    STM32G4ADC *s = STM32G4_ADC(obj);

    s->hclk = qdev_init_clock_in(DEVICE(s), "hclk", NULL, NULL, 0);
    qdev_init_gpio_in(DEVICE(s), adc_gate, 1);
    memory_region_init_io(&s->io, obj, &adc_ops, s, TYPE_STM32G4_ADC, 0x180);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->io);
}

static void adc_realize(DeviceState *dev, Error **errp)
{
    STM32G4ADC *s = STM32G4_ADC(dev);

    if (!clock_has_source(s->hclk) || s->first > 4095 || s->code > 4095 ||
        s->fault > ADC_CLOCK_MISSING) {
        error_setg(errp, "Invalid STM32G4 ADC input, fault or clock");
    }
}

static void adc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->desc = "STM32G4 ADC regular single conversion subset";
    dc->realize = adc_realize;
    dc->user_creatable = false;
    rc->phases.enter = adc_reset;
}

static const TypeInfo adc_info = {
    .name = TYPE_STM32G4_ADC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(STM32G4ADC),
    .instance_init = adc_init,
    .class_init = adc_class_init,
};

static void adc_register_types(void)
{
    type_register_static(&adc_info);
}

type_init(adc_register_types);
