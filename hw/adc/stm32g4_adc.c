/*
 * STM32G4 single-ended regular ADC, synchronous HCLK/2.
 * RM0440 rev 9 ch. 21, DS12288 ADC characteristics, ES0430 rev 10 2.7.9.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/adc/stm32g4_adc.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-clock.h"
#include "trace.h"

#define ISR     0x00
#define IER     0x04
#define CR      0x08
#define CFGR    0x0c
#define CFGR2   0x10
#define SMPR1   0x14
#define SQR1    0x30
#define DR      0x40
#define ADC345  0x400
#define CCR     0x308

#define JQDIS      BIT(31)
#define TIM2_RISE  (JQDIS | BIT(10) | (11u << 5))

#define ADEN    BIT(0)
#define START   BIT(2)
#define STOP    BIT(4)
#define REG     BIT(28)
#define DEEP    BIT(29)
#define CAL     BIT(31)

#define RDY     BIT(0)
#define EOSMP   BIT(1)
#define EOC     BIT(2)
#define EOS     BIT(3)
#define OVR     BIT(4)

static uint32_t adc_ccr(const STM32G4ADC *group)
{
    /* CKMODE: synchronous HCLK/4 at 144 MHz, HCLK/2 at 16 MHz. */
    return (group->div4 ? 3u : 2u) << 16;
}

static bool adc_armed(STM32G4Converter *s)
{
    return s->r.cfgr == TIM2_RISE && (s->r.cr & (START | STOP)) == START;
}

static void adc3_line(STM32G4ADC *s, bool level)
{
    if (s->asserted != level) {
        s->asserted = level;
        trace_stm32g4_adc3_event("irq", qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                                 s->adc3.r.count, level);
        qemu_set_irq(s->irq, level);
    }
}

/* Faults perturb the peripheral line, never the interrupt controller. */
static void adc3_irq_update(STM32G4ADC *s)
{
    unsigned count = s->adc3.r.count;
    bool level = s->adc3.r.isr & s->ier;

    if ((count == 1 && s->irq_fault == G4_IRQ_DROP_FIRST) ||
        (count == 2 && s->irq_fault == G4_IRQ_DROP_SECOND) ||
        (count == 4 && s->triplet_fault == G4_TRIO_IRQ_FOURTH)) {
        level = false;
    } else if (count == 2 && s->irq_fault == G4_IRQ_HELD && s->asserted) {
        level = true;
    } else if (count == 2 && s->irq_fault == G4_IRQ_DELAY &&
               timer_pending(&s->inject)) {
        level = false;
    }
    adc3_line(s, level);
}

static void adc3_inject(void *opaque)
{
    STM32G4ADC *s = opaque;

    if (s->irq_fault != G4_IRQ_DELAY) {
        adc3_line(s, true);
    }
    adc3_irq_update(s);
}

static void adc_finish(STM32G4Converter *s)
{
    if ((s->r.isr & EOC) ||
        (s->fault == ADC_SECOND_OVERRUN && s->r.count == 2)) {
        /* OVRMOD reset value preserves unread data. */
        s->r.isr |= OVR;
    } else {
        s->r.previous = s->r.dr;
        s->r.dr = s->r.held;
    }
    s->r.isr |= EOS | EOC;
    s->r.last = s->r.complete;
}

/* ADC4/5 are software triggered. Materialize their progress on access. */
static void adc_update(STM32G4Converter *s, int64_t now)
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
    if (s->number <= 3 || !(s->r.cr & START)) {
        return;
    }
    if (now >= s->r.sample) {
        s->r.isr |= EOSMP;
    }
    if (now >= s->r.complete) {
        s->r.cr &= ~START;
        adc_finish(s);
    }
}

/* Common addresses remain outside the individual converter blocks. */
static STM32G4Converter *adc_select(STM32G4ADC *group, hwaddr *offset)
{
    STM32G4Converter *blocks[] = {
        &group->adc1, &group->adc2, NULL, NULL,
        &group->adc3, &group->adc4, &group->adc5, NULL,
    };
    unsigned block = *offset >> 8;

    *offset &= 0xff;
    return blocks[block];
}

static void adc_event(STM32G4Converter *s, const char *name,
                      int64_t now, uint32_t value)
{
    if (s->number == 3) {
        trace_stm32g4_adc3_event(name, now, s->r.count, value);
    } else if (s->number > 3) {
        trace_stm32g4_adc45_event(name, now, s->number, s->channel,
                                  s->r.count, value);
    } else {
        trace_stm32g4_adc12_event(name, now, s->number, s->channel,
                                  s->r.count, value);
    }
}

static uint32_t adc_data(STM32G4Converter *s, int64_t now)
{
    STM32G4ADC *group = s->group;
    STM32G4Converter *src = s;
    unsigned seq = s->r.count;
    uint32_t value;

    if (seq == 2 && s->number <= 2 && group->triplet_fault == G4_TRIO_SWAP) {
        src = s->number == 1 ? &group->adc2 : &group->adc1;
    }
    value = src->r.dr;
    if (seq == 2 &&
        ((s->number == 3 && group->shunt_fault == G4_SHUNT_OLD_DATA) ||
         (s->number == 1 && group->triplet_fault == G4_TRIO_OLD))) {
        seq = 1;
        value = s->r.previous;
    } else if (seq == 4 &&
               (group->triplet_fault == G4_TRIO_REPEAT_ALL ||
                (s->number == 2 &&
                 group->triplet_fault == G4_TRIO_REPEAT_ONE))) {
        seq = 3;
        value = s->r.previous;
    }
    trace_stm32g4_shunt_source(now, s->number, src->number, src->channel, seq);
    adc_event(s, "read", now, value);
    return value;
}

static MemTxResult adc_read(void *opaque, hwaddr offset, uint64_t *value,
                            unsigned size, MemTxAttrs attrs)
{
    STM32G4ADC *group = opaque;
    STM32G4Converter *s;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!(offset < ADC345 ? group->clocked12 : group->clocked)) {
        return MEMTX_ERROR;
    }
    if (offset == CCR) {
        *value = group->ccr12;
        return MEMTX_OK;
    }
    if (offset == ADC345 + CCR) {
        *value = group->ccr;
        if (group->seen_trgo && group->shunt_fault == G4_SHUNT_CLOCK) {
            *value = 1 << 16;
        }
        return MEMTX_OK;
    }
    s = adc_select(group, &offset);
    if (!s) {
        return MEMTX_ERROR;
    }
    adc_update(s, now);
    switch (offset) {
    case ISR:
        *value = s->r.isr;
        break;
    case CR:
        *value = s->r.cr;
        if (s->number == 4 && group->seen_trgo &&
            group->shunt_fault == G4_SHUNT_BUSY) {
            *value |= START;
        }
        break;
    case IER:
    case CFGR2:
    case CFGR:
        if (s->number > 3) {
            return MEMTX_ERROR;
        }
        *value = offset == CFGR ? s->r.cfgr : 0;
        if (offset == IER && s->number == 3) {
            *value = group->ier;
        }
        break;
    case SMPR1:
        *value = s->r.smpr;
        break;
    case SQR1:
        *value = s->r.sqr;
        break;
    case DR:
        *value = s->number <= 3 ? adc_data(s, now) : s->r.dr;
        if (group->div4 && s->number > 3) {
            adc_event(s, "read", now, *value);
        }
        if (s->fault != ADC_EOC_STUCK) {
            s->r.isr &= ~EOC;
        }
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static void adc_convert(STM32G4Converter *s, STM32G4ADC *group, int64_t now)
{
    static const int half_cycles[] = { 5, 13, 25, 49, 95, 185, 495, 1281 };
    Clock *hclk = group->hclk;
    unsigned sample = half_cycles[extract32(s->r.smpr, 3 * s->channel, 3)];
    unsigned half = group->div4 ? 2 : 1;
    unsigned hold = (group->div4 ? 9 : 5) + half * sample;

    s->r.cr |= START;
    s->r.count++;
    /*
     * Supply the first stimulus even after recent calibration. Subsequent
     * idle gaps over 1 ms also select it (ES0430 section 2.7.9).
     */
    if (s->r.count == 1 || now - s->r.last > 1000000) {
        s->r.held = s->first;
    } else if (s->number <= 3 && s->r.count >= 3) {
        s->r.held = s->r.count == 3 ? s->third : s->fourth;
    } else {
        s->r.held = s->code;
    }
    if ((s->fault == ADC_FIRST_STUCK && s->r.count == 1) ||
        (s->fault == ADC_SECOND_STUCK && s->r.count == 2)) {
        s->r.sample = INT64_MAX;
        s->r.complete = INT64_MAX;
        return;
    }
    /* Round trigger latency up. SAR takes 12.5 ADC clocks. */
    s->r.sample = now + clock_ticks_to_ns(hclk, hold);
    s->r.complete = now + clock_ticks_to_ns(hclk, hold + half * 25);
    if (s->fault == ADC_SECOND_SLOW && s->r.count == 2) {
        s->r.complete += 850000;
    }
}

/*
 * ADC1-3 arm independently of TIM2 and remain armed after EOS
 * (RM0440 21.4.15). Sampling, completion and stop are virtual-clock
 * events so a CPU read never causes a hardware-triggered conversion.
 */
static void adc_progress(void *opaque)
{
    STM32G4Converter *s = opaque;
    STM32G4ADC *group = s->group;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (s->r.cr & STOP) {
        s->r.cr &= ~(START | STOP);
        adc_event(s, "stopped", now, s->r.cr);
    } else if (s->r.sample) {
        s->r.sample = 0;
        s->r.isr |= EOSMP;
        adc_event(s, "sample", now, s->r.held);
        timer_mod(&s->event, s->r.complete);
    } else {
        adc_finish(s);
        adc_event(s, "result", now, s->r.isr);
        if (s->number != 3) {
            return;
        }
        if (group->shunt_fault == G4_SHUNT_DISARM) {
            s->r.cr &= ~START;
        }
        if (group->irq_fault == G4_IRQ_DELAY && s->r.count == 2) {
            timer_mod(&group->inject, now + 40000);
        }
        adc3_irq_update(group);
    }
}

static void adc_edge(void *opaque)
{
    STM32G4Converter *s = opaque;
    STM32G4ADC *group = s->group;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!(s->number == 3 ? group->clocked : group->clocked12) ||
        !adc_armed(s)) {
        return;
    }
    adc_event(s, "edge", now, s->r.isr);
    if (timer_pending(&s->event)) {
        return;
    }
    adc_convert(s, group, now);
    if (s->number == 3 && group->shunt_fault == G4_SHUNT_EARLY) {
        s->r.complete = now + 40000;
        s->r.sample = s->r.complete -
            clock_ticks_to_ns(group->hclk, group->div4 ? 50 : 25);
    } else if (s->r.count == 2) {
        if (s->number == 1 && group->triplet_fault == G4_TRIO_LATE) {
            s->r.complete += 40000;
        }
        if (s->number == 2 && group->triplet_fault == G4_TRIO_EARLY) {
            s->r.sample -= 1000;
        }
    } else if (s->r.count == 3 && s->number == 1 &&
               group->triplet_fault == G4_TRIO_EARLY_THIRD) {
        s->r.sample -= 1000;
    }
    timer_mod(&s->event, s->r.sample);
}

static void adc_trgo(void *opaque, int pin, int level)
{
    STM32G4ADC *group = opaque;
    STM32G4Converter *s = &group->adc3;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!level) {
        return;
    }
    group->seen_trgo = true;
    if (group->triplet_fault != G4_TRIO_FIRST || group->adc1.r.count) {
        adc_edge(&group->adc1);
    }
    if (!(group->triplet_fault == G4_TRIO_SECOND &&
          group->adc2.r.count == 1) &&
        !(group->triplet_fault == G4_TRIO_MISS_THIRD &&
          group->adc2.r.count == 2)) {
        adc_edge(&group->adc2);
    }
    if (!group->clocked || !adc_armed(s) ||
        (group->shunt_fault == G4_SHUNT_DROP_FIRST && !s->r.count) ||
        (group->shunt_fault == G4_SHUNT_DROP_SECOND && s->r.count == 1)) {
        return;
    }
    if (group->shunt_fault == G4_SHUNT_LATE) {
        timer_mod(&group->edge, now + 50000);
        return;
    }
    adc_edge(s);
    if (s->r.count == 2) {
        if (group->irq_fault == G4_IRQ_STALE) {
            adc3_inject(group);
        } else if (group->irq_fault == G4_IRQ_SPURIOUS) {
            timer_mod(&group->inject, now + 40000);
        }
    }
    if (group->shunt_fault == G4_SHUNT_DUPLICATE && s->r.count == 1) {
        timer_mod(&group->edge, now + 1000);
    }
}

/*
 * Reject unsupported configurations. A prematurely issued calibration
 * or enable is ignored so software must observe progress or time out.
 */
static MemTxResult adc_control(STM32G4ADC *group, STM32G4Converter *s,
                               int64_t now, uint32_t value)
{
    Clock *hclk = group->hclk;
    uint32_t ccr = s->number <= 2 ? group->ccr12 : group->ccr;
    unsigned divider = group->div4 ? 4 : 2;

    if (group->div4 && (group->ccr != adc_ccr(group) ||
                        group->ccr12 != adc_ccr(group))) {
        return MEMTX_ERROR;
    }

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
        if (s->number == 3 && group->shunt_fault == G4_SHUNT_REG) {
            break;
        }
        s->r.cr = REG;
        s->r.regulator = now + 20000;
        if (s->number <= 3) {
            adc_event(s, "regulator", now, s->r.cr);
        } else {
            trace_stm32g4_adc_regulator(s->number, now);
        }
        break;
    case REG | CAL:
        if (s->r.cr != REG || !ccr) {
            return MEMTX_ERROR;
        }
        if (now >= s->r.regulator) {
            s->r.cr |= CAL;
            s->r.calibrated = s->fault == ADC_CAL_STUCK ? INT64_MAX :
                now + clock_ticks_to_ns(hclk, 116 * divider);
            if (group->div4) {
                adc_event(s, "calibrate", now, s->r.cr);
            }
        }
        break;
    case REG | ADEN:
        if (s->r.cr == REG && s->r.calibrated &&
            now - s->r.calibrated >= clock_ticks_to_ns(hclk, 4 * divider)) {
            s->r.cr |= ADEN;
            if (group->div4) {
                adc_event(s, "enable", now, s->r.cr);
            }
            /* Stabilization budget: one default 12-bit conversion. */
            s->r.ready = s->fault == ADC_READY_STUCK ? INT64_MAX :
                now + clock_ticks_to_ns(hclk, 15 * divider);
            if (s->fault == ADC_READY_LATE) {
                /* Finite delay to challenge the age of the ADC5 result. */
                s->r.ready += 900000;
            }
        }
        break;
    case REG | START:
        /* Writing ADEN=0 does not disable an already enabled ADC. */
        if (s->r.cr != (REG | ADEN) || s->r.ready ||
            s->r.sqr != (s->channel << 6)) {
            return MEMTX_ERROR;
        }
        if (s->number <= 3) {
            if (s->r.cfgr != TIM2_RISE || ccr != adc_ccr(group)) {
                return MEMTX_ERROR;
            }
            if (s->number != 3 || group->shunt_fault != G4_SHUNT_ARM) {
                s->r.cr |= START;
                adc_event(s, "arm", now, s->r.cr);
            }
            if (s->number == 3 &&
                group->shunt_fault == G4_SHUNT_UNSOLICITED) {
                timer_mod(&group->edge, now + 1000);
            }
            break;
        }
        adc_convert(s, group, now);
        trace_stm32g4_adc_trigger(s->number, s->r.count, now, s->r.sample,
                                  s->r.complete, s->r.held);
        break;
    case REG | STOP:
        if (s->number > 3 || !adc_armed(s)) {
            return MEMTX_ERROR;
        }
        if (timer_pending(&s->event)) {
            /*
             * Only the clock trial permits aborting an active conversion.
             * Cancel the pending hold/result, preserving existing flags.
             */
            if (!group->div4) {
                return MEMTX_ERROR;
            }
            timer_del(&s->event);
            s->r.sample = 0;
            adc_event(s, "abort", now, s->r.isr);
        }
        s->r.cr |= STOP;
        if (s->number == 3) {
            timer_del(&group->edge);
        }
        adc_event(s, "stop", now, s->r.cr);
        if (s->number != 3 || group->shunt_fault != G4_SHUNT_STOP) {
            timer_mod(&s->event, now + clock_ticks_to_ns(hclk, 8 * divider));
        }
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static MemTxResult adc_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size, MemTxAttrs attrs)
{
    STM32G4ADC *group = opaque;
    STM32G4Converter *s;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!(offset < ADC345 ? group->clocked12 : group->clocked)) {
        return MEMTX_ERROR;
    }
    if (offset == CCR) {
        adc_update(&group->adc1, now);
        adc_update(&group->adc2, now);
        if (((group->adc1.r.cr | group->adc2.r.cr) & (CAL | ADEN)) ||
            value != adc_ccr(group)) {
            return MEMTX_ERROR;
        }
        group->ccr12 = group->triplet_fault == G4_TRIO_CCR ? 1 << 16 : value;
        return MEMTX_OK;
    }
    if (offset == ADC345 + CCR) {
        adc_update(&group->adc3, now);
        adc_update(&group->adc4, now);
        adc_update(&group->adc5, now);
        if (((group->adc3.r.cr | group->adc4.r.cr | group->adc5.r.cr) &
             (CAL | ADEN)) || value != adc_ccr(group)) {
            return MEMTX_ERROR;
        }
        group->ccr = value;
        return MEMTX_OK;
    }
    s = adc_select(group, &offset);
    if (!s) {
        return MEMTX_ERROR;
    }
    adc_update(s, now);
    switch (offset) {
    case ISR:
        if (s->number != 3 || group->shunt_fault != G4_SHUNT_CLEAR ||
            !s->r.count) {
            s->r.isr &= ~(value & 0x1f);
            if (group->div4 && s->r.count) {
                adc_event(s, "clear", now, s->r.isr);
            }
        }
        if (s->number == 3) {
            bool was_high = group->asserted;

            adc3_irq_update(group);
            if (group->irq_fault == G4_IRQ_REPEAT && s->r.count == 2 &&
                was_high && !group->asserted) {
                adc3_inject(group);
            }
        }
        break;
    case IER:
        /* RM0440 21.7.2: writable only while ADSTART is clear. */
        if (s->number != 3 || (value & ~(EOS | OVR))) {
            return MEMTX_ERROR;
        }
        if (!(s->r.cr & START) &&
            group->irq_fault != (value ? G4_IRQ_SETUP : G4_IRQ_CLEAR)) {
            group->ier = value;
            adc3_irq_update(group);
        }
        break;
    case CFGR:
        if (s->number > 3 || (s->r.cr & START) || value != TIM2_RISE) {
            return MEMTX_ERROR;
        }
        if (s->number != 3 || group->shunt_fault != G4_SHUNT_CONFIG) {
            s->r.cfgr = value;
        }
        break;
    case CR:
        return adc_control(group, s, now, value);
    case SMPR1:
        if ((s->r.cr & START) || (value & ~(7u << (3 * s->channel)))) {
            return MEMTX_ERROR;
        }
        s->r.smpr = value;
        break;
    case SQR1:
        if ((s->r.cr & START) || value != (s->channel << 6)) {
            return MEMTX_ERROR;
        }
        s->r.sqr = value;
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
    STM32G4Converter *external[] = { &s->adc1, &s->adc2, &s->adc3 };

    timer_del(&s->edge);
    timer_del(&s->inject);
    s->ier = 0;
    s->seen_trgo = false;
    for (unsigned i = 0; i < ARRAY_SIZE(external); i++) {
        STM32G4Converter *adc = external[i];

        timer_del(&adc->event);
        memset(&adc->r, 0, sizeof(adc->r));
        adc->r.cfgr = JQDIS;
        adc->r.cr = DEEP;
    }
    if (s->shunt_fault == G4_SHUNT_STALE) {
        s->adc3.r.isr = EOC;
    }
    memset(&s->adc4.r, 0, sizeof(s->adc4.r));
    memset(&s->adc5.r, 0, sizeof(s->adc5.r));
    s->adc4.r.cr = s->adc5.r.cr = DEEP;
    s->ccr = 0;
    s->clocked = false;
    s->ccr12 = 0;
    s->clocked12 = false;
}

static void adc_reset_hold(Object *obj, ResetType type)
{
    adc3_irq_update(STM32G4_ADC(obj));
}

static void adc_gate(void *opaque, int pin, int level)
{
    STM32G4ADC *s = opaque;

    if (pin == 1) {
        s->clocked12 = level != 0;
    } else {
        s->clocked = level != 0;
    }
}

static void adc_init(Object *obj)
{
    STM32G4ADC *s = STM32G4_ADC(obj);
    STM32G4Converter *external[] = { &s->adc1, &s->adc2, &s->adc3 };
    static const unsigned channels[] = { 4, 3, 1 };

    for (unsigned i = 0; i < ARRAY_SIZE(external); i++) {
        STM32G4Converter *adc = external[i];

        adc->group = s;
        adc->number = i + 1;
        adc->channel = channels[i];
        timer_init_ns(&adc->event, QEMU_CLOCK_VIRTUAL, adc_progress, adc);
    }
    s->adc4.number = 4;
    s->adc4.channel = 3;
    s->adc5.number = 5;
    s->adc5.channel = 2;
    s->hclk = qdev_init_clock_in(DEVICE(s), "hclk", NULL, NULL, 0);
    qdev_init_gpio_in(DEVICE(s), adc_gate, 2);
    timer_init_ns(&s->edge, QEMU_CLOCK_VIRTUAL, adc_edge, &s->adc3);
    timer_init_ns(&s->inject, QEMU_CLOCK_VIRTUAL, adc3_inject, s);
    qdev_init_gpio_in_named(DEVICE(s), adc_trgo, "tim2-trgo", 1);
    memory_region_init_io(&s->io, obj, &adc_ops, s, TYPE_STM32G4_ADC, 0x780);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->io);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
}

static void adc_realize(DeviceState *dev, Error **errp)
{
    STM32G4ADC *s = STM32G4_ADC(dev);

    static const unsigned faults[G4_SHUNT_OLD_DATA + 1] = {
        [G4_SHUNT_CAL] = ADC_CAL_STUCK,
        [G4_SHUNT_READY] = ADC_READY_STUCK,
        [G4_SHUNT_OVERRUN] = ADC_SECOND_OVERRUN,
        [G4_SHUNT_EOC] = ADC_EOC_STUCK,
    };

    if (!clock_has_source(s->hclk) || s->shunt_fault >= ARRAY_SIZE(faults) ||
        s->irq_fault > G4_IRQ_CLEAR ||
        s->triplet_fault > G4_TRIO_EARLY_THIRD ||
        s->adc1.first > 4095 || s->adc1.code > 4095 ||
        s->adc1.third > 4095 || s->adc1.fourth > 4095 ||
        s->adc2.first > 4095 || s->adc2.code > 4095 ||
        s->adc2.third > 4095 || s->adc2.fourth > 4095 ||
        s->adc3.first > 4095 || s->adc3.code > 4095 ||
        s->adc3.third > 4095 || s->adc3.fourth > 4095 ||
        s->adc4.first > 4095 || s->adc4.code > 4095 ||
        s->adc5.first > 4095 || s->adc5.code > 4095 ||
        s->adc4.fault == ADC_CLOCK_MISSING ||
        s->adc4.fault > ADC_READY_LATE ||
        s->adc5.fault > ADC_CLOCK_MISSING) {
        error_setg(errp, "Invalid STM32G4 ADC input, fault or clock");
        return;
    }
    if (s->triplet_fault == G4_TRIO_OVERRUN) {
        s->adc2.fault = ADC_SECOND_OVERRUN;
    }
    s->adc3.fault = faults[s->shunt_fault];
}

static void adc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->desc = "STM32G4 ADC regular single conversion subset";
    dc->realize = adc_realize;
    dc->user_creatable = false;
    rc->phases.enter = adc_reset;
    rc->phases.hold = adc_reset_hold;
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
