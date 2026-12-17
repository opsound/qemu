/*
 * C1 startup model for STM32G474CE (RM0440, sections 6, 7, 9, 21, 30, 42, 44).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Implements the reset clock, flash boot mapping, SRAM1, GPIOA/B/C,
 * PWR, clock gates, ADC1-5, TIM2, SPI1 and silent FDCAN2 reception.
 * Keep observations external to the guest (qtest, trace or debugger).
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "hw/adc/stm32g4_adc.h"
#include "hw/core/irq.h"
#include "hw/arm/armv7m.h"
#include "hw/arm/boot.h"
#include "hw/char/stm32l4x5_usart.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/net/stm32g4_fdcan.h"
#include "hw/ssi/as5047p.h"
#include "hw/ssi/stm32g4_spi.h"
#include "hw/timer/stm32g4_tim.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/system.h"
#include "trace.h"

#define TYPE_C1_MACHINE MACHINE_TYPE_NAME("mc-c1")
OBJECT_DECLARE_SIMPLE_TYPE(C1Machine, C1_MACHINE)

#define FLASH_BASE 0x08000000
#define FLASH_SIZE (512 * KiB)
#define SRAM1_BASE 0x20000000
#define SRAM1_SIZE (80 * KiB)
#define RCC_BASE 0x40021000
#define GPIO_BASE 0x48000000
#define PWR_BASE 0x40007000
#define PWR_CR3 0x08
#define PWR_DBDIS BIT(14)
#define HSI_HZ 16000000

#define RCC_CR 0x00
#define RCC_CFGR 0x08
#define RCC_PLLCFGR 0x0c
#define TIM2EN BIT(0)
#define USART2EN BIT(17)
#define FDCANEN BIT(25)
#define RCC_CCIPR 0x88
#define FDCANSEL_PCLK (2u << 24)
#define RCC_AHB2ENR 0x4c
#define RCC_APB1ENR1 0x58
#define PWREN BIT(28)
#define RCC_APB2ENR 0x60
#define SPI1EN BIT(12)
#define RCC_BDCR 0x90
#define BDCR_LSCOEN BIT(24)
#define BDCR_LSE_MASK 0x7u
#define ADC12EN BIT(13)
#define ADC345EN BIT(14)
#define GPIO_MODER 0x00
#define GPIO_PUPDR 0x0c
#define GPIO_IDR 0x10
#define GPIO_ODR 0x14
#define GPIO_BSRR 0x18

#define GPIO_AFRL 0x20
#define PB2 BIT(2)
#define PB2_MODE (3u << 4)
#define PB2_OUT BIT(4)
#define PB13_MODE (3u << 26)
#define PC14 BIT(14)

enum {
    B_NORMAL,
    B_CLOCK_MISSING,
    B_MODE_STUCK,
    B_PULL_PRESENT,
    B_WRONG_OWNER,
};

enum {
    PWR_NORMAL,
    PWR_GATE_MISSING,
    PWR_DBDIS_MISSING,
    PWR_RRS_TOGGLED,
    PWR_GATE_LOST,
    PWR_DBDIS_LOST,
    PWR_GATE_CHANGED,
};

enum {
    SPI_NORMAL,
    SPI_GATE_MISSING,
    SPI_BUSY,
    SPI_OVERRUN,
    SPI_EARLY_RX,
    SPI_CS_HIGH,
    SPI_CS_LOW,
    SPI_DRIVER_LOW,
    SPI_CR2_MISSING,
    SPI_PRELOAD_MISSING,
};

enum {
    CLOCK_NORMAL,
    CLOCK_FLASH_DROP,
    CLOCK_NO_LOCK,
    CLOCK_NO_SWITCH,
    CLOCK_TIMER_HSI,
    CLOCK_BOOST,
};

typedef struct C1Clock {
    MemoryRegion flash;
    Clock *hclk;
    Clock *refclk;
    Clock *timclk;
    QEMUTimer lock;
    QEMUTimer select;
    int64_t switched;
    uint32_t cr;
    uint32_t cfgr;
    uint32_t pll;
    uint32_t acr;
    uint32_t fault;
    bool proof;
} C1Clock;

/*
 * RM0440 table 9 and sections 7.2.7 and 7.4.1-4. Model only HSI16 and one
 * PLL configuration in normal Range 1, unity APB prescalers. Lock and
 * SWS delays are synthetic virtual time, independent of CPU throughput.
 */
static void c1_clock_event(C1Clock *c, const char *event)
{
    unsigned hz = c->cfgr & BIT(3) ? HSI_HZ / 2 * 36 / 2 : HSI_HZ;
    unsigned tim_hz;

    if (c->cfgr & BIT(7)) {
        hz /= 2;
    }
    tim_hz = c->fault == CLOCK_TIMER_HSI ? HSI_HZ : hz;
    clock_update_hz(c->hclk, hz);
    clock_update_hz(c->refclk, hz / 8);
    clock_update_hz(c->timclk, tim_hz);
    trace_stm32g4_c1_clock(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), event,
                            c->cr, c->pll, c->cfgr, c->acr, hz, tim_hz);
}

static void c1_clock_reset(C1Clock *c)
{
    timer_del(&c->lock);
    timer_del(&c->select);
    c->switched = 0;
    c->cr = 0x500;
    c->pll = 0x1000;
    c->cfgr = 5;
    c->acr = 0x40601;
    c1_clock_event(c, "reset");
}

static void c1_pll_lock(void *opaque)
{
    C1Clock *c = opaque;

    c->cr |= BIT(25);
    c1_clock_event(c, "locked");
}

static void c1_pll_select(void *opaque)
{
    C1Clock *c = opaque;

    c->cfgr |= BIT(3);
    c->switched = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    c1_clock_event(c, "switched");
}

static MemTxResult c1_clock_write(C1Clock *c, hwaddr offset, uint64_t value)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (offset == RCC_PLLCFGR) {
        /* HSI16 / M2 * N36 / R2. Enable R separately after lock. */
        if ((c->cr == 0x500 && c->acr == 0x40604 && value == 0x2412) ||
            (c->cr == 0x3000500 && c->cfgr == 5 && value == 0x1002412)) {
            c->pll = value;
            c1_clock_event(c, "pll");
            return MEMTX_OK;
        }
    } else if (offset == RCC_CR) {
        if (c->cr == 0x500 && c->pll == 0x2412 && value == 0x1000500) {
            c->cr = value;
            if (c->fault != CLOCK_NO_LOCK) {
                timer_mod(&c->lock, now + 16000);
            }
            c1_clock_event(c, "enable");
            return MEMTX_OK;
        }
    } else if (offset == RCC_CFGR && c->pll == 0x1002412) {
        if (c->cfgr == 5 && value == 0x85) {
            c->cfgr = value;
            c1_clock_event(c, "divide");
            return MEMTX_OK;
        }
        if (c->cfgr == 0x85 && value == 0x87) {
            c->cfgr = value;
            if (c->fault != CLOCK_NO_SWITCH) {
                timer_mod(&c->select, now + 1000);
            }
            c1_clock_event(c, "select");
            return MEMTX_OK;
        }
        if (c->cfgr == 0x8f && value == 0xf && now - c->switched >= 1000) {
            c->cfgr = value;
            c1_clock_event(c, "full");
            return MEMTX_OK;
        }
    }
    return MEMTX_ERROR;
}

static MemTxResult flash_read(void *opaque, hwaddr offset, uint64_t *data,
                              unsigned size, MemTxAttrs attrs)
{
    C1Clock *c = opaque;

    if (offset) {
        return MEMTX_ERROR;
    }
    *data = c->acr;
    return MEMTX_OK;
}

static MemTxResult flash_write(void *opaque, hwaddr offset, uint64_t value,
                               unsigned size, MemTxAttrs attrs)
{
    C1Clock *c = opaque;

    if (offset || value != 0x40604 || c->cr != 0x500) {
        return MEMTX_ERROR;
    }
    if (c->fault != CLOCK_FLASH_DROP) {
        c->acr = value;
    }
    c1_clock_event(c, "latency");
    return MEMTX_OK;
}

static const MemoryRegionOps flash_ops = {
    .read_with_attrs = flash_read,
    .write_with_attrs = flash_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

typedef struct C1Power {
    MemoryRegion io;
    uint32_t initial_cr3;
    uint32_t fault;
    uint32_t apb;
    uint32_t cr3;
    bool written;
    bool proof;
    uint32_t cr5;
} C1Power;

typedef struct C1Port {
    MemoryRegion io;
    C1Machine *machine;
    uint32_t gate;
    uint32_t moder;
    uint32_t odr;
    uint32_t stuck;
    uint32_t afrl;
    uint32_t pupdr;
} C1Port;

struct C1Machine {
    MachineState parent;
    ARMv7MState armv7m;
    STM32G4ADC adc;
    STM32G4SPI spi;
    STM32G4Tim tim2;
    STM32G4FDCAN fdcan2;
    uint32_t ccipr;
    AS5047PState rotor;
    qemu_irq cs;
    uint32_t spi_fault;
    uint32_t apb2;
    bool cs_preloaded;
    bool driver_low;
    MemoryRegion flash;
    MemoryRegion alias;
    MemoryRegion sram;
    MemoryRegion *usart2;
    bool experiment;
    MemoryRegion rcc;
    C1Clock clk;
    C1Power power;
    C1Port a;
    C1Port b;
    C1Port c;
    uint32_t b_fault;
    uint32_t nfault_low;
    uint32_t nfault_us;
    int64_t enable_low_ns;
    uint32_t ahb2enr;
    uint32_t bdcr;
};

/*
 * RM0440 sections 6.4.3 and 7.4.17. The board firmware only enables
 * PWR and disables the UCPD dead battery pull-downs. Trace the digital
 * control state, without inferring voltage or the CAN transceiver state.
 */
static void power_observe(C1Power *p)
{
    trace_stm32g4_c1_power(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                           p->apb, p->cr3);
}

static MemTxResult power_read(void *opaque, hwaddr offset, uint64_t *data,
                              unsigned size, MemTxAttrs attrs)
{
    C1Power *p = opaque;

    if (!(p->apb & PWREN)) {
        return MEMTX_ERROR;
    }
    if (p->proof && offset != PWR_CR3) {
        switch (offset) {
        case 0: /* CR1, Range 1 */
            *data = 0x200;
            break;
        case 0x14: /* SR2, regulator ready */
            *data = 0;
            break;
        case 0x80: /* CR5, R1MODE retained across system reset */
            *data = p->cr5;
            break;
        default:
            return MEMTX_ERROR;
        }
        return MEMTX_OK;
    }
    if (offset != PWR_CR3) {
        return MEMTX_ERROR;
    }
    *data = p->cr3;
    /* Lose state after the first post-write read, before a later recheck. */
    if (p->written) {
        p->written = false;
        if (p->fault == PWR_GATE_LOST) {
            p->apb &= ~PWREN;
            power_observe(p);
        } else if (p->fault == PWR_DBDIS_LOST) {
            p->cr3 &= ~PWR_DBDIS;
            power_observe(p);
        }
    }
    return MEMTX_OK;
}

static MemTxResult power_write(void *opaque, hwaddr offset, uint64_t value,
                               unsigned size, MemTxAttrs attrs)
{
    C1Power *p = opaque;

    if (offset != PWR_CR3 || !(p->apb & PWREN) ||
        value != (p->cr3 | PWR_DBDIS)) {
        return MEMTX_ERROR;
    }
    if (p->fault != PWR_DBDIS_MISSING) {
        p->cr3 = value;
    }
    if (p->fault == PWR_RRS_TOGGLED) {
        p->cr3 ^= BIT(8);
    }
    p->written = true;
    power_observe(p);
    return MEMTX_OK;
}

static const MemoryRegionOps power_ops = {
    .read_with_attrs = power_read,
    .write_with_attrs = power_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void tim2_gate(C1Machine *s, bool enable)
{
    if (enable) {
        s->power.apb |= TIM2EN;
    } else {
        s->power.apb &= ~TIM2EN;
    }
    power_observe(&s->power);
    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->tim2), 0), enable);
}

static MemTxResult rcc_read(void *opaque, hwaddr offset, uint64_t *data,
                            unsigned size, MemTxAttrs attrs)
{
    C1Machine *s = opaque;

    switch (offset) {
    case RCC_CR:
    case RCC_PLLCFGR:
        if (!s->clk.proof) {
            return MEMTX_ERROR;
        }
        *data = offset == RCC_CR ? s->clk.cr : s->clk.pll;
        break;
    case RCC_CFGR:
        if (s->clk.proof) {
            *data = s->clk.cfgr;
            break;
        }
        /* Keep FDCAN2 and TIM2 clock challenges independent. */
        if (s->fdcan2.r.connected || (s->power.apb & FDCANEN)) {
            if (s->fdcan2.fault == G4_FDCAN_PRECLOCKED &&
                !(s->power.apb & FDCANEN)) {
                s->power.apb |= FDCANEN;
                power_observe(&s->power);
            }
            *data = s->fdcan2.fault == G4_FDCAN_DIVIDED ? 0x405 : 5;
            break;
        }
        /* HSI16, undivided. Inject a prior owner at timer handoff. */
        if (s->tim2.fault == G4_TIM_PRECLOCKED && !(s->power.apb & TIM2EN)) {
            tim2_gate(s, true);
        }
        *data = s->tim2.fault == G4_TIM_DIVIDED ? 0x405 : 5;
        break;
    case RCC_AHB2ENR:
        *data = s->ahb2enr;
        break;
    case RCC_APB1ENR1:
        if (s->adc.shunt_fault == G4_SHUNT_GATE && s->adc.adc3.r.count &&
            (s->power.apb & TIM2EN) && !s->adc.adc3.r.isr) {
            tim2_gate(s, false);
        }
        if (s->tim2.fault == G4_TIM_LOST_GATE &&
            (s->power.apb & TIM2EN) && s->tim2.r.due &&
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) >= s->tim2.r.due) {
            tim2_gate(s, false);
        }
        *data = s->power.apb;
        break;
    case RCC_APB2ENR:
        *data = s->apb2;
        break;
    case RCC_CCIPR:
        *data = s->ccipr;
        break;
    case RCC_BDCR:
        *data = s->bdcr;
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static MemTxResult rcc_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size, MemTxAttrs attrs)
{
    C1Machine *s = opaque;

    if (s->clk.proof && offset <= RCC_PLLCFGR) {
        return c1_clock_write(&s->clk, offset, value);
    }
    if (offset == RCC_APB2ENR) {
        if (value != SPI1EN || (s->clk.proof && s->clk.cfgr != 0xf)) {
            return MEMTX_ERROR;
        }
        if (s->spi_fault != SPI_GATE_MISSING) {
            s->apb2 = value;
            qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->spi), 0), 1);
        }
        return MEMTX_OK;
    }
    if (offset == RCC_CCIPR) {
        if ((s->power.apb & FDCANEN) || (value && value != FDCANSEL_PCLK)) {
            return MEMTX_ERROR;
        }
        s->ccipr = value;
        return MEMTX_OK;
    }
    if (offset == RCC_APB1ENR1) {
        if (value == (s->power.apb ^ FDCANEN)) {
            if (s->ccipr != FDCANSEL_PCLK) {
                return MEMTX_ERROR;
            }
            s->power.apb = value;
            power_observe(&s->power);
            qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->fdcan2), 0),
                         (value & FDCANEN) != 0);
            return MEMTX_OK;
        }
        if (s->usart2 && value == (s->power.apb | USART2EN)) {
            s->power.apb = value;
            memory_region_set_enabled(s->usart2, true);
            return MEMTX_OK;
        }
        if ((s->power.apb & PWREN) && !(s->power.apb & TIM2EN) &&
            value == (s->power.apb | TIM2EN)) {
            if (s->clk.proof && s->clk.cfgr != 0xf) {
                return MEMTX_ERROR;
            }
            if (s->tim2.fault != G4_TIM_NO_GATE) {
                tim2_gate(s, true);
            }
            return MEMTX_OK;
        }
        if (value != (s->power.apb | PWREN)) {
            return MEMTX_ERROR;
        }
        if (s->power.fault != PWR_GATE_MISSING) {
            s->power.apb = value;
        }
        if (s->power.fault == PWR_GATE_CHANGED) {
            s->power.apb ^= BIT(0);
        }
        power_observe(&s->power);
        return MEMTX_OK;
    }
    if (offset != RCC_AHB2ENR || (value & ~(0x7u | ADC345EN | ADC12EN))) {
        return MEMTX_ERROR;
    }
    if (s->clk.proof && (value & (ADC345EN | ADC12EN)) &&
        s->clk.cfgr != 0xf) {
        return MEMTX_ERROR;
    }
    if (s->adc.triplet_fault == G4_TRIO_GATE) {
        value &= ~ADC12EN;
    }
    if (s->adc.adc5.fault == ADC_CLOCK_MISSING) {
        value &= ~ADC345EN;
    }
    if (s->b_fault == B_CLOCK_MISSING) {
        value &= ~BIT(1);
    }
    s->ahb2enr = value;
    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->adc), 0),
                 (value & ADC345EN) != 0);
    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->adc), 1),
                 (value & ADC12EN) != 0);
    return MEMTX_OK;
}

static const MemoryRegionOps rcc_ops = {
    .read_with_attrs = rcc_read,
    .write_with_attrs = rcc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* Ports default to push-pull. Only general-purpose outputs drive here. */
static uint32_t gpio_outputs(C1Port *p)
{
    uint32_t driven = 0;

    for (int i = 0; i < 16; i++) {
        if (extract32(p->moder, 2 * i, 2) == 1) {
            driven |= BIT(i);
        }
    }
    return driven;
}

/*
 * A retained alternate owner can invalidate a GPIO-only observation even
 * when ODR and IDR both read low (RM0440 7.2.15, ES0430 2.2.5). Report
 * uncertain ownership separately. No oscillator waveform is synthesized.
 */
static uint32_t gpio_contested(C1Port *p)
{
    uint32_t bdcr = p->machine->bdcr;

    if (p->gate == BIT(0) && (bdcr & BDCR_LSCOEN)) {
        return BIT(2);
    }
    if (p->gate == BIT(2) && (bdcr & BDCR_LSE_MASK)) {
        return BIT(14) | BIT(15);
    }
    return 0;
}

static uint32_t gpio_input(C1Port *p)
{
    /* A disputed pad may read low. The stuck mask can force a high. */
    return ((p->odr & ~gpio_contested(p)) | p->stuck) & gpio_outputs(p);
}

static void gpio_observe(C1Port *p)
{
    uint32_t outputs = gpio_outputs(p);

    C1Machine *s = p->machine;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t owned = outputs & ~gpio_contested(p);
    uint32_t input = gpio_input(p);

    if (p == &s->c && (owned & PC14) && !(input & PC14) &&
        s->enable_low_ns < 0) {
        s->enable_low_ns = now;
    }
    trace_stm32g4_c1_pads(now, p->gate, owned, gpio_contested(p),
                          p->odr & outputs, input);
}

/* PB2 selects the external encoder. An undriven pad has no valid level. */
static bool cs_high(C1Machine *s)
{
    if ((s->b.moder & PB2_MODE) != PB2_OUT || s->spi_fault == SPI_CS_LOW) {
        return false;
    }
    return (s->b.odr & PB2) || s->spi_fault == SPI_CS_HIGH;
}

static void rotor_pins(C1Machine *s)
{
    bool driven = (s->b.moder & PB2_MODE) == PB2_OUT;
    bool request = s->b.odr & PB2;
    bool high = cs_high(s);
    bool ready = driven && (s->power.cr3 & PWR_DBDIS) && !s->b.pupdr &&
        extract32(s->b.afrl, 16, 4) == 5 && s->a.afrl == 0x50500000 &&
        extract32(s->b.moder, 8, 2) == 2 &&
        extract32(s->a.moder, 10, 2) == 2 &&
        extract32(s->a.moder, 14, 2) == 2;

    trace_stm32g4_c1_cs(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                        driven, request, high, ready);
    if (driven && !request && s->spi_fault == SPI_DRIVER_LOW) {
        s->driver_low = true;
    }
    qemu_set_irq(s->cs, !driven || high);
    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->spi), 1), ready && !high);
}

/*
 * PB13 sees the external pull-up unless the open-drain driver sinks
 * current. A high level also models a disconnected driver. The optional
 * low interval is relative to the first observed low drive on PC14.
 * PB2 is the only other modeled digital input on port B.
 */
static MemTxResult gpio_b_read(C1Machine *s, hwaddr offset, uint64_t *data)
{
    switch (offset) {
    case GPIO_MODER:
        *data = s->b.moder;
        if (s->adc.seen_trgo && s->adc.shunt_fault == G4_SHUNT_MODE) {
            *data &= ~(3u << 2);
        }
        break;
    case GPIO_PUPDR:
        *data = s->b.pupdr | (s->b_fault == B_PULL_PRESENT ? BIT(26) : 0);
        if (s->adc.seen_trgo && s->adc.shunt_fault == G4_SHUNT_PULL) {
            *data |= BIT(2);
        }
        break;
    case GPIO_AFRL:
        *data = s->b.afrl;
        break;
    case GPIO_ODR:
        *data = s->b.odr;
        break;
    case GPIO_IDR: {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        bool low = s->nfault_low || s->driver_low ||
                   (s->adc.shunt_fault == G4_SHUNT_NFAULT &&
                    s->adc.adc3.r.count == 2) ||
                   (s->enable_low_ns >= 0 &&
                    now - s->enable_low_ns < (int64_t)s->nfault_us * 1000);

        *data = low || (s->b.moder & PB13_MODE) ? 0 : BIT(13);
        if (cs_high(s)) {
            *data |= PB2;
        }
        trace_stm32g4_c1_nfault(s->enable_low_ns, now, low);
        break;
    }
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static MemTxResult gpio_read(void *opaque, hwaddr offset, uint64_t *data,
                             unsigned size, MemTxAttrs attrs)
{
    C1Port *p = opaque;

    if (!(p->machine->ahb2enr & p->gate)) {
        return MEMTX_ERROR;
    }
    if (p == &p->machine->b) {
        return gpio_b_read(p->machine, offset, data);
    }
    switch (offset) {
    case GPIO_AFRL:
        if (p != &p->machine->a) {
            return MEMTX_ERROR;
        }
        *data = p->afrl;
        break;
    case GPIO_PUPDR:
        if (p != &p->machine->a) {
            return MEMTX_ERROR;
        }
        *data = p->pupdr;
        break;
    case GPIO_MODER:
        *data = p->moder;
        break;
    case GPIO_ODR:
        *data = p->odr;
        break;
    case GPIO_IDR:
        *data = gpio_input(p);
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static void fdcan_pins(C1Machine *s)
{
    bool connected = extract32(s->b.moder, 10, 2) == 2 &&
                     extract32(s->b.afrl, 20, 4) == 9;

    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->fdcan2), 1), connected);
}

static MemTxResult gpio_b_write(C1Machine *s, hwaddr offset, uint32_t value)
{
    C1Port *p = &s->b;

    switch (offset) {
    case GPIO_MODER:
        if ((p->moder ^ value) == BIT(10) && (value & BIT(11))) {
            /* PB5 only. Leave the PB6 TX pin in its reset state. */
            p->moder = value;
            fdcan_pins(s);
            return MEMTX_OK;
        }
        if (value == (p->moder & ~PB13_MODE)) {
            if (s->b_fault != B_MODE_STUCK) {
                p->moder = value;
            }
            return MEMTX_OK;
        }
        if (value != ((p->moder & ~PB2_MODE) | PB2_OUT)) {
            return MEMTX_ERROR;
        }
        p->moder = value;
        break;
    case GPIO_BSRR:
        if (value != PB2 && value != (PB2 << 16)) {
            return MEMTX_ERROR;
        }
        if (s->cs_preloaded || s->spi_fault != SPI_PRELOAD_MISSING) {
            p->odr = value & PB2;
        }
        s->cs_preloaded = true;
        break;
    case GPIO_PUPDR:
        if (value) {
            return MEMTX_ERROR;
        }
        p->pupdr = value;
        break;
    case GPIO_AFRL:
        if ((p->afrl ^ value) == 0x00900000 &&
            (value == 0x00950000 || value == 0x00050000)) {
            p->afrl = value;
            fdcan_pins(s);
            return MEMTX_OK;
        }
        if (value != 0x00050000) {
            return MEMTX_ERROR;
        }
        p->afrl = value;
        break;
    default:
        return MEMTX_ERROR;
    }
    rotor_pins(s);
    return MEMTX_OK;
}

static MemTxResult gpio_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size, MemTxAttrs attrs)
{
    C1Port *p = opaque;

    if (!(p->machine->ahb2enr & p->gate)) {
        return MEMTX_ERROR;
    }
    if (p == &p->machine->b) {
        return gpio_b_write(p->machine, offset, value);
    }
    switch (offset) {
    case GPIO_AFRL:
        if (p != &p->machine->a || value != 0x50500000) {
            return MEMTX_ERROR;
        }
        p->afrl = value;
        rotor_pins(p->machine);
        return MEMTX_OK;
    case GPIO_MODER:
        p->moder = value;
        if (p == &p->machine->a && p->machine->cs_preloaded) {
            rotor_pins(p->machine);
        }
        break;
    case GPIO_ODR:
        p->odr = value & 0xffff;
        break;
    case GPIO_BSRR:
        /* RM0440: simultaneous set and reset gives priority to set. */
        p->odr = (p->odr & ~(value >> 16)) | (value & 0xffff);
        break;
    default:
        return MEMTX_ERROR;
    }
    gpio_observe(p);
    return MEMTX_OK;
}

static const MemoryRegionOps gpio_ops = {
    .read_with_attrs = gpio_read,
    .write_with_attrs = gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void c1_reset(void *opaque)
{
    C1Machine *s = opaque;

    /* System reset leaves the backup domain and external faults intact. */
    if (s->clk.proof) {
        c1_clock_reset(&s->clk);
    }
    s->ahb2enr = 0;
    s->apb2 = 0;
    s->ccipr = 0;
    s->cs_preloaded = false;
    s->driver_low = false;
    s->b.odr = 0;
    s->a.pupdr = 0x64000000;
    s->b.pupdr = 0x100;
    s->a.afrl = s->b.afrl = 0;
    s->power.apb = 0x400;
    if (s->usart2) {
        memory_region_set_enabled(s->usart2, false);
    }
    s->power.cr3 = s->power.initial_cr3;
    s->power.written = false;
    power_observe(&s->power);
    s->enable_low_ns = -1;
    s->a.moder = 0xabffffff;
    s->b.moder = 0xfffffebf;
    if (s->b_fault == B_WRONG_OWNER) {
        s->b.moder &= ~BIT(26);
    }
    s->c.moder = 0xffffffff;
    s->a.odr = s->c.odr = 0;
    gpio_observe(&s->a);
    gpio_observe(&s->c);
}

static void port_init(C1Machine *s, C1Port *p, const char *name, int n)
{
    p->machine = s;
    p->gate = BIT(n);
    memory_region_init_io(&p->io, OBJECT(s), &gpio_ops, p, name, 0x400);
    memory_region_add_subregion(get_system_memory(), GPIO_BASE + n * 0x400,
                                &p->io);
}

static void c1_init(MachineState *machine)
{
    C1Machine *s = C1_MACHINE(machine);
    MemoryRegion *mem = get_system_memory();
    DeviceState *arm;
    Clock *hclk = clock_new(OBJECT(s), "HCLK");
    Clock *refclk = clock_new(OBJECT(s), "REFCLK");

    switch (s->spi_fault) {
    case SPI_BUSY:
        s->spi.fault = G4_SPI_BUSY;
        break;
    case SPI_OVERRUN:
        s->spi.fault = G4_SPI_OVERRUN;
        break;
    case SPI_EARLY_RX:
        s->spi.fault = G4_SPI_EARLY;
        break;
    case SPI_CR2_MISSING:
        s->spi.fault = G4_SPI_DROP_CR2;
        break;
    default:
        if (s->spi_fault > SPI_PRELOAD_MISSING) {
            error_report("Invalid C1 SPI fault");
            exit(EXIT_FAILURE);
        }
    }
    if (s->power.fault > PWR_GATE_CHANGED) {
        error_report("Invalid C1 power fault");
        exit(EXIT_FAILURE);
    }
    if (s->b_fault > B_WRONG_OWNER || s->nfault_low > 1) {
        error_report("Invalid C1 GPIOB or nFAULT input");
        exit(EXIT_FAILURE);
    }
    if (s->clk.fault > CLOCK_BOOST || (s->clk.fault && !s->clk.proof) ||
        s->rotor.stale > 1 || (s->rotor.stale && !s->clk.proof) ||
        (s->clk.proof && s->experiment)) {
        error_report("Invalid C1 clock proof configuration");
        exit(EXIT_FAILURE);
    }
    if (s->clk.proof) {
        s->clk.hclk = hclk;
        s->clk.refclk = refclk;
        s->clk.timclk = clock_new(OBJECT(s), "TIMCLK");
        clock_set_hz(s->clk.timclk, HSI_HZ);
        timer_init_ns(&s->clk.lock, QEMU_CLOCK_VIRTUAL, c1_pll_lock, &s->clk);
        timer_init_ns(&s->clk.select, QEMU_CLOCK_VIRTUAL, c1_pll_select,
                      &s->clk);
        memory_region_init_io(&s->clk.flash, OBJECT(s), &flash_ops, &s->clk,
                              "c1.flash.acr", 0x400);
        memory_region_add_subregion(mem, 0x40022000, &s->clk.flash);
        s->power.proof = true;
        s->power.cr5 = s->clk.fault == CLOCK_BOOST ? 0 : BIT(8);
        s->tim2.periodic = true;
        s->adc.div4 = true;
        s->spi.div32 = true;
        s->rotor.timed = true;
    } else {
        s->clk.timclk = hclk;
    }
    clock_set_hz(hclk, HSI_HZ);
    clock_set_hz(refclk, HSI_HZ / 8);

    memory_region_init_rom(&s->flash, NULL, "c1.flash", FLASH_SIZE,
                           &error_fatal);
    memset(memory_region_get_ram_ptr(&s->flash), 0xff, FLASH_SIZE);
    memory_region_add_subregion(mem, FLASH_BASE, &s->flash);
    memory_region_init_alias(&s->alias, OBJECT(s), "c1.boot", &s->flash, 0,
                             FLASH_SIZE);
    memory_region_add_subregion(mem, 0, &s->alias);
    if (machine->ram) {
        if (memory_region_size(machine->ram) != SRAM1_SIZE) {
            error_report("C1 requires exactly 80 KiB of SRAM1");
            exit(EXIT_FAILURE);
        }
        if (!s->experiment) {
            error_report("A C1 SRAM1 backend requires experiment=on");
            exit(EXIT_FAILURE);
        }
        memory_region_add_subregion(mem, SRAM1_BASE, machine->ram);
    } else {
        memory_region_init_ram(&s->sram, NULL, "c1.sram1", SRAM1_SIZE,
                               &error_fatal);
        memory_region_add_subregion(mem, SRAM1_BASE, &s->sram);
    }
    memory_region_init_io(&s->rcc, OBJECT(s), &rcc_ops, s, "c1.rcc", 0x400);
    memory_region_add_subregion(mem, RCC_BASE, &s->rcc);
    memory_region_init_io(&s->power.io, OBJECT(s), &power_ops, &s->power,
                          "c1.pwr", 0x400);
    memory_region_add_subregion(mem, PWR_BASE, &s->power.io);
    port_init(s, &s->a, "c1.gpioa", 0);
    port_init(s, &s->b, "c1.gpiob", 1);
    port_init(s, &s->c, "c1.gpioc", 2);
    qdev_connect_clock_in(DEVICE(&s->fdcan2), "pclk", hclk);
    sysbus_realize(SYS_BUS_DEVICE(&s->fdcan2), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->fdcan2), 0, 0x40006800);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->fdcan2), 1, 0x4000a750);
    s->tim2.drop_psc = s->adc.triplet_fault == G4_TRIO_PSC;
    s->tim2.skip_reload = s->adc.triplet_fault == G4_TRIO_RELOAD;
    qdev_connect_clock_in(DEVICE(&s->tim2), "timclk", s->clk.timclk);
    sysbus_realize(SYS_BUS_DEVICE(&s->tim2), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->tim2), 0, 0x40000000);
    qdev_connect_clock_in(DEVICE(&s->spi), "pclk", hclk);
    sysbus_realize(SYS_BUS_DEVICE(&s->spi), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->spi), 0, 0x40013000);
    qdev_realize(DEVICE(&s->rotor), BUS(s->spi.bus), &error_fatal);
    s->cs = qdev_get_gpio_in_named(DEVICE(&s->rotor), SSI_GPIO_CS, 0);
    qdev_connect_clock_in(DEVICE(&s->adc), "hclk", hclk);
    sysbus_realize(SYS_BUS_DEVICE(&s->adc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->adc), 0, 0x50000000);
    qdev_connect_gpio_out_named(DEVICE(&s->tim2), "trgo", 0,
        qdev_get_gpio_in_named(DEVICE(&s->adc), "tim2-trgo", 0));

    object_initialize_child(OBJECT(s), "armv7m", &s->armv7m, TYPE_ARMV7M);
    arm = DEVICE(&s->armv7m);
    qdev_prop_set_uint32(arm, "num-irq", 102);
    qdev_prop_set_uint8(arm, "num-prio-bits", 4);
    qdev_prop_set_uint32(arm, "mpu-ns-regions", 8);
    qdev_prop_set_string(arm, "cpu-type", machine->cpu_type);
    qdev_prop_set_bit(arm, "enable-bitband", true);
    qdev_connect_clock_in(arm, "cpuclk", hclk);
    qdev_connect_clock_in(arm, "refclk", refclk);
    object_property_set_link(OBJECT(arm), "memory", OBJECT(mem), &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(arm), &error_fatal);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->adc), 0, qdev_get_gpio_in(arm, 47));

    /*
     * Optional test connection. The L4 and G4 share the basic USART
     * register layout. Model neither pin routing nor line timing.
     */
    if (s->experiment) {
        DeviceState *dev = qdev_new(TYPE_STM32L4X5_USART);
        SysBusDevice *bus = SYS_BUS_DEVICE(dev);

        qdev_prop_set_chr(dev, "chardev", serial_hd(0));
        qdev_connect_clock_in(dev, "clk", hclk);
        sysbus_realize_and_unref(bus, &error_fatal);
        s->usart2 = sysbus_mmio_get_region(bus, 0);
        memory_region_set_enabled(s->usart2, false);
        sysbus_mmio_map(bus, 0, 0x40004400);
        sysbus_connect_irq(bus, 0, qdev_get_gpio_in(arm, 38));
    }

    qemu_register_reset(c1_reset, s);
    armv7m_load_kernel(s->armv7m.cpu, machine->kernel_filename, FLASH_BASE,
                       FLASH_SIZE);
}

static bool c1_get_clock_proof(Object *obj, Error **errp)
{
    return C1_MACHINE(obj)->clk.proof;
}

static void c1_set_clock_proof(Object *obj, bool enable, Error **errp)
{
    C1_MACHINE(obj)->clk.proof = enable;
}

static bool c1_get_experiment(Object *obj, Error **errp)
{
    return C1_MACHINE(obj)->experiment;
}

static void c1_set_experiment(Object *obj, bool enable, Error **errp)
{
    C1_MACHINE(obj)->experiment = enable;
}

static void c1_instance_init(Object *obj)
{
    C1Machine *s = C1_MACHINE(obj);

    object_property_add_bool(obj, "clock-proof", c1_get_clock_proof,
                             c1_set_clock_proof);
    object_property_add_uint32_ptr(obj, "clock-fault", &s->clk.fault,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_bool(obj, "experiment", c1_get_experiment,
                             c1_set_experiment);
    object_initialize_child(obj, "fdcan2", &s->fdcan2, TYPE_STM32G4_FDCAN);
    object_property_add_uint32_ptr(obj, "fdcan-generation",
                                   &s->fdcan2.generation,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "fdcan-id", &s->fdcan2.id,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "fdcan-dlc", &s->fdcan2.dlc,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "fdcan-fault", &s->fdcan2.fault,
                                   OBJ_PROP_FLAG_READWRITE);
    for (int i = 0; i < ARRAY_SIZE(s->fdcan2.data); i++) {
        g_autofree char *name = g_strdup_printf("fdcan-data%d", i);
        object_property_add_uint32_ptr(obj, name, &s->fdcan2.data[i],
                                       OBJ_PROP_FLAG_READWRITE);
    }
    object_initialize_child(obj, "tim2", &s->tim2, TYPE_STM32G4_TIM);
    object_property_add_uint32_ptr(obj, "timer-fault", &s->tim2.fault,
                                   OBJ_PROP_FLAG_READWRITE);
    object_initialize_child(obj, "spi1", &s->spi, TYPE_STM32G4_SPI);
    object_initialize_child(obj, "rotor", &s->rotor, TYPE_AS5047P);
    s->rotor.angle = 0x1234;
    s->rotor.diag = 0x180;
    s->rotor.diag2 = 0x181;
    s->spi.frame = 1;
    object_property_add_uint32_ptr(obj, "rotor-angle", &s->rotor.angle,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "rotor-stale", &s->rotor.stale,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "rotor-diag", &s->rotor.diag,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "rotor-diag2", &s->rotor.diag2,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "rotor-frame", &s->rotor.replace_frame,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "rotor-rx", &s->rotor.replace_word,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "spi-fault", &s->spi_fault,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "spi-frame", &s->spi.frame,
                                   OBJ_PROP_FLAG_READWRITE);
    object_initialize_child(obj, "adc", &s->adc, TYPE_STM32G4_ADC);
    object_property_add_uint32_ptr(obj, "triplet-fault", &s->adc.triplet_fault,
                                   OBJ_PROP_FLAG_READWRITE);
    s->adc.adc1.first = 3071;
    s->adc.adc1.code = 1023;
    s->adc.adc1.third = 2053;
    s->adc.adc1.fourth = 2050;
    s->adc.adc2.first = 511;
    s->adc.adc2.code = 3072;
    s->adc.adc2.third = 2040;
    s->adc.adc2.fourth = 2055;
    s->adc.adc3.third = 2051;
    s->adc.adc3.fourth = 2039;
    object_property_add_uint32_ptr(obj, "adc1-third", &s->adc.adc1.third,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc1-fourth", &s->adc.adc1.fourth,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc2-third", &s->adc.adc2.third,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc2-fourth", &s->adc.adc2.fourth,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc3-third", &s->adc.adc3.third,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc3-fourth", &s->adc.adc3.fourth,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc1-code", &s->adc.adc1.code,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc1-first", &s->adc.adc1.first,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc2-code", &s->adc.adc2.code,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc2-first", &s->adc.adc2.first,
                                   OBJ_PROP_FLAG_READWRITE);
    s->adc.adc3.code = 2048;
    s->adc.adc3.first = 4095;
    object_property_add_uint32_ptr(obj, "adc3-code", &s->adc.adc3.code,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc3-first", &s->adc.adc3.first,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc3-fault", &s->adc.shunt_fault,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc3-irq-fault", &s->adc.irq_fault,
                                   OBJ_PROP_FLAG_READWRITE);
    s->adc.adc4.code = 719;
    s->adc.adc4.first = 4095;
    object_property_add_uint32_ptr(obj, "adc4-code", &s->adc.adc4.code,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc4-first", &s->adc.adc4.first,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc4-fault", &s->adc.adc4.fault,
                                   OBJ_PROP_FLAG_READWRITE);
    s->adc.adc5.code = 1337;
    s->adc.adc5.first = 4095;
    object_property_add_uint32_ptr(obj, "adc-code", &s->adc.adc5.code,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc-first", &s->adc.adc5.first,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc-fault", &s->adc.adc5.fault,
                                   OBJ_PROP_FLAG_READWRITE);
    s->power.initial_cr3 = 0x8000;
    object_property_add_uint32_ptr(obj, "pwr-cr3", &s->power.initial_cr3,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "pwr-fault", &s->power.fault,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "nfault-low", &s->nfault_low,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "nfault-us", &s->nfault_us,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "gpiob-fault", &s->b_fault,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "bdcr", &s->bdcr,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "gpioa-stuck-high", &s->a.stuck,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "gpioc-stuck-high", &s->c.stuck,
                                   OBJ_PROP_FLAG_READWRITE);
}

static void c1_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    static const char * const cpus[] = {
        ARM_CPU_TYPE_NAME("cortex-m4"), NULL
    };

    mc->desc = "C1 (STM32G474CE, reset, GPIO, ADC1-5, TIM2, SPI1, FDCAN2)";
    mc->init = c1_init;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-m4");
    mc->valid_cpu_types = cpus;
}

static const TypeInfo c1_info = {
    .name = TYPE_C1_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(C1Machine),
    .instance_init = c1_instance_init,
    .class_init = c1_class_init,
};

static void c1_register_types(void)
{
    type_register_static(&c1_info);
}

type_init(c1_register_types);
