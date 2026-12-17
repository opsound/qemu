/*
 * Makerbase MKS XDrive MINI V1.0, STM32F405RG at reset HSI (RM0090).
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The upstream F405 map and F2xx USART also apply here. The complete SoC
 * hardwires its RAM and serial backends and does not model these GPIOs.
 * Keep normal flash boot separate from the optional experiment link.
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/arm/boot.h"
#include "hw/arm/stm32f405_soc.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/irq.h"
#include "hw/ssi/as5047p.h"
#include "hw/ssi/stm32f405_spi.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/system.h"
#include "trace.h"

#define TYPE_XDRIVE_MINI MACHINE_TYPE_NAME("mc-xdrive-mini")
OBJECT_DECLARE_SIMPLE_TYPE(XDriveMini, XDRIVE_MINI)

#define HSI_HZ 16000000
#define RCC_AHB1ENR 0x30
#define RCC_APB1RSTR 0x20
#define RCC_APB1ENR 0x40
#define RCC_APB2ENR 0x44
#define CCMDATARAMEN BIT(20)
#define USART2EN BIT(17)
#define SPI3EN BIT(15)
#define ADC1EN BIT(8)
#define ADC_ADON BIT(0)
#define ADC_SWSTART BIT(30)
#define ADC_EOC BIT(1)
#define ADC_STRT BIT(4)

typedef struct MiniAdc {
    MemoryRegion io;
    QEMUTimer timer;
    uint16_t bus, temp, missing;
    uint32_t sr, smpr1, smpr2, channel, data, sample;
    int64_t ready;
    bool enabled, busy;
} MiniAdc;

typedef struct MiniPort {
    MemoryRegion io;
    XDriveMini *board;
    unsigned index;
    uint32_t mode, type, latch, speed, afrh;
} MiniPort;

struct XDriveMini {
    MachineState parent_obj;
    ARMv7MState arm;
    MemoryRegion flash, boot, sram, ccm, rcc;
    MiniPort ports[3];
    MiniAdc adc;
    STM32F405SPI spi;
    AS5047PState rotor;
    qemu_irq cs;
    QEMUTimer edge;
    uint32_t cs_ns;
    bool high;
    uint32_t ahb, apb;
    uint16_t stuck;
    bool experiment;
    MemoryRegion *uart;
};

static int64_t mini_time(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

/*
 * Only GPIO outputs drive pads here. Alternate functions and external
 * pull networks are outside this model. Undriven is distinct from low.
 */
static uint32_t mini_pads(MiniPort *p, bool trace)
{
    uint32_t driven = 0;
    uint32_t pad;

    for (unsigned i = 0; i < 16; i++) {
        if (((p->mode >> (2 * i)) & 3) == 1) {
            driven |= BIT(i);
        }
    }
    driven &= ~(p->type & p->latch);
    pad = driven & p->latch;
    if (p->index == 1) {
        pad |= p->board->stuck;
    }
    if (trace) {
        trace_stm32f405_mini_gpio(mini_time(), p->index, p->mode, p->type,
                                  p->latch, driven, pad);
    }
    return pad;
}

static void mini_edge(void *opaque)
{
    XDriveMini *s = opaque;

    s->spi.selected = !s->high;
    trace_stm32f405_mini_cs(mini_time(), s->high);
    qemu_set_irq(s->cs, s->high);
}

static void mini_route(XDriveMini *s)
{
    MiniPort *a = &s->ports[0];
    MiniPort *c = &s->ports[2];
    bool high = (a->mode >> 30) != 1 || (a->latch & BIT(15));

    /* Connect PC10..12 only as AF6, with the driver deselected. */
    s->spi.connected = (c->afrh & 0xfff00) == 0x66600 &&
                       (c->mode & 0xff00000) == 0x6a00000 &&
                       (mini_pads(c, false) & BIT(13)) &&
                       !(mini_pads(&s->ports[1], false) & BIT(12));
    if (s->high != high) {
        s->high = high;
        /* Explicit propagation assumption, independent of PA15 readback. */
        if (s->cs_ns) {
            timer_mod(&s->edge, mini_time() + s->cs_ns);
        } else {
            mini_edge(s);
        }
    }
}

static uint64_t mini_gpio_read(void *opaque, hwaddr addr, unsigned size)
{
    MiniPort *p = opaque;

    if (p->board->ahb & BIT(p->index)) {
        switch (addr) {
        case 0x00:
            return p->mode;
        case 0x04:
            return p->type;
        case 0x08:
            return p->speed;
        case 0x24:
            return p->afrh;
        case 0x10:
            return mini_pads(p, false);
        case 0x14:
            return p->latch;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "MINI GPIO%u invalid read +0x%"
                  HWADDR_PRIx "\n", p->index, addr);
    return 0;
}

static void mini_gpio_write(void *opaque, hwaddr addr, uint64_t value,
                            unsigned size)
{
    MiniPort *p = opaque;

    if (p->board->ahb & BIT(p->index)) {
        switch (addr) {
        case 0x00:
            p->mode = value;
            break;
        case 0x04:
            p->type = value & 0xffff;
            break;
        case 0x08:
            p->speed = value;
            break;
        case 0x24:
            p->afrh = value;
            break;
        case 0x14:
            p->latch = value & 0xffff;
            break;
        case 0x18:
            /* BSRR set takes priority over reset for the same bit. */
            p->latch = (p->latch & ~(value >> 16)) | (value & 0xffff);
            break;
        default:
            goto invalid;
        }
        mini_pads(p, true);
        mini_route(p->board);
        return;
    }
invalid:
    qemu_log_mask(LOG_GUEST_ERROR, "MINI GPIO%u invalid write +0x%"
                  HWADDR_PRIx "\n", p->index, addr);
}

/*
 * RM0090 13.3/13.5: independent ADC1, software start, one regular
 * conversion at a time. HSI / 2 gives 8 MHz. At the longest sample
 * setting, a 12-bit conversion takes (480 + 12) * 125 ns.
 * Inputs are static 12-bit fixtures. No analog settling or noise model.
 */
static void mini_adc_eoc(void *opaque)
{
    MiniAdc *a = opaque;

    a->data = a->sample;
    a->sr |= ADC_EOC;
    a->busy = false;
    trace_stm32f405_mini_adc(mini_time(), "eoc", a->channel, a->data);
}

static bool mini_adc_start(XDriveMini *s)
{
    MiniAdc *a = &s->adc;
    int64_t now = mini_time();
    bool bus = a->channel == 6;
    unsigned port = bus ? 0 : 2;
    unsigned pin = bus ? 6 : 5;
    uint32_t smpr = bus ? a->smpr2 >> 18 : a->smpr1 >> 15;

    if (!a->ready || now < a->ready || a->busy || (a->sr & ADC_EOC) ||
        (!bus && a->channel != 15) || (smpr & 7) != 7 ||
        ((s->ports[port].mode >> (2 * pin)) & 3) != 3) {
        return false;
    }
    a->sample = bus ? a->bus : a->temp;
    if (a->sample > 4095) {
        return false;
    }
    a->sr |= ADC_STRT;
    a->busy = true;
    trace_stm32f405_mini_adc(now, "start", a->channel, a->sample);
    if (a->missing == a->channel) {
        trace_stm32f405_mini_adc(now, "missing", a->channel, 0);
    } else {
        timer_mod(&a->timer, now + 61500);
    }
    return true;
}

static uint64_t mini_adc_read(void *opaque, hwaddr addr, unsigned size)
{
    XDriveMini *s = opaque;
    MiniAdc *a = &s->adc;

    if (a->enabled) {
        switch (addr) {
        case 0x00:
            return a->sr;
        case 0x08:
            return a->ready ? ADC_ADON : 0;
        case 0x0c:
            return a->smpr1;
        case 0x10:
            return a->smpr2;
        case 0x34:
            return a->channel;
        case 0x4c:
            a->sr &= ~ADC_EOC;
            return a->data;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "MINI ADC1 invalid read +0x%"
                  HWADDR_PRIx "\n", addr);
    return 0;
}

static void mini_adc_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    XDriveMini *s = opaque;
    MiniAdc *a = &s->adc;

    if (!a->enabled) {
        goto invalid;
    }
    if (addr == 0x00) {
        a->sr &= value;
        return;
    }
    if (addr == 0x08) {
        if (!value) {
            timer_del(&a->timer);
            a->ready = 0;
            a->busy = false;
            trace_stm32f405_mini_adc(mini_time(), "off", 0, 0);
            return;
        }
        if (value == ADC_ADON && !a->ready) {
            /* DS8626 Table 67 maximum tSTAB. */
            a->ready = mini_time() + 3000;
            trace_stm32f405_mini_adc(mini_time(), "on", 0, 0);
            return;
        }
        if (value == (ADC_ADON | ADC_SWSTART) && mini_adc_start(s)) {
            return;
        }
        goto invalid;
    }
    /* Reject sequencer edits during conversion (ES0182 2.5.1). */
    if (a->busy) {
        goto invalid;
    }
    if (addr == 0x0c && value == (7 << 15)) {
        a->smpr1 = value;
    } else if (addr == 0x10 && value == (7 << 18)) {
        a->smpr2 = value;
    } else if (addr == 0x34 && (value == 6 || value == 15)) {
        a->channel = value;
    } else {
        goto invalid;
    }
    return;
invalid:
    qemu_log_mask(LOG_GUEST_ERROR, "MINI ADC1 invalid write +0x%"
                  HWADDR_PRIx " = 0x%" PRIx64 "\n", addr, value);
}

static const MemoryRegionOps mini_adc_ops = {
    .read = mini_adc_read,
    .write = mini_adc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t mini_rcc_read(void *opaque, hwaddr addr, unsigned size)
{
    XDriveMini *s = opaque;

    switch (addr) {
    case 0x00: /* HSI on and ready, reset trim, fixture HSICAL = 0 */
        return 0x83;
    case 0x08: /* CFGR: HSI, no prescalers */
        return 0;
    case RCC_APB1RSTR:
        return s->spi.reset ? SPI3EN : 0;
    case RCC_AHB1ENR:
        return s->ahb;
    case RCC_APB1ENR:
        return s->apb;
    case RCC_APB2ENR:
        return s->adc.enabled ? ADC1EN : 0;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "MINI RCC invalid read +0x%"
                      HWADDR_PRIx "\n", addr);
        return 0;
    }
}

static void mini_rcc_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    XDriveMini *s = opaque;

    if (addr == RCC_AHB1ENR && (value & ~7ULL) == CCMDATARAMEN) {
        s->ahb = value;
    } else if (addr == RCC_APB2ENR && (value == ADC1EN || !value) &&
               !s->adc.ready) {
        s->adc.enabled = value != 0;
        trace_stm32f405_mini_adc(mini_time(), "clock", 0, value);
        return;
    } else if (addr == RCC_APB1RSTR && (value == SPI3EN || !value)) {
        s->spi.reset = value != 0;
        if (s->spi.reset) {
            stm32f405_spi_reset(&s->spi);
        }
        return;
    } else if (addr == RCC_APB1ENR && !s->experiment &&
               (value == SPI3EN || !value)) {
        s->apb = value;
        s->spi.clocked = value != 0;
    } else if (addr == RCC_APB1ENR && s->uart &&
               (value == 0 || value == USART2EN)) {
        s->apb = value;
        memory_region_set_enabled(s->uart, value != 0);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "MINI RCC invalid write +0x%"
                      HWADDR_PRIx " = 0x%" PRIx64 "\n", addr, value);
        return;
    }
    trace_stm32f405_mini_rcc(mini_time(), "enable", s->ahb, s->apb);
}

static const MemoryRegionOps mini_gpio_ops = {
    .read = mini_gpio_read,
    .write = mini_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps mini_rcc_ops = {
    .read = mini_rcc_read,
    .write = mini_rcc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void mini_reset(void *opaque)
{
    XDriveMini *s = opaque;
    static const uint32_t mode[] = { 0xa8000000, 0x00000280, 0 };

    s->ahb = CCMDATARAMEN;
    s->apb = 0;
    timer_del(&s->adc.timer);
    s->adc.sr = s->adc.smpr1 = s->adc.smpr2 = 0;
    s->adc.channel = s->adc.data = s->adc.sample = 0;
    s->adc.ready = 0;
    s->adc.enabled = s->adc.busy = false;
    timer_del(&s->edge);
    s->high = true;
    s->spi.clocked = s->spi.reset = false;
    s->spi.connected = s->spi.selected = false;
    stm32f405_spi_reset(&s->spi);
    if (s->uart) {
        memory_region_set_enabled(s->uart, false);
    }
    trace_stm32f405_mini_rcc(mini_time(), "reset", s->ahb, s->apb);
    for (unsigned i = 0; i < ARRAY_SIZE(s->ports); i++) {
        MiniPort *p = &s->ports[i];

        p->mode = mode[i];
        p->type = 0;
        p->latch = 0;
        p->afrh = 0;
        p->speed = 0;
        mini_pads(p, true);
    }
}

static void mini_init(MachineState *machine)
{
    XDriveMini *s = XDRIVE_MINI(machine);
    MemoryRegion *mem = get_system_memory();
    Clock *hclk = clock_new(OBJECT(s), "HCLK");
    Clock *refclk = clock_new(OBJECT(s), "REFCLK");
    DeviceState *arm;
    static const char * const names[] = { "mini.gpioa", "mini.gpiob",
                                         "mini.gpioc" };

    clock_set_hz(hclk, HSI_HZ);
    clock_set_hz(refclk, HSI_HZ / 8);
    memory_region_init_rom(&s->flash, NULL, "mini.flash", FLASH_SIZE,
                           &error_fatal);
    memset(memory_region_get_ram_ptr(&s->flash), 0xff, FLASH_SIZE);
    memory_region_init_alias(&s->boot, OBJECT(s), "mini.boot", &s->flash,
                             0, FLASH_SIZE);
    memory_region_add_subregion(mem, FLASH_BASE_ADDRESS, &s->flash);
    memory_region_add_subregion(mem, 0, &s->boot);
    if (machine->ram) {
        if (!s->experiment || memory_region_size(machine->ram) != SRAM_SIZE) {
            error_report("MINI RAM backend requires experiment=on and 128 KiB");
            exit(EXIT_FAILURE);
        }
        memory_region_add_subregion(mem, SRAM_BASE_ADDRESS, machine->ram);
    } else {
        memory_region_init_ram(&s->sram, NULL, "mini.sram", SRAM_SIZE,
                               &error_fatal);
        memory_region_add_subregion(mem, SRAM_BASE_ADDRESS, &s->sram);
    }
    memory_region_init_ram(&s->ccm, NULL, "mini.ccm", CCM_SIZE, &error_fatal);
    memory_region_add_subregion(mem, CCM_BASE_ADDRESS, &s->ccm);

    memory_region_init_io(&s->rcc, OBJECT(s), &mini_rcc_ops, s, "mini.rcc",
                          0x400);
    memory_region_add_subregion(mem, 0x40023800, &s->rcc);
    timer_init_ns(&s->adc.timer, QEMU_CLOCK_VIRTUAL, mini_adc_eoc, &s->adc);
    memory_region_init_io(&s->adc.io, OBJECT(s), &mini_adc_ops, s, "mini.adc1",
                          0x100);
    memory_region_add_subregion(mem, 0x40012000, &s->adc.io);
    for (unsigned i = 0; i < ARRAY_SIZE(s->ports); i++) {
        MiniPort *p = &s->ports[i];

        p->board = s;
        p->index = i;
        memory_region_init_io(&p->io, OBJECT(s), &mini_gpio_ops, p,
                              names[i], 0x400);
        memory_region_add_subregion(mem, 0x40020000 + i * 0x400, &p->io);
    }

    object_initialize_child(OBJECT(s), "armv7m", &s->arm, TYPE_ARMV7M);
    arm = DEVICE(&s->arm);
    qdev_prop_set_string(arm, "cpu-type", machine->cpu_type);
    qdev_prop_set_uint32(arm, "num-irq", 96);
    qdev_prop_set_uint8(arm, "num-prio-bits", 4);
    qdev_prop_set_uint32(arm, "mpu-ns-regions", 8);
    qdev_prop_set_bit(arm, "enable-bitband", true);
    qdev_connect_clock_in(arm, "cpuclk", hclk);
    qdev_connect_clock_in(arm, "refclk", refclk);
    object_property_set_link(OBJECT(arm), "memory", OBJECT(mem), &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(arm), &error_fatal);

    timer_init_ns(&s->edge, QEMU_CLOCK_VIRTUAL, mini_edge, s);
    sysbus_realize(SYS_BUS_DEVICE(&s->spi), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->spi), 0, 0x40003c00);
    s->rotor.timed = true;
    qdev_realize(DEVICE(&s->rotor), BUS(s->spi.bus), &error_fatal);
    s->cs = qdev_get_gpio_in_named(DEVICE(&s->rotor), SSI_GPIO_CS, 0);

    if (s->experiment) {
        DeviceState *dev = qdev_new(TYPE_STM32F2XX_USART);
        SysBusDevice *bus = SYS_BUS_DEVICE(dev);

        qdev_prop_set_chr(dev, "chardev", serial_hd(0));
        sysbus_realize_and_unref(bus, &error_fatal);
        s->uart = sysbus_mmio_get_region(bus, 0);
        sysbus_mmio_map(bus, 0, 0x40004400);
        sysbus_connect_irq(bus, 0, qdev_get_gpio_in(arm, 38));
    }
    qemu_register_reset(mini_reset, s);
    armv7m_load_kernel(s->arm.cpu, machine->kernel_filename, FLASH_BASE_ADDRESS,
                       FLASH_SIZE);
}

static bool mini_experiment(Object *obj, Error **errp)
{
    return XDRIVE_MINI(obj)->experiment;
}

static void mini_set_experiment(Object *obj, bool value, Error **errp)
{
    XDRIVE_MINI(obj)->experiment = value;
}

static void mini_instance_init(Object *obj)
{
    XDriveMini *s = XDRIVE_MINI(obj);

    object_property_add_bool(obj, "experiment", mini_experiment,
                             mini_set_experiment);
    object_property_add_uint16_ptr(obj, "gpiob-stuck-high", &s->stuck,
                                   OBJ_PROP_FLAG_READWRITE);
    s->adc.bus = 1568;
    s->adc.temp = 1016;
    object_property_add_uint16_ptr(obj, "vbus-code", &s->adc.bus,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint16_ptr(obj, "temp-code", &s->adc.temp,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint16_ptr(obj, "adc-missing", &s->adc.missing,
                                   OBJ_PROP_FLAG_READWRITE);
    object_initialize_child(obj, "spi3", &s->spi, TYPE_STM32F405_SPI);
    object_initialize_child(obj, "rotor", &s->rotor, TYPE_AS5047P);
    s->rotor.angle = 0x1234;
    s->rotor.diag = 0x180;
    s->rotor.diag2 = 0x181;
    object_property_add_uint32_ptr(obj, "rotor-angle", &s->rotor.angle,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "rotor-diag", &s->rotor.diag,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "rotor-diag2", &s->rotor.diag2,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "rotor-stale", &s->rotor.stale,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "rotor-frame", &s->rotor.replace_frame,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "rotor-rx", &s->rotor.replace_word,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "rotor-cs-ns", &s->cs_ns,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "spi-missing", &s->spi.missing,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "spi-busy", &s->spi.busy,
                                   OBJ_PROP_FLAG_READWRITE);
}

static void mini_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    static const char * const cpus[] = {
        ARM_CPU_TYPE_NAME("cortex-m4"), NULL
    };

    mc->desc = "Makerbase MKS XDrive MINI V1.0 (STM32F405RG)";
    mc->init = mini_init;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-m4");
    mc->valid_cpu_types = cpus;
}

static const TypeInfo mini_info = {
    .name = TYPE_XDRIVE_MINI,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(XDriveMini),
    .instance_init = mini_instance_init,
    .class_init = mini_class_init,
};

static void mini_register_types(void)
{
    type_register_static(&mini_info);
}

type_init(mini_register_types);
