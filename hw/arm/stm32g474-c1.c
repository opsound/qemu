/*
 * C1 startup model for STM32G474CE (RM0440, sections 7, 9 and 21).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Implements the reset clock, flash boot mapping, SRAM1, GPIOA/C, ADC5
 * and clock gates. Unsupported register accesses fault.
 * Keep observations external to the guest (qtest, trace or debugger).
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/adc/stm32g4_adc.h"
#include "hw/core/irq.h"
#include "hw/arm/armv7m.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "system/reset.h"

#define TYPE_C1_MACHINE MACHINE_TYPE_NAME("mc-c1")
OBJECT_DECLARE_SIMPLE_TYPE(C1Machine, C1_MACHINE)

#define FLASH_BASE 0x08000000
#define FLASH_SIZE (512 * KiB)
#define SRAM1_BASE 0x20000000
#define SRAM1_SIZE (80 * KiB)
#define RCC_BASE 0x40021000
#define GPIO_BASE 0x48000000
#define HSI_HZ 16000000

#define RCC_AHB2ENR 0x4c
#define RCC_BDCR 0x90
#define ADC345EN BIT(14)
#define GPIO_MODER 0x00
#define GPIO_IDR 0x10
#define GPIO_ODR 0x14
#define GPIO_BSRR 0x18

typedef struct C1Port {
    MemoryRegion io;
    uint32_t *enr;
    uint32_t gate;
    uint32_t moder;
    uint32_t odr;
    uint32_t stuck;
} C1Port;

struct C1Machine {
    MachineState parent;
    ARMv7MState armv7m;
    STM32G4ADC adc;
    MemoryRegion flash;
    MemoryRegion alias;
    MemoryRegion sram;
    MemoryRegion rcc;
    C1Port a;
    C1Port c;
    uint32_t ahb2enr;
    uint32_t bdcr;
};

static MemTxResult rcc_read(void *opaque, hwaddr offset, uint64_t *data,
                            unsigned size, MemTxAttrs attrs)
{
    C1Machine *s = opaque;

    switch (offset) {
    case RCC_AHB2ENR:
        *data = s->ahb2enr;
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

    if (offset != RCC_AHB2ENR || (value & ~(0x5u | ADC345EN))) {
        return MEMTX_ERROR;
    }
    if (s->adc.fault == ADC_CLOCK_MISSING) {
        value &= ~ADC345EN;
    }
    s->ahb2enr = value;
    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->adc), 0),
                 (value & ADC345EN) != 0);
    return MEMTX_OK;
}

static const MemoryRegionOps rcc_ops = {
    .read_with_attrs = rcc_read,
    .write_with_attrs = rcc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* Digital inputs follow driven push-pull outputs. No external pull model. */
static uint32_t gpio_input(C1Port *p)
{
    uint32_t driven = 0;

    for (int i = 0; i < 16; i++) {
        if (extract32(p->moder, 2 * i, 2) == 1) {
            driven |= BIT(i);
        }
    }
    return (p->odr | p->stuck) & driven;
}

static MemTxResult gpio_read(void *opaque, hwaddr offset, uint64_t *data,
                             unsigned size, MemTxAttrs attrs)
{
    C1Port *p = opaque;

    if (!(*p->enr & p->gate)) {
        return MEMTX_ERROR;
    }
    switch (offset) {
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

static MemTxResult gpio_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size, MemTxAttrs attrs)
{
    C1Port *p = opaque;

    if (!(*p->enr & p->gate)) {
        return MEMTX_ERROR;
    }
    switch (offset) {
    case GPIO_MODER:
        p->moder = value;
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
    s->ahb2enr = 0;
    s->a.moder = 0xabffffff;
    s->c.moder = 0xffffffff;
    s->a.odr = s->c.odr = 0;
}

static void port_init(C1Machine *s, C1Port *p, const char *name, int n)
{
    p->enr = &s->ahb2enr;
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

    clock_set_hz(hclk, HSI_HZ);
    clock_set_hz(refclk, HSI_HZ / 8);

    memory_region_init_rom(&s->flash, NULL, "c1.flash", FLASH_SIZE,
                           &error_fatal);
    memset(memory_region_get_ram_ptr(&s->flash), 0xff, FLASH_SIZE);
    memory_region_add_subregion(mem, FLASH_BASE, &s->flash);
    memory_region_init_alias(&s->alias, OBJECT(s), "c1.boot", &s->flash, 0,
                             FLASH_SIZE);
    memory_region_add_subregion(mem, 0, &s->alias);
    memory_region_init_ram(&s->sram, NULL, "c1.sram1", SRAM1_SIZE,
                           &error_fatal);
    memory_region_add_subregion(mem, SRAM1_BASE, &s->sram);
    memory_region_init_io(&s->rcc, OBJECT(s), &rcc_ops, s, "c1.rcc", 0x400);
    memory_region_add_subregion(mem, RCC_BASE, &s->rcc);
    port_init(s, &s->a, "c1.gpioa", 0);
    port_init(s, &s->c, "c1.gpioc", 2);
    qdev_connect_clock_in(DEVICE(&s->adc), "hclk", hclk);
    sysbus_realize(SYS_BUS_DEVICE(&s->adc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->adc), 0, 0x50000600);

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

    qemu_register_reset(c1_reset, s);
    armv7m_load_kernel(s->armv7m.cpu, machine->kernel_filename, FLASH_BASE,
                       FLASH_SIZE);
}

static void c1_instance_init(Object *obj)
{
    C1Machine *s = C1_MACHINE(obj);

    object_initialize_child(obj, "adc5", &s->adc, TYPE_STM32G4_ADC);
    s->adc.code = 1337;
    s->adc.first = 4095;
    object_property_add_uint32_ptr(obj, "adc-code", &s->adc.code,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc-first", &s->adc.first,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "adc-fault", &s->adc.fault,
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

    mc->desc = "C1 (STM32G474CE, reset, GPIO and ADC5 subset)";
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
    .interfaces = arm_machine_interfaces,
};

static void c1_register_types(void)
{
    type_register_static(&c1_info);
}

type_init(c1_register_types);
