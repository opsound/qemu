/*
 * Jiku STM32H723VG inhibited application bench.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The CPU, NVIC, MPU, SysTick, exceptions and memory run here. A local
 * synchronous board peer owns the peripheral model and external circuit.
 * A missing peer is fatal: returning zero would fake a successful bus read.
 * The machine models the 64 MHz reset clock only. No physical I/O.
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "chardev/char.h"
#include "chardev/char-fe.h"
#include "hw/arm/armv7m.h"
#include "hw/arm/boot.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "system/reset.h"

#define TYPE_JIKU MACHINE_TYPE_NAME("mc-jiku")
OBJECT_DECLARE_SIMPLE_TYPE(Jiku, JIKU)

#define HSI_HZ 64000000
#define FLASH_BASE 0x08000000u
#define PERIPH_BASE 0x40000000u

struct Jiku {
    MachineState parent_obj;
    ARMv7MState arm;
    MemoryRegion flash, itcm, dtcm, axi, ahb, sram4, io;
    uint32_t boot_address;
    CharFrontend peer;
};

enum { JIKU_RESET, JIKU_READ, JIKU_WRITE };

/*
 * Each transaction, including reset, is acknowledged before continuing.
 * LE request: virtual ns (u64), kind, absolute address, size, value (u32).
 * LE reply: one u32 read result or zero for a write/reset.
 */
static uint32_t jiku_bus(Jiku *s, uint32_t kind, uint32_t addr,
                         uint32_t size, uint32_t value)
{
    uint8_t tx[24], rx[4];

    stq_le_p(tx, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    stl_le_p(tx + 8, kind);
    stl_le_p(tx + 12, addr);
    stl_le_p(tx + 16, size);
    stl_le_p(tx + 20, value);
    if (qemu_chr_fe_write_all(&s->peer, tx, sizeof(tx)) != sizeof(tx) ||
        qemu_chr_fe_read_all(&s->peer, rx, sizeof(rx)) != sizeof(rx)) {
        error_report("mc-jiku: lost peripheral peer at 0x%08x", addr);
        exit(EXIT_FAILURE);
    }
    return ldl_le_p(rx);
}

static void jiku_reset(void *opaque)
{
    jiku_bus(opaque, JIKU_RESET, 0, 0, 0);
}

static uint64_t jiku_read(void *opaque, hwaddr off, unsigned size)
{
    return jiku_bus(opaque, JIKU_READ, PERIPH_BASE + off, size, 0);
}

static void jiku_write(void *opaque, hwaddr off, uint64_t data, unsigned size)
{
    jiku_bus(opaque, JIKU_WRITE, PERIPH_BASE + off, size, data);
}

static const MemoryRegionOps jiku_ops = {
    .read = jiku_read,
    .write = jiku_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void jiku_ram(MemoryRegion *mr, const char *name, hwaddr start,
                     uint64_t size)
{
    memory_region_init_ram(mr, NULL, name, size, &error_fatal);
    memory_region_add_subregion(get_system_memory(), start, mr);
}

static void jiku_init(MachineState *machine)
{
    Jiku *s = JIKU(machine);
    MemoryRegion *mem = get_system_memory();
    Clock *hclk = clock_new(OBJECT(s), "HCLK");
    Clock *refclk = clock_new(OBJECT(s), "REFCLK");
    Chardev *peer = qemu_chr_find("jiku-mmio");
    DeviceState *arm;

    if (!peer) {
        error_report("mc-jiku: missing jiku-mmio chardev");
        exit(EXIT_FAILURE);
    }
    if ((s->boot_address & 0xffff) || s->boot_address < FLASH_BASE ||
        s->boot_address >= FLASH_BASE + MiB) {
        error_report("mc-jiku: expected a flash BOOT_ADD0 address");
        exit(EXIT_FAILURE);
    }
    qemu_chr_fe_init(&s->peer, peer, &error_fatal);
    memory_region_init_rom(&s->flash, NULL, "jiku.flash", MiB, &error_fatal);
    memset(memory_region_get_ram_ptr(&s->flash), 0xff, MiB);
    memory_region_add_subregion(mem, FLASH_BASE, &s->flash);
    /* RM0468: default ITCM / AXI partition, both D2 blocks contiguous. */
    jiku_ram(&s->itcm, "jiku.itcm", 0x00000000, 64 * KiB);
    jiku_ram(&s->dtcm, "jiku.dtcm", 0x20000000, 128 * KiB);
    jiku_ram(&s->axi, "jiku.axi", 0x24000000, 320 * KiB);
    jiku_ram(&s->ahb, "jiku.ahb", 0x30000000, 32 * KiB);
    jiku_ram(&s->sram4, "jiku.sram4", 0x38000000, 16 * KiB);
    memory_region_init_io(&s->io, OBJECT(s), &jiku_ops, s, "jiku.mmio",
                          512 * MiB);
    memory_region_add_subregion(mem, PERIPH_BASE, &s->io);

    clock_set_hz(hclk, HSI_HZ);
    clock_set_hz(refclk, HSI_HZ / 8);
    object_initialize_child(OBJECT(s), "armv7m", &s->arm, TYPE_ARMV7M);
    arm = DEVICE(&s->arm);
    qdev_prop_set_string(arm, "cpu-type", machine->cpu_type);
    qdev_prop_set_uint32(arm, "num-irq", 160);
    qdev_prop_set_uint8(arm, "num-prio-bits", 4);
    qdev_prop_set_uint32(arm, "mpu-ns-regions", 16);
    qdev_prop_set_uint32(arm, "init-nsvtor", s->boot_address);
    qdev_connect_clock_in(arm, "cpuclk", hclk);
    qdev_connect_clock_in(arm, "refclk", refclk);
    object_property_set_link(OBJECT(arm), "memory", OBJECT(mem), &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(arm), &error_fatal);
    qemu_register_reset(jiku_reset, s);
    armv7m_load_kernel(s->arm.cpu, machine->kernel_filename, FLASH_BASE, MiB);
}

static void jiku_instance_init(Object *obj)
{
    Jiku *s = JIKU(obj);

    s->boot_address = FLASH_BASE;
    object_property_add_uint32_ptr(obj, "boot-address", &s->boot_address,
                                   OBJ_PROP_FLAG_READWRITE);
}

static void jiku_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    static const char * const cpus[] = {
        ARM_CPU_TYPE_NAME("cortex-m7"), NULL
    };

    mc->desc = "Jiku STM32H723VG (inhibited boot, local MMIO peer)";
    mc->init = jiku_init;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-m7");
    mc->valid_cpu_types = cpus;
}

static const TypeInfo jiku_info = {
    .name = TYPE_JIKU,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(Jiku),
    .instance_init = jiku_instance_init,
    .class_init = jiku_class_init,
};

static void jiku_register_types(void)
{
    type_register_static(&jiku_info);
}

type_init(jiku_register_types);
