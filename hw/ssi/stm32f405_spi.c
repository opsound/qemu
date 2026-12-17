/*
 * STM32F405 SPI3, RM0090 section 28.5. Mode 1, 16-bit, PCLK1/16,
 * MSB first, full duplex, software NSS. Only one frame in flight.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/ssi/stm32f405_spi.h"
#include "trace.h"

#define MASTER 0x0b1d
#define SPE BIT(6)
#define RXNE BIT(0)
#define TXE BIT(1)
#define BSY BIT(7)

static unsigned spi_status(STM32F405SPI *s)
{
    if (!s->r.count) {
        return TXE;
    }
    if (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) < s->r.complete) {
        return TXE | BSY;
    }
    return TXE | (s->r.unread ? RXNE : 0) |
           (s->r.count == s->busy ? BSY : 0);
}

static MemTxResult spi_read(void *opaque, hwaddr addr, uint64_t *value,
                            unsigned size, MemTxAttrs attrs)
{
    STM32F405SPI *s = opaque;

    if (!s->clocked || s->reset) {
        return MEMTX_ERROR;
    }
    switch (addr) {
    case 0x00:
        *value = s->r.cr1;
        break;
    case 0x04: /* CR2 */
    case 0x1c: /* I2SCFGR */
        *value = 0;
        break;
    case 0x08:
        *value = spi_status(s);
        break;
    case 0x0c:
        if (!(spi_status(s) & RXNE)) {
            return MEMTX_ERROR;
        }
        *value = s->r.rx;
        s->r.unread = false;
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static MemTxResult spi_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size, MemTxAttrs attrs)
{
    STM32F405SPI *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!s->clocked || s->reset || spi_status(s) != TXE) {
        return MEMTX_ERROR;
    }
    if (addr == 0 && (value == MASTER || value == (MASTER | SPE))) {
        s->r.cr1 = value;
        return MEMTX_OK;
    }
    if (addr != 0x0c || value > UINT16_MAX || s->r.cr1 != (MASTER | SPE) ||
        !s->connected || !s->selected) {
        return MEMTX_ERROR;
    }
    /*
     * PCLK1 is the 16 MHz reset HSI. SSI shifts one full DFF=16 frame
     * per DR write. Expose the response only after 16 * 16 clocks.
     */
    s->r.complete = now + 16000;
    s->r.count++;
    s->r.unread = s->r.count != s->missing;
    trace_stm32f405_spi_tx(now, s->r.complete, s->r.count, value);
    s->r.rx = ssi_transfer(s->bus, value);
    return MEMTX_OK;
}

static const MemoryRegionOps spi_ops = {
    .read_with_attrs = spi_read,
    .write_with_attrs = spi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

void stm32f405_spi_reset(STM32F405SPI *s)
{
    memset(&s->r, 0, sizeof(s->r));
}

static void spi_init(Object *obj)
{
    STM32F405SPI *s = STM32F405_SPI(obj);

    s->bus = ssi_create_bus(DEVICE(s), "spi");
    memory_region_init_io(&s->io, obj, &spi_ops, s, TYPE_STM32F405_SPI, 0x400);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->io);
}

static void spi_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->desc = "STM32F405 SPI polled master subset";
    dc->user_creatable = false;
}

static const TypeInfo spi_info = {
    .name = TYPE_STM32F405_SPI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(STM32F405SPI),
    .instance_init = spi_init,
    .class_init = spi_class_init,
};

static void spi_register_types(void)
{
    type_register_static(&spi_info);
}

type_init(spi_register_types)
