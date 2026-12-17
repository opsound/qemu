/*
 * STM32G4 SPI. RM0440 rev 9, chapter 42. Only the polled mode 1 master
 * with one 16-bit frame in flight, full duplex, software NSS, PCLK/16 or /32.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/qdev-clock.h"
#include "hw/ssi/ssi.h"
#include "hw/ssi/stm32g4_spi.h"
#include "trace.h"

#define CR1          0x00
#define CR2          0x04
#define SR           0x08
#define DR           0x0c
#define MASTER_16    0x031d
#define MASTER_32    0x0325
#define SPE          BIT(6)
#define DS16         0x0f00
#define RXNE         BIT(0)
#define TXE          BIT(1)
#define OVR          BIT(6)
#define BSY          BIT(7)
#define FRLVL_ONE    BIT(10)

static uint32_t spi_status(STM32G4SPI *s)
{
    uint32_t fault = s->r.count == s->frame ? s->fault : G4_SPI_NORMAL;

    if (!s->r.complete) {
        return TXE;
    }
    if (fault == G4_SPI_BUSY ||
        (fault != G4_SPI_EARLY &&
         qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) < s->r.complete)) {
        return TXE | BSY;
    }
    return TXE | RXNE | FRLVL_ONE | (fault == G4_SPI_OVERRUN ? OVR : 0);
}

static MemTxResult spi_read(void *opaque, hwaddr offset, uint64_t *data,
                            unsigned size, MemTxAttrs attrs)
{
    STM32G4SPI *s = opaque;

    if (!s->r.clocked || size != (offset == DR ? 2 : 4)) {
        return MEMTX_ERROR;
    }
    switch (offset) {
    case CR1:
        *data = s->r.cr1;
        break;
    case CR2:
        *data = s->r.cr2;
        break;
    case SR:
        *data = spi_status(s);
        break;
    case DR:
        if (!(spi_status(s) & RXNE)) {
            return MEMTX_ERROR;
        }
        *data = s->r.rx;
        trace_stm32g4_spi_rx(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                             s->r.count, s->r.rx);
        s->r.complete = 0;
        break;
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static MemTxResult spi_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size, MemTxAttrs attrs)
{
    STM32G4SPI *s = opaque;
    uint32_t master = s->div32 ? MASTER_32 : MASTER_16;

    if (!s->r.clocked || size != (offset == DR ? 2 : 4) || s->r.complete) {
        return MEMTX_ERROR;
    }
    switch (offset) {
    case CR1:
        if (value != master && value != (master | SPE)) {
            return MEMTX_ERROR;
        }
        s->r.cr1 = value;
        break;
    case CR2:
        if (value != DS16 || (s->r.cr1 & SPE)) {
            return MEMTX_ERROR;
        }
        if (s->fault != G4_SPI_DROP_CR2) {
            s->r.cr2 = value;
        }
        break;
    case DR: {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        if (!s->r.connected || s->r.cr1 != (master | SPE) ||
            s->r.cr2 != DS16) {
            return MEMTX_ERROR;
        }
        /* SSI moves a complete word. Delay RXNE until all clocks elapse. */
        s->r.rx = ssi_transfer(s->bus, value);
        s->r.complete = now + clock_ticks_to_ns(s->pclk,
                                                16 * (s->div32 ? 32 : 16));
        s->r.count++;
        trace_stm32g4_spi_tx(now, s->r.complete, s->r.count, value);
        break;
    }
    default:
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

static const MemoryRegionOps spi_ops = {
    .read_with_attrs = spi_read,
    .write_with_attrs = spi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 2, .max_access_size = 4 },
    .impl = { .min_access_size = 2, .max_access_size = 4 },
};

static void spi_input(void *opaque, int n, int level)
{
    STM32G4SPI *s = opaque;

    if (n == 0) {
        s->r.clocked = level;
    } else {
        s->r.connected = level;
    }
}

static void spi_reset(Object *obj, ResetType type)
{
    STM32G4SPI *s = STM32G4_SPI(obj);

    memset(&s->r, 0, sizeof(s->r));
    s->r.cr2 = 0x700;
}

static void spi_init(Object *obj)
{
    STM32G4SPI *s = STM32G4_SPI(obj);

    s->pclk = qdev_init_clock_in(DEVICE(s), "pclk", NULL, NULL, 0);
    qdev_init_gpio_in(DEVICE(s), spi_input, 2);
    s->bus = ssi_create_bus(DEVICE(s), "spi");
    memory_region_init_io(&s->io, obj, &spi_ops, s, TYPE_STM32G4_SPI, 0x400);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->io);
}

static void spi_realize(DeviceState *dev, Error **errp)
{
    STM32G4SPI *s = STM32G4_SPI(dev);

    if (!clock_has_source(s->pclk) || !s->frame || s->frame > 4 ||
        s->fault > G4_SPI_DROP_CR2) {
        error_setg(errp, "Invalid STM32G4 SPI clock or fault selection");
    }
}

static void spi_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->desc = "STM32G4 SPI polled master subset";
    dc->realize = spi_realize;
    dc->user_creatable = false;
    rc->phases.enter = spi_reset;
}

static const TypeInfo spi_info = {
    .name = TYPE_STM32G4_SPI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(STM32G4SPI),
    .instance_init = spi_init,
    .class_init = spi_class_init,
};

static void spi_register_types(void)
{
    type_register_static(&spi_info);
}

type_init(spi_register_types);
