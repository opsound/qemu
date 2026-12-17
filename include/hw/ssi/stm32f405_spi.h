/*
 * STM32F405 SPI master, polled 16-bit mode.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_SSI_STM32F405_SPI_H
#define HW_SSI_STM32F405_SPI_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"

#define TYPE_STM32F405_SPI "stm32f405-spi"
OBJECT_DECLARE_SIMPLE_TYPE(STM32F405SPI, STM32F405_SPI)

struct STM32F405SPI {
    SysBusDevice parent_obj;
    MemoryRegion io;
    SSIBus *bus;
    uint32_t missing, busy;
    bool clocked, reset, connected, selected;

    struct {
        uint32_t cr1, count;
        int64_t complete;
        uint16_t rx;
        bool unread;
    } r;
};

void stm32f405_spi_reset(STM32F405SPI *s);
#endif
