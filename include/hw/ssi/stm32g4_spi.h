/*
 * STM32G4 polled SPI master subset
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_SSI_STM32G4_SPI_H
#define HW_SSI_STM32G4_SPI_H

#include "hw/core/clock.h"
#include "hw/core/sysbus.h"

#define TYPE_STM32G4_SPI "stm32g4-spi"
OBJECT_DECLARE_SIMPLE_TYPE(STM32G4SPI, STM32G4_SPI)

enum {
    G4_SPI_NORMAL,
    G4_SPI_BUSY,
    G4_SPI_OVERRUN,
    G4_SPI_EARLY,
    G4_SPI_DROP_CR2,
};

struct STM32G4SPI {
    SysBusDevice parent_obj;
    MemoryRegion io;
    Clock *pclk;
    SSIBus *bus;
    uint32_t fault;
    uint32_t frame;
    bool div32;

    struct {
        bool clocked;
        bool connected;
        uint32_t cr1;
        uint32_t cr2;
        uint16_t rx;
        unsigned count;
        int64_t complete;
    } r;
};

#endif
