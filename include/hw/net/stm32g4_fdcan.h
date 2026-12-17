/*
 * STM32G4 polled FDCAN monitor subset
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_NET_STM32G4_FDCAN_H
#define HW_NET_STM32G4_FDCAN_H

#include "hw/core/clock.h"
#include "hw/core/sysbus.h"

#define TYPE_STM32G4_FDCAN "stm32g4-fdcan"
OBJECT_DECLARE_SIMPLE_TYPE(STM32G4FDCAN, STM32G4_FDCAN)

enum {
    G4_FDCAN_NORMAL,
    G4_FDCAN_LOSS,
    G4_FDCAN_DUPLICATE,
    G4_FDCAN_CORRUPT,
    G4_FDCAN_DIVIDED,
    G4_FDCAN_PRECLOCKED,
};

struct STM32G4FDCAN {
    SysBusDevice parent_obj;
    MemoryRegion regs;
    MemoryRegion ram;
    Clock *pclk;

    /* One standard FD+BRS data frame per reset. Generation zero is absent. */
    uint32_t generation;
    uint32_t id;
    uint32_t dlc;
    uint32_t data[4];
    uint32_t fault;

    struct {
        bool clocked;
        bool connected;
        uint32_t cccr;
        uint32_t dbtp;
        uint32_t nbtp;
        uint32_t rxgfc;
        uint32_t filter;
        uint32_t rxf0s;
        uint32_t received_generation;
        uint32_t words[6];
        unsigned nwords;
        unsigned copied;
    } r;
};

#endif
