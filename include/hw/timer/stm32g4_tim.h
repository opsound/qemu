/*
 * STM32G4 general-purpose timer, internal update subset
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_TIMER_STM32G4_TIM_H
#define HW_TIMER_STM32G4_TIM_H

#include "hw/core/clock.h"
#include "hw/core/sysbus.h"
#include "qemu/timer.h"

#define TYPE_STM32G4_TIM "stm32g4-tim"
OBJECT_DECLARE_SIMPLE_TYPE(STM32G4Tim, STM32G4_TIM)

enum {
    G4_TIM_NORMAL,
    G4_TIM_DIVIDED,
    G4_TIM_NO_GATE,
    G4_TIM_DIRTY_DIER,
    G4_TIM_DIRTY_CCER,
    G4_TIM_STALE,
    G4_TIM_BAD_ARR,
    G4_TIM_STALLED,
    G4_TIM_EARLY,
    G4_TIM_LATE,
    G4_TIM_CEN_STUCK,
    G4_TIM_CLEAR_LOST,
    G4_TIM_REPEAT,
    G4_TIM_LOST_GATE,
    G4_TIM_PRECLOCKED,
};

struct STM32G4Tim {
    SysBusDevice parent_obj;
    MemoryRegion io;
    Clock *timclk;
    QEMUTimer overflow;
    qemu_irq trgo;
    uint32_t fault;
    bool periodic;
    bool drop_psc;
    bool skip_reload;
    struct {
        int64_t available;
        int64_t start;
        int64_t due;
        uint64_t deadline_ticks;
        uint32_t stopped_count;
        uint32_t cr1;
        uint32_t cr2;
        uint32_t sr;
        uint32_t arr;
        uint16_t psc;
        uint16_t active_psc;
        bool clocked;
        bool repeated;
    } r;
};

#endif
