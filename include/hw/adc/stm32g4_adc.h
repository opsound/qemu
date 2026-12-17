/*
 * STM32G4 regular ADC conversion subset
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ADC_STM32G4_ADC_H
#define HW_ADC_STM32G4_ADC_H

#include "hw/core/clock.h"
#include "hw/core/sysbus.h"
#include "qemu/timer.h"

#define TYPE_STM32G4_ADC "stm32g4-adc"
OBJECT_DECLARE_SIMPLE_TYPE(STM32G4ADC, STM32G4_ADC)

enum {
    ADC_NORMAL,
    ADC_CAL_STUCK,
    ADC_READY_STUCK,
    ADC_FIRST_STUCK,
    ADC_SECOND_STUCK,
    ADC_STALE_READY,
    ADC_SECOND_OVERRUN,
    ADC_SECOND_SLOW,
    ADC_EOC_STUCK,
    ADC_CLOCK_MISSING,
    ADC_READY_LATE,
};

/* Independent of the existing software-triggered ADC4/5 fault selectors. */
enum {
    G4_SHUNT_NORMAL,
    G4_SHUNT_MODE,
    G4_SHUNT_PULL,
    G4_SHUNT_BUSY,
    G4_SHUNT_CLOCK,
    G4_SHUNT_STALE,
    G4_SHUNT_REG,
    G4_SHUNT_CAL,
    G4_SHUNT_READY,
    G4_SHUNT_CONFIG,
    G4_SHUNT_ARM,
    G4_SHUNT_UNSOLICITED,
    G4_SHUNT_DROP_FIRST,
    G4_SHUNT_DROP_SECOND,
    G4_SHUNT_LATE,
    G4_SHUNT_DUPLICATE,
    G4_SHUNT_EARLY,
    G4_SHUNT_OVERRUN,
    G4_SHUNT_EOC,
    G4_SHUNT_CLEAR,
    G4_SHUNT_DISARM,
    G4_SHUNT_STOP,
    G4_SHUNT_NFAULT,
    G4_SHUNT_GATE,
    G4_SHUNT_OLD_DATA,
};

enum {
    G4_IRQ_NORMAL,
    G4_IRQ_SETUP,
    G4_IRQ_DROP_FIRST,
    G4_IRQ_STALE,
    G4_IRQ_DROP_SECOND,
    G4_IRQ_SPURIOUS,
    G4_IRQ_DELAY,
    G4_IRQ_REPEAT,
    G4_IRQ_HELD,
    G4_IRQ_CLEAR,
};

enum {
    G4_TRIO_NORMAL,
    G4_TRIO_PSC,
    G4_TRIO_RELOAD,
    G4_TRIO_GATE,
    G4_TRIO_CCR,
    G4_TRIO_FIRST,
    G4_TRIO_SECOND,
    G4_TRIO_LATE,
    G4_TRIO_OVERRUN,
    G4_TRIO_OLD,
    G4_TRIO_SWAP,
    G4_TRIO_EARLY,
    G4_TRIO_MISS_THIRD,
    G4_TRIO_IRQ_FOURTH,
    G4_TRIO_REPEAT_ONE,
    G4_TRIO_REPEAT_ALL,
    G4_TRIO_EARLY_THIRD,
};

typedef struct STM32G4Converter {
    STM32G4ADC *group;
    QEMUTimer event;
    unsigned number;
    unsigned channel;
    uint32_t code;
    uint32_t first;
    uint32_t third;
    uint32_t fourth;
    uint32_t fault;

    struct {
        uint32_t cr;
        uint32_t isr;
        uint32_t cfgr;
        uint32_t smpr;
        uint32_t sqr;
        uint32_t dr;
        uint32_t previous;
        int64_t regulator;
        int64_t calibrated;
        int64_t ready;
        int64_t sample;
        int64_t complete;
        int64_t last;
        unsigned count;
        uint32_t held;
    } r;
} STM32G4Converter;

/* Independent converter state with separate ADC12 and ADC345 clocks. */
struct STM32G4ADC {
    SysBusDevice parent_obj;
    MemoryRegion io;
    Clock *hclk;
    bool div4;
    bool clocked;
    uint32_t ccr;
    bool clocked12;
    uint32_t ccr12;
    uint32_t triplet_fault;
    uint32_t shunt_fault;
    uint32_t irq_fault;
    uint32_t ier;
    qemu_irq irq;
    bool asserted;
    QEMUTimer inject;
    bool seen_trgo;
    QEMUTimer edge;
    STM32G4Converter adc1;
    STM32G4Converter adc2;
    STM32G4Converter adc3;
    STM32G4Converter adc4;
    STM32G4Converter adc5;
};

#endif
