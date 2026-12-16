/*
 * STM32G4 regular ADC conversion subset
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ADC_STM32G4_ADC_H
#define HW_ADC_STM32G4_ADC_H

#include "hw/core/clock.h"
#include "hw/core/sysbus.h"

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

typedef struct STM32G4Converter {
    unsigned number;
    unsigned channel;
    uint32_t code;
    uint32_t first;
    uint32_t fault;

    struct {
        uint32_t cr;
        uint32_t isr;
        uint32_t smpr;
        uint32_t sqr;
        uint32_t dr;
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

/* ADC4 and ADC5 have independent registers and share the ADC345 clock. */
struct STM32G4ADC {
    SysBusDevice parent_obj;
    MemoryRegion io;
    Clock *hclk;
    bool clocked;
    uint32_t ccr;
    STM32G4Converter adc4;
    STM32G4Converter adc5;
};

#endif
