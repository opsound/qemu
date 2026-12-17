/*
 * AS5047P magnetic encoder, serial observation subset
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_SSI_AS5047P_H
#define HW_SSI_AS5047P_H

#include "hw/ssi/ssi.h"

#define TYPE_AS5047P "as5047p"
OBJECT_DECLARE_SIMPLE_TYPE(AS5047PState, AS5047P)

struct AS5047PState {
    SSIPeripheral parent_obj;
    uint32_t angle;
    uint32_t diag;
    uint32_t diag2;
    uint32_t replace_frame;
    uint32_t replace_word;
    uint32_t stale;
    bool timed;

    struct {
        uint16_t reply;
        uint16_t cmd;
        unsigned count;
        unsigned source;
        int64_t sample;
        int64_t reset;
        uint16_t reset_angle;
        bool pending;
        bool seen_diag;
    } r;
};

#endif
