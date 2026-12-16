/*
 * AS5047P magnetic encoder. Read-only serial protocol subset.
 * AS5047P datasheet v2-00, figures 11-24. Only ANGLECOM, DIAAGC and NOP are
 * supported. Inputs are supplied register contents, not magnetic fields.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/host-utils.h"
#include "qemu/module.h"
#include "hw/ssi/as5047p.h"

static uint16_t as5047p_sample(AS5047PState *s)
{
    uint16_t data;

    /* Commands include read and even parity. Never emulate a write. */
    switch (s->r.cmd) {
    case 0xfffc:
        data = s->r.seen_diag ? s->diag2 : s->diag;
        s->r.seen_diag = true;
        break;
    case 0xffff:
        data = s->angle;
        break;
    case 0xc000:
        data = 0;
        break;
    default:
        data = 0x4000; /* Error flag */
        break;
    }
    return data | ((ctpop16(data) & 1) << 15);
}

static int as5047p_cs(SSIPeripheral *dev, bool high)
{
    AS5047PState *s = AS5047P(dev);

    if (high && s->r.pending) {
        s->r.reply = as5047p_sample(s);
        s->r.pending = false;
    }
    return 0;
}

static uint32_t as5047p_transfer(SSIPeripheral *dev, uint32_t tx)
{
    AS5047PState *s = AS5047P(dev);

    if (s->r.pending) {
        /* More than one word on a single selection is a framing error. */
        s->r.cmd = 0;
        return 0xc000;
    }
    s->r.cmd = tx;
    s->r.pending = true;
    if (++s->r.count == s->replace_frame) {
        return s->replace_word;
    }
    return s->r.reply;
}

static void as5047p_reset(Object *obj, ResetType type)
{
    AS5047PState *s = AS5047P(obj);

    memset(&s->r, 0, sizeof(s->r));
    SSI_PERIPHERAL(s)->cs = true;
    /* The external device may have survived an interrupted transaction. */
    s->r.reply = 0xdead;
}

static void as5047p_realize(SSIPeripheral *dev, Error **errp)
{
    AS5047PState *s = AS5047P(dev);

    if (s->angle > 0x3fff || s->diag > 0x3fff || s->diag2 > 0x3fff ||
        s->replace_word > 0xffff || s->replace_frame > 4) {
        error_setg(errp, "Invalid AS5047P register, frame or reply");
    }
}

static void as5047p_class_init(ObjectClass *oc, const void *data)
{
    SSIPeripheralClass *sc = SSI_PERIPHERAL_CLASS(oc);
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    sc->realize = as5047p_realize;
    sc->cs_polarity = SSI_CS_LOW;
    sc->set_cs = as5047p_cs;
    sc->transfer = as5047p_transfer;
    dc->desc = "AS5047P serial observation subset";
    dc->user_creatable = false;
    rc->phases.enter = as5047p_reset;
}

static const TypeInfo as5047p_info = {
    .name = TYPE_AS5047P,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(AS5047PState),
    .class_init = as5047p_class_init,
};

static void as5047p_register_types(void)
{
    type_register_static(&as5047p_info);
}

type_init(as5047p_register_types);
