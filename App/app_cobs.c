#include "app_cobs.h"

#include <errno.h>

/*
 * Decoder: a code byte marks the end of a block of up to 254 non-zero bytes.
 * A block's code value is (data bytes in the block + 1), so code - 1 data bytes
 * follow it; a code below 0xFF additionally stands for a zero data byte, which
 * belongs after the block. That implicit zero is emitted only when another
 * non-delimiter byte follows, because it is absent when the block was the last
 * of the frame.
 */
static void decoder_append(AppCobsDecoder *d, uint8_t byte) {
    if (d->overflow) {
        return;
    }
    if (d->len >= APP_COBS_FRAME_MAX) {
        d->overflow = true;
        return;
    }
    d->buf[d->len++] = byte;
}

void App_Cobs_DecoderInit(AppCobsDecoder *d) {
    if (d == 0) {
        return;
    }
    d->len          = 0u;
    d->code         = 0u;
    d->left         = 0u;
    d->in_frame     = false;
    d->expect_code  = false;
    d->pending_zero = false;
    d->overflow     = false;
}

int App_Cobs_DecodeByte(AppCobsDecoder *d, uint8_t byte, const uint8_t **frame,
                        size_t *len) {
    bool complete;
    bool dropped;

    if (frame != 0) {
        *frame = 0;
    }
    if (len != 0) {
        *len = 0u;
    }
    if (d == 0) {
        return -1;
    }

    if (byte == 0u) {
        complete = d->in_frame && !d->overflow && d->len > 0u;
        dropped  = d->overflow;
        if (complete) {
            if (frame != 0) {
                *frame = d->buf;
            }
            if (len != 0) {
                *len = d->len;
            }
        }
        d->len          = 0u;
        d->code         = 0u;
        d->left         = 0u;
        d->in_frame     = false;
        d->expect_code  = false;
        d->pending_zero = false;
        d->overflow     = false;
        return complete ? 1 : (dropped ? -1 : 0);
    }

    if (!d->in_frame) {
        d->in_frame    = true;
        d->expect_code = true;
    }

    if (d->pending_zero) {
        d->pending_zero = false;
        decoder_append(d, 0x00u);
    }

    if (d->expect_code) {
        d->expect_code = false;
        d->code        = byte;
        d->left        = (uint8_t)(byte - 1u);
        if (d->left == 0u) {
            d->expect_code  = true;
            d->pending_zero = d->code < 0xFFu;
        }
        return 0;
    }

    decoder_append(d, byte);
    d->left--;
    if (d->left == 0u) {
        d->expect_code  = true;
        d->pending_zero = d->code < 0xFFu;
    }
    return 0;
}

int App_Cobs_Encode(const uint8_t *src, size_t len, uint8_t *dst, size_t cap) {
    size_t  n;
    size_t  code_idx;
    size_t  need;
    uint8_t code;

    if (src == 0 || dst == 0 || len > APP_COBS_FRAME_MAX) {
        return -EINVAL;
    }
    /* Data bytes plus at most one code byte per 254-byte block, plus the frame's
     * first code byte and the delimiter. */
    need = len + len / 254u + 2u;
    if (cap < need) {
        return -ENOSPC;
    }

    n        = 0u;
    code     = 1u;
    code_idx = n++;
    for (size_t i = 0u; i < len; i++) {
        if (src[i] == 0u) {
            dst[code_idx] = code;
            code_idx      = n++;
            code          = 1u;
        } else {
            dst[n++] = src[i];
            code++;
            if (code == 0xFFu) {
                dst[code_idx] = code;
                code_idx      = n++;
                code          = 1u;
            }
        }
    }
    dst[code_idx] = code;
    dst[n++]      = 0u;
    return (int)n;
}
