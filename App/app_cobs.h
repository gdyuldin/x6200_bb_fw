#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * COBS (consistent overhead byte stuffing) codec for the custom host stream.
 *
 * A frame is cobs(payload) followed by a single 0x00 delimiter, so the encoded
 * output never contains 0x00 except at a frame boundary and a receiver can
 * resynchronise on the next delimiter after any corruption. No length field is
 * carried; the delimiter delimits frames and the caller dispatches on the
 * payload type and size.
 *
 * APP_COBS_FRAME_MAX bounds the payload the decoder accepts; a longer frame is
 * dropped and the decoder resynchronises on the delimiter. APP_COBS_ENCODED_MAX
 * bounds the encode output for that payload, including the delimiter.
 */

#define APP_COBS_FRAME_MAX   256u
#define APP_COBS_ENCODED_MAX (APP_COBS_FRAME_MAX + APP_COBS_FRAME_MAX / 254u + 2u)

/*
 * Byte-fed decoder state. Caller-owned (no allocation), safe to keep in a
 * receive path; init once, then feed one byte at a time.
 */
typedef struct {
    uint8_t buf[APP_COBS_FRAME_MAX];
    size_t  len;
    uint8_t code;
    uint8_t left;
    bool    in_frame;
    bool    expect_code;
    bool    pending_zero;
    bool    overflow;
} AppCobsDecoder;

/* Reset the decoder to the idle state. */
void App_Cobs_DecoderInit(AppCobsDecoder *d);

/*
 * Encode src[0..len) into dst and append the trailing 0x00 delimiter.
 * Returns the number of bytes written, -EINVAL on a null pointer or a payload
 * longer than APP_COBS_FRAME_MAX, -ENOSPC when cap is too small.
 */
int App_Cobs_Encode(const uint8_t *src, size_t len, uint8_t *dst, size_t cap);

/*
 * Feed one byte. Returns 1 and sets the frame pointer and length to the decoded
 * payload (valid until the next call) when the byte closed a frame, 0 when more
 * bytes are needed, -1 when a frame was dropped for exceeding
 * APP_COBS_FRAME_MAX. An empty frame (two consecutive delimiters) is ignored.
 */
int App_Cobs_DecodeByte(AppCobsDecoder *d, uint8_t byte, const uint8_t **frame,
                        size_t *len);
