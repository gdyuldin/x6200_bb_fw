/*
 * Host-side self-test for the COBS codec (App/app_cobs.c). No hardware: the
 * pure codec is exercised against known vectors, an independent reference
 * encoder, round trips over boundary sizes, back-to-back frames, corrupt-stream
 * resynchronisation and overflow drops.
 */

#include <stdio.h>
#include <string.h>

#include "app_cobs.h"

static int s_failures;

static void check(int cond, const char *what) {
    if (!cond) {
        printf("FAIL: %s\n", what);
        s_failures++;
    }
}

/* Reference encoder, written independently of the code under test: it also
 * appends the trailing delimiter, so the buffer holds one complete frame. */
static size_t ref_encode(const uint8_t *in, size_t len, uint8_t *out) {
    size_t  n     = 0u;
    size_t  block = n++;
    uint8_t code  = 1u;
    size_t  i;

    for (i = 0u; i < len; i++) {
        if (in[i] == 0u) {
            out[block] = code;
            block      = n++;
            code       = 1u;
        } else {
            out[n++] = in[i];
            code++;
            if (code == 0xFFu) {
                out[block] = code;
                block      = n++;
                code       = 1u;
            }
        }
    }
    out[block] = code;
    out[n++]   = 0u;
    return n;
}

/* Decode one frame from a byte stream; copies the payload into out and returns
 * the number of frames delivered. */
static unsigned decode_stream(const uint8_t *bytes, size_t n, uint8_t *out,
                              size_t *out_len) {
    AppCobsDecoder d;
    unsigned       frames = 0u;

    App_Cobs_DecoderInit(&d);
    *out_len = 0u;
    for (size_t i = 0u; i < n; i++) {
        const uint8_t *frame = 0;
        size_t         flen  = 0u;
        int            r = App_Cobs_DecodeByte(&d, bytes[i], &frame, &flen);

        if (r == 1) {
            if (frames == 0u && flen <= APP_COBS_FRAME_MAX) {
                memcpy(out, frame, flen);
                *out_len = flen;
            }
            frames++;
        }
    }
    return frames;
}

static void test_known_vectors(void) {
    static const uint8_t in_empty[1]  = {0};
    static const uint8_t in_zero[1]   = {0x00};
    static const uint8_t in_pair[2]   = {0x01, 0x02};
    static const uint8_t in_mid[3]    = {0x01, 0x00, 0x02};
    static const uint8_t out_zero[3]  = {0x01, 0x01, 0x00};
    static const uint8_t out_pair[4]  = {0x03, 0x01, 0x02, 0x00};
    static const uint8_t out_mid[5]   = {0x02, 0x01, 0x02, 0x02, 0x00};
    uint8_t             buf[APP_COBS_ENCODED_MAX];
    int                 n;

    n = App_Cobs_Encode(in_zero, 1u, buf, sizeof(buf));
    check(n == (int)sizeof(out_zero), "encode single zero length");
    check(memcmp(buf, out_zero, sizeof(out_zero)) == 0, "encode single zero");

    n = App_Cobs_Encode(in_pair, 2u, buf, sizeof(buf));
    check(n == (int)sizeof(out_pair), "encode pair length");
    check(memcmp(buf, out_pair, sizeof(out_pair)) == 0, "encode pair");

    n = App_Cobs_Encode(in_mid, 3u, buf, sizeof(buf));
    check(n == (int)sizeof(out_mid), "encode mid length");
    check(memcmp(buf, out_mid, sizeof(out_mid)) == 0, "encode mid");

    /* Empty payload still round-trips: the decoder ignores empty frames. */
    n = App_Cobs_Encode(in_empty, 0u, buf, sizeof(buf));
    check(n == 2, "encode empty length");
    {
        uint8_t out[APP_COBS_FRAME_MAX];
        size_t  out_len = 0u;
        (void)decode_stream(buf, (size_t)n, out, &out_len);
        check(out_len == 0u, "empty frame ignored");
    }
}

static void test_errors(void) {
    uint8_t       buf[APP_COBS_ENCODED_MAX];
    uint8_t       big[APP_COBS_FRAME_MAX + 1u];
    const uint8_t src[4] = {1, 2, 3, 4};

    memset(big, 0x11, sizeof(big));
    check(App_Cobs_Encode(0, 4u, buf, sizeof(buf)) < 0, "encode null src");
    check(App_Cobs_Encode(src, 4u, 0, sizeof(buf)) < 0, "encode null dst");
    check(App_Cobs_Encode(big, sizeof(big), buf, sizeof(buf)) < 0,
          "encode oversize payload");
    check(App_Cobs_Encode(src, 4u, buf, 2u) < 0, "encode small cap");
}

/* Every encoded byte except the trailing delimiter must be non-zero. */
static void test_no_inner_delimiter(const uint8_t *payload, size_t len) {
    uint8_t buf[APP_COBS_ENCODED_MAX];
    int     n = App_Cobs_Encode(payload, len, buf, sizeof(buf));

    check(n >= 2, "encode non-trivial length");
    if (n >= 2) {
        check(buf[n - 1] == 0x00u, "trailing delimiter present");
        for (int i = 0; i < n - 1; i++) {
            if (buf[i] == 0x00u) {
                check(0, "inner zero in encoded frame");
                break;
            }
        }
    }
}

static void test_round_trip(void) {
    uint8_t payload[APP_COBS_FRAME_MAX];
    uint8_t enc[APP_COBS_ENCODED_MAX];
    uint8_t out[APP_COBS_FRAME_MAX];
    static const size_t sizes[] = {0u, 1u, 2u, 63u, 64u, 253u, 254u, 255u,
                                   256u};
    uint32_t lcg                = 0x12345678u;

    for (size_t s = 0u; s < sizeof(sizes) / sizeof(sizes[0]); s++) {
        size_t len = sizes[s];

        for (size_t i = 0u; i < len; i++) {
            lcg     = lcg * 1103515245u + 12345u;
            payload[i] = (uint8_t)(lcg >> 16);
        }

        int n = App_Cobs_Encode(payload, len, enc, sizeof(enc));
        check(n > 0, "round trip encode");
        if (n <= 0) {
            continue;
        }
        {
            uint8_t ref[APP_COBS_ENCODED_MAX];
            size_t  ref_len = ref_encode(payload, len, ref);
            check(ref_len == (size_t)n, "matches reference length");
            check(memcmp(enc, ref, ref_len) == 0, "matches reference bytes");
        }

        size_t  out_len = 0u;
        unsigned frames  = decode_stream(enc, (size_t)n, out, &out_len);
        if (len == 0u) {
            check(frames == 0u, "empty payload ignored");
            check(out_len == 0u, "empty payload length");
        } else {
            check(frames == 1u, "round trip one frame");
            check(out_len == len, "round trip length");
            check(memcmp(out, payload, len) == 0, "round trip bytes");
        }

        test_no_inner_delimiter(payload, len);
    }
}

/* Patterns that stress the zero handling: all-zero, all-non-zero and a mix. */
static void test_patterns(void) {
    uint8_t payload[APP_COBS_FRAME_MAX];
    uint8_t enc[APP_COBS_ENCODED_MAX];
    uint8_t out[APP_COBS_FRAME_MAX];

    for (size_t len = 0u; len <= APP_COBS_FRAME_MAX; len++) {
        for (unsigned pattern = 0u; pattern < 3u; pattern++) {
            for (size_t i = 0u; i < len; i++) {
                if (pattern == 0u) {
                    payload[i] = 0x00u;
                } else if (pattern == 1u) {
                    payload[i] = 0xFFu;
                } else {
                    payload[i] = (i % 7u == 0u) ? 0x00u : (uint8_t)i;
                }
            }

            int n = App_Cobs_Encode(payload, len, enc, sizeof(enc));
            if (n <= 0) {
                check(0, "pattern encode");
                continue;
            }
            size_t  out_len = 0u;
            unsigned frames  = decode_stream(enc, (size_t)n, out, &out_len);
            if (len == 0u) {
                check(frames == 0u && out_len == 0u, "pattern empty frame");
            } else {
                check(frames == 1u && out_len == len, "pattern frame");
                check(memcmp(out, payload, len) == 0, "pattern bytes");
            }
        }
    }
}

static void test_back_to_back(void) {
    const uint8_t a[4] = {0x00, 0xAA, 0x00, 0xBB};
    const uint8_t b[2] = {0x11, 0x00};
    uint8_t       enc[2 * APP_COBS_ENCODED_MAX];
    size_t        n = 0u;

    int na = App_Cobs_Encode(a, sizeof(a), enc + n, sizeof(enc) - n);
    check(na > 0, "back-to-back first encode");
    if (na > 0) {
        n += (size_t)na;
    }
    int nb = App_Cobs_Encode(b, sizeof(b), enc + n, sizeof(enc) - n);
    check(nb > 0, "back-to-back second encode");
    if (nb > 0) {
        n += (size_t)nb;
    }

    /* Decode both frames; the helper copies only the first, so count frames. */
    AppCobsDecoder d;
    unsigned       frames = 0u;
    uint8_t        first[APP_COBS_FRAME_MAX];
    size_t         first_len = 0u;
    App_Cobs_DecoderInit(&d);
    for (size_t i = 0u; i < n; i++) {
        const uint8_t *frame = 0;
        size_t         flen  = 0u;
        if (App_Cobs_DecodeByte(&d, enc[i], &frame, &flen) == 1) {
            if (frames == 0u && flen <= APP_COBS_FRAME_MAX) {
                memcpy(first, frame, flen);
                first_len = flen;
            }
            frames++;
        }
    }
    check(frames == 2u, "back-to-back frame count");
    check(first_len == sizeof(a) && memcmp(first, a, sizeof(a)) == 0,
          "back-to-back first payload");
}

static void test_resync(void) {
    uint8_t       good[APP_COBS_ENCODED_MAX];
    const uint8_t payload[5] = {0x00, 0x01, 0x00, 0x02, 0x00};
    uint8_t       stream[64];
    size_t        n = 0u;

    /* A corrupt frame closed by its delimiter, then a valid frame. COBS cannot
     * detect the corruption, but the decoder must realign on the delimiter and
     * deliver the following frame intact. */
    stream[n++] = 0x05u;
    stream[n++] = 0x01u;
    stream[n++] = 0x02u;
    stream[n++] = 0x00u;
    int ge = App_Cobs_Encode(payload, sizeof(payload), good, sizeof(good));
    check(ge > 0, "resync encode");
    if (ge > 0) {
        memcpy(stream + n, good, (size_t)ge);
        n += (size_t)ge;
    }

    AppCobsDecoder d;
    unsigned       frames      = 0u;
    uint8_t        last[APP_COBS_FRAME_MAX];
    size_t         last_len    = 0u;
    App_Cobs_DecoderInit(&d);
    for (size_t i = 0u; i < n; i++) {
        const uint8_t *frame = 0;
        size_t         flen  = 0u;
        if (App_Cobs_DecodeByte(&d, stream[i], &frame, &flen) == 1) {
            if (flen <= APP_COBS_FRAME_MAX) {
                memcpy(last, frame, flen);
                last_len = flen;
            }
            frames++;
        }
    }
    check(frames == 2u, "resync frame count");
    check(last_len == sizeof(payload) &&
              memcmp(last, payload, sizeof(payload)) == 0,
          "resync payload");
}

static void test_overflow(void) {
    uint8_t big[APP_COBS_FRAME_MAX + 1u];
    uint8_t enc[2 * APP_COBS_ENCODED_MAX];
    const uint8_t small[3] = {0x00, 0x42, 0x00};
    size_t  n              = 0u;
    int     saw_drop       = 0;

    memset(big, 0x33, sizeof(big));
    int ne = ref_encode(big, sizeof(big), enc);
    n += (size_t)ne;
    int gs = App_Cobs_Encode(small, sizeof(small), enc + n, sizeof(enc) - n);
    check(gs > 0, "overflow follow-up encode");
    n += (size_t)gs;

    AppCobsDecoder d;
    App_Cobs_DecoderInit(&d);
    for (size_t i = 0u; i < n; i++) {
        const uint8_t *frame = 0;
        size_t         flen  = 0u;
        int            r = App_Cobs_DecodeByte(&d, enc[i], &frame, &flen);
        if (r == -1) {
            saw_drop = 1;
        }
        if (r == 1) {
            check(flen == sizeof(small), "recovered frame after drop");
        }
    }
    check(saw_drop == 1, "oversize frame dropped");
}

int main(void) {
    test_known_vectors();
    test_errors();
    test_round_trip();
    test_patterns();
    test_back_to_back();
    test_resync();
    test_overflow();

    if (s_failures != 0) {
        printf("%d FAILURES\n", s_failures);
        return 1;
    }
    printf("test_cobs OK\n");
    return 0;
}
