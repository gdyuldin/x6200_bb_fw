#include "app_hostlink_ext.h"

#include <string.h>

#include "app_scheduler.h"
#include "app_stream.h"
#include "app_telemetry.h"
#include "bsp_irq.h"
#include "bsp_log.h"
#include "bsp_memory.h"
#include "sdr_agc.h"
#include "sdr_cessb.h"
#include "sdr_cw.h"
#include "sdr_tx.h"

#define LOG_TAG "app.hostlink_ext"

/* Extended register map (see app_hostlink_ext.h). */
#define HOSTLINK_EXT_MAGIC_ADDR   0x4000u
#define HOSTLINK_EXT_MAGIC_LEN    8u
#define HOSTLINK_EXT_CMD_ADDR     0x4100u
#define HOSTLINK_EXT_CMD_WORDS    64u
#define HOSTLINK_EXT_CMD_BYTES    (HOSTLINK_EXT_CMD_WORDS * 4u)

/* Layout revision, read-only and advertised to the host; a host uses the page
 * only when it understands this revision. */
#define HOSTLINK_EXT_LAYOUT_VERSION 1u

/* Info block, readable with the page closed: layout version, audio sample rate,
 * samples per audio frame. */
#define HOSTLINK_EXT_READ_ADDR    0x4008u
#define HOSTLINK_EXT_READ_WORDS   3u
#define HOSTLINK_EXT_READ_BYTES   (HOSTLINK_EXT_READ_WORDS * 4u)

/* Command block word indexes (address 0x4100 + idx * 4). */
enum {
    HOSTLINK_EXT_CMD_IDX_TX_FILTER = 0,
    HOSTLINK_EXT_CMD_IDX_CESSB     = 1,
    HOSTLINK_EXT_CMD_IDX_CW_PEAK   = 2,
    HOSTLINK_EXT_CMD_IDX_STREAM    = 3,
    HOSTLINK_EXT_CMD_IDX_AUDIO     = 4,
    HOSTLINK_EXT_CMD_IDX_DEMOD_TAP = 5,
    HOSTLINK_EXT_CMD_IDX_TELEMETRY = 6,
    HOSTLINK_EXT_CMD_IDX_AGC       = 7,
};

/* Opens the page; a command block is ignored until this matches. */
static const uint8_t s_ext_magic[HOSTLINK_EXT_MAGIC_LEN] = {
    'R', '2', 'R', 'F', 'E', '_', 'F', 'W'
};

static const uint32_t s_info_words[HOSTLINK_EXT_READ_WORDS] = {
    HOSTLINK_EXT_LAYOUT_VERSION,
    APP_STREAM_SAMPLE_RATE_HZ,
    APP_STREAM_FRAME_SAMPLES,
};

static uint8_t           s_magic_rx[HOSTLINK_EXT_MAGIC_LEN] BSP_RAM_D1_BSS;
static uint32_t          s_cmd_words_rx[HOSTLINK_EXT_CMD_WORDS] BSP_RAM_D1_BSS;
static uint32_t          s_cmd_words_shadow[HOSTLINK_EXT_CMD_WORDS] BSP_RAM_D1_BSS;
static volatile bool     s_magic_dirty;
static volatile bool     s_cmd_words_dirty;
static bool              s_ext_active;

static void hostlink_ext_tx_filter(uint32_t value);
static void hostlink_ext_cessb(uint32_t value);
static void hostlink_ext_cw_peak(uint32_t value);
static void hostlink_ext_stream(uint32_t value);
static void hostlink_ext_audio(uint32_t value);
static void hostlink_ext_demod_tap(uint32_t value);
static void hostlink_ext_telemetry(uint32_t value);
static void hostlink_ext_agc(uint32_t value);

static void (*const s_cmd_handlers[HOSTLINK_EXT_CMD_WORDS])(uint32_t) = {
    [HOSTLINK_EXT_CMD_IDX_TX_FILTER] = hostlink_ext_tx_filter,
    [HOSTLINK_EXT_CMD_IDX_CESSB]     = hostlink_ext_cessb,
    [HOSTLINK_EXT_CMD_IDX_CW_PEAK]   = hostlink_ext_cw_peak,
    [HOSTLINK_EXT_CMD_IDX_STREAM]    = hostlink_ext_stream,
    [HOSTLINK_EXT_CMD_IDX_AUDIO]     = hostlink_ext_audio,
    [HOSTLINK_EXT_CMD_IDX_DEMOD_TAP] = hostlink_ext_demod_tap,
    [HOSTLINK_EXT_CMD_IDX_TELEMETRY] = hostlink_ext_telemetry,
    [HOSTLINK_EXT_CMD_IDX_AGC]       = hostlink_ext_agc,
};

bool App_HostLinkExt_Write(uint16_t reg, const uint8_t *data, size_t len) {
    if (data == 0 || len == 0u) {
        return false;
    }

    if (reg == HOSTLINK_EXT_MAGIC_ADDR) {
        size_t n = (len < HOSTLINK_EXT_MAGIC_LEN) ? len
                                                  : HOSTLINK_EXT_MAGIC_LEN;
        memcpy(s_magic_rx, data, n);
        s_magic_dirty = true;
        App_Scheduler_Notify(APP_SCHED_EV_HOSTLINK_EXT);
        return true;
    }

    if (reg >= HOSTLINK_EXT_CMD_ADDR &&
        reg < HOSTLINK_EXT_CMD_ADDR + HOSTLINK_EXT_CMD_BYTES) {
        size_t rel = (size_t)(reg - HOSTLINK_EXT_CMD_ADDR);

        if ((reg & 3u) != 0u || (len & 3u) != 0u ||
            rel + len > HOSTLINK_EXT_CMD_BYTES) {
            LOG_DEBUG("ext cmd write rejected reg %u len %u",
                      (unsigned)reg, (unsigned)len);
            return true;
        }
        memcpy((uint8_t *)s_cmd_words_rx + rel, data, len);
        s_cmd_words_dirty = true;
        App_Scheduler_Notify(APP_SCHED_EV_HOSTLINK_EXT);
        return true;
    }

    return false;
}

size_t App_HostLinkExt_Read(uint16_t reg, uint8_t *dst, size_t cap) {
    size_t off;
    size_t n;

    if (dst == 0 || cap == 0u) {
        return 0u;
    }
    if (reg < HOSTLINK_EXT_READ_ADDR ||
        reg >= HOSTLINK_EXT_READ_ADDR + HOSTLINK_EXT_READ_BYTES) {
        return 0u;
    }
    off = (size_t)(reg - HOSTLINK_EXT_READ_ADDR);
    n   = HOSTLINK_EXT_READ_BYTES - off;
    if (n > cap) {
        n = cap;
    }
    memcpy(dst, (const uint8_t *)s_info_words + off, n);
    return n;
}

/* TX filter: f_low is the HPF edge in bits 31..16, f_high the LPF edge in
 * 15..0, matching the base-block RX filter packing.  The setter validates the
 * band and logs the rejection. */
static void hostlink_ext_tx_filter(uint32_t value) {
    int32_t low  = (int16_t)(value >> 16);
    int32_t high = (int16_t)(value & 0xFFFFu);

    Sdr_Tx_SetFilterFreq((uint32_t)low, (uint32_t)high);
}

/* CESSB: bit0 = enable, bits 8..15 = level in 0.1 dB (0..60). */
static void hostlink_ext_cessb(uint32_t value) {
    bool     on;
    uint32_t tenths;

    if (value == 0xFFFFFFFFu) {
        return;
    }

    on     = (value & 1u) != 0u;
    tenths = (value >> 8) & 0xFFu;
    if (tenths > 60u) {
        tenths = 60u;
    }

    Sdr_Cessb_SetParams(on, (float)tenths / 10.0f);
    LOG_DEBUG("cessb %s, level %u.%u dB", on ? "enabled" : "disabled",
              (unsigned)(tenths / 10u), (unsigned)(tenths % 10u));
}

/* CW peak: bit0 = enable, bits 8..15 = Q in 0.1 (clamped by the SDR setter). */
static void hostlink_ext_cw_peak(uint32_t value) {
    bool     on;
    uint32_t tenths;

    if (value == 0xFFFFFFFFu) {
        return;
    }

    on     = (value & 1u) != 0u;
    tenths = (value >> 8) & 0xFFu;

    Sdr_CW_SetPeak(on, (float)tenths / 10.0f);
    LOG_DEBUG("cw peak %s, q %u.%u", on ? "enabled" : "disabled",
              (unsigned)(tenths / 10u), (unsigned)(tenths % 10u));
}

/* Stream mode: bits 0..7, 0 = default framing, 1 = custom framing. */
static void hostlink_ext_stream(uint32_t value) {
    if (value == 0xFFFFFFFFu) {
        return;
    }
    App_Stream_SetMode((value & 0xFFu) == 1u ? APP_STREAM_MODE_CUSTOM
                                             : APP_STREAM_MODE_DEFAULT);
}

/* Stream audio routes: bit0 DEMOD, bit1 PLAY, bit2 MIC, bit3 TXIN. */
static void hostlink_ext_audio(uint32_t value) {
    if (value == 0xFFFFFFFFu) {
        return;
    }
    App_Stream_SetHostAudioRoutes((uint8_t)(value & APP_STREAM_ROUTE_ALL));
}

/* Demod stream tap: bits 0..7, 0 = raw demodulated, 1 = processed audio. */
static void hostlink_ext_demod_tap(uint32_t value) {
    if (value == 0xFFFFFFFFu) {
        return;
    }
    App_Stream_SetDemodTap((value & 0xFFu) == 1u ? APP_STREAM_TAP_AUDIO
                                                 : APP_STREAM_TAP_DEMOD);
}

/* Telemetry profile: bits 0..7, 0 = OEM packet, 1 = new packet. The new packet
 * is only sendable as COBS chunks, so enable the custom framing with it. */
static void hostlink_ext_telemetry(uint32_t value) {
    uint8_t profile;

    if (value == 0xFFFFFFFFu) {
        return;
    }
    profile = (value & 0xFFu) == 1u ? 1u : 0u;
    if (profile == 1u && App_Stream_GetMode() != APP_STREAM_MODE_CUSTOM) {
        App_Stream_SetMode(APP_STREAM_MODE_CUSTOM);
        LOG_INFO("telemetry profile 1 selects custom framing");
    }
    App_Telemetry_SetProfile(profile);
}

/* AGC: bits 0..7 = noise threshold delta in dB (0..50, clamped); the remaining
 * bits are reserved for future AGC settings. */
static void hostlink_ext_agc(uint32_t value) {
    uint32_t db;

    if (value == 0xFFFFFFFFu) {
        return;
    }
    db = value & 0xFFu;
    if (db > 50u) {
        db = 50u;
    }
    Sdr_AGC_SetNoiseDeltaDb((float)db);
    LOG_DEBUG("agc noise delta %u dB", (unsigned)db);
}

static void hostlink_ext_task(void) {
    if (s_magic_dirty) {
        uint8_t  magic[HOSTLINK_EXT_MAGIC_LEN];
        uint32_t basepri = Bsp_Irq_SaveLow();
        memcpy(magic, s_magic_rx, sizeof(magic));
        s_magic_dirty = false;
        Bsp_Irq_RestoreLow(basepri);

        if (memcmp(magic, s_ext_magic, HOSTLINK_EXT_MAGIC_LEN) == 0) {
            if (!s_ext_active) {
                s_ext_active = true;
                LOG_INFO("ext protocol enabled");
            }
        } else {
            LOG_DEBUG("ext magic mismatch, page stays closed");
        }
    }

    if (s_cmd_words_dirty) {
        uint32_t snapshot[HOSTLINK_EXT_CMD_WORDS];
        uint32_t basepri = Bsp_Irq_SaveLow();
        memcpy(snapshot, s_cmd_words_rx, sizeof(snapshot));
        s_cmd_words_dirty = false;
        Bsp_Irq_RestoreLow(basepri);

        for (uint32_t i = 0; i < HOSTLINK_EXT_CMD_WORDS; ++i) {
            if (snapshot[i] == s_cmd_words_shadow[i]) {
                continue;
            }
            s_cmd_words_shadow[i] = snapshot[i];
            if (!s_ext_active) {
                LOG_DEBUG("ext cmd[%u] ignored, page closed", (unsigned)i);
                continue;
            }
            if (s_cmd_handlers[i] != 0) {
                s_cmd_handlers[i](snapshot[i]);
            }
        }
    }
}

int App_HostLinkExt_Init(void) {
    /* Both at the "not sent" sentinel: a host that writes one word must not
     * apply the zeros of the words it never wrote (BSS) to the others. */
    memset(s_cmd_words_rx, 0xFF, sizeof(s_cmd_words_rx));
    memset(s_cmd_words_shadow, 0xFF, sizeof(s_cmd_words_shadow));
    s_magic_dirty     = false;
    s_cmd_words_dirty = false;
    s_ext_active      = false;

    return App_Scheduler_AddEvent(hostlink_ext_task, APP_SCHED_EV_HOSTLINK_EXT);
}
