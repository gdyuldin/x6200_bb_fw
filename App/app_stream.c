#include "app_stream.h"

#include <string.h>

#include "app_cobs.h"
#include "app_scheduler.h"
#include "bsp_irq.h"
#include "bsp_log.h"
#include "bsp_memory.h"
#include "bsp_uart.h"

#define LOG_TAG "app.stream"

/* Equal-length telemetry chunks; the packet length need not be a multiple. */
#define APP_STREAM_TELEM_CHUNK   92u

/* Chunks encoded per 1 ms receive-task step: a whole packet takes a few steps
 * instead of one long burst, while the 48 ms spectrum period has ample slack. */
#define APP_STREAM_TELEM_CHUNKS_PER_STEP 2u

/* Frames per transmit priority ring and samples per receive audio ring. */
#define APP_STREAM_TX_QUEUE      16u
#define APP_STREAM_RX_SAMPLES    1024u

/* A whole packet is queued chunk by chunk before the pump starts, so the ring
 * must hold every chunk of the largest wire frame; the size stays a power of
 * two because the ring indexes with a mask. */
_Static_assert((APP_STREAM_TX_QUEUE & (APP_STREAM_TX_QUEUE - 1u)) == 0u,
               "tx queue size must be a power of two");
_Static_assert(APP_STREAM_TX_QUEUE - 1u >=
                   (APP_STREAM_WIRE_MAX + APP_STREAM_TELEM_CHUNK - 1u) /
                       APP_STREAM_TELEM_CHUNK,
               "tx queue must hold a whole chunked frame");

/* Default-framing SLIP, single trailing END (a leading END would form an empty
 * frame between packets). */
#define APP_STREAM_SLIP_END      0xC0u
#define APP_STREAM_SLIP_ESC      0xDBu
#define APP_STREAM_SLIP_ESC_END  0xDCu
#define APP_STREAM_SLIP_ESC_ESC  0xDDu

/* Wire payload of an audio frame: type, seq and the mono samples. */
#define APP_STREAM_AUDIO_PAYLOAD (2u + 2u * APP_STREAM_FRAME_SAMPLES)

/* Receive byte polling period; the USART2 receive ring is drained here. */
#define APP_STREAM_RX_PERIOD_MS  1u

/* Drop/underrun report period; a host cannot act on a loss, so a warning is
 * enough and is rate-limited to one line per period. */
#define APP_STREAM_STATS_PERIOD_MS 1000u

typedef struct {
    uint16_t len;
    uint8_t  data[APP_COBS_ENCODED_MAX];
} AppStreamTxFrame;

typedef struct {
    uint16_t        head;
    uint16_t        tail;
    AppStreamTxFrame frame[APP_STREAM_TX_QUEUE];
} AppStreamTxRing;

typedef struct {
    uint16_t head;
    uint16_t tail;
    int16_t  data[APP_STREAM_RX_SAMPLES];
} AppStreamRxRing;

/* Incremental chunked-telemetry sweep: the packet stays owned by the caller and
 * must not change until the last chunk has been queued. */
typedef struct {
    const uint8_t *packet;
    size_t         len;
    size_t         off;
    uint8_t        frame_id;
    bool           active;
} AppStreamTelemetrySend;

static AppStreamMode s_mode       = APP_STREAM_MODE_DEFAULT;
static AppStreamMode s_framing    = APP_STREAM_MODE_DEFAULT;
static uint8_t       s_audio_routes;
static AppStreamTapPoint s_demod_tap = APP_STREAM_TAP_DEMOD;
static bool          s_busy;
static uint8_t       s_telem_frame_id;
static uint8_t       s_audio_seq;
static AppStreamTxRing        s_audio_tx BSP_RAM_D1_BSS;
static AppStreamTxRing        s_telem_tx BSP_RAM_D1_BSS;
static AppStreamTelemetrySend s_telem_send;
static AppStreamRxRing        s_rx_play BSP_RAM_D1_BSS;
static AppStreamRxRing        s_rx_txin BSP_RAM_D1_BSS;
static AppCobsDecoder         s_rx_dec;
static AppStreamStats    s_stats;
static struct {
    uint32_t tx_drops;
    uint32_t rx_drops;
    uint32_t rx_underruns;
    uint32_t uart_drops;
} s_stats_last;
static uint8_t s_dma_buf[APP_STREAM_WIRE_MAX]
    __attribute__((section(".dma_d2"), aligned(32)));

static void stream_pump(void);
static void stream_apply(void);
static void stream_rx_task(void);
static void stream_stats_task(void);
static void stream_tx_done(int status, void *ctx);
static void telemetry_step(void);

static uint16_t tx_mask(void) {
    return APP_STREAM_TX_QUEUE - 1u;
}

static bool tx_push(AppStreamTxRing *r, const uint8_t *data, uint16_t len) {
    uint16_t next = (uint16_t)((r->head + 1u) & tx_mask());

    if (next == r->tail) {
        return false;
    }
    r->frame[r->head].len = len;
    memcpy(r->frame[r->head].data, data, len);
    r->head = next;
    return true;
}

static const uint8_t *tx_peek(const AppStreamTxRing *r, uint16_t *len) {
    if (r->head == r->tail) {
        return 0;
    }
    *len = r->frame[r->tail].len;
    return r->frame[r->tail].data;
}

static void tx_pop(AppStreamTxRing *r) {
    if (r->head != r->tail) {
        r->tail = (uint16_t)((r->tail + 1u) & tx_mask());
    }
}

static void tx_reset(AppStreamTxRing *r) {
    r->head = 0u;
    r->tail = 0u;
}

static AppStreamRxRing *rx_ring_for(uint8_t type) {
    if (type == APP_STREAM_FRAME_PLAY) {
        return &s_rx_play;
    }
    if (type == APP_STREAM_FRAME_TXIN) {
        return &s_rx_txin;
    }
    return 0;
}

static uint8_t rx_route_for(uint8_t type) {
    if (type == APP_STREAM_FRAME_PLAY) {
        return APP_STREAM_ROUTE_PLAY;
    }
    if (type == APP_STREAM_FRAME_TXIN) {
        return APP_STREAM_ROUTE_TXIN;
    }
    return 0u;
}

static void rx_push_sample(AppStreamRxRing *r, int16_t sample) {
    uint16_t next = (uint16_t)((r->head + 1u) & (APP_STREAM_RX_SAMPLES - 1u));

    if (next == r->tail) {
        s_stats.rx_drops++;
        return;
    }
    r->data[r->head] = sample;
    r->head = next;
}

static void rx_reset(AppStreamRxRing *r) {
    r->head = 0u;
    r->tail = 0u;
}

static size_t slip_encode(const uint8_t *src, size_t len, uint8_t *dst) {
    size_t n = 0u;

    for (size_t i = 0u; i < len; i++) {
        if (src[i] == APP_STREAM_SLIP_END) {
            dst[n++] = APP_STREAM_SLIP_ESC;
            dst[n++] = APP_STREAM_SLIP_ESC_END;
        } else if (src[i] == APP_STREAM_SLIP_ESC) {
            dst[n++] = APP_STREAM_SLIP_ESC;
            dst[n++] = APP_STREAM_SLIP_ESC_ESC;
        } else {
            dst[n++] = src[i];
        }
    }
    dst[n++] = APP_STREAM_SLIP_END;
    return n;
}

static void telemetry_cancel(void) {
    s_telem_send.active = false;
    s_telem_send.off    = 0u;
}

/* Switch the applied framing once the channel is idle, dropping any frames that
 * were queued under the old framing so none is split across the two. */
static void stream_apply(void) {
    uint32_t base;

    if (s_busy || s_framing == s_mode) {
        return;
    }
    s_framing = s_mode;
    base      = Bsp_Irq_SaveLow();
    tx_reset(&s_audio_tx);
    tx_reset(&s_telem_tx);
    telemetry_cancel();
    Bsp_Irq_RestoreLow(base);
    LOG_INFO("stream framing %s",
             s_framing == APP_STREAM_MODE_CUSTOM ? "custom" : "default");
}

/* Start the next queued frame: audio first, then telemetry. */
static void stream_pump(void) {
    const uint8_t *data       = 0;
    uint16_t       len        = 0u;
    bool           from_audio = false;
    uint32_t       base       = Bsp_Irq_SaveLow();

    if (!s_busy && s_framing == APP_STREAM_MODE_CUSTOM) {
        data = tx_peek(&s_audio_tx, &len);
        if (data != 0) {
            from_audio = true;
        } else {
            data = tx_peek(&s_telem_tx, &len);
        }
        if (data != 0) {
            memcpy(s_dma_buf, data, len);
            if (from_audio) {
                tx_pop(&s_audio_tx);
            } else {
                tx_pop(&s_telem_tx);
            }
            s_busy = true;
        }
    }
    Bsp_Irq_RestoreLow(base);

    if (data != 0 &&
        Bsp_Uart_WriteAsync(BSP_UART_AUX, s_dma_buf, len, stream_tx_done, 0) != 0) {
        base   = Bsp_Irq_SaveLow();
        s_busy = false;
        s_stats.tx_drops++;
        Bsp_Irq_RestoreLow(base);
        stream_pump();
    }
}

static void stream_tx_done(int status, void *ctx) {
    uint32_t base;

    (void)status;
    (void)ctx;
    base   = Bsp_Irq_SaveLow();
    s_busy = false;
    Bsp_Irq_RestoreLow(base);

    stream_apply();
    stream_pump();
}

static void stream_send_default_telemetry(const uint8_t *packet, size_t len) {
    uint32_t base;
    bool     start = false;
    size_t   n     = 0u;

    base = Bsp_Irq_SaveLow();
    if (!s_busy) {
        n      = slip_encode(packet, len, s_dma_buf);
        s_busy = true;
        start  = true;
    }
    Bsp_Irq_RestoreLow(base);

    if (!start) {
        s_stats.tx_drops++;
        return;
    }
    if (Bsp_Uart_WriteAsync(BSP_UART_AUX, s_dma_buf, (uint16_t)n, stream_tx_done,
                            0) != 0) {
        base   = Bsp_Irq_SaveLow();
        s_busy = false;
        s_stats.tx_drops++;
        Bsp_Irq_RestoreLow(base);
    }
}

/* Begin a chunked telemetry sweep. The caller keeps the packet unchanged until
 * it is no longer pending; the receive task finishes queueing it. */
static void telemetry_start(const uint8_t *packet, size_t len) {
    uint32_t base = Bsp_Irq_SaveLow();

    s_telem_send.packet   = packet;
    s_telem_send.len      = len;
    s_telem_send.off      = 0u;
    s_telem_send.frame_id = s_telem_frame_id++;
    s_telem_send.active   = true;
    Bsp_Irq_RestoreLow(base);
}

/* Queue up to APP_STREAM_TELEM_CHUNKS_PER_STEP chunks of the active sweep, then
 * let the pump start the next transfer. Encoding runs outside the mask; the
 * packet is stable until the sweep ends, which the state update is checked
 * against so a framing switch or reset cannot enqueue a stale chunk. */
static void telemetry_step(void) {
    uint8_t payload[4u + APP_STREAM_TELEM_CHUNK];
    uint8_t enc[APP_COBS_ENCODED_MAX];

    for (uint32_t step = 0u; step < APP_STREAM_TELEM_CHUNKS_PER_STEP; step++) {
        const uint8_t *packet;
        size_t         off;
        size_t         n;
        uint8_t        id;
        int            el;
        uint32_t       base = Bsp_Irq_SaveLow();

        if (!s_telem_send.active) {
            Bsp_Irq_RestoreLow(base);
            break;
        }
        packet = s_telem_send.packet;
        off    = s_telem_send.off;
        id     = s_telem_send.frame_id;
        n      = s_telem_send.len - off;
        Bsp_Irq_RestoreLow(base);

        if (n > APP_STREAM_TELEM_CHUNK) {
            n = APP_STREAM_TELEM_CHUNK;
        }
        payload[0] = APP_STREAM_FRAME_TELEM;
        payload[1] = id;
        payload[2] = (uint8_t)(off & 0xFFu);
        payload[3] = (uint8_t)((off >> 8) & 0xFFu);
        memcpy(payload + 4u, packet + off, n);

        el = App_Cobs_Encode(payload, 4u + n, enc, sizeof(enc));

        base = Bsp_Irq_SaveLow();
        if (s_telem_send.active && s_telem_send.off == off) {
            if (el <= 0 || !tx_push(&s_telem_tx, enc, (uint16_t)el)) {
                s_stats.tx_drops++;
            }
            s_telem_send.off = off + n;
            if (s_telem_send.off >= s_telem_send.len) {
                telemetry_cancel();
            }
        }
        Bsp_Irq_RestoreLow(base);
    }
    stream_pump();
}

static void stream_rx_frame(const uint8_t *frame, size_t len) {
    AppStreamRxRing *r;
    uint8_t          type;

    if (len != APP_STREAM_AUDIO_PAYLOAD) {
        s_stats.rx_drops++;
        return;
    }
    type = frame[0];
    r    = rx_ring_for(type);
    if (r == 0 || (s_audio_routes & rx_route_for(type)) == 0u) {
        s_stats.rx_drops++;
        return;
    }
    for (size_t i = 0u; i < APP_STREAM_FRAME_SAMPLES; i++) {
        int16_t sample = (int16_t)((uint16_t)frame[2u + 2u * i] |
                                   ((uint16_t)frame[3u + 2u * i] << 8));
        rx_push_sample(r, sample);
    }
}

static void stream_rx_task(void) {
    uint8_t byte;

    /* The receive direction is shared by mode: default framing is polled by the
     * host command module, custom framing (COBS audio) is decoded here. */
    if (s_mode != APP_STREAM_MODE_CUSTOM) {
        return;
    }
    while (Bsp_Uart_ReadChar(BSP_UART_AUX, &byte) == 1) {
        const uint8_t *frame = 0;
        size_t         len   = 0u;

        if (App_Cobs_DecodeByte(&s_rx_dec, byte, &frame, &len) == 1) {
            stream_rx_frame(frame, len);
        }
    }
    telemetry_step();
    /* Start any frame queued from the audio ISR; the channel is idle here. */
    stream_pump();
}

/* Report host audio loss once per period. A host cannot recover a dropped or
 * short frame, so this is a warning, not an error, and it stays quiet while the
 * counters do not move. */
static void stream_stats_task(void) {
    AppStreamStats snapshot;
    uint32_t       uart_now;
    uint32_t       tx_drops;
    uint32_t       rx_drops;
    uint32_t       rx_underruns;
    uint32_t       uart_drops;

    App_Stream_GetStats(&snapshot);
    uart_now = (uint32_t)Bsp_Uart_RxDropped(BSP_UART_AUX);

    tx_drops     = snapshot.tx_drops - s_stats_last.tx_drops;
    rx_drops     = snapshot.rx_drops - s_stats_last.rx_drops;
    rx_underruns = snapshot.rx_underruns - s_stats_last.rx_underruns;
    uart_drops   = uart_now - s_stats_last.uart_drops;

    if (tx_drops != 0u || rx_drops != 0u || rx_underruns != 0u ||
        uart_drops != 0u) {
        LOG_WARN("host audio loss: tx drops %u, rx drops %u, rx underruns %u, "
                 "uart rx drops %u",
                 (unsigned)tx_drops, (unsigned)rx_drops,
                 (unsigned)rx_underruns, (unsigned)uart_drops);
    }

    s_stats_last.tx_drops     = snapshot.tx_drops;
    s_stats_last.rx_drops     = snapshot.rx_drops;
    s_stats_last.rx_underruns = snapshot.rx_underruns;
    s_stats_last.uart_drops   = uart_now;
}

int App_Stream_Init(void) {
    App_Cobs_DecoderInit(&s_rx_dec);
    tx_reset(&s_audio_tx);
    tx_reset(&s_telem_tx);
    rx_reset(&s_rx_play);
    rx_reset(&s_rx_txin);
    s_mode           = APP_STREAM_MODE_DEFAULT;
    s_framing        = APP_STREAM_MODE_DEFAULT;
    s_audio_routes   = 0u;
    s_demod_tap      = APP_STREAM_TAP_DEMOD;
    s_busy           = false;
    s_telem_frame_id = 0u;
    s_audio_seq      = 0u;
    s_telem_send.packet = 0;
    s_telem_send.len    = 0u;
    telemetry_cancel();
    memset(&s_stats, 0, sizeof(s_stats));
    memset(&s_stats_last, 0, sizeof(s_stats_last));

    if (Bsp_Uart_StartRx(BSP_UART_AUX) != 0) {
        LOG_ERROR("host uart rx start failed");
        return -1;
    }
    if (App_Scheduler_Add(stream_rx_task, APP_STREAM_RX_PERIOD_MS) != 0) {
        LOG_ERROR("rx task not registered");
        return -1;
    }
    if (App_Scheduler_Add(stream_stats_task, APP_STREAM_STATS_PERIOD_MS) != 0) {
        LOG_ERROR("stats task not registered");
        return -1;
    }
    LOG_INFO("stream ready, framing %s",
             s_framing == APP_STREAM_MODE_CUSTOM ? "custom" : "default");
    return 0;
}

void App_Stream_SetMode(AppStreamMode mode) {
    if (mode == s_mode) {
        return;
    }
    s_mode = mode;
    if (s_mode == APP_STREAM_MODE_CUSTOM) {
        /* Discard any default-framing bytes already in the decoder. */
        App_Cobs_DecoderInit(&s_rx_dec);
    }
    stream_apply();
}

AppStreamMode App_Stream_GetMode(void) {
    return s_mode;
}

void App_Stream_SetHostAudioRoutes(uint8_t routes) {
    routes &= (uint8_t)APP_STREAM_ROUTE_ALL;
    if (routes == s_audio_routes) {
        return;
    }
    s_audio_routes = routes;
    LOG_INFO("stream audio routes 0x%02X", (unsigned)routes);
}

uint8_t App_Stream_GetHostAudioRoutes(void) {
    return s_audio_routes;
}

void App_Stream_SetDemodTap(AppStreamTapPoint tap) {
    if (tap != APP_STREAM_TAP_DEMOD && tap != APP_STREAM_TAP_AUDIO) {
        return;
    }
    if (tap == s_demod_tap) {
        return;
    }
    s_demod_tap = tap;
    LOG_INFO("stream demod tap %s",
             tap == APP_STREAM_TAP_AUDIO ? "audio" : "raw");
}

AppStreamTapPoint App_Stream_GetDemodTap(void) {
    return s_demod_tap;
}

void App_Stream_SendTelemetry(const uint8_t *packet, size_t len) {
    if (packet == 0 || len == 0u) {
        return;
    }
    if (s_framing == APP_STREAM_MODE_DEFAULT) {
        stream_send_default_telemetry(packet, len);
    } else {
        telemetry_start(packet, len);
    }
}

bool App_Stream_TelemetryPending(void) {
    return s_telem_send.active;
}

void App_Stream_SendAudio(uint8_t type, const int16_t *pcm, size_t samples) {
    uint8_t payload[APP_STREAM_AUDIO_PAYLOAD];
    uint8_t enc[APP_COBS_ENCODED_MAX];
    uint8_t need;
    uint8_t seq;
    int     el;

    if (pcm == 0 || samples != APP_STREAM_FRAME_SAMPLES) {
        return;
    }
    if (s_framing != APP_STREAM_MODE_CUSTOM) {
        return;
    }
    if (type == APP_STREAM_FRAME_DEMOD) {
        need = APP_STREAM_ROUTE_DEMOD;
    } else if (type == APP_STREAM_FRAME_MIC) {
        need = APP_STREAM_ROUTE_MIC;
    } else {
        return;
    }
    if ((s_audio_routes & need) == 0u) {
        return;
    }
    seq = s_audio_seq++;

    payload[0] = type;
    payload[1] = seq;
    for (size_t i = 0u; i < APP_STREAM_FRAME_SAMPLES; i++) {
        payload[2u + 2u * i] = (uint8_t)((uint16_t)pcm[i] & 0xFFu);
        payload[3u + 2u * i] = (uint8_t)(((uint16_t)pcm[i] >> 8) & 0xFFu);
    }

    el = App_Cobs_Encode(payload, sizeof(payload), enc, sizeof(enc));
    if (el <= 0) {
        s_stats.tx_drops++;
        return;
    }
    {
        uint32_t base = Bsp_Irq_SaveLow();
        if (!tx_push(&s_audio_tx, enc, (uint16_t)el)) {
            s_stats.tx_drops++;
        }
        Bsp_Irq_RestoreLow(base);
    }
    /* The transmit pump is left to the done callback / the receive task; this
     * runs in the audio ISR and must not start a DMA. */
}

size_t App_Stream_ReadAudio(uint8_t type, int16_t *pcm, size_t samples) {
    AppStreamRxRing *r = rx_ring_for(type);
    size_t           got = 0u;
    uint32_t         base;

    if (r == 0 || pcm == 0 || samples == 0u) {
        return 0u;
    }
    base = Bsp_Irq_SaveLow();
    while (got < samples && r->tail != r->head) {
        pcm[got++] = r->data[r->tail];
        r->tail    = (uint16_t)((r->tail + 1u) & (APP_STREAM_RX_SAMPLES - 1u));
    }
    Bsp_Irq_RestoreLow(base);

    if (got < samples) {
        s_stats.rx_underruns++;
    }
    return got;
}

void App_Stream_GetStats(AppStreamStats *out) {
    uint32_t base;

    if (out == 0) {
        return;
    }
    base = Bsp_Irq_SaveLow();
    *out = s_stats;
    Bsp_Irq_RestoreLow(base);
}
