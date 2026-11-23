#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Custom host data stream over USART2: framing mode, the host audio-processing
 * enable, the wire frame types, and the capabilities a host reads to discover
 * support. Owns the framing, the transmit queue and the receive assembler;
 * App_Telemetry and App_Radio are its producers and consumers.
 *
 * The transmit side has two framings. In the default mode the telemetry packet
 * is sent whole with SLIP, as before. In the custom mode the telemetry packet
 * is split into equal COBS chunks and audio frames are interleaved, with audio
 * taking priority over telemetry. The host->MCU direction carries only audio,
 * decoded and queued per frame type.
 *
 * When host audio is enabled the stream carries a full-duplex audio path whose
 * tap and inject points follow the current radio mode: while receiving the host
 * decodes the demodulated audio and returns the playback audio, while
 * transmitting it encodes the microphone audio and returns the modulator input.
 * The firmware re-routes on every radio-mode change (PTT), so the host follows
 * the frame types it receives and never needs a per-PTT command.
 */

/* Protocol and capability contract. */
#define APP_STREAM_PROTO_VER      1u
#define APP_STREAM_SAMPLE_RATE_HZ 24000u
#define APP_STREAM_FRAME_SAMPLES  64u

/* Largest wire frame the stream may build (the telemetry packet in the default
 * SLIP framing). */
#define APP_STREAM_WIRE_MAX       1106u

/* Capability bits, reported in bits 8..15 of the caps word. */
#define APP_STREAM_CAP_CUSTOM     (1u << 0)
#define APP_STREAM_CAP_HOST_AUDIO (1u << 1)

/* Wire frame types. */
#define APP_STREAM_FRAME_DEMOD 0x01u /* MCU -> host, receive demodulated audio */
#define APP_STREAM_FRAME_PLAY  0x02u /* host -> MCU, receive decoded playback  */
#define APP_STREAM_FRAME_MIC   0x03u /* MCU -> host, transmit microphone audio */
#define APP_STREAM_FRAME_TXIN  0x04u /* host -> MCU, transmit modulator input  */
#define APP_STREAM_FRAME_TELEM 0x10u /* MCU -> host, telemetry chunk           */

typedef enum {
    APP_STREAM_MODE_DEFAULT = 0,
    APP_STREAM_MODE_CUSTOM  = 1,
} AppStreamMode;

/* Drop counters, exposed for the telemetry packet. */
typedef struct {
    uint32_t tx_drops;      /* frames dropped: queue full or channel busy */
    uint32_t rx_drops;      /* host audio frames dropped: type, size, full */
    uint32_t rx_underruns;  /* reads that found fewer samples than asked */
} AppStreamStats;

int App_Stream_Init(void);

/* Latch the framing mode; applied in main-loop / ISR context when the channel
 * is idle, so no frame is ever split across the two framings. */
void          App_Stream_SetMode(AppStreamMode mode);
AppStreamMode App_Stream_GetMode(void);

/* Enable host audio processing. It covers both the receive and the transmit
 * round trip; the active side follows the radio mode. */
void App_Stream_SetHostAudio(bool on);
bool App_Stream_GetHostAudio(void);

/* Queue one telemetry packet; framed by the current mode. Main loop only. */
void App_Stream_SendTelemetry(const uint8_t *packet, size_t len);

/* Queue one host stream audio frame (DEMOD or MIC), 24 kHz mono. Safe from the
 * audio ISR. Ignored unless the custom framing and host audio are on. */
void App_Stream_SendAudio(uint8_t type, const int16_t *pcm, size_t samples);

/* Pop up to samples of a host stream audio type (PLAY or TXIN). Returns the
 * count written; a short count means the ring ran dry. */
size_t App_Stream_ReadAudio(uint8_t type, int16_t *pcm, size_t samples);

void App_Stream_GetStats(AppStreamStats *out);
