#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * Custom host data stream over USART2: framing mode, the host audio-processing
 * enable, the wire frame types, and the capabilities a host reads to discover
 * support.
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

/* Latch the framing mode; the switch takes effect in main-loop context. */
void           App_Stream_SetMode(AppStreamMode mode);
AppStreamMode  App_Stream_GetMode(void);

/* Enable host audio processing. It covers both the receive and the transmit
 * round trip; the active side follows the radio mode. */
void App_Stream_SetHostAudio(bool on);
bool App_Stream_GetHostAudio(void);
