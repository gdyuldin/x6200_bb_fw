#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

/*
 * Host telemetry flow packet sent on USART2 (BSP_UART_AUX) after
 * APP_SCHED_EV_SPECTRUM_READY. Two layouts share the three low magic bytes and
 * a version byte in the top one:
 *   telemetry_flow_t    (552 B, version 0xAA, 512 bins) - the default OEM
 *                       packet, SLIP-framed;
 *   telemetry_flow_v1_t (1060 B, version 0, 1024 bins) - adds the frequency,
 *                       the bandwidth exponent and a noise estimate, COBS
 *                       chunks only.
 * Byte offsets and sizes are fixed by the host protocol; field names are local
 * only. Each trailing crc is CRC-32/MPEG-2 over the bytes before it.
 */
#define TELEMETRY_MAGIC(version) \
    ((0xAA5555AAu & 0x00FFFFFFu) | ((uint32_t)(version) << 24))
#define TELEMETRY_FLOW_MAGIC     0xAA5555AAu
#define TELEMETRY_FLOW_FFT_BINS  512u
#define TELEMETRY_FLOW_SIZE      552u
/* Bytes covered by the trailing crc: 0x000..0x223. */
#define TELEMETRY_FLOW_CRC_LEN   548u
_Static_assert((TELEMETRY_FLOW_CRC_LEN % 4u) == 0u,
               "crc length must be word aligned");

/* flag word (offset 0x204). */
#define TELEMETRY_FLOW_FLAG_RESYNC            (1u << 0)
#define TELEMETRY_FLOW_FLAG_TX                (1u << 1)
#define TELEMETRY_FLOW_FLAG_ATU_STATUS        (1u << 2)
#define TELEMETRY_FLOW_FLAG_VEXT              (1u << 3)
#define TELEMETRY_FLOW_FLAG_CHARGING          (1u << 4)
#define TELEMETRY_FLOW_FLAG_BATTERY_NOT_FOUND (1u << 5)
#define TELEMETRY_FLOW_FLAG_BATTERY_HIGH_TEMP (1u << 6)
#define TELEMETRY_FLOW_FLAG_PA_HIGH_TEMP      (1u << 7)
#define TELEMETRY_FLOW_FLAG_POWER_KEY         (1u << 11)
#define TELEMETRY_FLOW_FLAG_SQL_MUTE          (1u << 12)
#define TELEMETRY_FLOW_FLAG_SQL_FM_MUTE       (1u << 13)
#define TELEMETRY_FLOW_FLAG_DC_IN_TOO_LOW     (1u << 14)
#define TELEMETRY_FLOW_FLAG_AUTO_OFF_ACTIVE   (1u << 15)
#define TELEMETRY_FLOW_FLAG_BATTERY_LOW_TEMP  (1u << 16)

/* New-format packet (version 0): 1024 spectrum bins and the frequency,
 * bandwidth exponent and noise estimate scalars in place of the OEM padding. */
#define TELEMETRY_FLOW_V1_MAGIC    TELEMETRY_MAGIC(0u)
#define TELEMETRY_FLOW_V1_FFT_BINS 1024u
#define TELEMETRY_FLOW_V1_SIZE     1060u
/* Bytes covered by the trailing crc: 0x000..0x41F. */
#define TELEMETRY_FLOW_V1_CRC_LEN  1056u
_Static_assert((TELEMETRY_FLOW_V1_CRC_LEN % 4u) == 0u,
               "v1 crc length must be word aligned");

typedef struct {
    uint32_t magic;
    uint8_t  samples[TELEMETRY_FLOW_FFT_BINS];
    uint32_t flag;
    int8_t   dbm;
    uint8_t  tx_power;
    uint8_t  vswr;
    uint8_t  alc_level;
    uint8_t  vext;              /* 0.1 V */
    uint8_t  vbat;              /* 0.1 V */
    int8_t   batcap;            /* % */
    int8_t   bat_temp;          /* degC */
    uint32_t atu_params;        /* APP_ATU_PARAMS_* packed L/C/switch */
    uint16_t shutdown_count;    /* seconds to auto-off */
    uint16_t reserved_3[5];
    uint32_t hkey;
    uint32_t crc;
} telemetry_flow_t;

_Static_assert(sizeof(telemetry_flow_t) == 0x228, "telemetry_flow_t size");
_Static_assert(offsetof(telemetry_flow_t, magic) == 0x000, "magic offset");
_Static_assert(offsetof(telemetry_flow_t, samples) == 0x004, "samples offset");
_Static_assert(offsetof(telemetry_flow_t, flag) == 0x204, "flag offset");
_Static_assert(offsetof(telemetry_flow_t, dbm) == 0x208, "dbm offset");
_Static_assert(offsetof(telemetry_flow_t, tx_power) == 0x209, "tx_power offset");
_Static_assert(offsetof(telemetry_flow_t, vswr) == 0x20a, "vswr offset");
_Static_assert(offsetof(telemetry_flow_t, alc_level) == 0x20b, "alc_level offset");
_Static_assert(offsetof(telemetry_flow_t, vext) == 0x20c, "vext offset");
_Static_assert(offsetof(telemetry_flow_t, vbat) == 0x20d, "vbat offset");
_Static_assert(offsetof(telemetry_flow_t, batcap) == 0x20e, "batcap offset");
_Static_assert(offsetof(telemetry_flow_t, bat_temp) == 0x20f, "bat_temp offset");
_Static_assert(offsetof(telemetry_flow_t, atu_params) == 0x210, "atu_params offset");
_Static_assert(offsetof(telemetry_flow_t, shutdown_count) == 0x214, "shutdown_count offset");
_Static_assert(offsetof(telemetry_flow_t, reserved_3) == 0x216, "reserved_3 offset");
_Static_assert(offsetof(telemetry_flow_t, hkey) == 0x220, "hkey offset");
_Static_assert(offsetof(telemetry_flow_t, crc) == 0x224, "crc offset");

/* Packed: the host layout puts freq at a non-word-aligned offset, so no
 * compiler padding may be inserted. */
typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  samples[TELEMETRY_FLOW_V1_FFT_BINS];
    uint32_t flag;
    int8_t   dbm;
    uint8_t  tx_power;
    uint8_t  vswr;
    uint8_t  alc_level;
    uint8_t  vext;              /* 0.1 V */
    uint8_t  vbat;              /* 0.1 V */
    int8_t   batcap;            /* % */
    int8_t   bat_temp;          /* degC */
    uint32_t atu_params;        /* APP_ATU_PARAMS_* packed L/C/switch */
    uint16_t shutdown_count;    /* seconds to auto-off */
    uint32_t freq;              /* RX (TX while transmitting), Hz */
    uint8_t  bw_exp;            /* display bandwidth exponent */
    int8_t   noise_dbm;         /* demod passband noise; minimum while invalid */
    uint32_t hkey;
    uint32_t crc;
} telemetry_flow_v1_t;

_Static_assert(sizeof(telemetry_flow_v1_t) == 0x424, "telemetry_flow_v1_t size");
_Static_assert(offsetof(telemetry_flow_v1_t, magic) == 0x000, "v1 magic offset");
_Static_assert(offsetof(telemetry_flow_v1_t, samples) == 0x004, "v1 samples offset");
_Static_assert(offsetof(telemetry_flow_v1_t, flag) == 0x404, "v1 flag offset");
_Static_assert(offsetof(telemetry_flow_v1_t, dbm) == 0x408, "v1 dbm offset");
_Static_assert(offsetof(telemetry_flow_v1_t, tx_power) == 0x409, "v1 tx_power offset");
_Static_assert(offsetof(telemetry_flow_v1_t, vswr) == 0x40a, "v1 vswr offset");
_Static_assert(offsetof(telemetry_flow_v1_t, alc_level) == 0x40b, "v1 alc_level offset");
_Static_assert(offsetof(telemetry_flow_v1_t, vext) == 0x40c, "v1 vext offset");
_Static_assert(offsetof(telemetry_flow_v1_t, vbat) == 0x40d, "v1 vbat offset");
_Static_assert(offsetof(telemetry_flow_v1_t, batcap) == 0x40e, "v1 batcap offset");
_Static_assert(offsetof(telemetry_flow_v1_t, bat_temp) == 0x40f, "v1 bat_temp offset");
_Static_assert(offsetof(telemetry_flow_v1_t, atu_params) == 0x410, "v1 atu_params offset");
_Static_assert(offsetof(telemetry_flow_v1_t, shutdown_count) == 0x414, "v1 shutdown_count offset");
_Static_assert(offsetof(telemetry_flow_v1_t, freq) == 0x416, "v1 freq offset");
_Static_assert(offsetof(telemetry_flow_v1_t, bw_exp) == 0x41a, "v1 bw_exp offset");
_Static_assert(offsetof(telemetry_flow_v1_t, noise_dbm) == 0x41b, "v1 noise_dbm offset");
_Static_assert(offsetof(telemetry_flow_v1_t, hkey) == 0x41c, "v1 hkey offset");
_Static_assert(offsetof(telemetry_flow_v1_t, crc) == 0x420, "v1 crc offset");

/* The wire framing and the transmit queue live in App_Stream; this module only
 * builds the packet. */
int App_Telemetry_Init(void);

void App_Telemetry_SetTx(bool tx);

/* Select the packet profile: 0 = OEM (telemetry_flow_t), 1 = new
 * (telemetry_flow_v1_t). Values above 1 are ignored. Profile 1 also selects the
 * 1024-point spectrum; the caller is responsible for the COBS framing the new
 * packet needs. */
void App_Telemetry_SetProfile(uint8_t profile);
