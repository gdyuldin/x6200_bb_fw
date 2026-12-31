# Host-side self-tests. No hardware, no HAL: the real Devices sources are
# compiled against a mock BSP, or are pure logic with no BSP at all.
#
#   make -C tests run
#
# The transmit chain test also needs python3 with numpy:
#
#   make -C tests run-tx
#   make -C tests run-tx PYTHON="uv run --with numpy python3"
#
# CW decoder quality metric (optional, not part of run):
#
#   make -C tests run-cw-metric
#   tests/test_cw_decoder --full

CC      ?= gcc
CFLAGS  ?= -std=c11 -Wall -Wextra -Werror -O2
INCLUDES = -I../Devices -I../Platform -Istubs

CMSIS        = ../Middlewares/Third_Party/ARM_CMSIS
NVRAM_SRCS   = test_nvram.c ../Devices/drv_nvram.c ../Devices/drv_eeprom.c
HM_KEY_SRCS  = test_hm_key.c ../Devices/drv_hm_key_decode.c
PCA9535_SRCS = test_pca9535.c ../Devices/drv_pca9535.c
COBS_SRCS    = test_cobs.c ../App/app_cobs.c
TX_LATCH_SRCS = test_tx_latch.c ../App/app_tx_latch.c
COMP_SRCS    = test_compressor.c ../App/SDR/sdr_compressor.c \
               $(CMSIS)/Source/FilteringFunctions/arm_biquad_cascade_df1_f32.c \
               $(CMSIS)/Source/FilteringFunctions/arm_biquad_cascade_df1_init_f32.c
BINS = test_nvram test_hm_key test_pca9535 test_cobs test_compressor test_limiter test_tx_latch
STATE_SRCS   = test_radio_state.c ../App/app_radio_state.c
BINS += test_radio_state
CODEC_SRCS   = test_codec.c ../Devices/drv_codec.c
BINS += test_codec
BINS += test_cw_decoder
RX_EPOCH_SRCS = test_rx_epoch.c
BINS += test_rx_epoch
LIMITER_SRCS = test_limiter.c ../App/SDR/sdr_limiter.c
LIMITER_HARNESS_SRCS = limiter_harness.c ../App/SDR/sdr_limiter.c
CW_DEC_SRCS = test_cw_decoder.c ../App/SDR/sdr_cw_decoder.c \
              ../App/SDR/sdr_halfband_decim.c \
              $(CMSIS)/Source/TransformFunctions/arm_cfft_f32.c \
              $(CMSIS)/Source/TransformFunctions/arm_cfft_init_f32.c \
              $(CMSIS)/Source/TransformFunctions/arm_cfft_radix8_f32.c \
              $(CMSIS)/Source/TransformFunctions/arm_bitreversal2.c \
              $(CMSIS)/Source/CommonTables/arm_common_tables.c \
              $(CMSIS)/Source/CommonTables/arm_const_structs.c \
              $(CMSIS)/Source/SupportFunctions/arm_copy_f32.c \
              $(CMSIS)/Source/SupportFunctions/arm_fill_f32.c

# SSB transmit chain: the real TX DSP and ALC sources and the CMSIS-DSP kernels
# they call. __GNUC_PYTHON__ is the CMSIS-DSP switch for a build without
# CMSIS-Core. sdr_tx.c is included by the harness, not listed here.
PYTHON   ?= python3
TX_INCLUDES = -Istubs_comp -I../App -I../App/SDR -I../Platform -I../Devices \
              -I$(CMSIS)/Include -I$(CMSIS)/PrivateInclude
TX_DEFS   = -D_DEFAULT_SOURCE -D__GNUC_PYTHON__ -DBSP_LOG_MAX_LEVEL=BSP_LOG_WARN
TX_SRCS   = tx_chain_harness.c \
            ../App/app_alc.c \
            ../App/SDR/sdr_cessb.c ../App/SDR/sdr_ssb.c ../App/SDR/sdr_sideband.c \
            ../App/SDR/sdr_resample.c ../App/SDR/sdr_iir.c ../App/SDR/sdr_iir_decim.c \
            ../App/SDR/sdr_halfband_decim.c ../App/SDR/sdr_compressor.c \
            ../App/SDR/sdr_phase_rotator.c \
            ../App/SDR/sdr_audio_resample.c \
            ../App/SDR/sdr_audio_eq.c \
            $(CMSIS)/Source/FilteringFunctions/arm_fir_f32.c \
            $(CMSIS)/Source/FilteringFunctions/arm_fir_init_f32.c \
            $(CMSIS)/Source/FilteringFunctions/arm_biquad_cascade_df1_f32.c \
            $(CMSIS)/Source/FilteringFunctions/arm_biquad_cascade_df1_init_f32.c \
            $(CMSIS)/Source/FilteringFunctions/arm_fir_interpolate_f32.c \
            $(CMSIS)/Source/FilteringFunctions/arm_fir_interpolate_init_f32.c \
            $(CMSIS)/Source/SupportFunctions/arm_copy_f32.c \
            $(CMSIS)/Source/SupportFunctions/arm_fill_f32.c \
            $(CMSIS)/Source/BasicMathFunctions/arm_scale_f32.c \
            $(CMSIS)/Source/StatisticsFunctions/arm_power_f32.c
TX_DEPS   = $(TX_SRCS) ../App/SDR/sdr_tx.c $(wildcard ../App/SDR/*.h ../App/*.h)

.PHONY: all run run-tx run-limiter run-cw-metric clean

all: $(BINS)

test_nvram: $(NVRAM_SRCS)
	$(CC) $(CFLAGS) $(INCLUDES) -o $@ $(NVRAM_SRCS)

test_hm_key: $(HM_KEY_SRCS)
	$(CC) $(CFLAGS) $(INCLUDES) -o $@ $(HM_KEY_SRCS)

test_pca9535: $(PCA9535_SRCS)
	$(CC) $(CFLAGS) -DBSP_LOG_MAX_LEVEL=0 $(INCLUDES) -o $@ $(PCA9535_SRCS)

test_cobs: $(COBS_SRCS)
	$(CC) $(CFLAGS) -I../App $(INCLUDES) -o $@ $(COBS_SRCS)

test_tx_latch: $(TX_LATCH_SRCS)
	$(CC) $(CFLAGS) -I../App -o $@ $(TX_LATCH_SRCS)

test_rx_epoch: $(RX_EPOCH_SRCS) ../Devices/drv_fpga.h
	$(CC) $(CFLAGS) $(INCLUDES) -o $@ $(RX_EPOCH_SRCS)

test_radio_state: $(STATE_SRCS)
	$(CC) $(CFLAGS) -Wno-ignored-qualifiers -D_DEFAULT_SOURCE -D__GNUC_PYTHON__ -DBSP_LOG_MAX_LEVEL=0 \
	    -Istubs_comp -I../App -I../App/SDR $(INCLUDES) -I$(CMSIS)/Include -I$(CMSIS)/PrivateInclude \
	    -o $@ $(STATE_SRCS) -lm

# stubs_codec: the HAL types and Core headers drv_codec.c names. It comes first
# so its stm32h7xx_hal.h is the one the Platform headers pick up.
test_codec: $(CODEC_SRCS) $(wildcard stubs_codec/*.h) ../Devices/drv_codec.h
	$(CC) $(CFLAGS) -D_DEFAULT_SOURCE -DBSP_LOG_MAX_LEVEL=0 -DBSP_PROF_ENABLE=0 -Istubs_codec \
	    $(INCLUDES) -o $@ $(CODEC_SRCS) -lm

# stubs_comp: empty IRQ guards. -D__GNUC_PYTHON__ makes CMSIS's arm_math.h build on the host.
test_compressor: $(COMP_SRCS)
	$(CC) $(CFLAGS) -D_DEFAULT_SOURCE -D__GNUC_PYTHON__ -DBSP_LOG_MAX_LEVEL=0 -Istubs_comp -I../App -I../App/SDR \
	    $(INCLUDES) -I$(CMSIS)/Include -I$(CMSIS)/PrivateInclude -o $@ $(COMP_SRCS) -lm

test_cw_decoder: $(CW_DEC_SRCS)
	$(CC) $(CFLAGS) -D_DEFAULT_SOURCE -D__GNUC_PYTHON__ -DBSP_LOG_MAX_LEVEL=0 -Istubs_comp -I../App -I../App/SDR \
	    $(INCLUDES) -I$(CMSIS)/Include -I$(CMSIS)/PrivateInclude -o $@ $(CW_DEC_SRCS) -lm

test_limiter: $(LIMITER_SRCS)
	$(CC) $(CFLAGS) -D_DEFAULT_SOURCE -D__GNUC_PYTHON__ -DBSP_LOG_MAX_LEVEL=0 -Istubs_comp -I../App -I../App/SDR \
	    $(INCLUDES) -I$(CMSIS)/Include -I$(CMSIS)/PrivateInclude -o $@ $(LIMITER_SRCS) -lm

limiter_harness: $(LIMITER_HARNESS_SRCS) ../App/SDR/sdr_limiter.h
	$(CC) $(CFLAGS) -D_DEFAULT_SOURCE -D__GNUC_PYTHON__ -DBSP_LOG_MAX_LEVEL=0 -Istubs_comp -I../App -I../App/SDR \
	    $(INCLUDES) -I$(CMSIS)/Include -I$(CMSIS)/PrivateInclude -o $@ $(LIMITER_HARNESS_SRCS) -lm

# -Wno-ignored-qualifiers: sdr_spectrum.h returns a const bool.
tx_chain_harness: $(TX_DEPS)
	$(CC) $(CFLAGS) -Wno-ignored-qualifiers $(TX_DEFS) $(TX_INCLUDES) -o $@ $(TX_SRCS) -lm

run-tx: tx_chain_harness
	$(PYTHON) test_tx_splatter.py ./tx_chain_harness

run-limiter: limiter_harness
	$(PYTHON) test_limiter_signal.py ./limiter_harness

run-cw-metric: test_cw_decoder
	./test_cw_decoder --metric

run: $(BINS)
	./test_nvram
	./test_hm_key
	./test_pca9535
	./test_cobs
	./test_radio_state
	./test_codec
	./test_compressor
	./test_cw_decoder
	./test_limiter
	./test_tx_latch
	./test_rx_epoch

clean:
	rm -f $(BINS) tx_chain_harness limiter_harness
