# Host-side self-tests. No hardware, no HAL: the real Devices sources are
# compiled against a mock BSP, or are pure logic with no BSP at all.
#
#   make -C tests run
#
# The transmit chain test also needs python3 with numpy:
#
#   make -C tests run-tx
#   make -C tests run-tx PYTHON="uv run --with numpy python3"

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
BINS = test_nvram test_hm_key test_pca9535 test_cobs test_compressor test_tx_latch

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
            ../App/SDR/sdr_soft_clipper.c ../App/SDR/sdr_audio_resample.c \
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

.PHONY: all run run-tx clean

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

# stubs_comp: empty IRQ guards. -D__GNUC_PYTHON__ makes CMSIS's arm_math.h build on the host.
test_compressor: $(COMP_SRCS)
	$(CC) $(CFLAGS) -D_DEFAULT_SOURCE -D__GNUC_PYTHON__ -DBSP_LOG_MAX_LEVEL=0 -Istubs_comp -I../App -I../App/SDR \
	    $(INCLUDES) -I$(CMSIS)/Include -I$(CMSIS)/PrivateInclude -o $@ $(COMP_SRCS) -lm

# -Wno-ignored-qualifiers: sdr_spectrum.h returns a const bool.
tx_chain_harness: $(TX_DEPS)
	$(CC) $(CFLAGS) -Wno-ignored-qualifiers $(TX_DEFS) $(TX_INCLUDES) -o $@ $(TX_SRCS) -lm

# The same chain with the CESSB correction left out, for test_cessb_notch.py.
# Host test only: the firmware build never sets this switch.
tx_chain_harness_nocorr: $(TX_DEPS)
	$(CC) $(CFLAGS) -Wno-ignored-qualifiers $(TX_DEFS) -DSDR_CESSB_HOST_NO_CORRECTION \
	    $(TX_INCLUDES) -o $@ $(TX_SRCS) -lm

run-tx: tx_chain_harness tx_chain_harness_nocorr
	$(PYTHON) test_tx_splatter.py ./tx_chain_harness
	$(PYTHON) test_cessb_notch.py ./tx_chain_harness ./tx_chain_harness_nocorr

run: $(BINS)
	./test_nvram
	./test_hm_key
	./test_pca9535
	./test_cobs
	./test_compressor
	./test_tx_latch

clean:
	rm -f $(BINS) tx_chain_harness tx_chain_harness_nocorr
