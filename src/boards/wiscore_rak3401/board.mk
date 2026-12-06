MCU_SUB_VARIANT = nrf52840
CFLAGS += -DDEVICE_NAME='"3401_DFU"'
# BQ25798 solar charger on I2C1 (RAK 1 W MPPT baseboard): enable VOC MPPT at boot.
# Probes first, so boards without one are untouched. See src/boards/bq25798.c.
C_SRC += src/boards/bq25798.c
ifdef BQ25798_VOC_PCT
CFLAGS += -DBQ25798_VOC_PCT=$(BQ25798_VOC_PCT)
endif
ifdef BQ25798_DIAG
CFLAGS += -DBQ25798_DIAG=$(BQ25798_DIAG)
endif
