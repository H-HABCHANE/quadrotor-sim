# Application « out of tree » du firmware Crazyflie : notre contrôleur en cascade.
# CRAZYFLIE_BASE pointe vers le firmware (cloné par ../compiler_firmware.sh).
CRAZYFLIE_BASE ?= ../crazyflie-firmware
OOT_CONFIG := $(PWD)/app-config
EXTRA_CFLAGS += -I$(PWD)/src
include $(CRAZYFLIE_BASE)/tools/make/oot.mk
