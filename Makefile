# Comment/uncomment the following line to disable/enable debugging
DEBUG ?= y
# Add your debugging flag (or not) to CFLAGS
ifeq ($(DEBUG),y)
	DEBFLAGS = -O -g -DCONFIG_MORSE_DEBUG -DDEBUG # "-O" is needed to expand inlines
else
	DEBFLAGS = -O2
endif

# Set 0 to a version number. This is done to match the Linux expectations
override MORSE_VERSION = "0-rel_mm8108_2_3_1_2026_Nov_12"

USING_CLANG := $(shell $(CC) -v 2>&1 | grep -c "clang version")

ccflags-$(CONFIG_MORSE_USER_ACCESS) += "-DCONFIG_MORSE_USER_ACCESS"
ccflags-y += $(DEBFLAGS) -Wall -Werror
ccflags-y += -Wno-address-of-packed-member
ifeq ($(USING_CLANG), 0)
ccflags-y += -Wno-stringop-truncation -Wmaybe-uninitialized -Wno-missing-attributes
endif
ccflags-y += "-DMORSE_VERSION=$(MORSE_VERSION)"
ccflags-y += -I$(KERNEL_SRC)
ccflags-$(CONFIG_MORSE_SDIO) += "-DCONFIG_MORSE_SDIO"
ccflags-$(CONFIG_MORSE_SPI) += "-DCONFIG_MORSE_SPI"
ccflags-$(CONFIG_MORSE_USB) += "-DCONFIG_MORSE_USB"
ccflags-$(CONFIG_MORSE_VENDOR_COMMAND) += "-DCONFIG_MORSE_VENDOR_COMMAND"
ccflags-$(CONFIG_MORSE_DEBUGFS) += "-DCONFIG_MORSE_DEBUGFS"
ccflags-$(CONFIG_MORSE_ENABLE_TEST_MODES) += "-DCONFIG_MORSE_ENABLE_TEST_MODES"
ccflags-$(CONFIG_MORSE_HW_TRACE) += "-DCONFIG_MORSE_HW_TRACE"
ccflags-$(CONFIG_MORSE_DEBUG_IRQ) += "-DCONFIG_MORSE_DEBUG_IRQ"
ccflags-$(CONFIG_MORSE_DEBUG_TXSTATUS) += "-DCONFIG_MORSE_DEBUG_TXSTATUS"
ccflags-$(CONFIG_MORSE_IPMON) += "-DCONFIG_MORSE_IPMON"
ccflags-$(CONFIG_MORSE_MONITOR) += "-DCONFIG_MORSE_MONITOR"
ccflags-$(CONFIG_MORSE_HW_BOOT_TIMEBASE) += "-DCONFIG_MORSE_HW_BOOT_TIMEBASE"
ccflags-$(CONFIG_MORSE_TRACE_LOG_MSG) += -D"CONFIG_MORSE_TRACE_LOG_MSG"
ccflags-$(CONFIG_MORSE_TRACE_BUS) += "-DCONFIG_MORSE_TRACE_BUS"
ccflags-$(CONFIG_MORSE_TRACE_HW_IRQ) += "-DCONFIG_MORSE_TRACE_HW_IRQ"
ccflags-$(CONFIG_MORSE_TRACE_PS) += "-DCONFIG_MORSE_TRACE_PS"
ccflags-$(CONFIG_MORSE_TRACE_PAGER_HW) += "-DCONFIG_MORSE_TRACE_PAGER_HW"
ccflags-$(CONFIG_MORSE_TRACE_PAGESET) += "-DCONFIG_MORSE_TRACE_PAGESET"
ccflags-$(CONFIG_MORSE_TRACE_RX) += "-DCONFIG_MORSE_TRACE_RX"
ccflags-$(CONFIG_MORSE_TRACE_HEADLESS) += "-DCONFIG_MORSE_TRACE_HEADLESS"
ccflags-$(CONFIG_MORSE_TRACE_SUSPEND) += "-DCONFIG_MORSE_TRACE_SUSPEND"
ccflags-$(CONFIG_MORSE_TRACE_SKBQ) += "-DCONFIG_MORSE_TRACE_SKBQ"
ccflags-$(CONFIG_MORSE_TRACE_AIRTIME) += "-DCONFIG_MORSE_TRACE_AIRTIME"
ccflags-$(CONFIG_ANDROID) += "-DCONFIG_ANDROID"

ifneq ($(CONFIG_BACKPORT_VERSION),)
# Convert a version string from "vX.Y.Z-stuff" into an integer for comparison with KERNEL_VERSION
ccflags-y += "-DMAC80211_BACKPORT_VERSION_CODE=$(shell echo "$(CONFIG_BACKPORT_VERSION)" | \
		awk -F[v.-] '// {printf("%u", lshift($$2, 16) + lshift($$3, 8) + $$4)}')"
endif
ifneq ($(LINUX_BACKPORT_VERSION_CODE),)
#error 1
endif

CONFIG_MORSE_COUNTRY ?= "AU"
ccflags-y += "-DCONFIG_MORSE_COUNTRY=\"$(CONFIG_MORSE_COUNTRY)\""

# Default channelization_scheme to CHANNELIZATION_SCHEME_IEEE80211_REVMF
CONFIG_MORSE_CHANNELIZATION_SCHEME ?= 3
ccflags-y += "-DCONFIG_MORSE_CHANNELIZATION_SCHEME=$(CONFIG_MORSE_CHANNELIZATION_SCHEME)"

# Default debug_mask to MORSE_MSG_ERR
CONFIG_MORSE_DEBUG_MASK ?= 8
ccflags-y += "-DCONFIG_MORSE_DEBUG_MASK=$(CONFIG_MORSE_DEBUG_MASK)"

CONFIG_MORSE_SDIO_RESET_TIME ?= 400
ccflags-y += "-DCONFIG_MORSE_SDIO_RESET_TIME=$(CONFIG_MORSE_SDIO_RESET_TIME)"

# Default enable_ps to POWERSAVE_MODE_FULLY_ENABLED
CONFIG_MORSE_POWERSAVE_MODE ?= 2
ccflags-y += "-DCONFIG_MORSE_POWERSAVE_MODE=$(CONFIG_MORSE_POWERSAVE_MODE)"

CONFIG_MORSE_SDIO_ALIGNMENT ?= 2
ccflags-y += "-DCONFIG_MORSE_SDIO_ALIGNMENT=$(CONFIG_MORSE_SDIO_ALIGNMENT)"

CONFIG_MORSE_DHCPC_LEASE_UPDATE_SCRIPT ?= "/morse/scripts/dhcpc_update.sh"
ccflags-y += "-DCONFIG_MORSE_DHCPC_LEASE_UPDATE_SCRIPT=\"$(CONFIG_MORSE_DHCPC_LEASE_UPDATE_SCRIPT)\""

ifneq ($(CONFIG_DISABLE_MORSE_FULLMAC),y)
	ccflags-y += "-DCONFIG_MORSE_FULLMAC"
endif
ifneq ($(CONFIG_DISABLE_MORSE_RC),y)
	ccflags-y += "-DCONFIG_MORSE_RC"
	ccflags-y += "-DDEBUG_STATISTICS=1"

ifeq ($(CONFIG_ANDROID),y)
	ccflags-y += "-I$(srctree)/$(src)/mmrc"
else
	ccflags-y += "-I$(src)/mmrc"
endif
endif

ifeq ($(CONFIG_MORSE_DHCP_OFFLOAD),y)
	ccflags-y += "-DENABLE_DHCP_OFFLOAD_DEFAULT=1"
else
	ccflags-y += "-DENABLE_DHCP_OFFLOAD_DEFAULT=0"
endif

ifeq ($(CONFIG_MORSE_ARP_OFFLOAD),y)
	ccflags-y += "-DENABLE_ARP_OFFLOAD_DEFAULT=1"
else
	ccflags-y += "-DENABLE_ARP_OFFLOAD_DEFAULT=0"
endif

ifeq ($(CONFIG_MORSE_WATCHDOG_RESET_DEFAULT_DISABLED),y)
	ccflags-y += "-DENABLE_WATCHDOG_DEFAULT=0"
else
	ccflags-y += "-DENABLE_WATCHDOG_DEFAULT=1"
endif

ifeq ($(CONFIG_MORSE_DISABLE_CHANNEL_SURVEY),y)
	ccflags-y += "-DENABLE_SURVEY_DEFAULT=0"
else
	ccflags-y += "-DENABLE_SURVEY_DEFAULT=1"
endif

ifneq (,$(filter 1 y,$(CONFIG_MORSE_ENABLE_WIPHY)))
	ccflags-y += "-DENABLE_WIPHY_DEFAULT=1"
else
	ccflags-y += "-DENABLE_WIPHY_DEFAULT=0"
endif

ifeq ($(CONFIG_MORSE_ENABLE_FNO),y)
	ccflags-y += "-DENABLE_FNO_DEFAULT=1"
else
	ccflags-y += "-DENABLE_FNO_DEFAULT=0"
endif

ifneq (,$(filter 1 y,$(CONFIG_MORSE_REATTACH_HW)))
	ccflags-y += "-DREATTACH_HW_DEFAULT=1"
else
	ccflags-y += "-DREATTACH_HW_DEFAULT=0"
endif

ccflags_trace.o := -I$(src)
CFLAGS_trace.o := -I$(src)

ifeq ($(MORSE_TRACE_PATH),)
	MORSE_TRACE_PATH := .
endif

ifneq ($(MORSE_TRACE_PATH),)
	ccflags-y += -DMORSE_TRACE_PATH=$(MORSE_TRACE_PATH)
endif

obj-$(CONFIG_WLAN_VENDOR_MORSE) += morse.o

morse-y = mac.o
morse-y += init.o
morse-y += debug.o
morse-$(CONFIG_MAC80211_DEBUGFS) += debugfs_sta.o
morse-$(CONFIG_MAC80211_DEBUGFS) += debugfs_vif.o
morse-y += trace.o
morse-y += mm81xx.o
morse-y += mm6108.o
morse-y += hw.o
morse-y += beacon.o
morse-y += pager_hw.o
morse-y += ps.o
morse-y += ndpprobe.o
morse-y += of.o
morse-y += firmware.o
morse-y += yaps.o
morse-y += yaps_hw.o
morse-y += watchdog.o
morse-y += event.o
morse-y += crc16_xmodem.o
morse-y += offload.o
morse-y += bus.o
morse-y += bus_test.o
morse-y += ocs.o
morse-y += mbssid.o
morse-y += mem_access.o
morse-y += hw_scan.o
morse-y += coredump.o
morse-y += peer.o
morse-y += led.o
morse-y += hw_beacon.o
morse-y += sysfs.o
morse-y += scan_result_cache.o

# dot11ah subsystem
morse-y += dot11ah/dot11ah_main.o
morse-y += dot11ah/dot11ah_debug.o
morse-y += dot11ah/ie.o
morse-y += dot11ah/reg.o
morse-y += dot11ah/s1g_ieee80211.o
morse-y += dot11ah/s1g_channels.o
morse-y += dot11ah/s1g_channels_rules.o
morse-y += dot11ah/reg_rules.o
morse-y += dot11ah/reg_rules_00.o
morse-y += dot11ah/s1g_channels_rules_00.o
morse-y += dot11ah/s1g_channels_5ghz.o

morse-$(CONFIG_PM) += wowlan.o
morse-$(CONFIG_MORSE_MONITOR) += monitor.o
morse-$(CONFIG_MORSE_SDIO) += sdio.o
morse-$(CONFIG_MORSE_SPI) += spi.o
morse-$(CONFIG_MORSE_USB) += usb.o
morse-$(CONFIG_MORSE_VENDOR_COMMAND) += vendor.o
morse-$(CONFIG_MORSE_USER_ACCESS) += uaccess.o
morse-$(CONFIG_MORSE_HW_TRACE) += hw_trace.o
morse-$(CONFIG_ANDROID) += apf.o
morse-y += fno.o

morse-y += command.o
morse-y += page_slicing.o
morse-y += pageset.o
morse-y += skbq.o
morse-y += chip_if.o
morse-y += raw.o
morse-y += twt.o
morse-y += bss_stats.o
morse-y += vendor_ie.o
morse-y += cac.o
morse-y += pv1.o
morse-y += mesh.o
morse-y += dot11ah/tim.o
morse-y += dot11ah/tx_11n_to_s1g.o
morse-y += dot11ah/rx_s1g_to_11n.o

ifneq ($(CONFIG_DISABLE_MORSE_FULLMAC),y)
	morse-y += wiphy.o
endif
ifeq ($(CONFIG_DISABLE_MORSE_RC),y)
	morse-y += minstrel_rc.o
else
	morse-y += mmrc/mmrc_osal.o
	morse-y += mmrc-submodule/src/core/mmrc.o
	morse-y += rc.o
	morse-y += mmrc_debugfs.o
endif

SRC := $(shell pwd)

all:
	$(MAKE) MORSE_VERSION=$(MORSE_VERSION) -C $(KERNEL_SRC) M=$(SRC)

modules_install:
	$(MAKE) MORSE_VERSION=$(MORSE_VERSION) -C $(KERNEL_SRC) M=$(SRC) modules_install

clean:
	rm -f  $(morse-y) *.o *~ core .depend .*.cmd *.ko *.mod.c
	rm -f Module.markers Module.symvers modules.order
	rm -f dot11ah/*.o dot11ah/.*.cmd
	rm -rf .tmp_versions Modules.symvers
	make -C ./tests clean
