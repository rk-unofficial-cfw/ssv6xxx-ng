# SPDX-License-Identifier: GPL-2.0
#
# ssv6xxx-ng - out-of-tree kbuild for the SSV6051 WLAN driver
#
#   make -C /path/to/linux M=$PWD modules
#
# Produces ssv6xxx-ng.ko. The module name has a dash, so the objects list is
# ssv6xxx-ng-y (kbuild translates the dash to an underscore for the .ko).

ifdef KERNELRELEASE

obj-m += ssv6xxx-ng.o

ssv6xxx-ng-y := main.o \
		sdio.o \
		hci.o \
		firmware.o \
		init.o \
		efuse.o \
		tx.o \
		rx.o \
		ampdu.o \
		sec.o \
		util.o \
		rate.o \
		ssv6051q_p1.o \
		ssv6051q_p2.o \
		ssv6051z.o \
		ssv6051p.o \
		phy_tables.o

# The debugfs export is dead code without CONFIG_DEBUG_FS (debugfs_create_file()
# is a stub then), so it is built only when the kernel provides the directory.
ssv6xxx-ng-$(CONFIG_DEBUG_FS) += debugfs.o

ccflags-y += -I$(src)
ccflags-y += -I$(src)/regs

# CONFIG_DYNAMIC_DEBUG_CORE alone only gives module support to modules that
# opt in; this is how they opt in.
ccflags-$(CONFIG_DYNAMIC_DEBUG_CORE) += -DDYNAMIC_DEBUG_MODULE

else

KDIR ?= /lib/modules/$(shell uname -r)/build
MAKE ?= make

.PHONY: all modules clean install

all: modules

modules:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

install: modules
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules_install

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean

endif
