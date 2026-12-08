obj-m := pynq-xadc-iq.o
pynq-xadc-iq-y := pynq_xadc_iq.o
ccflags-y := -Wall -Wextra -Werror

SRC := $(shell pwd)
YOCTO_BUILD ?= /home/mfedchyk/yocto/build-mainline
KERNEL_SRC  ?= $(YOCTO_BUILD)/tmp/work-shared/pynq-z1/kernel-build-artifacts
SYSROOT_NAT ?= $(YOCTO_BUILD)/tmp/work/pynq_z1-poky-linux-gnueabi/pynq-sdr-ring/1.0/recipe-sysroot-native
CROSS_PATH  ?= $(SYSROOT_NAT)/usr/bin/arm-poky-linux-gnueabi:$(SYSROOT_NAT)/usr/bin

all:
	PATH="$(CROSS_PATH):$$PATH" $(MAKE) ARCH=arm CROSS_COMPILE=arm-poky-linux-gnueabi- \
		-C $(KERNEL_SRC) M=$(SRC) modules

clean:
	rm -f *.o *~ core .depend .*.cmd *.ko *.mod *.mod.c
	rm -f Module.markers Module.symvers modules.order
	rm -rf .tmp_versions Modules.symvers
