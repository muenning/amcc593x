#
# Makefile for kernel 2.6-5.4 (kbuild)
#

obj-m := amcc593x.o
#amcc593x-objs := amcc.....o
#EXTRA_CFLAGS += -I/usr/include -I/usr/src/linux/include -g -Wall -O1


# Regeln
modules:
	make -C /usr/src/linux KBUILD_EXTMOD=`pwd` modules

modules_install:
	make -C /usr/src/linux KBUILD_EXTMOD=`pwd` modules_install

clean:
	make -C /usr/src/linux KBUILD_EXTMOD=`pwd` clean

# meta-Regeln
install: modules modules_install

