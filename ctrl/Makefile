APP = ctrl_app
MOD = ctrl_dev
obj-m = $(MOD).o

KDIR = /lib/modules/$(shell uname -r)/build
PWD := $(shell pwd)
CC = gcc

default: module app

module:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

app: $(APP).c
	$(CC) -O2 -Wall -pthread -o $(APP) $(APP).c

load:
	sudo insmod $(MOD).ko
	dmesg | tail -n 10

unload:
	sudo rmmod $(MOD)

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
	rm -f $(APP)
