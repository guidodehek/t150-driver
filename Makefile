obj-m += hid-t150.o
KDIR ?= /lib/modules/$(shell uname -r)/build

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean

test:
	$(CC) -Wall -Wextra -o tests/proto-test tests/proto-test.c -lm && tests/proto-test

.PHONY: all clean test
