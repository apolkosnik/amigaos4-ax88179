# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (C) 2026 Adam Polkosnik
# ax88179.device: SANA-II driver for ASIX AX88179/AX88178A USB Ethernet,
# AmigaOS 4.1 (PowerPC).
#   make CC=~/opt/ppc-amigaos/bin/ppc-amigaos-gcc
CC      ?= ppc-amigaos-gcc
CFLAGS  := -O2 -Wall -std=gnu99 -ffreestanding -fno-builtin \
           -fno-tree-loop-distribute-patterns -Wno-deprecated-declarations
LDFLAGS := -nostartfiles -nostdlib
LIBS    := -lgcc

ax88179.device: src/ax88179_device.c
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $< $(LIBS)

clean:
	rm -f ax88179.device

.PHONY: clean
