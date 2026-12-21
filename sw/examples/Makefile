# Makefile — Build freestanding RV32I U-mode apps for nand2ai OS
CC      := riscv64-unknown-elf-gcc
OBJCOPY := riscv64-unknown-elf-objcopy
CFLAGS  := -march=rv32i -mabi=ilp32 -O2 -Wall -Wextra \
           -ffreestanding -nostdlib -fno-builtin -I.
LDFLAGS := -T linker.ld -nostdlib

APPS := app_hello app_bounce app_npu_dot app_tetris

.PHONY: all clean test-host test-initfs test-accel
all: $(addsuffix .hex,$(APPS))

%.elf: crt0.s %.c libn2ai.h linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) crt0.s $*.c -o $@

%.bin: %.elf
	$(OBJCOPY) -O binary $< $@

# Convert little-endian 32-bit words into Verilator $readmemh .hex format
%.hex: %.bin
	python3 -c "import struct,sys; d=open(sys.argv[1],'rb').read(); \
	d+=b'\\x00'*((-len(d))%4); \
	print('\\n'.join(f'{w:08x}' for w in struct.unpack('<'+'I'*(len(d)//4),d)))" $< > $@

test-host: test_tetris_host.c tetris_core.h
	cc -O2 -Wall -Wextra -Werror test_tetris_host.c -o test_tetris_host
	./test_tetris_host

test-initfs: test_initfs_host.c initfs_core.h
	cc -O2 -Wall -Wextra -Werror test_initfs_host.c -o test_initfs_host
	./test_initfs_host

test-accel: test_accel_host.c accel_fw.h
	cc -std=c99 -O2 -Wall -Wextra -Werror test_accel_host.c -o /tmp/test_accel_host
	/tmp/test_accel_host
	rm -f /tmp/test_accel_host

clean:
	rm -f *.elf *.bin *.hex test_tetris_host test_initfs_host /tmp/test_accel_host
