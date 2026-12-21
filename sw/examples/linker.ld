/* linker.ld — nand2ai U-mode flat user app layout (0x00100000 ~ 0x001FFFFF) */
ENTRY(_start)

MEMORY {
  USER_RAM (rwx) : ORIGIN = 0x00100000, LENGTH = 0x00100000  /* 1 MB */
}

STACK_SIZE = 0x4000; /* 16 KiB */

SECTIONS {
  .text : ALIGN(4) {
    *(.text.start)
    *(.text .text.*)
  } > USER_RAM

  .rodata : ALIGN(4) {
    *(.rodata .rodata.*)
  } > USER_RAM

  .data : ALIGN(4) {
    *(.data .data.*)
  } > USER_RAM

  .bss (NOLOAD) : ALIGN(4) {
    __bss_start = .;
    *(.bss .bss.*)
    *(COMMON)
    . = ALIGN(4);
    __bss_end = .;
  } > USER_RAM

  /* Reserve a 16-byte aligned stack at the top of the 1 MB region. */
  . = ALIGN(16);
  _stack_top = ORIGIN(USER_RAM) + LENGTH(USER_RAM);
  _stack_bottom = _stack_top - STACK_SIZE;
  ASSERT(__bss_end <= _stack_bottom, "user image overlaps reserved stack")
}
