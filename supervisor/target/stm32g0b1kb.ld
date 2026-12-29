/* STM32G0B1KB: 128 KB flash and 144 KB RAM, of which 128 KB remains if the parity check is on. */
ENTRY(ResetHandler)

MEMORY {
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 128K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}

g_stackTop = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS {
  .vectors : { KEEP(*(.vectors)) } > FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  .data : { g_dataStart = .; *(.data*) . = ALIGN(4); g_dataEnd = .; } > RAM AT > FLASH
  g_dataLoad = LOADADDR(.data);
  .bss (NOLOAD) : { g_bssStart = .; *(.bss*) *(COMMON) . = ALIGN(4); g_bssEnd = .; } > RAM
  /DISCARD/ : { *(.ARM.exidx*) }
}
