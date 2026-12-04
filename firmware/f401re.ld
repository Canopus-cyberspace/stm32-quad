ENTRY(reset)
MEMORY { FLASH (rx) : ORIGIN = (DEFINED(slot_app) || DEFINED(wireless_app)) ? 0x08008000 : 0x08000000,
                      LENGTH = DEFINED(wireless_app) ? (96K - 64) : (DEFINED(slot_app) ? 96K : 512K)
         RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 96K }
_stack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
 .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
 .ARM.exidx : { *(.ARM.exidx*) } > FLASH
 .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
 _sidata = LOADADDR(.data);
 .bss (NOLOAD) : { . = ALIGN(8); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(8); _ebss = .; _heap = .; } > RAM
 _heap_end = _stack - 4096;
 ASSERT(_heap < _heap_end, "RAM overflow")
 ASSERT((ADDR(.text) & 0x1ff) == 0, "Vector table alignment")
}
