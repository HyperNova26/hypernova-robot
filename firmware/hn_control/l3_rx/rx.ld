/* SPDX-License-Identifier: Apache-2.0 */
/* STM32G474RE receive-only CPU simulation, no flashing target. */
ENTRY(Reset_Handler)
MEMORY {
    ROM (rx) : ORIGIN = 0x08000000, LENGTH = 128K
    RAM (rw) : ORIGIN = 0x20000000, LENGTH = 96K
}
__stack_top = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
    .vectors : { KEEP(*(.vectors)) } > ROM
    .text : { *(.text .text.*) *(.rodata .rodata.*) . = ALIGN(4); } > ROM
    .data : {
        __data = .;
        *(.data .data.*)
        . = ALIGN(4);
        __data_end = .;
    } > RAM AT> ROM
    __load_data = LOADADDR(.data);
    .bss (NOLOAD) : {
        __bss = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > RAM
    ASSERT(SIZEOF(.vectors) == 512, "bad M4 vector table")
    ASSERT(__bss_end + 8192 < __stack_top, "no stack reserve")
}
