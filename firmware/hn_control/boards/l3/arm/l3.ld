/* SPDX-License-Identifier: Apache-2.0 */
/* M46 SIM. A linked reset image at *private emulator addresses*, deliberately
   outside the carrier's flash and SRAM. All I/O goes to the simulator mailbox. */
ENTRY(Reset_Handler)
MEMORY {
    ROM (rx) : ORIGIN = 0x00100000, LENGTH = 128K
    RAM (rw) : ORIGIN = 0x21000000, LENGTH = 64K
}
__stack_top = ORIGIN(RAM) + LENGTH(RAM);
__sim_io = 0x31000000;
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
