/* SPDX-License-Identifier: Apache-2.0 */
/* Private addresses for a direct Thumb function call. No boot vectors, peripheral
   mappings, startup code, or STM32 flash layout. */
ENTRY(hn_m28_vectors)
MEMORY
{
    CODE (rx) : ORIGIN = 0x00100000, LENGTH = 128K
    DATA (rw) : ORIGIN = 0x21000000, LENGTH = 64K
}
SECTIONS
{
    .text : {
        __code = .;
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(2);
        __return_pc = .;
        SHORT(0xde00)
    } > CODE
    .data : {
        __data = .;
        *(.data .data.*)
    } > DATA
    .bss (NOLOAD) : {
        *(.bss .bss.* COMMON)
        __data_end = .;
    } > DATA
}
