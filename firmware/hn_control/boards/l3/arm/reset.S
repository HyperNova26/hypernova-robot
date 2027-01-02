/* SPDX-License-Identifier: Apache-2.0 */
.file "reset.S"
.syntax unified
.cpu cortex-m4
.thumb
.section .vectors,"a",%progbits
.balign 512
.word __stack_top, Reset_Handler
.rept 126
    .word Default_Handler
.endr

.section .text.reset,"ax",%progbits
.global Reset_Handler
.thumb_func
Reset_Handler:
    cpsid i
    ldr r0, =__load_data
    ldr r1, =__data
    ldr r2, =__data_end
1:  cmp r1, r2
    bhs 2f
    ldr r3, [r0], #4
    str r3, [r1], #4
    b 1b
2:  ldr r1, =__bss
    ldr r2, =__bss_end
    movs r3, #0
3:  cmp r1, r2
    bhs 4f
    str r3, [r1], #4
    b 3b
4:  bl l3_main

.global Default_Handler
.thumb_func
Default_Handler:
    cpsid i
    b Default_Handler

/* The test driver queues a virtual DMA completion or a time observation at
   this boundary. No peripheral interrupt is enabled in the virtual image. */
.global l3_wait, l3_resume
.thumb_func
l3_wait:
    nop
l3_resume:
    bx lr
