//! A program that keeps code of its own in the external memory.

use super::*;

/// Erase the memory's sector at 1000h, program a function there, map the
/// memory, compare it, and call the function with 10 in `r0`. That adds up the
/// numbers to 10, and a constant from its literal pool. The result is in `r7`
/// at the end, and the words that differ are counted in `r6`.
const PROGRAM: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .equ CR, 0x000
        .equ DCR1, 0x008
        .equ DCR2, 0x00C
        .equ SR, 0x020
        .equ FCR, 0x024
        .equ DLR, 0x040
        .equ AR, 0x048
        .equ DR, 0x050
        .equ PSMKR, 0x080
        .equ PSMAR, 0x088
        .equ PIR, 0x090
        .equ CCR, 0x100
        .equ TCR, 0x108
        .equ IR, 0x110

        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x46020C8C     // GPIOA, GPIOB and OCTOSPI1 in RCC
        ldr r1, [r0]
        orr r1, #3
        str r1, [r0]
        ldr r1, [r0, #4]
        orr r1, #0x10
        str r1, [r0, #4]
        ldr r1, [r0, #4]
        ldr r0, =0x42020000     // AF10 on PA2, PA3, PA6, PA7, PB0 and PB1
        ldr r1, =0xAA00AA00
        str r1, [r0, #0x20]
        ldr r1, [r0]
        movw r2, #0xF0F0
        bic r1, r2
        movw r2, #0xA0A0
        orr r1, r2
        str r1, [r0]
        ldr r0, =0x42020400
        movs r1, #0xAA
        str r1, [r0, #0x20]
        ldr r1, [r0]
        bic r1, #0xF
        orr r1, #0xA
        str r1, [r0]
        ldr r4, =0x420D1400
        mov r1, #0x140000       // 2 Mbytes
        str r1, [r4, #DCR1]
        movs r1, #1
        str r1, [r4, #DCR2]
        str r1, [r4, #CR]
        ldr r0, =60000          // the memory's tPUW
    1:
        subs r0, #1
        bne 1b

        bl write_enable
        movw r1, #0x2101        // the instruction and three bytes of address
        str r1, [r4, #CCR]
        movs r1, #0x20
        str r1, [r4, #IR]
        mov r1, #0x1000
        str r1, [r4, #AR]
        bl complete
        bl ready

        bl write_enable
        ldr r1, =0x01002101     // and data
        str r1, [r4, #CCR]
        movs r1, #(end - function - 1)
        str r1, [r4, #DLR]
        movs r1, #0x02
        str r1, [r4, #IR]
        mov r1, #0x1000
        str r1, [r4, #AR]
        ldr r2, =function
        movs r3, #((end - function) / 4)
    2:
        ldr r1, [r2], #4
        str r1, [r4, #DR]
        subs r3, #1
        bne 2b
        bl complete
        bl ready

        ldr r1, =0x03032301     // Fast Read Quad I/O with its mode bits
        str r1, [r4, #CCR]
        movs r1, #4
        str r1, [r4, #TCR]
        movs r1, #0xFF
        str r1, [r4, #0x120]
        movs r1, #0xEB
        str r1, [r4, #IR]
        ldr r1, =0x30000001
        str r1, [r4, #CR]
        ldr r0, =0x90001000
        ldr r2, =function
        movs r3, #((end - function) / 4)
        movs r6, #0
    3:
        ldr r1, [r0], #4
        ldr r5, [r2], #4
        cmp r1, r5
        it ne
        addne r6, #1
        subs r3, #1
        bne 3b
        movs r0, #10
        ldr r1, =0x90001001
        blx r1
        mov r7, r0
    done:
        wfi
        b done

    write_enable:
        movs r1, #1
        str r1, [r4, #CCR]
        movs r1, #6
        str r1, [r4, #IR]
    complete:
        ldr r1, [r4, #SR]
        tst r1, #2
        beq complete
        movs r1, #2
        str r1, [r4, #FCR]
        bx lr

    ready:                      // poll the status until its lowest bit is 0
        ldr r1, =0x20400001
        str r1, [r4, #CR]
        ldr r1, =0x01000001
        str r1, [r4, #CCR]
        movs r1, #0
        str r1, [r4, #DLR]
        str r1, [r4, #PSMAR]
        movs r1, #1
        str r1, [r4, #PSMKR]
        movs r1, #100
        str r1, [r4, #PIR]
        movs r1, #5
        str r1, [r4, #IR]
    4:
        ldr r1, [r4, #SR]
        tst r1, #8
        beq 4b
        movs r1, #8
        str r1, [r4, #FCR]
        movs r1, #1
        str r1, [r4, #CR]
        bx lr
        .ltorg

        .p2align 2
    function:
        movs r1, #0
    5:
        adds r1, r0
        subs r0, #1
        bne 5b
        ldr r0, 6f
        adds r0, r1
        bx lr
        .p2align 2
    6:
        .word 0x12345600
    end:
    "
);

/// RM0456 rev 7 section 28.4.11: "A support for execute in place (XIP)
/// operation is implemented".
#[test]
fn firmware_programs_the_memory_and_runs_code_from_it() {
    let mut b = wired(chip(PROGRAM));
    b.pass(Time::from_ms(500));
    let r = b.mcu.cpu.r;
    assert_eq!((r[7], r[6]), (0x1234_5600 + 55, 0));
    b.clean();
    // The sector is erased around the function.
    let memory = b.flash.memory(&mut b.mcu.sim);
    assert_eq!(memory[0x0FFF], image()[0x0FFF]);
    assert_eq!(memory[0x1000..0x1002], [0x00, 0x21]);
    assert_eq!(memory[0x1020..0x2000], [0xFF; 0xFE0]);
    assert_eq!(memory[0x2000], image()[0x2000]);
}
