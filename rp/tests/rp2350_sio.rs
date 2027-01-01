//! The SIO of the RP2350 beside its pins and its FIFOs: the spinlocks, the
//! doorbells, the interpolators, and the RISC-V platform timer and software
//! interrupts.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8, if no other document is named.

use microsim_arm::Size::Word;
use microsim_asm::{riscv_asm, thumb_asm};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_rp::rp2350::{Architecture, Standalone};

use crate::rp2350::{fault, in_peripheral, unmodelled};
use crate::rp2350_cores::{arms, both, chip, r, riscv, thumb, x};

const SIO: u32 = 0xD000_0000;
const SPINLOCK_ST: u32 = 0x05C;
const SPINLOCK0: u32 = 0x100;
const DOORBELL_OUT_SET: u32 = 0x180;
const DOORBELL_OUT_CLR: u32 = 0x184;
const DOORBELL_IN_SET: u32 = 0x188;
const DOORBELL_IN_CLR: u32 = 0x18C;
const PERI_NONSEC: u32 = 0x190;
const RISCV_SOFTIRQ: u32 = 0x1A0;
const MTIME_CTRL: u32 = 0x1A4;
const MTIME: u32 = 0x1B0;
const MTIMEH: u32 = 0x1B4;
const MTIMECMP: u32 = 0x1B8;
const MTIMECMPH: u32 = 0x1BC;

// MTIME_CTRL (table 80).
const EN: u32 = 1 << 0;
const FULLSPEED: u32 = 1 << 1;

/// RISCV_CTRL of TICKS, and RISCV_CYCLES after it (table 649).
const TICK: u32 = 0x4010_803C;

// Registers of an interpolator, from its first (table 17).
const ACCUM0: u32 = 0x00;
const BASE0: u32 = 0x08;
const PEEK0: u32 = 0x20;
const CTRL0: u32 = 0x2C;
const ADD0: u32 = 0x34;
const INTERP: [u32; 2] = [0x080, 0x0C0];

/// Read a register of the SIO as core 0.
#[track_caller]
fn read(mcu: &mut Standalone, offset: u32) -> u32 {
    mcu.read(SIO + offset, Word).unwrap()
}

#[track_caller]
fn write(mcu: &mut Standalone, offset: u32, value: u32) {
    mcu.write(SIO + offset, Word, value).unwrap();
}

/// A chip whose cores count, as a run ends once both stand still.
fn idle() -> Standalone {
    arms(thumb!("1: adds r4, #1\nb 1b"), 10)
}

/// The one line of both cores' programs that take interrupts: what each has
/// pending in NVIC_ISPR0 after a while in r1, and then again in r3.
const PENDING: &[u8] = thumb!(
    "
    ldr r0, =0xE000E200
    bl 2f
    ldr r1, [r0]
    bl 2f
    ldr r3, [r0]
    b .
2:  movs r2, #200
1:  subs r2, #1
    bne 1b
    bx lr
    "
);

// ---- the spinlocks ----

/// Section 3.1.4: a read is non-zero "if the lock was successfully claimed, or
/// zero if the lock had already been claimed", and a write releases it. Table
/// 73: "The value returned on success is 0x1 << lock number". Table 40:
/// SPINLOCK_ST has "the state of all 32 spinlocks (1=locked)".
#[test]
fn a_spinlock_is_claimed_by_a_read_and_released_by_a_write() {
    let mut mcu = idle();
    assert_eq!(read(&mut mcu, SPINLOCK0), 1);
    assert_eq!(read(&mut mcu, SPINLOCK0), 0);
    assert_eq!(read(&mut mcu, 0x17C), 1 << 31);
    assert_eq!(read(&mut mcu, SPINLOCK_ST), 1 << 31 | 1);
    write(&mut mcu, SPINLOCK0, 7);
    assert_eq!(read(&mut mcu, SPINLOCK_ST), 1 << 31);
    assert_eq!(read(&mut mcu, SPINLOCK0), 1);
}

/// Section 3.1.4: "If both cores try to claim the same lock on the same clock
/// cycle, core 0 succeeds."
#[test]
fn core_0_gets_a_spinlock_that_both_cores_claim_at_once() {
    let mcu = arms(thumb!("ldr r0, =0xD0000100\nldr r1, [r0, #12]\nb ."), 100);
    assert_eq!(both(&mcu, 1), [8, 0]);
}

/// Erratum RP2350-E2: writes at 0x180 to 0x1FC "are spuriously detected as
/// writes to the corresponding spinlock address 128 bytes below". "Reads are
/// correctly decoded".
#[test]
fn a_write_above_the_spinlocks_releases_the_one_below_it() {
    for offset in [DOORBELL_OUT_SET, DOORBELL_IN_CLR, PERI_NONSEC, RISCV_SOFTIRQ, MTIMECMPH] {
        let mut mcu = idle();
        mcu.sim.allow(FindingKind::Erratum);
        write(&mut mcu, offset, 0);
        assert_eq!(mcu.sim.findings().len(), 0, "nothing holds the lock");
        let lock = (offset - 0x180) / 4;
        assert_eq!(read(&mut mcu, SPINLOCK0 + 4 * lock), 1 << lock);
        read(&mut mcu, offset);
        assert_eq!(read(&mut mcu, SPINLOCK_ST), 1 << lock, "a read of {offset:#x}");
        write(&mut mcu, offset, 0);
        assert_eq!(read(&mut mcu, SPINLOCK_ST), 0, "a write of {offset:#x}");
        assert_eq!(mcu.sim.findings().len(), 1, "{offset:#x}");
    }
}

/// The release of a lock that is held stops the run, as it lets the other core
/// into what the lock protects.
#[test]
fn a_spurious_release_of_a_claimed_spinlock_is_a_finding() {
    let mut mcu =
        arms(thumb!("ldr r0, =0xD0000100\nldr r1, [r0]\nmovs r1, #0\nstr r1, [r0, #0x80]\nb ."), 1);
    let ComponentFault::Finding { kind, by, .. } = fault(mcu.run(100)) else { panic!("none") };
    assert_eq!(kind, FindingKind::Erratum);
    assert!(by.starts_with("RP2350-E2"), "{by}");
}

// ---- what is not there ----

/// Section 3.1.7: the divider "is not present on RP2350", and its addresses are
/// "now reserved".
#[test]
fn there_is_no_divider() {
    let mut mcu = idle();
    for offset in [0x060, 0x078] {
        let none = PeripheralFault::NoModel { register: None, offset };
        assert_eq!(in_peripheral(mcu.read(SIO + offset, Word)), ("SIO".into(), none.clone()));
        assert_eq!(in_peripheral(mcu.write(SIO + offset, Word, 1)), ("SIO".into(), none));
    }
}

/// The TMDS encoder of section 3.1.9 has no model, and neither has the
/// Non-secure SIO, to which PERI_NONSEC gives peripherals (table 78).
#[test]
fn the_tmds_encoder_and_the_non_secure_sio_stop_the_run() {
    let mut mcu = idle();
    let none = PeripheralFault::NoModel { register: Some("TMDS_CTRL".into()), offset: 0x1C0 };
    assert_eq!(in_peripheral(mcu.write(SIO + 0x1C0, Word, 0)), ("SIO".into(), none));
    write(&mut mcu, PERI_NONSEC, 0);
    assert_eq!(read(&mut mcu, PERI_NONSEC), 0);
    for bit in [0, 1, 5] {
        let what = unmodelled(mcu.write(SIO + PERI_NONSEC, Word, 1 << bit));
        assert_eq!(what, ("SIO".into(), "a peripheral of the Non-secure SIO"));
    }
}

// ---- the interpolators ----

/// CTRL with a shift and a mask from `lsb` to `msb`, both "inclusive" (table
/// 52).
const fn ctrl(shift: u32, lsb: u32, msb: u32) -> u32 {
    shift | lsb << 5 | msb << 10
}

/// Table 52, SHIFT: "Right-rotate applied to accumulator before masking. By
/// appropriately configuring the masks, left and right shifts can be
/// synthesised".
#[test]
fn an_interpolator_rotates_its_accumulators() {
    let mut mcu = idle();
    for interp in INTERP {
        write(&mut mcu, interp + ACCUM0, 0x1234_5678);
        write(&mut mcu, interp + BASE0, 1);
        // To the right by 28 is to the left by 4.
        write(&mut mcu, interp + CTRL0, ctrl(28, 0, 31));
        assert_eq!(read(&mut mcu, interp + ADD0), 0x2345_6781);
        write(&mut mcu, interp + CTRL0, ctrl(28, 4, 31));
        assert_eq!(read(&mut mcu, interp + PEEK0), 0x2345_6781);
        // And to the right by 8, with the mask of a shift.
        write(&mut mcu, interp + CTRL0, ctrl(8, 0, 23));
        assert_eq!(read(&mut mcu, interp + ADD0), 0x0012_3456);
    }
}

/// Section 3.1.10.1: of 0xdeadbeef, a shift by 8 with a mask of bits 7 to 4 and
/// SIGNED gives 0xffffffb0.
#[test]
fn a_lane_shifts_masks_and_sign_extends_as_the_datasheets_example() {
    let mut mcu = idle();
    write(&mut mcu, INTERP[0] + ACCUM0, 0xDEAD_BEEF);
    write(&mut mcu, INTERP[0] + CTRL0, ctrl(8, 4, 7) | 1 << 15);
    assert_eq!(read(&mut mcu, INTERP[0] + ADD0), 0xFFFF_FFB0);
}

/// Erratum RP2350-E1: "the right-rotate causes nonzero LSBs to be rotated up to
/// the MSBs. These nonzero bits spuriously set the OVERF flag". OVERF0 is bit
/// 23 and OVERF bit 25 (table 52).
#[test]
fn a_bit_rotated_above_the_mask_sets_overf() {
    const OVERF: u32 = 1 << 25 | 1 << 23;
    let mut mcu = idle();
    for (accum, shift, overflows) in [(0x10, 4, false), (0x11, 4, true), (0x1000, 4, true)] {
        write(&mut mcu, INTERP[0] + ACCUM0, accum);
        write(&mut mcu, INTERP[0] + CTRL0, ctrl(shift, 0, 7));
        let flags = read(&mut mcu, INTERP[0] + CTRL0) & OVERF;
        assert_eq!(flags, if overflows { OVERF } else { 0 }, "{accum:#x}");
    }
}

/// Section 3.1.10: "Each core is equipped with two interpolators".
#[test]
fn each_core_has_interpolators_of_its_own() {
    let mcu = arms(
        thumb!(
            "
            ldr r0, =0xD0000000
            ldr r1, [r0]
            adds r1, #7
            str r1, [r0, #0x80]
            adds r1, #10
            str r1, [r0, #0xC0]
            movs r2, #50
        1:  subs r2, #1
            bne 1b
            ldr r3, [r0, #0x80]
            ldr r4, [r0, #0xC0]
            b .
            "
        ),
        500,
    );
    assert_eq!([both(&mcu, 3), both(&mcu, 4)], [[7, 8], [17, 18]]);
}

// ---- the doorbells ----

/// Tables 74 to 77: the OUT registers have the doorbells of the other core, and
/// the IN registers the core's own. A 1 sets or clears a bit, and the two of a
/// pair read the same. Bits 31 to 8 are reserved.
#[test]
fn the_doorbell_registers_set_clear_and_show_the_flags_of_each_core() {
    let mut mcu = idle();
    write(&mut mcu, DOORBELL_OUT_SET, 0xFFFF_FF81);
    write(&mut mcu, DOORBELL_IN_SET, 0x42);
    let all = [DOORBELL_OUT_SET, DOORBELL_OUT_CLR, DOORBELL_IN_SET, DOORBELL_IN_CLR];
    assert_eq!(all.map(|at| read(&mut mcu, at)), [0x81, 0x81, 0x42, 0x42]);
    write(&mut mcu, DOORBELL_OUT_CLR, 0x80);
    write(&mut mcu, DOORBELL_IN_CLR, 0x02);
    assert_eq!(all.map(|at| read(&mut mcu, at)), [0x01, 0x01, 0x40, 0x40]);
}

/// Section 3.1.6: a doorbell raises "the opposite core's doorbell interrupt",
/// "the same interrupt number on each core (SIO_IRQ_BELL, interrupt number
/// 26)", "until all bits are cleared".
#[test]
fn a_doorbell_requests_an_interrupt_of_the_core_it_rings() {
    const BELL: u32 = 1 << 26;
    for (register, requested) in [(DOORBELL_OUT_SET, [0, BELL]), (DOORBELL_IN_SET, [BELL, 0])] {
        let mut mcu = arms(PENDING, 10);
        write(&mut mcu, register, 0b11);
        mcu.run(800).unwrap();
        assert_eq!(both(&mcu, 1), requested);
    }
    // Cleared before the core looks, its interrupt is pending no more, but one
    // that is still high is pending again.
    let acknowledged = thumb!(
        "
        ldr r0, =0xD0000180
        movs r1, #3
        str r1, [r0, #8]
        ldr r2, =0xE000E280
        mov r3, #(1 << 26)
        movs r1, #1
        str r1, [r0, #12]
        str r3, [r2]
        dsb
        ldr r4, [r2]
        movs r1, #2
        str r1, [r0, #12]
        dsb
        str r3, [r2]
        dsb
        ldr r5, [r2]
        b .
        "
    );
    let mcu = arms(acknowledged, 500);
    assert_eq!([r(&mcu, 0)[4], r(&mcu, 0)[5]], [BELL, 0]);
}

// ---- the RISC-V software interrupts ----

/// Table 79: bits 0 and 1 set the software interrupts of core 0 and 1, bits 8
/// and 9 clear them, and each reads as the flag. MIP.MSIP is bit 3.
#[test]
fn riscv_softirq_sets_mip_msip_of_each_hazard3() {
    let mut mcu = chip(Architecture::RiscV);
    let program = riscv!("1: csrr a0, mip\nj 1b");
    mcu.load(&elf_parse(program, EM_RISCV).unwrap()).unwrap();
    mcu.run(50).unwrap();
    for (value, flags) in [(1 << 1, 0b10), (1 << 0, 0b11), (1 << 9, 0b01), (1 << 8, 0)] {
        write(&mut mcu, RISCV_SOFTIRQ, value);
        assert_eq!(read(&mut mcu, RISCV_SOFTIRQ), flags | flags << 8);
        mcu.run(20).unwrap();
        let msip = [0, 1].map(|core| x(&mcu, core, 10) >> 3 & 1);
        assert_eq!(msip, [flags & 1, flags >> 1], "{value:#x}");
    }
}

/// Table 79: it "is not routed to a normal system-level interrupt line".
#[test]
fn riscv_softirq_requests_no_interrupt_of_a_cortex_m33() {
    let mut mcu = arms(PENDING, 10);
    write(&mut mcu, RISCV_SOFTIRQ, 0b11);
    mcu.run(800).unwrap();
    assert_eq!(both(&mcu, 1), [0, 0]);
}

/// Table 79: "If a flag is both set and cleared on the same cycle, only the set
/// takes effect", whichever core does which.
#[test]
fn a_software_interrupt_set_and_cleared_at_once_is_set() {
    for (of_core_0, of_core_1) in [(1, 1 << 8), (1 << 8, 1), (1 | 1 << 8, 0)] {
        let program = thumb!(
            "
            ldr r0, =0xD0000000
            ldr r1, [r0]
            ldr r2, =0x20002000
            movs r3, #200
        1:  subs r3, #1
            bne 1b
            ldr r3, [r2, r1, lsl #2]
            str r3, [r0, #0x1A0]
            b .
            "
        );
        let mut mcu = arms(program, 20);
        mcu.write(0x2000_2000, Word, of_core_0).unwrap();
        mcu.write(0x2000_2004, Word, of_core_1).unwrap();
        mcu.run(1_500).unwrap();
        assert_eq!(read(&mut mcu, RISCV_SOFTIRQ), 1 | 1 << 8, "{of_core_0:#x} {of_core_1:#x}");
    }
}

/// Table 405: a Hazard3 takes the software interrupt with cause 3, here from a
/// WFI, and it ends as the other core clears it.
#[test]
fn a_hazard3_wakes_the_other_with_a_software_interrupt() {
    let mut mcu = chip(Architecture::RiscV);
    let program = riscv!(
        "
        la t0, trap
        csrw mtvec, t0
        csrwi mie, 8
        csrsi mstatus, 8
        lui a0, 0xD0000
        lw a1, 0(a0)
        bnez a1, 2f
        li t1, 200
    1:  addi t1, t1, -1
        bnez t1, 1b
        li t1, 2
        sw t1, 0x1A0(a0)
        j .
    2:  wfi
        j 2b
        .balign 4
    trap:
        csrr a2, mcause
        li t1, 0x200
        sw t1, 0x1A0(a0)
        addi a3, a3, 1
        mret
        "
    );
    mcu.load(&elf_parse(program, EM_RISCV).unwrap()).unwrap();
    mcu.run(300).unwrap();
    assert!(mcu.core(1).hazard3().unwrap().sleeping());
    mcu.run(2_000).unwrap();
    assert_eq!([12, 13].map(|register| x(&mcu, 1, register)), [0x8000_0003, 1]);
    assert_eq!([12, 13].map(|register| x(&mcu, 0, register)), [0, 0]);
}

// ---- the RISC-V platform timer ----

/// Start the tick generator RISCV with a tick of `cycles` cycles of `clk_ref`,
/// which is as fast as `clk_sys` after reset.
fn tick(mcu: &mut Standalone, cycles: u32) {
    mcu.write(TICK + 4, Word, cycles).unwrap();
    mcu.write(TICK, Word, 1).unwrap();
}

/// Tables 80 to 84: the time is 0 after reset, MTIMECMP is all ones, and
/// MTIME_CTRL enables the timer. It counts ticks, of which there are none
/// before TICKS makes them.
#[test]
fn the_platform_timer_counts_the_ticks_of_its_generator() {
    let mut mcu = idle();
    let all = [MTIME_CTRL, MTIME, MTIMEH, MTIMECMP, MTIMECMPH];
    assert_eq!(all.map(|at| read(&mut mcu, at)), [0xD, 0, 0, !0, !0]);
    mcu.run(500).unwrap();
    assert_eq!(read(&mut mcu, MTIME), 0);
    tick(&mut mcu, 10);
    mcu.run(1_000).unwrap();
    let time = read(&mut mcu, MTIME);
    assert!((99..=101).contains(&time), "{time}");
}

/// Table 80: FULLSPEED has it count "every cycle", and with EN clear it "will
/// not increment automatically". Either change leaves the time.
#[test]
fn the_platform_timer_counts_cycles_or_stands_still() {
    let mut mcu = idle();
    write(&mut mcu, MTIME, 5_000);
    write(&mut mcu, MTIME_CTRL, EN | FULLSPEED);
    assert_eq!(read(&mut mcu, MTIME_CTRL), EN | FULLSPEED);
    let (from, at) = (read(&mut mcu, MTIME), mcu.cycles());
    assert!((5_000..5_010).contains(&from), "{from}");
    mcu.run(100).unwrap();
    let passed = (mcu.cycles() - at) as u32;
    assert!(passed >= 100);
    assert_eq!(read(&mut mcu, MTIME), from + passed);

    write(&mut mcu, MTIME_CTRL, FULLSPEED);
    let stopped = read(&mut mcu, MTIME);
    mcu.run(100).unwrap();
    assert_eq!(read(&mut mcu, MTIME), stopped);
    write(&mut mcu, MTIME, 7);
    assert_eq!(read(&mut mcu, MTIME), 7, "it can be written as it stands still");
    write(&mut mcu, MTIME_CTRL, FULLSPEED | EN);
    mcu.run(100).unwrap();
    let time = read(&mut mcu, MTIME);
    assert!((100..120).contains(&time), "{time}");
}

/// Section 3.1.8: "There is a single 64-bit counter". MTIME has its low half
/// and MTIMEH its high half.
#[test]
fn the_platform_timers_low_half_carries_into_the_high_one() {
    let mut mcu = idle();
    write(&mut mcu, MTIME, !0 - 20);
    write(&mut mcu, MTIMEH, 3);
    assert_eq!([MTIME, MTIMEH].map(|at| read(&mut mcu, at)), [!0 - 20, 3]);
    write(&mut mcu, MTIME_CTRL, EN | FULLSPEED);
    mcu.run(100).unwrap();
    assert!(read(&mut mcu, MTIME) < 120);
    assert_eq!(read(&mut mcu, MTIMEH), 4);
}

/// Tables 81 and 82: "If both cores write on the same cycle, core 1 takes
/// precedence".
#[test]
fn core_1_wins_a_write_of_mtime_in_the_same_cycle() {
    let mut mcu = arms(
        thumb!("ldr r0, =0xD0000000\nldr r1, [r0]\nadds r1, #7\nstr r1, [r0, #0x1B0]\nb ."),
        100,
    );
    assert_eq!(read(&mut mcu, MTIME), 8);
}

/// Section 3.1.8: each core has an MTIMECMP of its own, whose interrupt,
/// SIO_IRQ_MTIMECMP, is number 29 (table 95). It "is asserted whenever the
/// current time indicated in the MTIME registers is greater than or equal to
/// that core's MTIMECMP".
#[test]
fn each_core_has_a_comparator_of_its_own() {
    // Core 0 sets one of 300 and core 1 of 600. Then each waits for its own.
    let mcu = arms(
        thumb!(
            "
            ldr r0, =0xE000ED08
            ldr r1, =vectors
            str r1, [r0]
            ldr r0, =0xE000E100
            mov r1, #(1 << 29)
            str r1, [r0]
            ldr r0, =0xD0000000
            ldr r1, [r0]
            movs r2, #3
            str r2, [r0, #0x1A4]
            adds r1, #1
            mov r2, #300
            muls r1, r2, r1
            str r1, [r0, #0x1B8]
            movs r2, #0
            str r2, [r0, #0x1BC]
        1:  wfi
            b 1b
            .p2align 9
        vectors:
            .space (16 + 29) * 4
            .word timer + 1
            .thumb_func
        timer:
            ldr r4, [r0, #0x1B0]
            mrs r5, IPSR
            adds r6, #1
            mov r2, #-1
            str r2, [r0, #0x1BC]
            dsb
            bx lr
            "
        ),
        2_000,
    );
    assert_eq!(both(&mcu, 5), [16 + 29; 2]);
    assert_eq!(both(&mcu, 6), [1; 2], "a later time ends the request");
    let [first, second] = both(&mcu, 4);
    assert!((300..330).contains(&first), "{first}");
    assert!((600..630).contains(&second), "{second}");
}

/// Section 3.1.8: it drives "the mip.mtip timer interrupt on the RISC-V
/// processors" too, bit 7. The request is there from the edge after the one at
/// which the time reaches MTIMECMP, and ends with a later one.
#[test]
fn the_platform_timer_sets_mip_mtip_of_a_hazard3() {
    let mut mcu = chip(Architecture::RiscV);
    let program = riscv!("1: csrr a0, mip\nj 1b");
    mcu.load(&elf_parse(program, EM_RISCV).unwrap()).unwrap();
    tick(&mut mcu, 10);
    write(&mut mcu, MTIMECMP, 50);
    write(&mut mcu, MTIMECMPH, 0);
    mcu.run(450).unwrap();
    assert_eq!([0, 1].map(|core| x(&mcu, core, 10) >> 7 & 1), [0, 0]);
    mcu.run(100).unwrap();
    assert_eq!([0, 1].map(|core| x(&mcu, core, 10) >> 7 & 1), [1, 0]);
    write(&mut mcu, MTIMECMP, 1_000);
    mcu.run(20).unwrap();
    assert_eq!(x(&mcu, 0, 10) >> 7 & 1, 0);
    // A write of the time reaches it too.
    write(&mut mcu, MTIME, 1_000);
    mcu.run(20).unwrap();
    assert_eq!(x(&mcu, 0, 10) >> 7 & 1, 1);
}

/// The comparator matches at the time that the clocks give as they are then: a
/// slower tick puts it off, and a timer that stands still does not reach it.
#[test]
fn a_comparator_follows_a_change_of_the_tick() {
    let mut mcu = arms(PENDING, 10);
    tick(&mut mcu, 1);
    write(&mut mcu, MTIMECMP, 300);
    write(&mut mcu, MTIMECMPH, 0);
    mcu.write(TICK, Word, 0).unwrap();
    tick(&mut mcu, 2);
    mcu.run(3_000).unwrap();
    assert_eq!([r(&mcu, 0)[1], r(&mcu, 0)[3]], [0, 1 << 29]);

    let mut mcu = arms(PENDING, 10);
    tick(&mut mcu, 1);
    write(&mut mcu, MTIMECMP, 300);
    write(&mut mcu, MTIMECMPH, 0);
    write(&mut mcu, MTIME_CTRL, 0);
    mcu.run(3_000).unwrap();
    assert_eq!([r(&mcu, 0)[1], r(&mcu, 0)[3]], [0, 0]);
    write(&mut mcu, MTIME_CTRL, EN);
    mcu.run(3_000).unwrap();
    assert!(read(&mut mcu, MTIME) >= 300);
}

/// A reset of the chip returns the SIO to the values of tables 40 and 73 to 84.
#[test]
fn a_reset_of_the_chip_resets_the_sio() {
    let mut mcu = idle();
    tick(&mut mcu, 1);
    read(&mut mcu, SPINLOCK0 + 4 * 20);
    write(&mut mcu, INTERP[0] + ACCUM0, 1);
    write(&mut mcu, DOORBELL_IN_SET, 1);
    write(&mut mcu, RISCV_SOFTIRQ, 1);
    write(&mut mcu, MTIMECMP, 1);
    write(&mut mcu, MTIMECMPH, 0);
    write(&mut mcu, MTIME_CTRL, FULLSPEED | EN);
    mcu.run(100).unwrap();
    mcu.reset(microsim_core::peripheral::Reset::External).unwrap();
    mcu.run(100).unwrap();
    let all = [SPINLOCK_ST, INTERP[0], DOORBELL_IN_SET, RISCV_SOFTIRQ, MTIME_CTRL, MTIME, MTIMECMP];
    assert_eq!(all.map(|at| read(&mut mcu, at)), [0, 0, 0, 0, 0xD, 0, !0]);
}
