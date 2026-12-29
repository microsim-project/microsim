//! Timer0_A3 to Timer3_A2 of the MSP430FR2433, at its pins. SLAU445I chapter
//! 13.
//!
//! Timer0_A3's registers are TA0CTL at 0380h, TA0CCTL0 to TA0CCTL2 at 0382h
//! to 0386h, TA0R at 0390h, TA0CCR0 to TA0CCR2 at 0392h to 0396h, TA0EX0 at
//! 03A0h and TA0IV at 03AEh. Timer1_A3's start at 03C0h, Timer2_A2's at
//! 0400h and Timer3_A2's at 0440h, SLASE59F tables 6-36 to 6-39. Their
//! interrupts are vectors 60 and 59, 58 and 57, 56 and 55, and 54 and 53,
//! table 6-4. The programs stop the watchdog first and clear LOCKLPM5. Most
//! count ACLK, the REFO at 32768 Hz. Those that count SMCLK wait for the FLL
//! to lock, which here takes 1 ms, as SMCLK's frequency is not known before.

use microsim_asm::msp430_asm;
use microsim_core::chip::Memory;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Square};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{config, load, of_u1, r};

/// A cycle of ACLK, in picoseconds.
const ACLK_PS: f64 = 1e12 / 32768.0;

/// The chip with `elf` loaded, its FLL locking in 1 ms.
fn chip(elf: &[u8]) -> Standalone {
    load(config().param("tFLL,lock", Time::from_ms(1)).unwrap(), elf)
}

/// `elf` run to `ms` milliseconds after power-on.
fn run_to(elf: &[u8], ms: u64) -> Standalone {
    let mut mcu = chip(elf);
    let stop = mcu.advance_to(Time::from_ms(ms));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    mcu
}

/// The fault that `elf` stops with within 10 ms.
fn fault(elf: &[u8]) -> ComponentFault {
    of_u1(chip(elf).advance_to(Time::from_ms(10)).unwrap_err())
}

/// Whether `elf` stops with an undefined setting of a timer.
fn undefined(elf: &[u8]) -> bool {
    let ComponentFault::Peripheral { peripheral, fault } = fault(elf) else {
        panic!("not a peripheral's")
    };
    assert!(peripheral.starts_with("TA"), "{peripheral}: {fault:?}");
    matches!(fault, PeripheralFault::Undefined { .. })
}

/// The times at which the chip's pin `name` changed from a level other than
/// `to` but floating to `to`.
fn edges(mcu: &Standalone, name: &str, to: Level) -> Vec<Time> {
    let history = mcu.nets().history(mcu.pad(name).unwrap());
    let changes = history.windows(2).filter(|pair| {
        let (before, level) = (pair[0].1, pair[1].1);
        level == to && before != to && before != Level::Floating
    });
    changes.map(|pair| pair[1].0).collect()
}

/// The times at which the chip's pin `name` rose from low.
fn rises(mcu: &Standalone, name: &str) -> Vec<Time> {
    edges(mcu, name, Level::High)
}

/// The times at which the chip's pin `name` fell from high.
fn falls(mcu: &Standalone, name: &str) -> Vec<Time> {
    edges(mcu, name, Level::Low)
}

/// The cycles of ACLK from `from` to `to`.
fn aclk_cycles(from: Time, to: Time) -> u64 {
    ((to - from).as_ps() as f64 / ACLK_PS).round() as u64
}

/// The cycles of ACLK between successive times.
fn spans(times: &[Time]) -> Vec<u64> {
    times.windows(2).map(|pair| aclk_cycles(pair[0], pair[1])).collect()
}

/// A driver on the chip's pin `name`, as something on the board.
fn bench(mcu: &mut Standalone, name: &str) -> DriverId {
    let net = mcu.pad(name).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
}

// ---- counter and outputs ----

/// In up mode "the number of timer counts in the period is TAxCCR0 + 1", and
/// in reset/set mode OUTn is reset when the timer counts to TAxCCRn and set
/// when it counts to TAxCCR0: high from TAxCCR0 to TAxCCR1. P1SEL1.1 and
/// P1DIR.1 give P1.1 Timer0_A3's TA0.1. SLAU445I sections 13.2.3.1 and
/// 13.2.5, SLASE59F table 6-17.
#[test]
fn reset_set_mode_makes_pwm_on_a_pin() {
    let mcu = run_to(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             bis.b #0x02, &0x020c
             bis.b #0x02, &0x0204
             bic #1, &0x0130
             mov #99, &0x0392
             mov #25, &0x0394
             mov #0x00e0, &0x0384
             mov #0x0110, &0x0380
             jmp ."
        ),
        20,
    );
    let (rising, falling) = (rises(&mcu, "P1.1"), falls(&mcu, "P1.1"));
    assert!(rising.len() >= 5, "{rising:?}");
    assert!(spans(&rising).iter().all(|&span| span == 100), "{:?}", spans(&rising));
    let high: Vec<u64> = rising.iter().zip(&falling).map(|(&r, &f)| aclk_cycles(r, f)).collect();
    assert!(high.iter().all(|&high| high == 26), "{high:?}");
}

/// "The selected clock source can be further divided by 2, 3, 4, 5, 6, 7, or
/// 8 using the TAIDEX bits", after ID: here by 2 and then by 3, so that each
/// count takes 6 cycles of ACLK. In toggle mode OUT1 toggles once in each
/// period of TAxCCR0 + 1 = 10 counts. SLAU445I section 13.2.1.1, table 13-9.
#[test]
fn taidex_divides_the_clock_after_id() {
    let mcu = run_to(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             bis.b #0x02, &0x020c
             bis.b #0x02, &0x0204
             bic #1, &0x0130
             mov #2, &0x03a0
             mov #9, &0x0392
             mov #0x0080, &0x0384
             mov #0x0150, &0x0380
             mov &0x03a0, r5
             jmp ."
        ),
        20,
    );
    let rising = rises(&mcu, "P1.1");
    assert!(rising.len() >= 3, "{rising:?}");
    assert!(spans(&rising).iter().all(|&span| span == 120), "{:?}", spans(&rising));
    assert_eq!(r(&mcu, 5), 2);
}

/// "The next time interval is added to the TAxCCRn register in the
/// interrupt service routine", SLAU445I section 13.2.3.3, here 50 counts each
/// time, with OUT1 toggling at each: high for 50 counts and low for 50.
/// Section 13.2.4.2 says instead that "Updating TAxCCRn while the timer is
/// running could result in unexpected behaviors". The model follows section
/// 13.2.3.3, which shows how, as SLAU144K section 12.2.3.4 does for the
/// MSP430G2xx. Reading TA0IV clears CCR1's flag, vector 59.
#[test]
fn continuous_mode_takes_intervals_added_in_the_handler() {
    let mcu = run_to(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x3000, sp
             mov #0x5a80, &0x01cc
             bis.b #0x02, &0x020c
             bis.b #0x02, &0x0204
             bic #1, &0x0130
             mov #50, &0x0394
             mov #0x0090, &0x0384
             mov #0x0120, &0x0380
             eint
             jmp .
         isr:
             mov &0x03ae, r14
             add #50, &0x0394
             reti
             .section .vectors, \"a\"
             .space 2 * 59
             .word isr
             "
        ),
        20,
    );
    let rising = rises(&mcu, "P1.1");
    assert!(rising.len() >= 4, "{rising:?}");
    assert!(spans(&rising).iter().all(|&span| span == 100), "{:?}", spans(&rising));
}

/// Timer2_A2 counts and interrupts as the others do: TA2CCR0's flag
/// requests vector 56 once in each period of 10 counts, 305 µs, so 32 times
/// in the first 10 ms. SLAU445I section 13.2.6.1, SLASE59F table 6-4.
#[test]
fn timer2_a2_interrupts_at_taxccr0() {
    let mcu = run_to(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x3000, sp
             mov #0x5a80, &0x01cc
             clr r15
             mov #9, &0x0412
             mov #0x0010, &0x0402
             mov #0x0110, &0x0400
             eint
             jmp .
         isr:
             inc r15
             reti
             .section .vectors, \"a\"
             .space 2 * 56
             .word isr
             "
        ),
        10,
    );
    assert_eq!(r(&mcu, 15), 32);
}

/// Timer2_A2 and Timer3_A2 have two capture/compare blocks, SLASE59F section
/// 6.10.8: TA2CCTL2, where Timer0_A3's TA0CCTL2 is, is nothing's.
#[test]
fn a_timer_with_two_blocks_has_no_third() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x0386, r4
         mov &0x0406, r5
         jmp ."
    );
    assert_eq!(fault(elf), ComponentFault::BadDataAddress { addr: 0x0406 });
}

// ---- interrupts ----

/// "The highest-priority enabled interrupt generates a number in the TAxIV
/// register", TAxCCR1's 02h first and TAIFG's 0Eh last, and "Any access,
/// read or write, of the TAxIV register automatically resets the
/// highest-pending interrupt flag". SLAU445I section 13.2.6.2, table 13-8.
#[test]
fn taxiv_gives_0eh_for_taifg_after_the_blocks() {
    let mcu = run_to(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov #0x0011, &0x0384
             mov #0x0003, &0x0380
             mov &0x03ae, r5
             mov &0x03ae, r6
             mov &0x03ae, r7
             jmp ."
        ),
        1,
    );
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x02, 0x0E, 0x00]);
}

// ---- clocks ----

/// A peripheral that counts SMCLK requests it, so that it runs in LPM3 with
/// CSCTL8's SMCLKREQEN set, as after a reset, and stops with it clear.
/// SLAU445I section 3.2.12. TA0R at 3 ms and at 5 ms, with CSCTL8 =
/// `csctl8`.
fn tar_in_lpm3(csctl8: u16) -> (u32, u32) {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0xc500, &0x0190
     wait:
         bit #0x0300, &0x018e
         jnz wait
         mov #0x0220, &0x0380
         bis #0x00d0, sr
         jmp ."
    );
    let tar = |ms| {
        let mut mcu = chip(elf);
        mcu.mem.debug_write(0xC500, Size::Half, csctl8.into()).unwrap().unwrap();
        let stop = mcu.advance_to(Time::from_ms(ms));
        assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
        mcu.read(0x0390, Size::Half).unwrap()
    };
    (tar(3), tar(5))
}

/// See [`tar_in_lpm3`].
#[test]
fn lpm3_stops_smclk_for_a_timer_only_without_smclkreqen() {
    let (early, late) = tar_in_lpm3(0x0007);
    assert!(late > early + 1000, "{early} {late}");
    let (early, late) = tar_in_lpm3(0x0003);
    assert_eq!(early, late);
}

/// SMCLK from the DCO has no known frequency before the FLL locks, see
/// [`crate::fr2xx::cs`], so neither has the time of a count, here to
/// TA0CCR1.
#[test]
fn a_count_of_smclk_before_the_fll_locks_is_a_finding() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #10, &0x0394
         mov #0x0220, &0x0380
         jmp ."
    );
    let mut mcu = load(config(), elf);
    let ComponentFault::Finding { kind, .. } = of_u1(mcu.advance_to(Time::from_ms(1)).unwrap_err())
    else {
        panic!("no finding");
    };
    assert_eq!(kind, FindingKind::UnknownFrequency);
}

/// TA0R at 2, 3, 4 and 5 ms, counting SMCLK in continuous mode from when the
/// FLL has locked, with `change` made at 3.5 ms.
fn tar_across(change: impl FnOnce(&mut Standalone)) -> [u32; 4] {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
     wait:
         bit #0x0300, &0x018e
         jnz wait
         mov #0x0220, &0x0380
         jmp ."
    ));
    let tar_at = |mcu: &mut Standalone, us| {
        let stop = mcu.advance_to(Time::from_us(us));
        assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
        mcu.read(0x0390, Size::Half).unwrap()
    };
    let before = [tar_at(&mut mcu, 2_000), tar_at(&mut mcu, 3_000)];
    let stop = mcu.advance_to(Time::from_us(3_500));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    change(&mut mcu);
    [before[0], before[1], tar_at(&mut mcu, 4_000), tar_at(&mut mcu, 5_000)]
}

/// Set `bits` in the register at `addr`.
fn set(mcu: &mut Standalone, addr: u32, bits: u32) {
    let value = mcu.read(addr, Size::Half).unwrap();
    mcu.write(addr, Size::Half, value | bits).unwrap();
}

/// A change of SMCLK is "synchronized … to avoid critical race conditions",
/// SLAU445I section 3.2.14, and the timer has to be stopped only to change
/// its own settings, section 13.2.7. So it counts on across a change of
/// CSCTL5's DIVS to 001b, /2: 1048.6 counts in each millisecond before,
/// about 786 in the one with the change, which comes at the end of the
/// instruction after 3.5 ms, and 524.3 after. Table 3-8.
#[test]
fn the_timer_counts_on_across_a_change_of_smclk() {
    let tar = tar_across(|mcu| set(mcu, 0x018a, 0x0010));
    let counts: Vec<u32> = tar.windows(2).map(|pair| pair[1] - pair[0]).collect();
    let near = |count: u32, to: u32, by| count.abs_diff(to) <= by;
    assert!(near(counts[0], 1049, 1) && near(counts[1], 786, 3), "{counts:?}");
    assert!(near(counts[2], 524, 1), "{counts:?}");
}

/// SMCLKOFF stops SMCLK in active mode unless a peripheral requests it with
/// CSCTL8's SMCLKREQEN set, as after a reset, SLAU445I section 3.2.12 and
/// tables 3-8 and 3-11. With SMCLKREQEN clear, CSCTL8 at 0003h, the timer
/// stops as SMCLKOFF is set.
#[test]
fn smclkoff_stops_smclk_for_a_timer_only_without_smclkreqen() {
    let off = |csctl8| {
        move |mcu: &mut Standalone| {
            mcu.write(0x0190, Size::Half, csctl8).unwrap();
            set(mcu, 0x018a, 0x0100);
        }
    };
    let stopped = tar_across(off(0x0003));
    assert!(stopped[2] - stopped[1] < 600, "{stopped:?}");
    assert_eq!(stopped[2], stopped[3], "{stopped:?}");
    let running = tar_across(off(0x0007));
    assert!(running[3] > running[2] + 1000, "{running:?}");
}

// ---- capture ----

/// "If a capture occurs: The timer value is copied into the TAxCCRn
/// register. The interrupt flag CCIFG is set." On both edges of a 300 µs
/// pulse at P1.1, TA0.CCI1A, which P1SEL1.1 with P1DIR.1 clear selects, of
/// SMCLK at 1048576 Hz: 314.6 counts. SLAU445I section 13.2.4.1, SLASE59F
/// tables 6-11 and 6-17.
#[test]
fn a_capture_measures_a_pulse() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x02, &0x020c
         bic #1, &0x0130
     wait:
         bit #0x0300, &0x018e
         jnz wait
         mov #0xc100, &0x0384
         mov #0x0220, &0x0380
     rising:
         bit #1, &0x0384
         jz rising
         mov &0x0394, r4
         bic #1, &0x0384
     falling:
         bit #1, &0x0384
         jz falling
         mov &0x0394, r5
         mov &0x0384, r6
         jmp ."
    ));
    let pulse = bench(&mut mcu, "P1.1");
    mcu.drive(pulse, Drive::Low);
    mcu.driver_schedule(pulse, Drive::High, Time::from_ms(2));
    mcu.driver_schedule(pulse, Drive::Low, Time::from_us(2300));
    let stop = mcu.advance_to(Time::from_ms(3));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert!((314..=315).contains(&(r(&mcu, 5) - r(&mcu, 4))), "{} {}", r(&mcu, 4), r(&mcu, 5));
    assert_eq!(r(&mcu, 6) & 0x0002, 0);
}

// ---- what SLAU445I leaves unsettled ----

/// "Changing TAxCCR0 while the timer is running may result in unexpected
/// behaviors", in up mode. SLAU445I section 13.2.3.1.1.
#[test]
fn a_change_of_taxccr0_while_counting_to_it_faults() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #100, &0x0392
         mov #0x0110, &0x0380
         mov #200, &0x0392
         jmp ."
    )));
}

/// "To move from one mode to another, first stop the timer", SLAU445I
/// section 13.2.3.
#[test]
fn a_switch_between_modes_that_count_faults() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #100, &0x0392
         mov #0x0120, &0x0380
         mov #0x0110, &0x0380
         jmp ."
    )));
}

/// TACLR is among the controls "designed not to be dynamically updated
/// while the timer is running", SLAU445I section 13.2.7.
#[test]
fn taclr_while_counting_faults() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0120, &0x0380
         bis #0x0004, &0x0380
         jmp ."
    )));
}

/// "If TAxCCR0 is less than TAxR or equal to TAxR, the timer rolls back to
/// zero and then counts up to TAxCCR0. One additional count may occur",
/// SLAU445I section 13.2.3.1.1.
#[test]
fn starting_up_mode_with_taxccr0_at_or_below_taxr_faults() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #100, &0x0390
         mov #50, &0x0392
         mov #0x0110, &0x0380
         jmp ."
    )));
}

/// "The clock divider (ID bits and TAIDEX bits) should not be changed while
/// the timer is running", SLAU445I section 13.2.1.1.
#[test]
fn a_change_of_taidex_while_counting_faults() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0120, &0x0380
         mov #3, &0x03a0
         jmp ."
    )));
}

/// Timer_A's registers have word access, SLAU445I table 13-3.
#[test]
fn a_byte_access_faults() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b &0x0380, r5
         jmp ."
    )));
}

// ---- resets ----

/// The registers are reset by a POR, `-(0)`, SLAU445I section 13.3: a PUC,
/// here by a wrong password to WDTCTL, keeps TA0CCR0, and a POR, by
/// PMMSWPOR, clears it. SYSRSTIV gives 02h after power-on, SLASE59F table
/// 6-9.
#[test]
fn a_puc_keeps_the_registers_and_a_por_clears_them() {
    let after = |reset: &str| {
        let elf = match reset {
            "puc" => msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc
                 cmp #0x02, &0x015e
                 jne second
                 mov #1234, &0x0392
                 mov #0, &0x01cc
             second:
                 mov &0x0392, r5
                 jmp ."
            ),
            _ => msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc
                 cmp #0x02, &0x015e
                 jne second
                 mov #1234, &0x0392
                 mov.b #0xa5, &0x0121
                 bis.b #0x08, &0x0120
             second:
                 mov &0x0392, r5
                 jmp ."
            ),
        };
        r(&run_to(elf, 10), 5)
    };
    assert_eq!(after("puc"), 1234);
    assert_eq!(after("por"), 0);
}

// ---- TAxCLK ----

/// The chip with `elf` loaded and a clock of `hz` from 0 s at the pin `pin`,
/// from a driver on the board.
fn clocked(elf: &[u8], pin: &str, hz: u64) -> Standalone {
    let mut mcu = chip(elf);
    let driver = bench(&mut mcu, pin);
    mcu.drive(driver, Drive::Clock(Square::new(Frequency::from_hz(hz), Time::ZERO)));
    mcu
}

/// The register at `addr` as the chip counts from `from` to `to`.
fn counted(mcu: &mut Standalone, addr: u32, from: Time, to: Time) -> u32 {
    assert_eq!(mcu.advance_to(from), Ok(Stop::Deadline));
    let before = mcu.read(addr, Size::Half).unwrap();
    assert_eq!(mcu.advance_to(to), Ok(Stop::Deadline));
    mcu.read(addr, Size::Half).unwrap() - before
}

/// Counts TA0CLK at P1.0, which P1SEL1.0 gives Timer0_A3, SLASE59F tables
/// 6-11 and 6-17, in continuous mode.
const COUNTS_TA0CLK: &[u8] = msp430_asm!(
    cpu = "msp430x",
    base = "0xc400",
    "mov #0x5a80, &0x01cc
     bic #1, &0x0130
     bis.b #0x01, &0x020c
     mov #0x0020, &0x0380
     jmp ."
);

/// TASSEL 00b counts TAxCLK, SLAU445I table 13-4: the rising edges of a
/// 100 kHz clock at P1.0, 50 of them from 505 µs to 1005 µs.
#[test]
fn the_timer_counts_a_clock_at_taxclk() {
    let mut mcu = clocked(COUNTS_TA0CLK, "P1.0", 100_000);
    assert_eq!(counted(&mut mcu, 0x0390, Time::from_us(505), Time::from_us(1005)), 50);
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// Timer1_A3's TA1CLK is P1.6, which P1SEL1.6 gives it, SLASE59F tables 6-12
/// and 6-18.
#[test]
fn timer1_counts_a_clock_at_p16() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #1, &0x0130
         bis.b #0x40, &0x020c
         mov #0x0020, &0x03c0
         jmp ."
    );
    let mut mcu = clocked(elf, "P1.6", 100_000);
    assert_eq!(counted(&mut mcu, 0x03d0, Time::from_us(505), Time::from_us(1005)), 50);
}

/// SLASE59F table 5-13 gives fTA as 16 MHz at most for an external clock:
/// 20 MHz at TA0CLK is a finding.
#[test]
fn a_clock_at_taxclk_above_fta_is_a_finding() {
    let mut mcu = clocked(COUNTS_TA0CLK, "P1.0", 20_000_000);
    let fault = of_u1(mcu.advance_to(Time::from_us(100)).unwrap_err());
    let ComponentFault::Finding { kind, .. } = fault else { panic!("{fault:?}") };
    assert_eq!(kind, FindingKind::ClockFrequency);
}

/// TA0CLK counts the pulses at P1.0 at whatever time they come, SLAU445I
/// section 13.2.1.1: "externally from TAxCLK".
#[test]
fn the_timer_counts_pulses_at_taxclk() {
    let mut mcu = chip(COUNTS_TA0CLK);
    let driver = bench(&mut mcu, "P1.0");
    mcu.drive(driver, Drive::Low);
    for time in [100, 250, 433].map(Time::from_us) {
        mcu.driver_schedule(driver, Drive::High, time);
        mcu.driver_schedule(driver, Drive::Low, time + Time::from_us(2));
    }
    assert_eq!(counted(&mut mcu, 0x0390, Time::from_us(50), Time::from_us(500)), 3);
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// In set mode, OUTn is set as the timer counts to TAxCCRn, SLAU445I section
/// 13.2.5: at the moment that the third pulse at TA0CLK rises, between the
/// edges of MCLK.
#[test]
fn a_count_at_a_pulse_at_taxclk_sets_outn_as_it_rises() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #1, &0x0130
         bis.b #0x03, &0x020c
         bis.b #0x02, &0x0204
         mov #3, &0x0394
         mov #0x0020, &0x0384
         mov #0x0020, &0x0380
         jmp ."
    ));
    let driver = bench(&mut mcu, "P1.0");
    mcu.drive(driver, Drive::Low);
    let pulses = [100_300, 200_300, 300_300].map(Time::from_ns);
    for time in pulses {
        mcu.driver_schedule(driver, Drive::High, time);
        mcu.driver_schedule(driver, Drive::Low, time + Time::from_us(2));
    }
    assert_eq!(mcu.advance_to(Time::from_us(400)), Ok(Stop::Deadline));
    assert_eq!(rises(&mcu, "P1.1"), [pulses[2]]);
}

/// fTA is 16 MHz at most with a duty cycle of 50 % ± 10 %, SLASE59F table
/// 5-13: a pulse at TA0CLK shorter than 40 % of its period, 25 ns, is a
/// finding.
#[test]
fn a_pulse_at_taxclk_shorter_than_fta_allows_is_a_finding() {
    let mut mcu = chip(COUNTS_TA0CLK);
    let driver = bench(&mut mcu, "P1.0");
    mcu.drive(driver, Drive::Low);
    mcu.driver_schedule(driver, Drive::High, Time::from_us(100));
    mcu.driver_schedule(driver, Drive::Low, Time::from_us(100) + Time::from_ns(24));
    let fault = of_u1(mcu.advance_to(Time::from_us(200)).unwrap_err());
    let ComponentFault::Finding { kind, .. } = fault else { panic!("{fault:?}") };
    assert_eq!(kind, FindingKind::PulseDuration);
}

/// INCLK has no source on the MSP430FR2433, SLASE59F tables 6-11 and 6-12:
/// counting it has no model.
#[test]
fn counting_inclk_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #1, &0x0130
         mov #0x0320, &0x0380
         jmp ."
    );
    let ComponentFault::Peripheral { fault, .. } = fault(elf) else { panic!("not a timer's") };
    assert!(matches!(fault, PeripheralFault::Unmodelled { .. }), "{fault:?}");
}
