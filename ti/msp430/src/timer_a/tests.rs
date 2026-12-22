//! Timer0_A3 and Timer1_A3 of the MSP430G2553, at its pins. SLAU144K
//! chapter 12.
//!
//! Timer0_A3's registers are TA0CTL at 160h, TA0CCTL0 to TA0CCTL2 at 162h
//! to 166h, TA0R at 170h, TA0CCR0 to TA0CCR2 at 172h to 176h and TA0IV at
//! 12Eh. Timer1_A3's are at 180h to 196h, and TA1IV at 11Eh. SLAS735J table
//! 14. Its interrupts are vectors 25 and 24, and Timer1_A3's 29 and 28,
//! table 5. The programs stop the watchdog first, and count SMCLK, which
//! runs at 1 MHz.

use microsim_asm::msp430_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use crate::chip::Standalone;
use crate::chip::tests::{chip, fault, of_u1, r, run};
use crate::sfr::Shared;

const TA0CTL: u32 = 0x0160;
const TA0CCTL0: u32 = 0x0162;
const TA0R: u32 = 0x0170;

/// The times at which the chip's pin `name` went high and low, after it
/// first was either.
fn edges(mcu: &Standalone, name: &str) -> (Vec<Time>, Vec<Time>) {
    let history = mcu.nets().history(mcu.pin(name).unwrap());
    let changes = history.iter().zip(&history[1..]);
    let (mut rising, mut falling) = (Vec::new(), Vec::new());
    for (&(_, before), &(time, level)) in changes {
        match (before, level) {
            (Level::Low, Level::High) => rising.push(time),
            (Level::High, Level::Low) => falling.push(time),
            _ => {}
        }
    }
    (rising, falling)
}

/// The spans between successive times, in microseconds.
fn spans(times: &[Time]) -> Vec<u64> {
    times.windows(2).map(|pair| (pair[1] - pair[0]).as_ps() / 1_000_000).collect()
}

/// `elf` run to `time`.
fn run_to(elf: &[u8], time: Time) -> Standalone {
    let mut mcu = chip(elf);
    let stop = mcu.run_to(time);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    mcu
}

/// TA0R, TACCR0's CCIFG and TAIFG, every 2 µs from 24 µs before `around`
/// to 24 µs after, as they change. The programs divide SMCLK by 8, so
/// that the core, which reads them every 2 µs as it loops on JMP $, sees
/// each count.
fn states(elf: &[u8], around: Time) -> Vec<(u32, u32, u32)> {
    let mut seen = Vec::new();
    for us in (0..=48).step_by(2) {
        let mut mcu = run_to(elf, around - Time::from_us(24) + Time::from_us(us));
        let state =
            (read(&mut mcu, TA0R), read(&mut mcu, TA0CCTL0) & 1, read(&mut mcu, TA0CTL) & 1);
        if seen.last() != Some(&state) {
            seen.push(state);
        }
    }
    seen
}

/// A register of the timer, as a debugger reads it.
fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Half).unwrap()
}

/// The timer's fault that `elf` stops with.
fn timer_fault(elf: &[u8]) -> PeripheralFault {
    let ComponentFault::Peripheral { peripheral, fault } = fault(elf) else {
        panic!("not a peripheral's")
    };
    assert!(peripheral.starts_with("TA"), "{peripheral}: {fault:?}");
    fault
}

fn unmodelled(elf: &[u8]) -> bool {
    matches!(timer_fault(elf), PeripheralFault::Unmodelled { .. })
}

fn undefined(elf: &[u8]) -> bool {
    matches!(timer_fault(elf), PeripheralFault::Undefined { .. })
}

// ---- counter ----

/// In up mode "the number of timer counts in the period is TACCR0+1", and
/// in reset/set mode OUTx is reset when the timer counts to TACCRx and set
/// when it counts to TACCR0: high from TACCR0 to TACCR1. P1SEL.2 and
/// P1DIR.2 give P1.2 Timer0_A3's TA1. SLAU144K sections 12.2.3.1 and
/// 12.2.5, SLAS735J table 16.
#[test]
fn reset_set_mode_makes_pwm_on_a_pin() {
    let mcu = run_to(
        msp430_asm!(
            "mov #0x5a80, &0x0120
             bis.b #0x04, &0x0026
             bis.b #0x04, &0x0022
             mov #999, &0x0172
             mov #250, &0x0174
             mov #0x00e0, &0x0164
             mov #0x0210, &0x0160
             jmp ."
        ),
        Time::from_ms(5),
    );
    let (rising, falling) = edges(&mcu, "P1.2");
    assert_eq!(spans(&rising), [1000, 1000, 1000]);
    let high: Vec<u64> = rising.iter().zip(&falling).map(|(&r, &f)| (f - r).as_ps()).collect();
    assert_eq!(high, [251_000_000; 4]);
}

/// "The TACCR0 CCIFG interrupt flag is set when the timer counts to the
/// TACCR0 value. The TAIFG interrupt flag is set when the timer counts from
/// TACCR0 to zero." In toggle mode, OUT0 toggles at TACCR0. SLAU144K
/// section 12.2.3.1, figure 12-3.
#[test]
fn up_mode_sets_taccr0_s_flag_at_taccr0_and_taifg_one_count_later() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x0026
         bis.b #0x02, &0x0022
         mov #99, &0x0172
         mov #0x0080, &0x0162
         mov #0x02d0, &0x0160
         jmp ."
    );
    let (rising, _) = edges(&run_to(elf, Time::from_ms(1)), "P1.1");
    let seen = states(elf, rising[0]);
    assert!(seen.windows(3).any(|w| w == [(98, 0, 0), (99, 1, 0), (0, 1, 1)]), "{seen:?}");
}

/// "The TAIFG interrupt flag is set when the timer counts from 0FFFFh to
/// zero". "Any write to TAR will take effect immediately", so the program
/// starts it near the end. SLAU144K sections 12.2.1 and 12.2.3.3.
#[test]
fn continuous_mode_sets_taifg_as_it_counts_from_0ffffh_to_0() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x0026
         bis.b #0x02, &0x0022
         mov #0xffff, &0x0172
         mov #0x0080, &0x0162
         mov #0xfff0, &0x0170
         mov #0x02e0, &0x0160
         jmp ."
    );
    let (rising, _) = edges(&run_to(elf, Time::from_ms(1)), "P1.1");
    let seen = states(elf, rising[0]);
    assert!(seen.windows(3).any(|w| w == [(0xFFFE, 0, 0), (0xFFFF, 1, 0), (0, 1, 1)]), "{seen:?}");
}

/// In up/down mode "the period is twice the value in TACCR0", and TACCR0's
/// flag is set once in it, so OUT0 toggles every 2 × TACCR0 counts.
/// SLAU144K section 12.2.3.5.
#[test]
fn up_down_mode_has_a_period_of_twice_taccr0() {
    let mcu = run_to(
        msp430_asm!(
            "mov #0x5a80, &0x0120
             bis.b #0x02, &0x0026
             bis.b #0x02, &0x0022
             mov #100, &0x0172
             mov #0x0080, &0x0162
             mov #0x0230, &0x0160
             jmp ."
        ),
        Time::from_ms(2),
    );
    let (rising, falling) = edges(&mcu, "P1.1");
    let mut toggles: Vec<Time> = rising.into_iter().chain(falling).collect();
    toggles.sort();
    assert!(toggles.len() >= 5, "{toggles:?}");
    assert!(spans(&toggles).iter().all(|&span| span == 200), "{:?}", spans(&toggles));
}

/// "TAIFG is set when the timer completes counting down from 0001h to
/// 0000h", half a period after TACCR0's flag. SLAU144K section 12.2.3.5,
/// figure 12-8.
#[test]
fn up_down_mode_sets_taifg_as_it_counts_down_to_0() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x0026
         bis.b #0x02, &0x0022
         mov #100, &0x0172
         mov #0x0080, &0x0162
         mov #0x02f0, &0x0160
         jmp ."
    );
    let (rising, _) = edges(&run_to(elf, Time::from_ms(1)), "P1.1");
    let seen = states(elf, rising[0]);
    assert!(seen.windows(3).any(|w| w == [(99, 0, 0), (100, 1, 0), (99, 1, 0)]), "{seen:?}");
    let seen = states(elf, rising[0] + Time::from_us(800));
    assert!(seen.windows(3).any(|w| w == [(1, 1, 0), (0, 1, 1), (1, 1, 1)]), "{seen:?}");
}

/// IDx = 11 divides the clock by 8. SLAU144K table 12-4.
#[test]
fn idx_divides_the_clock() {
    let mcu = run_to(
        msp430_asm!(
            "mov #0x5a80, &0x0120
             bis.b #0x02, &0x0026
             bis.b #0x02, &0x0022
             mov #99, &0x0172
             mov #0x0080, &0x0162
             mov #0x02d0, &0x0160
             jmp ."
        ),
        Time::from_ms(5),
    );
    let (rising, _) = edges(&mcu, "P1.1");
    assert_eq!(spans(&rising), [1600, 1600]);
}

/// "Setting TACLR also clears the clock divider", and "the TACLR bit is
/// automatically reset and always reads as zero". SLAU144K sections 12.2.1
/// and 12.3.1.
#[test]
fn taclr_clears_tar_and_reads_as_0() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0220, &0x0160
         mov #100, r4
     wait:
         dec r4
         jnz wait
         mov &0x0170, r5
         bis #0x0004, &0x0160
         mov &0x0170, r6
         mov &0x0160, r7
         mov #0, &0x0160
         jmp ."
    ));
    assert!(r(&mcu, 5) > 200, "{}", r(&mcu, 5));
    assert!(r(&mcu, 6) < 10, "{}", r(&mcu, 6));
    assert_eq!(r(&mcu, 7), 0x0220);
}

/// "When the timer mode is either up or up/down, the timer may be stopped
/// by writing 0 to TACCR0. The timer may then be restarted by writing a
/// nonzero value to TACCR0. In this scenario, the timer starts incrementing
/// in the up direction from zero." SLAU144K section 12.2.2.
#[test]
fn a_write_of_taccr0_starts_the_timer_from_0_in_up_mode() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0210, &0x0160
         mov &0x0170, r4
         mov #50000, &0x0172
         mov #100, r5
     wait:
         dec r5
         jnz wait
         mov &0x0170, r6
         mov #0, &0x0160
         jmp ."
    ));
    assert_eq!(r(&mcu, 4), 0);
    assert!((300..400).contains(&r(&mcu, 6)), "{}", r(&mcu, 6));
}

/// SCG1 turns SMCLK off, which stops a timer that counts it. SLAU144K
/// section 2.3.
#[test]
fn lpm3_stops_a_timer_that_counts_smclk() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0220, &0x0160
         bis #0x00d0, sr
         jmp ."
    );
    let mut early = run_to(elf, Time::from_ms(1));
    let mut late = run_to(elf, Time::from_ms(3));
    let early = read(&mut early, TA0R);
    assert!(early < 20, "{early}");
    assert_eq!(read(&mut late, TA0R), early);
}

// ---- output unit ----

/// The timer counts SMCLK, at 1 MHz here, whatever MCLK: with MCLK at an
/// eighth of that, reset/set mode still has OUTx high for TACCR1 + 1 = 11
/// counts of a period of TACCR0 + 1 = 21, not at MCLK's edges, 8 µs apart.
/// SLAU144K sections 12.2.1 and 12.2.5.
#[test]
fn the_timer_counts_smclk_whatever_mclk() {
    let mcu = run_to(
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b #0x30, &0x0058
             bis.b #0x04, &0x0026
             bis.b #0x04, &0x0022
             mov #20, &0x0172
             mov #10, &0x0174
             mov #0x00e0, &0x0164
             mov #0x0210, &0x0160
             jmp ."
        ),
        Time::from_ms(1),
    );
    let (rising, falling) = edges(&mcu, "P1.2");
    assert_eq!(spans(&rising[..4]), [21, 21, 21]);
    let high: Vec<u64> = rising.iter().zip(&falling).map(|(&r, &f)| (f - r).as_ps()).collect();
    assert_eq!(high[..4], [11_000_000; 4]);
}

/// "The output signal OUTx is defined by the OUTx bit" in output mode 0,
/// and "updates immediately". SLAU144K table 12-2.
#[test]
fn output_mode_0_drives_the_out_bit() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x04, &0x0026
         bis.b #0x04, &0x0022
         mov #0x0004, &0x0164
         jmp ."
    ));
    let (rising, _) = edges(&mcu, "P1.2");
    assert_eq!(rising.len(), 1);
    assert_eq!(mcu.nets().level(mcu.pin("P1.2").unwrap()), Level::High);
}

/// In set/reset mode, OUTx is set at TACCRx and reset at TACCR0: with
/// TACCR1 equal to TACCR0, both at one count. SLAU144K table 12-2.
#[test]
fn an_output_mode_that_both_taccrx_and_taccr0_act_on_at_once_faults() {
    assert!(undefined(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #99, &0x0172
         mov #99, &0x0174
         mov #0x0060, &0x0164
         mov #0x0210, &0x0160
         jmp ."
    )));
}

/// "When switching between output modes, one of the OUTMODx bits should
/// remain set during the transition, unless switching to mode 0.
/// Otherwise, output glitching can occur." SLAU144K section 12.2.5.4.
#[test]
fn switching_output_modes_with_no_outmod_bit_set_throughout_faults() {
    assert!(undefined(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0060, &0x0164
         mov #0x0080, &0x0164
         jmp ."
    )));
    run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0060, &0x0164
         bis #0x00e0, &0x0164
         bic #0x0060, &0x0164
         jmp ."
    ));
}

// ---- capture ----

/// "The timer value is copied into the TACCRx register" on the edge that
/// CMx selects of the input CCISx selects, and CCIFG is set: capturing both
/// edges of a pulse on P2.1, Timer1_A3's CCI1A, measures it. SLAU144K
/// section 12.2.4, SLAS735J tables 13 and 20.
#[test]
fn a_capture_measures_a_pulse() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x002e
         mov #0xc100, &0x0184
         mov #0x0220, &0x0180
     rising:
         bit #1, &0x0184
         jz rising
         mov &0x0194, r4
         bic #1, &0x0184
     falling:
         bit #1, &0x0184
         jz falling
         mov &0x0194, r5
         mov &0x0184, r6
         jmp ."
    ));
    let pulse = bench(&mut mcu, "P2.1");
    mcu.drive(pulse, Drive::Low);
    mcu.schedule_drive(pulse, Drive::High, Time::from_ms(1));
    mcu.schedule_drive(pulse, Drive::Low, Time::from_us(1300));
    let stop = mcu.run_to(Time::from_ms(2));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!(r(&mcu, 5) - r(&mcu, 4), 300);
    assert!((950..1000).contains(&r(&mcu, 4)), "{}", r(&mcu, 4));
    assert_eq!(r(&mcu, 6) & 0x0002, 0);
}

/// "Bit COV is set when" a second capture is "performed before the value
/// from the first capture was read". SLAU144K section 12.2.4, figure 12-11.
#[test]
fn a_second_capture_before_taccrx_is_read_sets_cov() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x002e
         mov #0x4100, &0x0184
         mov #0x0220, &0x0180
         jmp ."
    ));
    let pulse = bench(&mut mcu, "P2.1");
    mcu.drive(pulse, Drive::Low);
    for (us, drive) in [(100, Drive::High), (200, Drive::Low), (300, Drive::High)] {
        mcu.schedule_drive(pulse, drive, Time::from_us(us));
    }
    let stop = mcu.run_to(Time::from_us(250));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!(read(&mut mcu, 0x0184) & 0x0003, 0x0001);
    let stop = mcu.run_to(Time::from_us(400));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!(read(&mut mcu, 0x0184) & 0x0003, 0x0003);
}

/// "Software then sets CCIS1 = 1 and toggles bit CCIS0 to switch the
/// capture signal between VCC and GND, initiating a capture each time CCIS0
/// changes state." SLAU144K section 12.2.4.1.
#[test]
fn switching_between_gnd_and_vcc_captures() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0xe100, &0x0164
         mov #0x0220, &0x0160
         mov #100, r4
     wait:
         dec r4
         jnz wait
         xor #0x1000, &0x0164
         mov &0x0170, r6
         mov &0x0174, r5
         mov &0x0164, r7
         jmp ."
    ));
    let (captured, tar) = (r(&mcu, 5), r(&mcu, 6));
    assert!(captured > 200 && tar > captured && tar - captured < 10, "{captured} {tar}");
    assert_eq!(r(&mcu, 7) & 0x0009, 0x0009);
}

/// A capture input that no pin carries and no model drives, such as
/// Timer0_A3's CCI0B, ACLK, is not modelled. SLAS735J table 12.
#[test]
fn capturing_an_internal_signal_faults() {
    assert!(unmodelled(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x5100, &0x0162
         mov #0x0220, &0x0160
         jmp ."
    )));
}

/// An edge at P2.1 while P2SEL does not give it to Timer1_A3 is not
/// modelled, as SLAS735J does not say whether the timer sees it.
#[test]
fn an_edge_at_a_capture_input_that_its_port_keeps_faults() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x4100, &0x0184
         mov #0x0220, &0x0180
         jmp ."
    ));
    let pulse = bench(&mut mcu, "P2.1");
    mcu.drive(pulse, Drive::Low);
    mcu.schedule_drive(pulse, Drive::High, Time::from_us(100));
    let fault = of_u1(mcu.run_to(Time::from_us(200)).unwrap_err());
    assert!(matches!(
        fault,
        ComponentFault::Peripheral { fault: PeripheralFault::Unmodelled { .. }, .. }
    ));
}

/// A capture input reads its pin by the ports' thresholds: a voltage that
/// rises to half of VCC, between VIT- at its lowest and VIT+ at its
/// highest, may or may not be an edge, and is a finding. SLAS735J
/// "Schmitt-Trigger Inputs, Ports Px".
#[test]
fn a_capture_input_between_the_thresholds_is_a_finding() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x002e
         mov #0x4100, &0x0184
         mov #0x0220, &0x0180
         jmp ."
    ));
    mcu.set_volts(3.0);
    let (net, gnd) = (mcu.pin("P2.1").unwrap(), mcu.rails.gnd);
    let source = mcu.sim.add_source(net, gnd, 0.0);
    let stop = mcu.run_to(Time::from_us(100));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    mcu.sim.set_source(source, 1.5);
    let fault = of_u1(mcu.run_to(Time::from_us(200)).unwrap_err());
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault:?}") };
    assert_eq!((kind, by), (FindingKind::UnknownInput, "a Timer_A capture input"));
}

/// "Setting the SCS bit will synchronize the capture with the next timer
/// clock", which is not modelled. SLAU144K section 12.2.4.
#[test]
fn a_synchronised_capture_faults() {
    assert!(unmodelled(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x4900, &0x0164
         jmp ."
    )));
}

// ---- interrupts ----

/// "The TACCR0 CCIFG flag is automatically reset when the TACCR0 interrupt
/// request is serviced." SLAU144K section 12.2.6.1.
#[test]
fn entering_taccr0_s_handler_clears_its_flag() {
    let mcu = run(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         clr r15
         mov #0x0011, &0x0162
         eint
         jmp .
     isr:
         inc r15
         mov &0x0162, r14
         reti
         .section .vectors, \"a\"
         .space 2 * 25
         .word isr
         "
    ));
    assert_eq!((r(&mcu, 15), r(&mcu, 14) & 1), (1, 0));
}

/// TAIV gives TACCR1's flag, then TACCR2's, then TAIFG, as 02h, 04h and
/// 0Ah, and "any access, read or write, of the TAIV register automatically
/// resets the highest pending interrupt flag", so each handler takes the
/// next. SLAU144K section 12.2.6.2, table 12-9.
#[test]
fn taiv_takes_the_flags_in_order_of_priority() {
    let mcu = run(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         clr r15
         mov #0x0011, &0x0164
         mov #0x0011, &0x0166
         mov #0x0003, &0x0160
         eint
         jmp .
     isr:
         rla r15
         rla r15
         rla r15
         rla r15
         bis &0x012e, r15
         reti
         .section .vectors, \"a\"
         .space 2 * 24
         .word isr
         "
    ));
    assert_eq!(r(&mcu, 15), 0x024A);
}

/// "Disabled Timer_A interrupts do not affect the TAIV value." SLAU144K
/// section 12.2.6.2.
#[test]
fn taiv_leaves_out_disabled_flags() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0001, &0x0164
         mov #0x0011, &0x0166
         mov &0x012e, r4
         mov &0x012e, r5
         mov &0x0164, r6
         jmp ."
    ));
    assert_eq!((r(&mcu, 4), r(&mcu, 5), r(&mcu, 6) & 1), (4, 0, 1));
}

// ---- faults ----

/// TACLK and INCLK are not modelled. SLAU144K table 12-4.
#[test]
fn counting_taclk_faults() {
    assert!(unmodelled(msp430_asm!("mov #0x5a80, &0x0120\n mov #0x0020, &0x0160\n jmp .")));
}

/// "It is recommended to stop the timer before modifying its operation."
/// SLAU144K section 12.2.1.
#[test]
fn changing_the_clock_while_counting_faults() {
    assert!(undefined(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0220, &0x0160
         mov #0x02e0, &0x0160
         jmp ."
    )));
}

/// "If the new period is less than the current count value, the timer
/// rolls to zero. However, one additional count may occur before the
/// counter rolls to zero." SLAU144K section 12.2.3.2.
#[test]
fn a_taccr0_below_tar_in_up_mode_faults() {
    assert!(undefined(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #1000, &0x0172
         mov #0x0210, &0x0160
         mov #100, r4
     wait:
         dec r4
         jnz wait
         mov #10, &0x0172
         jmp ."
    )));
}

/// "If byte instructions are used, only even addresses are permissible,
/// and the high byte of the result is always 0", which leaves a byte write
/// unsettled. SLAU144K section 1.4.3.
#[test]
fn a_byte_read_gives_the_lower_byte_and_a_byte_write_faults() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x1234, &0x0174
         mov.b &0x0174, r4
         jmp ."
    ));
    assert_eq!(r(&mcu, 4), 0x34);
    assert!(undefined(msp430_asm!("mov #0x5a80, &0x0120\n mov.b #1, &0x0160\n jmp .")));
}

/// "When the timer clock is asynchronous to the CPU clock, any read from
/// TAR should occur while the timer is not operating or the results may be
/// unpredictable." ACLK from the VLO is. SLAU144K section 12.2.1.
#[test]
fn reading_tar_while_counting_aclk_is_a_finding() {
    let ComponentFault::Finding { kind, .. } = fault(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x20, &0x0053
         mov #0x0120, &0x0160
         mov &0x0170, r4
         jmp ."
    )) else {
        panic!("no finding")
    };
    assert_eq!(kind, FindingKind::UndefinedRegister);
}

// ---- reset ----

/// The registers are "00h with POR", so a PUC keeps them. SLAU144K table
/// 12-3. A write to WDTCTL without its password causes a PUC.
#[test]
fn a_puc_keeps_the_registers() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov &0x0174, r4
         cmp #0x1234, r4
         jeq done
         mov #0x1234, &0x0174
         mov #0, &0x0120
     done:
         jmp ."
    ));
    assert_eq!(r(&mcu, 4), 0x1234);
}

/// A timer that counts through a PUC is not modelled.
#[test]
fn counting_through_a_puc_faults() {
    assert!(unmodelled(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x0220, &0x0160
         mov #0, &0x0120
         jmp ."
    )));
}

/// P1SEL.2 with P1DIR.2 clear gives P1.2 to Timer0_A3's CCI1A, which the
/// port names in what the peripherals share. SLAS735J table 16.
#[test]
fn a_pin_given_to_a_capture_input_is_named() {
    let mcu = run(msp430_asm!("mov #0x5a80, &0x0120\n bis.b #0x04, &0x0026\n jmp ."));
    let inputs = &mcu.chip.shared::<Shared>().inputs;
    assert_eq!(inputs.iter().collect::<Vec<_>>(), ["TA0.CCI1A"]);
}

/// A driver on the chip's pin `name`, as something on the board.
fn bench(mcu: &mut Standalone, name: &str) -> DriverId {
    let net = mcu.pin(name).unwrap();
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    mcu.nets_mut().add_driver(net, bench, Electrical::PLACEHOLDER)
}

// ---- errata ----

/// Whether `elf` stops with a fault of the timer that SLAZ440K `advisory`
/// gives.
fn erratum(elf: &[u8], advisory: &str) -> bool {
    matches!(timer_fault(elf), PeripheralFault::Undefined { what } if what.contains(advisory))
}

/// "The first increment of TAR after any timer clear event (POR/TACLR)
/// happens immediately following the first positive edge of the selected
/// clock source [...] independent of the clock input divider settings".
/// With IDx = 11, TAR reads 1 a few cycles after the timer starts, and
/// counts every 8 cycles after. SLAZ440K TA16.
#[test]
fn the_first_count_after_a_clear_comes_at_the_first_edge_whatever_idx() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov #0x02e0, &0x0160
         mov &0x0170, r4
         mov #0, &0x0160
         mov #0x02e4, &0x0160
         mov &0x0170, r5
         mov #0, &0x0160
         mov #0x02e0, &0x0160
         mov &0x0170, r6
         mov #0, &0x0160
         jmp ."
    ));
    assert_eq!((r(&mcu, 4), r(&mcu, 5)), (1, 1));
    assert_eq!(r(&mcu, 6), 1, "the divider carries on without a clear");
}

/// "if the Timer A is stopped at TAR = TACCR0, then cleared (TAR=0) by
/// setting the TACLR bit, and finally restarted in Up Mode, the next rising
/// edge of the TACLK will erroneously set the TAIFG flag." SLAZ440K TA21.
#[test]
fn taclr_at_taccr0_sets_taifg_at_the_first_count_in_up_mode() {
    let taifg = |tar: u16| {
        let elf = match tar {
            100 => msp430_asm!(
                "mov #0x5a80, &0x0120
                 mov #100, &0x0172
                 mov #100, &0x0170
                 mov #0x0214, &0x0160
                 nop
                 nop
                 mov &0x0160, r5
                 mov #0, &0x0160
                 jmp ."
            ),
            _ => msp430_asm!(
                "mov #0x5a80, &0x0120
                 mov #100, &0x0172
                 mov #99, &0x0170
                 mov #0x0214, &0x0160
                 nop
                 nop
                 mov &0x0160, r5
                 mov #0, &0x0160
                 jmp ."
            ),
        };
        r(&run(elf), 5) & 1
    };
    assert_eq!(taifg(100), 1);
    assert_eq!(taifg(99), 0);
}

/// "the CCRx register is incremented by one with the occurring compare
/// interrupt (if TAR = CCRx) [...] the next compare interrupt should happen
/// at once with the next Timer_A counter increment [...] This interrupt
/// gets lost." Timer0_A3 counts ACLK from the VLO, which is slow next to
/// MCLK. SLAZ440K TA12.
#[test]
fn a_write_of_tar_plus_1_to_taccrx_at_its_compare_is_undefined() {
    assert!(erratum(
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b #0x20, &0x0053
             mov #3, &0x0174
             mov #0x0120, &0x0160
         wait:
             bit #1, &0x0164
             jz wait
             add #1, &0x0174
             jmp ."
        ),
        "TA12"
    ));
}

/// "Unwanted modification of the Timer_A/Timer_B registers TACTL/TBCTL and
/// TAIV/TBIV can occur when a PUC is generated by the Watchdog Timer(WDT)
/// in Watchdog mode", until firmware initialises "TACTL/TBCTL register
/// after the reset occurs using a MOV instruction (BIS/BIC may not fully
/// initialize the register)". The watchdog resets the chip after 64 cycles,
/// and WDTIFG tells the second start. SLAZ440K TAB22.
#[test]
fn tactl_and_taiv_are_undefined_after_a_watchdog_puc_until_a_mov_to_tactl() {
    assert!(erratum(
        msp430_asm!(
            "bit.b #1, &0x0002
             jnz second
             mov #0x5a0b, &0x0120
         first:
             jmp first
         second:
             mov #0x5a80, &0x0120
             bis #0x0200, &0x0160
             jmp ."
        ),
        "TAB22"
    ));
    assert!(erratum(
        msp430_asm!(
            "bit.b #1, &0x0002
             jnz second
             mov #0x5a0b, &0x0120
         first:
             jmp first
         second:
             mov #0x5a80, &0x0120
             mov &0x012e, r5
             jmp ."
        ),
        "TAB22"
    ));
    let mcu = run(msp430_asm!(
        "bit.b #1, &0x0002
         jnz second
         mov #0x5a0b, &0x0120
     first:
         jmp first
     second:
         mov #0x5a80, &0x0120
         mov #0x0200, &0x0160
         mov &0x0160, r5
         mov &0x012e, r6
         jmp ."
    ));
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x0200, 0));
}
