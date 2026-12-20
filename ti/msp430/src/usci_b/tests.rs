//! USCI_B0 of the MSP430G2553 in SPI mode, at its pins. SLAU144K chapter 16.
//!
//! USCI_B0's registers are UCB0CTL0 to UCB0TXBUF at 68h to 6Fh, SLAS735J
//! table 15. Its enables are in IE2 at 1h and its flags in IFG2 at 3h,
//! UCB0RXIFG 4h and UCB0TXIFG 8h. P1SEL and P1SEL2 give P1.4 to UCB0STE,
//! P1.5 to UCB0CLK, P1.6 to UCB0SOMI and P1.7 to UCB0SIMO, table 16. The
//! programs stop the watchdog first, and clock USCI from SMCLK, which runs at
//! 1 MHz, as MCLK does.

use microsim_asm::msp430_asm;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_parts::logic::hc595::{self, Pins, Timing};

use crate::chip::Standalone;
use crate::chip::tests::{chip, fault, r, run};
use crate::usci_a::tests::{bench, finding, read, run_to, spans, transitions};

const UCB0STAT: u32 = 0x006D;

/// USCI_B0's fault that `elf` stops with.
fn usci_fault(elf: &[u8]) -> PeripheralFault {
    let ComponentFault::Peripheral { peripheral, fault } = fault(elf) else {
        panic!("not a peripheral's")
    };
    assert_eq!(peripheral, "USCI_B0", "{fault:?}");
    fault
}

/// The level of the chip's pin `name` at `time`.
fn level_at(mcu: &Standalone, name: &str, time: Time) -> Level {
    mcu.nets().level_at(mcu.pin(name).unwrap(), time)
}

// ---- master ----

/// A 74HC595 on USCI_B0: UCB0SIMO to SER, UCB0CLK to SRCLK and UCB0SOMI
/// from QH′, with P2.0 to RCLK and P2.1 to SRCLR, and OE held low. Also the
/// nets of QA to QH.
fn with_hc595(mcu: &mut Standalone) -> [NetId; 8] {
    let pin = |name| mcu.pin(name).unwrap();
    let (ser, srclk, qh_serial) = (pin("P1.7"), pin("P1.5"), pin("P1.6"));
    let (rclk, srclr) = (pin("P2.0"), pin("P2.1"));
    let oe = mcu.sim.add_net("OE");
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let driver = mcu.nets_mut().add_driver(oe, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    let q = ["QA", "QB", "QC", "QD", "QE", "QF", "QG", "QH"].map(|name| mcu.sim.add_net(name));
    let pins = Pins { ser, srclk, srclr, rclk, oe, q, qh_serial };
    let u2 = mcu.sim.add_component("U2", Some("74HC595"));
    mcu.sim.set_rails(u2, mcu.rails);
    hc595::add(&mut mcu.sim.build(u2), pins, Timing::TYPICAL_4V5);
    q
}

/// "Tests talk SPI to a 74HC595": the master shifts a byte out MSB first
/// and latches it with RCLK, and receives the byte that was in the
/// 74HC595, from QH′. With UCCKPH set and UCCKPL clear, data "is captured
/// on the first UCLK edge and changed on the following edge", the rising
/// and the falling one, and the 74HC595 shifts at rising edges of SRCLK.
/// SLAU144K sections 16.3.3 and 16.4.1, SCLS041J table 8-1.
#[test]
fn the_master_shifts_bytes_through_a_74hc595() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         clr.b &0x0029
         mov.b #0x03, &0x002a
         bis.b #0x02, &0x0029
         bis.b #0xe0, &0x0026
         bis.b #0xe0, &0x0041
         mov.b #0x81, &0x0069
         mov.b #0xa9, &0x0068
         mov.b #2, &0x006a
         bic.b #0x01, &0x0069
         mov.b #0xa5, r4
         call #send
         mov.b r4, r5
         mov.b #0x3c, r4
         call #send
         mov.b r4, r6
         jmp .
     send:
         bit.b #0x08, &0x0003
         jz send
         mov.b r4, &0x006f
     wait:
         bit.b #0x04, &0x0003
         jz wait
         mov.b &0x006e, r4
         bis.b #0x01, &0x0029
         bic.b #0x01, &0x0029
         ret"
    ));
    let q = with_hc595(&mut mcu);
    run_to(&mut mcu, Time::from_ms(1));
    let shown = q
        .iter()
        .enumerate()
        .fold(0, |byte, (bit, &net)| byte | u16::from(mcu.nets().level(net) == Level::High) << bit);
    assert_eq!(shown, 0x3C, "the second byte latched");
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x00, 0xA5), "what the 74HC595 held");
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// The clock of a master with UCCKPL set rests high and makes a cycle of
/// UCBRx BRCLKs for each of the eight bits: "fBitClock = fBRCLK / UCBRx".
/// SLAU144K sections 16.3.6 and 16.3.6.1.
#[test]
fn the_master_clock_makes_a_cycle_of_ucbr_brclks_for_each_bit() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xa0, &0x0026
         bis.b #0xa0, &0x0041
         mov.b #0x81, &0x0069
         mov.b #0x69, &0x0068
         mov.b #4, &0x006a
         bic.b #0x01, &0x0069
         mov.b #0x55, &0x006f
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(1));
    let clk = transitions(&mcu, "P1.5");
    assert_eq!(spans(&clk), [2; 15]);
    assert_eq!(level_at(&mcu, "P1.5", clk[0]), Level::Low, "from high");
    assert_eq!(mcu.nets().level(mcu.pin("P1.5").unwrap()), Level::High, "resting high");
}

/// With UCCKPH clear, data "is changed on the first UCLK edge and captured
/// on the following edge", so the bits of 55h after the first change at
/// the first edges of the cycles from the second on. SLAU144K section
/// 16.4.1, figure 16-4.
#[test]
fn with_ucckph_clear_the_master_changes_simo_at_the_first_edge_of_a_cycle() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xa0, &0x0026
         bis.b #0xa0, &0x0041
         mov.b #0x81, &0x0069
         mov.b #0x29, &0x0068
         mov.b #4, &0x006a
         bic.b #0x01, &0x0069
         mov.b #0x55, &0x006f
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(1));
    let clk = transitions(&mcu, "P1.5");
    let first: Vec<Time> = clk.iter().step_by(2).skip(1).copied().collect();
    assert_eq!(transitions(&mcu, "P1.7"), first);
    assert_eq!(level_at(&mcu, "P1.7", clk[0]), Level::Low, "the MSB");
}

/// With UCCKPH set, data "is captured on the first UCLK edge and changed on
/// the following edge", so the MSB of 55h goes out before the first edge
/// and the others at the second edges of the cycles. SLAU144K section
/// 16.4.1, figure 16-4.
#[test]
fn with_ucckph_set_the_master_changes_simo_at_the_second_edge_of_a_cycle() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xa0, &0x0026
         bis.b #0xa0, &0x0041
         mov.b #0x81, &0x0069
         mov.b #0xa9, &0x0068
         mov.b #4, &0x006a
         bic.b #0x01, &0x0069
         mov.b #0x55, &0x006f
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(1));
    let clk = transitions(&mcu, "P1.5");
    let second: Vec<Time> = clk.iter().skip(1).step_by(2).take(7).copied().collect();
    assert_eq!(transitions(&mcu, "P1.7"), second);
    let before = clk[0] - Time::from_ns(1);
    assert_eq!(level_at(&mcu, "P1.7", before), Level::Low, "the MSB");
}

/// With UCLISTEN set, "the transmitter output is internally fed back to the
/// receiver". SLAU144K section 16.4.5.
#[test]
fn uclisten_feeds_the_transmitter_back_to_the_receiver() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x81, &0x0069
         mov.b #0x29, &0x0068
         mov.b #2, &0x006a
         mov.b #0x80, &0x006d
         bic.b #0x01, &0x0069
         mov.b #0xa5, &0x006f
     wait:
         bit.b #0x04, &0x0003
         jz wait
         mov.b &0x006e, r5
         mov.b &0x006d, r6
         jmp ."
    ));
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0xA5, 0x80));
}

/// "The overrun error bit, UCOE, is set when the previously received data
/// is not read from UCxRXBUF before new data is moved to UCxRXBUF", and a
/// read of UCxRXBUF clears it. SLAU144K sections 16.3.3 and 16.4.5.
#[test]
fn a_second_character_before_the_first_is_read_sets_ucoe() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x81, &0x0069
         mov.b #0x29, &0x0068
         mov.b #2, &0x006a
         mov.b #0x80, &0x006d
         bic.b #0x01, &0x0069
         mov.b #0x11, &0x006f
     ready:
         bit.b #0x08, &0x0003
         jz ready
         mov.b #0x22, &0x006f
     busy:
         bit.b #0x01, &0x006d
         jnz busy
         mov.b &0x006d, r5
         mov.b &0x006e, r6
         mov.b &0x006d, r7
         jmp ."
    ));
    assert_eq!((r(&mcu, 5), r(&mcu, 6), r(&mcu, 7)), (0xA0, 0x22, 0x80));
}

/// "Data written to UCxTXBUF when UCxTXIFG = 0 may result in erroneous data
/// transmission": with one character in the shift register and the next in
/// UCB0TXBUF, a third is written too soon. SLAU144K section 16.3.8.1.
#[test]
fn writing_ucbxtxbuf_before_it_is_ready_is_a_finding() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x81, &0x0069
         mov.b #0x29, &0x0068
         mov.b #16, &0x006a
         bic.b #0x01, &0x0069
         mov.b #0x11, &0x006f
         mov.b #0x22, &0x006f
         mov.b #0x33, &0x006f
         jmp ."
    ));
    assert_eq!(finding(&mut mcu, Time::from_ms(1)), FindingKind::Busy);
}

/// A master receives what is on UCB0SOMI, so a character whose samples
/// found the pin floating is not what was sent: reading it is a finding.
#[test]
fn reading_a_character_sampled_from_a_floating_somi_is_a_finding() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xe0, &0x0026
         bis.b #0xe0, &0x0041
         mov.b #0x81, &0x0069
         mov.b #0x29, &0x0068
         mov.b #2, &0x006a
         bic.b #0x01, &0x0069
         mov.b #0xa5, &0x006f
     wait:
         bit.b #0x04, &0x0003
         jz wait
         mov.b &0x006e, r5
         jmp ."
    ));
    assert_eq!(finding(&mut mcu, Time::from_ms(1)), FindingKind::FloatingInput);
}

/// In 4-pin master mode with UCMODEx = 1, UCB0STE low makes the master
/// active, and high inactive: then "UCxSIMO and UCxCLK are set to inputs
/// and no longer drive the bus", UCFE is set and "the shift operation is
/// aborted". SLAU144K section 16.3.3.1, table 16-1.
#[test]
fn ste_turning_master_inactive_sets_ucfe_and_lets_go_of_the_bus() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xf0, &0x0026
         bis.b #0xf0, &0x0041
         mov.b #0x81, &0x0069
         mov.b #0xab, &0x0068
         mov.b #0, &0x006a
         mov.b #1, &0x006b
         bic.b #0x01, &0x0069
         mov.b #0xff, &0x006f
         jmp ."
    ));
    let ste = bench(&mut mcu, "P1.4");
    mcu.drive(ste, Drive::Low);
    mcu.schedule_drive(ste, Drive::High, Time::from_ms(1));
    run_to(&mut mcu, Time::from_us(900));
    assert_eq!(read(&mut mcu, UCB0STAT), 0x01, "busy");
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(read(&mut mcu, UCB0STAT), 0x40, "UCFE, and no longer busy");
    for pin in ["P1.5", "P1.7"] {
        assert_eq!(mcu.nets().level(mcu.pin(pin).unwrap()), Level::Floating, "{pin}");
    }
}

// ---- slave ----

/// A slave shifts with the clock that the master gives it on UCB0CLK: with
/// UCCKPH set, it samples UCB0SIMO at the rising edges and changes UCB0SOMI
/// at the falling ones, from the character it had in its shift register
/// before the clock started. SLAU144K section 16.3.4, figure 16-4.
#[test]
fn a_slave_shifts_with_the_masters_clock() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xe0, &0x0026
         bis.b #0xe0, &0x0041
         mov.b #0x01, &0x0069
         mov.b #0xa1, &0x0068
         bic.b #0x01, &0x0069
         mov.b #0x3c, &0x006f
     wait:
         bit.b #0x04, &0x0003
         jz wait
         mov.b &0x006e, r5
         jmp ."
    ));
    let (clk, simo) = (bench(&mut mcu, "P1.5"), bench(&mut mcu, "P1.7"));
    mcu.drive(clk, Drive::Low);
    let start = Time::from_ms(1);
    let at = |i: u64, us: u64| start + Time::from_us(10 * i + us);
    let mut rising = Vec::new();
    for i in 0..8 {
        let bit = 0xA5u8 >> (7 - i) & 1 != 0;
        mcu.schedule_drive(simo, if bit { Drive::High } else { Drive::Low }, at(i, 0));
        mcu.schedule_drive(clk, Drive::High, at(i, 5));
        mcu.schedule_drive(clk, Drive::Low, at(i, 10));
        rising.push(at(i, 5));
    }
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(r(&mcu, 5), 0xA5);
    let sent = rising
        .iter()
        .fold(0, |byte, &time| byte << 1 | u8::from(level_at(&mcu, "P1.6", time) == Level::High));
    assert_eq!(sent, 0x3C);
}

// ---- faults ----

/// A master divides BRCLK by UCBRx, so 0 has no meaning. SLAU144K section
/// 16.3.6.
#[test]
fn a_master_with_a_ucbr_of_0_faults() {
    let fault = usci_fault(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x81, &0x0069
         mov.b #0x29, &0x0068
         bic.b #0x01, &0x0069
         jmp ."
    ));
    assert!(matches!(fault, PeripheralFault::Undefined { .. }), "{fault:?}");
}

/// The pins change only at edges of MCLK, so a master clock whose half
/// period is shorter than MCLK's, SMCLK / 1 here, is not modelled.
#[test]
fn a_master_clock_faster_than_half_of_mclk_faults() {
    let fault = usci_fault(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x81, &0x0069
         mov.b #0x29, &0x0068
         mov.b #1, &0x006a
         bic.b #0x01, &0x0069
         jmp ."
    ));
    assert!(matches!(fault, PeripheralFault::Unmodelled { .. }), "{fault:?}");
}

/// I2C mode, UCMODEx = 3 with UCSYNC set, is not modelled yet, and
/// USCI_B has no asynchronous mode for UCSYNC clear. SLAU144K section
/// 16.4.1.
#[test]
fn i2c_mode_and_ucsync_clear_fault() {
    let i2c = usci_fault(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x0f, &0x0068
         bic.b #0x01, &0x0069
         jmp ."
    ));
    assert!(matches!(i2c, PeripheralFault::Unmodelled { .. }), "{i2c:?}");
    let asynchronous = usci_fault(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x00, &0x0068
         bic.b #0x01, &0x0069
         jmp ."
    ));
    assert!(matches!(asynchronous, PeripheralFault::Undefined { .. }), "{asynchronous:?}");
}
