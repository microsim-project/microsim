//! eUSCI_A0 and eUSCI_A1 of the MSP430FR2433 in UART mode, at their pins.
//! SLAU445I chapter 22.
//!
//! eUSCI_A0's registers are UCA0CTLW0 at 0500h, UCA0CTLW1 at 0502h, UCA0BRW
//! at 0506h, UCA0MCTLW at 0508h, UCA0STATW at 050Ah, UCA0RXBUF at 050Ch,
//! UCA0TXBUF at 050Eh, UCA0IE at 051Ah, UCA0IFG at 051Ch and UCA0IV at
//! 051Eh, and eUSCI_A1's start at 0520h, SLASE59F tables 6-40 and 6-41. Their
//! interrupts are vectors 50 and 49, table 6-4. P1SEL0.4 and P1SEL0.5 give
//! P1.4 and P1.5 to UCA0TXD and UCA0RXD, and P2SEL0.6 and P2SEL0.5 P2.6 and
//! P2.5 to UCA1TXD and UCA1RXD, tables 6-17 and 6-18.
//!
//! The programs stop the watchdog first, clear LOCKLPM5, and wait for the FLL
//! to lock, which here takes 1 ms, as SMCLK's frequency is not known before.
//! Most clock eUSCI_A0 from SMCLK at its 1048576 Hz after a reset, with
//! UCOS16 = 1, UCBRx = 6, UCBRFx = 13 and UCBRSx = 22h for 9600 Bd, table
//! 22-5.

use microsim_asm::msp430_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Square};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_devices::serial::SerialPort;

use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{config, load, named, of_u1, r};
use crate::usci_a::tests::pulses;

/// A bit at 9600 Bd.
const BIT: Time = Time::from_ps(1_000_000_000_000 / 9600);

/// The chip with `elf` loaded, its FLL locking in 1 ms.
fn chip(elf: &[u8]) -> Standalone {
    load(config().param("tFLL,lock", Time::from_ms(1)).unwrap(), elf)
}

/// `mcu` run to `time`.
fn run_to(mcu: &mut Standalone, time: Time) {
    let stop = mcu.advance_to(time);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// A USB serial adapter at `baud` wired to the chip's pins `rxd` and `txd`.
fn adapter(mcu: &mut Standalone, (rxd, txd): (&str, &str), baud: u64) -> SerialPort {
    let (rxd, txd) = (mcu.pad(rxd).unwrap(), mcu.pad(txd).unwrap());
    let adapter = mcu.sim.component_add("adapter", None);
    mcu.sim.rails_set(adapter, mcu.rails);
    SerialPort::new(&mut mcu.sim.build(adapter), rxd, txd, baud)
}

/// The first `count` bytes that `mcu` sends to `port`, after it sends
/// `bytes`, if any, 2 ms into the run.
fn exchange(mcu: &mut Standalone, mut port: SerialPort, bytes: &[u8], count: usize) -> Vec<u8> {
    let bytes = bytes.to_vec();
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let script = bench.spawn(|_| async move {
        if !bytes.is_empty() {
            cx.delay(Time::from_ms(2)).await;
            port.send(&bytes).await;
        }
        let received = port.bytes_receive(count).await;
        cx.stop();
        received
    });
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested));
    mcu.sim.result_take(&script).unwrap()
}

/// A driver on the chip's pin `name`, as something on the board, which
/// holds it high.
fn bench(mcu: &mut Standalone, name: &str) -> DriverId {
    let net = mcu.pad(name).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::High);
    driver
}

/// The times at which the chip's pin `name` went from high to low or back.
fn transitions(mcu: &Standalone, name: &str) -> Vec<Time> {
    let history = mcu.nets().history(mcu.pad(name).unwrap());
    let changes = history.windows(2).filter(|pair| {
        matches!((pair[0].1, pair[1].1), (Level::High, Level::Low) | (Level::Low, Level::High))
    });
    changes.map(|pair| pair[1].0).collect()
}

/// eUSCI_A0's fault that `elf` stops with within 10 ms.
fn usci_fault(elf: &[u8]) -> PeripheralFault {
    let fault = of_u1(chip(elf).advance_to(Time::from_ms(10)).unwrap_err());
    let ComponentFault::Peripheral { peripheral, fault } = fault else {
        panic!("not a peripheral's: {fault:?}")
    };
    assert_eq!(peripheral, "eUSCI_A0", "{fault:?}");
    fault
}

fn unmodelled(elf: &[u8]) -> bool {
    matches!(usci_fault(elf), PeripheralFault::Unmodelled { .. })
}

fn undefined(elf: &[u8]) -> bool {
    matches!(usci_fault(elf), PeripheralFault::Undefined { .. })
}

/// The finding that `mcu` stops with by `time`.
fn finding(mcu: &mut Standalone, time: Time) -> FindingKind {
    let Err(fault) = mcu.advance_to(time) else { panic!("no finding") };
    let ComponentFault::Finding { kind, .. } = of_u1(fault) else { panic!("not a finding") };
    kind
}

// ---- transmitter ----

/// "Firmware prints over eUSCI_A0 at 115200 baud from 16 MHz": the FLL
/// locked to 16 MHz as TI's examples do it, SLAU445I section 3.2.11.1, and
/// UCOS16 = 1, UCBRx = 8, UCBRFx = 10 and UCBRSx = F7h, table 22-5. The
/// program polls UCTXIFG, which "is set by the transmitter to indicate that
/// UCAxTXBUF is ready to accept another character", section 22.3.15.1.
#[test]
fn firmware_prints_at_115200_baud_from_16_mhz() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0xa510, &0x01a0
         bis #0x40, sr
         mov #0x10, &0x0186
         mov #0, &0x0180
         mov #0x003b, &0x0182
         mov #487, &0x0184
         nop
         nop
         nop
         bic #0x40, sr
     lock:
         bit #0x0300, &0x018e
         jnz lock
         bis.b #0x30, &0x020a
         bic #1, &0x0130
         mov #0x0081, &0x0500
         mov #8, &0x0506
         mov #0xf7a1, &0x0508
         bic #1, &0x0500
         mov #message, r4
     next:
         mov.b @r4+, r5
         tst.b r5
         jz done
     wait:
         bit #0x02, &0x051c
         jz wait
         mov r5, &0x050e
         jmp next
     done:
         jmp .
     message:
         .asciz \"Hello, world!\\n\""
    ));
    let port = adapter(&mut mcu, ("P1.5", "P1.4"), 115_200);
    assert_eq!(exchange(&mut mcu, port, b"", 14), b"Hello, world!\n");
}

/// eUSCI_A1 prints too, on P2.6, at 9600 Bd.
#[test]
fn eusci_a1_prints_at_9600_baud() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x60, &0x020b
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0520
         mov #6, &0x0526
         mov #0x22d1, &0x0528
         bic #1, &0x0520
         mov #message, r4
     next:
         mov.b @r4+, r5
         tst.b r5
         jz done
     wait:
         bit #0x02, &0x053c
         jz wait
         mov r5, &0x052e
         jmp next
     done:
         jmp .
     message:
         .asciz \"A1\""
    ));
    let port = adapter(&mut mcu, ("P2.5", "P2.6"), 9600);
    assert_eq!(exchange(&mut mcu, port, b"", 2), b"A1");
}

/// In oversampling mode a bit lasts 16 × UCBRx BRCLKs, with one more for
/// each 1 in UCBRFx's row of table 22-3 and one more where UCBRSx's bit for
/// it is 1, MSB first from the start bit. 55h at UCBRx = 8, UCBRFx = 10 and
/// UCBRSx = F7h from SMCLK at 1048576 Hz: 138 BRCLKs and 1 for bits 0 to 3
/// and 5 to 7. SLAU445I sections 22.3.9 and 22.3.11.2, tables 22-2 and 22-3.
#[test]
fn ucbrsx_lengthens_a_bit_by_a_brclk_in_oversampling_mode() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x30, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #8, &0x0506
         mov #0xf7a1, &0x0508
         bic #1, &0x0500
         mov #0x55, &0x050e
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(3));
    let times = transitions(&mcu, "P1.4");
    assert_eq!(times.len(), 10, "{times:?}");
    let brclks: Vec<u64> = times
        .windows(2)
        .map(|pair| ((pair[1] - pair[0]).as_ps() as f64 * 1048576e-12).round() as u64)
        .collect();
    assert_eq!(brclks, [139, 139, 139, 139, 138, 139, 139, 139, 139]);
}

/// In low-frequency mode a bit lasts UCBRx BRCLKs, and one more where
/// UCBRSx's bit for it is 1: 55h at UCBRx = 100 and UCBRSx = 35h, whose bits
/// are 0, 0, 1, 1, 0, 1, 0, 1 from the start bit, "wraps around after 8
/// bits", so the stop bit's is 0 again. SLAU445I section 22.3.9.1 and table
/// 22-2.
#[test]
fn ucbrsx_lengthens_a_bit_by_a_brclk_in_low_frequency_mode() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x30, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #100, &0x0506
         mov #0x3500, &0x0508
         bic #1, &0x0500
         mov #0x55, &0x050e
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(3));
    let times = transitions(&mcu, "P1.4");
    assert_eq!(times.len(), 10, "{times:?}");
    let brclks: Vec<u64> = times
        .windows(2)
        .map(|pair| ((pair[1] - pair[0]).as_ps() as f64 * 1048576e-12).round() as u64)
        .collect();
    assert_eq!(brclks, [100, 100, 101, 101, 100, 101, 100, 101, 100]);
}

/// "UCTXCPTIFG flag is triggered at the last stop bit of every UART byte
/// transmission, independently of an empty buffer", SLAZ664S USCI42: the
/// flag cleared after the first of two characters is set again before the
/// second's start bit, as the second moves to the shift register and sets
/// UCTXIFG. R4 has UCA0IFG after the second is written, and R5 once the
/// first has gone.
#[test]
fn uctxcptifg_is_set_after_each_character() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x30, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #6, &0x0506
         mov #0x22d1, &0x0508
         bic #1, &0x0500
         mov #0x41, &0x050e
     loaded:
         bit #0x02, &0x051c
         jz loaded
         mov #0x42, &0x050e
         bic #0x08, &0x051c
         mov &0x051c, r4
     sent:
         bit #0x08, &0x051c
         jz sent
         mov &0x051c, r5
         jmp ."
    ));
    let port = adapter(&mut mcu, ("P1.5", "P1.4"), 9600);
    assert_eq!(exchange(&mut mcu, port, b"", 2), b"AB");
    assert_eq!(r(&mcu, 4), 0x00);
    assert_eq!(r(&mcu, 5), 0x0A);
}

/// A write to UCAxTXBUF in reset is undefined, as is a break of a character
/// other than 0, which "must be written". SLAU445I table 22-8.
#[test]
fn a_write_to_txbuf_in_reset_faults() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x41, &0x050e
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #6, &0x0506
         mov #0x22d1, &0x0508
         bic #1, &0x0500
         bis #0x02, &0x0500
         mov #0x41, &0x050e
         jmp ."
    )));
}

// ---- receiver ----

/// Firmware that echoes what it receives, polling UCRXIFG, which "is set
/// each time a character is received and loaded into UCAxRXBUF", and is
/// "automatically reset when UCAxRXBUF is read". SLAU445I section 22.3.15.2.
#[test]
fn firmware_echoes_what_it_receives() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x30, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #6, &0x0506
         mov #0x22d1, &0x0508
         bic #1, &0x0500
     next:
         bit #0x01, &0x051c
         jz next
         mov &0x050c, r5
         mov r5, &0x050e
         jmp next"
    ));
    let port = adapter(&mut mcu, ("P1.5", "P1.4"), 9600);
    assert_eq!(exchange(&mut mcu, port, b"echo", 4), b"echo");
}

/// UCRXIFG with UCRXIE requests eUSCI_A0's interrupt, vector 50, whose
/// handler reads UCA0IV: 02h for UCRXIFG, which the read clears, SLAU445I
/// section 22.3.15.4. It echoes the character from the handler.
#[test]
fn ucrxifg_requests_the_interrupt() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         bis.b #0x30, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #6, &0x0506
         mov #0x22d1, &0x0508
         bic #1, &0x0500
         mov #0x01, &0x051a
         eint
         jmp .
     isr:
         mov &0x051e, r6
         mov &0x050c, r5
         mov r5, &0x050e
         reti
         .section .vectors, \"a\"
         .space 2 * 50
         .word isr"
    ));
    let port = adapter(&mut mcu, ("P1.5", "P1.4"), 9600);
    assert_eq!(exchange(&mut mcu, port, b"Z", 1), b"Z");
    assert_eq!(r(&mcu, 6), 0x02);
}

/// "When the eUSCI_A clock source is inactive because the device is in a
/// low-power mode, the eUSCI_A module automatically activates it when
/// needed", which CSCTL8's SMCLKREQEN, set after a reset, grants: the
/// program echoes from LPM3. SLAU445I sections 3.2.12 and 22.3.14.
#[test]
fn the_uart_receives_in_lpm3() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         bis.b #0x30, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #6, &0x0506
         mov #0x22d1, &0x0508
         bic #1, &0x0500
         mov #0x01, &0x051a
         bis #0xd8, sr
         jmp .
     isr:
         mov &0x050c, r5
         mov r5, &0x050e
         reti
         .section .vectors, \"a\"
         .space 2 * 50
         .word isr"
    ));
    let port = adapter(&mut mcu, ("P1.5", "P1.4"), 9600);
    assert_eq!(exchange(&mut mcu, port, b"lp", 2), b"lp");
}

/// With SMCLKREQEN clear, LPM3 stops SMCLK, SLAU445I section 3.2.12, which
/// the UART needs while it sends: what it does then has no model.
#[test]
fn lpm3_without_smclkreqen_while_the_uart_is_busy_faults() {
    assert!(unmodelled(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0003, &0x0190
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #6, &0x0506
         mov #0x22d1, &0x0508
         bic #1, &0x0500
         mov #0x41, &0x050e
         bis #0xd0, sr
         jmp ."
    )));
}

/// A change of SMCLK between characters retimes the next: DIVS = /1 in
/// CSCTL5 after /2, SLAU445I table 3-9, once UCBUSY reads 0, section 22.4.5,
/// halves the bits of the second 55h, at UCBRx = 10 in low-frequency mode,
/// section 22.3.9.1.
#[test]
fn a_change_of_smclk_between_characters_retimes_the_next() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x30, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0010, &0x018a
         mov #0x0081, &0x0500
         mov #10, &0x0506
         clr &0x0508
         bic #1, &0x0500
         mov #0x55, &0x050e
     busy:
         bit #1, &0x050a
         jnz busy
         clr &0x018a
         mov #0x55, &0x050e
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(3));
    let times = transitions(&mcu, "P1.4");
    assert_eq!(times.len(), 20, "{times:?}");
    let brclks = |pairs: &[Time]| -> Vec<u64> {
        let periods = pairs.windows(2).map(|pair| (pair[1] - pair[0]).as_ps() as f64);
        periods.map(|ps| (ps * 1048576e-12).round() as u64).collect()
    };
    assert_eq!(brclks(&times[..10]), [20; 9]);
    assert_eq!(brclks(&times[10..]), [10; 9]);
}

/// SLAU445I does not say what a character does when SMCLK changes during
/// it: DIVS = /2 in CSCTL5 while a character is sent faults.
#[test]
fn a_change_of_smclk_during_a_character_faults() {
    assert!(unmodelled(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #10, &0x0506
         clr &0x0508
         bic #1, &0x0500
         mov #0x55, &0x050e
     busy:
         bit #1, &0x050a
         jz busy
         mov #0x0010, &0x018a
         jmp ."
    )));
}

/// SMCLKOFF stops SMCLK while SMCLKREQEN is clear, SLAU445I section 3.2.12,
/// which SLAU445I does not say a character survives: setting it in CSCTL5
/// while a character is sent faults.
#[test]
fn smclkoff_without_smclkreqen_during_a_character_faults() {
    assert!(unmodelled(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0003, &0x0190
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #10, &0x0506
         clr &0x0508
         bic #1, &0x0500
         mov #0x55, &0x050e
     busy:
         bit #1, &0x050a
         jz busy
         mov #0x0100, &0x018a
         jmp ."
    )));
}

/// UCSTTIFG "is set after a Start bit was received", before the character
/// is complete: R4 has UCA0IFG at the first poll that finds it set.
/// SLAU445I table 22-18.
#[test]
fn ucsttifg_is_set_by_a_start_bit() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x30, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #6, &0x0506
         mov #0x22d1, &0x0508
         bic #1, &0x0500
         bic #0x02, &0x051c
     start:
         bit #0x04, &0x051c
         jz start
         mov &0x051c, r4
         jmp ."
    ));
    let rxd = bench(&mut mcu, "P1.5");
    let at = Time::from_ms(2);
    mcu.driver_schedule(rxd, Drive::Low, at);
    mcu.driver_schedule(rxd, Drive::High, at + Time::from_ps(BIT.as_ps() * 9));
    run_to(&mut mcu, at + BIT);
    assert_eq!(r(&mcu, 4), 0x04);
}

/// "Any glitch on UCAxRXD shorter than the deglitch time tt is ignored", and
/// SLASE59F table 5-15 gives tt as typical only, 110 ns with UCGLITx = 3
/// after a reset: a 100 ns pulse may or may not start a character. SLAU445I
/// section 22.3.7.1.
#[test]
fn a_pulse_shorter_than_the_deglitch_time_is_a_finding() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x30, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #6, &0x0506
         mov #0x22d1, &0x0508
         bic #1, &0x0500
         jmp ."
    ));
    let rxd = bench(&mut mcu, "P1.5");
    let at = Time::from_ms(2);
    mcu.driver_schedule(rxd, Drive::Low, at);
    mcu.driver_schedule(rxd, Drive::High, at + Time::from_ns(100));
    assert_eq!(finding(&mut mcu, Time::from_ms(3)), FindingKind::PulseDuration);
}

// ---- reset and interrupts ----

/// "When set, the UCSWRST bit sets the UCTXIFG bit and resets the UCRXIE,
/// UCTXIE, UCRXIFG" bits. R4 has UCA0IE and R5 UCA0IFG after UCSWRST is set
/// again with all four set. SLAU445I section 22.3.1.
#[test]
fn setting_ucswrst_sets_uctxifg_and_clears_the_receive_flag_and_enables() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #6, &0x0506
         mov #0x22d1, &0x0508
         bic #1, &0x0500
         mov #0x03, &0x051a
         mov #0x01, &0x051c
         bis #1, &0x0500
         mov &0x051a, r4
         mov &0x051c, r5
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!((r(&mcu, 4), r(&mcu, 5)), (0x00, 0x02));
}

/// UCA0IV gives the enabled flag first in priority, and a read clears it:
/// with UCTXIFG and UCTXCPTIFG set and enabled it reads 04h, 08h, then 0.
/// A disabled flag does "not affect the UCAxIV value". SLAU445I section
/// 22.3.15.4 and table 22-19.
#[test]
fn ucaxiv_gives_and_clears_the_flag_first_in_priority() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0e, &0x051c
         mov #0x0a, &0x051a
         mov &0x051e, r4
         mov &0x051e, r5
         mov &0x051e, r6
         mov &0x051c, r7
         jmp ."
    ));
    run_to(&mut mcu, Time::from_us(100));
    let values = [4, 5, 6, 7].map(|n| r(&mcu, n));
    assert_eq!(values, [0x04, 0x08, 0x00, 0x04]);
}

/// "Write access of the UCAxIV register clears all pending Interrupt
/// conditions and flags": the enabled ones. SLAU445I section 22.3.15.4.
#[test]
fn a_write_to_ucaxiv_clears_the_enabled_flags() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0e, &0x051c
         mov #0x0a, &0x051a
         mov #0, &0x051e
         mov &0x051c, r4
         jmp ."
    ));
    run_to(&mut mcu, Time::from_us(100));
    assert_eq!(r(&mcu, 4), 0x04);
}

/// UCAxCTLW0 reads 0001h and UCAxCTLW1 0003h after a reset, and UCA0CTL1, its
/// low byte at 0500h, takes byte writes. SLAU445I table 22-7.
#[test]
fn the_control_words_reset_and_take_bytes() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x0500, r4
         mov &0x0502, r5
         mov.b #0x81, &0x0500
         mov &0x0500, r6
         jmp ."
    ));
    run_to(&mut mcu, Time::from_us(100));
    let values = [4, 5, 6].map(|n| r(&mcu, n));
    assert_eq!(values, [0x0001, 0x0003, 0x0081]);
}

/// Table 22-7 gives UCAxIFG as a word, so a byte access to it is undefined.
#[test]
fn a_byte_access_to_a_word_register_faults() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b &0x051c, r4
         jmp ."
    )));
}

// ---- configuration ----

/// A change of UCBRx while UCSWRST is clear is undefined: "configure or
/// reconfigure the eUSCI_A module when UCSWRST is set". SLAU445I section
/// 22.3.1.
#[test]
fn a_change_of_the_configuration_out_of_reset_faults() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #6, &0x0506
         mov #0x22d1, &0x0508
         bic #1, &0x0500
         mov #7, &0x0506
         jmp ."
    )));
}

/// UCSSELx = 01b selects MODCLK on the MSP430FR2433, SLASE59F table 6-7, at
/// fMODOSC, 4.8 MHz, table 5-9. With UCOS16 = 0 and UCBRx = 500 a bit lasts
/// 500 cycles of it, 104.17 µs: 9600 Bd, without waiting for the FLL, which
/// MODCLK does not come from. SLAU445I section 22.3.10.1.
#[test]
fn the_uart_on_modclk_times_its_bits_from_fmodosc() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x30, &0x020a
         bic #1, &0x0130
         mov #0x0041, &0x0500
         mov #500, &0x0506
         bic #1, &0x0500
         mov #0x55, &0x050e
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    let txd = transitions(&mcu, "P1.4");
    assert_eq!(txd.len(), 10, "{txd:?}");
    let bit = 500.0 / 4.8e6 * 1e12;
    for pair in txd.windows(2) {
        assert!(((pair[1] - pair[0]).as_ps() as f64 - bit).abs() < 1e3, "{txd:?}");
    }
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// A UART on MODCLK goes on through a change of SMCLK: DIVS = /2 in CSCTL5,
/// SLAU445I table 3-9, while it sends leaves its bits at 500 cycles of
/// fMODOSC.
#[test]
fn a_change_of_smclk_leaves_the_uart_on_modclk_alone() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x30, &0x020a
         bic #1, &0x0130
         mov #0x0041, &0x0500
         mov #500, &0x0506
         bic #1, &0x0500
         mov #0x55, &0x050e
         mov #0x0010, &0x018a
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    let txd = transitions(&mcu, "P1.4");
    assert_eq!(txd.len(), 10, "{txd:?}");
    let bit = 500.0 / 4.8e6 * 1e12;
    for pair in txd.windows(2) {
        assert!(((pair[1] - pair[0]).as_ps() as f64 - bit).abs() < 1e3, "{txd:?}");
    }
}

/// fBITCLK, 5 MHz in SLASE59F table 5-14, is BRCLK's divided: MODCLK's at
/// 4.8 MHz with UCBRx = 3, 1.6 MHz, while SMCLK runs at 16 MHz, of which a
/// third would be above it. SLAU445I section 22.3.10.1.
#[test]
fn the_bitclk_of_a_uart_on_modclk_is_modclks() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0xa510, &0x01a0
         bis #0x40, sr
         mov #0x10, &0x0186
         mov #0, &0x0180
         mov #0x003b, &0x0182
         mov #487, &0x0184
         nop
         nop
         nop
         bic #0x40, sr
     lock:
         bit #0x0300, &0x018e
         jnz lock
         bis.b #0x30, &0x020a
         bic #1, &0x0130
         mov #0x0041, &0x0500
         mov #3, &0x0506
         bic #1, &0x0500
         mov #0x55, &0x050e
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(5));
    let txd = transitions(&mcu, "P1.4");
    assert_eq!(txd.len(), 10, "{txd:?}");
    assert!(((txd[1] - txd[0]).as_ps() as f64 - 3.0 / 4.8e6 * 1e12).abs() < 1e3, "{txd:?}");
}

/// Sends 55h from UCLK, UCSSELx = 00b, SLAU445I table 22-8, with UCOS16 = 0
/// and UCBRx = 104, and then sleeps in LPM3 with CSCTL8's SMCLKREQEN clear,
/// which stops SMCLK, SLAU445I section 3.2.12. P1SEL0.6 gives P1.6 to
/// UCA0CLK, SLASE59F tables 6-7 and 6-17.
const SENDS_FROM_UCLK: &[u8] = msp430_asm!(
    cpu = "msp430x",
    base = "0xc400",
    "mov #0x5a80, &0x01cc
     mov #0x0000, &0x0190
     bis.b #0x70, &0x020a
     bic #1, &0x0130
     mov #0x0001, &0x0500
     mov #104, &0x0506
     bic #1, &0x0500
     mov #0x55, &0x050e
     bis #0x00d0, sr
     jmp ."
);

/// The chip with `elf` loaded and a clock of `hz` from 0 s at P1.6, UCA0CLK,
/// from a driver on the board, which it gives too.
fn on_uclk(elf: &[u8], hz: u64) -> (Standalone, DriverId) {
    let mut mcu = chip(elf);
    let driver = bench(&mut mcu, "P1.6");
    mcu.drive(driver, Drive::Clock(Square::new(Frequency::from_hz(hz), Time::ZERO)));
    (mcu, driver)
}

/// A clock of 1 MHz at UCLK gives bits of 104 of its cycles, 104 µs, without
/// waiting for the FLL, which UCLK does not come from. No low-power mode
/// stops it: the UART sends on in LPM3, where SMCLK and MODCLK are off.
#[test]
fn the_uart_on_uclk_times_its_bits_from_the_clock_at_uca0clk() {
    let (mut mcu, _) = on_uclk(SENDS_FROM_UCLK, 1_000_000);
    run_to(&mut mcu, Time::from_ms(2));
    let txd = transitions(&mcu, "P1.4");
    assert_eq!(txd.len(), 10, "{txd:?}");
    assert!(txd.windows(2).all(|pair| pair[1] - pair[0] == Time::from_us(104)), "{txd:?}");
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// SLASE59F table 5-14 gives feUSCI as 16 MHz at most for UCLK: 20 MHz at
/// UCA0CLK is a finding.
#[test]
fn a_clock_at_uclk_above_feusci_is_a_finding() {
    let (mut mcu, _) = on_uclk(SENDS_FROM_UCLK, 20_000_000);
    let fault = of_u1(mcu.advance_to(Time::from_ms(1)).unwrap_err());
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault:?}") };
    assert_eq!((kind, by), (FindingKind::ClockFrequency, "eUSCI_A's UCLK"));
}

/// A change of the clock at UCLK is followed, as the UART counts its rises:
/// from 1 MHz to 2 MHz during the character, whose bits are then 104 rises
/// of the new clock, 52 µs, at its edges.
#[test]
fn a_change_of_the_clock_at_uclk_is_followed() {
    let (mut mcu, driver) = on_uclk(SENDS_FROM_UCLK, 1_000_000);
    let at = Time::from_us(500);
    mcu.driver_schedule(driver, Drive::Clock(Square::new(Frequency::from_hz(2_000_000), at)), at);
    run_to(&mut mcu, Time::from_ms(2));
    let after: Vec<Time> = transitions(&mcu, "P1.4").into_iter().filter(|&t| t > at).collect();
    assert!(after.iter().all(|t| (*t - at).as_ps().is_multiple_of(500_000)), "{after:?}");
    assert!(after.windows(2).all(|pair| pair[1] - pair[0] == Time::from_us(52)), "{after:?}");
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// UCLK is the rises at UCA0CLK, which need not be a clock's: with uneven
/// pulses each bit is 104 of them, 104 µs on average, and TXD changes at
/// their rises, between MCLK's edges, in LPM3 too.
#[test]
fn the_uart_on_uclk_times_its_bits_from_pulses_at_uca0clk() {
    let mut mcu = chip(SENDS_FROM_UCLK);
    let driver = bench(&mut mcu, "P1.6");
    let rises =
        pulses(&mut mcu, driver, (Time::from_ns(1_123), Time::from_ms(2)), Time::from_ns(200));
    run_to(&mut mcu, Time::from_ms(2));
    let txd = transitions(&mcu, "P1.4");
    assert_eq!(txd.len(), 10, "{txd:?}");
    let index = |t: &Time| rises.binary_search(t).expect("at a rise");
    assert!(txd.windows(2).all(|pair| index(&pair[1]) - index(&pair[0]) == 104), "{txd:?}");
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// The receiver takes its samples at the rises and falls of UCLK's pulses,
/// as half a BRCLK apart. SLAU445I sections 22.3.9.1 and 22.3.12.
#[test]
fn the_receiver_on_uclk_samples_at_its_pulses() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x60, &0x020a
         bic #1, &0x0130
         mov #0x0001, &0x0500
         mov #104, &0x0506
         bic #1, &0x0500
     wait:
         bit #0x01, &0x051c
         jz wait
         mov &0x050c, r5
         jmp ."
    ));
    let clock = bench(&mut mcu, "P1.6");
    pulses(&mut mcu, clock, (Time::from_ns(1_123), Time::from_ms(4)), Time::from_ns(700));
    let rxd = bench(&mut mcu, "P1.5");
    let mut bits = vec![false];
    bits.extend((0..8).map(|k| 0xA5 >> k & 1 != 0));
    for (i, &bit) in (0..).zip(&bits) {
        let drive = if bit { Drive::High } else { Drive::Low };
        mcu.driver_schedule(rxd, drive, Time::from_ms(1) + Time::from_ps(BIT.as_ps() * i));
    }
    mcu.driver_schedule(rxd, Drive::High, Time::from_ms(1) + Time::from_ps(BIT.as_ps() * 9));
    run_to(&mut mcu, Time::from_ms(3));
    assert_eq!(r(&mcu, 5), 0xA5);
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// UCLK that stays at a level has no rises: the UART waits for them, busy,
/// with TXD high.
#[test]
fn the_uart_on_a_steady_uclk_waits_for_its_rises() {
    let mut mcu = chip(SENDS_FROM_UCLK);
    bench(&mut mcu, "P1.6");
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(transitions(&mcu, "P1.4"), []);
    assert_eq!(mcu.read(0x050a, Size::Half).unwrap() & 0x01, 0x01, "UCBUSY");
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// A pulse at UCLK shorter than 40 % of a period of feUSCI, 16 MHz, 25 ns, is
/// a finding, as the 50 % ± 10 % duty cycle of SLASE59F table 5-14 allows no
/// less.
#[test]
fn a_pulse_at_uclk_shorter_than_feusci_allows_is_a_finding() {
    let mut mcu = chip(SENDS_FROM_UCLK);
    let driver = bench(&mut mcu, "P1.6");
    pulses(&mut mcu, driver, (Time::from_us(50), Time::from_us(60)), Time::from_ns(20));
    let fault = of_u1(mcu.advance_to(Time::from_us(100)).unwrap_err());
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault:?}") };
    assert_eq!((kind, by), (FindingKind::PulseDuration, "eUSCI_A's UCLK"));
}

/// fBITCLK is 5 MHz at most, SLASE59F table 5-14: pulses of 30 ns each 60 ns,
/// within feUSCI's, give bits of 180 ns with UCBRx = 3, which is a finding.
#[test]
fn a_bit_that_uclks_pulses_make_shorter_than_fbitclk_allows_is_a_finding() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x50, &0x020a
         bic #1, &0x0130
         mov #0x0001, &0x0500
         mov #3, &0x0506
         bic #1, &0x0500
         mov #0x55, &0x050e
         jmp ."
    ));
    let driver = bench(&mut mcu, "P1.6");
    mcu.drive(driver, Drive::Low);
    for k in 0..100 {
        let at = Time::from_us(50) + Time::from_ns(60 * k);
        mcu.driver_schedule(driver, Drive::High, at);
        mcu.driver_schedule(driver, Drive::Low, at + Time::from_ns(30));
    }
    let fault = of_u1(mcu.advance_to(Time::from_us(100)).unwrap_err());
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault:?}") };
    assert_eq!((kind, by), (FindingKind::ClockFrequency, "a UART's BITCLK"));
}

/// UCLK at P1.6 reaches eUSCI_A0 only while P1SEL0.6 gives the pin to it,
/// SLASE59F table 6-17: counting it otherwise has no model.
#[test]
fn counting_uclk_at_a_pin_its_port_keeps_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #1, &0x0130
         mov #0x0001, &0x0500
         mov #104, &0x0506
         bic #1, &0x0500
         jmp ."
    );
    let (mut mcu, _) = on_uclk(elf, 1_000_000);
    let fault = of_u1(mcu.advance_to(Time::from_ms(1)).unwrap_err());
    let what = "eUSCI_A counting UCLK at a pin that its port does not give to eUSCI_A";
    assert_eq!(fault, named("eUSCI_A0", PeripheralFault::Unmodelled { what }));
}

/// fBITCLK is 5 MHz at most, SLASE59F table 5-14, from UCLK too: 16 MHz with
/// UCBRx = 3 gives 5.3 MHz, which faults.
#[test]
fn a_bitclk_from_uclk_above_fbitclk_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x40, &0x020a
         bic #1, &0x0130
         mov #0x0001, &0x0500
         mov #3, &0x0506
         bic #1, &0x0500
         jmp ."
    );
    let (mut mcu, _) = on_uclk(elf, 16_000_000);
    let fault = of_u1(mcu.advance_to(Time::from_ms(1)).unwrap_err());
    let what = "a BITCLK above fBITCLK, 5 MHz in SLASE59F table 5-14";
    assert_eq!(fault, named("eUSCI_A0", PeripheralFault::Undefined { what }));
}

/// SLASE59F table 6-1 has MODCLK off in LPM3, and CSCTL8's MODOSCREQEN,
/// clear after a reset, leaves the "conditional module requests for MODOSC"
/// that would keep it on disabled, SLAU445I table 3-12: a UART on MODCLK that
/// is busy in LPM3 is undefined.
#[test]
fn the_uart_on_modclk_busy_in_lpm3_is_undefined() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x30, &0x020a
         bic #1, &0x0130
         mov #0x0041, &0x0500
         mov #500, &0x0506
         bic #1, &0x0500
         mov #0x55, &0x050e
         bis #0xd0, sr
         jmp ."
    )));
}

/// "The maximum eUSCI_A baud rate is one-third the UART source clock
/// frequency BRCLK" in low-frequency mode, so a UCBRx of 2 is undefined, and
/// so is a BITCLK above SLASE59F table 5-14's 5 MHz: SMCLK at 16 MHz with
/// UCBRx = 3. SLAU445I section 22.3.9.1.
#[test]
fn a_bitclk_out_of_range_faults() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0081, &0x0500
         mov #2, &0x0506
         bic #1, &0x0500
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0xa510, &0x01a0
         bis #0x40, sr
         mov #0x10, &0x0186
         mov #0, &0x0180
         mov #0x003b, &0x0182
         mov #487, &0x0184
         nop
         nop
         nop
         bic #0x40, sr
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0081, &0x0500
         mov #3, &0x0506
         bic #1, &0x0500
         jmp ."
    )));
}

/// SMCLK from the DCO has no known frequency before the FLL locks, see
/// [`crate::fr2xx::cs`], so neither has the time of a character sent on it.
#[test]
fn a_character_before_the_fll_locks_is_a_finding() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0081, &0x0500
         mov #6, &0x0506
         mov #0x22d1, &0x0508
         bic #1, &0x0500
         mov #0x41, &0x050e
         jmp ."
    );
    let mut mcu = load(config(), elf);
    assert_eq!(finding(&mut mcu, Time::from_ms(1)), FindingKind::UnknownFrequency);
}
