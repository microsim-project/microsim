//! USCI_A0 of the MSP430G2553 in UART mode, at its pins. SLAU144K chapter
//! 15.
//!
//! USCI_A0's registers are UCA0ABCTL, UCA0IRTCTL and UCA0IRRCTL at 5Dh to
//! 5Fh, and UCA0CTL0 to UCA0TXBUF at 60h to 67h, SLAS735J table 15. Its
//! enables are in IE2 at 1h and its flags in IFG2 at 3h. P1SEL and P1SEL2
//! give P1.1 and P1.2 to UCA0RXD and UCA0TXD, table 16. The interrupts are
//! vectors 23, receive, and 22, transmit, table 5. The programs stop the
//! watchdog first, and clock USCI from SMCLK, which runs at 1 MHz, where
//! UCBRx = 104 and UCBRSx = 1 give 9600 Bd, table 15-4.

use microsim_asm::msp430_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Square};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_MSP430, elf_parse};

use crate::bcs::Calibrated;
use crate::chip::tests::{chip, config, fault, named, of_u1, r, run, standalone};
use crate::chip::{Config, Standalone};

const UCA0CTL1: u32 = 0x0061;
const UCA0STAT: u32 = 0x0065;
const UCA0RXBUF: u32 = 0x0066;
const IE2: u32 = 0x0001;
const IFG2: u32 = 0x0003;

/// A bit at 9600 Bd.
const BIT: Time = Time::from_ps(1_000_000_000_000 / 9600);

/// The chip built as `config`, with `elf` loaded.
pub(crate) fn built(config: Config, elf: &[u8]) -> Standalone {
    let mut mcu = standalone(config).unwrap();
    mcu.load(&elf_parse(elf, EM_MSP430).unwrap()).unwrap();
    mcu
}

/// A USB serial adapter at `baud` wired to P1.1 and P1.2.
fn adapter(mcu: &mut Standalone, baud: u64) -> SerialPort {
    let (rxd, txd) = (mcu.pad("P1.1").unwrap(), mcu.pad("P1.2").unwrap());
    let adapter = mcu.sim.component_add("adapter", None);
    mcu.sim.rails_set(adapter, mcu.rails);
    SerialPort::new(&mut mcu.sim.build(adapter), rxd, txd, baud)
}

/// The first `count` bytes that `mcu` sends to `port`, after it sends
/// `bytes`, if any, 1 ms into the run.
fn exchange(mcu: &mut Standalone, mut port: SerialPort, bytes: &[u8], count: usize) -> Vec<u8> {
    let bytes = bytes.to_vec();
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let script = bench.spawn(|_| async move {
        if !bytes.is_empty() {
            cx.delay(Time::from_ms(1)).await;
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
pub(crate) fn bench(mcu: &mut Standalone, name: &str) -> DriverId {
    let net = mcu.pad(name).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::High);
    driver
}

/// Send the levels `bits` on `driver` at 9600 Bd from `at`, then hold the
/// line high.
fn send(mcu: &mut Standalone, driver: DriverId, at: Time, bits: &[bool]) {
    for (i, &bit) in (0..).zip(bits) {
        let drive = if bit { Drive::High } else { Drive::Low };
        mcu.driver_schedule(driver, drive, at + Time::from_ps(BIT.as_ps() * i));
    }
    let end = at + Time::from_ps(BIT.as_ps() * bits.len() as u64);
    mcu.driver_schedule(driver, Drive::High, end);
}

/// The bits of a frame of `byte`, eight data bits LSB first, with the
/// parity bit `parity` if any and the stop bit `stop`.
fn frame(byte: u8, parity: Option<bool>, stop: bool) -> Vec<bool> {
    let mut bits = vec![false];
    bits.extend((0..8).map(|k| byte >> k & 1 != 0));
    bits.extend(parity);
    bits.push(stop);
    bits
}

/// `mcu` run to `time`.
pub(crate) fn run_to(mcu: &mut Standalone, time: Time) {
    let stop = mcu.advance_to(time);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// A byte register, as a debugger reads it.
pub(crate) fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Byte).unwrap()
}

/// The times at which the chip's pin `name` went from high to low or back.
pub(crate) fn transitions<C: microsim_core::chip::Core>(
    mcu: &microsim_core::chip::Standalone<C>,
    name: &str,
) -> Vec<Time> {
    let history = mcu.nets().history(mcu.pad(name).unwrap());
    let changes = history.iter().zip(&history[1..]);
    let edge = |(&(_, before), &(time, level)): (&(Time, Level), &(Time, Level))| {
        matches!((before, level), (Level::High, Level::Low) | (Level::Low, Level::High))
            .then_some(time)
    };
    changes.filter_map(edge).collect()
}

/// The spans between successive times, in microseconds.
pub(crate) fn spans(times: &[Time]) -> Vec<u64> {
    times.windows(2).map(|pair| (pair[1] - pair[0]).as_ps() / 1_000_000).collect()
}

/// USCI_A0's fault that `elf` stops with.
fn usci_fault(elf: &[u8]) -> PeripheralFault {
    let ComponentFault::Peripheral { peripheral, fault } = fault(elf) else {
        panic!("not a peripheral's")
    };
    assert_eq!(peripheral, "USCI_A0", "{fault:?}");
    fault
}

fn unmodelled(elf: &[u8]) -> bool {
    matches!(usci_fault(elf), PeripheralFault::Unmodelled { .. })
}

fn undefined(elf: &[u8]) -> bool {
    matches!(usci_fault(elf), PeripheralFault::Undefined { .. })
}

/// The finding that `mcu` stops with by `time`.
pub(crate) fn finding(mcu: &mut Standalone, time: Time) -> FindingKind {
    let Err(fault) = mcu.advance_to(time) else { panic!("no finding") };
    let ComponentFault::Finding { kind, .. } = of_u1(fault) else { panic!("not a finding") };
    kind
}

// ---- transmitter ----

/// "Firmware prints over the UART at 9600 baud from 1 MHz", polling
/// UCA0TXIFG, which "is set by the transmitter to indicate that UCAxTXBUF
/// is ready to accept another character". UCA0TXD is P1.2's with P1SEL.2
/// and P1SEL2.2 set, whatever P1DIR.2, as its direction is "from USCI".
/// SLAU144K sections 15.3.1 and 15.3.15.1, SLAS735J table 16.
#[test]
fn firmware_prints_at_9600_baud_from_1_mhz() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         bis.b #0x06, &0x0026
         bis.b #0x06, &0x0041
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         mov.b #0, &0x0063
         mov.b #0x02, &0x0064
         bic.b #0x01, &0x0061
         mov #message, r4
     next:
         mov.b @r4+, r5
         tst.b r5
         jz done
     wait:
         bit.b #0x02, &0x0003
         jz wait
         mov.b r5, &0x0067
         jmp next
     done:
         jmp .
     message:
         .asciz \"Hello, world!\\n\""
    ));
    let port = adapter(&mut mcu, 9600);
    assert_eq!(exchange(&mut mcu, port, b"", 14), b"Hello, world!\n");
}

/// "Firmware prints over the UART at 115200 baud from 16 MHz", from the DCO
/// calibrated to 16 MHz, with UCBRx = 138 and UCBRSx = 7. SLAU144K table
/// 15-4.
#[test]
fn firmware_prints_at_115200_baud_from_16_mhz() {
    let config = config().calibrated(Calibrated::Mhz16, 0x8F, 0x95, 16_000_000);
    let mut mcu = built(
        config,
        msp430_asm!(
            "mov #0x0400, sp
             mov #0x5a80, &0x0120
             clr.b &0x0056
             mov.b &0x10f9, &0x0057
             mov.b &0x10f8, &0x0056
             bis.b #0x06, &0x0026
             bis.b #0x06, &0x0041
             mov.b #0x81, &0x0061
             mov.b #138, &0x0062
             mov.b #0, &0x0063
             mov.b #0x0e, &0x0064
             bic.b #0x01, &0x0061
             mov #message, r4
         next:
             mov.b @r4+, r5
             tst.b r5
             jz done
         wait:
             bit.b #0x02, &0x0003
             jz wait
             mov.b r5, &0x0067
             jmp next
         done:
             jmp .
         message:
             .asciz \"Hello, world!\\n\""
        ),
    );
    let port = adapter(&mut mcu, 115_200);
    assert_eq!(exchange(&mut mcu, port, b"", 14), b"Hello, world!\n");
}

/// With UCA0TXIE set, UCA0TXIFG requests the transmit interrupt, and
/// writing UCA0TXBUF clears it. SLAU144K section 15.3.15.1.
#[test]
fn the_transmit_interrupt_asks_for_each_character() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         bis.b #0x06, &0x0026
         bis.b #0x06, &0x0041
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         mov.b #0x02, &0x0064
         bic.b #0x01, &0x0061
         mov #message, r4
         bis.b #0x02, &0x0001
         eint
         jmp .
     isr:
         mov.b @r4+, r5
         tst.b r5
         jz done
         mov.b r5, &0x0067
         reti
     done:
         bic.b #0x02, &0x0001
         reti
     message:
         .asciz \"Hi!\"
         .section .vectors, \"a\"
         .space 2 * 22
         .word isr"
    ));
    let port = adapter(&mut mcu, 9600);
    assert_eq!(exchange(&mut mcu, port, b"", 3), b"Hi!");
}

/// In low-frequency mode a bit lasts UCBRx BRCLKs, and one more where
/// UCBRSx's pattern has a 1: with UCBRSx = 1, bit 1, the first data bit,
/// of bits 0 to 8, the start bit and the data bits. 55h makes every bit
/// an edge. SLAU144K section 15.3.11.1, table 15-2.
#[test]
fn ucbrs_makes_the_bits_it_selects_a_brclk_longer() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x04, &0x0026
         bis.b #0x04, &0x0041
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         mov.b #0x02, &0x0064
         bic.b #0x01, &0x0061
         mov.b #0x55, &0x0067
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(spans(&transitions(&mcu, "P1.2")), [104, 105, 104, 104, 104, 104, 104, 104, 104]);
}

/// USCI is clocked by BRCLK, SMCLK at 1 MHz here, whatever MCLK: with
/// MCLK at an eighth of that, a bit of UCBRx = 10 BRCLKs still lasts 10
/// µs, not a whole number of MCLK's 8 µs. SLAU144K sections 15.3.11.1 and
/// 5.2.
#[test]
fn the_transmitter_times_its_bits_from_brclk_whatever_mclk() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x30, &0x0058
         bis.b #0x04, &0x0026
         bis.b #0x04, &0x0041
         mov.b #0x81, &0x0061
         mov.b #10, &0x0062
         bic.b #0x01, &0x0061
         mov.b #0x55, &0x0067
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(spans(&transitions(&mcu, "P1.2")), [10; 9]);
}

/// A switch of SMCLK is "synchronized … to avoid critical race conditions",
/// SLAU144K section 5.2.8, and section 15.3.1 asks for UCSWRST only to
/// configure the module itself. So between characters the module goes on
/// with the new BRCLK: DIVSx = 00b after 11b, /1 after /8, takes the 80 µs
/// bits of UCBRx = 10 to 10 µs for the second 55h, which goes out once
/// UCBUSY has cleared. Section 5.3.3.
#[test]
fn a_change_of_brclk_between_characters_retimes_the_next() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x04, &0x0026
         bis.b #0x04, &0x0041
         mov.b #0x06, &0x0058
         mov.b #0x81, &0x0061
         mov.b #10, &0x0062
         bic.b #0x01, &0x0061
         mov.b #0x55, &0x0067
     wait:
         bit.b #0x01, &0x0065
         jnz wait
         clr.b &0x0058
         mov.b #0x55, &0x0067
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    let spans = spans(&transitions(&mcu, "P1.2"));
    assert_eq!(spans.len(), 19, "{spans:?}");
    assert_eq!((&spans[..9], &spans[10..]), (&[80; 9][..], &[10; 9][..]));
}

/// A change of BRCLK while a character goes out would stretch its bits from
/// the change on, which SLAU144K does not describe: it faults.
#[test]
fn a_change_of_brclk_during_a_character_faults() {
    assert!(unmodelled(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x04, &0x0026
         bis.b #0x04, &0x0041
         mov.b #0x81, &0x0061
         mov.b #10, &0x0062
         bic.b #0x01, &0x0061
         mov.b #0x55, &0x0067
         mov.b #0x02, &0x0058
         jmp ."
    )));
}

/// In oversampling mode a bit lasts 16 BITCLK16 periods of UCBRx BRCLKs,
/// and the UCBRFx of them that table 15-3 selects a BRCLK more: with UCBRx
/// = 6 and UCBRFx = 8, 104 BRCLKs, which table 15-5 gives for 9600 Bd from
/// 1 MHz. SLAU144K section 15.3.11.2.
#[test]
fn oversampling_mode_adds_ucbrf_brclks_to_each_bit() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x04, &0x0026
         bis.b #0x04, &0x0041
         mov.b #0x81, &0x0061
         mov.b #6, &0x0062
         mov.b #0x81, &0x0064
         bic.b #0x01, &0x0061
         mov.b #0x55, &0x0067
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(spans(&transitions(&mcu, "P1.2")), [104; 9]);
}

/// "To transmit a break set the UCTXBRK bit, then write 0h to UCAxTXBUF.
/// [...] This generates a break with all bits low. UCTXBRK is
/// automatically cleared when the start bit is generated." Ten bits with
/// UCBRSx = 1 are 1042 BRCLKs. SLAU144K section 15.3.3.4.
#[test]
fn a_break_holds_txd_low_for_a_frame() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x04, &0x0026
         bis.b #0x04, &0x0041
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         mov.b #0x02, &0x0064
         bic.b #0x01, &0x0061
         bis.b #0x02, &0x0061
         mov.b #0, &0x0067
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(3));
    assert_eq!(spans(&transitions(&mcu, "P1.2")), [1042]);
    assert_eq!(read(&mut mcu, UCA0CTL1) & 0x02, 0);
}

/// "Parity bit is generated", even with UCPAR set: 01h has one 1, so the
/// parity bit after the eight data bits is high, and the stop bit after it.
/// SLAU144K section 15.4.1.
#[test]
fn the_transmitter_adds_the_parity_bit() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x04, &0x0026
         bis.b #0x04, &0x0041
         mov.b #0xc0, &0x0060
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         bic.b #0x01, &0x0061
         mov.b #0x01, &0x0067
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(3));
    // Low at the start bit, high at D0, low from D1 to D7, then high at the
    // parity and stop bits.
    assert_eq!(spans(&transitions(&mcu, "P1.2")), [104, 104, 728]);
}

/// "UCAxTXBUF must be ready for new data (UCAxTXIFG = 1)": a write while it
/// still holds a character is a finding. The first goes to the shift
/// register at once, so the third write is the one. SLAU144K section
/// 15.3.3.2.
#[test]
fn writing_ucaxtxbuf_before_it_is_ready_is_a_finding() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         bic.b #0x01, &0x0061
         mov.b #0x55, &0x0067
         mov.b #0x55, &0x0067
         mov.b #0x55, &0x0067
         jmp ."
    ));
    assert_eq!(finding(&mut mcu, Time::from_ms(1)), FindingKind::Busy);
}

// ---- receiver ----

/// Firmware that echoes what it receives, polling UCA0RXIFG, which "is set
/// each time a character is received and loaded into UCAxRXBUF" and "is
/// automatically reset when UCAxRXBUF is read". SLAU144K section
/// 15.3.15.2.
#[test]
fn firmware_echoes_what_it_receives() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x06, &0x0026
         bis.b #0x06, &0x0041
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         mov.b #0x02, &0x0064
         bic.b #0x01, &0x0061
     next:
         bit.b #0x01, &0x0003
         jz next
         mov.b &0x0066, r5
     wait:
         bit.b #0x02, &0x0003
         jz wait
         mov.b r5, &0x0067
         jmp next"
    ));
    let port = adapter(&mut mcu, 9600);
    assert_eq!(exchange(&mut mcu, port, b"echo", 4), b"echo");
}

/// The receiver takes the majority vote at the middle of each bit in
/// oversampling mode too. SLAU144K section 15.3.12.
#[test]
fn the_receiver_works_in_oversampling_mode() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x06, &0x0026
         bis.b #0x06, &0x0041
         mov.b #0x81, &0x0061
         mov.b #6, &0x0062
         mov.b #0x81, &0x0064
         bic.b #0x01, &0x0061
     next:
         bit.b #0x01, &0x0003
         jz next
         mov.b &0x0066, r5
     wait:
         bit.b #0x02, &0x0003
         jz wait
         mov.b r5, &0x0067
         jmp next"
    ));
    let port = adapter(&mut mcu, 9600);
    assert_eq!(exchange(&mut mcu, port, b"over", 4), b"over");
}

/// "A framing error occurs when a low stop bit is detected", which sets
/// UCFE and UCRXERR, and with UCRXEIE set "characters are received into
/// UCAxRXBUF and any applicable error bit is set". Reading UCAxRXBUF clears
/// them. SLAU144K section 15.3.6, table 15-1.
#[test]
fn a_byte_with_a_low_stop_bit_is_received_with_a_framing_error() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x0026
         bis.b #0x02, &0x0041
         mov.b #0xa1, &0x0061
         mov.b #104, &0x0062
         mov.b #0x02, &0x0064
         bic.b #0x01, &0x0061
     wait:
         bit.b #0x01, &0x0003
         jz wait
         mov.b &0x0065, r6
         mov.b &0x0066, r5
         mov.b &0x0065, r7
         jmp ."
    ));
    let line = bench(&mut mcu, "P1.1");
    send(&mut mcu, line, Time::from_ms(1), &frame(0x41, None, false));
    run_to(&mut mcu, Time::from_ms(3));
    assert_eq!((r(&mcu, 5), r(&mcu, 6), r(&mcu, 7)), (0x41, 0x44, 0x00));
}

/// "When UCRXEIE = 0 and a framing error, or parity error is detected, no
/// character is received into UCAxRXBUF", and UCAxRXIFG stays clear. The
/// next character is received. SLAU144K section 15.3.6.
#[test]
fn without_ucrxeie_a_character_with_an_error_is_rejected() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x0026
         bis.b #0x02, &0x0041
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         mov.b #0x02, &0x0064
         bic.b #0x01, &0x0061
         jmp ."
    ));
    let line = bench(&mut mcu, "P1.1");
    send(&mut mcu, line, Time::from_ms(1), &frame(0x41, None, false));
    run_to(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, IFG2) & 0x01, 0);
    send(&mut mcu, line, Time::from_ms(4), &frame(0x42, None, true));
    run_to(&mut mcu, Time::from_ms(6));
    assert_eq!(read(&mut mcu, IFG2) & 0x01, 0x01);
    assert_eq!(read(&mut mcu, UCA0RXBUF), 0x42);
}

/// "A parity error is a mismatch between the number of 1s in a character
/// and the value of the parity bit", which sets UCPE and UCRXERR: with
/// even parity, 01h needs a high parity bit. SLAU144K table 15-1.
#[test]
fn a_parity_bit_that_does_not_match_sets_ucpe() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x0026
         bis.b #0x02, &0x0041
         mov.b #0xc0, &0x0060
         mov.b #0xa1, &0x0061
         mov.b #104, &0x0062
         bic.b #0x01, &0x0061
         jmp ."
    ));
    let line = bench(&mut mcu, "P1.1");
    send(&mut mcu, line, Time::from_ms(1), &frame(0x01, Some(true), true));
    run_to(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, UCA0STAT), 0x00, "a parity bit that matches");
    assert_eq!(read(&mut mcu, UCA0RXBUF), 0x01);
    send(&mut mcu, line, Time::from_ms(4), &frame(0x01, Some(false), true));
    run_to(&mut mcu, Time::from_ms(6));
    assert_eq!(read(&mut mcu, UCA0STAT), 0x14);
    assert_eq!(read(&mut mcu, UCA0RXBUF), 0x01);
}

/// "An overrun error occurs when a character is loaded into UCAxRXBUF
/// before the prior character has been read", which sets UCOE, and
/// UCRXERR with it. SLAU144K table 15-1, section 15.3.6.
#[test]
fn a_second_character_before_the_first_is_read_sets_ucoe() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x0026
         bis.b #0x02, &0x0041
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         mov.b #0x02, &0x0064
         bic.b #0x01, &0x0061
         jmp ."
    ));
    let line = bench(&mut mcu, "P1.1");
    let mut bits = frame(0x31, None, true);
    bits.extend(frame(0x32, None, true));
    send(&mut mcu, line, Time::from_ms(1), &bits);
    run_to(&mut mcu, Time::from_ms(4));
    assert_eq!(read(&mut mcu, UCA0STAT), 0x24);
    assert_eq!(read(&mut mcu, UCA0RXBUF), 0x32);
    assert_eq!(read(&mut mcu, UCA0STAT), 0x00);
}

/// "A break is detected when all data, parity, and stop bits are low",
/// which sets UCBRK, and with UCBRKIE set UCAxRXIFG, "the value in
/// UCAxRXBUF is 0h". The low stop bit is a framing error too. SLAU144K
/// section 15.3.3.4.
#[test]
fn a_break_sets_ucbrk_and_with_ucbrkie_ucaxrxifg() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x0026
         bis.b #0x02, &0x0041
         mov.b #0x91, &0x0061
         mov.b #104, &0x0062
         mov.b #0x02, &0x0064
         bic.b #0x01, &0x0061
         jmp ."
    ));
    let line = bench(&mut mcu, "P1.1");
    send(&mut mcu, line, Time::from_ms(1), &[false; 13]);
    run_to(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, IFG2) & 0x01, 0x01);
    assert_eq!(read(&mut mcu, UCA0STAT), 0x4C);
    assert_eq!(read(&mut mcu, UCA0RXBUF), 0x00);
}

/// "With UCLISTEN set, UCAxTXD is internally fed back to the receiver".
/// The receiver has the character in the middle of the stop bit, while
/// the transmitter still sends it, so UCBUSY is set. SLAU144K section
/// 15.4.6.
#[test]
fn uclisten_feeds_txd_back_to_the_receiver() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         mov.b #0x02, &0x0064
         mov.b #0x80, &0x0065
         bic.b #0x01, &0x0061
         mov.b #0xa5, &0x0067
     wait:
         bit.b #0x01, &0x0003
         jz wait
         mov.b &0x0066, r5
         mov.b &0x0065, r6
         jmp ."
    ));
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0xA5, 0x81));
}

/// "Any pulse on UCAxRXD shorter than the deglitch time tτ [...] will be
/// ignored", which SLAS735J gives as at least 50 ns. SLAU144K section
/// 15.3.6.
#[test]
fn a_glitch_on_rxd_is_ignored() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x0026
         bis.b #0x02, &0x0041
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         bic.b #0x01, &0x0061
         jmp ."
    ));
    let line = bench(&mut mcu, "P1.1");
    mcu.driver_schedule(line, Drive::Low, Time::from_ms(1));
    mcu.driver_schedule(line, Drive::High, Time::from_ms(1) + Time::from_ns(30));
    run_to(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, IFG2) & 0x01, 0);
    assert_eq!(read(&mut mcu, UCA0STAT) & 0x01, 0, "not busy");
}

/// A pulse within SLAS735J's deglitch time of 50 to 600 ns may or may not
/// start a character: "To ensure that pulses are correctly recognized,
/// their duration should exceed the maximum specification".
#[test]
fn a_pulse_on_rxd_within_the_deglitch_time_is_a_finding() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x0026
         bis.b #0x02, &0x0041
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         bic.b #0x01, &0x0061
         jmp ."
    ));
    let line = bench(&mut mcu, "P1.1");
    mcu.driver_schedule(line, Drive::Low, Time::from_ms(1));
    mcu.driver_schedule(line, Drive::High, Time::from_ms(1) + Time::from_ns(300));
    assert_eq!(finding(&mut mcu, Time::from_ms(3)), FindingKind::PulseDuration);
}

/// A low pulse longer than the deglitch time starts a character, but "if
/// the majority vote fails to detect a valid start bit the USCI halts
/// character reception and waits for the next low period". SLAU144K
/// section 15.3.6.
#[test]
fn a_start_bit_that_the_vote_finds_high_starts_no_character() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x02, &0x0026
         bis.b #0x02, &0x0041
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         bic.b #0x01, &0x0061
         jmp ."
    ));
    let line = bench(&mut mcu, "P1.1");
    mcu.driver_schedule(line, Drive::Low, Time::from_ms(1));
    mcu.driver_schedule(line, Drive::High, Time::from_ms(1) + Time::from_us(10));
    send(&mut mcu, line, Time::from_us(1100), &frame(0x42, None, true));
    run_to(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, UCA0STAT), 0x00);
    assert_eq!(read(&mut mcu, UCA0RXBUF), 0x42);
}

/// An edge at P1.1 while its port has not given it to USCI is not
/// modelled: what the receiver sees then is not documented.
#[test]
fn an_edge_at_rxd_s_pin_before_the_port_gives_it_faults() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         bic.b #0x01, &0x0061
         jmp ."
    ));
    let line = bench(&mut mcu, "P1.1");
    mcu.driver_schedule(line, Drive::Low, Time::from_ms(1));
    let Err(fault) = mcu.advance_to(Time::from_ms(2)) else { panic!("no fault") };
    let ComponentFault::Peripheral { peripheral, fault } = of_u1(fault) else {
        panic!("not a peripheral's")
    };
    assert_eq!(peripheral, "USCI_A0");
    assert!(matches!(fault, PeripheralFault::Unmodelled { .. }), "{fault:?}");
}

// ---- reset ----

/// "When set, the UCSWRST bit resets the UCAxRXIE, UCAxTXIE, UCAxRXIFG
/// [...] bits and sets the UCAxTXIFG bit." UCB0TXIFG stays set. SLAU144K
/// section 15.3.1.
#[test]
fn setting_ucswrst_clears_the_enables_and_sets_ucaxtxifg() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         bic.b #0x01, &0x0061
         mov.b #0x55, &0x0067
         bis.b #0x03, &0x0001
         bis.b #0x01, &0x0061
         mov.b &0x0001, r5
         mov.b &0x0003, r6
         jmp ."
    ));
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x00, 0x0A));
}

/// After a PUC UCSWRST is set, and UCA0CTL1 reads 01h. SLAU144K section
/// 15.3.1, table 15-6.
#[test]
fn usci_is_in_reset_after_power_on() {
    let mut mcu = chip(msp430_asm!("jmp ."));
    assert_eq!(read(&mut mcu, UCA0CTL1), 0x01);
    assert_eq!(read(&mut mcu, IE2), 0x00);
    assert_eq!(read(&mut mcu, IFG2), 0x0A);
}

// ---- faults ----

/// The multiprocessor formats and automatic baud rate detection, the IrDA
/// encoder and decoder, and UCLK at a pin that P1SEL and P1SEL2 keep from
/// USCI are not modelled.
#[test]
fn what_is_not_modelled_faults() {
    assert!(unmodelled(msp430_asm!(
        "mov.b #0x02, &0x0060
         mov.b #104, &0x0062
         mov.b #0x80, &0x0061
         jmp ."
    )));
    assert!(unmodelled(msp430_asm!(
        "mov.b #104, &0x0062
         mov.b #0x00, &0x0061
         jmp ."
    )));
    assert!(unmodelled(msp430_asm!("mov.b #0x01, &0x005e\n jmp .")));
    assert!(unmodelled(msp430_asm!("mov.b #0x01, &0x005d\n jmp .")));
    assert!(unmodelled(msp430_asm!("mov.b #0x09, &0x0061\n jmp .")));
}

/// A change of the configuration while UCSWRST is clear, which SLAU144K
/// section 15.3.1 says to make with it set, faults, as does a write to
/// UCA0TXBUF in reset.
#[test]
fn a_change_of_the_configuration_out_of_reset_faults() {
    assert!(undefined(msp430_asm!(
        "mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         bic.b #0x01, &0x0061
         mov.b #52, &0x0062
         jmp ."
    )));
    assert!(undefined(msp430_asm!("mov.b #0x55, &0x0067\n jmp .")));
}

/// "In this mode, the maximum USCI baud rate is one-third the UART source
/// clock frequency BRCLK." SLAU144K section 15.3.9.1.
#[test]
fn a_ucbr_below_3_in_low_frequency_mode_faults() {
    assert!(undefined(msp430_asm!(
        "mov.b #0x81, &0x0061
         mov.b #2, &0x0062
         bic.b #0x01, &0x0061
         jmp ."
    )));
}

/// UCOE "must not be cleared by software. Otherwise, it will not function
/// correctly." SLAU144K section 15.4.6.
#[test]
fn clearing_ucoe_faults() {
    assert!(undefined(msp430_asm!(
        "bis.b #0x20, &0x0065
         bic.b #0x20, &0x0065
         jmp ."
    )));
}

/// Enabling an interrupt while UCSWRST holds it reset, which SLAU144K
/// section 15.3.1 does not settle, faults as UCSWRST is cleared.
#[test]
fn clearing_ucswrst_after_enabling_an_interrupt_in_reset_faults() {
    assert!(undefined(msp430_asm!(
        "mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         bis.b #0x01, &0x0001
         bic.b #0x01, &0x0061
         jmp ."
    )));
}

/// The registers are byte registers.
#[test]
fn a_word_access_to_usci_faults() {
    assert!(undefined(msp430_asm!("mov &0x0060, r5\n jmp .")));
}

/// With SMCLK as BRCLK, SCG1 while USCI is busy would have USCI keep SMCLK
/// on for the whole chip, which is not modelled. SLAU144K section 15.3.14.
#[test]
fn stopping_smclk_while_usci_uses_it_faults() {
    assert!(unmodelled(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x81, &0x0061
         mov.b #104, &0x0062
         bic.b #0x01, &0x0061
         mov.b #0x55, &0x0067
         bis #0x00d0, sr
         jmp ."
    )));
}

// ---- SPI ----

/// With UCSYNC set USCI_A0 is an SPI: as a master it makes a cycle of
/// UCBRx BRCLKs on UCA0CLK, P1.4, for each bit, and shifts 55h out MSB
/// first on UCA0SIMO, P1.2, changing it at the first edge of each cycle
/// with UCCKPH clear. SLAU144K sections 16.3.6 and 16.4.1, SLAS735J tables
/// 16 and 18.
#[test]
fn usci_a0_is_an_spi_master_with_ucsync_set() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x14, &0x0026
         bis.b #0x14, &0x0041
         mov.b #0x81, &0x0061
         mov.b #0x29, &0x0060
         mov.b #4, &0x0062
         mov.b #0, &0x0064
         bic.b #0x01, &0x0061
         mov.b #0x55, &0x0067
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(1));
    let clk = transitions(&mcu, "P1.4");
    assert_eq!(spans(&clk), [2; 15]);
    let first: Vec<Time> = clk.iter().step_by(2).skip(1).copied().collect();
    assert_eq!(transitions(&mcu, "P1.2"), first);
}

/// A USCI_A0 slave that sends 3Ch and then 5Ah as the bench clocks two
/// characters on UCA0CLK, P1.4, with UCCKPH set or not.
fn sends_two_as_a_slave(ckph: bool) -> Result<Stop, Fault> {
    let elf = match ckph {
        true => msp430_asm!(
            "mov #0x5a80, &0x0120
             bis.b #0x16, &0x0026
             bis.b #0x16, &0x0041
             mov.b #0x01, &0x0061
             mov.b #0xa1, &0x0060
             bic.b #0x01, &0x0061
             mov.b #0x3c, &0x0067
         wait:
             bit.b #0x01, &0x0003
             jz wait
             mov.b &0x0066, r5
             mov.b #0x5a, &0x0067
             jmp ."
        ),
        false => msp430_asm!(
            "mov #0x5a80, &0x0120
             bis.b #0x16, &0x0026
             bis.b #0x16, &0x0041
             mov.b #0x01, &0x0061
             mov.b #0x21, &0x0060
             bic.b #0x01, &0x0061
             mov.b #0x3c, &0x0067
         wait:
             bit.b #0x01, &0x0003
             jz wait
             mov.b &0x0066, r5
             mov.b #0x5a, &0x0067
             jmp ."
        ),
    };
    let mut mcu = chip(elf);
    let (clk, simo) = (bench(&mut mcu, "P1.4"), bench(&mut mcu, "P1.2"));
    mcu.drive(clk, Drive::Low);
    mcu.drive(simo, Drive::Low);
    let start = Time::from_ms(1);
    for i in 0..16 {
        mcu.driver_schedule(clk, Drive::High, start + Time::from_us(10 * i + 5));
        mcu.driver_schedule(clk, Drive::Low, start + Time::from_us(10 * i + 10));
    }
    mcu.advance_to(Time::from_ms(2))
}

/// "In SPI slave mode with clock phase select set to 1 [...], after the
/// first TX byte, all following bytes are shifted by one bit", so USCI_A0
/// sending a second character then is undefined. SLAZ440K USCI40.
#[test]
fn a_usci_a_slave_with_ucckph_set_sending_a_second_character_faults() {
    let fault = of_u1(sends_two_as_a_slave(true).unwrap_err());
    let ComponentFault::Peripheral { fault: PeripheralFault::Undefined { what }, .. } = fault
    else {
        panic!("{fault:?}")
    };
    assert!(what.contains("USCI40"), "{what}");
    assert!(matches!(sends_two_as_a_slave(false), Ok(Stop::Deadline | Stop::Halted)));
}

/// With UCLISTEN set, USCI_A0's SPI receives what it sends. SLAU144K
/// section 16.4.5.
#[test]
fn uclisten_feeds_the_spi_transmitter_back_to_the_receiver() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x81, &0x0061
         mov.b #0x29, &0x0060
         mov.b #2, &0x0062
         mov.b #0, &0x0064
         mov.b #0x80, &0x0065
         bic.b #0x01, &0x0061
         mov.b #0x5a, &0x0067
     wait:
         bit.b #0x01, &0x0003
         jz wait
         mov.b &0x0066, r5
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0x5A);
}

/// UCMODEx = 3 is I2C, which USCI_A does not have, and "UCAxMCTL should be
/// cleared when using SPI mode". SLAU144K sections 16.3.6 and 16.4.1.
#[test]
fn spi_settings_that_slau144k_does_not_give_fault() {
    assert!(undefined(msp430_asm!(
        "mov.b #0x07, &0x0060
         mov.b #0x80, &0x0061
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        "mov.b #0x29, &0x0060
         mov.b #2, &0x0062
         mov.b #0x02, &0x0064
         mov.b #0x80, &0x0061
         jmp ."
    )));
}

// ---- UCLK ----

/// Prints "UCLK" at 9600 Bd from UCLK, UCSSELx 00b, SLAU144K table 15-8, at
/// 1 MHz, with UCBRx = 104 and UCBRSx = 1, table 15-4. P1SEL.4 and
/// P1SEL2.4 give P1.4 to UCA0CLK, SLAS735J table 18.
const PRINTS_FROM_UCLK: &[u8] = msp430_asm!(
    "mov #0x0400, sp
     mov #0x5a80, &0x0120
     bis.b #0x16, &0x0026
     bis.b #0x16, &0x0041
     mov.b #0x01, &0x0061
     mov.b #104, &0x0062
     mov.b #0x02, &0x0064
     bic.b #0x01, &0x0061
     mov #message, r4
 next:
     mov.b @r4+, r5
     tst.b r5
     jz done
 wait:
     bit.b #0x02, &0x0003
     jz wait
     mov.b r5, &0x0067
     jmp next
 done:
     jmp .
 message:
     .asciz \"UCLK\""
);

/// `elf` on the chip of `config`, with a clock of `hz` from 0 s at P1.4,
/// UCA0CLK, from a driver on the board, which it gives too.
fn on_uclk(config: Config, elf: &[u8], hz: u64) -> (Standalone, DriverId) {
    let mut mcu = built(config, elf);
    let driver = bench(&mut mcu, "P1.4");
    mcu.drive(driver, Drive::Clock(Square::new(Frequency::from_hz(hz), Time::ZERO)));
    (mcu, driver)
}

/// UCSSELx 00b gives BRCLK from UCLK, SLAU144K table 15-8: a clock of 1 MHz
/// there gives 9600 Bd with UCBRx = 104, as SMCLK at 1 MHz does.
#[test]
fn the_uart_on_uclk_times_its_bits_from_the_clock_at_uca0clk() {
    let (mut mcu, _) = on_uclk(config(), PRINTS_FROM_UCLK, 1_000_000);
    let port = adapter(&mut mcu, 9600);
    assert_eq!(exchange(&mut mcu, port, b"", 4), b"UCLK");
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// SLAS735J, "USCI (UART Mode)", gives fUSCI as fSYSTEM at most, which is 6
/// MHz at 1.8 V by "Recommended Operating Conditions": 8 MHz at UCA0CLK
/// then is a finding.
#[test]
fn a_clock_at_uclk_above_fsystem_is_a_finding() {
    let (mut mcu, _) = on_uclk(config(), PRINTS_FROM_UCLK, 8_000_000);
    mcu.volts_set(1.8);
    let fault = of_u1(mcu.advance_to(Time::from_us(100)).unwrap_err());
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault:?}") };
    assert_eq!((kind, by), (FindingKind::ClockFrequency, "USCI's UCLK"));
}

/// A change of the clock at UCLK is followed, as the UART counts its rises:
/// from 1 MHz to 2 MHz during the first character, whose bits are then 104 or
/// 105 rises of the new clock, 52 or 52.5 µs, at its edges.
#[test]
fn a_change_of_the_clock_at_uclk_is_followed() {
    let (mut mcu, driver) = on_uclk(config(), PRINTS_FROM_UCLK, 1_000_000);
    let at = Time::from_us(500);
    mcu.driver_schedule(driver, Drive::Clock(Square::new(Frequency::from_hz(2_000_000), at)), at);
    run_to(&mut mcu, Time::from_ms(3));
    let after: Vec<Time> = transitions(&mcu, "P1.2").into_iter().filter(|&t| t > at).collect();
    assert!(after.iter().all(|t| (*t - at).as_ps().is_multiple_of(500_000)), "{after:?}");
    let shortest = after.windows(2).map(|pair| pair[1] - pair[0]).min();
    assert_eq!(shortest, Some(Time::from_us(52)), "{after:?}");
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// UCLK at P1.4 reaches USCI only while P1SEL.4 and P1SEL2.4 give the pin to
/// it, SLAS735J table 18: counting it otherwise has no model.
#[test]
fn counting_uclk_at_a_pin_its_port_keeps_faults() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x01, &0x0061
         mov.b #104, &0x0062
         bic.b #0x01, &0x0061
         jmp ."
    );
    let (mut mcu, _) = on_uclk(config(), elf, 1_000_000);
    let fault = of_u1(mcu.advance_to(Time::from_us(100)).unwrap_err());
    let what = "USCI counting UCLK at a pin that its port does not give to USCI";
    assert_eq!(fault, named("USCI_A0", PeripheralFault::Unmodelled { what }));
}

/// fmax,BITCLK is 2 MHz, SLAS735J "USCI (UART Mode)", from UCLK too: 8 MHz
/// with UCBRx = 3 gives 2.67 MHz, which faults.
#[test]
fn a_bitclk_from_uclk_above_fmax_bitclk_faults() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x10, &0x0026
         bis.b #0x10, &0x0041
         mov.b #0x01, &0x0061
         mov.b #3, &0x0062
         bic.b #0x01, &0x0061
         jmp ."
    );
    let (mut mcu, _) = on_uclk(config(), elf, 8_000_000);
    let fault = of_u1(mcu.advance_to(Time::from_us(100)).unwrap_err());
    let what = "a BITCLK above fmax,BITCLK, 2 MHz in SLAS735J";
    assert_eq!(fault, named("USCI_A0", PeripheralFault::Undefined { what }));
}

/// Pulses high for `high` at `driver` from `from` to `to`, a rise each 0.9
/// µs and 1.1 µs in turn: 1 MHz on average, but no clock. Their rises.
pub(crate) fn pulses<C: microsim_core::chip::Core>(
    mcu: &mut microsim_core::chip::Standalone<C>,
    driver: DriverId,
    (from, to): (Time, Time),
    high: Time,
) -> Vec<Time> {
    mcu.drive(driver, Drive::Low);
    let mut rises = Vec::new();
    let mut at = from;
    while at < to {
        rises.push(at);
        mcu.driver_schedule(driver, Drive::High, at);
        mcu.driver_schedule(driver, Drive::Low, at + high);
        at += Time::from_ns(if rises.len() % 2 == 1 { 900 } else { 1100 });
    }
    rises
}

/// UCLK is the rises at UCA0CLK, which need not be a clock's: uneven pulses
/// of 1 MHz on average give about 9600 Bd with UCBRx = 104, and TXD changes
/// at their rises, between MCLK's edges.
#[test]
fn the_uart_on_uclk_times_its_bits_from_pulses_at_uca0clk() {
    let mut mcu = built(config(), PRINTS_FROM_UCLK);
    let driver = bench(&mut mcu, "P1.4");
    let rises =
        pulses(&mut mcu, driver, (Time::from_ns(1_123), Time::from_ms(10)), Time::from_ns(200));
    let port = adapter(&mut mcu, 9600);
    assert_eq!(exchange(&mut mcu, port, b"", 4), b"UCLK");
    let txd = transitions(&mcu, "P1.2");
    assert!(!txd.is_empty());
    assert!(txd.iter().all(|t| rises.binary_search(t).is_ok()), "{txd:?}");
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// No low-power mode stops UCLK: the UART sends on in LPM4, where MCLK,
/// SMCLK and ACLK are off, with each bit 104 of UCLK's pulses.
#[test]
fn the_uart_on_uclk_s_pulses_sends_in_lpm4() {
    let mut mcu = built(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
         bis.b #0x14, &0x0026
         bis.b #0x14, &0x0041
         mov.b #0x01, &0x0061
         mov.b #104, &0x0062
         bic.b #0x01, &0x0061
         mov.b #0x55, &0x0067
         bis #0x00f0, sr
         jmp ."
        ),
    );
    let driver = bench(&mut mcu, "P1.4");
    let rises =
        pulses(&mut mcu, driver, (Time::from_ns(1_123), Time::from_ms(2)), Time::from_ns(200));
    run_to(&mut mcu, Time::from_ms(2));
    let txd = transitions(&mcu, "P1.2");
    assert_eq!(txd.len(), 10, "{txd:?}");
    let index = |t: &Time| rises.binary_search(t).expect("at a rise");
    assert!(txd.windows(2).all(|pair| index(&pair[1]) - index(&pair[0]) == 104), "{txd:?}");
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// The receiver takes its samples at the rises and falls of UCLK's pulses,
/// as half a BRCLK apart, and starts a character at the rise after the start
/// edge. SLAU144K sections 15.3.9.1 and 15.3.12.
#[test]
fn the_receiver_on_uclk_samples_at_its_pulses() {
    let mut mcu = built(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
         bis.b #0x12, &0x0026
         bis.b #0x12, &0x0041
         mov.b #0x01, &0x0061
         mov.b #104, &0x0062
         mov.b #0x02, &0x0064
         bic.b #0x01, &0x0061
     wait:
         bit.b #0x01, &0x0003
         jz wait
         mov.b &0x0066, r5
         jmp ."
        ),
    );
    let clock = bench(&mut mcu, "P1.4");
    pulses(&mut mcu, clock, (Time::from_ns(1_123), Time::from_ms(4)), Time::from_ns(700));
    let rxd = bench(&mut mcu, "P1.1");
    send(&mut mcu, rxd, Time::from_ms(1), &frame(0xA5, None, true));
    run_to(&mut mcu, Time::from_ms(3));
    assert_eq!(r(&mcu, 5), 0xA5);
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// UCLK that stays at a level has no rises: the UART waits for them, busy,
/// with TXD high.
#[test]
fn the_uart_on_a_steady_uclk_waits_for_its_rises() {
    let mut mcu = built(config(), PRINTS_FROM_UCLK);
    bench(&mut mcu, "P1.4");
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(transitions(&mcu, "P1.2"), []);
    assert_eq!(read(&mut mcu, UCA0STAT) & 0x01, 0x01, "UCBUSY");
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// A pulse at UCLK shorter than 40 % of a period of fSYSTEM, 16 MHz at 3 V,
/// 25 ns, is a finding, as the 50 % ± 10 % duty cycle of a clock allows no
/// less.
#[test]
fn a_pulse_at_uclk_shorter_than_fsystem_allows_is_a_finding() {
    let mut mcu = built(config(), PRINTS_FROM_UCLK);
    let driver = bench(&mut mcu, "P1.4");
    pulses(&mut mcu, driver, (Time::from_us(50), Time::from_us(60)), Time::from_ns(20));
    let fault = of_u1(mcu.advance_to(Time::from_us(100)).unwrap_err());
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault:?}") };
    assert_eq!((kind, by), (FindingKind::PulseDuration, "USCI's UCLK"));
}

/// fmax,BITCLK is 2 MHz, SLAS735J "USCI (UART Mode)": pulses at 10 MHz, within
/// fSYSTEM, give bits of 300 ns with UCBRx = 3, which is a finding.
#[test]
fn a_bit_that_uclks_pulses_make_shorter_than_fmax_bitclk_allows_is_a_finding() {
    let mut mcu = built(
        config(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
         bis.b #0x14, &0x0026
         bis.b #0x14, &0x0041
         mov.b #0x01, &0x0061
         mov.b #3, &0x0062
         bic.b #0x01, &0x0061
         mov.b #0x55, &0x0067
         jmp ."
        ),
    );
    let driver = bench(&mut mcu, "P1.4");
    mcu.drive(driver, Drive::Low);
    for k in 0..100 {
        let at = Time::from_us(50) + Time::from_ns(100 * k);
        mcu.driver_schedule(driver, Drive::High, at);
        mcu.driver_schedule(driver, Drive::Low, at + Time::from_ns(50));
    }
    let fault = of_u1(mcu.advance_to(Time::from_us(100)).unwrap_err());
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault:?}") };
    assert_eq!((kind, by), (FindingKind::ClockFrequency, "a UART's BITCLK"));
}
