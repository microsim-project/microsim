//! USCI_B0 of the MSP430G2553 in I2C mode, at its pins. SLAU144K chapter
//! 17.
//!
//! USCI_B0's registers are UCB0CTL0 to UCB0TXBUF at 68h to 6Fh, UCB0I2COA at
//! 118h and UCB0I2CSA at 11Ah, SLAS735J table 15. Its enables are in IE2 at
//! 1h and its flags in IFG2 at 3h, UCB0RXIFG 4h and UCB0TXIFG 8h. P1SEL and
//! P1SEL2 give P1.6 to UCB0SCL and P1.7 to UCB0SDA, table 19. The programs
//! stop the watchdog first and clock USCI from SMCLK, which runs at 1 MHz,
//! where UCBRx = 10 gives 100 kHz. Pull-ups on the board hold SCL and SDA
//! high.

use microsim_asm::msp430_asm;
use microsim_core::chip::{Core, Standalone as Chip};
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_parts::io::pcf8574::{self, Pins, Timing, Variant};
use microsim_proto::i2c::testing::Controller;
use microsim_proto::i2c::{self as bus, Labels, Target};

use crate::bcs::Calibrated;
use crate::chip::Standalone;
use crate::chip::tests::{chip, config, fault, of_u1, r};
use crate::usci_a::tests::{built, finding, run_to, spans, transitions};

/// The chip running `elf`, with pull-ups on SCL and SDA.
fn board(elf: &[u8]) -> Standalone {
    pulled_up(chip(elf))
}

/// `mcu` with pull-ups on SCL and SDA.
fn pulled_up(mut mcu: Standalone) -> Standalone {
    let bench = mcu.sim.add_component("pull-ups", None);
    mcu.sim.set_rails(bench, mcu.rails);
    for name in ["P1.6", "P1.7"] {
        let net = mcu.pad(name).unwrap();
        let driver = mcu.nets_mut().add_driver(net, bench, Electrical::PLACEHOLDER);
        mcu.drive(driver, Drive::PullUp);
    }
    mcu
}

/// SCL and SDA: the pins that USCI_B0 has them on.
const LINES: (&str, &str) = ("P1.6", "P1.7");

/// A PCF8574 at address 20h on the bus, with INT pulled up. The nets of P0
/// to P7.
fn with_pcf8574(mcu: &mut Standalone) -> [NetId; 8] {
    with_pcf8574_on(mcu, LINES)
}

/// A PCF8574 at address 20h on the bus on the pins `lines`, SCL and SDA,
/// with INT pulled up. The nets of P0 to P7.
pub(crate) fn with_pcf8574_on<C: Core>(mcu: &mut Chip<C>, lines: (&str, &str)) -> [NetId; 8] {
    let (scl, sda) = (mcu.pad(lines.0).unwrap(), mcu.pad(lines.1).unwrap());
    let rails = mcu.rails;
    let sim = &mut mcu.sim;
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let mut tied = |name: &str, drive: Drive| {
        let net = sim.add_net(name);
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        net
    };
    let [a0, a1, a2] = ["A0", "A1", "A2"].map(|name| tied(name, Drive::Low));
    let int = tied("INT", Drive::PullUp);
    let p = std::array::from_fn(|bit| sim.add_net(format!("P{bit}")));
    let pins = Pins { a0, a1, a2, scl, sda, int, p };
    let u2 = sim.add_component("U2", Some("PCF8574"));
    sim.set_rails(u2, rails);
    pcf8574::add(&mut sim.build(u2), Variant::Pcf8574, pins, Timing::MAX);
    p
}

const LABELS: Labels = Labels {
    scl: "SCL",
    sda: "SDA",
    clock_period: "SCL period",
    clock_high: "SCL high",
    clock_low: "SCL low",
    start_hold: "START hold",
    start_setup: "START setup",
    data_setup: "data setup",
    stop_setup: "STOP setup",
    bus_free: "bus free",
};

/// A target on the bus that acknowledges every byte, whatever the address.
fn with_acknowledger(mcu: &mut Standalone) {
    with_acknowledger_on(mcu, LINES);
}

/// A target on the bus on the pins `lines` that acknowledges every byte,
/// whatever the address.
pub(crate) fn with_acknowledger_on<C: Core>(mcu: &mut Chip<C>, lines: (&str, &str)) {
    let pins = bus::Pins { scl: mcu.pad(lines.0).unwrap(), sda: mcu.pad(lines.1).unwrap() };
    let mut bench = mcu.sim.build_component("acknowledger", None).on(mcu.rails);
    let timing = bus::Timing::FAST_MODE;
    let mut target = Target::new(&mut bench, pins, timing, &LABELS, Electrical::PLACEHOLDER);
    bench.spawn(|_| async move {
        loop {
            target.start().await;
            while target.receive().await.is_ok() && target.respond(true).await.is_ok() {}
        }
    });
}

/// What went over the bus: `S` and `P` for a START and a STOP, and each byte
/// in hex with `+` if it was acknowledged and `-` if not.
fn decoded(mcu: &Standalone) -> Vec<String> {
    decoded_on(mcu, LINES)
}

/// What went over the bus on the pins `lines`, as [`decoded`] gives it.
pub(crate) fn decoded_on<C: Core>(mcu: &Chip<C>, lines: (&str, &str)) -> Vec<String> {
    let (scl, sda) = (mcu.pad(lines.0).unwrap(), mcu.pad(lines.1).unwrap());
    let history = |net, line| mcu.nets().history(net).iter().map(move |&(t, l)| (t, line, l));
    let mut events: Vec<_> = history(scl, 0).chain(history(sda, 1)).collect();
    events.sort_by_key(|&(time, line, _)| (time, line));
    let (mut levels, mut bits, mut byte, mut tokens) = ([true; 2], 0, 0u16, Vec::new());
    for (_, line, level) in events {
        let high = level != Level::Low;
        if high == levels[line] {
            continue;
        }
        levels[line] = high;
        match line {
            1 if levels[0] => {
                tokens.push(if high { "P" } else { "S" }.to_owned());
                (bits, byte) = (0, 0);
            }
            0 if high => {
                byte = byte << 1 | u16::from(levels[1]);
                bits += 1;
                if bits == 9 {
                    let ack = if byte & 1 == 0 { '+' } else { '-' };
                    tokens.push(format!("{:02X}{ack}", byte >> 1));
                    (bits, byte) = (0, 0);
                }
            }
            _ => {}
        }
    }
    tokens
}

/// Run `script` on a bench controller of the bus, from 200 µs, and return
/// what it returns.
fn controlled<T: Send + 'static, F>(mcu: &mut Standalone, script: impl FnOnce(Controller) -> F) -> T
where
    F: Future<Output = T> + Send + 'static,
{
    controlled_on(mcu, (LINES, Time::from_us(200)), script)
}

/// Run `script` on a bench controller of the bus on the pins `lines`, from
/// `from`, and return what it returns.
pub(crate) fn controlled_on<C: Core, T: Send + 'static, F>(
    mcu: &mut Chip<C>,
    (lines, from): ((&str, &str), Time),
    script: impl FnOnce(Controller) -> F,
) -> T
where
    F: Future<Output = T> + Send + 'static,
{
    let pins = bus::Pins { scl: mcu.pad(lines.0).unwrap(), sda: mcu.pad(lines.1).unwrap() };
    let mut bench = mcu.sim.build_component("controller", None).on(mcu.rails);
    let controller = Controller::on(&mut bench, pins);
    let future = script(controller);
    let task = bench.spawn(move |cx| async move {
        cx.delay(from).await;
        let result = future.await;
        cx.stop();
        result
    });
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested));
    mcu.sim.take_result(&task).unwrap()
}

/// USCI_B0's fault that `elf` stops with.
fn usci_fault(elf: &[u8]) -> PeripheralFault {
    let ComponentFault::Peripheral { peripheral, fault } = fault(elf) else {
        panic!("not a peripheral's")
    };
    assert_eq!(peripheral, "USCI_B0", "{fault:?}");
    fault
}

// ---- master ----

/// "Tests talk I2C to a PCF8574": the master writes A5h to it, which its
/// port shows, and reads the port back. The transmitter sets UCB0TXIFG as
/// the character moves to the shift register and UCTXSTP makes the STOP
/// after its acknowledge. The receiver's UCTXSTP, set while the character
/// comes, answers it with a NACK and a STOP. SLAU144K sections 17.3.4.2.1
/// and 17.3.4.2.2, SCPS068J section 8.4.
#[test]
fn the_master_writes_and_reads_a_pcf8574() {
    let mut mcu = board(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x0f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #10, &0x006a
         mov #0x20, &0x011a
         bic.b #0x01, &0x0069
         bis.b #0x12, &0x0069
     ready:
         bit.b #0x08, &0x0003
         jz ready
         mov.b #0xa5, &0x006f
     address:
         bit.b #0x02, &0x0069
         jnz address
     moved:
         bit.b #0x08, &0x0003
         jz moved
         bis.b #0x04, &0x0069
     stop:
         bit.b #0x04, &0x0069
         jnz stop
         bic.b #0x10, &0x0069
         bis.b #0x02, &0x0069
     started:
         bit.b #0x02, &0x0069
         jnz started
         bis.b #0x04, &0x0069
     received:
         bit.b #0x04, &0x0003
         jz received
         mov.b &0x006e, r5
     stopped:
         bit.b #0x04, &0x0069
         jnz stopped
         jmp ."
    ));
    let p = with_pcf8574(&mut mcu);
    run_to(&mut mcu, Time::from_ms(2));
    let shown = p
        .iter()
        .enumerate()
        .fold(0, |byte, (bit, &net)| byte | u16::from(mcu.nets().level(net) == Level::High) << bit);
    assert_eq!(shown, 0xA5);
    assert_eq!(r(&mcu, 5), 0xA5);
    assert_eq!(decoded(&mcu), ["S", "40+", "A5+", "P", "S", "41+", "A5-", "P"]);
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// SCL has UCBRx BRCLKs per bit, half low and half high, and the START
/// holds SDA low for a high half: "tLOW,MIN = tHIGH,MIN = (UCBRx / 2) /
/// fBRCLK" for an even UCBRx. A NACK of the address sets UCNACKIFG, clears
/// UCTXSTT, and holds SCL low, which UCSCLLOW shows, until UCTXSTP makes the
/// STOP. UCNACKIFG stays set until the next START. SLAU144K sections 17.3.5,
/// 17.3.5.1 and 17.3.4.2.1, table 17-7.
#[test]
fn a_nack_of_the_address_holds_scl_low_until_uctxstp() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x0f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #10, &0x006a
         mov #0x20, &0x011a
         bic.b #0x01, &0x0069
         bis.b #0x12, &0x0069
     nack:
         bit.b #0x08, &0x006d
         jz nack
         mov.b &0x006d, r5
         mov.b &0x0069, r6
         bis.b #0x04, &0x0069
     stop:
         bit.b #0x04, &0x0069
         jnz stop
         mov.b &0x006d, r7
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!((r(&mcu, 5), r(&mcu, 6), r(&mcu, 7)), (0x58, 0x90, 0x08));
    let scl = transitions(&mcu, "P1.6");
    assert_eq!(spans(&scl[..19]), [5; 18]);
    let sda = transitions(&mcu, "P1.7");
    assert_eq!(spans(&[sda[0], scl[0]]), [5], "the START's hold");
    assert_eq!(decoded(&mcu), ["S", "40-", "P"]);
}

/// USCI is clocked by BRCLK, SMCLK at 1 MHz here, whatever MCLK: with
/// MCLK at an eighth of that, SCL still changes every 12 µs, UCBRx / 2
/// BRCLKs, not at MCLK's edges, 8 µs apart. SLAU144K sections 17.3.5 and
/// 5.2.
#[test]
fn the_master_times_scl_from_brclk_whatever_mclk() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x30, &0x0058
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x0f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #24, &0x006a
         mov #0x20, &0x011a
         bic.b #0x01, &0x0069
         bis.b #0x12, &0x0069
     nack:
         bit.b #0x08, &0x006d
         jz nack
         bis.b #0x04, &0x0069
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    let scl = transitions(&mcu, "P1.6");
    assert_eq!(spans(&scl[..19]), [12; 18]);
    let sda = transitions(&mcu, "P1.7");
    assert_eq!(spans(&[sda[0], scl[0]]), [12], "the START's hold");
    assert_eq!(decoded(&mcu), ["S", "40-", "P"]);
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// UCNACKIFG with UCNACKIE requests the receive interrupt, vector 23, which
/// I2C mode gives USCI_B0's state changes. SLAU144K section 17.3.7.4,
/// SLAS735J table 5.
#[test]
fn ucnackifg_requests_the_receive_interrupt() {
    let mut mcu = board(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x0f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #10, &0x006a
         mov #0x20, &0x011a
         bic.b #0x01, &0x0069
         mov.b #0x08, &0x006c
         eint
         bis.b #0x12, &0x0069
         jmp .
     isr:
         mov #1, r5
         bic.b #0x08, &0x006d
         bis.b #0x04, &0x0069
         reti
         .section .vectors, \"a\"
         .space 2 * 23
         .word isr"
    ));
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!(r(&mcu, 5), 1);
    assert_eq!(decoded(&mcu), ["S", "40-", "P"]);
}

/// In I2C mode UCB0RXIFG requests the transmit interrupt, vector 22. The
/// PCF8574's port is high after power-on. SLAU144K section 17.3.7.4,
/// SLAS735J table 5.
#[test]
fn ucb0rxifg_requests_the_transmit_interrupt_in_i2c_mode() {
    let mut mcu = board(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x0f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #10, &0x006a
         mov #0x20, &0x011a
         bic.b #0x01, &0x0069
         bis.b #0x04, &0x0001
         eint
         bis.b #0x02, &0x0069
     started:
         bit.b #0x02, &0x0069
         jnz started
         bis.b #0x04, &0x0069
         jmp .
     isr:
         mov.b &0x006e, r5
         reti
         .section .vectors, \"a\"
         .space 2 * 22
         .word isr"
    ));
    with_pcf8574(&mut mcu);
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!(r(&mcu, 5), 0xFF);
}

/// With UCSLA10 set the address is 11110b and its two MSBs with R/W, then
/// its other eight bits, and a receiver sends the first byte again with
/// R/W set after a repeated START. UCTXSTT clears after the last of them is
/// acknowledged. UCBRx = 24 makes SCL 41.7 kHz, below what SLAZ440K
/// USCI35 rules out for a repeated START. SLAU144K section 17.3.4.2.3,
/// figure 17-14.
#[test]
fn a_10_bit_address_takes_two_bytes_and_a_receiver_a_repeated_start() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x4f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #24, &0x006a
         mov #0x2c5, &0x011a
         bic.b #0x01, &0x0069
         bis.b #0x12, &0x0069
     ready:
         bit.b #0x08, &0x0003
         jz ready
         mov.b #0x3c, &0x006f
     moved:
         bit.b #0x02, &0x0069
         jnz moved
     loaded:
         bit.b #0x08, &0x0003
         jz loaded
         bis.b #0x04, &0x0069
     stop:
         bit.b #0x04, &0x0069
         jnz stop
         bic.b #0x10, &0x0069
         bis.b #0x02, &0x0069
     started:
         bit.b #0x02, &0x0069
         jnz started
         bis.b #0x04, &0x0069
     stopped:
         bit.b #0x04, &0x0069
         jnz stopped
         jmp ."
    ));
    with_acknowledger(&mut mcu);
    run_to(&mut mcu, Time::from_ms(5));
    let expected = ["S", "F4+", "C5+", "3C+", "P", "S", "F4+", "C5+", "S", "F5+"];
    assert_eq!(decoded(&mcu)[..10], expected);
}

/// With UCMM set, a master that lets SDA go for a 1 and finds it low has
/// lost arbitration: UCALIFG is set, UCMST is cleared and it lets the bus
/// go. SLAU144K section 17.3.4.2.4, table 17-1.
#[test]
fn a_master_that_finds_sda_low_for_a_1_loses_arbitration() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x2f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #10, &0x006a
         mov #0x7f, &0x011a
         bic.b #0x01, &0x0069
         bis.b #0x12, &0x0069
     lost:
         bit.b #0x01, &0x006d
         jz lost
         mov.b &0x0068, r5
         mov.b &0x006d, r6
         jmp ."
    ));
    let (scl, sda) = (mcu.pad("P1.6").unwrap(), mcu.pad("P1.7").unwrap());
    let mut bench = mcu.sim.build_component("other master", None).on(mcu.rails);
    let other = bench.add_driver(sda, Electrical::PLACEHOLDER);
    bench.spawn(move |cx| async move {
        while cx.level(scl) != Level::Low {
            cx.changed(scl).await;
        }
        cx.delay(Time::from_us(1)).await;
        cx.drive(other, Drive::Low);
    });
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x27, 0x11));
    assert_eq!(mcu.nets().level(scl), Level::High, "let go");
}

/// A slave that holds SCL low stretches the master's clock: the high half
/// counts from when SCL is high. SLAU144K sections 17.3.5 and 17.3.5.1,
/// figure 17-16.
#[test]
fn a_slave_that_holds_scl_low_stretches_the_masters_clock() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x0f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #10, &0x006a
         mov #0x20, &0x011a
         bic.b #0x01, &0x0069
         bis.b #0x12, &0x0069
         jmp ."
    ));
    let scl = mcu.pad("P1.6").unwrap();
    let mut bench = mcu.sim.build_component("slow slave", None).on(mcu.rails);
    let holder = bench.add_driver(scl, Electrical::PLACEHOLDER);
    bench.spawn(move |cx| async move {
        while cx.level(scl) != Level::Low {
            cx.changed(scl).await;
        }
        cx.drive(holder, Drive::Low);
        cx.delay(Time::from_us(50)).await;
        cx.drive(holder, Drive::HighZ);
    });
    run_to(&mut mcu, Time::from_ms(1));
    let transitions = transitions(&mcu, "P1.6");
    assert_eq!(spans(&transitions[..4]), [50, 5, 5]);
}

// ---- slave ----

/// With UCA10 set the slave's address is 10 bits: 11110b, its two MSBs and
/// R/W, then its other eight bits, after which it is a receiver. SLAU144K
/// section 17.3.4.1.3, figure 17-11.
#[test]
fn a_10_bit_slave_receives_after_both_bytes_of_its_address() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x87, &0x0068
         mov #0x2c5, &0x0118
         bic.b #0x01, &0x0069
     first:
         bit.b #0x04, &0x0003
         jz first
         mov.b &0x006e, r5
         jmp ."
    ));
    let acks = controlled(&mut mcu, |bus| async move {
        bus.start().await;
        let acks = [bus.send(0xF4).await, bus.send(0xC5).await, bus.send(0x77).await];
        bus.stop().await;
        acks
    });
    assert_eq!(acks, [true; 3]);
    assert_eq!(r(&mcu, 5), 0x77);
}

/// With UCGCEN set the slave answers the general call, address 0, as a
/// receiver, which sets UCGC. Without it, it does not. SLAU144K section
/// 17.3.4.1, figure 17-10.
#[test]
fn ucgcen_makes_the_slave_answer_the_general_call() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x07, &0x0068
         mov #0x8048, &0x0118
         bic.b #0x01, &0x0069
     first:
         bit.b #0x04, &0x0003
         jz first
         mov.b &0x006d, r6
         mov.b &0x006e, r5
         jmp ."
    ));
    let acks = controlled(&mut mcu, |bus| async move {
        bus.start().await;
        let acks = [bus.send(0x00).await, bus.send(0x06).await];
        bus.stop().await;
        acks
    });
    assert_eq!(acks, [true; 2]);
    assert_eq!((r(&mcu, 5), r(&mcu, 6) & 0x20), (0x06, 0x20));

    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x07, &0x0068
         mov #0x48, &0x0118
         bic.b #0x01, &0x0069
         jmp ."
    ));
    let ack = controlled(&mut mcu, |bus| async move {
        bus.start().await;
        let ack = bus.send(0x00).await;
        bus.stop().await;
        ack
    });
    assert!(!ack);
}

/// A slave at its own address 48h acknowledges the address and each
/// character, which sets UCB0RXIFG, and the STOP sets UCSTPIFG and clears
/// UCSTTIFG. SLAU144K section 17.3.4.1.2, table 17-1.
#[test]
fn a_slave_receives_what_the_master_sends() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x07, &0x0068
         mov #0x48, &0x0118
         bic.b #0x01, &0x0069
     first:
         bit.b #0x04, &0x0003
         jz first
         mov.b &0x006e, r5
     second:
         bit.b #0x04, &0x0003
         jz second
         mov.b &0x006e, r6
     stop:
         bit.b #0x04, &0x006d
         jz stop
         mov.b &0x006d, r7
         jmp ."
    ));
    let acks = controlled(&mut mcu, |bus| async move {
        bus.start().await;
        let acks = [bus.send(0x90).await, bus.send(0x12).await, bus.send(0x34).await];
        bus.stop().await;
        bus.wait().await;
        acks
    });
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(acks, [true; 3]);
    assert_eq!((r(&mcu, 5), r(&mcu, 6), r(&mcu, 7)), (0x12, 0x34, 0x04));
}

/// A character that ends while UCB0RXBUF has not been read waits with SCL
/// held low until it is: "the bus is stalled by holding SCL low". SLAU144K
/// section 17.3.4.1.2.
#[test]
fn a_slave_holds_scl_low_until_ucbxrxbuf_is_read() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x07, &0x0068
         mov #0x48, &0x0118
         bic.b #0x01, &0x0069
         mov #300, r8
     delay:
         dec r8
         jnz delay
         mov.b &0x006e, r5
     second:
         bit.b #0x04, &0x0003
         jz second
         mov.b &0x006e, r6
         jmp ."
    ));
    let acks = controlled(&mut mcu, |bus| async move {
        bus.start().await;
        let acks = [bus.send(0x90).await, bus.send(0x12).await, bus.send(0x34).await];
        bus.stop().await;
        acks
    });
    assert_eq!(acks, [true; 3]);
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x12, 0x34));
    let longest = spans(&transitions(&mcu, "P1.6")).into_iter().max();
    assert!(longest.is_some_and(|us| us > 300), "{longest:?}");
}

/// UCTXNACK answers the next character with a NACK and clears itself.
/// SLAU144K section 17.3.4.1.2, table 17-4.
#[test]
fn uctxnack_answers_the_next_character_with_a_nack() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x07, &0x0068
         mov #0x48, &0x0118
         bic.b #0x01, &0x0069
     first:
         bit.b #0x04, &0x0003
         jz first
         mov.b &0x006e, r5
         bis.b #0x08, &0x0069
     second:
         bit.b #0x04, &0x0003
         jz second
         mov.b &0x006e, r6
     stop:
         bit.b #0x04, &0x006d
         jz stop
         mov.b &0x0069, r7
         jmp ."
    ));
    let acks = controlled(&mut mcu, |bus| async move {
        bus.start().await;
        let acks = [bus.send(0x90).await, bus.send(0x12).await, bus.send(0x34).await];
        bus.stop().await;
        bus.wait().await;
        acks
    });
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(acks, [true, true, false]);
    assert_eq!((r(&mcu, 5), r(&mcu, 6), r(&mcu, 7)), (0x12, 0x34, 0x00));
}

/// Addressed with R/W set, the slave sets UCTR and UCB0TXIFG and holds SCL
/// low until UCB0TXBUF is written, then acknowledges and sends each
/// character as the master asks for it. SLAU144K section 17.3.4.1.1.
#[test]
fn a_slave_sends_what_the_master_asks_for() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x07, &0x0068
         mov #0x48, &0x0118
         bic.b #0x01, &0x0069
     addressed:
         bit.b #0x02, &0x006d
         jz addressed
         mov.b &0x0069, r7
         mov #data, r4
     next:
         bit.b #0x08, &0x0003
         jz next
         mov.b @r4+, &0x006f
         jmp next
     data:
         .byte 0xa5, 0x5a, 0xff, 0xff"
    ));
    let bytes = controlled(&mut mcu, |bus| async move {
        bus.start().await;
        assert!(bus.send(0x91).await, "the address acknowledged");
        bus.receive_all(2).await
    });
    assert_eq!(bytes, [0xA5, 0x5A]);
    assert_eq!(r(&mcu, 7) & 0x10, 0x10, "UCTR");
}

/// SLAU144K section 17.3.4.1.1 says that the slave transmitter's
/// acknowledge of its address clears UCSTTIFG, and figure 17-9 that the
/// STOP does: a read of UCB0STAT in between is a finding.
#[test]
fn reading_ucsttifg_after_a_slave_transmitter_acknowledged_is_a_finding() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x07, &0x0068
         mov #0x48, &0x0118
         bic.b #0x01, &0x0069
     addressed:
         bit.b #0x02, &0x006d
         jz addressed
         mov.b #0xa5, &0x006f
         mov.b &0x006d, r5
         jmp ."
    ));
    let pins = bus::Pins { scl: mcu.pad("P1.6").unwrap(), sda: mcu.pad("P1.7").unwrap() };
    let mut bench = mcu.sim.build_component("controller", None).on(mcu.rails);
    let controller = Controller::on(&mut bench, pins);
    bench.spawn(move |cx| async move {
        cx.delay(Time::from_us(200)).await;
        controller.start().await;
        controller.send(0x91).await;
    });
    assert_eq!(finding(&mut mcu, Time::from_ms(1)), FindingKind::UndefinedRegister);
}

// ---- reset and faults ----

/// Section 17.3.1 says that setting UCSWRST in I2C mode clears UCB0TXIFG,
/// and section 17.3.7.1 that it sets it: a read of IFG2 after is a
/// finding.
#[test]
fn reading_ucb0txifg_after_ucswrst_in_i2c_mode_is_a_finding() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x07, &0x0068
         bic.b #0x01, &0x0069
         bis.b #0x01, &0x0069
         mov.b &0x0003, r5
         jmp ."
    ));
    assert_eq!(finding(&mut mcu, Time::from_ms(1)), FindingKind::UndefinedRegister);
}

/// Selecting I2C mode in reset sets UCB0TXIFG, "set when UCSWRST = 1 and the
/// I2C mode is selected", and UCB0CTL0 reads back what was written.
/// SLAU144K sections 17.3.7.1 and 17.4.1.
#[test]
fn selecting_i2c_mode_in_reset_sets_ucb0txifg() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bic.b #0x08, &0x0003
         mov.b #0x0f, &0x0068
         mov.b &0x0003, r5
         mov.b &0x0068, r6
         jmp ."
    ));
    run_to(&mut mcu, Time::from_us(100));
    assert_eq!((r(&mcu, 5) & 0x08, r(&mcu, 6)), (0x08, 0x0F));
}

/// The fastest bit clock is a quarter of BRCLK, an odd UCBRx does not say
/// how it shares between SCL's halves, and a slave starts as a receiver,
/// UCTR clear. SLAU144K sections 17.3.5 and 17.3.4.1.
#[test]
fn settings_that_slau144k_leaves_open_fault() {
    let undefined = |fault| matches!(fault, PeripheralFault::Undefined { .. });
    assert!(undefined(usci_fault(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x0f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #2, &0x006a
         bic.b #0x01, &0x0069
         jmp ."
    ))));
    assert!(undefined(usci_fault(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x07, &0x0068
         mov.b #0x11, &0x0069
         bic.b #0x01, &0x0069
         jmp ."
    ))));
    let odd = usci_fault(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x0f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #11, &0x006a
         bic.b #0x01, &0x0069
         jmp ."
    ));
    assert!(matches!(odd, PeripheralFault::Unmodelled { .. }), "{odd:?}");
}

/// The module follows the bus at the pins its port gives it, so clearing
/// UCSWRST before the port gives them is not modelled.
#[test]
fn clearing_ucswrst_before_the_port_gives_the_pins_faults() {
    let fault = usci_fault(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x07, &0x0068
         bic.b #0x01, &0x0069
         jmp ."
    ));
    assert!(matches!(fault, PeripheralFault::Unmodelled { .. }), "{fault:?}");
}

// ---- errata ----

/// A target on the bus that answers the bytes after a START with `acks`.
fn with_target(mcu: &mut Standalone, acks: &'static [bool]) {
    with_target_on(mcu, LINES, acks);
}

/// A target on the bus on the pins `lines` that answers the bytes after a
/// START with `acks`.
pub(crate) fn with_target_on<C: Core>(
    mcu: &mut Chip<C>,
    lines: (&str, &str),
    acks: &'static [bool],
) {
    let pins = bus::Pins { scl: mcu.pad(lines.0).unwrap(), sda: mcu.pad(lines.1).unwrap() };
    let mut bench = mcu.sim.build_component("target", None).on(mcu.rails);
    let timing = bus::Timing::FAST_MODE;
    let mut target = Target::new(&mut bench, pins, timing, &LABELS, Electrical::PLACEHOLDER);
    bench.spawn(move |_| async move {
        target.start().await;
        for &ack in acks {
            if target.receive().await.is_err() || target.respond(ack).await.is_err() {
                return;
            }
        }
    });
}

/// A bench controller of the bus that runs `script` from 200 µs.
fn with_controller<F>(mcu: &mut Standalone, script: impl FnOnce(Controller) -> F)
where
    F: Future<Output = ()> + Send + 'static,
{
    with_controller_on(mcu, (LINES, Time::from_us(200)), script);
}

/// A bench controller of the bus on the pins `lines` that runs `script`
/// from `from`.
pub(crate) fn with_controller_on<C: Core, F>(
    mcu: &mut Chip<C>,
    (lines, from): ((&str, &str), Time),
    script: impl FnOnce(Controller) -> F,
) where
    F: Future<Output = ()> + Send + 'static,
{
    let pins = bus::Pins { scl: mcu.pad(lines.0).unwrap(), sda: mcu.pad(lines.1).unwrap() };
    let mut bench = mcu.sim.build_component("controller", None).on(mcu.rails);
    let future = script(Controller::on(&mut bench, pins));
    bench.spawn(move |cx| async move {
        cx.delay(from).await;
        future.await;
    });
}

/// USCI_B0's fault that `mcu` stops with by `time`.
fn usci_fault_by(mcu: &mut Standalone, time: Time) -> PeripheralFault {
    let fault = of_u1(mcu.advance_to(time).unwrap_err());
    let ComponentFault::Peripheral { peripheral, fault } = fault else { panic!("{fault:?}") };
    assert_eq!(peripheral, "USCI_B0", "{fault:?}");
    fault
}

/// Whether `fault` is undefined by SLAZ440K `advisory`.
fn by_erratum(fault: &PeripheralFault, advisory: &str) -> bool {
    matches!(fault, PeripheralFault::Undefined { what } if what.contains(advisory))
}

/// "When the USCI_B module is configured as an I2C master transmitter the
/// TXIFG is not reset after a NACK is received if the master is configured
/// to send a restart (UCTXSTT=1 & UCTXSTP=0)": UCTXSTT is set while 3Ch
/// goes out, and UCB0TXIFG is still set after its NACK. SLAZ440K USCI25.
#[test]
fn ucb0txifg_stays_set_at_a_nack_with_a_restart_to_come() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x0f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #10, &0x006a
         mov #0x20, &0x011a
         bic.b #0x01, &0x0069
         bis.b #0x12, &0x0069
     ready:
         bit.b #0x08, &0x0003
         jz ready
         mov.b #0x3c, &0x006f
     moved:
         bit.b #0x02, &0x0069
         jnz moved
     loaded:
         bit.b #0x08, &0x0003
         jz loaded
         bis.b #0x02, &0x0069
     nack:
         bit.b #0x08, &0x006d
         jz nack
         mov.b &0x0003, r5
         bis.b #0x04, &0x0069
     stop:
         bit.b #0x04, &0x0069
         jnz stop
         jmp ."
    ));
    with_target(&mut mcu, &[true, false]);
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!(r(&mcu, 5) & 0x08, 0x08);
    assert_eq!(decoded(&mcu), ["S", "40+", "3C-", "P"]);
}

/// SLAU144K says a NACK of the address clears UCB0TXIFG, and SLAZ440K
/// USCI25 that a NACK with UCTXSTT set and UCTXSTP clear does not, as at the
/// address: a read of IFG2 then is a finding. SLAU144K section 17.3.4.2.1.
#[test]
fn reading_ucb0txifg_after_a_nack_of_the_address_is_a_finding() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x0f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #10, &0x006a
         mov #0x20, &0x011a
         bic.b #0x01, &0x0069
         bis.b #0x12, &0x0069
     nack:
         bit.b #0x08, &0x006d
         jz nack
         mov.b &0x0003, r5
         jmp ."
    ));
    assert_eq!(finding(&mut mcu, Time::from_ms(1)), FindingKind::UndefinedRegister);
}

/// "In I2C master mode, the setup and hold times for a (repeated) START
/// [...] can be violated if SCL clock frequency is greater than 50kHz in
/// standard mode (100kbps)", and the workaround is to keep SCL below 50 kHz
/// "If using repeated start": the 10-bit receiver's repeated START at 100 kHz
/// is a finding. SLAZ440K USCI35.
#[test]
fn a_repeated_start_above_50_khz_is_a_finding() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x4f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #10, &0x006a
         mov #0x2c5, &0x011a
         bic.b #0x01, &0x0069
         bis.b #0x02, &0x0069
         jmp ."
    ));
    with_acknowledger(&mut mcu);
    assert_eq!(finding(&mut mcu, Time::from_ms(1)), FindingKind::SetupTime);
}

/// A 10-bit master receiver whose second address byte gets a NACK, and that
/// then makes a repeated START: "the second address byte is not sent,
/// instead the Master incorrectly starts to receive data". SLAZ440K
/// USCI22.
#[test]
fn a_repeated_start_after_a_nack_of_a_10_bit_receiver_s_second_byte_faults() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x4f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #24, &0x006a
         mov #0x2c5, &0x011a
         bic.b #0x01, &0x0069
         bis.b #0x02, &0x0069
     nack:
         bit.b #0x08, &0x006d
         jz nack
         bis.b #0x02, &0x0069
         jmp ."
    ));
    with_target(&mut mcu, &[true, false]);
    assert!(by_erratum(&usci_fault_by(&mut mcu, Time::from_ms(2)), "USCI22"));
}

/// "If the UCTXSTT bit is set during a running I2C transaction, the USCI
/// module waits and issues the start condition on bus release causing the
/// violation" of tBUF. SLAZ440K USCI26.
#[test]
fn uctxstt_while_another_device_has_the_bus_faults() {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x0f, &0x0068
         mov.b #0x81, &0x0069
         mov.b #10, &0x006a
         mov #0x20, &0x011a
         bic.b #0x01, &0x0069
     busy:
         bit.b #0x10, &0x006d
         jz busy
         bis.b #0x12, &0x0069
         jmp ."
    ));
    with_controller(&mut mcu, |bus| async move {
        bus.start().await;
        bus.send(0x50).await;
        bus.stop().await;
    });
    assert!(by_erratum(&usci_fault_by(&mut mcu, Time::from_ms(1)), "USCI26"));
}

/// A slave receiver that reads UCB0RXBUF 300 µs after its first character
/// came, while the controller holds the next in its 7th bit or its 4th.
fn reads_rxbuf_in_bit(bits: usize) -> Standalone {
    let mut mcu = board(msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x07, &0x0068
         mov #0x48, &0x0118
         bic.b #0x01, &0x0069
     first:
         bit.b #0x04, &0x0003
         jz first
         mov #100, r4
     wait:
         dec r4
         jnz wait
         mov.b &0x006e, r5
         jmp ."
    ));
    with_controller(&mut mcu, move |bus| async move {
        bus.start().await;
        bus.send(0x90).await;
        bus.send(0x12).await;
        for _ in 0..bits {
            bus.clock(false).await;
        }
        bus.cx.delay(Time::from_ms(1)).await;
    });
    mcu
}

/// "If the receive buffer has not been cleared of its contents by reading
/// the UCBxRXBUF register while the 7th bit of the following data byte is
/// being received, an error condition may occur on the I2C bus", and
/// "If the receive buffer is read outside of this window (before or after),
/// then the error condition will not occur." SLAZ440K USCI30.
#[test]
fn reading_ucbxrxbuf_during_the_7th_bit_of_the_next_character_faults() {
    let mut mcu = reads_rxbuf_in_bit(6);
    assert!(by_erratum(&usci_fault_by(&mut mcu, Time::from_ms(1)), "USCI30"));
    let mut mcu = reads_rxbuf_in_bit(3);
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!(r(&mcu, 5), 0x12);
}

/// A master transmitter with `ctl0` in UCB0CTL0 that sends the address 7Fh
/// and never writes UCB0TXBUF, and a slave that holds SCL low through the
/// acknowledge, with SDA left high for a NACK, then pulls SDA low for an ACK
/// 20 µs on, after the master has let SCL go, and lets SCL go 2 µs later.
fn late_ack(ctl0: u8) -> Standalone {
    let program = match ctl0 {
        0x2f => msp430_asm!(
            "mov #0x5a80, &0x0120
             bis.b #0xc0, &0x0026
             bis.b #0xc0, &0x0041
             mov.b #0x2f, &0x0068
             mov.b #0x81, &0x0069
             mov.b #10, &0x006a
             mov #0x7f, &0x011a
             bic.b #0x01, &0x0069
             bis.b #0x12, &0x0069
             jmp ."
        ),
        _ => msp430_asm!(
            "mov #0x5a80, &0x0120
             bis.b #0xc0, &0x0026
             bis.b #0xc0, &0x0041
             mov.b #0x0f, &0x0068
             mov.b #0x81, &0x0069
             mov.b #10, &0x006a
             mov #0x7f, &0x011a
             bic.b #0x01, &0x0069
             bis.b #0x12, &0x0069
             jmp ."
        ),
    };
    let mut mcu = board(program);
    let (scl, sda) = (mcu.pad("P1.6").unwrap(), mcu.pad("P1.7").unwrap());
    let mut bench = mcu.sim.build_component("stretching slave", None).on(mcu.rails);
    let hold = bench.add_driver(scl, Electrical::PLACEHOLDER);
    let answer = bench.add_driver(sda, Electrical::PLACEHOLDER);
    bench.spawn(move |cx| async move {
        // Wait until SCL is `$high`, from the other level.
        macro_rules! edge {
            ($high:expr) => {
                while (cx.level(scl) == Level::High) == $high {
                    cx.changed(scl).await;
                }
                while (cx.level(scl) == Level::High) != $high {
                    cx.changed(scl).await;
                }
            };
        }
        while cx.level(sda) != Level::Low {
            cx.changed(sda).await;
        }
        for _ in 0..8 {
            edge!(true);
        }
        edge!(false);
        cx.drive(hold, Drive::Low);
        cx.delay(Time::from_us(20)).await;
        cx.drive(answer, Drive::Low);
        cx.delay(Time::from_us(2)).await;
        cx.drive(hold, Drive::HighZ);
        edge!(false);
        cx.delay(Time::from_us(1)).await;
        cx.drive(answer, Drive::HighZ);
    });
    mcu
}

/// SLAZ440K USCI20: a master transmitter with UCMM set "can cause
/// unpredictable bus behavior" when the slave stretches "the SCL low phase
/// of an ACK period while outputting NACK", "drives ACK on SDA after the
/// USCI has already released SCL", and "the transmit buffer has not been
/// loaded" in time. That is undefined.
#[test]
fn a_late_ack_to_a_multi_master_transmitter_waiting_for_ucb0txbuf_is_undefined() {
    let mut mcu = late_ack(0x2f);
    assert!(by_erratum(&usci_fault_by(&mut mcu, Time::from_ms(1)), "USCI20"));
}

/// Without UCMM the late ACK is only a stretched clock: the master takes
/// the ACK and waits for UCB0TXBUF with SCL low. SLAU144K section
/// 17.3.4.2.1.
#[test]
fn a_late_ack_without_ucmm_is_a_stretched_acknowledge() {
    let mut mcu = late_ack(0x0f);
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!(decoded(&mcu), ["S", "FE+"]);
    assert_eq!(mcu.nets().level(mcu.pad("P1.6").unwrap()), Level::Low);
}

/// A slave at 48h with UCSTPIE and GIE set, whose handler clears
/// UCSTPIFG and counts in R5, and a controller that addresses it, makes a
/// STOP, and a START again `gap` after it.
fn stop_then_start(gap: Time) -> Standalone {
    let mcu = board(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x07, &0x0068
         mov #0x48, &0x0118
         bic.b #0x01, &0x0069
         mov.b #0x04, &0x006c
         clr r5
         eint
         jmp .
     isr:
         bic.b #0x04, &0x006d
         inc r5
         reti
         .section .vectors, \"a\"
         .space 2 * 23
         .word isr"
    ));
    stop_then_start_on(mcu, gap)
}

/// `mcu` with a controller that addresses its slave at 48h, makes a STOP,
/// and a START again `gap` after it.
fn stop_then_start_on(mut mcu: Standalone, gap: Time) -> Standalone {
    with_controller(&mut mcu, move |bus| async move {
        bus.start().await;
        bus.send(0x90).await;
        bus.stop().await;
        bus.cx.delay(gap).await;
        Controller { quarter: Time::from_ns(500), ..bus }.start().await;
        bus.stop().await;
    });
    mcu
}

/// SLAZ440K USCI29: "A pending UCSTPIFG, UCSTTIFG, or UCNACKIFG interrupt
/// request is cleared by a following Start condition", and if that comes
/// "within a critical time window (~6 CPU clock cycles) after a USCI
/// interrupt request occurs and before the interrupt servicing is
/// initiated" the device calls TRAPINT. A START 3.5 µs after the STOP comes
/// before the core, which takes 6 cycles of 1 µs to enter a handler, can
/// start it. That is undefined.
#[test]
fn a_start_that_clears_a_pending_ucstpifg_is_undefined() {
    let mut mcu = stop_then_start(Time::ZERO);
    assert!(by_erratum(&usci_fault_by(&mut mcu, Time::from_ms(1)), "USCI29"));
}

/// A START 50 µs after the STOP comes once the handler has cleared
/// UCSTPIFG. SLAZ440K USCI29.
#[test]
fn a_start_after_the_handler_cleared_ucstpifg_is_no_usci29() {
    let mut mcu = stop_then_start(Time::from_us(50));
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!(r(&mcu, 5), 2);
}

/// A START that clears UCSTPIFG after the core entered its handler, which
/// leaves it set, is no USCI29: the core has taken the request. SLAZ440K
/// USCI29.
#[test]
fn a_start_after_the_handler_was_entered_is_no_usci29() {
    let mcu = board(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         bis.b #0xc0, &0x0026
         bis.b #0xc0, &0x0041
         mov.b #0x07, &0x0068
         mov #0x48, &0x0118
         bic.b #0x01, &0x0069
         mov.b #0x04, &0x006c
         clr r5
         eint
         jmp .
     isr:
         mov #1, r5
         reti
         .section .vectors, \"a\"
         .space 2 * 23
         .word isr"
    ));
    let mut mcu = stop_then_start_on(mcu, Time::from_us(50));
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!(r(&mcu, 5), 1);
}

/// A master between transfers goes on with the new BRCLK, and one that takes
/// SCL above SLAS735J's fSCL of 400 kHz is undefined, as at the release from
/// reset: UCBRx = 10 makes 100 kHz of SMCLK at 1 MHz, and 1.6 MHz once the
/// firmware sets the DCO to its 16 MHz calibration, SLAU144K section 24.2.1.
#[test]
fn a_change_of_brclk_that_takes_scl_above_fscl_is_undefined() {
    let config = config().calibrated(Calibrated::Mhz16, 0x8F, 0x95, 16_000_000);
    let mut mcu = pulled_up(built(
        config,
        msp430_asm!(
            "mov #0x5a80, &0x0120
             bis.b #0xc0, &0x0026
             bis.b #0xc0, &0x0041
             mov.b #0x0f, &0x0068
             mov.b #0x81, &0x0069
             mov.b #10, &0x006a
             bic.b #0x01, &0x0069
             clr.b &0x0056
             mov.b &0x10f9, &0x0057
             mov.b &0x10f8, &0x0056
             jmp ."
        ),
    ));
    let ComponentFault::Peripheral { peripheral, fault } =
        of_u1(mcu.advance_to(Time::from_ms(1)).unwrap_err())
    else {
        panic!("not a peripheral's");
    };
    assert_eq!(peripheral, "USCI_B0");
    let what = "an SCL above SLAS735J's fSCL of 400 kHz";
    assert_eq!(fault, PeripheralFault::Undefined { what });
}
