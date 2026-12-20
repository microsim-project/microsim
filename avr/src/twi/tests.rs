//! The TWI at its pins, as master, on an ATmega328P at 16 MHz.
//!
//! SCL is PC5 and SDA PC4 (DS40002061B table 14-6). A target on the bus,
//! from `microsim-logic`, checks Standard-mode's timing and logs what it
//! sees. The sections cited are DS40002061B's.

use super::{TWEA, TWEN, TWINT, TWSTA, TWSTO, TWWC, status};
use crate::ComponentFault;
use crate::atmega328p::{Standalone, Stop};
use crate::testing::{in_atmega328p, in_peripheral, load_elf};
use microsim_asm::avr_asm;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Fault, FindingKind, PeripheralFault};
use microsim_logic::i2c::{self, Interrupted, Labels, Target, Timing};
use std::sync::{Arc, Mutex};

const CYCLE_PS: u64 = 62_500;

fn cycle(n: u64) -> Time {
    Time::from_ps(n * CYCLE_PS)
}

/// The target's address.
const ADDRESS: u8 = 0x50;

/// A write to the target, as master transmitter. TWBR is r26, TWSR r27,
/// PORTC r28, SLA+W r24 and the data byte r25. The status codes go to r20 to
/// r22, and TWCR once the STOP is done to r23.
const WRITE: &[u8] = avr_asm!(
    "
        sts TWBR, r26
        sts TWSR, r27
        out PORTC, r28
        ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
        rcall twi
        mov r20, r17
        sts TWDR, r24
        ldi r16, (1 << TWINT) | (1 << TWEN)
        rcall twi
        mov r21, r17
        sts TWDR, r25
        ldi r16, (1 << TWINT) | (1 << TWEN)
        rcall twi
        mov r22, r17
        ldi r16, (1 << TWINT) | (1 << TWSTO) | (1 << TWEN)
        sts TWCR, r16
    1:  lds r23, TWCR
        sbrc r23, TWSTO
        rjmp 1b
    done:
        rjmp done

    twi:
        sts TWCR, r16
    1:  lds r16, TWCR
        sbrs r16, TWINT
        rjmp 1b
        lds r17, TWSR
        andi r17, 0xF8
        ret
    "
);

/// A read of two bytes from the target, as master receiver, acknowledging
/// the first and not the second, at 100 kHz. The status codes go to r20 to
/// r23, and the bytes to r2 and r3.
const READ: &[u8] = avr_asm!(
    "
        ldi r16, 72
        sts TWBR, r16
        ldi r16, (1 << PORTC4) | (1 << PORTC5)
        out PORTC, r16
        ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
        rcall twi
        mov r20, r17
        ldi r16, 0xA1           ; SLA+R, 0x50
        sts TWDR, r16
        ldi r16, (1 << TWINT) | (1 << TWEN)
        rcall twi
        mov r21, r17
        ldi r16, (1 << TWINT) | (1 << TWEA) | (1 << TWEN)
        rcall twi
        mov r22, r17
        lds r2, TWDR
        ldi r16, (1 << TWINT) | (1 << TWEN)
        rcall twi
        mov r23, r17
        lds r3, TWDR
        ldi r16, (1 << TWINT) | (1 << TWSTO) | (1 << TWEN)
        sts TWCR, r16
    done:
        rjmp done

    twi:
        sts TWCR, r16
    1:  lds r16, TWCR
        sbrs r16, TWINT
        rjmp 1b
        lds r17, TWSR
        andi r17, 0xF8
        ret
    "
);

/// What the target saw.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Event {
    Address(u8),
    Took(u8),
    Gave(u8, bool),
}

type Log = Arc<Mutex<Vec<Event>>>;

static LABELS: Labels = Labels {
    scl: "target SCL",
    sda: "target SDA",
    clock_period: "target fSCL, SCL period",
    clock_high: "target tHIGH, SCL high",
    clock_low: "target tLOW, SCL low",
    start_hold: "target tHD;STA, START hold",
    start_setup: "target tSU;STA, repeated START set-up",
    data_setup: "target tSU;DAT, data set-up",
    stop_setup: "target tSU;STO, STOP set-up",
    bus_free: "target tBUF, bus free",
};

fn bus(mcu: &Standalone) -> i2c::Pins {
    i2c::Pins { scl: mcu.pin("PC5").unwrap(), sda: mcu.pin("PC4").unwrap() }
}

/// A Standard-mode target at [`ADDRESS`] that acknowledges each byte
/// written to it and sends `replies` in turn when read. Returns its log.
fn target(mcu: &mut Standalone, replies: &[u8]) -> Log {
    let log = Log::default();
    let pins = bus(mcu);
    let rails = mcu.rails;
    let u2 = mcu.sim.add_component("U2", Some("I2C target"));
    mcu.sim.set_rails(u2, rails);
    let mut sim = mcu.sim.build(u2);
    let mut bus =
        Target::new(&mut sim, pins, Timing::STANDARD_MODE, &LABELS, Electrical::PLACEHOLDER);
    let replies = replies.to_vec();
    let logged = Arc::clone(&log);
    sim.spawn(move |_| async move {
        let mut next = 0;
        loop {
            bus.start().await;
            let _ = transfer(&mut bus, &replies, &mut next, &logged).await;
        }
    });
    log
}

async fn transfer(
    bus: &mut Target,
    replies: &[u8],
    next: &mut usize,
    log: &Log,
) -> Result<(), Interrupted> {
    let push = |event| log.lock().unwrap().push(event);
    let address = bus.receive().await?;
    push(Event::Address(address));
    if address >> 1 != ADDRESS {
        return bus.respond(false).await;
    }
    bus.respond(true).await?;
    if address & 1 == 0 {
        loop {
            let byte = bus.receive().await?;
            push(Event::Took(byte));
            bus.respond(true).await?;
        }
    }
    loop {
        let byte = replies[*next % replies.len()];
        *next += 1;
        let acknowledged = bus.send(byte).await?;
        push(Event::Gave(byte, acknowledged));
        if !acknowledged {
            return Ok(());
        }
    }
}

/// A chip with [`WRITE`] at 100 kHz, with the pull-ups on, writing `data` to
/// `address`.
fn write(address: u8, data: u8) -> Standalone {
    let mut mcu = load_elf(WRITE);
    // TWBR 72 and a prescaler of 1: 16 + 2 × 72 = 160 cycles, 100 kHz.
    mcu.cpu.r[24..=28].copy_from_slice(&[address << 1, data, 72, 0, 0x30]);
    mcu
}

/// A driver of the bench on `net`, letting it go from the start.
fn bench(mcu: &mut Standalone, net: NetId) -> DriverId {
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let driver = mcu.nets_mut().add_driver(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::HighZ);
    driver
}

/// The times `net` changed to `level`.
fn times(mcu: &Standalone, net: NetId, level: Level) -> Vec<Time> {
    let history = mcu.nets().history(net);
    history.iter().filter(|&&(_, l)| l == level).map(|&(time, _)| time).collect()
}

fn twi_fault(fault: PeripheralFault) -> Result<Stop, Fault> {
    Err(in_atmega328p(in_peripheral("TWI", fault)))
}

/// A run that stops with a finding: its kind.
fn finding(run: &Result<Stop, Fault>) -> FindingKind {
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, .. }, .. }) = run else {
        panic!("not a finding: {run:?}");
    };
    *kind
}

// ---- master transmitter ----

/// A START, SLA+W, a data byte and a STOP, with the status codes of table
/// 22-2 after each, meet Standard-mode's timing at 100 kHz.
///
/// Section 22.7.1: "After a START condition has been transmitted, the TWINT
/// Flag is set by hardware, and the status code in TWSR will be 0x08", then
/// 0x18 for SLA+W acknowledged and 0x28 for data acknowledged (table 22-2).
/// "When the STOP condition is executed on the bus, the TWSTO bit is
/// cleared automatically" (section 22.9.2), and "TWINT is NOT set after a
/// STOP condition has been sent" (section 22.6).
#[test]
fn a_master_transmitter_writes_a_byte_with_the_status_codes_of_table_22_2() {
    let mut mcu = write(ADDRESS, 0x42);
    let log = target(&mut mcu, &[]);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    assert_eq!(*log.lock().unwrap(), [Event::Address(0xA0), Event::Took(0x42)]);
    let statuses = [mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[22]];
    assert_eq!(statuses, [status::START, status::MT_SLA_ACK, status::MT_DATA_ACK]);
    assert_eq!(mcu.cpu.r[23], TWEN);
    let bus = bus(&mcu);
    assert_eq!([mcu.nets().level(bus.scl), mcu.nets().level(bus.sda)], [Level::High; 2]);
}

/// SLA+W that nobody acknowledges is status 0x20, and a data byte after it
/// 0x30.
///
/// Table 22-2: 0x20, "SLA+W has been transmitted; NOT ACK has been
/// received", and 0x30, "Data byte has been transmitted; NOT ACK has been
/// received".
#[test]
fn a_master_transmitter_reports_a_nack_as_0x20_and_0x30() {
    let mut mcu = write(0x23, 0x42);
    let log = target(&mut mcu, &[]);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!(*log.lock().unwrap(), [Event::Address(0x46)]);
    let statuses = [mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[22]];
    assert_eq!(statuses, [status::START, status::MT_SLA_NACK, status::MT_DATA_NACK]);
}

/// SCL's period is 16 + 2 × TWBR × the prescaler cycles.
///
/// Section 22.5.2: "SCL frequency = CPU Clock frequency / (16 + 2(TWBR) ·
/// PrescalerValue)". Table 22-7: TWPS 0 to 3 are 1, 4, 16 and 64.
#[test]
fn twbr_and_the_prescaler_set_scls_period() {
    for (twbr, twps, period) in [(72, 0, 160), (10, 0, 36), (3, 1, 40), (1, 2, 48), (1, 3, 144)] {
        let mut mcu = write(0x23, 0x00);
        mcu.cpu.r[26..=27].copy_from_slice(&[twbr, twps]);
        assert_eq!(mcu.run(100_000), Ok(Stop::Halted), "TWBR {twbr} TWPS {twps}");
        let rises = times(&mcu, bus(&mcu).scl, Level::High);
        // The first nine clocks after the START: SLA+W and its acknowledge.
        for pair in rises[1..10].windows(2) {
            assert_eq!(pair[1] - pair[0], cycle(period), "TWBR {twbr} TWPS {twps}");
        }
    }
}

/// A slave that holds SCL low stretches the clock: SCL's high half counts
/// from when it reads high.
///
/// Section 22.5.2: "slaves may prolong the SCL low period". Section 22.4
/// has the masters' clocks synchronised by SCL's wired AND.
#[test]
fn a_slave_holding_scl_low_stretches_the_clock() {
    let mut first = write(0x23, 0x00);
    assert_eq!(first.run(100_000), Ok(Stop::Halted));
    let falls = times(&first, bus(&first).scl, Level::Low);
    let mut mcu = write(0x23, 0x00);
    let scl = bus(&mcu).scl;
    let holder = bench(&mut mcu, scl);
    // In SCL's low half after its second fall, which is in SLA+W's first
    // bit, hold it low for 300 cycles.
    let held = falls[1] + cycle(10);
    mcu.schedule_drive(holder, Drive::Low, held);
    mcu.schedule_drive(holder, Drive::HighZ, held + cycle(300));
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    let rises = times(&mcu, scl, Level::High);
    let falls = times(&mcu, scl, Level::Low);
    let rise = *rises.iter().find(|&&time| time > held).unwrap();
    assert_eq!(rise, held + cycle(300));
    let fall = *falls.iter().find(|&&time| time > rise).unwrap();
    assert_eq!(fall - rise, cycle(80));
}

/// A bus without pull-ups floats where the master lets it go, which is a
/// finding.
///
/// Section 22.5.1: the internal pull-ups "can in some systems eliminate the
/// need for external ones", which the bus needs one or the other of
/// (section 22.2.2).
#[test]
fn a_bus_without_pull_ups_is_a_finding() {
    let mut mcu = write(ADDRESS, 0x42);
    mcu.cpu.r[28] = 0;
    assert_eq!(finding(&mcu.run(100_000)), FindingKind::FloatingInput);
}

/// TWSTA and TWSTO together send a STOP and then a START, with status
/// 0x08, and clear TWSTO.
///
/// Table 22-2: "STOP condition followed by a START condition will be
/// transmitted and TWSTO Flag will be reset".
#[test]
fn twsta_with_twsto_sends_a_stop_and_then_a_start() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 72
            sts TWBR, r16
            ldi r16, (1 << PORTC4) | (1 << PORTC5)
            out PORTC, r16
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            rcall twi
            ldi r16, 0xA0
            sts TWDR, r16
            ldi r16, (1 << TWINT) | (1 << TWEN)
            rcall twi
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWSTO) | (1 << TWEN)
            rcall twi
            mov r20, r17
            lds r21, TWCR
        done:
            rjmp done

        twi:
            sts TWCR, r16
        1:  lds r16, TWCR
            sbrs r16, TWINT
            rjmp 1b
            lds r17, TWSR
            andi r17, 0xF8
            ret
        "
    ));
    target(&mut mcu, &[]);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    assert_eq!(mcu.cpu.r[20], status::START);
    // TWSTA stays set: "TWSTA must be cleared by software" (section
    // 22.9.2).
    assert_eq!(mcu.cpu.r[21], TWINT | TWSTA | TWEN);
    let bus = bus(&mcu);
    let sda_rises = times(&mcu, bus.sda, Level::High).len();
    assert!(sda_rises >= 2, "a STOP between the STARTs");
}

/// A START right after a STOP waits a half of SCL's period from it, which
/// keeps the bus free time.
///
/// Section 29.7: the TWI "meets or exceeds" table 29-14, whose tBUF, the
/// bus free time between a STOP and START, is 4.7 µs up to 100 kHz.
#[test]
fn a_start_right_after_a_stop_keeps_the_bus_free_time() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 72
            sts TWBR, r16
            ldi r16, (1 << PORTC4) | (1 << PORTC5)
            out PORTC, r16
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            rcall twi
            ldi r16, 0xA0
            sts TWDR, r16
            ldi r16, (1 << TWINT) | (1 << TWEN)
            rcall twi
            ldi r16, (1 << TWINT) | (1 << TWSTO) | (1 << TWEN)
            sts TWCR, r16
        1:  lds r16, TWCR
            sbrc r16, TWSTO
            rjmp 1b
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            rcall twi
        done:
            rjmp done

        twi:
            sts TWCR, r16
        1:  lds r16, TWCR
            sbrs r16, TWINT
            rjmp 1b
            ret
        "
    ));
    target(&mut mcu, &[]);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    let sda = bus(&mcu).sda;
    let stop = *times(&mcu, sda, Level::High).last().unwrap();
    let start = *times(&mcu, sda, Level::Low).last().unwrap();
    assert_eq!(start - stop, cycle(80));
}

// ---- master receiver ----

/// SLA+R, a byte acknowledged with TWEA set and one not acknowledged with
/// TWEA clear, with the status codes of table 22-3, and the bytes in TWDR.
///
/// Table 22-3: 0x40, "SLA+R has been transmitted; ACK has been received",
/// 0x50, "Data byte has been received; ACK has been returned", and 0x58,
/// "Data byte has been received; NOT ACK has been returned". Section
/// 22.9.4: "In Receive mode, the TWDR contains the last byte received."
#[test]
fn a_master_receiver_reads_bytes_with_the_status_codes_of_table_22_3() {
    let mut mcu = load_elf(READ);
    let log = target(&mut mcu, &[0xC3, 0x5A]);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    let statuses = [mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[22], mcu.cpu.r[23]];
    use status::*;
    assert_eq!(statuses, [START, MR_SLA_ACK, MR_DATA_ACK, MR_DATA_NACK]);
    assert_eq!([mcu.cpu.r[2], mcu.cpu.r[3]], [0xC3, 0x5A]);
    let expected = [Event::Address(0xA1), Event::Gave(0xC3, true), Event::Gave(0x5A, false)];
    assert_eq!(*log.lock().unwrap(), expected);
}

/// A repeated START after a byte written turns the master into a receiver,
/// with status 0x10.
///
/// Section 22.7.6 and figure 22-19: reading a serial EEPROM's location
/// takes SLA+W and the address, then a repeated START and SLA+R. Table
/// 22-2: 0x10, "A repeated START condition has been transmitted".
#[test]
fn a_repeated_start_turns_a_master_transmitter_into_a_receiver() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 72
            sts TWBR, r16
            ldi r16, (1 << PORTC4) | (1 << PORTC5)
            out PORTC, r16
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            rcall twi
            ldi r16, 0xA0
            sts TWDR, r16
            ldi r16, (1 << TWINT) | (1 << TWEN)
            rcall twi
            ldi r16, 0x07
            sts TWDR, r16
            ldi r16, (1 << TWINT) | (1 << TWEN)
            rcall twi
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            rcall twi
            mov r20, r17
            ldi r16, 0xA1
            sts TWDR, r16
            ldi r16, (1 << TWINT) | (1 << TWEN)
            rcall twi
            mov r21, r17
            ldi r16, (1 << TWINT) | (1 << TWEN)
            rcall twi
            mov r22, r17
            lds r2, TWDR
            ldi r16, (1 << TWINT) | (1 << TWSTO) | (1 << TWEN)
            sts TWCR, r16
        done:
            rjmp done

        twi:
            sts TWCR, r16
        1:  lds r16, TWCR
            sbrs r16, TWINT
            rjmp 1b
            lds r17, TWSR
            andi r17, 0xF8
            ret
        "
    ));
    let log = target(&mut mcu, &[0x99]);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    let statuses = [mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[22]];
    assert_eq!(statuses, [status::REPEATED_START, status::MR_SLA_ACK, status::MR_DATA_NACK]);
    assert_eq!(mcu.cpu.r[2], 0x99);
    let expected =
        [Event::Address(0xA0), Event::Took(0x07), Event::Address(0xA1), Event::Gave(0x99, false)];
    assert_eq!(*log.lock().unwrap(), expected);
}

// ---- registers ----

/// TWSR has the status from the cycle after TWINT rises, and 0xF8 while
/// TWINT is clear. The prescaler bits read back as written.
///
/// Section 22.5.5: "the TWI Interrupt Flag (TWINT) is asserted. In the next
/// clock cycle, the TWI Status Register (TWSR) is updated with a status
/// code". Section 22.7.5: 0xF8 "indicates that no relevant information is
/// available because the TWINT Flag is not set".
#[test]
fn twsr_has_the_status_from_the_cycle_after_twint_rises() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 0b10
            sts TWSR, r16
            lds r20, TWSR
            ldi r16, (1 << PORTC4) | (1 << PORTC5)
            out PORTC, r16
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            sts TWCR, r16
        1:  lds r16, TWCR
            sbrs r16, TWINT
            rjmp 1b
            lds r21, TWSR
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!([mcu.cpu.r[20], mcu.cpu.r[21]], [0xF8 | 0b10, status::START | 0b10]);
    // A program cannot read TWSR in the very cycle TWINT rises, as it
    // polls TWCR for it first: ask the registers.
    let id = mcu.chip.io.peripherals.find("TWI").unwrap();
    let twi = mcu.chip.io.peripherals.typed::<super::Twi>(id);
    let (at_rise, after) =
        twi.regs(|regs| (regs.twsr(regs.raised_at), regs.twsr(regs.raised_at + 1)));
    assert_eq!([at_rise, after], [0xF8 | 0b10, status::START | 0b10]);
}

/// Writing TWDR while TWINT is clear sets TWWC and is dropped. Writing it
/// while TWINT is set clears TWWC.
///
/// Section 22.9.2: TWWC "is set when attempting to write to the TWI Data
/// Register – TWDR when TWINT is low. This flag is cleared by writing the
/// TWDR Register when TWINT is high." Section 22.7.1: otherwise "the access
/// will be discarded".
#[test]
fn writing_twdr_while_twint_is_clear_sets_twwc() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 72
            sts TWBR, r16
            ldi r16, (1 << PORTC4) | (1 << PORTC5)
            out PORTC, r16
            ldi r16, 1 << TWEN
            sts TWCR, r16
            ldi r16, 0x55
            sts TWDR, r16
            lds r20, TWCR
            lds r21, TWDR
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            sts TWCR, r16
        1:  lds r16, TWCR
            sbrs r16, TWINT
            rjmp 1b
            ldi r16, 0xA0
            sts TWDR, r16
            lds r22, TWCR
            lds r23, TWDR
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!([mcu.cpu.r[20], mcu.cpu.r[21]], [TWWC | TWEN, 0xFF]);
    assert_eq!([mcu.cpu.r[22], mcu.cpu.r[23]], [TWINT | TWSTA | TWEN, 0xA0]);
}

/// TWINT with TWIE set runs the TWI handler, and entering it leaves TWINT
/// set.
///
/// Section 22.9.2: "If the I-bit in SREG and TWIE in TWCR are set, the MCU
/// will jump to the TWI Interrupt Vector. [...] Note that this flag is not
/// automatically cleared by hardware when executing the interrupt routine."
/// Table 12-6: TWI is vector 25, counted from 1.
#[test]
fn twint_with_twie_runs_the_handler_which_leaves_it_set() {
    let mut mcu = load_elf(avr_asm!(
        mcu = "atmega328p",
        "
            jmp main
            .org TWI_vect_num * 4
            rjmp twi
            .org _VECTORS_SIZE, 0xff
        twi:
            lds r20, TWCR
            ldi r16, (1 << TWEN)    ; TWIE off, TWINT left set
            sts TWCR, r16
            inc r21
            reti
        main:
            ldi r16, 72
            sts TWBR, r16
            ldi r16, (1 << PORTC4) | (1 << PORTC5)
            out PORTC, r16
            sei
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN) | (1 << TWIE)
            sts TWCR, r16
        1:  tst r21
            breq 1b
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[21], 1);
    assert_eq!(mcu.cpu.r[20], TWINT | TWSTA | TWEN | super::TWIE);
}

/// Clearing TWEN during a byte lets both lines go at once.
///
/// Section 22.9.2: "If this bit is written to zero, the TWI is switched off
/// and all TWI transmissions are terminated, regardless of any ongoing
/// operation."
#[test]
fn clearing_twen_during_a_byte_lets_the_bus_go() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 72
            sts TWBR, r16
            ldi r16, (1 << PORTC4) | (1 << PORTC5)
            out PORTC, r16
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            sts TWCR, r16
        1:  lds r16, TWCR
            sbrs r16, TWINT
            rjmp 1b
            ldi r16, 0xA0
            sts TWDR, r16
            ldi r16, (1 << TWINT) | (1 << TWEN)
            sts TWCR, r16
            ldi r16, 100
        2:  dec r16                 ; 300 cycles: into the SLA+W's second bit
            brne 2b
            sts TWCR, r1
            ldi r16, 100
        3:  dec r16
            brne 3b
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    let bus = bus(&mcu);
    let off = *mcu.nets().history(bus.scl).last().unwrap();
    assert_eq!(off.1, Level::High);
    assert_eq!(mcu.nets().level(bus.sda), Level::High);
    assert!(off.0 < mcu.now() - cycle(250), "no edges once TWEN is clear");
}

// ---- what is not modelled ----

/// Another device's START, which the TWI as a slave, or losing arbitration
/// for a START of its own, would follow.
#[test]
fn another_devices_start_faults() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, (1 << PORTC4) | (1 << PORTC5)
            out PORTC, r16
            ldi r16, (1 << TWEA) | (1 << TWEN)
            sts TWCR, r16
        done:
            rjmp done
        "
    ));
    let sda = bus(&mcu).sda;
    let other = bench(&mut mcu, sda);
    mcu.schedule_drive(other, Drive::Low, cycle(200));
    let what = "another device's START on the bus, for the TWI as slave or another master";
    assert_eq!(mcu.run(1_000), twi_fault(PeripheralFault::Unmodelled { what }));
}

/// SDA low where the master lets it go for a 1 is losing arbitration
/// (status 0x38).
#[test]
fn losing_arbitration_faults() {
    let mut first = write(ADDRESS, 0x42);
    assert_eq!(first.run(100_000), Ok(Stop::Halted));
    let fell = times(&first, bus(&first).scl, Level::Low)[0];
    let mut mcu = write(ADDRESS, 0x42);
    let sda = bus(&mcu).sda;
    let other = bench(&mut mcu, sda);
    // SLA+W's first bit is 1: 0xA0.
    mcu.schedule_drive(other, Drive::Low, fell + cycle(20));
    let what = "losing arbitration on the bus (TWI status 0x38)";
    assert_eq!(mcu.run(100_000), twi_fault(PeripheralFault::Unmodelled { what }));
}

/// TWSTA with TWINT cleared after a START, which table 22-2 does not list.
#[test]
fn clearing_twint_as_the_tables_do_not_list_faults() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, (1 << PORTC4) | (1 << PORTC5)
            out PORTC, r16
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            sts TWCR, r16
        1:  lds r16, TWCR
            sbrs r16, TWINT
            rjmp 1b
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            sts TWCR, r16
        done:
            rjmp done
        "
    ));
    let what = "clearing TWINT with TWSTA and TWSTO as tables 22-2 and 22-3 do not list for the \
                TWI's status";
    assert_eq!(mcu.run(10_000), twi_fault(PeripheralFault::Unmodelled { what }));
}

/// Section 22.9.4 does not say what TWDR reads while a byte is shifted.
#[test]
fn reading_twdr_while_a_byte_is_shifted_is_undefined() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, (1 << PORTC4) | (1 << PORTC5)
            out PORTC, r16
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            sts TWCR, r16
        1:  lds r16, TWCR
            sbrs r16, TWINT
            rjmp 1b
            ldi r16, 0xA0
            sts TWDR, r16
            ldi r16, (1 << TWINT) | (1 << TWEN)
            sts TWCR, r16
            nop
            nop
            lds r16, TWDR
        done:
            rjmp done
        "
    ));
    let what = "reading TWDR while the TWI shifts a byte";
    assert_eq!(mcu.run(10_000), twi_fault(PeripheralFault::Undefined { what }));
}

/// The chapter does not say what TWSTA or TWSTO do written while the TWI
/// is busy with the bus.
#[test]
fn writing_twsta_while_the_twi_is_busy_faults() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, (1 << PORTC4) | (1 << PORTC5)
            out PORTC, r16
            ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
            sts TWCR, r16
            ldi r16, (1 << TWSTO) | (1 << TWEN)
            sts TWCR, r16
        done:
            rjmp done
        "
    ));
    let what = "writing TWSTA or TWSTO while the TWI is busy with the bus";
    assert_eq!(mcu.run(10_000), twi_fault(PeripheralFault::Unmodelled { what }));
}

/// TWCR's bits are where section 22.9.2 has them.
#[test]
fn twcrs_bits_are_where_section_22_9_2_has_them() {
    let bits = [TWINT, TWEA, TWSTA, TWSTO, TWWC, TWEN, super::TWIE];
    assert_eq!(bits, [0x80, 0x40, 0x20, 0x10, 0x08, 0x04, 0x01]);
}
