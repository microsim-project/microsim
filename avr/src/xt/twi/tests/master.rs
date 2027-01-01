//! The TWI as master.

use std::sync::{Arc, Mutex};

use microsim_core::sim::net::Electrical;
use microsim_proto::i2c::{Interrupted, Labels, Pins, Target, Timing};

use super::*;

const RIF: u8 = 1 << 7;
const WIF: u8 = 1 << 6;
const CLKHOLD: u8 = 1 << 5;
const RXACK: u8 = 1 << 4;
const ARBLOST: u8 = 1 << 3;
const IDLE_BUS: u8 = 1;
const OWNER: u8 = 2;
const BUSY: u8 = 3;
/// QCEN of MCTRLA.
const QCEN: u8 = 1 << 4;

/// MSTATUS once a byte has gone out or come in.
const SENT: u8 = WIF | CLKHOLD | OWNER;
const RECEIVED: u8 = RIF | CLKHOLD | OWNER;

/// The commands of MCMD.
const RECVTRANS: u8 = 2;
const STOP: u8 = 3;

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

/// Put a Standard-mode target at [`ADDRESS`] on the bus, which takes the bytes
/// up to 0xFF and sends 0xA0, 0xA1 and so on. Returns its log.
fn target(mcu: &mut Bench) -> Log {
    let log = Log::default();
    let pins = Pins { scl: mcu.pad(SCL).unwrap(), sda: mcu.pad(SDA).unwrap() };
    let rails = mcu.rails;
    let u2 = mcu.sim.component_add("U2", Some("I2C target"));
    mcu.sim.rails_set(u2, rails);
    let mut sim = mcu.sim.build(u2);
    let mut bus =
        Target::new(&mut sim, pins, Timing::STANDARD_MODE, &LABELS, Electrical::PLACEHOLDER);
    let logged = Arc::clone(&log);
    sim.spawn(move |_| async move {
        loop {
            bus.start().await;
            let _ = transfer(&mut bus, &logged).await;
        }
    });
    log
}

async fn transfer(bus: &mut Target, log: &Log) -> Result<(), Interrupted> {
    let push = |event| log.lock().unwrap().push(event);
    let address = bus.receive().await?;
    push(Event::Address(address));
    if address & !1 != ADDRESS {
        return bus.respond(false).await;
    }
    bus.respond(true).await?;
    if address & 1 == 0 {
        loop {
            let byte = bus.receive().await?;
            push(Event::Took(byte));
            bus.respond(byte != 0xFF).await?;
        }
    }
    for byte in 0xA0.. {
        let is_acknowledged = bus.send(byte).await?;
        push(Event::Gave(byte, is_acknowledged));
        if !is_acknowledged {
            break;
        }
    }
    Ok(())
}

/// Make the chip a master at 98 kHz on an idle bus, with the bits `mctrla`.
fn enable(mcu: &mut Bench, mctrla: u8) {
    mcu.put(MBAUD, 12).unwrap();
    mcu.put(MCTRLA, mctrla | ENABLE).unwrap();
    mcu.run_for(4);
    mcu.put(MSTATUS, IDLE_BUS).unwrap();
}

fn master(mctrla: u8) -> Bench {
    let mut mcu = chip(IDLE);
    enable(&mut mcu, mctrla);
    mcu
}

/// Run until RIF or WIF is set, and return MSTATUS.
#[track_caller]
fn flag(mcu: &mut Bench) -> u8 {
    run_until(mcu, |mcu| mcu.get(MSTATUS) & (RIF | WIF) != 0);
    mcu.get(MSTATUS)
}

#[track_caller]
fn stop(mcu: &mut Bench, acknowledge: u8) {
    mcu.put(MCTRLB, acknowledge | STOP).unwrap();
    run_until(mcu, |mcu| mcu.get(MSTATUS) & 3 == IDLE_BUS);
    assert_eq!(lines(mcu), [Level::High; 2]);
}

// ---- writing ----

/// Sections 26.3.2.2.3, case M1, and 26.3.2.2.4: WIF is set after the address
/// and after each byte, with SCL held low. A STOP leaves the bus idle.
#[test]
fn a_write_sets_wif_after_the_address_and_each_byte() {
    let mut mcu = master(0);
    let log = target(&mut mcu);
    mcu.put(MADDR, ADDRESS).unwrap();
    assert_eq!(flag(&mut mcu), SENT);
    mcu.run_for(200);
    assert_eq!(mcu.level(SCL), Level::Low);
    for byte in [0x5A, 0x00] {
        mcu.put(MDATA, byte).unwrap();
        assert_eq!(mcu.get(MSTATUS), OWNER);
        assert_eq!(flag(&mut mcu), SENT);
    }
    stop(&mut mcu, 0);
    assert_eq!(mcu.get(MSTATUS), IDLE_BUS);
    assert_eq!(*log.lock().unwrap(), [Event::Address(0x84), Event::Took(0x5A), Event::Took(0)]);
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// Section 26.3.2.2.3, case M3: "If no slave device responds to the address
/// packet, the WIF and the RXACK flags will be set". Section 26.3.2.2.4 has the
/// same for a byte.
#[test]
fn rxack_is_set_without_an_acknowledge() {
    let mut mcu = master(0);
    target(&mut mcu);
    mcu.put(MADDR, 0x10).unwrap();
    assert_eq!(flag(&mut mcu), SENT | RXACK);
    // "Retransmit the address packet"
    mcu.put(MADDR, ADDRESS).unwrap();
    assert_eq!(flag(&mut mcu), SENT);
    mcu.put(MDATA, 0xFF).unwrap();
    assert_eq!(flag(&mut mcu), SENT | RXACK);
    stop(&mut mcu, 0);
    mcu.put(MADDR, 0x11).unwrap();
    assert_eq!(flag(&mut mcu), SENT | RXACK);
    assert_fault(&mcu.put(MCTRLB, RECVTRANS).unwrap_err(), "TWI0", "has not acknowledged");
}

/// Table 26-2: RECVTRANS of a master that sends has "no operation" but to clear
/// the flags, and the byte comes from a write of MDATA.
#[test]
fn recvtrans_of_a_write_waits_for_the_byte() {
    let mut mcu = master(0);
    let log = target(&mut mcu);
    mcu.put(MADDR, ADDRESS).unwrap();
    flag(&mut mcu);
    mcu.put(MCTRLB, RECVTRANS).unwrap();
    mcu.run_for(200);
    assert_eq!(mcu.get(MSTATUS), CLKHOLD | OWNER);
    assert_eq!(mcu.level(SCL), Level::Low);
    mcu.put(MDATA, 7).unwrap();
    assert_eq!(flag(&mut mcu), SENT);
    assert_eq!(*log.lock().unwrap(), [Event::Address(0x84), Event::Took(7)]);
}

// ---- reading ----

/// Section 26.3.2.2.5: the first byte comes right after the address, and RIF
/// with it. The acknowledge goes out with the command, and a NACK before a STOP
/// ends the read.
#[test]
fn a_read_sets_rif_before_the_acknowledge_of_each_byte() {
    let mut mcu = master(0);
    let log = target(&mut mcu);
    mcu.put(MADDR, ADDRESS | READ).unwrap();
    assert_eq!(flag(&mut mcu), RECEIVED);
    assert_eq!(*log.lock().unwrap(), [Event::Address(0x85)]);
    assert_eq!(mcu.get(MDATA), 0xA0);
    // The access clears RIF. SCL waits for the command.
    mcu.run_for(200);
    assert_eq!(mcu.get(MSTATUS), CLKHOLD | OWNER);
    mcu.put(MCTRLB, RECVTRANS).unwrap();
    assert_eq!(flag(&mut mcu), RECEIVED);
    assert_eq!(mcu.get(MDATA), 0xA1);
    stop(&mut mcu, ACKACT);
    let gave = [Event::Address(0x85), Event::Gave(0xA0, true), Event::Gave(0xA1, false)];
    assert_eq!(*log.lock().unwrap(), gave);
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// Section 26.5.7: "If the bus state is Owner, a repeated Start condition"
/// comes of a write of MADDR, after the answer to a byte that came in.
#[test]
fn a_write_of_maddr_repeats_the_start() {
    let mut mcu = master(0);
    let log = target(&mut mcu);
    mcu.put(MADDR, ADDRESS).unwrap();
    flag(&mut mcu);
    mcu.put(MADDR, ADDRESS | READ).unwrap();
    assert_eq!(flag(&mut mcu), RECEIVED);
    mcu.put(MCTRLB, ACKACT).unwrap();
    mcu.put(MADDR, ADDRESS).unwrap();
    assert_eq!(flag(&mut mcu), SENT);
    stop(&mut mcu, 0);
    let [write, read] = [Event::Address(0x84), Event::Address(0x85)];
    assert_eq!(*log.lock().unwrap(), [write, read, Event::Gave(0xA0, false), write]);
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// Section 26.3.3.3: in smart mode a read of MDATA sends the ACK and takes the
/// next byte. "If the ACKACT bit is set to NACK, the TWI Master will not
/// generate a NACK after the MDATA register is read."
#[test]
fn smart_mode_acknowledges_as_mdata_is_read() {
    let mut mcu = master(SMEN);
    let log = target(&mut mcu);
    mcu.put(MADDR, ADDRESS | READ).unwrap();
    flag(&mut mcu);
    assert_eq!(mcu.get(MDATA), 0xA0);
    assert_eq!(flag(&mut mcu), RECEIVED);
    mcu.put(MCTRLB, ACKACT).unwrap();
    assert_eq!(mcu.get(MDATA), 0xA1);
    mcu.run_for(200);
    assert_eq!(mcu.get(MSTATUS), CLKHOLD | OWNER);
    let gave = [Event::Address(0x85), Event::Gave(0xA0, true)];
    assert_eq!(*log.lock().unwrap(), gave);
}

/// DS80000886C section 2.10.3: "TWI Smart Mode Gives Extra Clock Pulse", in
/// smart mode after a NACK.
#[test]
fn smart_mode_gives_a_clock_pulse_more_after_a_nack() {
    // The clocks of the address, the byte and the STOP.
    let without = || set_up(Bench::without(Erratum::TwiExtraPulse, IDLE));
    for (mut mcu, mctrla, clocks) in
        [(chip(IDLE), 0, 19), (chip(IDLE), SMEN, 20), (without(), SMEN, 19)]
    {
        enable(&mut mcu, mctrla);
        target(&mut mcu);
        let before = times(&mcu, SCL, Level::High).len();
        mcu.put(MADDR, ADDRESS | READ).unwrap();
        flag(&mut mcu);
        stop(&mut mcu, ACKACT);
        assert_eq!(times(&mcu, SCL, Level::High).len() - before, clocks);
    }
}

// ---- timing ----

/// Section 26.3.2.2.1: fSCL = fCLK_PER / (10 + 2 × BAUD) but for the rise time,
/// and TLOW = (BAUD + 5) / fCLK_PER.
#[test]
fn mbaud_sets_the_period_of_scl() {
    for baud in [0, 3, 12, 255] {
        let mut mcu = chip(IDLE);
        mcu.put(MBAUD, baud).unwrap();
        mcu.put(MCTRLA, ENABLE).unwrap();
        mcu.run_for(4);
        mcu.put(MSTATUS, IDLE_BUS).unwrap();
        mcu.put(MADDR, 0x10).unwrap();
        run_until(&mut mcu, |mcu| mcu.get(MSTATUS) & WIF != 0);
        let half = u64::from(baud) + 5;
        let falls = times(&mcu, SCL, Level::Low);
        let rises = times(&mcu, SCL, Level::High);
        let (falls, rises) = (&falls[falls.len() - 10..], &rises[rises.len() - 9..]);
        for clock in 0..9 {
            assert_eq!(rises[clock] - falls[clock], half, "BAUD {baud}");
            assert_eq!(falls[clock + 1] - rises[clock], half, "BAUD {baud}");
        }
    }
}

/// Section 26.3.2.2.1: the high half of SCL counts from when it reads high, so
/// that a slave can stretch the low one.
#[test]
fn a_slave_that_holds_scl_stretches_the_clock() {
    let mut mcu = master(0);
    mcu.put(MADDR, 0x10).unwrap();
    run_until(&mut mcu, |mcu| mcu.level(SCL) == Level::Low);
    let fall = mcu.cycles();
    mcu.pin(SCL, Low);
    mcu.run_for(100);
    mcu.pin(SCL, HighZ);
    run_until(&mut mcu, |mcu| mcu.level(SCL) == Level::Low);
    assert!((116..=118).contains(&(mcu.cycles() - fall)), "{}", mcu.cycles() - fall);
}

/// Table 36-21, its typical values at 20 MHz: SDA stays for 200 ns, 200 ns, 400
/// ns or 550 ns after SCL falls, and for four cycles at least.
#[test]
fn sdahold_sets_how_long_the_master_holds_sda() {
    for (setting, cycles) in [(0, 4), (1, 4), (2, 8), (3, 11)] {
        let mut mcu = chip(IDLE);
        mcu.put(0x61, 0).unwrap();
        mcu.run_for(10);
        mcu.put(CTRLA, setting << 2).unwrap();
        mcu.put(MBAUD, 100).unwrap();
        mcu.put(MCTRLA, ENABLE).unwrap();
        mcu.run_for(4);
        mcu.put(MSTATUS, IDLE_BUS).unwrap();
        // SDA rises in the first bit.
        mcu.put(MADDR, 0x80).unwrap();
        run_until(&mut mcu, |mcu| mcu.level(SDA) == Level::Low);
        run_until(&mut mcu, |mcu| mcu.level(SDA) == Level::High);
        let fall = *times(&mcu, SCL, Level::Low).last().unwrap();
        let rise = *times(&mcu, SDA, Level::High).last().unwrap();
        assert_eq!(rise - fall, cycles, "SDAHOLD {setting}");
    }
}

// ---- the state of the bus ----

/// Section 26.3.2.2.2: the state is unknown once the master is enabled. A one
/// to BUSSTATE or a STOP makes it idle, and "The bus state logic cannot be
/// forced into any other state".
#[test]
fn the_bus_is_unknown_until_a_stop_or_a_write() {
    let mut mcu = chip(IDLE);
    mcu.put(MCTRLA, ENABLE).unwrap();
    mcu.run_for(10);
    for state in [0, 2, 3] {
        mcu.put(MSTATUS, state).unwrap();
        assert_eq!(mcu.get(MSTATUS), 0);
    }
    mcu.pin(SDA, Low);
    mcu.run_for(10);
    assert_eq!(mcu.get(MSTATUS), 0);
    mcu.pin(SCL, Low);
    mcu.run_for(10);
    mcu.pin(SCL, HighZ);
    mcu.run_for(10);
    mcu.pin(SDA, HighZ);
    mcu.run_for(10);
    assert_eq!(mcu.get(MSTATUS), IDLE_BUS);
    mcu.put(MCTRLA, 0).unwrap();
    assert_eq!(mcu.get(MSTATUS), 0);
}

/// Sections 26.3.2.2.2 and 26.5.7: a START of another master makes the bus
/// busy, and the master waits until it is idle.
#[test]
fn a_busy_bus_is_waited_for() {
    let mut mcu = master(0);
    mcu.pin(SDA, Low);
    mcu.run_for(10);
    mcu.pin(SCL, Low);
    mcu.run_for(10);
    assert_eq!(mcu.get(MSTATUS), BUSY);
    mcu.put(MADDR, 0x10).unwrap();
    mcu.run_for(300);
    assert_eq!(mcu.get(MSTATUS), BUSY);
    mcu.pin(SCL, HighZ);
    mcu.run_for(10);
    mcu.pin(SDA, HighZ);
    let end = mcu.cycles();
    run_until(&mut mcu, |mcu| mcu.get(MSTATUS) == OWNER);
    // The bus is free for half a period first: tBUF of table 36-20.
    assert!((17..20).contains(&(mcu.cycles() - end)));
    assert_eq!(flag(&mut mcu), SENT | RXACK);
}

/// Microchip's simulator has BUSERR and WIF for a write of MADDR with the bus
/// in an unknown state. The datasheet says nothing of it.
#[test]
fn an_address_on_an_unknown_bus_is_a_bus_error() {
    let mut mcu = chip(IDLE);
    mcu.put(MCTRLA, ENABLE).unwrap();
    mcu.run_for(4);
    mcu.put(MADDR, ADDRESS).unwrap();
    mcu.run_for(100);
    assert_eq!(mcu.get(MSTATUS), WIF | BUSERR);
    assert_eq!(lines(&mcu), [Level::High; 2]);
}

/// Section 26.5.5, BUSERR: a START or a STOP that comes in a byte is an error
/// "on the bus", which the slave sees with the master enabled (section
/// 26.5.11).
#[test]
fn a_misplaced_stop_is_a_bus_error() {
    let mut mcu = master(0);
    mcu.pin(SDA, Low);
    mcu.run_for(10);
    for _ in 0..3 {
        mcu.pin(SCL, Low);
        mcu.run_for(10);
        mcu.pin(SCL, HighZ);
        mcu.run_for(10);
    }
    mcu.pin(SDA, HighZ);
    mcu.run_for(10);
    assert_eq!(mcu.get(MSTATUS), BUSERR | IDLE_BUS);
    assert_eq!(mcu.get(SSTATUS), BUSERR);
    mcu.put(MSTATUS, BUSERR).unwrap();
    mcu.put(SSTATUS, BUSERR).unwrap();
    assert_eq!((mcu.get(MSTATUS), mcu.get(SSTATUS)), (IDLE_BUS, 0));
}

/// Section 26.3.2.2.3, case M4: "The SDA is disabled and the SCL is released.
/// The bus state changes to Busy".
#[test]
fn arbitration_is_lost_to_a_low_sda() {
    let mut mcu = master(0);
    mcu.put(MADDR, 0xF0).unwrap();
    run_until(&mut mcu, |mcu| mcu.level(SCL) == Level::Low);
    mcu.pin(SDA, Low);
    assert_eq!(flag(&mut mcu), WIF | ARBLOST | BUSY);
    assert_eq!(mcu.level(SCL), Level::High);
    mcu.pin(SDA, HighZ);
    mcu.run_for(10);
    assert_eq!(lines(&mcu), [Level::High; 2]);
    assert_eq!(mcu.get(MSTATUS), WIF | ARBLOST | IDLE_BUS);
    mcu.put(MSTATUS, WIF | ARBLOST).unwrap();
    assert_eq!(mcu.get(MSTATUS), IDLE_BUS);
}

/// Section 26.5.4, FLUSH: it "will reset the internal state of the master and
/// the bus state changes to Idle".
#[test]
fn flush_stops_the_master() {
    let mut mcu = master(0);
    mcu.put(MADDR, 0x10).unwrap();
    flag(&mut mcu);
    mcu.put(MCTRLB, 1 << 3).unwrap();
    assert_eq!((mcu.get(MSTATUS), mcu.get(MCTRLB)), (IDLE_BUS, 0));
    mcu.run_for(10);
    assert_eq!(mcu.level(SCL), Level::High);
}

// ---- interrupts and sleep ----

/// Table 26-1: RIF and WIF request the master's interrupt, each by its enable
/// bit (section 26.5.3).
#[test]
fn rif_and_wif_request_the_interrupt() {
    for (address, enabled, requests) in
        [(ADDRESS, WIF, 1), (ADDRESS, RIF, 0), (ADDRESS | READ, RIF, 1), (ADDRESS | READ, WIF, 0)]
    {
        let mut mcu = chip(avr_asm!(
            mcu = "attiny1614",
            "
            jmp start
            .org 100
            ldi r21, 1
            rjmp .-2
        start:
            sei
            rjmp .-2
            "
        ));
        target(&mut mcu);
        enable(&mut mcu, enabled);
        mcu.put(MADDR, address).unwrap();
        mcu.run_for(1000);
        assert_eq!(mcu.r(21), requests, "{address:#x} {enabled:#x}");
    }
}

/// Firmware that polls writes a byte and stops.
#[test]
fn a_program_writes_a_byte() {
    let mut mcu = chip(avr_asm!(
        mcu = "attiny1614",
        "
        ldi r16, 12
        sts 0x816, r16
        ldi r16, 1
        sts 0x813, r16
        sts 0x815, r16
        nop
        ldi r16, 0x84
        sts 0x817, r16
        rcall wait
        ldi r16, 0x3C
        sts 0x818, r16
        rcall wait
        ldi r16, 3
        sts 0x814, r16
    1:  lds r20, 0x815
        cpi r20, 1
        brne 1b
        rjmp .-2
    wait:
        lds r17, 0x815
        sbrs r17, 6
        rjmp wait
        ret
        "
    ));
    let log = target(&mut mcu);
    mcu.halt();
    assert_eq!(*log.lock().unwrap(), [Event::Address(0x84), Event::Took(0x3C)]);
}

/// Section 26.3.5: "The master will stop operation in all sleep modes."
#[test]
fn a_transfer_in_standby_mode_faults() {
    let mut mcu = chip(avr_asm!(
        mcu = "attiny1614",
        "
        sbrs r20, 0
        rjmp .-4
        ldi r16, 3
        sts 0x50, r16
        sleep
        rjmp .-2
        "
    ));
    enable(&mut mcu, 0);
    mcu.put(MADDR, ADDRESS).unwrap();
    mcu.cpu.cpu.r[20] = 1;
    assert_fault(&fault(&mut mcu), "TWI0", "sleep mode");
}

// ---- what faults, and the errata ----

/// DS80000886C sections 2.10.1 and 2.10.4: TIMEOUT and QCEN "are not
/// accessible".
#[test]
fn timeout_and_qcen_read_as_0() {
    let mut mcu = chip(IDLE);
    mcu.put(MCTRLA, 0xFF).unwrap();
    assert_eq!(mcu.get(MCTRLA), 0xC3);
}

/// DS40002205A section 26.5.3: "If the bus is inactive for longer than the
/// TIMEOUT setting". What counts as that, it does not say.
#[test]
fn without_the_erratum_the_time_out_is_not_modelled() {
    let mut mcu = set_up(Bench::without(Erratum::TwiTimeOut, IDLE));
    assert_fault(&mcu.put(MCTRLA, 1 << 2).unwrap_err(), "TWI0", "TIMEOUT");
    mcu.put(MCTRLA, ENABLE).unwrap();
}

/// DS40002205A section 26.3.3.4: "After the master receives an ACK from the
/// slave, either the Read Interrupt Flag (RIF) or Write Interrupt Flag (WIF)
/// will be set, depending on the value of the R/W bit", and then "the TWI will
/// accept a Stop command". "There are no data sent or received."
#[test]
fn without_the_erratum_a_quick_command_ends_after_the_address() {
    let quick = || {
        let mut mcu = set_up(Bench::without(Erratum::TwiQuickCommand, IDLE));
        enable(&mut mcu, QCEN);
        assert_eq!(mcu.get(MCTRLA), QCEN | ENABLE);
        mcu
    };
    for (read, status) in [(0, SENT), (READ, RECEIVED)] {
        let mut mcu = quick();
        let before = times(&mcu, SCL, Level::High).len();
        let log = target(&mut mcu);
        mcu.put(MADDR, ADDRESS | read).unwrap();
        assert_eq!(flag(&mut mcu), status);
        // The clocks of the address.
        assert_eq!(times(&mcu, SCL, Level::High).len() - before, 9);
        assert_eq!(*log.lock().unwrap(), [Event::Address(ADDRESS | read)]);
        for command in [(MCTRLB, 1), (MCTRLB, RECVTRANS), (MADDR, ADDRESS)] {
            let fault = mcu.put(command.0, command.1).unwrap_err();
            assert_fault(&fault, "TWI0", "anything but a STOP");
        }
    }
    let mut mcu = quick();
    target(&mut mcu);
    mcu.put(MADDR, ADDRESS).unwrap();
    flag(&mut mcu);
    stop(&mut mcu, 0);
    // Nobody acknowledges another address.
    mcu.put(MADDR, 0x10).unwrap();
    assert_eq!(flag(&mut mcu), SENT | RXACK);
}

/// DS80000886C section 2.10.2: "wait for at least two clock cycles after
/// enabling the TWI Master before writing to the TWI.MADDR register".
#[test]
fn an_address_right_after_the_master_is_enabled_faults() {
    let at_once =
        avr_asm!(mcu = "attiny1614", "ldi r16, 1\n sts 0x813, r16\n sts 0x817, r16\n rjmp .-2");
    set_up_early(Bench::without(Erratum::TwiStart, at_once)).halt();
    for (elf, faults) in [
        (at_once, true),
        (
            avr_asm!(
                mcu = "attiny1614",
                "ldi r16, 1\n sts 0x813, r16\n nop\n nop\n sts 0x817, r16\n rjmp .-2"
            ),
            false,
        ),
    ] {
        let mut mcu = set_up_early(Bench::new(elf));
        if faults {
            assert_fault(&mcu.fault(), "TWI0", "right after the master is enabled");
        } else {
            mcu.halt();
        }
    }
}

/// `mcu` with its pull-ups on before its program starts.
fn set_up_early(mut mcu: Bench) -> Bench {
    mcu.put(PB0CTRL, PULLUPEN).unwrap();
    mcu.put(PB1CTRL, PULLUPEN).unwrap();
    mcu
}

#[test]
fn what_no_document_settles_faults() {
    let mut mcu = chip(IDLE);
    assert_fault(&mcu.put(MADDR, 1).unwrap_err(), "TWI0", "master disabled");
    enable(&mut mcu, 0);
    assert_fault(&mcu.put(MBAUD, 1).unwrap_err(), "TWI0", "MBAUD");
    assert_fault(&mcu.put(MDATA, 1).unwrap_err(), "TWI0", "MDATA");
    assert_fault(&mcu.put(MCTRLB, STOP).unwrap_err(), "TWI0", "does not hold SCL");
    mcu.put(MADDR, 0x10).unwrap();
    mcu.run_for(50);
    assert_fault(&mcu.put(MADDR, 0x10).unwrap_err(), "TWI0", "on the bus");
    assert_fault(&read_fault(&mut mcu, MDATA), "TWI0", "on the bus");
    assert_fault(&mcu.put(MSTATUS, IDLE_BUS).unwrap_err(), "TWI0", "BUSSTATE");
    flag(&mut mcu);
    assert_fault(&mcu.put(MSTATUS, WIF).unwrap_err(), "TWI0", "holds SCL");
    assert_fault(&mcu.put(MCTRLB, 1).unwrap_err(), "TWI0", "REPSTART");
}

/// A START needs both lines high, which the bus state does not tell of a line
/// that something holds since before the master was enabled.
#[test]
fn a_start_on_a_bus_that_is_held_low_faults() {
    let mut mcu = chip(IDLE);
    mcu.pin(SDA, Low);
    mcu.run_for(4);
    enable(&mut mcu, 0);
    mcu.put(MADDR, ADDRESS).unwrap();
    assert_fault(&fault(&mut mcu), "TWI0", "idle and low");
}
