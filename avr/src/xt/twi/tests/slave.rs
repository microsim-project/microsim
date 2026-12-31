//! The TWI as slave, with a controller from `microsim-proto` at 100 kHz as the
//! master on the bus.

use microsim_core::sim::{Stop, Task, Time};
use microsim_proto::i2c::Pins;
use microsim_proto::i2c::testing::Controller;

use super::*;

const DIF: u8 = 1 << 7;
const APIF: u8 = 1 << 6;
const CLKHOLD: u8 = 1 << 5;
const RXACK: u8 = 1 << 4;
const DIR: u8 = 1 << 1;
const AP: u8 = 1 << 0;

const APIEN: u8 = 1 << 6;
const PIEN: u8 = 1 << 5;
const PMEN: u8 = 1 << 2;

/// The commands of table 26-3.
const COMPTRANS: u8 = 2;
const RESPONSE: u8 = 3;

/// SSTATUS after an address, and after a byte.
const ADDRESSED: u8 = APIF | CLKHOLD | AP;
const DATA: u8 = DIF | CLKHOLD | AP;

/// A slave at [`ADDRESS`], with the bits `sctrla`.
fn slave(sctrla: u8) -> Bench {
    let mut mcu = chip(IDLE);
    mcu.put(SADDR, ADDRESS).unwrap();
    mcu.put(SCTRLA, sctrla | ENABLE).unwrap();
    mcu
}

/// A controller on the bus that runs `script` from 10 µs on, and ends the run
/// 20 µs after it.
fn controller<T, F>(
    mcu: &mut Bench,
    script: impl FnOnce(Controller) -> F + Send + 'static,
) -> Task<T>
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let pins = Pins { scl: mcu.pad(SCL).unwrap(), sda: mcu.pad(SDA).unwrap() };
    let rails = mcu.rails;
    let m = mcu.sim.component_add("M", Some("I2C controller"));
    mcu.sim.rails_set(m, rails);
    let mut sim = mcu.sim.build(m);
    let controller = Controller::on(&mut sim, pins);
    sim.spawn(move |cx| async move {
        cx.delay(Time::from_us(10)).await;
        let result = script(controller).await;
        cx.delay(Time::from_us(20)).await;
        cx.stop();
        result
    })
}

/// Run until the controller is done, and have `answer` do what the firmware
/// does whenever DIF or APIF is set, which it gets SSTATUS for. Returns what
/// the controller did, and what SSTATUS read.
#[track_caller]
fn serve<T: 'static>(
    mcu: &mut Bench,
    controller: &Task<T>,
    mut answer: impl FnMut(&mut Bench, u8),
) -> (T, Vec<u8>) {
    let mut log = Vec::new();
    for _ in 0..100_000 {
        let time = mcu.time_of_cycle(mcu.cycles() + 1);
        if mcu.advance_to(time).unwrap() == Stop::Requested {
            assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
            return (mcu.sim.result_take(controller).expect("the controller is done"), log);
        }
        let status = mcu.get(SSTATUS);
        if status & (DIF | APIF) != 0 {
            log.push(status);
            answer(mcu, status);
        }
    }
    panic!("the controller is never done");
}

fn respond(mcu: &mut Bench, _: u8) {
    mcu.put(SCTRLB, RESPONSE).unwrap();
}

/// A write of `bytes`, address first. Returns what was acknowledged.
async fn write_all<const N: usize>(c: Controller, bytes: [u8; N]) -> [bool; N] {
    let mut acknowledged = [false; N];
    c.start().await;
    for (byte, acknowledged) in bytes.into_iter().zip(&mut acknowledged) {
        *acknowledged = c.send(byte).await;
    }
    c.stop().await;
    acknowledged
}

/// A read of `count` bytes. Returns them.
async fn read_all(c: Controller, count: usize) -> Vec<u8> {
    c.start().await;
    assert!(c.send(ADDRESS | READ).await);
    c.receive_all(count).await
}

/// Run until the slave has a flag set.
#[track_caller]
fn flag(mcu: &mut Bench) -> u8 {
    run_until(mcu, |mcu| mcu.get(SSTATUS) & (DIF | APIF) != 0);
    mcu.get(SSTATUS)
}

// ---- receiving ----

/// Section 26.3.2.3, cases S1 and S3: APIF is set by the address, which SDATA
/// has, and DIF by each byte. Without PIEN a STOP does nothing.
#[test]
fn a_write_sets_apif_and_then_dif_for_each_byte() {
    let mut mcu = slave(0);
    let controller = controller(&mut mcu, |c| write_all(c, [ADDRESS, 0x5A, 0xC3]));
    let mut bytes = Vec::new();
    let (acknowledged, log) = serve(&mut mcu, &controller, |mcu, _| {
        bytes.push(mcu.get(SDATA));
        mcu.put(SCTRLB, RESPONSE).unwrap();
    });
    assert_eq!(acknowledged, [true; 3]);
    assert_eq!(log, [ADDRESSED, DATA, DATA]);
    assert_eq!(bytes, [ADDRESS, 0x5A, 0xC3]);
    assert_eq!(lines(&mcu), [Level::High; 2]);
}

/// Figure 26-6 and section 26.5.11, CLKHOLD: the slave holds SCL low after the
/// address and before the acknowledge.
#[test]
fn the_slave_holds_scl_before_it_acknowledges() {
    let mut mcu = slave(0);
    let before = times(&mcu, SCL, Level::Low).len();
    let _controller = controller(&mut mcu, |c| write_all(c, [ADDRESS, 0xFF]));
    // The START's fall and those after eight bits, and nine more.
    for falls in [9, 18] {
        flag(&mut mcu);
        assert_eq!(times(&mcu, SCL, Level::Low).len() - before, falls);
        mcu.run_for(300);
        assert_eq!(lines(&mcu), [Level::Low, Level::High]);
        // Reading SDATA clears the flag, but answers nothing: section 26.5.13.
        mcu.get(SDATA);
        assert_eq!(mcu.get(SSTATUS), CLKHOLD | AP);
        mcu.run_for(300);
        assert_eq!(lines(&mcu), [Level::Low, Level::High]);
        respond(&mut mcu, 0);
        run_until(&mut mcu, |mcu| mcu.level(SCL) == Level::High);
        assert_eq!(mcu.level(SDA), Level::Low);
    }
}

/// Section 26.5.10, ACKACT, and table 26-3: the acknowledge action of a command
/// is an ACK or a NACK. COMPTRANS then waits for a START.
#[test]
fn the_slave_refuses_a_byte() {
    for command in [ACKACT | RESPONSE, ACKACT | COMPTRANS] {
        let mut mcu = slave(0);
        let controller = controller(&mut mcu, |c| write_all(c, [ADDRESS, 1]));
        let (acknowledged, log) = serve(&mut mcu, &controller, |mcu, status| {
            let command = if status & DIF != 0 { command } else { RESPONSE };
            mcu.put(SCTRLB, command).unwrap();
        });
        assert_eq!(acknowledged, [true, false]);
        assert_eq!(log, [ADDRESSED, DATA]);
    }
    // After COMPTRANS a third byte goes unseen.
    let mut mcu = slave(0);
    let controller = controller(&mut mcu, |c| write_all(c, [ADDRESS, 1, 2]));
    let (acknowledged, log) = serve(&mut mcu, &controller, |mcu, status| {
        mcu.put(SCTRLB, if status & DIF != 0 { COMPTRANS } else { RESPONSE }).unwrap();
    });
    assert_eq!((acknowledged, log), ([true, true, false], vec![ADDRESSED, DATA]));
}

/// Section 26.3.3.3: in smart mode a read of SDATA sends the acknowledge.
#[test]
fn smart_mode_acknowledges_as_sdata_is_read() {
    let mut mcu = slave(SMEN);
    let controller = controller(&mut mcu, |c| write_all(c, [ADDRESS, 9, 8]));
    let mut bytes = Vec::new();
    let (acknowledged, _) = serve(&mut mcu, &controller, |mcu, _| bytes.push(mcu.get(SDATA)));
    assert_eq!((acknowledged, bytes), ([true; 3], vec![ADDRESS, 9, 8]));
}

// ---- sending ----

/// Section 26.3.2.3.1, case S2, and 26.3.2.3.3: DIR is set by the address, DIF
/// for the first byte and after each, with RXACK for the master's answer.
#[test]
fn a_read_sets_dif_for_each_byte_to_send() {
    let mut mcu = slave(0);
    let controller = controller(&mut mcu, |c| read_all(c, 2));
    let mut bytes = [0xC5, 0x01].into_iter();
    let (read, log) = serve(&mut mcu, &controller, |mcu, status| {
        if status & (DIF | RXACK) == DIF {
            mcu.put(SDATA, bytes.next().unwrap()).unwrap();
            // The write clears DIF, but the byte waits for the command.
            assert_eq!(mcu.get(SSTATUS), CLKHOLD | DIR | AP);
        }
        let command = if status & RXACK != 0 { COMPTRANS } else { RESPONSE };
        mcu.put(SCTRLB, command).unwrap();
    });
    assert_eq!(read, [0xC5, 0x01]);
    assert_eq!(log, [ADDRESSED | DIR, DATA | DIR, DATA | DIR, DATA | DIR | RXACK]);
}

/// Section 26.3.3.3: in smart mode a write of SDATA sends the byte.
#[test]
fn smart_mode_sends_as_sdata_is_written() {
    let mut mcu = slave(SMEN);
    let controller = controller(&mut mcu, |c| read_all(c, 2));
    let mut bytes = [0xC5, 0x01].into_iter();
    let (read, _) = serve(&mut mcu, &controller, |mcu, status| {
        if status & APIF != 0 {
            assert_eq!(mcu.get(SDATA), ADDRESS | READ);
        } else if status & RXACK != 0 {
            mcu.put(SCTRLB, COMPTRANS).unwrap();
        } else {
            mcu.put(SDATA, bytes.next().unwrap()).unwrap();
        }
    });
    assert_eq!(read, [0xC5, 0x01]);
}

// ---- addresses ----

/// Whether a slave with these registers acknowledges `address`.
fn answers(saddr: u8, mask: u8, sctrla: u8, address: u8) -> bool {
    let mut mcu = chip(IDLE);
    mcu.put(SADDR, saddr).unwrap();
    mcu.put(SADDRMASK, mask).unwrap();
    mcu.put(SCTRLA, sctrla | ENABLE).unwrap();
    let controller = controller(&mut mcu, move |c| write_all(c, [address]));
    let ([acknowledged], log) = serve(&mut mcu, &controller, respond);
    assert_eq!(log.len(), usize::from(acknowledged));
    acknowledged
}

/// Section 26.5.12: ADDR 7 to 1 is the address, and bit 0 has the slave answer
/// the general call address 0x00.
#[test]
fn the_slave_answers_its_address_and_the_general_call() {
    assert!(answers(ADDRESS, 0, 0, ADDRESS));
    assert!(!answers(ADDRESS, 0, 0, ADDRESS ^ 0x02));
    assert!(!answers(ADDRESS, 0, 0, 0));
    assert!(answers(ADDRESS | 1, 0, 0, 0));
    assert!(answers(ADDRESS | 1, 0, 0, ADDRESS));
}

/// Section 26.5.14: a set bit of ADDRMASK has that of the address ignored, or
/// with ADDREN the mask is a second address.
#[test]
fn saddrmask_is_a_mask_or_a_second_address() {
    assert!(answers(ADDRESS, 0x06, 0, ADDRESS ^ 0x06));
    assert!(!answers(ADDRESS, 0x06, 0, ADDRESS ^ 0x08));
    assert!(answers(ADDRESS, 0x20 | 1, 0, 0x20));
    assert!(answers(ADDRESS, 0x20 | 1, 0, ADDRESS));
    assert!(!answers(ADDRESS, 0x20 | 1, 0, ADDRESS ^ 0x20));
}

/// Section 26.5.9, PMEN: "the slave responds to all received addresses".
#[test]
fn pmen_has_the_slave_answer_every_address() {
    assert!(answers(ADDRESS, 0, PMEN, 0x10));
}

// ---- STOP ----

/// Section 26.5.9, PIEN, and case S3: a STOP sets APIF, and AP is 0.
#[test]
fn pien_has_a_stop_set_apif() {
    let mut mcu = slave(PIEN);
    let controller = controller(&mut mcu, |c| write_all(c, [ADDRESS]));
    let (_, log) = serve(&mut mcu, &controller, respond);
    assert_eq!(log, [ADDRESSED, APIF]);
    assert_eq!(mcu.get(SSTATUS), 0);
}

/// Section 26.5.11, APIF: "Writing a '1' to this bit will clear" it, which for
/// a STOP answers nothing on the bus. Until then SCL is held from its next
/// fall.
#[test]
fn a_stop_that_is_not_cleared_holds_the_next_transfer() {
    let mut mcu = slave(PIEN);
    let _controller = controller(&mut mcu, |c| async move {
        write_all(c, [ADDRESS]).await;
        write_all(c, [ADDRESS]).await;
    });
    assert_eq!(flag(&mut mcu), ADDRESSED);
    respond(&mut mcu, 0);
    assert_eq!(flag(&mut mcu), APIF);
    mcu.run_for(500);
    assert_eq!((mcu.get(SSTATUS), mcu.level(SCL)), (APIF | CLKHOLD, Level::Low));
    mcu.put(SSTATUS, APIF).unwrap();
    assert_eq!(flag(&mut mcu), ADDRESSED);
}

// ---- timing ----

/// Section 26.5.1, SDASETUP: SCL is held for four cycles after SDA is there, or
/// for eight.
#[test]
fn sdasetup_sets_how_long_sda_is_there_before_scl_rises() {
    for (setting, cycles) in [(0, 4), (1 << 4, 8)] {
        let mut mcu = chip(IDLE);
        mcu.put(CTRLA, setting).unwrap();
        mcu.put(SADDR, ADDRESS).unwrap();
        mcu.put(SCTRLA, ENABLE).unwrap();
        let _controller = controller(&mut mcu, |c| write_all(c, [ADDRESS]));
        flag(&mut mcu);
        mcu.run_for(100);
        respond(&mut mcu, 0);
        run_until(&mut mcu, |mcu| mcu.level(SCL) == Level::High);
        let low = *times(&mcu, SDA, Level::Low).last().unwrap();
        let high = *times(&mcu, SCL, Level::High).last().unwrap();
        assert_eq!(high - low, cycles);
    }
}

// ---- interrupts and sleep ----

const SLEEPER: &[u8] = avr_asm!(
    mcu = "attiny1614",
    "
    jmp start
    .org 96
    lds r20, 0x81B
    ldi r16, 3
    sts 0x81A, r16
    inc r21
    reti
start:
    sts 0x50, r17
    sei
1:  sleep
    rjmp 1b
    "
);

/// Table 11-1: an address match wakes the chip from every sleep mode, and DIF
/// only from idle mode. SCL is held meanwhile (section 26.3.5).
#[test]
fn an_address_wakes_the_chip_from_every_sleep_mode() {
    for (mode, wakes) in [(0b001, 2), (0b011, 1), (0b101, 1)] {
        let mut mcu = Bench::new(SLEEPER);
        mcu.cpu.cpu.r[17] = mode;
        mcu.put(PB0CTRL, PULLUPEN).unwrap();
        mcu.put(PB1CTRL, PULLUPEN).unwrap();
        mcu.put(SADDR, ADDRESS).unwrap();
        mcu.put(SCTRLA, DIF | APIEN | ENABLE).unwrap();
        let _controller = controller(&mut mcu, |c| write_all(c, [ADDRESS, 1]));
        let time = mcu.now() + Time::from_us(500);
        let _ = mcu.advance_to(time).unwrap();
        assert_eq!(mcu.r(21), wakes, "SMODE {mode:#b}");
    }
}

// ---- what faults ----

#[test]
fn what_no_document_settles_faults() {
    let mut mcu = slave(0);
    assert_fault(&mcu.put(SCTRLB, RESPONSE).unwrap_err(), "TWI0", "does not hold SCL");
    assert_fault(&read_fault(&mut mcu, SDATA), "TWI0", "SDATA");
    let _controller = controller(&mut mcu, |c| write_all(c, [ADDRESS]));
    flag(&mut mcu);
    assert_fault(&mcu.put(SCTRLB, 1).unwrap_err(), "TWI0", "reserved");
    assert_fault(&mcu.put(SSTATUS, APIF).unwrap_err(), "TWI0", "holds SCL");
    assert_fault(&mcu.put(SCTRLA, 0).unwrap_err(), "TWI0", "SCTRLA");
}

/// Section 26.3.2.3.1, case S4: the slave "is not able to send a high-level
/// data bit". What it does then is not modelled.
#[test]
fn a_collision_faults() {
    let mut mcu = slave(0);
    let _controller = controller(&mut mcu, |c| read_all(c, 1));
    flag(&mut mcu);
    respond(&mut mcu, 0);
    flag(&mut mcu);
    mcu.put(SDATA, 0xFF).unwrap();
    mcu.pin(SDA, Low);
    respond(&mut mcu, 0);
    assert_fault(&fault(&mut mcu), "TWI0", "collision");
}

/// Section 26.5.12 has the general call address with a zero as the direction.
#[test]
fn a_general_call_to_read_faults() {
    let mut mcu = chip(IDLE);
    mcu.put(SADDR, ADDRESS | 1).unwrap();
    mcu.put(SCTRLA, ENABLE).unwrap();
    let _controller = controller(&mut mcu, |c| write_all(c, [1]));
    assert_fault(&fault(&mut mcu), "TWI0", "general call");
}
