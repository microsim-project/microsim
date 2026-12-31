//! The TWI slave of the ATtiny841 at its pins, SCL on PA4 and SDA on PA6, with
//! a controller from `microsim-proto` as the master on the bus at 100 kHz,
//! which puts pull-ups on it. The sections cited are doc8495H's.
//!
//! Most tests answer the TWI's flags by its registers themselves, while the
//! chip's firmware does nothing.

use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::sim::{Task, Time};
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault, Voltage};
use microsim_proto::i2c;
use microsim_proto::i2c::testing::Controller;

use super::*;
use crate::asm::Asm;
use crate::attiny841::{PART, Standalone, device};
use crate::chip::Stop;
use crate::testing::{Board, build_for, in_peripheral, in_u1};

const DDRA: u16 = 0x3A;
const PORTA: u16 = 0x3B;
const MCUCR: u16 = 0x55;
const PUEA: u16 = 0x63;
const PRR: u16 = 0x70;
const CCP: u16 = 0x71;
const CLKPR: u16 = 0x73;

/// PA4 and PA6.
const PINS: u8 = 1 << 4 | 1 << 6;

/// TWSA with the slave's address, 0x42.
const OWN: u8 = 0x42 << 1;

/// The commands of table 20-2.
const COMPLETE: u8 = 0b10;
const RESPOND: u8 = 0b11;

/// TWC of TWSSRA.
const TWC: u8 = 1 << 3;

/// What TWSSRA reads after an address for a master write, or read.
const ADDRESSED: u8 = TWASIF | TWCH | TWAS;
/// What it reads after a byte from the master, and as a byte is to be sent.
const DATA: u8 = TWDIF | TWCH | TWAS;

/// A cycle of the chip's clock at 8 MHz.
const CYCLE: Time = Time::from_ns(125);

fn board() -> Board {
    Board::new(device())
        .unprogram("CKDIV8")
        .crystal(8_000_000)
        .fuse("CKSEL", 0b1101)
        .skip_start_up()
}

fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(addr.into(), Size::Byte).unwrap() as u8
}

fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    mcu.write(addr.into(), Size::Byte, value.into()).unwrap();
}

/// A chip that does nothing, with `value` in TWSCRA and [`OWN`] in TWSA.
fn slave(control: u8) -> Standalone {
    let mut mcu = build_for(board(), |a| {
        let idle = a.here();
        a.nop().rjmp(idle);
    });
    set(&mut mcu, TWSA, OWN);
    set(&mut mcu, TWSCRA, control);
    mcu
}

fn bus(mcu: &Standalone) -> i2c::Pins {
    i2c::Pins { scl: mcu.pad("PA4").unwrap(), sda: mcu.pad("PA6").unwrap() }
}

/// A controller on the bus that runs `script` from 10 µs on, and ends the run
/// 20 µs after it.
fn master<T, F>(
    mcu: &mut Standalone,
    script: impl FnOnce(Controller) -> F + Send + 'static,
) -> Task<T>
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let pins = bus(mcu);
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
/// does whenever the slave holds SCL, which it gets TWSSRA for. Returns what
/// the controller did, and what TWSSRA read.
fn serve<T: 'static>(
    mcu: &mut Standalone,
    master: &Task<T>,
    mut answer: impl FnMut(&mut Standalone, u8),
) -> (T, Vec<u8>) {
    let mut log = Vec::new();
    for _ in 0..1_000_000 {
        match mcu.run(1).unwrap() {
            Stop::Requested => {
                assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
                return (mcu.sim.result_take(master).expect("the controller is done"), log);
            }
            _ => {
                let status = get(mcu, TWSSRA);
                if status & TWCH != 0 {
                    log.push(status);
                    answer(mcu, status);
                }
            }
        }
    }
    panic!("the controller is never done");
}

/// [`serve`] with the command 11 for every flag.
fn respond(mcu: &mut Standalone, _: u8) {
    set(mcu, TWSCRB, RESPOND);
}

/// A master write of `bytes`, address first, from START to STOP. Returns what
/// was acknowledged.
async fn write_all<const N: usize>(c: Controller, bytes: [u8; N]) -> [bool; N] {
    let mut acknowledged = [false; N];
    c.start().await;
    for (byte, acknowledged) in bytes.into_iter().zip(&mut acknowledged) {
        *acknowledged = c.send(byte).await;
    }
    c.stop().await;
    acknowledged
}

/// When a line went to `to`.
fn times(mcu: &Standalone, net: NetId, to: Level) -> Vec<Time> {
    let history = mcu.nets().history(net);
    history.iter().filter(|&&(_, level)| level == to).map(|&(time, _)| time).collect()
}

fn undefined(what: &'static str) -> Fault {
    in_u1(PART, in_peripheral("TWI", PeripheralFault::Undefined { what }))
}

/// Run until the TWI holds SCL.
fn run_to_flag(mcu: &mut Standalone) {
    while get(mcu, TWSSRA) & TWCH == 0 {
        assert_eq!(mcu.run(1), Ok(Stop::Deadline));
    }
}

// ---- receiving ----

/// Section 20.4.1: "The slave Address/Stop Interrupt Flag is set when a START
/// condition succeeded by a valid address packet is detected." Section 20.4.2:
/// "When a data packet is received the Data Interrupt Flag is set". Section
/// 20.5.6: the byte is in TWSD.
#[test]
fn a_master_write_sets_twasif_and_then_twdif_for_each_byte() {
    let mut mcu = slave(TWEN);
    let master = master(&mut mcu, |c| write_all(c, [OWN, 0x5A, 0xC3]));
    let mut bytes = Vec::new();
    let (acknowledged, log) = serve(&mut mcu, &master, |mcu, _| {
        bytes.push(get(mcu, TWSD));
        set(mcu, TWSCRB, RESPOND);
    });
    assert_eq!(acknowledged, [true; 3]);
    assert_eq!(log, [ADDRESSED, DATA, DATA]);
    assert_eq!(bytes, [OWN, 0x5A, 0xC3]);
    let bus = bus(&mcu);
    assert_eq!([mcu.nets().level(bus.scl), mcu.nets().level(bus.sda)], [Level::High; 2]);
}

/// Figure 20-11: the software acts after the address with its direction, and
/// after a byte from the master, and the acknowledge of either comes after
/// that. Section 20.4: "When an interrupt flag is set, the SCL line is forced
/// low."
#[test]
fn the_slave_holds_scl_before_it_acknowledges() {
    let mut mcu = slave(TWEN);
    let _master = master(&mut mcu, |c| write_all(c, [OWN, 0xFF]));
    let nets = bus(&mcu);
    // The START's fall and those after eight bits, and after nine more.
    for falls in [9, 18] {
        run_to_flag(&mut mcu);
        let time = mcu.sim.now();
        // The master lets SCL go meanwhile, and SDA for the acknowledge.
        mcu.advance_to(time + Time::from_us(100)).unwrap();
        assert_eq!(times(&mcu, nets.scl, Level::Low).len(), falls);
        assert_eq!(
            [mcu.nets().level(nets.scl), mcu.nets().level(nets.sda)],
            [Level::Low, Level::High]
        );
        set(&mut mcu, TWSCRB, RESPOND);
        mcu.run(3).unwrap();
        assert_eq!(
            [mcu.nets().level(nets.scl), mcu.nets().level(nets.sda)],
            [Level::High, Level::Low]
        );
    }
}

/// Table 20-1: with TWAA set the action is "Send NACK". Figure 20-11: after
/// that for an address the slave waits for the next START, and after a byte it
/// goes on, for a STOP or a repeated START to come (section 20.4.2).
#[test]
fn twaa_has_the_slave_not_acknowledge() {
    let mut mcu = slave(TWEN);
    let refused = master(&mut mcu, |c| write_all(c, [OWN, 0x11]));
    let (acknowledged, log) = serve(&mut mcu, &refused, |mcu, _| set(mcu, TWSCRB, TWAA | RESPOND));
    assert_eq!((acknowledged, &log[..]), ([false; 2], &[ADDRESSED][..]));

    let mut mcu = slave(TWEN);
    let last = master(&mut mcu, |c| write_all(c, [OWN, 0x11, 0x22]));
    let (acknowledged, log) = serve(&mut mcu, &last, |mcu, _| {
        let is_second = get(mcu, TWSD) == 0x22;
        set(mcu, TWSCRB, RESPOND | if is_second { TWAA } else { 0 });
    });
    assert_eq!((acknowledged, &log[..]), ([true, true, false], &[ADDRESSED, DATA, DATA][..]));
}

/// Table 20-2: the command 10 for a master write is "Execute Acknowledge
/// Action, then wait for any START (S/Sr) condition". It is answered again
/// after one.
#[test]
fn the_command_10_ends_a_master_write_after_its_acknowledge() {
    let mut mcu = slave(TWEN);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let first = [c.send(OWN).await, c.send(0x11).await, c.send(0x22).await];
        c.start().await;
        let again = c.send(OWN).await;
        c.stop().await;
        (first, again)
    });
    let (acknowledged, log) = serve(&mut mcu, &master, |mcu, status| {
        set(mcu, TWSCRB, if status & TWDIF != 0 { COMPLETE } else { RESPOND });
    });
    assert_eq!(acknowledged, ([true, true, false], true));
    assert_eq!(log, [ADDRESSED, DATA, ADDRESSED]);
}

/// Section 20.5.2: "Acknowledge action is also executed if clearing TWAIF flag
/// after address match or TWDIF flag during master transmit." Section 20.5.3:
/// "Writing a one to this bit will clear the flag."
#[test]
fn writing_a_one_to_a_flag_is_an_answer_too() {
    let mut mcu = slave(TWEN);
    let writes = master(&mut mcu, |c| write_all(c, [OWN, 0x5A]));
    let (acknowledged, log) =
        serve(&mut mcu, &writes, |mcu, status| set(mcu, TWSSRA, status & (TWDIF | TWASIF)));
    assert_eq!((acknowledged, &log[..]), ([true; 2], &[ADDRESSED, DATA][..]));

    // Writing the other flag, or zeros, clears nothing.
    let mut mcu = slave(TWEN);
    let _master = master(&mut mcu, |c| write_all(c, [OWN, 0x5A]));
    run_to_flag(&mut mcu);
    set(&mut mcu, TWSSRA, !TWASIF);
    assert_eq!(get(&mut mcu, TWSSRA), ADDRESSED);
}

// ---- sending ----

/// Section 20.4.1.1: "If ACK is sent by the slave, the slave hardware will set
/// the Data Interrupt Flag indicating data is needed for transmit." Section
/// 20.5.6: after a byte and the master's acknowledge, "The TWDIF and the TWCH
/// bits are then set." Section 20.5.3: TWRA has the acknowledge, one for none.
///
/// Figure 20-11 has the slave go on to wait for a START after a byte that the
/// master does not acknowledge, with no flag. Sections 20.4.3 and 20.5.6 have
/// the flag set after every byte, and are the ones followed.
#[test]
fn a_master_read_sets_twdif_before_the_first_byte_and_after_each() {
    let mut mcu = slave(TWEN);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let acknowledged = c.send(OWN | 1).await;
        let bytes = [c.receive(true).await, c.receive(false).await];
        c.stop().await;
        (acknowledged, bytes)
    });
    let mut replies = [0x96, 0x3C].into_iter();
    let (result, log) = serve(&mut mcu, &master, |mcu, status| {
        if status & (TWDIF | TWRA) == TWDIF {
            set(mcu, TWSD, replies.next().unwrap());
        }
        set(mcu, TWSCRB, if status & TWRA != 0 { COMPLETE } else { RESPOND });
    });
    assert_eq!(result, (true, [0x96, 0x3C]));
    assert_eq!(log, [ADDRESSED | TWDIR, DATA | TWDIR, DATA | TWDIR, DATA | TWDIR | TWRA]);
}

/// Table 20-2: the command 10 for a master read is "Wait for any START (S/Sr)
/// condition", with no acknowledge action, so that the master reads ones.
#[test]
fn the_command_10_ends_a_master_read() {
    // To the address, and to the first byte's flag.
    for (flag, address_acknowledged) in [(TWASIF, false), (TWDIF, true)] {
        let mut mcu = slave(TWEN);
        let master = master(&mut mcu, |c| async move {
            c.start().await;
            let acknowledged = c.send(OWN | 1).await;
            let byte = c.receive(false).await;
            c.stop().await;
            (acknowledged, byte)
        });
        let (result, _) = serve(&mut mcu, &master, |mcu, status| {
            set(mcu, TWSCRB, if status & flag != 0 { COMPLETE } else { RESPOND });
        });
        assert_eq!(result, (address_acknowledged, 0xFF));
    }
}

/// Section 20.4.3: "If the master indicates NACK, the slave must stop
/// transmitting data".
#[test]
fn a_byte_that_is_not_acknowledged_is_the_last_whatever_the_command() {
    let mut mcu = slave(TWEN);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        c.send(OWN | 1).await;
        let bytes = [c.receive(false).await, c.receive(false).await];
        c.stop().await;
        bytes
    });
    let (bytes, log) = serve(&mut mcu, &master, |mcu, _| {
        set(mcu, TWSD, 0);
        set(mcu, TWSCRB, RESPOND);
    });
    assert_eq!((bytes, log.len()), ([0x00, 0xFF], 3));
}

// ---- smart mode ----

/// Section 20.5.1: "When this bit is set the TWI slave enters Smart Mode, where
/// the Acknowledge Action is sent immediately after the TWI data register
/// (TWSD) has been read. Acknowledge Action is defined by the TWAA bit in
/// TWSCRB."
#[test]
fn reading_twsd_in_smart_mode_acknowledges() {
    let mut mcu = slave(TWEN | TWSME);
    let master = master(&mut mcu, |c| write_all(c, [OWN, 0x11, 0x22]));
    let mut bytes = Vec::new();
    let (acknowledged, log) = serve(&mut mcu, &master, |mcu, _| {
        set(mcu, TWSCRB, if bytes.len() == 2 { TWAA } else { 0 });
        assert_eq!(get(mcu, TWSSRA) & TWCH, TWCH);
        bytes.push(get(mcu, TWSD));
        assert_eq!(get(mcu, TWSSRA), TWAS);
    });
    assert_eq!(acknowledged, [true, true, false]);
    assert_eq!((bytes, log), (vec![OWN, 0x11, 0x22], vec![ADDRESSED, DATA, DATA]));
}

/// Section 20.5.6: "Accessing TWSD will clear the slave interrupt flags and the
/// TWCH bit." Tables 20-1 and 20-2 have the commands act by the flags after an
/// access without smart mode, so that only smart mode has this.
#[test]
fn writing_twsd_in_smart_mode_sends_it() {
    let mut mcu = slave(TWEN | TWSME);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        c.send(OWN | 1).await;
        let bytes = [c.receive(true).await, c.receive(false).await];
        c.stop().await;
        bytes
    });
    let mut replies = [0x96, 0x3C].into_iter();
    let (bytes, _) = serve(&mut mcu, &master, |mcu, status| match status & (TWASIF | TWRA) {
        TWASIF => assert_eq!(get(mcu, TWSD), OWN | 1),
        TWRA => set(mcu, TWSCRB, COMPLETE),
        _ => set(mcu, TWSD, replies.next().unwrap()),
    });
    assert_eq!(bytes, [0x96, 0x3C]);
}

/// Without smart mode TWSD can be read more than once, and the command acts.
#[test]
fn reading_twsd_without_smart_mode_answers_nothing() {
    let mut mcu = slave(TWEN);
    let _master = master(&mut mcu, |c| write_all(c, [OWN]));
    run_to_flag(&mut mcu);
    assert_eq!([get(&mut mcu, TWSD), get(&mut mcu, TWSD)], [OWN; 2]);
    assert_eq!(get(&mut mcu, TWSSRA), ADDRESSED);
}

// ---- addresses ----

/// Which of `addresses` a slave with TWSCRA, TWSA and TWSAM acknowledges, as
/// written to with their direction bits.
fn answered<const N: usize>(
    [control, twsa, twsam]: [u8; 3],
    addresses: [u8; N],
) -> ([bool; N], Vec<u8>) {
    let mut mcu = slave(TWEN | control);
    set(&mut mcu, TWSA, twsa);
    set(&mut mcu, TWSAM, twsam);
    let master = master(&mut mcu, move |c| async move {
        let mut acknowledged = [false; N];
        for (address, acknowledged) in addresses.into_iter().zip(&mut acknowledged) {
            [*acknowledged] = write_all(c, [address]).await;
        }
        acknowledged
    });
    serve(&mut mcu, &master, respond)
}

/// Section 20.4.1: "If the received address is not a match, the slave will not
/// acknowledge the address and wait for a new START condition."
#[test]
fn only_the_slaves_address_is_answered() {
    let (acknowledged, log) = answered([0, OWN, 0], [OWN + 2, 0, OWN]);
    assert_eq!((acknowledged, &log[..]), ([false, false, true], &[ADDRESSED][..]));
}

/// Section 20.5.5: "If the mask bit is one the address match between the
/// incoming address bit and the corresponding bit in TWSA is ignored."
#[test]
fn twsam_masks_bits_of_the_address() {
    let (acknowledged, _) = answered([0, OWN, 0b110 << 1], [0x40 << 1, 0x46 << 1, 0x43 << 1]);
    assert_eq!(acknowledged, [true, true, false]);
}

/// Section 20.5.5: "If TWAE is set to one, TWSAM can be loaded with a second
/// slave address in addition to the TWSA register."
#[test]
fn twae_makes_twsam_a_second_address() {
    let second = 0x23 << 1;
    let (acknowledged, _) = answered([0, OWN, second | TWAE], [OWN, second, 0x62 << 1, 0x02 << 1]);
    assert_eq!(acknowledged, [true, true, false, false]);
}

/// Section 20.5.4: "Setting TWSA0 enables general call address recognition
/// logic."
#[test]
fn twsa0_answers_the_general_call() {
    let (acknowledged, log) = answered([0, OWN | GENERAL_CALL, 0], [0, OWN, OWN + 2]);
    assert_eq!((acknowledged, log.len()), ([true, true, false], 2));
}

/// Section 20.5.4: "If TWPME in TWSCRA is set, the address match logic responds
/// to all addresses transmitted on the TWI bus."
#[test]
fn twpme_answers_every_address() {
    let mut seen = Vec::new();
    let mut mcu = slave(TWEN | TWPME);
    let master = master(&mut mcu, |c| async move {
        [write_all(c, [0]).await, write_all(c, [0x11 << 1]).await, write_all(c, [0xFE]).await]
    });
    let (acknowledged, _) = serve(&mut mcu, &master, |mcu, _| {
        seen.push(get(mcu, TWSD));
        set(mcu, TWSCRB, RESPOND);
    });
    assert_eq!((acknowledged, seen), ([[true]; 3], vec![0, 0x11 << 1, 0xFE]));
}

// ---- START, STOP and bus errors ----

/// Section 20.5.1: "Setting the Stop Interrupt Enable (TWSIE) bit will set the
/// TWASIF in the TWSSRA register when a STOP condition is detected." Section
/// 20.5.3 has TWAS zero then, and names TWASIE for TWSIE: the bit's own
/// description is the one followed.
#[test]
fn a_stop_sets_twasif_with_twsie() {
    for (enable, stops) in [(TWSIE, 1), (TWASIE, 0), (0, 0)] {
        let mut mcu = slave(TWEN | enable);
        let master = master(&mut mcu, |c| write_all(c, [OWN, 0x11]));
        let (_, log) = serve(&mut mcu, &master, respond);
        assert_eq!(log[..2], [ADDRESSED, DATA]);
        assert_eq!(log[2..], [TWASIF | TWCH, 0][..stops], "{enable:#b}");
    }
}

/// Section 20.5.3: "a STOP condition on the bus will also set TWASIF", whomever
/// the transfer was for. The flag holds SCL from the next fall on, that of the
/// next START, until it is cleared.
#[test]
fn twasif_of_a_stop_holds_the_next_transfer() {
    let mut mcu = slave(TWEN | TWSIE);
    let master = master(&mut mcu, |c| async move {
        write_all(c, [OWN + 2]).await;
        write_all(c, [OWN]).await
    });
    run_to_flag(&mut mcu);
    assert_eq!(get(&mut mcu, TWSSRA), TWASIF | TWCH);
    let scl = bus(&mcu).scl;
    assert_eq!(mcu.nets().level(scl), Level::High);
    // The START, and nine clocks and the STOP before it.
    mcu.advance_to(Time::from_us(500)).unwrap();
    assert_eq!(mcu.nets().level(scl), Level::Low);
    assert_eq!(times(&mcu, scl, Level::Low).len(), 11);
    let (acknowledged, log) = serve(&mut mcu, &master, respond);
    assert_eq!((acknowledged, &log[..]), ([true], &[TWASIF | TWCH, ADDRESSED, TWASIF | TWCH][..]));
}

/// Section 20.5.3: "STOP condition will set the flag only if system clock is
/// faster than the minimum bus free time between STOP and START", which is
/// 1.3 us in table 25-10. At 1 MHz it is, and at 500 kHz it is not.
#[test]
fn a_stop_sets_no_flag_with_a_slow_system_clock() {
    for (clkps, flag) in [(3, TWASIF | TWCH), (4, 0)] {
        let mut mcu = build_for(board(), |a| {
            a.ldi(16, OWN).sts(TWSA, 16).ldi(16, TWEN | TWSIE).sts(TWSCRA, 16);
            a.ldi(17, clkps).ldi(16, 0xD8).sts(CCP, 16).sts(CLKPR, 17);
            let idle = a.here();
            a.nop().rjmp(idle);
        });
        let _master = master(&mut mcu, |c| async move {
            c.cx.delay(Time::from_us(100)).await;
            write_all(c, [OWN + 2]).await
        });
        assert_eq!(mcu.run(1_000_000), Ok(Stop::Requested));
        assert_eq!(get(&mut mcu, TWSSRA), flag, "CLKPS {clkps}");
    }
}

/// Figure 20-11: a repeated START in place of a byte goes to the next address,
/// with no flag of its own.
#[test]
fn a_repeated_start_begins_the_next_address() {
    let mut mcu = slave(TWEN | TWSIE);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let written = [c.send(OWN).await, c.send(0x11).await];
        c.start().await;
        let read = c.send(OWN | 1).await;
        let byte = c.receive(false).await;
        c.stop().await;
        (written, read, byte)
    });
    let (result, log) = serve(&mut mcu, &master, |mcu, status| {
        if status & (TWDIF | TWDIR | TWRA) == TWDIF | TWDIR {
            set(mcu, TWSD, 0x22);
        }
        set(mcu, TWSCRB, RESPOND);
    });
    assert_eq!(result, ([true; 2], true, 0x22));
    let read = [ADDRESSED, DATA, DATA | TWRA].map(|status| status | TWDIR);
    let stop = TWASIF | TWCH | TWRA | TWDIR;
    assert_eq!(log, [ADDRESSED, DATA, read[0], read[1], read[2], stop]);
}

/// Section 20.5.3, TWBE: "An illegal bus condition occurs if a Repeated START
/// or STOP condition is detected, and the number of bits from the previous
/// START condition is not a multiple of nine." The slave answers the next
/// address, and "This bit is cleared by writing a one to it."
#[test]
fn a_condition_within_a_byte_sets_twbe() {
    for stop in [true, false] {
        let mut mcu = slave(TWEN);
        let master = master(&mut mcu, move |c| async move {
            c.start().await;
            for _ in 0..3 {
                c.clock(true).await;
            }
            if stop {
                c.stop().await;
            }
            write_all(c, [OWN, 0x5A]).await
        });
        let (acknowledged, log) = serve(&mut mcu, &master, respond);
        assert_eq!(acknowledged, [true; 2]);
        assert_eq!(log, [ADDRESSED | TWBE, DATA | TWBE]);
        set(&mut mcu, TWSSRA, !TWBE);
        assert_eq!(get(&mut mcu, TWSSRA), TWAS | TWBE);
        set(&mut mcu, TWSSRA, TWBE);
        assert_eq!(get(&mut mcu, TWSSRA), TWAS);
    }
}

/// Section 20.4.1: "A START condition immediately followed by a STOP condition,
/// is an illegal operation and the Bus Error flag is set."
#[test]
fn a_stop_right_after_a_start_sets_twbe() {
    let mut mcu = slave(TWEN);
    let master = master(&mut mcu, |c| async move {
        c.sda(false);
        c.wait().await;
        c.sda(true);
    });
    assert_eq!(serve(&mut mcu, &master, respond), ((), vec![]));
    assert_eq!(get(&mut mcu, TWSSRA), TWBE);
}

/// A slave that is enabled during a transfer waits for the next START, and does
/// not take the STOP for an error, as it has seen no START.
#[test]
fn a_slave_enabled_in_a_transfer_waits_for_the_next() {
    let mut mcu = slave(0);
    let master = master(&mut mcu, |c| async move {
        let first = write_all(c, [OWN, 0x11]).await;
        (first, write_all(c, [OWN]).await)
    });
    // In the address, whose clocks take 10 us each.
    mcu.advance_to(Time::from_us(50)).unwrap();
    set(&mut mcu, TWSCRA, TWEN);
    let (acknowledged, log) = serve(&mut mcu, &master, respond);
    assert_eq!((acknowledged, &log[..]), (([false; 2], [true]), &[ADDRESSED][..]));
}

// ---- registers, interrupts and pins ----

/// Section 20.5: which bits read back. TWCMD "are strobed and always read
/// zero".
#[test]
fn reserved_bits_and_twcmd_read_as_zero() {
    let mut mcu = slave(0);
    // Without TWEN, and with TWCMD 00, as the others need a flag.
    for (addr, written, read) in [
        (TWSCRA, 0xF7, 0xB7),
        (TWSCRB, 0xFC, 0x0C),
        (TWSA, 0xFF, 0xFF),
        (TWSAM, 0xFF, 0xFF),
        (TWSSRA, 0xFF, 0x00),
    ] {
        set(&mut mcu, addr, written);
        assert_eq!(get(&mut mcu, addr), read, "{addr:#x}");
    }
}

/// Section 20.5.1: TWASIE and TWDIE enable the interrupt of TWASIF and TWDIF.
/// Table 9-1: it is vector 30, at 0x1D. The program answers it in its handler,
/// and counts in r20.
#[test]
fn each_flag_has_an_interrupt_enable() {
    for (enables, handled) in [(TWASIE, 1), (TWASIE | TWDIE, 2), (TWDIE, 0)] {
        let mut mcu = firmware(TWEN | enables, |_| {});
        let master = master(&mut mcu, |c| write_all(c, [OWN, 0x5A]));
        // With an enable missing, the slave holds SCL for good.
        let ended = mcu.run(20_000);
        assert_eq!(mcu.cpu.r[20], handled, "{enables:#b}");
        if handled == 2 {
            assert_eq!(ended, Ok(Stop::Requested));
            assert_eq!(mcu.sim.result_take(&master), Some([true; 2]));
            assert_eq!(mcu.cpu.r[19], 0x5A);
        } else {
            assert_eq!(ended, Ok(Stop::Deadline));
        }
    }
}

/// A chip with `control` in TWSCRA whose handler reads TWSD to r19, and answers
/// with the command 11. `then` is before it idles, with interrupts enabled.
fn firmware(control: u8, then: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board(), |a| {
        a.rjmp(0x20);
        while a.here() < 0x1D {
            a.nop();
        }
        a.rjmp(0x30);
        while a.here() < 0x20 {
            a.nop();
        }
        a.ldi(16, OWN).sts(TWSA, 16).ldi(16, control).sts(TWSCRA, 16).sei();
        then(a);
        let idle = a.here();
        a.nop().rjmp(idle);
        while a.here() < 0x30 {
            a.nop();
        }
        a.lds(19, TWSD).subi(20, 0xFF).ldi(16, RESPOND).sts(TWSCRB, 16).reti();
    })
}

/// Table 10-4: TWEN overrides the direction and the value of PA4 and PA6, which
/// then only pull low, and leaves their pull-ups to PUEx.
#[test]
fn twen_takes_the_pins_from_the_port() {
    let mut mcu = slave(0);
    mcu.sim.allow(FindingKind::FloatingInput);
    set(&mut mcu, DDRA, PINS);
    set(&mut mcu, PORTA, PINS);
    let bus = bus(&mcu);
    let lines = |mcu: &mut Standalone| {
        mcu.run(3).unwrap();
        [bus.scl, bus.sda].map(|net| mcu.nets().level(net))
    };
    assert_eq!(lines(&mut mcu), [Level::High; 2]);
    set(&mut mcu, TWSCRA, TWEN);
    assert_eq!(lines(&mut mcu), [Level::Floating; 2]);
    set(&mut mcu, PUEA, PINS);
    assert_eq!(lines(&mut mcu), [Level::High; 2]);
    set(&mut mcu, PORTA, 0);
    assert_eq!(lines(&mut mcu), [Level::High; 2]);
    set(&mut mcu, TWSCRA, 0);
    assert_eq!(lines(&mut mcu), [Level::Low; 2]);
}

/// Table 25-10: without TWHNM a line is sure to read low up to 0.3 VCC and high
/// from 0.7 VCC, and with it up to 0.4 VCC and from 0.5 VCC. A START of a line
/// at 5 V to one at 1.75 V is one only with TWHNM.
#[test]
fn twhnm_moves_the_thresholds() {
    for (twhnm, findings) in [(0, 1), (TWHNM, 0)] {
        let mut mcu = slave(TWEN);
        mcu.sim.allow(FindingKind::UnknownInput);
        set(&mut mcu, TWSCRB, twhnm);
        let bus = bus(&mcu);
        let mut bench = mcu.sim.component_build("U2", None).on(mcu.rails);
        let [scl, sda] =
            [bus.scl, bus.sda].map(|net| bench.driver_add(net, Electrical::PLACEHOLDER));
        mcu.drive(scl, Drive::High);
        mcu.drive(sda, Drive::High);
        mcu.run(10).unwrap();
        // 0.35 of 5 V.
        mcu.drive(sda, Drive::Voltage(Voltage::from_uv(1_750_000)));
        mcu.run(10).unwrap();
        mcu.drive(sda, Drive::High);
        mcu.run(10).unwrap();
        let found: Vec<_> = mcu.sim.findings().iter().map(|finding| finding.kind).collect();
        assert_eq!(found, vec![FindingKind::UnknownInput; findings], "TWHNM {twhnm:#x}");
        // START and STOP, or neither.
        assert_eq!(get(&mut mcu, TWSSRA), if findings == 0 { TWBE } else { 0 });
    }
}

/// The slave sets SDA for the acknowledge, lets SCL go a cycle later, and lets
/// SDA go a cycle after SCL falls. Section 20.3.3: "the SDA value can only be
/// changed during the low period of the clock".
#[test]
fn sda_changes_only_while_scl_is_low() {
    let mut mcu = slave(TWEN);
    let _master = master(&mut mcu, |c| write_all(c, [OWN]));
    run_to_flag(&mut mcu);
    // The master lets both lines go meanwhile.
    mcu.advance_to(mcu.sim.now() + Time::from_us(20)).unwrap();
    let answered = mcu.time_of_cycle(mcu.cycles());
    set(&mut mcu, TWSCRB, RESPOND);
    mcu.advance_to(answered + Time::from_us(12)).unwrap();
    let bus = bus(&mcu);
    let next =
        |net, to, after| times(&mcu, net, to).into_iter().find(|&time| time >= after).unwrap();
    let acknowledge = next(bus.sda, Level::Low, answered);
    let rose = next(bus.scl, Level::High, answered);
    assert_eq!(rose - acknowledge, CYCLE);
    let fell = next(bus.scl, Level::Low, rose);
    let let_go = next(bus.sda, Level::High, rose);
    assert!(let_go > fell && let_go - fell <= CYCLE + CYCLE, "{fell:?} {let_go:?}");
}

// ---- sleep ----

/// MCUCR's SE, and SM1:0 of each mode in table 7-2.
const SE: u8 = 1 << 5;
const MODES: [u8; 4] = [0, 0b01 << 3, 0b10 << 3, 0b11 << 3];

fn sleeps(mode: u8) -> impl Fn(&mut Asm) {
    move |a| {
        a.ldi(16, SE | mode).sts(MCUCR, 16).word(0x9588);
    }
}

/// Section 20.2: "The slave logic continues to operate in all sleep modes,
/// including Power down. This enables the slave to wake up from sleep on TWI
/// address match." Section 20.3.7 has the clock stretched during the wake-up.
#[test]
fn an_address_wakes_the_chip_from_every_sleep_mode() {
    for mode in MODES {
        let mut mcu = firmware(TWEN | TWASIE | TWDIE, sleeps(mode));
        let master = master(&mut mcu, |c| async move {
            let other = write_all(c, [OWN + 2, 0x11]).await;
            (other, write_all(c, [OWN, 0x5A]).await)
        });
        mcu.advance_to(Time::from_us(150)).unwrap();
        assert!(mcu.cpu.sleeping, "{mode:#b}");
        assert_eq!(mcu.run(1_000_000), Ok(Stop::Requested), "{mode:#b}");
        assert!(mcu.sim.findings().is_empty());
        assert_eq!(mcu.sim.result_take(&master), Some(([false; 2], [true; 2])), "{mode:#b}");
        assert_eq!((mcu.cpu.r[19], mcu.cpu.r[20]), (0x5A, 2), "{mode:#b}");
    }
}

/// Table 7-1, note 2: "Address match interrupt, only", of the TWI's wake-up in
/// the modes other than idle.
#[test]
fn a_byte_wakes_the_chip_from_idle_mode_only() {
    for mode in MODES {
        let mut mcu = build_for(board(), |a| {
            a.rjmp(0x20);
            while a.here() < 0x20 {
                a.reti();
            }
            a.ldi(16, OWN).sts(TWSA, 16).ldi(16, TWEN | TWDIE).sts(TWSCRA, 16).sei();
            let wait = a.here();
            // sbrs r17, 6
            a.lds(17, TWSSRA).word(0xFF16).rjmp(wait);
            a.ldi(16, RESPOND).sts(TWSCRB, 16);
            sleeps(mode)(a);
            a.halt();
        });
        let _master = master(&mut mcu, |c| write_all(c, [OWN, 0x5A]));
        mcu.advance_to(Time::from_ms(1)).unwrap();
        assert_eq!(mcu.cpu.sleeping, mode != 0, "{mode:#b}");
        assert_eq!(get(&mut mcu, TWSSRA), DATA);
    }
}

/// Section 20.5.3: a STOP sets TWASIF only with a system clock that is fast
/// enough, and in power-down mode it stands still (section 7.1.3).
#[test]
fn a_stop_sets_no_flag_in_power_down_mode() {
    for (mode, flag) in [(MODES[0], TWASIF | TWCH), (MODES[2], 0)] {
        let mut mcu = firmware(TWEN | TWSIE, sleeps(mode));
        let master = master(&mut mcu, |c| write_all(c, [OWN + 2]));
        assert_eq!(mcu.run(1_000_000), Ok(Stop::Requested));
        assert_eq!(mcu.sim.result_take(&master), Some([false]));
        assert_eq!(get(&mut mcu, TWSSRA), flag, "{mode:#b}");
    }
}

// ---- what faults ----

/// Section 20.5.6: TWSD "can only be accessed when the SCL line is held low by
/// the slave, i.e. when TWCH is set".
#[test]
fn accessing_twsd_while_scl_is_not_held_is_undefined() {
    let mut mcu = slave(TWEN);
    let fault = undefined("accessing TWSD while the TWI does not hold SCL low (TWSSRA TWCH)");
    assert_eq!(mcu.read(TWSD.into(), Size::Byte), Err(fault.clone()));
    assert_eq!(mcu.write(TWSD.into(), Size::Byte, 0), Err(fault));
}

/// Table 20-2: 01 is reserved, and "The type of operation depends on the TWI
/// slave interrupt flags", so that there is none without. Table 20-1 leaves the
/// acknowledge to the reading of TWSD in smart mode. Section 20.5.6 describes
/// no other access to TWSD in it.
#[test]
fn what_the_tables_of_commands_leave_open_is_undefined() {
    let mut mcu = slave(TWEN);
    for (command, what) in [
        (0b01, "the reserved command 01 to the TWI (TWSCRB TWCMD)"),
        (RESPOND, "a command to the TWI with neither TWDIF nor TWASIF set (TWSCRB TWCMD)"),
    ] {
        assert_eq!(mcu.write(TWSCRB.into(), Size::Byte, command.into()), Err(undefined(what)));
    }
    let mut mcu = slave(TWEN | TWSME);
    let _master = master(&mut mcu, |c| write_all(c, [OWN]));
    run_to_flag(&mut mcu);
    for (addr, what) in [
        (
            TWSCRB,
            "a command to the TWI in smart mode for a byte it has not acknowledged (TWSCRB \
             TWCMD, TWSCRA TWSME)",
        ),
        (
            TWSD,
            "writing TWSD in smart mode with no byte to send, or reading it with none to \
             acknowledge (TWSCRA TWSME)",
        ),
    ] {
        assert_eq!(mcu.write(addr.into(), Size::Byte, RESPOND.into()), Err(undefined(what)));
    }
}

/// Another device that acknowledges the address the slave refuses.
#[test]
fn a_collision_is_unmodelled() {
    let mut mcu = slave(TWEN);
    let _master = master(&mut mcu, |c| async move {
        c.start().await;
        for bit in (0..8).rev() {
            c.clock(OWN >> bit & 1 != 0).await;
        }
        c.clock(false).await
    });
    run_to_flag(&mut mcu);
    set(&mut mcu, TWSCRB, TWAA | RESPOND);
    let what = "a collision, SDA held low where the TWI sends a one or does not acknowledge \
                (TWSSRA TWC)";
    let fault = in_peripheral("TWI", PeripheralFault::Unmodelled { what });
    assert_eq!(mcu.run(1_000), Err(in_u1(PART, fault)));
    // It has not made up its flag either.
    assert_eq!(get(&mut mcu, TWSSRA) & TWC, 0);
}

/// The datasheet does not say what happens.
#[test]
fn disabling_the_twi_that_holds_scl_is_undefined() {
    let mut mcu = slave(TWEN);
    let _master = master(&mut mcu, |c| write_all(c, [OWN]));
    run_to_flag(&mut mcu);
    let what = "disabling the TWI while it holds SCL low (TWSCRA TWEN, TWSSRA TWCH)";
    assert_eq!(mcu.write(TWSCRA.into(), Size::Byte, 0), Err(undefined(what)));
}

/// UM10204 gives address 0 with the read bit to the START byte. The datasheet
/// says nothing of it.
#[test]
fn the_general_call_with_the_read_bit_is_undefined() {
    let mut mcu = slave(TWEN);
    set(&mut mcu, TWSA, OWN | GENERAL_CALL);
    let _master = master(&mut mcu, |c| write_all(c, [1]));
    let what = "the general call address with the read bit, for the TWI";
    assert_eq!(mcu.run(1_000_000), Err(undefined(what)));
}

/// Section 7.2: "The peripheral should in most cases be disabled before
/// stopping the clock."
#[test]
fn prtwi_with_the_twi_enabled_is_unmodelled() {
    let mut mcu = slave(TWEN);
    let what = "stopping the clock of the TWI while it is enabled (PRR PRTWI, TWSCRA TWEN)";
    let fault: ComponentFault = in_peripheral("TWI", PeripheralFault::Unmodelled { what });
    set(&mut mcu, PRR, 1 << 7);
    assert_eq!(mcu.run(10), Err(in_u1(PART, fault)));
}
