//! The TWI as slave, with a controller from `microsim-proto` as the master
//! on the bus at 100 kHz, which puts pull-ups on it.

use microsim_asm::avr_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::sim::{Task, Time};
use microsim_core::{FindingKind, PeripheralFault};
use microsim_proto::i2c::testing::Controller;

use super::super::{TWAR, TWCR, TWDR, TWEA, TWEN, TWIE, TWINT, TWSR, TWSTA, TWSTO, status};
use super::{bus, cycle, times, twi_fault};
use crate::atmega328p::{Standalone, Stop};
use crate::exint::{EIMSK, PCICR, PCMSK1};
use crate::system::SMCR;
use crate::testing::{build, build_for, crystal_for, elf_load};
use crate::{atmega168p, atmega328p};

/// TWAR with the slave's address, 0x42.
const OWN: u8 = 0x42 << 1;

/// What the slave writes to TWCR to answer TWINT, unless a test says
/// otherwise.
const ANSWER: u8 = TWINT | TWEA | TWEN;

/// A slave. TWAR is r24, TWAMR r25 and TWCR to begin with r23. At each
/// TWINT it logs TWSR and TWDR from 0x0100 on, loads TWDR from 0x0200 on for
/// status 0xA8 and 0xB8, waits 3 × (r21 + 1) cycles and writes TWCR with
/// r22, or r20 for status 0xA0. It stops at status 0x08.
const SLAVE: &[u8] = avr_asm!(
    "
        sts TWAR, r24
        sts TWAMR, r25
        sts TWCR, r23
        ldi r26, 0x00
        ldi r27, 0x01
        ldi r28, 0x00
        ldi r29, 0x02
    wait:
        lds r16, TWCR
        sbrs r16, TWINT
        rjmp wait
        lds r17, TWSR
        andi r17, 0xF8
        st X+, r17
        cpi r17, 0x08
        breq done
        lds r18, TWDR
        st X+, r18
        mov r19, r22
        cpi r17, 0xA0
        brne 1f
        mov r19, r20
    1:  cpi r17, 0xA8
        breq reply
        cpi r17, 0xB8
        brne answer
    reply:
        ld r18, Y+
        sts TWDR, r18
    answer:
        mov r18, r21
    2:  subi r18, 1
        brcc 2b
        sts TWCR, r19
        rjmp wait
    done:
        rjmp done
    "
);

/// For r21, so that TWCR is written 1 µs after TWDR at 16 MHz, as the erratum
/// of DS80000855C section 2.3.1 asks for.
const DELAY: u8 = 5;

/// A slave at TWAR `twar` with TWAMR `twamr`, answering each TWINT with
/// `answer`, and sending `replies` in turn.
fn slave(twar: u8, twamr: u8, answer: u8, replies: &[u8]) -> Standalone {
    let mut mcu = elf_load(SLAVE);
    mcu.cpu.r[20..=25].copy_from_slice(&[answer, DELAY, answer, TWEA | TWEN, twar, twamr]);
    for (addr, &byte) in (0x200..).zip(replies) {
        mcu.write(addr, Size::Byte, u32::from(byte)).unwrap();
    }
    mcu
}

/// What the slave logged: status codes and TWDR in turn.
fn log(mcu: &mut Standalone) -> Vec<u8> {
    let end = u16::from_le_bytes([mcu.cpu.r[26], mcu.cpu.r[27]]);
    (0x100..end).map(|addr| mcu.read(u32::from(addr), Size::Byte).unwrap() as u8).collect()
}

/// A controller on the bus that runs `script` from 10 µs on, and ends the
/// run 20 µs after it.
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

/// Run until the controller is done, and return what it returned.
fn finish<T: 'static>(mcu: &mut Standalone, master: &Task<T>) -> T {
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Requested));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    mcu.sim.result_take(master).expect("the controller is done")
}

// ---- slave receiver ----

/// SLA+W with the slave's own address, data bytes and a STOP give the status
/// codes of table 22-4: 0x60, 0x80 for each byte, with the byte in TWDR,
/// and 0xA0. SCL is not pulled low after the STOP.
///
/// Section 22.7.3: "After its own slave address and the write bit have been
/// received, the TWINT Flag is set and a valid status code can be read from
/// TWSR." Section 22.5.3: TWDR has "the address or data bytes received".
#[test]
fn a_slave_receiver_takes_bytes_with_the_status_codes_of_table_22_4() {
    let mut mcu = slave(OWN, 0, ANSWER, &[]);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let acknowledged = [c.send(OWN).await, c.send(0x5A).await, c.send(0xC3).await];
        c.stop().await;
        acknowledged
    });
    assert_eq!(finish(&mut mcu, &master), [true; 3]);
    assert_eq!(log(&mut mcu), [0x60, OWN, 0x80, 0x5A, 0x80, 0xC3, 0xA0, 0xC3]);
    let bus = bus(&mcu);
    assert_eq!([mcu.nets().level(bus.scl), mcu.nets().level(bus.sda)], [Level::High; 2]);
}

/// With TWEA cleared, the slave receiver does not acknowledge the next
/// byte, which is status 0x88, and is no longer addressed: the STOP after
/// it is no status.
///
/// Section 22.7.3: "If the TWEA bit is reset during a transfer, the TWI will
/// return a "Not Acknowledge" ("1") to SDA after the next received data
/// byte." Table 22-4, 0x88: "Switched to the not addressed Slave mode".
#[test]
fn clearing_twea_has_the_slave_receiver_not_acknowledge_the_next_byte() {
    let mut mcu = slave(OWN, 0, TWINT | TWEN, &[]);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let acknowledged = [c.send(OWN).await, c.send(0x5A).await];
        c.stop().await;
        acknowledged
    });
    assert_eq!(finish(&mut mcu, &master), [true, false]);
    assert_eq!(log(&mut mcu), [0x60, OWN, 0x88, 0x5A]);
}

/// The slave holds SCL low while TWINT is set, which stretches the master's
/// clock.
///
/// Section 22.5.5: "As long as the TWINT Flag is set, the SCL line is held
/// low."
#[test]
fn the_slave_holds_scl_low_while_twint_is_set() {
    let mut mcu = slave(OWN, 0, ANSWER, &[]);
    // Each answer waits 3 × 201 cycles.
    mcu.cpu.r[21] = 200;
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let acknowledged = [c.send(OWN).await, c.send(0x5A).await];
        c.stop().await;
        acknowledged
    });
    assert_eq!(finish(&mut mcu, &master), [true; 2]);
    assert_eq!(log(&mut mcu), [0x60, OWN, 0x80, 0x5A, 0xA0, 0x5A]);
    let scl = bus(&mcu).scl;
    let (falls, rises) = (times(&mcu, scl, Level::Low), times(&mcu, scl, Level::High));
    // The START's fall, then the falls that end SLA+W's nine clocks.
    let ninth = falls[9];
    let rise = *rises.iter().find(|&&time| time > ninth).unwrap();
    assert!(rise - ninth > cycle(603), "SCL low for {:?}", rise - ninth);
}

// ---- slave transmitter ----

/// SLA+R with the slave's own address has it send TWDR, with the status
/// codes of table 22-5: 0xA8, 0xB8 for a byte acknowledged and 0xC0 for one
/// not.
///
/// Section 22.7.4: "If the direction bit is "1" (read), the TWI will
/// operate in ST mode". Table 22-5, 0xB8: "Data byte in TWDR has been
/// transmitted; ACK has been received", and 0xC0, "NOT ACK has been
/// received".
#[test]
fn a_slave_transmitter_sends_bytes_with_the_status_codes_of_table_22_5() {
    let mut mcu = slave(OWN, 0, ANSWER, &[0x96, 0x3C]);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let acknowledged = c.send(OWN | 1).await;
        let bytes = [c.receive(true).await, c.receive(false).await];
        c.stop().await;
        (acknowledged, bytes)
    });
    assert_eq!(finish(&mut mcu, &master), (true, [0x96, 0x3C]));
    assert_eq!(log(&mut mcu), [0xA8, OWN | 1, 0xB8, 0x96, 0xC0, 0x3C]);
}

/// What `revision` of an ATmega328P at 16 MHz finds as a slave transmitter that
/// writes TWCR `cycles` after TWDR, for a master that reads a byte.
fn found_as_transmitter(revision: &str, cycles: usize) -> Vec<FindingKind> {
    let mut board = crystal_for(atmega328p::device(), 16_000_000);
    board.config = board.config.revision(revision).unwrap();
    let mut mcu = build_for(board, |a| {
        a.ldi(16, OWN).ldi(17, TWEA | TWEN).ldi(18, 0x96).ldi(19, ANSWER);
        a.sts(TWAR, 16).sts(TWCR, 17);
        let wait = a.here();
        // SBRS r20, 7, which is TWINT.
        a.lds(20, TWCR).word(0xFF47).rjmp(wait);
        a.sts(TWDR, 18);
        // STS takes two cycles.
        for _ in 2..cycles {
            a.nop();
        }
        a.sts(TWCR, 19);
        let spin = a.here();
        a.nop().rjmp(spin);
    });
    mcu.sim.allow(FindingKind::Erratum);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        c.send(OWN | 1).await;
        c.receive(false).await
    });
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Requested));
    assert_eq!(mcu.sim.result_take(&master), Some(0x96), "the byte goes out");
    mcu.sim.findings().iter().map(|finding| finding.kind).collect()
}

/// DS80000855C section 2.3.1, of revision D alone: "When running the device as
/// a TWI slave with a system clock above 2 MHz, the data setup time for the
/// first bit after ACK may, in some cases, be too short." The workaround is "a
/// delay between setting TWDR and TWCR", without its length. Two STS at 2 MHz
/// are 1 µs apart, which the model takes for enough.
#[test]
fn twcr_written_soon_after_twdr_is_a_finding_as_slave_transmitter() {
    assert_eq!(found_as_transmitter("D", 2), [FindingKind::Erratum]);
    assert_eq!(found_as_transmitter("D", 15), [FindingKind::Erratum]);
    assert_eq!(found_as_transmitter("D", 16), []);
    for revision in ["A", "B"] {
        assert_eq!(found_as_transmitter(revision, 2), [], "{revision}");
    }
}

/// With TWEA cleared, the slave transmitter's byte is its last: the master
/// acknowledging it is status 0xC8, and the master then reads all ones.
///
/// Section 22.7.4: "If the TWEA bit is written to zero during a transfer,
/// the TWI will transmit the last byte of the transfer. [...] Thus the
/// Master Receiver receives all "1" as serial data."
#[test]
fn clearing_twea_makes_the_slave_transmitters_byte_the_last() {
    let mut mcu = slave(OWN, 0, TWINT | TWEN, &[0x96]);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let acknowledged = c.send(OWN | 1).await;
        let bytes = [c.receive(true).await, c.receive(false).await];
        c.stop().await;
        (acknowledged, bytes)
    });
    assert_eq!(finish(&mut mcu, &master), (true, [0x96, 0xFF]));
    assert_eq!(log(&mut mcu), [0xA8, OWN | 1, 0xC8, 0x96]);
}

/// A repeated START while the slave receiver is addressed is status 0xA0,
/// after which it answers its address again, here for reading.
///
/// Table 22-4, 0xA0: "A STOP condition or repeated START condition has been
/// received while still addressed as Slave".
#[test]
fn a_repeated_start_while_addressed_is_0xa0() {
    let mut mcu = slave(OWN, 0, ANSWER, &[0x22]);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let written = [c.send(OWN).await, c.send(0x11).await];
        c.start().await;
        let read = c.send(OWN | 1).await;
        let byte = c.receive(false).await;
        c.stop().await;
        (written, read, byte)
    });
    assert_eq!(finish(&mut mcu, &master), ([true; 2], true, 0x22));
    let statuses = [0x60, OWN, 0x80, 0x11, 0xA0, 0x11, 0xA8, OWN | 1, 0xC0, 0x22];
    assert_eq!(log(&mut mcu), statuses);
}

// ---- addresses ----

/// Another address is not acknowledged, and sets no TWINT.
///
/// Section 22.7.3: "the TWI waits until it is addressed by its own slave
/// address".
#[test]
fn the_slave_ignores_other_addresses() {
    let mut mcu = slave(OWN, 0, ANSWER, &[]);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let acknowledged = c.send(0x43 << 1).await;
        c.stop().await;
        acknowledged
    });
    assert!(!finish(&mut mcu, &master));
    assert_eq!(log(&mut mcu), []);
}

/// TWAMR's bits mask TWAR's: with bits 2 and 1 set, address 0x41 is the
/// slave's own, and 0x46 is not.
///
/// Section 22.9.6: "If the mask bit is set to one then the address match
/// logic ignores the compare between the incoming address bit and the
/// corresponding bit in TWAR."
#[test]
fn twamr_masks_bits_of_the_address() {
    let mut mcu = slave(OWN, 0b110, ANSWER, &[]);
    let master = master(&mut mcu, |c| async move {
        let mut acknowledged = Vec::new();
        for address in [0x41, 0x46] {
            c.start().await;
            acknowledged.push(c.send(address << 1).await);
            c.stop().await;
        }
        acknowledged
    });
    assert_eq!(finish(&mut mcu, &master), [true, false]);
    assert_eq!(log(&mut mcu), [0x60, 0x41 << 1, 0xA0, 0x41 << 1]);
}

/// With TWGCE set, the general call address is answered, with status 0x70
/// and then 0x90 for each byte.
///
/// Section 22.7.3: "If the LSB is set, the TWI will respond to the general
/// call address (0x00)". Table 22-4, 0x70 and 0x90.
#[test]
fn twgce_answers_the_general_call() {
    let mut mcu = slave(OWN | 1, 0, ANSWER, &[]);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let acknowledged = [c.send(0x00).await, c.send(0x77).await];
        c.stop().await;
        acknowledged
    });
    assert_eq!(finish(&mut mcu, &master), [true; 2]);
    assert_eq!(log(&mut mcu), [0x70, 0x00, 0x90, 0x77, 0xA0, 0x77]);
}

/// Without TWGCE the general call is not acknowledged.
///
/// Section 22.7.3: "otherwise it will ignore the general call address".
#[test]
fn without_twgce_the_general_call_is_ignored() {
    let mut mcu = slave(OWN, 0, ANSWER, &[]);
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let acknowledged = c.send(0x00).await;
        c.stop().await;
        acknowledged
    });
    assert!(!finish(&mut mcu, &master));
    assert_eq!(log(&mut mcu), []);
}

/// With TWEA clear, the slave's own address is not acknowledged.
///
/// Section 22.7.3: "While TWEA is zero, the TWI does not acknowledge its own
/// slave address."
#[test]
fn with_twea_clear_the_own_address_is_not_acknowledged() {
    let mut mcu = slave(OWN, 0, ANSWER, &[]);
    mcu.cpu.r[23] = TWEN;
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let acknowledged = c.send(OWN).await;
        c.stop().await;
        acknowledged
    });
    assert!(!finish(&mut mcu, &master));
    assert_eq!(log(&mut mcu), []);
}

// ---- starts as master ----

/// Clearing TWINT with TWSTA in status 0xA0 sends a START once the bus is
/// free: status 0x08.
///
/// Table 22-4, 0xA0 with STA 1: "a START condition will be transmitted when
/// the bus becomes free".
#[test]
fn twsta_after_0xa0_sends_a_start() {
    let mut mcu = slave(OWN, 0, ANSWER, &[]);
    mcu.cpu.r[20] = TWINT | TWEA | TWSTA | TWEN;
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let acknowledged = c.send(OWN).await;
        c.stop().await;
        acknowledged
    });
    assert!(finish(&mut mcu, &master));
    assert_eq!(log(&mut mcu), [0x60, OWN, 0xA0, OWN, status::START]);
}

/// Waits for 4 × r24:r25 cycles with TWAR r22 and TWEA set, then writes
/// TWSTA, and puts TWSR in r20 once TWINT is set.
const TWSTA_LATER: &[u8] = avr_asm!(
    "
        sts TWAR, r22
        ldi r16, (1 << TWEA) | (1 << TWEN)
        sts TWCR, r16
    1:  sbiw r24, 1
        brne 1b
        ldi r16, (1 << TWINT) | (1 << TWEA) | (1 << TWSTA) | (1 << TWEN)
        sts TWCR, r16
    2:  lds r16, TWCR
        sbrs r16, TWINT
        rjmp 2b
        lds r20, TWSR
    done:
        rjmp done
    "
);

/// TWSTA written during another device's transfer sends a START once its
/// STOP has freed the bus, a half period later.
///
/// Section 22.7.1: "The TWI then tests the 2-wire Serial Bus and generates a
/// START condition as soon as the bus becomes free." Section 29.7 has the
/// TWI meet the bus free time of table 29-14.
#[test]
fn twsta_during_another_devices_transfer_waits_for_its_stop() {
    let mut mcu = elf_load(TWSTA_LATER);
    // 800 cycles, 50 µs: within the address byte.
    mcu.cpu.r[22] = 0xFE;
    mcu.cpu.r[24..=25].copy_from_slice(&200u16.to_le_bytes());
    let master = master(&mut mcu, |c| async move {
        c.start().await;
        let acknowledged = c.send(0x43 << 1).await;
        c.stop().await;
        acknowledged
    });
    assert!(!finish(&mut mcu, &master));
    assert_eq!(mcu.cpu.r[20], status::START);
    let sda = bus(&mcu).sda;
    let stop = *times(&mcu, sda, Level::High).last().unwrap();
    let start = *times(&mcu, sda, Level::Low).last().unwrap();
    // TWBR 0: a half period is 8 cycles.
    assert_eq!(start - stop, cycle(8));
}

// ---- what is not modelled ----

/// TWSTA with TWINT cleared in a slave mode where tables 22-4 and 22-5 have
/// it as "X", without saying what it does later.
#[test]
fn twsta_while_addressed_as_slave_faults() {
    let mut mcu = slave(OWN, 0, TWINT | TWEA | TWSTA | TWEN, &[]);
    let _master = master(&mut mcu, |c| async move {
        c.start().await;
        c.send(OWN).await;
        c.send(0x5A).await;
    });
    let what = "clearing TWINT with TWSTA while the TWI is addressed as slave";
    assert_eq!(mcu.run(1_000_000), twi_fault(PeripheralFault::Unmodelled { what }));
}

/// TWSTO in a slave mode, which tables 22-4 and 22-5 do not list.
#[test]
fn twsto_in_a_slave_mode_faults() {
    let mut mcu = slave(OWN, 0, TWINT | TWEA | TWSTO | TWEN, &[]);
    let _master = master(&mut mcu, |c| async move {
        c.start().await;
        c.send(OWN).await;
        c.send(0x5A).await;
    });
    let what = "clearing TWINT with TWSTO in a slave mode, which tables 22-4 and 22-5 do not list";
    assert_eq!(mcu.run(1_000_000), twi_fault(PeripheralFault::Unmodelled { what }));
}

/// A STOP within a byte is a bus error, status 0x00.
///
/// Section 22.7.5: "A bus error occurs when a START or STOP condition occurs
/// at an illegal position in the format frame."
#[test]
fn a_stop_within_a_byte_faults() {
    let mut mcu = slave(OWN, 0, ANSWER, &[]);
    let _master = master(&mut mcu, |c| async move {
        c.start().await;
        c.send(OWN).await;
        c.clock(false).await;
        c.stop().await;
    });
    let what = "a START or STOP within a byte, a bus error (TWI status 0x00)";
    assert_eq!(mcu.run(1_000_000), twi_fault(PeripheralFault::Unmodelled { what }));
}

/// The general call address with the read bit, which section 22.5.4 does
/// not cover.
#[test]
fn the_general_call_with_the_read_bit_faults() {
    let mut mcu = slave(OWN | 1, 0, ANSWER, &[]);
    let _master = master(&mut mcu, |c| async move {
        c.start().await;
        c.send(0x01).await;
    });
    let what = "the general call address with the read bit, for the TWI as slave";
    assert_eq!(mcu.run(1_000_000), twi_fault(PeripheralFault::Unmodelled { what }));
}

/// Being addressed as slave while a START of the TWI's waits for the bus,
/// which the chapter does not cover.
#[test]
fn being_addressed_while_a_start_waits_faults() {
    let mut mcu = elf_load(TWSTA_LATER);
    mcu.cpu.r[22] = OWN;
    mcu.cpu.r[24..=25].copy_from_slice(&200u16.to_le_bytes());
    let _master = master(&mut mcu, |c| async move {
        c.start().await;
        c.send(0x43 << 1).await;
        c.start().await;
        c.send(OWN).await;
    });
    let what = "the TWI addressed as slave while a START of its own waits for the bus";
    assert_eq!(mcu.run(1_000_000), twi_fault(PeripheralFault::Unmodelled { what }));
}

/// Reading TWDR after another device's transfer, whose bytes may or may not
/// have passed through it: section 22.5.3 has TWDR hold "the address or
/// data bytes received", without saying which.
#[test]
fn reading_twdr_after_another_devices_transfer_is_undefined() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, (1 << TWEA) | (1 << TWEN)
            sts TWCR, r16
        1:  sbiw r24, 1
            brne 1b
            lds r20, TWDR
        done:
            rjmp done
        "
    ));
    // 4000 cycles, 250 µs: after the transfer.
    mcu.cpu.r[24..=25].copy_from_slice(&1000u16.to_le_bytes());
    let _master = master(&mut mcu, |c| async move {
        c.start().await;
        c.send(0x43 << 1).await;
        c.stop().await;
        c.cx.delay(Time::from_us(300)).await;
    });
    let what = "reading TWDR after another device's transfer, which may have passed through it";
    assert_eq!(mcu.run(1_000_000), twi_fault(PeripheralFault::Undefined { what }));
}

// ---- in the sleep modes other than idle ----

/// SE and the modes of SM2:0 in SMCR, DS40002061B table 10-2: ADC noise
/// reduction, power-down, power-save, standby and extended standby.
const MODES: [u8; 5] = [0b0011, 0b0101, 0b0111, 0b1101, 0b1111];

/// The chip's start-up time from power-down on a full swing crystal
/// oscillator, table 9-6: 16K CK.
const START_UP: u64 = 16 * 1024;

/// A slave at [`OWN`] that goes to sleep with `smcr` in SMCR and `twcr` in
/// TWCR, and does not go to sleep again. Its handler logs TWSR from 0x0100
/// on, reads TWDR into r19 for the statuses for which `reads` says so, 0x80
/// or all, loads TWDR with r21 and waits if `loads`, and answers with TWIE
/// besides [`ANSWER`].
fn sleeping_slave(smcr: u8, twcr: u8, reads_all: bool, loads: bool) -> Standalone {
    const HANDLER: u16 = 64;
    let mut mcu = build(|a| {
        let main = HANDLER + 32;
        a.jmp(main);
        while a.here() < HANDLER {
            a.jmp(HANDLER);
        }
        a.lds(18, TWSR).word(0x932D); // st X+, r18
        if !reads_all {
            a.cpi(18, 0x80);
            let after_lds = a.here() + 3;
            a.brne(after_lds);
        }
        a.lds(19, TWDR);
        if loads {
            a.sts(TWDR, 21).ldi(17, DELAY);
            let delay = a.here();
            a.subi(17, 1).brne(delay);
        }
        a.ldi(16, ANSWER | TWIE).sts(TWCR, 16).reti();
        while a.here() < main {
            a.nop();
        }
        a.ldi(16, OWN | 1).sts(TWAR, 16).ldi(16, twcr).sts(TWCR, 16);
        a.ldi(16, smcr).sts(SMCR, 16).sei().sleep().halt();
    });
    mcu.cpu.r[21] = 0x96;
    mcu.cpu.r[27] = 0x01;
    mcu
}

/// In every sleep mode a slave answers its own address or the general call,
/// which wakes the chip, and holds SCL low until TWINT is cleared. Then it
/// takes the next bytes as awake.
///
/// Sections 22.7.3: "If the TWEA bit is set, the interface can still
/// acknowledge its own slave address or the general call address by using
/// the 2-wire Serial Bus clock as a clock source. The part will then wake up
/// from sleep and the TWI will hold the SCL clock low during the wake up and
/// until the TWINT Flag is cleared (by writing it to one). Further data
/// reception will be carried out as normal".
#[test]
fn a_slaves_address_wakes_the_chip_from_every_sleep_mode() {
    for smcr in MODES {
        for (address, statuses) in [(OWN, [0x60, 0x80, 0xA0]), (0, [0x70, 0x90, 0xA0])] {
            let mut mcu = sleeping_slave(smcr, TWEA | TWEN | TWIE, false, false);
            let master = master(&mut mcu, move |c| async move {
                c.start().await;
                let acknowledged = [c.send(address).await, c.send(0x5A).await];
                c.stop().await;
                acknowledged
            });
            assert_eq!(finish(&mut mcu, &master), [true; 2], "{smcr:#b}");
            assert_eq!(log(&mut mcu), statuses, "{smcr:#b}");
            if address == OWN {
                assert_eq!(mcu.cpu.r[19], 0x5A);
            }
            let scl = bus(&mcu).scl;
            let (falls, rises) = (times(&mcu, scl, Level::Low), times(&mcu, scl, Level::High));
            let ninth = falls[9];
            let held = *rises.iter().find(|&&time| time > ninth).unwrap() - ninth;
            let start_up = matches!(smcr, 0b0101 | 0b0111);
            assert_eq!(held > cycle(START_UP), start_up, "{smcr:#b}: SCL low for {held:?}");
        }
    }
}

/// Another address does not wake the chip, nor does its own without TWEA:
/// "While TWEA is zero, the TWI does not acknowledge its own slave address"
/// (section 22.7.3).
#[test]
fn a_transfer_the_slave_does_not_answer_leaves_the_chip_asleep() {
    for (address, twcr) in [(OWN + 2, TWEA | TWEN | TWIE), (OWN, TWEN | TWIE)] {
        let mut mcu = sleeping_slave(MODES[1], twcr, false, false);
        let master = master(&mut mcu, move |c| async move {
            c.start().await;
            let acknowledged = c.send(address).await;
            c.stop().await;
            acknowledged
        });
        assert!(!finish(&mut mcu, &master));
        assert!(mcu.cpu.sleeping);
    }
}

/// Section 22.9.4: "TWDR always contains the last byte present on the bus,
/// except after a wake up from a sleep mode by the TWI interrupt. In this
/// case, the contents of TWDR is undefined."
#[test]
fn twdr_is_undefined_after_the_twi_woke_the_chip() {
    let mut mcu = sleeping_slave(MODES[1], TWEA | TWEN | TWIE, true, false);
    let _master = master(&mut mcu, |c| async move {
        c.start().await;
        c.send(OWN).await;
        c.stop().await;
    });
    let fault = PeripheralFault::Undefined { what: "reading TWDR after the TWI woke the chip" };
    assert_eq!(mcu.run(1_000_000), twi_fault(fault));
}

/// A slave transmitter that the TWI woke sends what the firmware loads TWDR
/// with. Without, TWDR is undefined, as above.
///
/// Section 22.7.4: "Further data transmission will be carried out as
/// normal, with the AVR clocks running as normal."
#[test]
fn a_slave_transmitter_that_was_woken_sends_what_twdr_is_loaded_with() {
    let read = |c: Controller| async move {
        c.start().await;
        c.send(OWN | 1).await;
        let byte = c.receive(false).await;
        c.stop().await;
        byte
    };
    let mut mcu = sleeping_slave(MODES[1], TWEA | TWEN | TWIE, false, true);
    let loaded = master(&mut mcu, read);
    assert_eq!(finish(&mut mcu, &loaded), 0x96);
    assert_eq!(log(&mut mcu), [0xA8, 0xC0]);

    let mut mcu = sleeping_slave(MODES[1], TWEA | TWEN | TWIE, false, false);
    let _unloaded = master(&mut mcu, read);
    let what = "the TWI sending TWDR as a sleep mode left it";
    assert_eq!(mcu.run(1_000_000), twi_fault(PeripheralFault::Undefined { what }));
}

/// DS40002065A section 22.5.4: "If another interrupt (e.g., INT0) occurs
/// during TWI Power-down address match and wakes up the CPU, the TWI aborts
/// operation". DS40002061B does not say what the ATmega328P does. Here a
/// pin change on SDA, PCINT12, wakes the chip as the START comes.
#[test]
fn another_interrupt_that_wakes_the_chip_during_an_address_is_unmodelled() {
    let mut mcu = build(|a| {
        a.jmp(64);
        while a.here() < 64 {
            a.jmp(64);
        }
        a.ldi(16, OWN).sts(TWAR, 16).ldi(16, TWEA | TWEN | TWIE).sts(TWCR, 16);
        a.ldi(16, 1 << 4).sts(PCMSK1, 16).ldi(16, 1 << 1).sts(PCICR, 16);
        a.ldi(16, MODES[3]).sts(SMCR, 16).sei().sleep().halt();
    });
    // From standby mode the chip wakes in six cycles, before the first bit.
    // With power-down's start-up time it would be after the address.
    let _master = master(&mut mcu, |c| async move {
        c.start().await;
        c.send(OWN).await
    });
    let what = "another interrupt waking the chip while the TWI receives an address";
    assert_eq!(mcu.run(1_000_000), twi_fault(PeripheralFault::Unmodelled { what }));
}

/// DS40002065A section 22.5.4: "If another interrupt (e.g., INT0) occurs during
/// TWI Power-down address match and wakes up the CPU, the TWI aborts operation
/// and return to it's idle state." So the ATmega168P does not acknowledge the
/// address, and takes the next one. Where the chip takes longer to start up
/// than the address does, the TWI has it by then.
#[test]
fn another_interrupt_that_wakes_the_chip_during_an_address_aborts_it() {
    for smcr in MODES {
        let mut mcu = build_for(crystal_for(atmega168p::device(), 16_000_000), |a| {
            a.jmp(80);
            while a.here() < 64 {
                a.jmp(64);
            }
            // INT0 and TWIE are off after the first.
            a.ldi(16, 0).sts(EIMSK, 16).ldi(16, TWEA | TWEN).sts(TWCR, 16).reti();
            while a.here() < 80 {
                a.nop();
            }
            a.ldi(16, OWN).sts(TWAR, 16).ldi(16, TWEA | TWEN | TWIE).sts(TWCR, 16);
            a.ldi(16, 1).sts(EIMSK, 16).ldi(16, smcr).sts(SMCR, 16).sei().sleep();
            let wait = a.here();
            a.lds(17, TWCR).word(0xFF17).rjmp(wait); // sbrs r17, 7
            a.lds(20, TWSR).ldi(16, ANSWER).sts(TWCR, 16).halt();
        });
        let int0 = mcu.pad("PD2").unwrap();
        let mut button = mcu.sim.component_build("SW1", None).on(mcu.rails);
        let int0 = button.driver_add(int0, Electrical::PLACEHOLDER);
        mcu.drive(int0, Drive::High);
        // In the middle of the address, which takes 90 us from 10 us on.
        mcu.driver_schedule(int0, Drive::Low, Time::from_us(50));
        let master = master(&mut mcu, |c| async move {
            c.start().await;
            let first = c.send(OWN).await;
            c.stop().await;
            c.cx.delay(Time::from_us(50)).await;
            if first {
                return [true; 2];
            }
            c.start().await;
            let second = c.send(OWN).await;
            c.stop().await;
            [first, second]
        });
        let starts_up = matches!(smcr, 0b0101 | 0b0111);
        assert_eq!(finish(&mut mcu, &master), [starts_up, true], "{smcr:#b}");
        assert_eq!(mcu.cpu.r[20], 0x60, "{smcr:#b}");
    }
}

/// "The clock system to the TWI is turned off" (section 22.7.3): the datasheet
/// does not say what becomes of a transfer that it is addressed in, or of an
/// address that has begun.
#[test]
fn going_to_sleep_during_another_masters_transfer_is_unmodelled() {
    let at_work = "a sleep mode that stops clkI/O with the TWI at work";
    let addressed = "a sleep mode that stops clkI/O with the TWI addressed as slave";
    for (bytes, what) in [(0, at_work), (1, addressed)] {
        let mut mcu = build(|a| {
            a.ldi(16, OWN).sts(TWAR, 16).ldi(16, TWEA | TWEN).sts(TWCR, 16);
            // About 48 us, or until TWINT is set.
            a.ldi(17, 0);
            let wait = a.here();
            if bytes == 0 {
                a.subi(17, 1).brne(wait);
            } else {
                a.lds(17, TWCR).word(0xFF17).rjmp(wait); // sbrs r17, 7
            }
            a.ldi(16, MODES[0]).sts(SMCR, 16).sei().sleep().halt();
        });
        let _master = master(&mut mcu, |c| async move {
            c.start().await;
            c.send(OWN).await
        });
        assert_eq!(mcu.run(1_000_000), twi_fault(PeripheralFault::Unmodelled { what }));
    }
}
