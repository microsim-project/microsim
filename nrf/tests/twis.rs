//! The TWISs. 4413_417 v1.11 section 6.32.

use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, bench, level, program, skip, until, word};
use crate::two_wire::{
    ADDRESS, ENABLE, ERROR, K100, RESUME, SCL, SDA, SHORTS, STOP, STOPPED, SUSPEND, TWIM0 as TWIS0,
    TWIM1 as TWIS1, enabled,
};

const PREPARERX: u32 = 0x030;
const PREPARETX: u32 = 0x034;
const RXSTARTED: u32 = 0x14C;
const TXSTARTED: u32 = 0x150;
const WRITE: u32 = 0x164;
const READ: u32 = 0x168;
const INTENSET: u32 = 0x304;
const ERRORSRC: u32 = 0x4D0;
const MATCH: u32 = 0x4D4;
const RXD_PTR: u32 = 0x534;
const RXD_MAXCNT: u32 = 0x538;
const RXD_AMOUNT: u32 = 0x53C;
const TXD_PTR: u32 = 0x544;
const TXD_MAXCNT: u32 = 0x548;
const TXD_AMOUNT: u32 = 0x54C;
const ADDRESS1: u32 = 0x58C;
const CONFIG: u32 = 0x594;
const ORC: u32 = 0x5C0;

const TWIS: u32 = 9;

/// ERRORSRC.
const OVERFLOW: u32 = 1;
const DNACK: u32 = 1 << 2;
const OVERREAD: u32 = 1 << 3;

/// Where the tests have their buffers.
const TX: u32 = 0x2000_0100;
const RX: u32 = 0x2000_0200;

/// The cycles of half a bit at 100 kbps.
const HALF: u64 = 320;

/// The address byte of a write and of a read.
const TO: u8 = 0x42 << 1;
const FROM: u8 = TO | 1;

/// A chip with a TWIS, and a master on the bench.
struct Rig {
    mcu: Standalone,
    base: u32,
    scl: DriverId,
    sda: DriverId,
}

/// The TWIS at `base`, which listens to 0x42, with a buffer with 0x11, 0x22,
/// 0x33 and 0x44 to send, room for four bytes, and 0xEE for ORC.
fn rig(base: u32) -> Rig {
    let mut mcu = enabled(base, 0, K100);
    let [scl, sda] = [SCL, SDA].map(|pad| bench(&mut mcu, pad));
    program(&mut mcu, TX, 0x4433_2211);
    for (register, value) in [
        (ADDRESS, 0x42),
        (ADDRESS1, 0x43),
        (ORC, 0xEE),
        (TXD_PTR, TX),
        (TXD_MAXCNT, 4),
        (RXD_PTR, RX),
        (RXD_MAXCNT, 4),
        (ENABLE, TWIS),
    ] {
        mcu.set(base + register, value);
    }
    skip(&mut mcu, 1000);
    Rig { mcu, base, scl, sda }
}

impl Rig {
    fn get(&mut self, register: u32) -> u32 {
        self.mcu.get(self.base + register)
    }

    fn set(&mut self, register: u32, value: u32) -> &mut Rig {
        self.mcu.set(self.base + register, value);
        self
    }

    fn line(&mut self, driver: DriverId, high: bool) {
        self.mcu.sim.drive(driver, if high { Drive::HighZ } else { Drive::Low });
    }

    /// Release SCL, and wait until it is high.
    fn rise(&mut self) {
        self.line(self.scl, true);
        for _ in 0..20_000 {
            skip(&mut self.mcu, 1);
            if level(&self.mcu, SCL) == Level::High {
                return;
            }
        }
        panic!("the slave holds SCL");
    }

    /// A START condition, or a repeated one.
    fn start(&mut self) -> &mut Rig {
        self.line(self.sda, true);
        skip(&mut self.mcu, HALF);
        self.rise();
        skip(&mut self.mcu, HALF);
        self.line(self.sda, false);
        skip(&mut self.mcu, HALF);
        self.line(self.scl, false);
        skip(&mut self.mcu, HALF);
        self
    }

    fn stop(&mut self) {
        self.line(self.sda, false);
        skip(&mut self.mcu, HALF);
        self.rise();
        skip(&mut self.mcu, HALF);
        self.line(self.sda, true);
        skip(&mut self.mcu, HALF);
    }

    fn bit(&mut self, high: bool) -> bool {
        self.line(self.sda, high);
        skip(&mut self.mcu, HALF);
        self.rise();
        skip(&mut self.mcu, HALF / 2);
        let read = level(&self.mcu, SDA) == Level::High;
        skip(&mut self.mcu, HALF / 2);
        self.line(self.scl, false);
        // So that the slave can change SDA before the master does.
        skip(&mut self.mcu, 40);
        read
    }

    /// Send a byte. Returns whether the slave acknowledges it.
    fn send(&mut self, byte: u8) -> bool {
        for bit in (0..8).rev() {
            self.bit(byte >> bit & 1 != 0);
        }
        !self.bit(true)
    }

    /// Receive a byte, and acknowledge it or not.
    fn receive(&mut self, acknowledge: bool) -> u8 {
        let byte = (0..8).fold(0, |byte, _| byte << 1 | u8::from(self.bit(true)));
        self.bit(!acknowledge);
        byte
    }
}

/// Section 6.32.3: the slave acknowledges the address and every byte, WRITE
/// comes "if it acknowledges the write command", and RXSTARTED as it "enters
/// the RX state". STOPPED comes with the stop condition, and RXD.AMOUNT then
/// has "how many bytes were received".
#[test]
fn a_write_command_fills_the_buffer() {
    for (base, irq) in [(TWIS0, 3), (TWIS1, 4)] {
        let mut rig = rig(base);
        rig.set(INTENSET, 1 << 1).set(PREPARERX, 1);
        assert!(rig.start().send(TO));
        assert_eq!((rig.get(WRITE), rig.get(RXSTARTED), rig.get(READ)), (1, 1, 0));
        assert!(rig.send(0xA1));
        assert!(rig.send(0xB2));
        assert_eq!(rig.get(STOPPED), 0);
        rig.stop();
        assert_eq!((rig.get(STOPPED), rig.get(RXD_AMOUNT), rig.get(ERROR)), (1, 2, 0));
        assert_eq!(word(&rig.mcu, RX), 0xB2A1);
        assert!(rig.mcu.requested(irq));
    }
}

/// Section 6.32.2: the slave sends "the data bytes found in the transmit
/// buffer" until the master does not acknowledge one. TXD.AMOUNT has "how many
/// bytes were sent".
#[test]
fn a_read_command_sends_the_buffer() {
    let mut rig = rig(TWIS0);
    rig.set(PREPARETX, 1);
    assert!(rig.start().send(FROM));
    assert_eq!((rig.get(READ), rig.get(TXSTARTED), rig.get(WRITE)), (1, 1, 0));
    assert_eq!([rig.receive(true), rig.receive(true), rig.receive(false)], [0x11, 0x22, 0x33]);
    rig.stop();
    assert_eq!((rig.get(STOPPED), rig.get(TXD_AMOUNT), rig.get(ERROR)), (1, 3, 0));
}

/// Section 6.32.2: "The TWI slave will only acknowledge (ACK) the read command
/// if the address presented by the master matches one of the addresses the
/// slave is configured to listen for." MATCH has "which address in ADDRESS that
/// matched".
#[test]
fn the_slave_listens_to_the_addresses_that_config_enables() {
    for (config, answers) in [(1, [true, false]), (2, [false, true]), (3, [true, true])] {
        for (n, answers) in answers.into_iter().enumerate() {
            let mut rig = rig(TWIS0);
            rig.set(ENABLE, 0).set(CONFIG, config).set(ENABLE, TWIS).set(PREPARERX, 1);
            skip(&mut rig.mcu, 100);
            assert_eq!(rig.start().send((0x42 + n as u8) << 1), answers);
            rig.stop();
            assert_eq!(rig.get(STOPPED), u32::from(answers));
            assert_eq!(rig.get(MATCH), if answers { n as u32 } else { 0 });
        }
    }
}

/// Section 6.32.3: "If the internal 'RX prepared' flag is not set when the
/// write command is received, the TWI slave will stretch the master's clock
/// until the PREPARERX task is triggered". Section 6.32.9.1: it is "ready to
/// receive" 1.5 µs after that.
#[test]
fn the_clock_is_stretched_until_a_buffer_is_prepared() {
    let mut rig = rig(TWIS0);
    assert!(rig.start().send(TO));
    rig.line(rig.scl, true);
    skip(&mut rig.mcu, 5000);
    assert_eq!((level(&rig.mcu, SCL), rig.get(RXSTARTED)), (Level::Low, 0));
    let prepared = rig.mcu.cycles();
    rig.set(PREPARERX, 1);
    until(&mut rig.mcu, prepared + 95);
    assert_eq!((level(&rig.mcu, SCL), rig.get(RXSTARTED)), (Level::Low, 0));
    until(&mut rig.mcu, prepared + 130);
    assert_eq!((level(&rig.mcu, SCL), rig.get(RXSTARTED)), (Level::High, 1));
}

/// Section 6.32.4 and figure 191: with the shortcut READ_SUSPEND the CPU looks
/// at what the master wrote before the slave answers its read. A repeated start
/// does not stop the slave.
#[test]
fn a_repeated_start_can_wait_for_the_cpu() {
    let mut rig = rig(TWIS0);
    rig.set(SHORTS, 1 << 14).set(PREPARERX, 1);
    rig.start().send(TO);
    rig.send(0x07);
    assert!(rig.start().send(FROM));
    assert_eq!((rig.get(STOPPED), rig.get(RXD_AMOUNT)), (0, 1));
    rig.set(PREPARETX, 1);
    rig.line(rig.scl, true);
    skip(&mut rig.mcu, 1000);
    assert_eq!((level(&rig.mcu, SCL), rig.get(TXSTARTED)), (Level::Low, 0));
    let received = word(&rig.mcu, RX);
    program(&mut rig.mcu, TX, received + 1);
    rig.set(RESUME, 1);
    assert_eq!(rig.receive(false), 8);
    rig.stop();
    assert_eq!(rig.get(STOPPED), 1);
}

/// Figure 190: a SUSPEND stretches the clock after a byte.
#[test]
fn suspend_stretches_the_clock_after_a_byte() {
    let mut rig = rig(TWIS0);
    rig.set(PREPARERX, 1);
    rig.start().send(TO);
    rig.set(SUSPEND, 1);
    assert!(rig.send(1));
    rig.line(rig.scl, true);
    skip(&mut rig.mcu, 1000);
    assert_eq!(level(&rig.mcu, SCL), Level::Low);
    rig.set(RESUME, 1);
    assert!(rig.send(2));
    rig.stop();
    assert_eq!(word(&rig.mcu, RX), 0x0201);
}

/// Section 6.32.3: "the extra bytes are discarded and NACKed by the slave. If
/// this happens, an ERROR event will be generated." On an nRF52840-QIAA-D
/// ERRORSRC has OVERFLOW and DNACK, and RXD.AMOUNT the bytes in the buffer
/// before the STOP.
#[test]
fn bytes_beyond_the_receive_buffer_are_not_acknowledged() {
    let mut rig = rig(TWIS0);
    rig.set(RXD_MAXCNT, 1).set(PREPARERX, 1);
    rig.start().send(TO);
    assert!(rig.send(1));
    assert_eq!(rig.get(ERROR), 0);
    assert!(!rig.send(2));
    assert_eq!((rig.get(ERROR), rig.get(ERRORSRC)), (1, OVERFLOW | DNACK));
    assert_eq!(rig.get(RXD_AMOUNT), 1);
    rig.stop();
    assert_eq!((word(&rig.mcu, RX), rig.get(RXD_AMOUNT)), (1, 1));
    rig.set(ERRORSRC, OVERFLOW);
    assert_eq!(rig.get(ERRORSRC), DNACK);
}

/// Section 6.32.2: "the slave will send the byte specified in the ORC register
/// to the master instead. If this happens, an ERROR event will be generated."
#[test]
fn orc_is_sent_after_the_end_of_the_buffer() {
    let mut rig = rig(TWIS0);
    rig.set(TXD_MAXCNT, 1).set(PREPARETX, 1);
    rig.start().send(FROM);
    assert_eq!(rig.receive(true), 0x11);
    assert_eq!(rig.receive(false), 0xEE);
    assert_eq!((rig.get(ERROR), rig.get(ERRORSRC)), (1, OVERREAD));
    rig.stop();
    assert_eq!(rig.get(TXD_AMOUNT), 1);
}

/// Section 6.32.5: after the task STOP a STOPPED event is generated
/// "independent of whether or not a STOP condition has been generated on the
/// TWI bus. The TWI slave will release the bus".
#[test]
fn stop_ends_a_transaction() {
    let mut rig = rig(TWIS0);
    rig.start().send(TO);
    rig.line(rig.scl, true);
    skip(&mut rig.mcu, 100);
    assert_eq!(level(&rig.mcu, SCL), Level::Low);
    rig.set(STOP, 1);
    skip(&mut rig.mcu, 5);
    assert_eq!((level(&rig.mcu, SCL), rig.get(STOPPED)), (Level::High, 1));
    rig.set(ENABLE, 0);
}

/// Figure 188: STOPPED clears both flags, so that the slave has to be prepared
/// once more.
#[test]
fn a_stop_unprepares_the_slave() {
    let mut rig = rig(TWIS0);
    rig.set(PREPARERX, 1).set(PREPARETX, 1);
    rig.start().send(TO);
    rig.stop();
    rig.start().send(FROM);
    rig.line(rig.scl, true);
    skip(&mut rig.mcu, 1000);
    assert_eq!(level(&rig.mcu, SCL), Level::Low);
}

/// Section 6.32: CONFIG and ADDRESS "must be configured prior to enabling the
/// TWI slave".
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    for (register, value) in [(ADDRESS, 1), (ADDRESS1, 1), (CONFIG, 1), (0x508, 1), (MATCH, 0)] {
        assert!(rig(TWIS0).mcu.try_set(TWIS0 + register, value).is_err(), "{register:#x}");
    }
    let mut rig = rig(TWIS0);
    rig.start().send(TO);
    assert!(rig.mcu.try_set(TWIS0 + ENABLE, 0).is_err());
}
