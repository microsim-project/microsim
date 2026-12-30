//! The SPISs. 4413_417 v1.11 section 6.26.

use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, bench, idle, level, program, skip, word};

const SPIS0: u32 = 0x4000_3000;
const SPIS1: u32 = 0x4000_4000;
const SPIS2: u32 = 0x4002_3000;

const ACQUIRE: u32 = 0x024;
const RELEASE: u32 = 0x028;
const END: u32 = 0x104;
const ENDRX: u32 = 0x110;
const ACQUIRED: u32 = 0x128;
const SHORTS: u32 = 0x200;
const INTENSET: u32 = 0x304;
const SEMSTAT: u32 = 0x400;
const STATUS: u32 = 0x440;
const ENABLE: u32 = 0x500;
const PSEL_SCK: u32 = 0x508;
const PSEL_MISO: u32 = 0x50C;
const PSEL_MOSI: u32 = 0x510;
const PSEL_CSN: u32 = 0x514;
const RXD_PTR: u32 = 0x534;
const RXD_MAXCNT: u32 = 0x538;
const RXD_AMOUNT: u32 = 0x53C;
const TXD_PTR: u32 = 0x544;
const TXD_MAXCNT: u32 = 0x548;
const TXD_AMOUNT: u32 = 0x54C;
const CONFIG: u32 = 0x554;
const DEF: u32 = 0x55C;
const ORC: u32 = 0x5C0;

const SPIS: u32 = 2;

/// SEMSTAT.
const FREE: u32 = 0;
const CPU: u32 = 1;
const SLAVE: u32 = 2;
const PENDING: u32 = 3;

/// STATUS.
const OVERREAD: u32 = 1;
const OVERFLOW: u32 = 2;

/// CONFIG.
const LSB_FIRST: u32 = 1;
const CPHA: u32 = 2;
const CPOL: u32 = 4;

const P0: u32 = 0x5000_0000;
const MISO: &str = "P0.15";

/// Where the tests have their buffers.
const TX: u32 = 0x2000_0100;
const RX: u32 = 0x2000_0200;

/// The cycles of half a period of the master's SCK, which has 1 MHz.
const HALF: u64 = 32;

/// A chip with an SPIS, and a master on the bench.
struct Rig {
    mcu: Standalone,
    base: u32,
    csn: DriverId,
    sck: DriverId,
    mosi: DriverId,
    config: u32,
}

fn drive(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// The SPIS at `base` with `config`, a buffer with 0x11, 0x22, 0x33 and 0x44 to
/// send, room for four bytes, 0xDD for DEF and 0xEE for ORC. The semaphore is
/// the CPU's.
fn rig(base: u32, config: u32) -> Rig {
    let mut mcu = idle();
    let [csn, sck, mosi] = ["P0.16", "P0.13", "P0.14"].map(|pad| bench(&mut mcu, pad));
    mcu.sim.drive(csn, Drive::High);
    mcu.sim.drive(sck, drive(config & CPOL != 0));
    mcu.sim.drive(mosi, Drive::Low);
    for pin in 13..=16 {
        mcu.set(P0 + 0x700 + 4 * pin, 0);
    }
    program(&mut mcu, TX, 0x4433_2211);
    for (register, value) in [
        (PSEL_SCK, 13),
        (PSEL_MISO, 15),
        (PSEL_MOSI, 14),
        (PSEL_CSN, 16),
        (CONFIG, config),
        (DEF, 0xDD),
        (ORC, 0xEE),
        (TXD_PTR, TX),
        (TXD_MAXCNT, 4),
        (RXD_PTR, RX),
        (RXD_MAXCNT, 4),
        (ENABLE, SPIS),
    ] {
        mcu.set(base + register, value);
    }
    skip(&mut mcu, 100);
    Rig { mcu, base, csn, sck, mosi, config }
}

impl Rig {
    fn get(&mut self, register: u32) -> u32 {
        self.mcu.get(self.base + register)
    }

    fn set(&mut self, register: u32, value: u32) -> &mut Rig {
        self.mcu.set(self.base + register, value);
        self
    }

    /// Give the semaphore to the slave.
    fn release(&mut self) -> &mut Rig {
        self.set(RELEASE, 1);
        skip(&mut self.mcu, 10);
        self
    }

    /// Drive CSN, and wait for the longest that the slave may need, 1 µs.
    fn select(&mut self, selected: bool) -> &mut Rig {
        self.mcu.sim.drive(self.csn, drive(!selected));
        skip(&mut self.mcu, 64);
        self
    }

    /// Exchange a byte, the most significant bit first. MISO is read at the
    /// edge at which the slave reads MOSI.
    fn byte(&mut self, byte: u8) -> u8 {
        let idle = self.config & CPOL != 0;
        let mut received = 0;
        for bit in (0..8).rev() {
            let data = drive(byte >> bit & 1 != 0);
            if self.config & CPHA != 0 {
                self.mcu.sim.drive(self.sck, drive(!idle));
            }
            self.mcu.sim.drive(self.mosi, data);
            skip(&mut self.mcu, HALF);
            let high = level(&self.mcu, MISO) == Level::High;
            received = received << 1 | u8::from(high);
            self.mcu.sim.drive(self.sck, drive(idle == (self.config & CPHA != 0)));
            skip(&mut self.mcu, HALF);
            if self.config & CPHA == 0 {
                self.mcu.sim.drive(self.sck, drive(idle));
            }
        }
        skip(&mut self.mcu, HALF);
        received
    }

    /// A transaction that sends `bytes`. Returns what came.
    fn transaction(&mut self, bytes: &[u8]) -> Vec<u8> {
        self.select(true);
        let received = bytes.iter().map(|&byte| self.byte(byte)).collect();
        self.select(false);
        received
    }
}

/// Section 6.26.3: "The incoming data on MOSI will be stored in the RXD buffer
/// and the data in the TXD buffer will be clocked out on MISO." END comes when
/// "CSN goes high", and AMOUNT is "updated when a granted transaction is
/// completed". Table 47 has the four modes.
#[test]
fn a_granted_transaction_exchanges_the_buffers() {
    for (base, irq) in [(SPIS0, 3), (SPIS1, 4), (SPIS2, 35)] {
        for config in [0, CPHA, CPOL, CPOL | CPHA] {
            let mut rig = rig(base, config);
            rig.set(INTENSET, 1 << 1).release();
            assert_eq!(rig.transaction(&[0xA1, 0xB2, 0xC3]), [0x11, 0x22, 0x33], "{config}");
            assert_eq!(word(&rig.mcu, RX), 0x00C3_B2A1);
            assert_eq!((rig.get(TXD_AMOUNT), rig.get(RXD_AMOUNT)), (3, 3));
            assert_eq!((rig.get(END), rig.get(ENDRX), rig.get(STATUS)), (1, 0, 0));
            assert!(rig.mcu.requested(irq));
        }
    }
}

/// ORDER of CONFIG: "Least significant bit shifted out first".
#[test]
fn the_order_of_the_bits_can_be_reversed() {
    let mut rig = rig(SPIS0, LSB_FIRST);
    rig.release();
    assert_eq!(rig.transaction(&[0b0000_1101]), [0x11_u8.reverse_bits()]);
    assert_eq!(word(&rig.mcu, RX), 0b1011_0000);
}

/// Section 6.26.3: "The semaphore is by default assigned to the CPU after the
/// SPI slave is enabled." If the slave does not get it "the DEF (default)
/// character will be clocked out on the MISO line throughout the whole
/// transaction", also "if the semaphore is released by the CPU during the
/// transaction."
#[test]
fn a_transaction_is_ignored_while_the_cpu_has_the_semaphore() {
    let mut rig = rig(SPIS0, 0);
    assert_eq!((rig.get(SEMSTAT), rig.get(ACQUIRED)), (CPU, 0));
    rig.select(true);
    assert_eq!(rig.byte(1), 0xDD);
    rig.release();
    assert_eq!(rig.byte(2), 0xDD);
    rig.select(false);
    assert_eq!((rig.get(END), word(&rig.mcu, RX)), (0, 0));
    assert_eq!(rig.transaction(&[3]), [0x11]);
}

/// Section 6.26.3: "An ACQUIRED event will be generated immediately if the
/// ACQUIRE task is triggered while the semaphore is assigned to the CPU." While
/// the slave has it, it "will be handed over to the CPU as soon as the SPI
/// slave has released the semaphore". Section 6.26.5.9 has the values of
/// SEMSTAT.
#[test]
fn the_semaphore_is_handed_over_after_a_transaction() {
    let mut rig = rig(SPIS0, 0);
    rig.set(ACQUIRE, 1);
    assert_eq!(rig.get(ACQUIRED), 1);
    rig.set(ACQUIRED, 0).release();
    assert_eq!(rig.get(SEMSTAT), FREE);
    rig.select(true);
    assert_eq!(rig.get(SEMSTAT), SLAVE);
    // "will have no effect."
    rig.set(RELEASE, 1);
    assert_eq!(rig.get(SEMSTAT), SLAVE);
    rig.set(ACQUIRE, 1);
    assert_eq!((rig.get(SEMSTAT), rig.get(ACQUIRED)), (PENDING, 0));
    rig.select(false);
    assert_eq!((rig.get(SEMSTAT), rig.get(ACQUIRED), rig.get(END)), (CPU, 1, 1));
}

/// Section 6.26.3: with the shortcut END_ACQUIRE "the semaphore will be handed
/// over to the CPU automatically after the granted transaction has completed."
/// Without it "the same TX data will be clocked out" again.
#[test]
fn end_can_acquire_the_semaphore() {
    for (shorts, second) in [(0, 0x11), (1 << 2, 0xDD)] {
        let mut rig = rig(SPIS0, 0);
        rig.set(SHORTS, shorts).release();
        assert_eq!(rig.transaction(&[1]), [0x11]);
        assert_eq!(rig.transaction(&[2]), [second]);
        assert_eq!(rig.get(ACQUIRED), shorts >> 2);
    }
}

/// Section 6.26.3: "If the SPI slave receives more than MAXRX number of bytes,
/// an OVERFLOW will be indicated in the STATUS register and the incoming bytes
/// will be discarded." If it "is forced to transmit more than MAXTX number of
/// bytes, an OVERREAD will be indicated in the STATUS register and the ORC
/// character will be clocked out", which AMOUNT does not include. "The ENDRX
/// event is generated when the RX buffer has been filled."
#[test]
fn the_ends_of_the_buffers_are_kept() {
    let mut rig = rig(SPIS0, 0);
    rig.set(TXD_MAXCNT, 1).set(RXD_MAXCNT, 2).release();
    rig.select(true);
    assert_eq!(rig.byte(1), 0x11);
    assert_eq!((rig.get(STATUS), rig.get(ENDRX)), (0, 0));
    assert_eq!(rig.byte(2), 0xEE);
    assert_eq!((rig.get(STATUS), rig.get(ENDRX)), (OVERREAD, 1));
    assert_eq!(rig.byte(3), 0xEE);
    assert_eq!(rig.get(STATUS), OVERREAD | OVERFLOW);
    rig.select(false);
    assert_eq!((rig.get(TXD_AMOUNT), rig.get(RXD_AMOUNT)), (1, 2));
    assert_eq!(word(&rig.mcu, RX), 0x0201);
    rig.set(STATUS, OVERREAD);
    assert_eq!(rig.get(STATUS), OVERFLOW);
}

/// Section 6.26.4: "The MISO line is set in high impedance as long as the SPI
/// slave is not selected with CSN."
#[test]
fn miso_is_only_driven_while_selected() {
    let mut rig = rig(SPIS0, 0);
    assert_eq!(level(&rig.mcu, MISO), Level::Floating);
    rig.select(true);
    assert_eq!(level(&rig.mcu, MISO), Level::High);
    rig.select(false);
    assert_eq!(level(&rig.mcu, MISO), Level::Floating);
}

/// Section 6.26.6.2: tSPIS,VSO, "CLK edge to MISO valid", is 59 ns at most, and
/// tSPIS,HSO, the "MISO hold time after CLK edge", 20 ns at least.
#[test]
fn miso_changes_within_its_limits() {
    let mut rig = rig(SPIS0, 0);
    // 0b0101_0101 changes with each trailing edge.
    program(&mut rig.mcu, TX, 0x55);
    rig.release().select(true);
    for bit in 0..7 {
        rig.mcu.sim.drive(rig.sck, Drive::High);
        skip(&mut rig.mcu, HALF);
        let edge = rig.mcu.now();
        rig.mcu.sim.drive(rig.sck, Drive::Low);
        let mut levels = [20, 59].map(|ns| {
            rig.mcu.advance_to(edge + microsim_core::sim::Time::from_ns(ns)).unwrap();
            level(&rig.mcu, MISO) == Level::High
        });
        levels.reverse();
        assert_eq!(levels, [bit % 2 == 0, bit % 2 != 0]);
        skip(&mut rig.mcu, HALF);
    }
}

/// Section 6.26.6.2: tSPIS,SUCSN, the "CSN to CLK setup time", is 1000 ns, and
/// tSPIS,CWH, the "CSN inactive time", 300 ns.
#[test]
fn a_master_that_is_too_fast_is_a_finding() {
    let mut early = rig(SPIS0, 0);
    early.mcu.sim.drive(early.csn, Drive::Low);
    skip(&mut early.mcu, 50);
    early.mcu.sim.drive(early.sck, Drive::High);
    let end = early.mcu.time_of_cycle(early.mcu.cycles() + 10);
    let fault = early.mcu.advance_to(end).unwrap_err().to_string();
    assert!(fault.contains("tSPIS,SUCSN"), "{fault}");

    let mut short = rig(SPIS0, 0);
    short.select(true);
    short.mcu.sim.drive(short.csn, Drive::High);
    skip(&mut short.mcu, 15);
    short.mcu.sim.drive(short.csn, Drive::Low);
    let end = short.mcu.time_of_cycle(short.mcu.cycles() + 10);
    let fault = short.mcu.advance_to(end).unwrap_err().to_string();
    assert!(fault.contains("tSPIS,CWH"), "{fault}");
}

/// 4413_679 v1.4 section 3.37, erratum 214: "if SPIS is disabled while CSN is
/// asserted", the next transaction starts with wrong data. The workaround
/// writes to 0xA4 and 0xAC after that.
#[test]
fn disabling_a_selected_slave_is_a_fault() {
    let mut rig = rig(SPIS0, 0);
    rig.set(ENABLE, 0).set(0x0A4, 1).set(0x0AC, 1).set(ENABLE, SPIS);
    skip(&mut rig.mcu, 100);
    rig.select(true);
    assert!(rig.mcu.try_set(SPIS0 + ENABLE, 0).is_err());
}

/// What the document does not define.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    let mut disconnected = idle();
    for (register, value) in [(PSEL_SCK, 13), (PSEL_CSN, 16)] {
        disconnected.set(SPIS0 + register, value);
    }
    assert!(disconnected.try_set(SPIS0 + ENABLE, SPIS).is_err());
    assert!(rig(SPIS0, 0).mcu.try_set(SPIS0 + SEMSTAT, 0).is_err());
    assert!(rig(SPIS0, 0).mcu.try_set(SPIS0 + 0x010, 1).is_err());
    let mut rig = rig(SPIS0, 0);
    rig.set(RELEASE, 1);
    rig.mcu.sim.drive(rig.csn, Drive::Low);
    let end = rig.mcu.time_of_cycle(rig.mcu.cycles() + 4);
    assert!(rig.mcu.advance_to(end).is_err());
}
