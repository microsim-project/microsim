//! I2C1 as a target, addressed by a controller that the test drives on PB6
//! and PB7, cycle by cycle, with SCL low and high for [`HALF`] cycles each
//! unless the target holds it low.

use microsim_core::sim::net::DriverId;

use super::*;

/// I2C1's own address, in OA1[7:1] of I2C_OAR1.
const OWN: u8 = 0x42;
/// Half a period of the controller's SCL, in cycles.
const HALF: u64 = 60;
/// How long SDA holds after SCL falls, in cycles: longer than the target's
/// tSYNC.
const HOLD_DAT: u64 = 10;
/// How long a test waits to see that the target holds SCL low.
const HOLD: u64 = 500;

/// A controller on the bus, with open-drain drivers on SCL and SDA.
struct Controller {
    scl: DriverId,
    sda: DriverId,
}

impl Controller {
    fn new(b: &mut Bench) -> Self {
        let rails = b.mcu.rails;
        let sim = &mut b.mcu.sim;
        let controller = sim.add_component("controller", None);
        sim.set_rails(controller, rails);
        let scl = sim.build(controller).add_driver(b.scl, Electrical::PLACEHOLDER);
        let sda = sim.build(controller).add_driver(b.sda, Electrical::PLACEHOLDER);
        Controller { scl, sda }
    }

    fn line(b: &mut Bench, driver: DriverId, high: bool) {
        b.mcu.drive(driver, if high { Drive::HighZ } else { Drive::Low });
    }

    fn wait(b: &mut Bench, cycles: u64) {
        let until = b.now() + cycles;
        b.at(until);
    }

    fn high(b: &Bench, net: NetId) -> bool {
        b.mcu.nets().level(net) == Level::High
    }

    /// A START, with both lines high before it, which leaves SCL low.
    fn start(&self, b: &mut Bench) {
        Self::line(b, self.sda, false);
        Self::wait(b, HALF);
        self.scl_low(b);
    }

    /// Pull SCL low, and hold SDA for [`HOLD_DAT`] cycles, by when the
    /// target has seen it.
    fn scl_low(&self, b: &mut Bench) {
        Self::line(b, self.scl, false);
        Self::wait(b, HOLD_DAT);
    }

    /// With SCL low, put `bit` on SDA and let go of SCL. Returns whether SCL
    /// rose within `within` cycles.
    fn clock_up(&self, b: &mut Bench, bit: bool, within: u64) -> bool {
        Self::line(b, self.sda, bit);
        Self::wait(b, HALF - HOLD_DAT);
        Self::line(b, self.scl, true);
        for _ in 0..=within {
            if Self::high(b, b.scl) {
                return true;
            }
            Self::wait(b, 1);
        }
        false
    }

    /// Wait for SCL high, keep it high, read SDA and pull SCL low.
    fn clock_down(&self, b: &mut Bench) -> bool {
        assert!(self.clock_up_wait(b), "the target holds SCL low");
        Self::wait(b, HALF);
        let bit = Self::high(b, b.sda);
        self.scl_low(b);
        bit
    }

    fn clock_up_wait(&self, b: &mut Bench) -> bool {
        for _ in 0..100_000 {
            if Self::high(b, b.scl) {
                return true;
            }
            Self::wait(b, 1);
        }
        false
    }

    fn clock(&self, b: &mut Bench, bit: bool) -> bool {
        self.clock_up(b, bit, 0);
        self.clock_down(b)
    }

    /// Send the eight bits of `byte`, up to SCL low before the ninth.
    fn bits(&self, b: &mut Bench, byte: u8) {
        for index in (0..8).rev() {
            self.clock(b, byte >> index & 1 != 0);
        }
    }

    /// Send `byte` and return whether it was acknowledged.
    fn write(&self, b: &mut Bench, byte: u8) -> bool {
        self.bits(b, byte);
        !self.clock(b, true)
    }

    /// Read a byte, and acknowledge it if `ack`.
    fn read(&self, b: &mut Bench, ack: bool) -> u8 {
        let byte = (0..8).fold(0, |byte, _| byte << 1 | u8::from(self.clock(b, true)));
        self.clock(b, !ack);
        byte
    }

    /// A STOP, from SCL low.
    fn stop(&self, b: &mut Bench) {
        Self::line(b, self.sda, false);
        Self::wait(b, HALF - HOLD_DAT);
        Self::line(b, self.scl, true);
        assert!(self.clock_up_wait(b), "the target holds SCL low");
        Self::wait(b, HALF);
        Self::line(b, self.sda, true);
        Self::wait(b, HALF);
    }

    /// A repeated START, from SCL low.
    fn repeated_start(&self, b: &mut Bench) {
        self.clock_up(b, true, 0);
        assert!(self.clock_up_wait(b), "the target holds SCL low");
        Self::wait(b, HALF);
        self.start(b);
    }
}

/// The board sleeping, with I2C1 enabled at its own address and a
/// controller on the bus.
fn target() -> (Bench, Controller) {
    let mut b = bench();
    b.set(reg::OAR1, OA_EN | u32::from(OWN) << 1);
    let c = Controller::new(&mut b);
    Controller::wait(&mut b, HALF);
    (b, c)
}

/// Address the target for writing, clear ADDR and take the ACK.
fn addressed(b: &mut Bench, c: &Controller, read: bool) {
    c.start(b);
    c.bits(b, OWN << 1 | u8::from(read));
    b.set(reg::ICR, ADDRCF);
    assert!(!c.clock(b, true), "the address is acknowledged");
}

/// A matching address sets ADDR, with DIR and ADDCODE, and the target holds
/// SCL low before the acknowledge until ADDRCF clears ADDR.
///
/// RM0490 rev 6 section 25.4.8: "When the I2C peripheral is selected by one
/// of its enabled addresses, the ADDR interrupt status flag is set". The
/// target stretches SCL when "The ADDR flag is set and the received address
/// matches with one of the enabled target addresses. The stretch is released
/// when the software clears the ADDR flag by setting the ADDRCF bit." Section
/// 25.9.7: ADDCODE is "updated with the received address when an address
/// match event occurs", and DIR "1: Read transfer, target enters transmitter
/// mode."
#[test]
fn a_matching_address_sets_addr_and_holds_scl_until_addrcf() {
    for read in [false, true] {
        let (mut b, c) = target();
        c.start(&mut b);
        assert_eq!(b.read(reg::ISR) & BUSY, BUSY, "the START sets BUSY");
        c.bits(&mut b, OWN << 1 | u8::from(read));
        let isr = b.read(reg::ISR);
        assert_eq!(isr & (ADDR | DIR | ADDCODE), ADDR | u32::from(read) << 16 | 0x42 << 17);
        assert!(!c.clock_up(&mut b, true, HOLD), "SCL is held low");
        assert_eq!(b.read(reg::ISR) & ADDR, ADDR);
        b.set(reg::ICR, ADDRCF);
        assert_eq!(b.read(reg::ISR) & ADDR, 0);
        assert!(!c.clock_down(&mut b), "the address is acknowledged");
    }
}

/// RM0490 rev 6 section 25.4.8: "the ADDR interrupt status flag is set, and an
/// interrupt is generated if the ADDRIE bit is set."
#[test]
fn addr_requests_the_interrupt_with_addrie() {
    for (on, requested) in [(0, false), (ADDRIE, true)] {
        let (mut b, c) = target();
        b.set(reg::CR1, PE | on);
        Controller::wait(&mut b, HALF);
        c.start(&mut b);
        c.bits(&mut b, OWN << 1);
        let now = b.now();
        assert_eq!(b.requested(now), requested);
        b.set(reg::ICR, ADDRCF);
        let later = b.now() + 1;
        assert!(!b.at(later).requested(later));
    }
}

/// The target receives bytes into I2C_RXDR with RXNE set, and acknowledges
/// each. A STOP sets STOPF and clears BUSY.
///
/// RM0490 rev 6 section 25.4.8, "Target receiver": "The RXNE bit of the
/// I2C_ISR register is set when the I2C_RXDR is full" and "RXNE is cleared
/// when I2C_RXDR is read." Section 25.9.7: STOPF is set "when a STOP
/// condition is detected on the bus and the peripheral is involved in this
/// transfer", "as a target, provided that the peripheral has been addressed
/// previously during this transfer."
#[test]
fn the_target_receives_bytes_and_a_stop_sets_stopf() {
    let (mut b, c) = target();
    addressed(&mut b, &c, false);
    for byte in [0xA5, 0x3C] {
        assert!(c.write(&mut b, byte));
        assert_eq!(b.read(reg::ISR) & RXNE, RXNE);
        assert_eq!(b.read(reg::RXDR), u32::from(byte));
        assert_eq!(b.read(reg::ISR) & RXNE, 0);
    }
    assert_eq!(b.read(reg::ISR) & (STOPF | BUSY), BUSY);
    c.stop(&mut b);
    assert_eq!(b.read(reg::ISR) & (STOPF | BUSY), STOPF);
    b.set(reg::ICR, STOPCF);
    assert_eq!(b.read(reg::ISR) & STOPF, 0);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// The target holds SCL low before the acknowledge of a byte while I2C_RXDR
/// still holds the one before.
///
/// RM0490 rev 6 section 25.4.8: the target stretches SCL "In reception, the
/// I2C_RXDR register is not read yet and a new data reception is completed.
/// The stretch is released when I2C_RXDR is read."
#[test]
fn the_target_holds_scl_while_rxdr_is_full() {
    let (mut b, c) = target();
    addressed(&mut b, &c, false);
    assert!(c.write(&mut b, 0x11));
    c.bits(&mut b, 0x22);
    assert!(!c.clock_up(&mut b, true, HOLD), "SCL is held low");
    assert_eq!(b.read(reg::RXDR), 0x11);
    assert!(!c.clock_down(&mut b), "the byte is acknowledged");
    assert_eq!(b.read(reg::RXDR), 0x22);
}

/// RM0490 rev 6 section 25.9.2: NACK "is set by software, cleared by hardware
/// when the NACK is sent", and "1: a NACK is sent after current received
/// byte."
#[test]
fn nack_answers_the_next_byte_with_a_nack() {
    let (mut b, c) = target();
    addressed(&mut b, &c, false);
    b.set(reg::CR2, NACK);
    assert!(!c.write(&mut b, 0x11), "the byte is not acknowledged");
    assert_eq!(b.read(reg::CR2) & NACK, 0);
    assert_eq!(b.read(reg::RXDR), 0x11);
    assert!(c.write(&mut b, 0x22));
}

/// The target sends I2C_TXDR. TXIS asks for each byte as the one before
/// begins, and the target holds SCL low until it has one. A NACK sets NACKF,
/// and the STOP after it STOPF.
///
/// RM0490 rev 6 section 25.4.8, "Target transmitter": "A transmit interrupt
/// status (TXIS) flag is generated when the I2C_TXDR register becomes
/// empty", "When NACK is received, the NACKF flag is set" and "The TXIS bit is
/// not set when a NACK is received." The target stretches SCL "In
/// transmission, the previous data transmission is completed and no new data
/// is written in I2C_TXDR register, or the first data byte is not written
/// when the ADDR flag is cleared (TXE = 1)."
#[test]
fn the_target_sends_txdr_until_a_nack() {
    let (mut b, c) = target();
    addressed(&mut b, &c, true);
    assert_eq!(b.read(reg::ISR) & (TXIS | TXE), TXIS | TXE);
    assert!(!c.clock_up(&mut b, true, HOLD), "SCL is held low without a byte");
    b.set(reg::TXDR, 0xA5);
    let mut first = u8::from(c.clock_down(&mut b));
    assert_eq!(b.read(reg::ISR) & TXIS, TXIS, "the byte is in the shift register");
    b.set(reg::TXDR, 0x3C);
    for _ in 1..8 {
        first = first << 1 | u8::from(c.clock(&mut b, true));
    }
    c.clock(&mut b, false); // The controller acknowledges.
    assert_eq!(first, 0xA5);
    assert_eq!(c.read(&mut b, false), 0x3C);
    assert_eq!(b.read(reg::ISR) & (NACKF | TXIS | STOPF), NACKF);
    c.stop(&mut b);
    assert_eq!(b.read(reg::ISR) & (NACKF | STOPF | BUSY), NACKF | STOPF);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// A transfer to another address leaves the target alone: no ADDR, and no
/// STOPF at its STOP. BUSY is set from the START to the STOP.
///
/// RM0490 rev 6 section 25.9.7: BUSY "is set by hardware when a START
/// condition is detected, and cleared by hardware when a STOP condition is
/// detected". STOPF is set "as a target, provided that the peripheral has
/// been addressed previously during this transfer."
#[test]
fn a_transfer_to_another_address_is_ignored() {
    let (mut b, c) = target();
    c.start(&mut b);
    assert!(!c.write(&mut b, 0x43 << 1), "nobody acknowledges");
    assert_eq!(b.read(reg::ISR) & (ADDR | BUSY), BUSY);
    c.stop(&mut b);
    assert_eq!(b.read(reg::ISR) & (ADDR | BUSY | STOPF), 0);
}

/// A repeated START begins another transfer, with the address after it, and
/// the STOP at its end sets STOPF.
#[test]
fn a_repeated_start_takes_another_address() {
    let (mut b, c) = target();
    addressed(&mut b, &c, false);
    assert!(c.write(&mut b, 0x11));
    b.read(reg::RXDR);
    c.repeated_start(&mut b);
    c.bits(&mut b, OWN << 1 | 1);
    assert_eq!(b.read(reg::ISR) & (ADDR | DIR), ADDR | DIR);
    b.set(reg::ICR, ADDRCF);
    assert!(!c.clock(&mut b, true));
    b.set(reg::TXDR, 0x5A);
    assert_eq!(c.read(&mut b, false), 0x5A);
    c.stop(&mut b);
    assert_eq!(b.read(reg::ISR) & (STOPF | BUSY), STOPF);
}

/// OA2 matches with the bits OA2MSK masks, and the general call with GCEN.
///
/// RM0490 rev 6 section 25.9.4: OA2MSK "001: OA2[1] is masked and don’t
/// care. Only OA2[7:2] are compared." Section 25.4.8: "When OA2MSK[2:0] is
/// other than 0, the address comparator for OA2 excludes the I2C reserved
/// addresses (0000 XXX and 1111 XXX)", "If OA2MSK[2:0] = 7, all received
/// 7-bit addresses are acknowledged (except reserved addresses)", and "the
/// reserved addresses can be acknowledged if they are programmed in the
/// I2C_OAR1 or I2C_OAR2 register with OA2MSK[2:0] = 0." Section 25.9.1: GCEN
/// "0: General call disabled. Address 0b00000000 is NACKed."
#[test]
fn oa2_with_its_mask_and_the_general_call_match() {
    let cases: [(u32, u32, u8, Option<u32>); 9] = [
        (0, OA_EN | 0x30 << 1, 0x30, Some(0x30)),
        (0, OA_EN | 0x30 << 1, 0x31, None),
        (0, OA_EN | 1 << 8 | 0x30 << 1, 0x31, Some(0x31)),
        (0, OA_EN | 1 << 8 | 0x30 << 1, 0x32, None),
        (0, OA_EN | 7 << 8, 0x55, Some(0x55)),
        (0, OA_EN | 7 << 8, 0x05, None),
        (0, OA_EN | 0x05 << 1, 0x05, Some(0x05)),
        (GCEN, 0, 0x00, Some(0x00)),
        (0, 0, 0x00, None),
    ];
    for (gcen, oar2, address, code) in cases {
        let mut b = bench();
        b.set(reg::CR1, PE | gcen).set(reg::OAR2, oar2);
        let c = Controller::new(&mut b);
        Controller::wait(&mut b, HALF);
        c.start(&mut b);
        c.bits(&mut b, address << 1);
        let isr = b.read(reg::ISR);
        let seen = (isr & ADDR != 0).then_some((isr & ADDCODE) >> 17);
        assert_eq!(seen, code, "OAR2 {oar2:#x}, address {address:#x}");
    }
}

/// Target byte control and NOSTRETCH are not modelled. Nor is a START or a
/// STOP as a controller while the target follows another controller's
/// transfer.
#[test]
fn unmodelled_target_settings_are_faults() {
    let mut b = bench();
    let refusal = refused("I2C target byte control and NOSTRETCH (SBC, NOSTRETCH)");
    assert_eq!(b.write(reg::CR1, PE | SBC), refusal);
    assert_eq!(b.write(reg::CR1, PE | NOSTRETCH), refusal);
    let (mut b, c) = target();
    c.start(&mut b);
    let refusal = refused("setting START while another I2C controller has the bus");
    assert_eq!(b.write(reg::CR2, PCF8574 | 1 << 16 | START), refusal);
    assert_eq!(b.write(reg::CR2, STOP), refused("setting STOP while the I2C is a target"));
}

/// Clearing PE lets go of the bus, as the target holds SCL low.
///
/// RM0490 rev 6 section 25.9.1: "When PE = 0, the I2C SCL and SDA lines are
/// released."
#[test]
fn clearing_pe_lets_go_of_scl() {
    let (mut b, c) = target();
    c.start(&mut b);
    c.bits(&mut b, OWN << 1);
    assert!(!c.clock_up(&mut b, true, HOLD));
    b.set(reg::CR1, 0);
    assert!(c.clock_up(&mut b, true, 10));
    assert_eq!(b.read(reg::ISR) & (ADDR | BUSY), 0);
}
