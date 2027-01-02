//! Tests of I2C1 to I2C3 against RM0383 rev 4 chapter 18, on the whole chip.
//! What they share with the PY32's I2C is tested in `microsim-py32`.
//!
//! PCLK1 is the HSI's 16 MHz unless a test says otherwise. [`Bus::set_up`] has
//! SCL at 100 kHz: 80 cycles low and 80 high.

use microsim_core::FindingKind;
use microsim_core::sim::net::{Drive, Electrical, NetId};
use microsim_core::sim::{Task, Time};
use microsim_parts::memory::eeprom_24xx::{self, Eeprom, Timing};
use microsim_proto::i2c;
use microsim_proto::i2c::testing::Controller;

use super::*;
use crate::i2c::f4::*;

/// RM0383 rev 4 table 1.
pub(super) const I2C1: u32 = 0x4000_5400;
pub(super) const I2C2: u32 = 0x4000_5800;
pub(super) const I2C3: u32 = 0x4000_5C00;

/// RCC_APB1ENR, and I2C1EN to I2C3EN in it: section 6.3.11.
const RCC_APB1ENR: u32 = RCC + 0x40;
const I2CEN: u32 = 0b111 << 21;

const GPIO_OTYPER: u32 = 0x04;

/// The EEPROM's address byte for a write, and for a read.
pub(super) const WRITE: u32 = 0xA0;
pub(super) const READ: u32 = 0xA1;

/// I2C_OAR1's address and I2C_OAR2's.
const FIRST: u8 = 0x42;
const SECOND: u8 = 0x94;

/// The pins that carry SCL and SDA of an I2C, with their functions: DS10314 rev
/// 8 table 9.
pub(super) const I2C1_PINS: [(&str, u32); 2] = [("PB6", 4), ("PB7", 4)];
pub(super) const I2C2_PINS: [(&str, u32); 2] = [("PB10", 4), ("PB3", 9)];
pub(super) const I2C3_PINS: [(&str, u32); 2] = [("PA8", 4), ("PC9", 4)];

/// The chip with the clocks of the I2Cs on, and one of them on a bus.
pub(super) struct Bus {
    pub(super) mcu: Standalone,
    base: u32,
    scl: NetId,
    sda: NetId,
}

impl Bus {
    pub(super) fn new(base: u32, pins: [(&str, u32); 2]) -> Bus {
        Bus::on(sleeping(), base, pins)
    }

    fn on(mut mcu: Standalone, base: u32, pins: [(&str, u32); 2]) -> Bus {
        write(&mut mcu, RCC_APB1ENR, I2CEN);
        for (pin, af) in pins {
            alternate(&mut mcu, pin, af);
            open_drain(&mut mcu, pin);
        }
        let [scl, sda] = pins.map(|(pin, _)| mcu.pad(pin).unwrap());
        Bus { mcu, base, scl, sda }
    }

    /// I2C1 on PB6 and PB7, at 100 kHz.
    fn i2c1() -> Bus {
        let mut bus = Bus::new(I2C1, I2C1_PINS);
        bus.set_up();
        bus
    }

    /// Section 18.6.8: "Thigh = CCR * TPCLK1", and section 18.6.9: TRISE is
    /// 1000 ns and one more period.
    pub(super) fn set_up(&mut self) {
        self.set(reg::CR2, 16).set(reg::CCR, 80).set(reg::TRISE, 17).set(reg::CR1, PE);
    }

    pub(super) fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        write(&mut self.mcu, self.base + offset, value);
        self
    }

    pub(super) fn get(&mut self, offset: u32) -> u32 {
        read(&mut self.mcu, self.base + offset)
    }

    pub(super) fn or(&mut self, offset: u32, bits: u32) -> &mut Self {
        let value = self.get(offset) | bits;
        self.set(offset, value)
    }

    /// The text of the fault of a write.
    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.mcu.write(self.base + offset, Size::Word, value).unwrap_err().to_string()
    }

    /// Run until one of `flags` is set in I2C_SR1.
    #[track_caller]
    pub(super) fn until(&mut self, flags: u32) -> &mut Self {
        for _ in 0..20_000 {
            if self.get(reg::SR1) & flags != 0 {
                return self;
            }
            wait(&mut self.mcu, 1);
        }
        panic!("I2C_SR1 is {:#x}, without {flags:#x}", self.get(reg::SR1));
    }

    /// Run until BUSY is clear.
    #[track_caller]
    pub(super) fn idle(&mut self) -> &mut Self {
        for _ in 0..20_000 {
            if self.get(reg::SR2) & BUSY == 0 {
                return self;
            }
            wait(&mut self.mcu, 1);
        }
        panic!("I2C_SR2 is {:#x}", self.get(reg::SR2));
    }

    /// Set START, and send an address byte once SB is set.
    #[track_caller]
    pub(super) fn address(&mut self, byte: u32) -> &mut Self {
        self.or(reg::CR1, START).until(SB).set(reg::DR, byte)
    }

    /// Wait for ADDR and clear it.
    #[track_caller]
    pub(super) fn addressed(&mut self) -> &mut Self {
        self.until(ADDR);
        self.get(reg::SR2);
        self
    }

    #[track_caller]
    pub(super) fn send(&mut self, byte: u32) -> &mut Self {
        self.until(TXE).set(reg::DR, byte)
    }

    #[track_caller]
    fn take(&mut self) -> u32 {
        self.until(RXNE).get(reg::DR)
    }

    /// The interrupt lines that are requested.
    fn lines(&mut self) -> Lines {
        wait(&mut self.mcu, 1);
        *self.mcu.chip.io.interrupts(self.mcu.cycles())
    }

    /// A 24LC256 at address 50h, which has 0xFF in each byte, and pull-ups.
    pub(super) fn eeprom(&mut self) -> Eeprom {
        let rails = self.mcu.rails;
        let sim = &mut self.mcu.sim;
        let component = sim.component_add("U2", Some("24LC256"));
        sim.rails_set(component, rails);
        let [a0, a1, a2, wp] = ["A0", "A1", "A2", "WP"].map(|name| sim.net_add(name));
        for (net, drive) in [a0, a1, a2, wp]
            .map(|net| (net, Drive::Low))
            .into_iter()
            .chain([self.scl, self.sda].map(|net| (net, Drive::PullUp)))
        {
            let driver = sim.build(component).driver_add(net, Electrical::PLACEHOLDER);
            sim.drive(driver, drive);
        }
        let pins = eeprom_24xx::Pins { a0, a1, a2, scl: self.scl, sda: self.sda, wp };
        let size = eeprom_24xx::Size::Kbit256;
        let memory = vec![0xFF; size.bytes()];
        eeprom_24xx::add(&mut sim.build(component), pins, size, Timing::VCC_2V5, memory)
    }

    /// Another controller, and pull-ups, which runs `script` from 10 µs on.
    fn script<T, F>(&mut self, script: impl FnOnce(Controller) -> F + Send + 'static) -> Task<T>
    where
        T: Send + 'static,
        F: Future<Output = T> + Send + 'static,
    {
        let rails = self.mcu.rails;
        let component = self.mcu.sim.component_add("M", Some("I2C controller"));
        self.mcu.sim.rails_set(component, rails);
        let mut sim = self.mcu.sim.build(component);
        let controller = Controller::on(&mut sim, i2c::Pins { scl: self.scl, sda: self.sda });
        sim.spawn(move |cx| async move {
            cx.delay(Time::from_us(10)).await;
            script(controller).await
        })
    }

    /// What the script returned, once it is done and the I2C has seen it.
    #[track_caller]
    fn done<T: 'static>(&mut self, task: &Task<T>) -> T {
        for _ in 0..50_000 {
            if let Some(result) = self.mcu.sim.result_take(task) {
                wait(&mut self.mcu, 2);
                return result;
            }
            wait(&mut self.mcu, 1);
        }
        panic!("the controller waits: I2C_SR1 is {:#x}", self.get(reg::SR1));
    }

    #[track_caller]
    pub(super) fn no_findings(&self) {
        assert!(self.mcu.sim.findings().is_empty(), "{:?}", self.mcu.sim.findings());
    }
}

/// Make `pin` an open-drain output, as an I2C needs it.
fn open_drain(mcu: &mut Standalone, pin: &str) {
    let port = GPIOA + 0x400 * u32::from(pin.as_bytes()[1] - b'A');
    let index = pin[2..].parse::<u32>().unwrap();
    let value = read(mcu, port + GPIO_OTYPER) | 1 << index;
    write(mcu, port + GPIO_OTYPER, value);
}

/// Each I2C writes to an EEPROM on its pins and reads it back, with its own
/// interrupts for events and errors: RM0383 rev 4 tables 37 and 70.
#[test]
fn each_i2c_works_an_eeprom_with_its_two_interrupts() {
    for (base, pins, event, error) in
        [(I2C1, I2C1_PINS, 31, 32), (I2C2, I2C2_PINS, 33, 34), (I2C3, I2C3_PINS, 72, 73)]
    {
        let mut bus = Bus::new(base, pins);
        let eeprom = bus.eeprom();
        bus.set_up();
        bus.address(WRITE).addressed().send(0x12).send(0x34).send(0x5A).send(0xC3);
        bus.until(BTF).or(reg::CR1, STOP).idle();
        // tWC, the write cycle, is 5 ms at most.
        wait(&mut bus.mcu, 16_000 * 6);
        assert_eq!(eeprom.memory(&mut bus.mcu.sim)[0x1234..0x1236], [0x5A, 0xC3]);

        bus.or(reg::CR1, ACK).address(WRITE).addressed().send(0x12).send(0x34).until(BTF);
        // Section 18.3.3, "For 2-byte reception": "Wait until ADDR = 1", "Set
        // ACK low, set POS high", "Clear ADDR flag", "Wait until BTF = 1", "Set
        // STOP high", "Read data 1 and 2".
        bus.address(READ).until(ADDR);
        bus.set(reg::CR1, PE | POS).get(reg::SR2);
        bus.until(BTF).or(reg::CR1, STOP);
        assert_eq!([bus.get(reg::DR), bus.get(reg::DR)], [0x5A, 0xC3]);
        bus.idle();

        bus.or(reg::CR2, ITEVTEN | ITERREN).or(reg::CR1, START).until(SB);
        assert_eq!(bus.lines(), Lines::line(event), "SB");
        bus.set(reg::DR, 0x40).until(AF);
        assert_eq!(bus.lines(), Lines::line(error), "AF");
        bus.no_findings();
    }
}

/// With POS, ACK is for the second byte, and is taken at the end of the first.
/// The first is acknowledged whatever ACK is. Without POS, ACK is for the
/// first.
///
/// Section 18.6.1, POS: "ACK bit controls the (N)ACK of the next byte which is
/// received in the shift register". An STM32F411RET6 refuses the second byte
/// with ACK cleared before the address, before ADDR is cleared or up to 6.8
/// bits after, and acknowledges it with ACK cleared 9 bits after. Without POS
/// it does the same with the first.
#[test]
fn with_pos_ack_is_taken_for_the_second_byte_at_the_end_of_the_first() {
    /// When ACK is cleared: before the address, or cycles after ADDR is
    /// cleared. A bit has 160.
    #[derive(Clone, Copy, Debug)]
    enum Cleared {
        BeforeAddress,
        After(u64),
    }
    use Cleared::*;
    for (pos, taken) in [(0, 1), (POS, 2)] {
        for (cleared, refused) in
            [(BeforeAddress, true), (After(0), true), (After(1095), true), (After(1447), false)]
        {
            let mut bus = Bus::i2c1();
            bus.eeprom();
            bus.address(WRITE).addressed().send(0).send(0).until(BTF);
            let ack = if matches!(cleared, BeforeAddress) { 0 } else { ACK };
            bus.set(reg::CR1, PE | pos | ack).address(READ).until(ADDR).get(reg::SR2);
            if let After(cycles) = cleared {
                wait(&mut bus.mcu, cycles);
                bus.set(reg::CR1, PE | pos);
            }
            // How many bytes come before the NACK, with I2C_DR read in time.
            let mut bytes = 0;
            for _ in 0..5 {
                wait(&mut bus.mcu, 160 * 9);
                while bus.get(reg::SR1) & RXNE != 0 {
                    bus.get(reg::DR);
                    bytes += 1;
                }
            }
            assert_eq!(bytes, taken + u32::from(!refused), "POS {pos:#x}, {cleared:?}");
            bus.no_findings();
        }
    }
}

/// SCL is low and high for I2C_CCR periods of PCLK1, whatever PCLK2 is.
///
/// Section 18.6.8: "Thigh = CCR * TPCLK1, Tlow = CCR * TPCLK1".
#[test]
fn scl_counts_pclk1() {
    let mut bus = Bus::new(I2C1, I2C1_PINS);
    bus.eeprom();
    // PPRE1 100: PCLK1 is HCLK / 2. PPRE2 101: PCLK2 is HCLK / 4 (section
    // 6.3.3).
    write(&mut bus.mcu, RCC_CFGR, 0b101 << 13 | 0b100 << 10);
    bus.set(reg::CR2, 8).set(reg::CCR, 40).set(reg::TRISE, 9).set(reg::CR1, PE);
    let from = bus.mcu.cycles();
    bus.address(WRITE).until(ADDR);
    let edges = edges(&bus.mcu, "PB6", from);
    let widths: Vec<_> = edges.windows(2).map(|pair| pair[1].0 - pair[0].0).collect();
    // The wait for the address is before the first rise.
    assert_eq!(widths[1..17], [80; 16]);
}

/// Section 18.6: every register is 0 after reset but for I2C_TRISE, which is 2.
/// SWRST brings that back.
#[test]
fn the_registers_have_their_reset_values() {
    let mut bus = Bus::new(I2C1, I2C1_PINS);
    let offsets = REGISTERS.iter().map(|register| register.offset);
    let read = |bus: &mut Bus| offsets.clone().map(|offset| bus.get(offset)).collect::<Vec<_>>();
    let reset = [0, 0, 0, 0, 0, 0, 0, 0, 2, 0];
    assert_eq!(read(&mut bus), reset);
    bus.set(reg::OAR1, 0x42).set(reg::OAR2, 0x95).set(reg::TRISE, 9).set(reg::FLTR, ANOFF);
    bus.set(reg::CR1, SWRST).set(reg::CR1, 0);
    assert_eq!(read(&mut bus), reset);
}

/// A target answers both of its addresses, and DUALF tells which it was. It
/// does so whether bit 14 of I2C_OAR1 is set or not.
///
/// Section 18.6.4, ENDUAL: "Both OAR1 and OAR2 are recognized in 7-bit
/// addressing mode". Section 18.6.7, DUALF: "Received address matched with
/// OAR2". Section 18.6.3, bit 14: "Should always be kept at 1 by software".
#[test]
fn a_target_answers_both_of_its_addresses() {
    for bit_14 in [0, 1 << 14] {
        let mut bus = Bus::i2c1();
        bus.set(reg::OAR1, bit_14 | u32::from(FIRST));
        bus.set(reg::OAR2, u32::from(SECOND) | ENDUAL).set(reg::CR1, PE | ACK);
        let script = bus.script(|c| async move {
            c.start().await;
            let answers = [c.send(FIRST).await, c.send(0x5A).await];
            c.start().await;
            (answers, c.send(SECOND | 1).await, c.receive_all(1).await)
        });
        bus.until(ADDR);
        assert_eq!(bus.get(reg::SR2), BUSY);
        assert_eq!(bus.take(), 0x5A);
        bus.until(ADDR);
        assert_eq!(bus.get(reg::SR2), BUSY | TRA | DUALF);
        bus.send(0xC3).until(AF);
        assert_eq!(bus.done(&script), ([true; 2], true, vec![0xC3]));
        bus.no_findings();
    }
}

/// I2C1 writes to I2C2 at a 10-bit address on one bus, in the sequence of
/// figure 164: EV5, EV9, EV6 and EV8.
///
/// Section 18.3.3: "sending the header sequence" sets ADD10, and then "the
/// second address byte" ADDR. Section 18.3.2: "the comparison includes the
/// header sequence (11110xx0)".
#[test]
fn a_10_bit_address_reaches_another_i2c_of_the_chip() {
    let mcu = Standalone::wired(Config::new(device()).skip_start_up(), |sim, rails, chip| {
        let (scl, sda) = (sim.net_add("SCL"), sim.net_add("SDA"));
        let chip = chip.pad("BOOT0", rails.gnd);
        chip.pad("PB6", scl).pad("PB10", scl).pad("PB7", sda).pad("PB3", sda)
    });
    let mut bus = Bus::on(put_to_sleep(mcu.unwrap()), I2C1, I2C1_PINS);
    bus.eeprom();
    bus.set_up();
    for (pin, af) in I2C2_PINS {
        alternate(&mut bus.mcu, pin, af);
        open_drain(&mut bus.mcu, pin);
    }
    for (offset, value) in
        [(reg::CR2, 16), (reg::OAR1, ADDMODE | 1 << 14 | 0x2A7), (reg::CR1, PE | ACK)]
    {
        write(&mut bus.mcu, I2C2 + offset, value);
    }
    let target = |bus: &mut Bus, offset| read(&mut bus.mcu, I2C2 + offset);
    bus.address(0b1111_0100).until(ADD10);
    bus.set(reg::DR, 0xA7).addressed();
    assert_eq!(target(&mut bus, reg::SR1), ADDR);
    assert_eq!(target(&mut bus, reg::SR2), BUSY);
    bus.send(0x5A).until(BTF).or(reg::CR1, STOP).idle();
    assert_eq!(target(&mut bus, reg::SR1), RXNE | STOPF);
    assert_eq!(target(&mut bus, reg::DR), 0x5A);
    bus.no_findings();
}

/// Section 18.6.2, FREQ: "The minimum allowed frequency is 2 MHz". Section
/// 18.3.3: "4 MHz in Fm mode".
#[test]
fn a_clock_too_slow_for_the_mode_is_a_fault() {
    // HPRE 1010 and 1011: HCLK is the HSI's 16 MHz / 8 and / 16.
    for (hpre, freq, ccr, ok) in [
        (0b1010, 2, 10, true),
        (0b1011, 1, 5, false),
        (0b1010, 2, FS | 4, false),
        (0b1001, 4, FS | 4, true),
    ] {
        let mut bus = Bus::new(I2C1, I2C1_PINS);
        bus.eeprom();
        write(&mut bus.mcu, RCC_CFGR, hpre << 4);
        wait(&mut bus.mcu, 32);
        bus.set(reg::CR2, freq).set(reg::CCR, ccr).set(reg::TRISE, 3).set(reg::CR1, PE | START);
        let time = bus.mcu.time_of_cycle(bus.mcu.cycles() + 200);
        let result = bus.mcu.advance_to(time);
        if ok {
            assert_eq!(result, Ok(Stop::Deadline));
            assert_eq!(bus.get(reg::SR1), SB);
        } else {
            let text = result.unwrap_err().to_string();
            assert!(text.contains("FREQ below the least"), "{text}");
        }
    }
}

/// Section 18.6.10: ANOFF and DNF "must be configured only when the I2C is
/// disabled (PE = 0)". The digital filter is not modelled.
#[test]
fn the_analogue_filter_is_kept_and_the_digital_one_is_a_fault() {
    let mut bus = Bus::new(I2C1, I2C1_PINS);
    assert_eq!(bus.set(reg::FLTR, ANOFF).get(reg::FLTR), ANOFF);
    assert_eq!(bus.set(reg::CR1, PE).set(reg::FLTR, ANOFF).get(reg::FLTR), ANOFF);
    let text = bus.refused(reg::FLTR, 0);
    assert!(text.contains("changing I2C_FLTR while PE is set"), "{text}");
    let text = bus.refused(reg::FLTR, 1);
    assert!(text.contains("digital noise filter"), "{text}");
}

/// Packet error checking and SMBus mode have no model. Reserved bits: sections
/// 18.6.1 to 18.6.10.
#[test]
fn unmodelled_modes_and_reserved_bits_are_faults() {
    let mut bus = Bus::new(I2C1, I2C1_PINS);
    for (offset, value, what) in [
        (reg::CR1, ENPEC, "packet error checking"),
        (reg::CR1, PEC, "packet error checking"),
        (reg::CR1, SMBUS, "SMBus mode"),
        (reg::CR1, SMBTYPE, "SMBus mode"),
        (reg::CR1, ENARP, "SMBus mode"),
        (reg::CR1, ALERT, "SMBus mode"),
        (reg::CR1, 1 << 2, "a reserved bit of I2C_CR1"),
        (reg::CR1, 1 << 14, "a reserved bit of I2C_CR1"),
        (reg::CR2, 1 << 6, "a reserved bit of I2C_CR2"),
        (reg::OAR1, 1 << 10, "a reserved bit of I2C_OAR1"),
        (reg::OAR2, 1 << 8, "a reserved bit of I2C_OAR2"),
        (reg::CCR, 1 << 12, "a reserved bit of I2C_CCR"),
        (reg::TRISE, 1 << 6, "a reserved bit of I2C_TRISE"),
        (reg::FLTR, 1 << 5, "a reserved bit of I2C_FLTR"),
    ] {
        let text = bus.refused(offset, value);
        assert!(text.to_lowercase().contains(&what.to_lowercase()), "{what}: {text}");
    }
}

/// Section 18.6: "The peripheral registers have to be accessed by half-words
/// (16 bits) or words (32 bits)." A byte of I2C_DR is taken too, as the DMA
/// moves one with ST's HAL: section 2.1.7 has the bridge make it a word.
#[test]
fn a_byte_access_is_a_fault_but_to_i2c_dr() {
    let mut bus = Bus::new(I2C1, I2C1_PINS);
    assert_eq!(bus.mcu.read(I2C1 + reg::TRISE, Size::Half).unwrap(), 2);
    assert_eq!(bus.mcu.read(I2C1 + reg::DR, Size::Byte).unwrap(), 0);
    let text = bus.mcu.read(I2C1 + reg::CR1, Size::Byte).unwrap_err().to_string();
    assert!(text.contains("a byte access to an I2C register other than I2C_DR"), "{text}");
}

/// Section 6.3.11: I2C1EN is 0 after reset, "I2C1 clock disabled".
#[test]
fn an_access_without_the_clock_is_a_fault() {
    let mut bus = Bus::new(I2C1, I2C1_PINS);
    write(&mut bus.mcu, RCC_APB1ENR, 0);
    let text = bus.mcu.read(I2C1, Size::Word).unwrap_err().to_string();
    assert!(text.contains("an I2C interface with its clock disabled in RCC"), "{text}");
}

/// ES0287 rev 6 section 2.9.3: "If a controller generates a misplaced Stop on
/// the bus (bus error) while the microcontroller I2C peripheral attempts to
/// switch to Controller mode by setting the START bit, the Start condition is
/// not properly generated." A STOP "only at the end of the full byte (8 bits +
/// acknowledge)" is in its place.
#[test]
fn a_misplaced_stop_while_start_waits_is_a_finding() {
    for (clocks, start, found) in
        [(0, true, 1), (3, true, 1), (8, true, 1), (9, true, 0), (18, true, 0), (3, false, 0)]
    {
        let mut bus = Bus::i2c1();
        bus.mcu.sim.allow(FindingKind::Erratum);
        let script = bus.script(move |c| async move {
            c.start().await;
            for _ in 0..clocks {
                c.clock(true).await;
            }
            c.stop().await;
        });
        while bus.get(reg::SR2) & BUSY == 0 {
            wait(&mut bus.mcu, 1);
        }
        if start {
            bus.or(reg::CR1, START);
        }
        bus.done(&script);
        let findings = bus.mcu.sim.findings();
        assert_eq!(findings.len(), found, "{clocks} clocks: {findings:?}");
        assert!(findings.iter().all(|finding| finding.by.contains("2.9.3")));
    }
}
