//! Tests of the PY32L090's SPI interfaces against the PY32L090 Reference Manual
//! (Chinese) V0.2 ("RM") and Datasheet V1.4 ("DS"). What they share with the
//! PY32F032's and the PY32F040's is tested there.

use super::f040::{drive, looped_at};
use super::*;
use crate::py32l090;
use crate::spi::i2s::{CONTROLLER as I2S_CONTROLLER, I2SE, I2SMOD};
use crate::testing::Bench;
use crate::timer::tests::f040::alternate;

struct Interface {
    base: u32,
    /// Its enable register in RCC, and its bit there.
    enable: (u32, u32),
    /// RM section 10.1.3.
    irq: u32,
    /// RM section 8.1.3.
    requests: [u32; 2],
    /// The pins of SCK, MISO, MOSI and NSS with their alternate functions: DS
    /// tables 3-4 and 3-5.
    pins: [(&'static str, u32); 4],
}

const INTERFACES: [Interface; 2] = [
    Interface {
        base: SPI1,
        enable: (RCC_APBENR2, 1 << 12),
        irq: 25,
        requests: [3, 4],
        pins: [("PC10", 5), ("PC8", 5), ("PC9", 4), ("PC11", 5)],
    },
    Interface {
        base: 0x4000_3800,
        enable: (0x4002_103C, 1 << 14),
        irq: 26,
        requests: [5, 6],
        pins: [("PB4", 3), ("PB6", 4), ("PB5", 3), ("PB3", 4)],
    },
];

impl Interface {
    fn chip(&self) -> Bench {
        let mut b = Bench::with(Config::new(py32l090::device()), self.base);
        b.or(RCC_IOPENR, 0xF).or(self.enable.0, self.enable.1);
        for (pin, af) in self.pins {
            alternate(&mut b, pin, af);
        }
        b
    }

    fn pin(&self, index: usize) -> &'static str {
        self.pins[index].0
    }

    /// The chip with MOSI looped back to MISO.
    fn looped(&self) -> Bench {
        looped_at(self.chip(), self.pin(1), self.pin(2))
    }

    fn send(&self, b: &mut Bench, byte: u8) {
        b.mcu.write(self.base + reg::DR, Size::Byte, byte.into()).unwrap();
    }

    fn receive(&self, b: &mut Bench) -> u32 {
        b.mcu.read(self.base + reg::DR, Size::Byte).unwrap()
    }
}

/// Run for `cycles` cycles.
fn wait(b: &mut Bench, cycles: u64) {
    let until = b.mcu.cycles() + cycles;
    b.at(until);
}

/// Run HCLK at 72 MHz, from the PLL, which multiplies the HSI's 8 MHz by 9: RM
/// section 6.4.4.
fn from_pll(b: &mut Bench) {
    for (address, value) in [
        (0x4002_2000, 0x702),            // FLASH_ACR: LATENCY
        (0x4002_100C, (9 - 2) << 2),     // RCC_PLLCFGR: PLLMUL
        (0x4002_1000, 1 << 24 | 1 << 8), // RCC_CR: PLLON and HSION
    ] {
        b.mcu.write(address, Size::Word, value).unwrap();
    }
    let ready = b.mcu.now() + Time::from_us(100);
    b.mcu.advance_to(ready).unwrap();
    b.mcu.write(0x4002_1008, Size::Word, 2).unwrap(); // RCC_CFGR: the PLL
}

/// RM section 33.5.
#[test]
fn the_registers_have_their_reset_values() {
    for interface in &INTERFACES {
        let mut b = interface.chip();
        // SPI_DR has nothing to read.
        for register in L090_REGISTERS.iter().filter(|register| register.name != "DR") {
            assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
        }
    }
}

/// RM section 33.5.2: SPI_CR2 has bits 15, 7:4 and 2:0, and the others are
/// reserved, of which 10:8 are set after reset. FRF, bit 15, selects TI mode,
/// which the model does not have.
#[test]
fn cr2_has_frf_and_its_reserved_bits_of_reset() {
    let interface = &INTERFACES[0];
    let bits = TXEIE | RXNEIE | ERRIE | SSOE | TXDMAEN | RXDMAEN;
    for reserved in [0, 0x700] {
        let mut b = interface.chip();
        assert_eq!(b.set(reg::CR2, reserved | bits | CLRTXFIFO).read(reg::CR2), 0x700 | bits);
    }
    for bit in (11..15).chain([3]) {
        let text = interface.chip().refused(reg::CR2, 1 << bit);
        assert!(text.contains("reserved"), "bit {bit}");
    }
    let text = interface.chip().refused(reg::CR2, 1 << 15);
    assert!(text.contains("the SPI's TI mode (SPI_CR2 FRF)"));
}

/// RM chapter 33: "two SPI/I2S modules ... both include the I2S and SPI CRC
/// functions". F4h is the check value of CRC-8/SMBUS, which has the polynomial
/// 7 of section 33.5.5.
#[test]
fn both_interfaces_have_the_crc() {
    for interface in &INTERFACES {
        let cr1 = CONTROLLER | CRCEN;
        let mut b = interface.looped();
        b.set(reg::CR1, cr1).set(reg::CR1, cr1 | SPE);
        for byte in b"123456789" {
            interface.send(&mut b, *byte);
            wait(&mut b, 16 * HALF + 10);
            assert_eq!(interface.receive(&mut b), u32::from(*byte));
        }
        assert_eq!((b.read(reg::TXCRCR), b.read(reg::RXCRCR)), (0xF4, 0xF4));
    }
}

/// The same, for I2S.
#[test]
fn both_interfaces_have_i2s_mode() {
    for interface in &INTERFACES {
        let words = [0x8EAA, 0x3355];
        let mut b = interface.chip();
        // RM section 33.5.9 forbids the I2SDIV of 0 of reset.
        b.at(10).set(reg::I2SPR, 2);
        i2s::enable(&mut b, interface.base, I2S_CONTROLLER);
        i2s::send_from(&mut b, interface.base, &words);
        let sent = i2s::at_rises_of(&b, interface.pin(0), interface.pin(2), 10);
        assert!(sent.contains(&i2s::digits(&words)), "{sent}");
        assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
        let mut b = interface.chip();
        b.at(10);
        let cfgr = I2SMOD | I2S_CONTROLLER;
        assert!(b.set(reg::I2SCFGR, cfgr).refused(reg::I2SCFGR, cfgr | I2SE).contains("I2SDIV"));
    }
}

/// DS table 5-54: fSCK is 36 MHz at most in master mode. PCLK is 72 MHz, and
/// BR 000 halves it: RM section 33.5.1.
#[test]
fn a_controllers_sck_may_be_36_mhz() {
    for interface in &INTERFACES {
        let mut b = interface.looped();
        from_pll(&mut b);
        b.set(reg::CR1, MSTR | SSM | SSI).set(reg::CR1, MSTR | SSM | SSI | SPE);
        interface.send(&mut b, 0xA6);
        wait(&mut b, 40);
        assert_eq!(interface.receive(&mut b), 0xA6);
        assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    }
}

/// RM section 33.2.1: a target takes an SCK of fPCLK / 2 at most. DS table 5-54
/// has 36 MHz, which is that with PCLK at 72 MHz.
#[test]
fn a_target_takes_an_sck_of_pclk_over_2() {
    for interface in &INTERFACES {
        for fast in [false, true] {
            let mut b = interface.chip();
            if fast {
                from_pll(&mut b);
            }
            drive(&mut b, interface.pin(2), Drive::High);
            let sck = drive(&mut b, interface.pin(0), Drive::Low);
            b.set(reg::CR1, RXONLY | SSM | SPE);
            let start = b.mcu.cycles() + 50;
            for edge in 0..16 {
                let level = if edge % 2 == 0 { Drive::High } else { Drive::Low };
                let time = b.mcu.time_of_cycle(start + edge);
                b.mcu.driver_schedule(sck, level, time);
            }
            wait(&mut b, 100);
            assert_eq!(interface.receive(&mut b), 0xFF);
            assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
        }
    }
}

/// DS table 5-54: tdis(SO) is at least 2 Tpclk.
#[test]
fn a_target_releases_miso_two_cycles_after_nss() {
    let interface = &INTERFACES[0];
    let mut b = interface.chip();
    let nss = drive(&mut b, interface.pin(3), Drive::Low);
    drive(&mut b, interface.pin(0), Drive::Low);
    drive(&mut b, interface.pin(2), Drive::Low);
    b.at(50).set(reg::CR1, SPE);
    interface.send(&mut b, 0x80);
    let miso = b.mcu.pad(interface.pin(1)).unwrap();
    assert_eq!(b.at(100).mcu.nets().level(miso), Level::High);
    b.mcu.drive(nss, Drive::High);
    assert_eq!(b.at(101).mcu.nets().level(miso), Level::High);
    assert_eq!(b.at(103).mcu.nets().level(miso), Level::Floating);
}

/// RM section 33.3.9.4, with the requests of section 8.1.3 and the interrupts
/// of section 10.1.3.
#[test]
fn the_dma_and_the_interrupts_serve_both_interfaces() {
    const DIR: u32 = 1 << 5;
    const MINC: u32 = 1 << 10;
    for interface in &INTERFACES {
        let [rx, tx] = interface.requests;
        let mut b = interface.looped();
        b.or(RCC_APBENR2, 1).or(RCC_AHBENR, 1);
        for (address, value) in [
            (0x4001_0008, 0x3F3F << 16 | rx | tx << 8), // SYSCFG_CFGR3: channels 1 and 2
            (0x2000_0100, 0x4433_2211),
            (0x2000_0200, 0),
            (0x4002_000C, 4), // DMA channel 1: four bytes from SPI_DR
            (0x4002_0010, interface.base + reg::DR),
            (0x4002_0014, 0x2000_0200),
            (0x4002_0008, MINC),
            (0x4002_0008, MINC | 1),
            (0x4002_0020, 4), // channel 2: four bytes to it
            (0x4002_0024, interface.base + reg::DR),
            (0x4002_0028, 0x2000_0100),
            (0x4002_001C, MINC | DIR),
            (0x4002_001C, MINC | DIR | 1),
        ] {
            b.mcu.write(address, Size::Word, value).unwrap();
        }
        b.set(reg::CR2, RXDMAEN | TXDMAEN).set(reg::CR1, CONTROLLER | SPE);
        wait(&mut b, 4 * 16 * HALF + 10);
        assert_eq!(b.mcu.read(0x2000_0200, Size::Word), Ok(0x4433_2211));
        assert!(!b.requests(interface.irq));
        b.set(reg::CR2, TXEIE);
        wait(&mut b, 1);
        assert!(b.requests(interface.irq));
    }
}
