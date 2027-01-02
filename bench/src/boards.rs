//! Chips with what their firmware needs around them to run.

use microsim_avr::chip::{Config as AvrConfig, Standalone as Avr};
use microsim_avr::{atmega32u4, atmega328p, attiny1614};
use microsim_ch32::ch32v003::{self, Standalone as Ch32v003};
use microsim_core::chip::MachineBuilder;
use microsim_core::chip::oscillator::{Pins, crystal_add};
use microsim_core::param::Param;
use microsim_core::sim::Sim;
use microsim_core::sim::net::{Crystal, NetId, Rails};
use microsim_core::units::{Capacitance, Frequency};
use microsim_esp::esp32c3::{self, Standalone as Esp32c3};
use microsim_loader::{EM_ARM, EM_AVR, EM_MSP430, EM_RISCV, elf_parse};
use microsim_lpc::lpc55s69::{self, Standalone as Lpc55s69};
use microsim_msp430::chip::{Config as Msp430Config, Standalone as Msp430};
use microsim_msp430::msp430g2553::{self, Calibrated};
use microsim_nrf::nrf52840::{self, Standalone as Nrf};
use microsim_stm32::stm32u5a5::{self, Standalone as Stm32u5a5};

/// An ATmega328P running `elf` on a crystal of 16 MHz, undivided.
pub fn atmega328p(elf: &[u8]) -> Avr {
    let config = AvrConfig::new(atmega328p::device()).fuse("CKSEL", 0b0111).unprogram("CKDIV8");
    avr(config, ["PB6", "PB7"], elf)
}

/// An ATmega32U4 running `elf` on a crystal of 16 MHz, undivided, and without
/// the boot loader and HWB.
pub fn atmega32u4(elf: &[u8]) -> Avr {
    let config = AvrConfig::new(atmega32u4::device()).fuses(&[0xFF, 0xD9, 0xFB]);
    avr(config, ["XTAL1", "XTAL2"], elf)
}

fn avr(config: AvrConfig, xtal: [&str; 2], elf: &[u8]) -> Avr {
    let mut mcu = Avr::new(config.skip_start_up()).unwrap();
    let ends = xtal.map(|pin| mcu.pad(pin).unwrap());
    crystal_place(&mut mcu.sim, ends, mcu.rails.gnd, Frequency::from_mhz(16));
    mcu.load(&elf_parse(elf, EM_AVR).unwrap()).unwrap();
    mcu
}

/// An ATtiny1614 running `elf`. Its clock is 20 MHz divided by 6, until the
/// program changes that.
pub fn attiny1614(elf: &[u8]) -> attiny1614::Standalone {
    let config = attiny1614::Config::new(attiny1614::device()).params(Param::Typical);
    let mut mcu = attiny1614::Standalone::new(config.skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_AVR).unwrap()).unwrap();
    mcu
}

/// An MSP430G2553 running `elf`, with RST/NMI on VCC and its DCO's constants
/// for 16 MHz in segment A.
pub fn msp430g2553(elf: &[u8]) -> Msp430 {
    let config = Msp430Config::new(msp430g2553::device()).part("MSP430G2553IN20");
    let config = config.params(Param::Typical);
    let config = config.calibrated(Calibrated::Mhz16, 0x8F, 0x95, 16_000_000);
    let wire = |_: &mut _, rails: Rails, chip: MachineBuilder<_>| chip.pad("RST", rails.vcc);
    let mut mcu = Msp430::wired(config, wire).unwrap();
    mcu.load(&elf_parse(elf, EM_MSP430).unwrap()).unwrap();
    mcu
}

/// A CH32V003 running `elf`, which is assembled with [`ch32v003_asm!`].
pub fn ch32v003(elf: &[u8]) -> Ch32v003 {
    let config = ch32v003::Config::new(ch32v003::device()).params(Param::Typical);
    let mut mcu = Ch32v003::new(config.skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    mcu
}

/// Assembles a program for the CH32V003.
macro_rules! ch32v003_asm {
    ($text:literal) => {
        microsim_asm::riscv_asm!(march = "rv32ec_zicsr_zifencei", $text)
    };
}
pub(crate) use ch32v003_asm;

/// An LPC55S69 running `elf` on its FRO of 12 MHz, as after reset.
pub fn lpc55s69(elf: &[u8]) -> Lpc55s69 {
    let config = lpc55s69::Config::new(lpc55s69::device()).part("LPC55S69JBD100");
    let mut mcu = Lpc55s69::new(config.params(Param::Typical)).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu
}

/// Assembles a program for the LPC55S69, whose vector table comes first.
macro_rules! lpc55s69_asm {
    ($text:literal) => {
        microsim_asm::thumb_asm!(cpu = "cortex-m33", base = "0x0", $text)
    };
}
pub(crate) use lpc55s69_asm;

/// An ESP32-C3 running `elf`, which is assembled with [`esp32c3_asm!`], in its
/// SRAM. The CPU has 20 MHz from the crystal, as after reset.
pub fn esp32c3(elf: &[u8]) -> Esp32c3 {
    // Where esp32c3_asm! links.
    let config = esp32c3::Config::new(esp32c3::device()).part("ESP32-C3FH4").entry(0x4038_0000);
    let mut mcu = Esp32c3::new(config.params(Param::Typical)).unwrap();
    mcu.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    mcu
}

/// Assembles a program for the SRAM of the ESP32-C3.
macro_rules! esp32c3_asm {
    ($text:literal) => {
        microsim_asm::riscv_asm!(march = "rv32imc_zicsr_zifencei", base = "0x40380000", $text)
    };
}
pub(crate) use esp32c3_asm;

/// An nRF52840 running `elf`, with both of its crystals.
pub fn nrf52840(elf: &[u8]) -> Nrf {
    let config = nrf52840::Config::new(nrf52840::device()).part("nRF52840-QIAA-F");
    // The words that nrfx reads to find the chip's errata.
    let config = config.ficr_word(0x130, 8).ficr_word(0x134, 3);
    let mut mcu = Nrf::new(config).unwrap();
    for (pads, hz) in [(["XC1", "XC2"], 32_000_000), (["P0.00", "P0.01"], 32_768)] {
        let ends = pads.map(|pad| mcu.pad(pad).unwrap());
        crystal_place(&mut mcu.sim, ends, mcu.rails.gnd, Frequency::from_hz(hz));
    }
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu
}

/// An STM32U5A5 running `elf`, with a crystal of 16 MHz.
pub fn stm32u5a5(elf: &[u8]) -> Stm32u5a5 {
    let config = stm32u5a5::Config::new(stm32u5a5::device()).skip_start_up();
    let mut mcu = Stm32u5a5::new(config).unwrap();
    let ends = ["PH0", "PH1"].map(|pad| mcu.pad(pad).unwrap());
    crystal_place(&mut mcu.sim, ends, mcu.rails.gnd, Frequency::from_mhz(16));
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu
}

/// Places a crystal between two nets, with a capacitor from each to `ground`.
pub fn crystal_place(sim: &mut Sim, [input, output]: [NetId; 2], ground: NetId, hz: Frequency) {
    let mut board = sim.component_build("Y1", None);
    let pins = Pins { input, output, ground };
    crystal_add(&mut board, pins, Crystal::new(hz), Capacitance::from_pf(12));
}
