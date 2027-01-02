//! What the tests of the peripherals have in common.

use microsim_core::Fault;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{DriverId, Electrical, Level};
use microsim_esp::esp32c3::{Config, Standalone, device};
use microsim_loader::{EM_RISCV, Segment, elf_parse};

/// SRAM 1 on the instruction bus, where the programs of the tests are.
pub const IRAM: u32 = 0x4038_0000;
/// SRAM 1 on the data bus.
pub const DRAM: u32 = 0x3FC8_0000;

/// Assemble a program for [`IRAM`].
macro_rules! iram {
    ($text:literal) => {
        microsim_asm::riscv_asm!(march = "rv32imc_zicsr_zifencei", base = "0x40380000", $text)
    };
}
pub(crate) use iram;

/// An ESP32-C3FH4 that starts in the SRAM.
pub fn config() -> Config {
    Config::new(device()).part("ESP32-C3FH4").entry(IRAM)
}

/// The chip with `program` in its SRAM.
pub fn chip(program: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(config()).unwrap();
    mcu.load(&elf_parse(program, EM_RISCV).unwrap()).unwrap();
    mcu
}

/// A chip of `config` whose firmware is a jump to itself, so that a test uses
/// the registers through the debug port, at the cycle it wants.
pub fn idle_of(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    // j .
    mcu.load(&[Segment { addr: IRAM, data: vec![0x6F, 0, 0, 0] }]).unwrap();
    mcu.run(4).unwrap();
    mcu
}

pub fn idle() -> Standalone {
    idle_of(config())
}

/// Registers, as a debugger reads and writes them.
pub trait Bus {
    fn try_get(&mut self, addr: u32) -> Result<u32, Fault>;
    fn try_set(&mut self, addr: u32, value: u32) -> Result<(), Fault>;

    #[track_caller]
    fn get(&mut self, addr: u32) -> u32 {
        self.try_get(addr).unwrap()
    }

    #[track_caller]
    fn set(&mut self, addr: u32, value: u32) {
        self.try_set(addr, value).unwrap();
    }
}

impl Bus for Standalone {
    fn try_get(&mut self, addr: u32) -> Result<u32, Fault> {
        self.read(addr, Size::Word)
    }

    fn try_set(&mut self, addr: u32, value: u32) -> Result<(), Fault> {
        self.write(addr, Size::Word, value)
    }
}

/// The level of `pad`.
pub fn level(mcu: &Standalone, pad: &str) -> Level {
    mcu.nets().level(mcu.pad(pad).unwrap())
}

/// A driver of the test bench on `pad`.
pub fn bench(mcu: &mut Standalone, pad: &str) -> DriverId {
    let (net, rails) = (mcu.pad(pad).unwrap(), mcu.rails);
    let mut bench = mcu.sim.component_build(format!("BENCH {pad}"), None).on(rails);
    bench.driver_add(net, Electrical::PLACEHOLDER)
}

/// Assert that `fault` is one of a peripheral, and that it says `what`.
#[track_caller]
pub fn assert_refuses<T: std::fmt::Debug>(result: Result<T, Fault>, what: &str) {
    let text = result.expect_err("the access is a fault").to_string();
    assert!(text.contains(what), "{text}");
}

/// Let `time` go by.
pub fn wait(mcu: &mut Standalone, time: Time) {
    let end = mcu.sim.now() + time;
    mcu.advance_to(end).unwrap();
}

pub const ANA_I2C: u32 = 0x6000_E000;

/// Write `data` to a register of the block `block` on the internal I2C bus.
pub fn ana_write(mcu: &mut Standalone, block: u32, register: u32, data: u32) {
    mcu.set(ANA_I2C, 1 << 24 | data << 16 | register << 8 | block);
    // I2C_RTC_BUSY.
    wait(mcu, Time::from_us(2));
}

/// Set the PLL up for `mhz`, as ESP-IDF's `clk_ll_bbpll_set_config` does.
pub fn pll_set(mcu: &mut Standalone, mhz: u32) {
    let (mode, divider) = if mhz == 480 { (0x6B, 8) } else { (0x69, 4) };
    for (register, data) in
        [(4, mode), (2, 0x50), (3, divider), (5, 0), (6, 0x93), (9, 2), (6, 0xA3), (6, 0x63)]
    {
        ana_write(mcu, 0x66, register, data);
    }
}
