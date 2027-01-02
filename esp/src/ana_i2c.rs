//! The master of the I2C bus inside the chip, over which the firmware sets up
//! the PLL, the voltage regulators and the analog part of the ADC.
//!
//! The technical reference manual does not have it. The registers and what is
//! behind them are from ESP-IDF v5.5.2: `soc/regi2c_defs.h` and the headers of
//! the blocks for the ESP32-C3, and `esp_rom_regi2c_esp32s2.c` for how a
//! transfer goes, which has the same registers. The names of the fields are
//! from esp-hal's `soc/esp32c3/regi2c.rs` too.
//!
//! A transfer takes [`TRANSFER`], in which `I2C_RTC_BUSY` is set. A register
//! has its new value at once here, and a read its data.
// TODO: measure on hardware how long a transfer takes at other clocks, and the
// values of the registers after a reset. They read 0 here until the firmware
// writes them.
//!
//! The PLL runs at 480 MHz or 320 MHz with the settings that ESP-IDF's
//! `clk_ll_bbpll_set_config` has for a crystal of 40 MHz. With any other it has
//! no frequency here, and selecting it as the CPU's clock is a fault. The
//! voltages of the regulators and the codes of the ADC do nothing.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - a block or a register that the headers do not name
//! - a read from a block that ANA_CONFIG has off. On an ESP32-C3 of revision
//!   0.4 it gives FF, as does one while other blocks are on too. A write
//!   arrives.
//! - a transfer during another
//! - a change of the PLL's frequency while the CPU runs from it

use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;

use crate::Shared;
use crate::block::{Model, Refused, is_chip_reset};
use crate::clocks::Source;

const I2C0_CTRL: u32 = 0x00;
const ANA_CONF0: u32 = 0x40;
const ANA_CONFIG: u32 = 0x44;
const ANA_CONFIG2: u32 = 0x48;

/// The fields of I2C0_CTRL: `I2C_RTC_WR_CNTL` and, above it, `I2C_RTC_BUSY`.
const WR_CNTL: u32 = 1 << 24;
const BUSY: u32 = 1 << 25;

/// How long a transfer takes: a read on an ESP32-C3 of revision 0.4, whose CPU
/// ran at 160 MHz, to within 12 of its cycles.
const TRANSFER: Time = Time::from_ns(1_500);

/// The fields of ANA_CONF0: `I2C_MST_BBPLL_STOP_FORCE_LOW` starts the PLL's
/// calibration, and `I2C_MST_BBPLL_CAL_DONE` says that it is done.
const STOP_FORCE_LOW: u32 = 1 << 3;
const CAL_DONE: u32 = 1 << 24;

/// The bits of ANA_CONFIG that turn a block off.
const BBPLL_OFF: u32 = 1 << 17;
const SAR_OFF: u32 = 1 << 18;

/// The blocks.
const ULP: u8 = 0x61;
const BBPLL: u8 = 0x66;
const SAR: u8 = 0x69;
const BIAS: u8 = 0x6A;
const DIG_REG: u8 = 0x6D;

/// A block: its registers that have a name, by number.
struct Block {
    id: u8,
    registers: &'static [u8],
    /// The bit of ANA_CONFIG that turns it off.
    off: u32,
}

const BLOCKS: [Block; 5] = [
    Block { id: ULP, registers: &[0, 3, 4, 5, 6], off: 0 },
    Block { id: BBPLL, registers: &[0, 1, 2, 3, 4, 5, 6, 8, 9, 10], off: BBPLL_OFF },
    Block { id: SAR, registers: &[0, 1, 2, 3, 4, 5, 6, 7], off: SAR_OFF },
    Block { id: BIAS, registers: &[1], off: 0 },
    Block { id: DIG_REG, registers: &[4, 5, 6, 7, 9, 13, 14], off: 0 },
];

/// `I2C_ULP_IR_RESETB`: clearing and setting it starts the calibration of the
/// o-code, whose two flags in register 3 then say that it is done.
const IR_RESETB: u8 = 1;
const O_DONE_FLAGS: u8 = 1 << 3 | 1;

#[derive(Clone)]
pub(crate) struct AnaI2c {
    /// I2C0_CTRL as it reads.
    ctrl: u32,
    /// When the last transfer ends.
    end: Time,
    ana_conf0: u32,
    ana_config: u32,
    ana_config2: u32,
    /// The registers of [`BLOCKS`].
    registers: [[u8; 16]; BLOCKS.len()],
}

impl AnaI2c {
    pub fn new() -> AnaI2c {
        AnaI2c {
            ctrl: 0,
            end: Time::ZERO,
            ana_conf0: 0,
            ana_config: 0,
            ana_config2: 0,
            registers: [[0; 16]; BLOCKS.len()],
        }
    }

    /// The frequency that the PLL is set up for.
    fn pll_hz(&self) -> Option<u64> {
        let pll = &self.registers[1];
        // Registers 2, 5 and 9: OC_DCHGP 5 and OC_REF_DIV 0, OC_DR1 and OC_DR3
        // 0, and OC_VCO_DBIAS 2.
        if (pll[2], pll[5] & 0x77, pll[9] & 3) != (0x50, 0, 2) {
            return None;
        }
        // Register 6: OC_DCUR 3, with OC_DLREF_SEL 1 and OC_DHREF_SEL 2. Before
        // those, ESP-IDF and esp-hal write 2 and 1, and then 2 and 2. esp-hal
        // 1.2.2 does so with the CPU running from the PLL.
        if !matches!(pll[6], 0x63 | 0x93 | 0xA3) {
            return None;
        }
        // Register 4, whose MODE_HF is set for both, and OC_DIV.
        match (pll[4], pll[3]) {
            (0x6B, 8) => Some(480_000_000),
            (0x69, 4) => Some(320_000_000),
            _ => None,
        }
    }

    /// Tell the clock tree of the PLL.
    fn pll_publish(&self, bus: &mut BusCx) {
        bus.shared_mut::<Shared>().clocks.pll_hz = self.pll_hz();
    }

    fn transfer(&mut self, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        if bus.time() < self.end {
            let what = "a transfer on the internal I2C bus during another (I2C_RTC_BUSY)";
            return Err(Refused::Undefined(what));
        }
        let [id, register, data, _] = value.to_le_bytes();
        let index = BLOCKS.iter().position(|block| block.id == id);
        let index = index.ok_or(Refused::Unmodelled("a block on the internal I2C bus"))?;
        let block = &BLOCKS[index];
        if !block.registers.contains(&register) {
            return Err(Refused::Unmodelled("a register on the internal I2C bus"));
        }
        let held = self.registers[index][usize::from(register)];
        if value & WR_CNTL == 0 {
            if self.ana_config & block.off != 0 {
                let what = "a read on the internal I2C bus from a block that ANA_CONFIG has off";
                return Err(Refused::Undefined(what));
            }
            self.end = bus.time() + TRANSFER;
            self.ctrl = value & 0xFFFF | u32::from(held) << 16;
            return Ok(());
        }
        let pll_hz = self.pll_hz();
        self.registers[index][usize::from(register)] = data;
        if self.pll_hz() != pll_hz && bus.shared::<Shared>().clocks.source == Source::Pll {
            self.registers[index][usize::from(register)] = held;
            let what = "a change of the PLL's frequency while the CPU runs from it";
            return Err(Refused::Undefined(what));
        }
        self.end = bus.time() + TRANSFER;
        if (id, register) == (ULP, 0) {
            let done = if data & IR_RESETB != 0 { O_DONE_FLAGS } else { 0 };
            self.registers[index][3] = done;
        }
        self.ctrl = value & 0xFF_FFFF;
        if id == BBPLL {
            self.pll_publish(bus);
        }
        Ok(())
    }
}

impl Model for AnaI2c {
    fn read(&mut self, offset: u32, bus: &mut BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            I2C0_CTRL => self.ctrl | if bus.time() < self.end { BUSY } else { 0 },
            ANA_CONF0 => {
                let is_done = self.ana_conf0 & STOP_FORCE_LOW != 0 && self.pll_hz().is_some();
                self.ana_conf0 | if is_done { CAL_DONE } else { 0 }
            }
            ANA_CONFIG => self.ana_config,
            ANA_CONFIG2 => self.ana_config2,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        match offset {
            I2C0_CTRL => self.transfer(value, bus)?,
            ANA_CONF0 => self.ana_conf0 = value & !CAL_DONE,
            ANA_CONFIG => self.ana_config = value,
            ANA_CONFIG2 => self.ana_config2 = value,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// A reset other than that of the chip resets "the whole digital system"
    /// (section 6.1.3), and leaves the analog registers.
    // TODO: measure on hardware which resets they keep their values through.
    fn reset(&mut self, initial: &Self, cause: Reset, bus: &mut BusCx) {
        let registers = self.registers;
        self.clone_from(initial);
        if !is_chip_reset(cause) {
            self.registers = registers;
        }
        self.pll_publish(bus);
    }
}
