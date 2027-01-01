//! The controller of the SAR ADCs. TRM 1.4 section 34.2.
//!
//! No voltage is measured yet. What has a model is the ADC as a source of noise
//! for the random number generator (section 24.3): a scan whose pattern table
//! names no pin runs, and has no effect that the firmware can see, as its data
//! only goes to the GDMA, which has no model. ESP-IDF's boot loader runs one on
//! a channel inside the chip while it draws random numbers.
//!
//! The registers of the set-up keep what is written.
//!
//! The manual has the first entry of the pattern table in the lowest bits of
//! its register (figure 34.2-3). ESP-IDF v5.5.2's
//! `adc_ll_digi_set_pattern_table` puts it in the highest, and its drivers
//! measure the pins that they are asked to, so that is the order here.
// TODO: measure on hardware which is right.
//!
//! ESP-IDF v6.1's `bootloader_random_disable` turns the clock of the registers
//! off and then writes to them. Such a write does nothing here, and a read
//! gives 0.
// TODO: measure on hardware what such an access does.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - a scan of a pin, and one-time sampling
//! - the data, the state of the ADCs and the interrupts
//! - the temperature sensor powered up. TSENS_OUT reads 0 while it is not

use microsim_core::peripheral::BusCx;

use crate::block::{Model, Refused};
use crate::registers::Registers;

const CTRL: u32 = 0x00;
const CTRL2: u32 = 0x04;
const FILTER_CTRL1: u32 = 0x08;
const FSM_WAIT: u32 = 0x0C;
const SAR_PATT_TAB1: u32 = 0x18;
const SAR_PATT_TAB2: u32 = 0x1C;
const ARB_CTRL: u32 = 0x24;
const FILTER_CTRL0: u32 = 0x28;
const DMA_CONF: u32 = 0x50;
const CLKM_CONF: u32 = 0x54;
const APB_TSENS_CTRL: u32 = 0x58;
const TSENS_CTRL2: u32 = 0x5C;
const CALI: u32 = 0x60;
const CTRL_DATE: u32 = 0x3FC;

/// The fields of APB_SARADC_CTRL_REG (register 34.1).
const START_FORCE: u32 = 1;
const START: u32 = 1 << 1;
const SAR_PATT_LEN: u32 = 15;

/// `APB_SARADC_TIMER_EN` of APB_SARADC_CTRL2_REG (register 34.2).
const TIMER_EN: u32 = 1 << 24;

/// `APB_SARADC_TSENS_PU` of APB_SARADC_APB_TSENS_CTRL_REG (register 34.20).
const TSENS_PU: u32 = 1 << 22;

/// How many pins each ADC has (table 34.2-1). They are its first channels.
const CHANNELS: [u32; 2] = [5, 1];

#[derive(Clone)]
pub(crate) struct SarAdc(Registers);

impl SarAdc {
    pub fn new(registers: Registers) -> SarAdc {
        SarAdc(registers)
    }

    /// The entry of the pattern table at `index`.
    fn entry(&self, index: u32) -> u32 {
        let register = [SAR_PATT_TAB1, SAR_PATT_TAB2][index as usize / 4];
        self.0.of(register) >> (6 * (3 - index % 4)) & 0x3F
    }

    /// Whether a scan runs that measures a pin.
    fn scans_pin(&self) -> bool {
        let entries = (self.0.of(CTRL) >> SAR_PATT_LEN & 7) + 1;
        let mut used = (0..entries).map(|index| self.entry(index));
        // The channel is above the attenuation, and the ADC above that (figure
        // 34.2-5).
        self.0.of(CTRL2) & TIMER_EN != 0
            && used.any(|entry| (entry >> 2 & 7) < CHANNELS[(entry >> 5) as usize])
    }
}

impl Model for SarAdc {
    const IS_SILENT_WITHOUT_CLOCK: bool = true;

    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            CTRL | CTRL2 | FILTER_CTRL1 | FSM_WAIT | SAR_PATT_TAB1 | SAR_PATT_TAB2 | ARB_CTRL
            | FILTER_CTRL0 | DMA_CONF | CLKM_CONF | APB_TSENS_CTRL | TSENS_CTRL2 | CALI
            | CTRL_DATE => self.0.get(offset),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        let bits = match offset {
            CTRL if value & (START_FORCE | START) != 0 => {
                return Err(Refused::Unmodelled("the SAR ADC started by software"));
            }
            APB_TSENS_CTRL if value & TSENS_PU != 0 => {
                return Err(Refused::Unmodelled("the temperature sensor"));
            }
            CTRL => 0xD8FF_FFC0,
            CTRL2 => 0x01FF_FFFF,
            FILTER_CTRL1 => 0xFC00_0000,
            FSM_WAIT | SAR_PATT_TAB1 | SAR_PATT_TAB2 => 0x00FF_FFFF,
            ARB_CTRL => 0x1FFC,
            FILTER_CTRL0 => 0x83FC_0000,
            DMA_CONF => 0xC000_FFFF,
            CLKM_CONF => 0x007F_FFFF,
            APB_TSENS_CTRL => 0x003F_E000,
            TSENS_CTRL2 => 0xFFFF,
            CALI => 0x0001_FFFF,
            _ => return Err(Refused::NoModel),
        };
        self.0.set(offset, value & bits)?;
        if self.scans_pin() {
            return Err(Refused::Unmodelled("a scan of pins by the SAR ADC"));
        }
        Ok(())
    }
}
