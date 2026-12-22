//! What the peripherals of an STM8 chip share, which a reset puts back.

use std::collections::BTreeSet;

use microsim_core::chip::oscillator::Pins;
use microsim_core::sim::net::{InputId, NetId};

use crate::clk::CpuClock;
use crate::gate::{ClockDomains, Hold};
use crate::hsi::Hsi;
use crate::lsi::{Lsi, Oscillator};

/// What one peripheral sets and others act on.
#[derive(Clone, Debug)]
pub struct Shared {
    /// CFG_GCR.SWD: SWIM is disabled, so that its pin is the port's.
    /// RM0016 rev 14, section 1.3.3.
    pub swim_disabled: bool,
    /// CLK_PCKENR1 and CLK_PCKENR2: the peripheral clock gates, see
    /// [`crate::gate`].
    pub gates: [u8; 2],
    /// What stopping its clock does to the peripheral behind each gate.
    pub holds: [[Hold; 8]; 2],
    /// The clock domains of the LSI, of fMASTER and of the gates, which a
    /// reset leaves as they are.
    pub domains: ClockDomains,
    /// The HSI, see [`crate::hsi`].
    pub hsi: Hsi,
    /// The LSI, see [`crate::lsi`].
    pub lsi: Oscillator,
    /// The AFR bits of OPT2, which the FLASH loads at reset: see
    /// [`crate::remap`].
    pub afr: u8,
    /// HSECNT, OPT5, which the FLASH loads at reset: see [`crate::clk`].
    pub hsecnt: u8,
    /// The nets of OSCIN and OSCOUT, if the package has them.
    pub oscillator: Option<Pins>,
    /// The input that reads OSCIN, if the package has them.
    pub oscin: Option<InputId>,
    /// EXTCLK of OPT4, which the FLASH loads at reset: the HSE runs from a
    /// clock on OSCIN and not from a crystal. See [`crate::clk`].
    pub extclk: bool,
    /// The HSE oscillator is on, and has OSCIN, and OSCOUT unless `extclk` is
    /// set: see [`crate::clk`].
    pub hse_on: bool,
    /// A port drives a pin that the HSE has while it is on as an output, or
    /// pulls it up: see [`crate::gpio`].
    pub oscillator_pins_driven: bool,
    /// fCPU, which CLK_CKDIVR's CPUDIV divides: see [`crate::clk`].
    pub cpu_clock: CpuClock,
    /// The WWDG runs, which only a reset stops: see [`crate::wwdg`].
    pub wwdg_running: bool,
    /// The pins that their ports drive as outputs, pull up or have an
    /// interrupt on: see [`crate::gpio`].
    pub ports_use: BTreeSet<NetId>,
    /// The pin that the ADC samples while it is on: see [`crate::adc`].
    pub adc_sampled: Option<NetId>,
    /// The pins whose digital input the ADC disables: see [`crate::adc`].
    pub adc_inputs: BTreeSet<NetId>,
}

impl Shared {
    /// As after reset, with the HSI `hsi`, the LSI `lsi`, the clock domains
    /// `domains` and OSCIN and OSCOUT on the nets of `oscillator`, with `oscin`
    /// reading the first: SWIM has its pin, every gate is open with its
    /// peripheral idle, the LSI and the HSE are off, no port drives a pin, fCPU
    /// is fMASTER, the WWDG is stopped, the ADC is off, and no AFR bit is set,
    /// HSECNT is 0x00 and EXTCLK clear until the FLASH loads them. RM0016 rev
    /// 14, sections 1.3.3, 9.5, 9.9.1, 9.9.2, 9.9.6 and 15.9.1.
    pub fn new(
        hsi: Hsi,
        lsi: Lsi,
        domains: ClockDomains,
        oscillator: Option<Pins>,
        oscin: Option<InputId>,
    ) -> Shared {
        Shared {
            swim_disabled: false,
            gates: [0xFF; 2],
            holds: [[Hold::Idle; 8]; 2],
            domains,
            hsi,
            lsi: Oscillator::new(lsi),
            afr: 0,
            hsecnt: 0,
            oscillator,
            oscin,
            extclk: false,
            hse_on: false,
            oscillator_pins_driven: false,
            cpu_clock: CpuClock::new(),
            wwdg_running: false,
            ports_use: BTreeSet::new(),
            adc_sampled: None,
            adc_inputs: BTreeSet::new(),
        }
    }
}
