//! The HSE of the STM32U5, from a crystal or from a clock on OSC_IN: RM0456
//! rev 7 sections 11.4.1 and 11.8.1, and DS14216 rev 5 tables 78 and 80.
//!
//! RCC_CR's HSEBYP selects the clock on OSC_IN, and OSC_OUT stays a GPIO pin
//! (section 13.3.13). HSEEXT has the clock pass the pin's Schmitt trigger, the
//! digital mode, which only changes the frequencies that are allowed.

use std::ops::RangeInclusive;
use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::{Rate, Time};

use super::{HSEBYP, HSEEXT, HSEON};
use crate::Shared;
use crate::bypass::{self, Bypass};
use crate::crystal::{self, Accepts};
use crate::oscillator::{Oscillator, Requester};

/// DS14216 rev 5 table 80: fOSC_IN is 4 to 50 MHz, and tsu(HSE) 2 ms, typical.
const CRYSTAL: Accepts = Accepts {
    hz: 4_000_000..=50_000_000,
    refused: "a crystal outside the HSE's 4 to 50 MHz (RCC_CR HSEON)",
    ..crystal::HSE
};

/// fHSE_ext in the analog mode and in the digital mode, which has no minimum:
/// DS14216 rev 5 table 78.
const ANALOG_HZ: RangeInclusive<u64> = 4_000_000..=50_000_000;
const DIGITAL_HZ: RangeInclusive<u64> = 1..=55_000_000;

/// The most that the HSE runs at in voltage range 4: DS14216 rev 5 table 78 and
/// RM0456 rev 7 table 115.
pub const RANGE_4_HZ: u64 = 25_000_000;

/// RCC's wait for a change of the clock on OSC_IN.
const WAIT: u64 = 2;

/// The HSE, with what it runs from.
#[derive(Default)]
pub struct Hse {
    /// The oscillator, from when HSEON is first set after a reset.
    oscillator: Option<Oscillator>,
    /// The clock on OSC_IN that it runs from, if it is bypassed.
    bypass: Option<Bypass>,
}

impl Hse {
    /// The HSE, off, with what the board has on its pins, for a value `cr` of
    /// RCC_CR that switches it on.
    pub fn find(cr: u32, cx: &mut BusCx) -> Result<Hse, PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared::<Shared>();
        if cr & HSEBYP == 0 {
            let (hse, findings) = CRYSTAL.find(shared.hse_pins.as_ref(), cx.nets, now)?;
            findings.into_iter().for_each(|finding| cx.report(finding));
            return Ok(Hse { oscillator: Some(hse), bypass: None });
        }
        let hz = if cr & HSEEXT == 0 { &ANALOG_HZ } else { &DIGITAL_HZ };
        let pin = shared.hse_input.as_ref();
        let (clock, hse, finding) = bypass::find(pin, &shared.inputs, cx.nets, (hz, 1), now)?;
        finding.into_iter().for_each(|finding| cx.report(finding));
        Ok(Hse { oscillator: Some(hse), bypass: Some(clock) })
    }

    pub fn oscillator(&self) -> Option<&Oscillator> {
        self.oscillator.as_ref()
    }

    pub fn rate(&self) -> Option<Rate> {
        self.oscillator.as_ref().map(|hse| Rate::from(hse.hz()))
    }

    /// An edge of the clock on OSC_IN, if the HSE runs from one.
    pub fn edges(&self) -> Option<Time> {
        self.bypass?;
        self.oscillator.as_ref()?.ready_at()
    }

    /// Switch the HSE on or off, and give it its pins or give them back.
    pub fn switch(&mut self, on: bool, waker: Option<&Waker>, cx: &mut BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        if let Some(hse) = &mut self.oscillator {
            hse.request(Requester::Rcc, on, now);
        }
        let shared = cx.shared_mut::<Shared>();
        match self.bypass {
            Some(_) => shared.give_hse_input(on),
            None => shared.give_hse_pins(on),
        }
        self.watch(if on { HSEON } else { 0 }, waker, cx);
    }

    /// Have the chip poll RCC when the clock on OSC_IN changes, while RCC_CR's
    /// value `cr` has the HSE run from it.
    pub fn watch(&self, cr: u32, waker: Option<&Waker>, cx: &mut BusCx) {
        if let (true, Some(bypass), Some(waker)) = (cr & HSEON != 0, self.bypass, waker) {
            bypass.watch(WAIT, waker, cx);
        }
    }

    /// Refuse a change of the clock on OSC_IN while RCC_CR's value `cr` has the
    /// HSE run from it.
    pub fn check(&self, cr: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        match self.bypass {
            Some(bypass) if cr & HSEON != 0 => bypass.check(cx.nets),
            _ => Ok(()),
        }
    }
}
