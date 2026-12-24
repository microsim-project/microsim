//! What RCC has to do with the CTC of the PY32F07x, on a chip with one:
//! PY32F07X Reference Manual V0.2 chapter 9.
//!
//! The clocks of the PLL, the LSE and the HSE are on nets of their own while
//! they run, for the CTC to count and to compare with, and for the USB device
//! and the CAN controller to run on. The CTC's TRIMVALUE is on [`TRIM`], and
//! each step of it from 64 changes the HSI by a thousandth, on top of
//! HSI_TRIM: "about 48KHz" of the PLL's 48 MHz (section 9.4.1).
//!
//! The CTC brings the HSI to its nominal frequency, so its trim leaves that as
//! it is. What checks firmware against a clock's limits goes by the nominal.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_stm32::mco::{LSE, Output, Source, Traits};
use microsim_stm32::{Context, Description, Shared};

use super::{HSERDYF, LSE_HZ, LSERDYF, PLL, Rcc, Tree};

/// The signals of the CTC's TRIMVALUE, by bit.
pub(crate) const TRIM: [&str; 7] =
    ["CTC_TRIM0", "CTC_TRIM1", "CTC_TRIM2", "CTC_TRIM3", "CTC_TRIM4", "CTC_TRIM5", "CTC_TRIM6"];

/// The TRIMVALUE that leaves the HSI as HSI_TRIM has it.
pub(crate) const MIDDLE: u32 = 64;

/// The signals of the PLL's clock, the LSE and the HSE.
pub(crate) const PLL_CLOCK: &str = "RCC_PLLCLK";
pub(crate) const LSE_CLOCK: &str = LSE;
pub(crate) const HSE_CLOCK: &str = "RCC_HSE";

/// Edges alone count, so a half of a period cut short does not matter.
const TRAITS: Traits = Traits { idle: Drive::Unknown, at_once: true };

/// RCC's numbers for its waits: those of the outputs, and the first of the
/// seven of the trim. Its others are 0 to 5.
const OUTPUT_WAITS: [u64; 3] = [6, 7, 15];
const TRIM_WAITS: u64 = 8;

pub(super) struct Calibration {
    /// The nets of the PLL's clock, of the LSE and of the HSE.
    outputs: [Output; 3],
    trim_nets: [NetId; 7],
    /// The CTC's TRIMVALUE.
    trim: u32,
}

impl Calibration {
    /// What RCC needs for the CTC of `chip`, if it has one with a model.
    pub(super) fn new(chip: &Description, cx: &mut Context) -> Option<Calibration> {
        chip.peripheral("CTC").filter(|ctc| ctc.kind == "ctc_f07x")?;
        let [pll, lse, hse] = OUTPUT_WAITS;
        Some(Calibration {
            outputs: [
                Output::new(PLL_CLOCK, pll, TRAITS, cx),
                Output::new(LSE_CLOCK, lse, TRAITS, cx),
                Output::new(HSE_CLOCK, hse, TRAITS, cx),
            ],
            trim_nets: TRIM.map(|signal| cx.signal(signal)),
            trim: MIDDLE,
        })
    }

    /// The thousandths by which TRIMVALUE changes the HSI.
    pub(super) fn change(&self) -> i64 {
        i64::from(self.trim) - i64::from(MIDDLE)
    }

    /// Go back to what a reset leaves. The CTC drives its trim anew.
    pub(super) fn reset(&mut self, cx: &mut BusCx) {
        self.trim = MIDDLE;
        self.outputs.iter_mut().for_each(|output| output.reset(cx));
    }
}

impl Rcc {
    /// Follow the CTC's trim, and have its clocks on their nets, as RCC is
    /// polled.
    pub(super) fn follow_calibration(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(calibration) = &mut self.calibration else { return Ok(()) };
        let is_high = |net: &NetId| cx.nets.level(*net) == Level::High;
        let bits = calibration.trim_nets.iter().map(is_high);
        let trim = bits.enumerate().fold(0, |trim, (bit, high)| trim | u32::from(high) << bit);
        let before = std::mem::replace(&mut calibration.trim, trim);
        if trim != before {
            self.switch(self.tree, cx)?;
            if self.hsi_clocks_sysclk() {
                self.sysclk_changes += 1;
            }
        }
        let shared = cx.shared::<Shared>();
        let pll = match self.pll_ready_at() {
            Some(ready) => {
                let rate = self.sysclk(Tree { sws: PLL, ..self.tree })?;
                Some(Source::from_ready(rate, ready))
            }
            None => None,
        };
        let lse = self.ready_at(LSERDYF, shared);
        let lse = lse.map(|ready| Source::from_ready((LSE_HZ.into(), 1), ready));
        let hse = self.ready_at(HSERDYF, shared);
        let hse = hse.map(|ready| Source::from_ready((self.hse_hz().into(), 1), ready));
        let (Some(calibration), Some(waker)) = (&mut self.calibration, &self.waker) else {
            return Ok(());
        };
        for (output, source) in calibration.outputs.iter_mut().zip([pll, lse, hse]) {
            output.follow(source, Some(waker), cx);
        }
        for (id, &net) in (TRIM_WAITS..).zip(&calibration.trim_nets) {
            cx.wait(WaitRequest::Cancel(id, WaitFor::Net(net)));
            cx.wait(WaitRequest::Wait(id, WaitFor::Net(net), waker.clone()));
        }
        Ok(())
    }
}
