//! ANACTRL, the analog control: UM11126 rev 2.8 chapter 11.
//!
//! It has the enables of the outputs of the FRO and of the main crystal
//! oscillator. What they come to is in [`crate::clocks`]. AUX_BIAS has that of
//! the 1 V reference, which the ADC needs. With USBCLKADJ the USB adjusts the
//! FRO to the clock of its host, in DAC_TRIM.
//!
//! Not modelled, and faults: a DAC_TRIM of the program's own, the frequency
//! measurement, the brown-out detectors, the ring oscillators and the USB's
//! PHY.
// TODO: by table 276 the trim and the enables of the FRO come from the eFUSE
// until FRO192M_TRIM_SRC of ANALOG_CTRL_CFG is set. Measure whether
// ENA_96MHZCLK and USBCLKADJ do anything before that. Here they do.

use microsim_core::peripheral::{BusCx, Reset, Signal};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::clocks::{FRO192M_CTRL_RESET, XO32M_CTRL_RESET};

const FRO192M_CTRL: u32 = 0x10;
const FRO192M_STATUS: u32 = 0x14;
const XO32M_CTRL: u32 = 0x20;
const XO32M_STATUS: u32 = 0x24;
const AUX_BIAS: u32 = 0xB4;

/// What the USB tells it: the host has sent the start of a second frame.
pub(crate) const FRAME: u32 = 1;

/// FRO192M_STATUS (table 280). ATB_VCTRL reads as 1, by table 275 and the SVD.
const CLK_VALID: u32 = 1;
const ATB_VCTRL: u32 = 2;

/// XO32M_STATUS (table 283).
const XO_READY: u32 = 1;

/// AUX_BIAS (table 287), of which the rest is reserved.
pub(crate) const VREF1VENABLE: u32 = 1 << 1;
pub(crate) const AUX_BIAS_RESET: u32 = 0x0007_03A0;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "FRO192M_CTRL", offset: FRO192M_CTRL, reset: Some(FRO192M_CTRL_RESET) },
    Modelled { name: "FRO192M_STATUS", offset: FRO192M_STATUS, reset: Some(3) },
    Modelled { name: "XO32M_CTRL", offset: XO32M_CTRL, reset: Some(XO32M_CTRL_RESET) },
    Modelled { name: "XO32M_STATUS", offset: XO32M_STATUS, reset: Some(0) },
    Modelled { name: "AUX_BIAS", offset: AUX_BIAS, reset: Some(AUX_BIAS_RESET) },
];

/// The registers of ANACTRL, which the [`Tree`](crate::clocks::Tree) keeps.
pub(crate) struct Anactrl;

impl Block for Anactrl {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let clocks = &cx.shared::<Shared>().clocks;
        match offset {
            FRO192M_CTRL => Ok(clocks.fro192m_ctrl()),
            FRO192M_STATUS => Ok(ATB_VCTRL | if clocks.fro_runs() { CLK_VALID } else { 0 }),
            XO32M_CTRL => Ok(clocks.xo32m_ctrl()),
            XO32M_STATUS => {
                let ready = clocks.main_crystal.is_some_and(|xo| cx.time() >= xo.ready_at);
                Ok(if ready { XO_READY } else { 0 })
            }
            AUX_BIAS => Ok(cx.shared::<Shared>().aux_bias),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let clocks = cx.shared::<Shared>().clocks;
        match offset {
            FRO192M_CTRL => clocks.with_fro192m_ctrl(value).map_err(Refused::Unmodelled)?.set(cx),
            XO32M_CTRL => clocks.with_xo32m_ctrl(value).map_err(Refused::Unmodelled)?.set(cx),
            AUX_BIAS if (value ^ AUX_BIAS_RESET) & !VREF1VENABLE != 0 => {
                Err(Refused::Unmodelled("a change of the reserved bits of AUX_BIAS"))
            }
            AUX_BIAS => {
                cx.shared_mut::<Shared>().aux_bias = value;
                Ok(())
            }
            FRO192M_STATUS | XO32M_STATUS => {
                Err(Refused::Unmodelled("a write of a register that only reads"))
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn signal(&mut self, _: Signal, cx: &mut BusCx) -> Result<(), Refused> {
        match cx.shared::<Shared>().clocks.adjusted() {
            Some(clocks) => clocks.set(cx),
            None => Ok(()),
        }
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) {}

    /// The manual does not say what that does to the FRO, which the system may
    /// run from.
    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        Err("a reset of the analog control alone")
    }
}
