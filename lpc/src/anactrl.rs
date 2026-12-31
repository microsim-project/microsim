//! ANACTRL, the analog control: UM11126 rev 2.8 chapter 11.
//!
//! It has the enables of the outputs of the FRO and of the main crystal
//! oscillator. What they come to is in [`crate::clocks`].
//!
//! Not modelled, and faults: trimming the FRO, the frequency measurement, the
//! brown-out detectors, the ring oscillators and the USB's PHY.
// TODO: by table 276 the trim and the enables of the FRO come from the eFUSE
// until FRO192M_TRIM_SRC of ANALOG_CTRL_CFG is set. Measure whether
// ENA_96MHZCLK does anything before that. Here it does.

use microsim_core::peripheral::{BusCx, Reset};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::clocks::{FRO192M_CTRL_RESET, XO32M_CTRL_RESET};

const FRO192M_CTRL: u32 = 0x10;
const FRO192M_STATUS: u32 = 0x14;
const XO32M_CTRL: u32 = 0x20;
const XO32M_STATUS: u32 = 0x24;

/// FRO192M_STATUS (table 280). ATB_VCTRL reads as 1, by table 275 and the SVD.
const CLK_VALID: u32 = 1;
const ATB_VCTRL: u32 = 2;

/// XO32M_STATUS (table 283).
const XO_READY: u32 = 1;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "FRO192M_CTRL", offset: FRO192M_CTRL, reset: Some(FRO192M_CTRL_RESET) },
    Modelled { name: "FRO192M_STATUS", offset: FRO192M_STATUS, reset: Some(3) },
    Modelled { name: "XO32M_CTRL", offset: XO32M_CTRL, reset: Some(XO32M_CTRL_RESET) },
    Modelled { name: "XO32M_STATUS", offset: XO32M_STATUS, reset: Some(0) },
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
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let clocks = cx.shared::<Shared>().clocks;
        match offset {
            FRO192M_CTRL => clocks.with_fro192m_ctrl(value).map_err(Refused::Unmodelled)?.set(cx),
            XO32M_CTRL => clocks.with_xo32m_ctrl(value).map_err(Refused::Unmodelled)?.set(cx),
            FRO192M_STATUS | XO32M_STATUS => {
                Err(Refused::Unmodelled("a write of a register that only reads"))
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) {}

    /// The manual does not say what that does to the FRO, which the system may
    /// run from.
    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        Err("a reset of the analog control alone")
    }
}
