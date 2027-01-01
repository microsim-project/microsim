//! The supply of the OTG_HS, on the chips that have it: RM0456 rev 7 sections
//! 10.4.6 and 10.7.12.
//!
//! Its PHY is on VDDUSB behind USV, and on a supply of its own, which USBPWREN
//! of PWR_VOSR switches on and VDD11USBDIS switches off. USBBOOSTEN is for a
//! booster, on the clock of the other one, which has to be ready, as
//! USBBOOSTRDY says.
// TODO: measure on hardware how long the booster takes to start, and whether
// the PHY has to wait after USBPWREN. No document has either. The model takes
// the time of the other booster, and none.
//!
//! The pads PA11 and PA12 belong to the PHY. As GPIOs they need USV, USBPWREN
//! and VDD11USBDIS set before they leave analog mode. Without these it is a
//! finding. In Stop 2, Stop 3 and Standby mode they are low, unless
//! FORCE_USBPWR of PWR_CR1 is set.

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId, Electrical};

use super::{FORCE_USBPWR, LPMS, Pwr, STOP_2, USBPWREN, VDD11USBDIS};
use crate::{Context, Shared};

/// What PWR says of the supply of the OTG_HS.
#[derive(Clone, Copy, Debug, Default)]
pub struct UsbSupply {
    /// PWR_SVMCR's USV.
    pub(super) usv: bool,
    /// USBPWREN and VDD11USBDIS of PWR_VOSR.
    pub(super) bits: u32,
}

/// The pads of the PHY.
pub(super) fn pads_add(cx: &mut Context) -> [DriverId; 2] {
    ["PA11", "PA12"].map(|pad| {
        let net = cx.pin(pad);
        cx.sim.driver_add(net, Electrical::PLACEHOLDER)
    })
}

/// What the PHY of the OTG_HS lacks of its supply, but for VDDUSB and USV.
pub fn phy_check(cx: &BusCx) -> Result<(), &'static str> {
    let u5 = &cx.shared::<Shared>().u5;
    let bits = u5.usb_supply.bits;
    if bits & USBPWREN == 0 {
        Err("the OTG_HS without its supply (USBPWREN in PWR_VOSR clear)")
    } else if bits & VDD11USBDIS != 0 {
        Err("the OTG_HS with VDD11USB disabled (VDD11USBDIS in PWR_VOSR set)")
    } else if !u5.booster.is_usb_ready(cx.time()) {
        Err("the OTG_HS without its booster ready (USBBOOSTEN and USBBOOSTRDY in PWR_VOSR)")
    } else {
        Ok(())
    }
}

/// Report a mode other than analog of PA11 or PA12 without what they need as
/// GPIOs.
pub fn pads_check(cx: &mut BusCx) {
    let UsbSupply { usv, bits } = cx.shared::<Shared>().u5.usb_supply;
    if !usv || bits != USBPWREN | VDD11USBDIS {
        let by = "PA11 or PA12 as a GPIO without USV in PWR_SVMCR, and USBPWREN and VDD11USBDIS in \
                  PWR_VOSR (RM0456 rev 7 section 10.7.12)";
        cx.report(Finding::undefined_register(cx.time(), by));
    }
}

impl Pwr {
    /// Pull PA11 and PA12 low in a mode without the supply of the PHY, or let
    /// go of them.
    pub(super) fn usb_pads_follow(&self, sleeps: bool, cx: &mut BusCx) {
        let is_low = sleeps && self.cr1 & LPMS >= STOP_2 && self.cr1 & FORCE_USBPWR == 0;
        for driver in self.usb_pads.into_iter().flatten() {
            cx.drive(driver, if is_low { Drive::Low } else { Drive::HighZ });
        }
    }
}

#[cfg(test)]
mod tests;
