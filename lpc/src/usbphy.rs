//! USBPHY, the PHY of the high-speed USB port: UM11126 rev 2.8 chapter 44.
//!
//! It multiplies the frequency of the main crystal to 480 MHz for
//! [`crate::usb`], which works while the PHY has its power, its clock and
//! nothing powered down that full speed needs. What the PHY's registers come to
//! is in [`crate::clocks`].
//!
//! TX and RX tune the drivers and the receivers, which changes nothing here. So
//! do the enables of what a host needs, in CTRL.
//!
//! By table 859 DEV_PULLDOWN of ANACTRL, which is set after reset, "must be
//! reset to 1'b0 during normal USB data communication in device mode". NXP's
//! SDK and TinyUSB leave it set. Here it changes nothing.
// TODO: measure on hardware whether the pull-downs are on after reset. The
// reset value of ANACTRL in table 832 is the same as that of TX.
//!
//! TXPWDV2I of PWD "does not power-down the circuits unless the corresponding
//! bit in the battery charge control is also set" (table 833), which the manual
//! has no register for. A program can set it to have the device stay at full
//! speed, as `lpc55-hal` does, and that changes nothing here.
//!
//! PLL_LOCK is set as soon as the PLL has its clock and its power, as the
//! documents give no time.
// TODO: measure it on hardware.
//!
//! In suspend the PLL goes on here, where the chip powers it down until there
//! is something on the bus. UTMI_SUSPENDM of CTRL always reads as 0.
// TODO: read it on hardware, also in suspend.
//!
//! Not modelled, and faults: STATUS, the registers of the detection of VBUS,
//! the PHY's interrupts, the wake-up that puts CLKGATE and PWD back, and the
//! bypass and the pre-divider of the PLL.

use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::clocks::RESERVED;

const PWD: u32 = 0x00;
const TX: u32 = 0x10;
const RX: u32 = 0x20;
const CTRL: u32 = 0x30;
const PLL_SIC: u32 = 0xA0;
const ANACTRL: u32 = 0x100;
/// Behind each are one that sets its bits, one that clears and one that toggles
/// them.
const SET: u32 = 0x4;
const CLR: u32 = 0x8;
const TOG: u32 = 0xC;

const PWD_RESET: u32 = 0x001E_1C00;
const TX_RESET: u32 = 0x0A00_0402;
const CTRL_RESET: u32 = SFTRST | CLKGATE;
const PLL_SIC_RESET: u32 = 0x00D1_2000;
const ANACTRL_RESET: u32 = 0x0A00_0402;

/// Table 832.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "PWD", offset: PWD, reset: Some(PWD_RESET) },
    Modelled { name: "PWD_SET", offset: PWD + SET, reset: Some(PWD_RESET) },
    Modelled { name: "PWD_CLR", offset: PWD + CLR, reset: Some(PWD_RESET) },
    Modelled { name: "PWD_TOG", offset: PWD + TOG, reset: Some(PWD_RESET) },
    Modelled { name: "TX", offset: TX, reset: Some(TX_RESET) },
    Modelled { name: "TX_SET", offset: TX + SET, reset: Some(TX_RESET) },
    Modelled { name: "TX_CLR", offset: TX + CLR, reset: Some(TX_RESET) },
    Modelled { name: "TX_TOG", offset: TX + TOG, reset: Some(TX_RESET) },
    Modelled { name: "RX", offset: RX, reset: Some(0) },
    Modelled { name: "RX_SET", offset: RX + SET, reset: Some(0) },
    Modelled { name: "RX_CLR", offset: RX + CLR, reset: Some(0) },
    Modelled { name: "RX_TOG", offset: RX + TOG, reset: Some(0) },
    Modelled { name: "CTRL", offset: CTRL, reset: Some(CTRL_RESET) },
    Modelled { name: "CTRL_SET", offset: CTRL + SET, reset: Some(CTRL_RESET) },
    Modelled { name: "CTRL_CLR", offset: CTRL + CLR, reset: Some(CTRL_RESET) },
    Modelled { name: "CTRL_TOG", offset: CTRL + TOG, reset: Some(CTRL_RESET) },
    Modelled { name: "PLL_SIC", offset: PLL_SIC, reset: Some(PLL_SIC_RESET) },
    Modelled { name: "PLL_SIC_SET", offset: PLL_SIC + SET, reset: Some(PLL_SIC_RESET) },
    Modelled { name: "PLL_SIC_CLR", offset: PLL_SIC + CLR, reset: Some(PLL_SIC_RESET) },
    Modelled { name: "PLL_SIC_TOG", offset: PLL_SIC + TOG, reset: Some(PLL_SIC_RESET) },
    Modelled { name: "ANACTRL", offset: ANACTRL, reset: Some(ANACTRL_RESET) },
    Modelled { name: "ANACTRL_SET", offset: ANACTRL + SET, reset: Some(ANACTRL_RESET) },
    Modelled { name: "ANACTRL_CLR", offset: ANACTRL + CLR, reset: Some(ANACTRL_RESET) },
    Modelled { name: "ANACTRL_TOG", offset: ANACTRL + TOG, reset: Some(ANACTRL_RESET) },
];

/// PWD (table 833): TXPWDFS, TXPWDIBIAS, RXPWD1PT1 and RXPWDRX, which full
/// speed needs, and with TXPWDV2I, RXPWDENV and RXPWDDIFF all of them.
const FULL_SPEED: u32 = 0x3 << 10 | 1 << 18 | 1 << 20;
const PWD_BITS: u32 = PWD_RESET;
/// TX (table 837): D_CAL, TXCAL45DM and TXCAL45DP.
const TX_BITS: u32 = 0x000F_0F0F;
/// RX (table 841): the settings of ENVADJ and DISCONADJ that are not reserved.
const RX_BITS: u32 = 0x33;
/// ANACTRL (table 859).
const DEV_PULLDOWN: u32 = 1 << 10;

/// CTRL (table 845).
const ENHOSTDISCONDETECT: u32 = 1 << 1;
const ENUTMILEVEL2: u32 = 1 << 14;
const ENUTMILEVEL3: u32 = 1 << 15;
const AUTORESUME_EN: u32 = 1 << 18;
const ENAUTOCLR_CLKGATE: u32 = 1 << 19;
const ENAUTOCLR_PHY_PWD: u32 = 1 << 20;
const CLKGATE: u32 = 1 << 30;
const SFTRST: u32 = 1 << 31;
const CTRL_BITS: u32 = ENHOSTDISCONDETECT
    | ENUTMILEVEL2
    | ENUTMILEVEL3
    | AUTORESUME_EN
    | ENAUTOCLR_CLKGATE
    | ENAUTOCLR_PHY_PWD
    | CLKGATE
    | SFTRST;

/// PLL_SIC (table 850). PLL_BYPASS has its name from the example of section
/// 44.3.
const PLL_EN_USB_CLKS: u32 = 1 << 6;
const PLL_POWER: u32 = 1 << 12;
const PLL_ENABLE: u32 = 1 << 13;
const PLL_BYPASS: u32 = 1 << 16;
const PLL_REG_ENABLE: u32 = 1 << 21;
const PLL_DIV_SEL_AT: u32 = 22;
const PLL_DIV_SEL: u32 = 7 << PLL_DIV_SEL_AT;
/// PLL_MISC2_CONTROL0 of the example, which powers the PLL down in suspend.
const PLL_POWER_SAVE: u32 = 1 << 5;
const PLL_LOCK: u32 = 1 << 31;
const PLL_BITS: u32 = PLL_POWER_SAVE
    | PLL_EN_USB_CLKS
    | PLL_POWER
    | PLL_ENABLE
    | PLL_BYPASS
    | PLL_REG_ENABLE
    | PLL_DIV_SEL;
/// By what each PLL_DIV_SEL multiplies, but for the reserved one.
const FACTORS: [Option<u64>; 8] =
    [Some(15), Some(16), Some(20), None, Some(24), Some(25), Some(30), Some(40)];
/// "SW must set this bit 15 us before settiing PLL_POWER".
const REGULATOR_START: Time = Time::from_us(15);

/// The registers that decide whether USB1 can work.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Phy {
    pwd: u32,
    ctrl: u32,
    pll: u32,
}

impl Phy {
    /// As after reset.
    pub const RESET: Phy = Phy { pwd: PWD_RESET, ctrl: CTRL_RESET, pll: PLL_SIC_RESET };

    /// By what its PLL multiplies the crystal, if it gives USB1 its clock.
    pub fn factor(self) -> Option<u64> {
        let needed = PLL_EN_USB_CLKS | PLL_ENABLE;
        let is_on = self.ctrl & (SFTRST | CLKGATE) == 0 && self.pll & needed == needed;
        factor(self.pll).filter(|_| is_on && self.has_pll())
    }

    /// The PLL runs, if it has the crystal.
    pub fn has_pll(self) -> bool {
        let needed = PLL_POWER | PLL_REG_ENABLE;
        self.pll & (needed | PLL_BYPASS) == needed
    }

    /// Nothing that full speed needs is powered down.
    pub fn is_powered(self) -> bool {
        self.pwd & FULL_SPEED == 0
    }
}

/// By what PLL_DIV_SEL of `pll` multiplies, unless it is reserved.
fn factor(pll: u32) -> Option<u64> {
    FACTORS[((pll & PLL_DIV_SEL) >> PLL_DIV_SEL_AT) as usize]
}

pub(crate) struct Usbphy {
    tx: u32,
    rx: u32,
    anactrl: u32,
    /// When PLL_REG_ENABLE was set.
    regulated_at: Time,
}

impl Usbphy {
    /// As after reset.
    pub fn new() -> Usbphy {
        Usbphy { tx: TX_RESET, rx: 0, anactrl: ANACTRL_RESET, regulated_at: Time::ZERO }
    }

    fn value(&self, register: u32, cx: &BusCx) -> Result<u32, Refused> {
        let clocks = &cx.shared::<Shared>().clocks;
        let phy = clocks.phy;
        Ok(match register {
            PWD => phy.pwd,
            TX => self.tx,
            RX => self.rx,
            CTRL => phy.ctrl,
            PLL_SIC if clocks.phy_is_locked(cx.time()) => phy.pll | PLL_LOCK,
            PLL_SIC => phy.pll,
            ANACTRL => self.anactrl,
            _ => return Err(Refused::NoModel),
        })
    }

    fn pll_check(&mut self, old: u32, value: u32, now: Time) -> Result<(), Refused> {
        let rises = value & !old;
        if rises & PLL_REG_ENABLE != 0 {
            self.regulated_at = now;
        }
        if rises & PLL_POWER == 0 {
            return Ok(());
        }
        let is_regulated =
            value & PLL_REG_ENABLE != 0 && now >= self.regulated_at + REGULATOR_START;
        if !is_regulated {
            return Err(Refused::Unmodelled("PLL_POWER less than 15 µs after PLL_REG_ENABLE"));
        }
        if factor(value).is_none() {
            return Err(Refused::Unmodelled("the reserved value of PLL_DIV_SEL"));
        }
        Ok(())
    }

    /// Have `register` be `value`.
    fn set(&mut self, register: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let mut clocks = cx.shared::<Shared>().clocks;
        let old = self.value(register, cx)?;
        let known = match register {
            PWD => PWD_BITS,
            TX => TX_BITS,
            RX => RX_BITS,
            CTRL => CTRL_BITS,
            PLL_SIC => PLL_BITS | PLL_LOCK,
            _ => DEV_PULLDOWN,
        };
        if (value ^ old) & !known != 0 {
            return Err(Refused::Unmodelled(RESERVED));
        }
        let phy = &mut clocks.phy;
        // "Writing a 1 to this bit will soft-reset the USBPHY_PWD, USBPHY_TX,
        // USBPHY_RX, and USBPHY_CTRL registers."
        if register == CTRL && value & SFTRST != 0 {
            (phy.pwd, phy.ctrl, self.tx, self.rx) = (PWD_RESET, CTRL_RESET, TX_RESET, 0);
            return clocks.set(cx);
        }
        if phy.ctrl & SFTRST != 0 && [PWD, TX, RX].contains(&register) {
            return Err(Refused::Unmodelled("a write of a register that SFTRST holds in reset"));
        }
        match register {
            PWD => phy.pwd = value,
            TX => self.tx = value,
            RX => self.rx = value,
            CTRL => phy.ctrl = value,
            PLL_SIC => {
                self.pll_check(phy.pll, value, cx.time())?;
                phy.pll = value & !PLL_LOCK;
            }
            _ => self.anactrl = value,
        }
        let is_woken = phy.ctrl & ENAUTOCLR_CLKGATE != 0 && phy.ctrl & CLKGATE != 0
            || phy.ctrl & ENAUTOCLR_PHY_PWD != 0 && phy.pwd != 0;
        if is_woken {
            let what = "a PHY that is powered down until a wake-up (ENAUTOCLR of CTRL)";
            return Err(Refused::Unmodelled(what));
        }
        clocks.set(cx)
    }
}

impl Block for Usbphy {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.value(offset & !0xF, cx)
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let register = offset & !0xF;
        let old = self.value(register, cx)?;
        let value = match offset - register {
            SET => old | value,
            CLR => old & !value,
            TOG => old ^ value,
            _ => value,
        };
        self.set(register, value, cx)
    }

    /// The chip puts back what its peripherals share.
    fn reset(&mut self, _: Reset, _: &mut BusCx) {
        *self = Usbphy::new();
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        *self = Usbphy::new();
        let mut clocks = cx.shared::<Shared>().clocks;
        clocks.phy = Phy::RESET;
        clocks.set(cx).map_err(|_| "a reset of the PHY")
    }
}
