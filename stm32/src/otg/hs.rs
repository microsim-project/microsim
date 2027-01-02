//! The OTG_HS of the STM32U595 and the STM32U5A5, as a device at high or full
//! speed, or as a host at high, full or low speed: RM0456 rev 7 chapter 73.
//!
//! It is the OTG_FS with nine endpoints in each direction, sixteen channels and
//! 4 Kbytes of RAM for the FIFOs, and with a PHY on the chip that is not a part
//! of it. That PHY needs, before the OTG_HS is on a bus:
//!
//! - Its supply, which PWR has: VDDUSB of at least 3.0 V and USV, USBPWREN and
//!   the booster of USBBOOSTEN. See `pwr::u5::usb`.
//! - Its reference clock, from RCC: OTGHSPHYEN in RCC_AHB2ENR1 and OTGHSSEL in
//!   RCC_CCIPR2. It may be the HSE or PLL1's P, or half of either, and PLL1 has
//!   to run from the HSE.
//! - CLKSEL in SYSCFG_OTGHSPHYCR, which says what that clock is, and then EN.
//!
//! With DSPD of OTG_DCFG at 00 the device asks the host for high speed in each
//! reset, and ENUMSPD of OTG_DSTS says what came of that. On a bus at high
//! speed:
//!
//! - A packet of data gets a NYET, and sets that flag, if it is the last of its
//!   transfer, or the receive FIFO has no space for another one. An interrupt
//!   endpoint sends an ACK. A PING gets what an OUT would.
//! - FNSOF has the number of the microframe in its lowest three bits, and EONUM
//!   and the time of EOPF are for microframes.
//! - An isochronous transfer has up to three packets, all in one microframe.
//!   What is left of one that was cut short goes in no other.
//! - ESUSP comes after 3 ms without a packet, in a reset too, as the two look
//!   the same until then. USBSUSP comes 3 ms later.
//! - TCTL of OTG_DCTL has the four test modes of USB 2.0, which last until the
//!   device detaches.
// TODO: measure these on hardware.
//!
//! With DMAEN of OTG_GAHBCFG its DMA moves the data between the FIFOs and the
//! memory, and firmware has no access to the FIFOs:
//!
//! - It moves a word in each cycle of HCLK, whatever HBSTLEN says. Received
//!   data goes first, and then a packet for each endpoint or channel in turns.
//! - Its buffers start at a word, or it is a fault. It stores whole words, so
//!   that up to three zeros follow data that ends within one.
//! - A SETUP needs EPENA of OTG_DOEPCTL0, and waits for it in the receive FIFO.
//!   The end of the setup stage clears EPENA and sets STPKTRX with STUP.
//! - AHBERR, for an address that is none of the data memories or that the GTZC
//!   does not allow, stops the DMA of a device until a soft reset. A host's
//!   channel halts.
//! - A channel halts by itself when its transfer is over, with CHH next to the
//!   flag that says why: XFRC, STALL, TXERR, BBERR, DTERR, FRMOR, or NAK if it
//!   is periodic. Another NAK has the host try again, without reading the
//!   memory a second time.
// TODO: measure these on hardware.
//!
//! As a host it finds the speed of a device in each reset. FSLSS of OTG_HCFG
//! keeps one at full speed, and cannot change with a device on the port. On a
//! bus at high speed:
//!
//! - An OUT of a bulk or control endpoint that gets a NAK or a NYET needs a
//!   PING before the next. The DMA sends it by itself. Firmware sets DOPNG.
//! - A channel has up to MCNT periodic packets in a microframe. The PID of the
//!   last isochronous IN says that no other follows.
//! - OTG_HFNUM and ODDFRM count microframes. One lasts 125 us until OTG_HFIR is
//!   written, whose reset value is for a frame of full speed.
//! - The host finds a device gone by the end of a SOF, and on a suspended bus
//!   by the pull-up, which both ends are on 4 ms after PSUSP.
//! - The first SOF comes 10 us after the end of a resume.
//! - PTCTL has the four test modes of USB 2.0, which last until PPWR is clear.
// TODO: measure these on hardware.
//!
//! The thresholds of the DMA, split transactions, and so a hub at high speed
//! with a slower device behind it, SRP, battery charging detection, link power
//! management and the gating of its clock are not modelled. They are faults.
//!
//! The host counts frames with the clock of the PHY, which is 60 MHz, or 48 MHz
//! with PHYLPC in OTG_GUSBCFG set. OTG_HFIR resets to a frame of the former.
//! FSLSPCS of OTG_HCFG has to go with it. The host pulls D+ and D- down only as
//! ID says that it is one, or with FORCEHOSTPD in OTG_GCCFG. Without the two a
//! device on the port is a fault.
//!
//! In Stop 0 mode it can be suspended and wake the chip up. Stop 1 mode is a
//! fault while it is on a bus: DS13633 rev 3 has "OTG_HS cannot wake up from
//! Stop mode 1", against RM0456 rev 7 section 10.7.12.
//!
//! The errata of the OTG_FS are not those of the OTG_HS. ES0553 rev 6 has none.

use microsim_core::sim::net::Drive;

use super::registers::modelled;
use super::{Variant, add_as};
use crate::full_speed::{Phy, output_add};
use crate::{Context, Description, Direction, ModelledRegister, PeripheralDescription};

/// Its signals on the pins, but for D+, D- and VBUS, which it has directly.
pub const SIGNALS: &[(&str, Direction)] = &[("ID", Direction::In), ("SOF", Direction::Out)];

/// The clock of the PHY without PHYLPC.
pub(super) const UTMI_HZ: u64 = 60_000_000;

/// The least TRDT at every HCLK: section 73.14.4, and what is wrong below it.
pub(super) const LEAST_TRDT: u32 = 9;
pub(super) const LOW_TRDT: &str =
    "TRDT of OTG_GUSBCFG below 9 on the OTG_HS (RM0456 rev 7 section 73.14.4)";

static HS: Variant = Variant {
    is_hs: true,
    // Section 73.2.
    endpoints: 9,
    channels: 16,
    words: 1024,
    full_speed: 0b01,
    gusbcfg: 0x1400,
    grxfsiz: 0x400,
    hptxfsiz: 0x0400_0800,
    cid: 0x5000,
    gintsts: 0,
    // As TinyUSB's table of cores has them for the STM32U5A5, whose manual does
    // not have these registers.
    core: [0x4F54_411A, 0, 0x228F_E052, 0x03B8_82E8, 0xE210_3E30],
    // Section 73.4.3: "the AHB frequency must be higher than 30 MHz".
    least_hclk: 30_000_000,
    slow_hclk: "the OTG_HS with HCLK below 30 MHz",
    last_stop: 0,
    deep_stop: "Stop 1, Stop 2 or Stop 3 mode, from which the OTG_HS cannot wake up, while it is \
                attached or a host",
};

/// Add the OTG_HS.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let sof = [Some(output_add("OTG_HS_SOF", Drive::Low, cx).1), None];
    let phy = Phy::add_hs(cx);
    add_as(&HS, phy, sof, "OTG_HS_ID", description, cx);
}

/// The registers, with the reset values of section 73.14.63.
///
/// OTG_HNPTXSTS has 0x0400 free words after a reset by the manual and
/// OTG_HPTXSTS 0x0100, where OTG_HNPTXFSIZ has 0x0200 and OTG_HPTXFSIZ 0x0400.
/// The model has those of the FIFOs. OTG_DIEPCTL0 resets to 0 by its
/// description, whose USBAEP is "always set to 1".
pub const REGISTERS: &[ModelledRegister] = modelled![
    "GOTGCTL" 0x00, Some(0x0001_0000);
    "GOTGINT" 0x04, Some(0);
    "GAHBCFG" 0x08, Some(0);
    "GUSBCFG" 0x0C, Some(0x1400);
    "GRSTCTL" 0x10, Some(0x8000_0000);
    "GINTSTS" 0x14, Some(0x0400_0020);
    "GINTMSK" 0x18, Some(0);
    "GRXSTSR" 0x1C, Some(0);
    "GRXSTSP" 0x20, Some(0);
    "GRXFSIZ" 0x24, Some(0x400);
    "HNPTXFSIZ" 0x28, Some(0x0200_0200);
    "HNPTXSTS" 0x2C, None;
    "GCCFG" 0x38, Some(0);
    "CID" 0x3C, Some(0x5000);
    "GLPMCFG" 0x54, Some(0);
    "HPTXFSIZ" 0x100, Some(0x0400_0800);
    "DIEPTXF1" 0x104, Some(0x0200_0400);
    "DIEPTXF2" 0x108, Some(0x0200_0600);
    "DIEPTXF3" 0x10C, Some(0x0200_0800);
    "DIEPTXF4" 0x110, Some(0x0200_0A00);
    "DIEPTXF5" 0x114, Some(0x0200_0C00);
    "DIEPTXF6" 0x118, Some(0x0200_0E00);
    "DIEPTXF7" 0x11C, Some(0x0200_1000);
    "DIEPTXF8" 0x120, Some(0x0200_1200);
    "HCFG" 0x400, Some(0);
    "HFIR" 0x404, Some(0xEA60);
    "HFNUM" 0x408, Some(0x3FFF);
    "HPTXSTS" 0x410, None;
    "HAINT" 0x414, Some(0);
    "HAINTMSK" 0x418, Some(0);
    "HPRT" 0x440, Some(0);
    "HCCHAR0" 0x500, Some(0);
    "HCSPLT0" 0x504, Some(0);
    "HCINT0" 0x508, Some(0);
    "HCINTMSK0" 0x50C, Some(0);
    "HCTSIZ0" 0x510, Some(0);
    "HCDMA0" 0x514, Some(0);
    "HCCHAR1" 0x520, Some(0);
    "HCSPLT1" 0x524, Some(0);
    "HCINT1" 0x528, Some(0);
    "HCINTMSK1" 0x52C, Some(0);
    "HCTSIZ1" 0x530, Some(0);
    "HCDMA1" 0x534, Some(0);
    "HCCHAR2" 0x540, Some(0);
    "HCSPLT2" 0x544, Some(0);
    "HCINT2" 0x548, Some(0);
    "HCINTMSK2" 0x54C, Some(0);
    "HCTSIZ2" 0x550, Some(0);
    "HCDMA2" 0x554, Some(0);
    "HCCHAR3" 0x560, Some(0);
    "HCSPLT3" 0x564, Some(0);
    "HCINT3" 0x568, Some(0);
    "HCINTMSK3" 0x56C, Some(0);
    "HCTSIZ3" 0x570, Some(0);
    "HCDMA3" 0x574, Some(0);
    "HCCHAR4" 0x580, Some(0);
    "HCSPLT4" 0x584, Some(0);
    "HCINT4" 0x588, Some(0);
    "HCINTMSK4" 0x58C, Some(0);
    "HCTSIZ4" 0x590, Some(0);
    "HCDMA4" 0x594, Some(0);
    "HCCHAR5" 0x5A0, Some(0);
    "HCSPLT5" 0x5A4, Some(0);
    "HCINT5" 0x5A8, Some(0);
    "HCINTMSK5" 0x5AC, Some(0);
    "HCTSIZ5" 0x5B0, Some(0);
    "HCDMA5" 0x5B4, Some(0);
    "HCCHAR6" 0x5C0, Some(0);
    "HCSPLT6" 0x5C4, Some(0);
    "HCINT6" 0x5C8, Some(0);
    "HCINTMSK6" 0x5CC, Some(0);
    "HCTSIZ6" 0x5D0, Some(0);
    "HCDMA6" 0x5D4, Some(0);
    "HCCHAR7" 0x5E0, Some(0);
    "HCSPLT7" 0x5E4, Some(0);
    "HCINT7" 0x5E8, Some(0);
    "HCINTMSK7" 0x5EC, Some(0);
    "HCTSIZ7" 0x5F0, Some(0);
    "HCDMA7" 0x5F4, Some(0);
    "HCCHAR8" 0x600, Some(0);
    "HCSPLT8" 0x604, Some(0);
    "HCINT8" 0x608, Some(0);
    "HCINTMSK8" 0x60C, Some(0);
    "HCTSIZ8" 0x610, Some(0);
    "HCDMA8" 0x614, Some(0);
    "HCCHAR9" 0x620, Some(0);
    "HCSPLT9" 0x624, Some(0);
    "HCINT9" 0x628, Some(0);
    "HCINTMSK9" 0x62C, Some(0);
    "HCTSIZ9" 0x630, Some(0);
    "HCDMA9" 0x634, Some(0);
    "HCCHAR10" 0x640, Some(0);
    "HCSPLT10" 0x644, Some(0);
    "HCINT10" 0x648, Some(0);
    "HCINTMSK10" 0x64C, Some(0);
    "HCTSIZ10" 0x650, Some(0);
    "HCDMA10" 0x654, Some(0);
    "HCCHAR11" 0x660, Some(0);
    "HCSPLT11" 0x664, Some(0);
    "HCINT11" 0x668, Some(0);
    "HCINTMSK11" 0x66C, Some(0);
    "HCTSIZ11" 0x670, Some(0);
    "HCDMA11" 0x674, Some(0);
    "HCCHAR12" 0x680, Some(0);
    "HCSPLT12" 0x684, Some(0);
    "HCINT12" 0x688, Some(0);
    "HCINTMSK12" 0x68C, Some(0);
    "HCTSIZ12" 0x690, Some(0);
    "HCDMA12" 0x694, Some(0);
    "HCCHAR13" 0x6A0, Some(0);
    "HCSPLT13" 0x6A4, Some(0);
    "HCINT13" 0x6A8, Some(0);
    "HCINTMSK13" 0x6AC, Some(0);
    "HCTSIZ13" 0x6B0, Some(0);
    "HCDMA13" 0x6B4, Some(0);
    "HCCHAR14" 0x6C0, Some(0);
    "HCSPLT14" 0x6C4, Some(0);
    "HCINT14" 0x6C8, Some(0);
    "HCINTMSK14" 0x6CC, Some(0);
    "HCTSIZ14" 0x6D0, Some(0);
    "HCDMA14" 0x6D4, Some(0);
    "HCCHAR15" 0x6E0, Some(0);
    "HCSPLT15" 0x6E4, Some(0);
    "HCINT15" 0x6E8, Some(0);
    "HCINTMSK15" 0x6EC, Some(0);
    "HCTSIZ15" 0x6F0, Some(0);
    "HCDMA15" 0x6F4, Some(0);
    "DCFG" 0x800, Some(0x0220_0000);
    "DCTL" 0x804, Some(0x2);
    "DSTS" 0x808, None;
    "DIEPMSK" 0x810, Some(0);
    "DOEPMSK" 0x814, Some(0);
    "DAINT" 0x818, Some(0);
    "DAINTMSK" 0x81C, Some(0);
    "DTHRCTL" 0x830, Some(0);
    "DIEPEMPMSK" 0x834, Some(0);
    "DIEPCTL0" 0x900, None;
    "DIEPINT0" 0x908, Some(0x80);
    "DIEPTSIZ0" 0x910, Some(0);
    "DIEPDMA0" 0x914, Some(0);
    "DTXFSTS0" 0x918, Some(0x200);
    "DIEPCTL1" 0x920, Some(0);
    "DIEPINT1" 0x928, Some(0x80);
    "DIEPTSIZ1" 0x930, Some(0);
    "DIEPDMA1" 0x934, Some(0);
    "DTXFSTS1" 0x938, Some(0x200);
    "DIEPCTL2" 0x940, Some(0);
    "DIEPINT2" 0x948, Some(0x80);
    "DIEPTSIZ2" 0x950, Some(0);
    "DIEPDMA2" 0x954, Some(0);
    "DTXFSTS2" 0x958, Some(0x200);
    "DIEPCTL3" 0x960, Some(0);
    "DIEPINT3" 0x968, Some(0x80);
    "DIEPTSIZ3" 0x970, Some(0);
    "DIEPDMA3" 0x974, Some(0);
    "DTXFSTS3" 0x978, Some(0x200);
    "DIEPCTL4" 0x980, Some(0);
    "DIEPINT4" 0x988, Some(0x80);
    "DIEPTSIZ4" 0x990, Some(0);
    "DIEPDMA4" 0x994, Some(0);
    "DTXFSTS4" 0x998, Some(0x200);
    "DIEPCTL5" 0x9A0, Some(0);
    "DIEPINT5" 0x9A8, Some(0x80);
    "DIEPTSIZ5" 0x9B0, Some(0);
    "DIEPDMA5" 0x9B4, Some(0);
    "DTXFSTS5" 0x9B8, Some(0x200);
    "DIEPCTL6" 0x9C0, Some(0);
    "DIEPINT6" 0x9C8, Some(0x80);
    "DIEPTSIZ6" 0x9D0, Some(0);
    "DIEPDMA6" 0x9D4, Some(0);
    "DTXFSTS6" 0x9D8, Some(0x200);
    "DIEPCTL7" 0x9E0, Some(0);
    "DIEPINT7" 0x9E8, Some(0x80);
    "DIEPTSIZ7" 0x9F0, Some(0);
    "DIEPDMA7" 0x9F4, Some(0);
    "DTXFSTS7" 0x9F8, Some(0x200);
    "DIEPCTL8" 0xA00, Some(0);
    "DIEPINT8" 0xA08, Some(0x80);
    "DIEPTSIZ8" 0xA10, Some(0);
    "DIEPDMA8" 0xA14, Some(0);
    "DTXFSTS8" 0xA18, Some(0x200);
    "DOEPCTL0" 0xB00, Some(0x8000);
    "DOEPINT0" 0xB08, Some(0x80);
    "DOEPTSIZ0" 0xB10, Some(0);
    "DOEPDMA0" 0xB14, Some(0);
    "DOEPCTL1" 0xB20, Some(0);
    "DOEPINT1" 0xB28, Some(0x80);
    "DOEPTSIZ1" 0xB30, Some(0);
    "DOEPDMA1" 0xB34, Some(0);
    "DOEPCTL2" 0xB40, Some(0);
    "DOEPINT2" 0xB48, Some(0x80);
    "DOEPTSIZ2" 0xB50, Some(0);
    "DOEPDMA2" 0xB54, Some(0);
    "DOEPCTL3" 0xB60, Some(0);
    "DOEPINT3" 0xB68, Some(0x80);
    "DOEPTSIZ3" 0xB70, Some(0);
    "DOEPDMA3" 0xB74, Some(0);
    "DOEPCTL4" 0xB80, Some(0);
    "DOEPINT4" 0xB88, Some(0x80);
    "DOEPTSIZ4" 0xB90, Some(0);
    "DOEPDMA4" 0xB94, Some(0);
    "DOEPCTL5" 0xBA0, Some(0);
    "DOEPINT5" 0xBA8, Some(0x80);
    "DOEPTSIZ5" 0xBB0, Some(0);
    "DOEPDMA5" 0xBB4, Some(0);
    "DOEPCTL6" 0xBC0, Some(0);
    "DOEPINT6" 0xBC8, Some(0x80);
    "DOEPTSIZ6" 0xBD0, Some(0);
    "DOEPDMA6" 0xBD4, Some(0);
    "DOEPCTL7" 0xBE0, Some(0);
    "DOEPINT7" 0xBE8, Some(0x80);
    "DOEPTSIZ7" 0xBF0, Some(0);
    "DOEPDMA7" 0xBF4, Some(0);
    "DOEPCTL8" 0xC00, Some(0);
    "DOEPINT8" 0xC08, Some(0x80);
    "DOEPTSIZ8" 0xC10, Some(0);
    "DOEPDMA8" 0xC14, Some(0);
    "PCGCCTL" 0xE00, Some(0x200B_8000);
    "PCGCCTL1" 0xE04, Some(0);
];
