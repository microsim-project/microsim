//! The registers: RM0456 rev 7 section 72.15.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::Level;
use microsim_proto::usb::TestMode;

use super::endpoint::{
    CNAK, EPDIS, EPDISD, EPENA, EPTYP, Endpoint, INEPNE, MPSIZ, SET_EVEN, SET_ODD, SNAK, SNPM,
    STALL, TXFE, TXFNUM, USBAEP, Way,
};
use super::fifo::{self, Entry, Status};
use super::{FLUSH_CLOCKS, Quiet, RESET_CLOCKS, Regs, undefined, unmodelled};
use crate::ModelledRegister;

/// The offsets.
pub mod reg {
    pub const GOTGCTL: u32 = 0x00;
    pub const GOTGINT: u32 = 0x04;
    pub const GAHBCFG: u32 = 0x08;
    pub const GUSBCFG: u32 = 0x0C;
    pub const GRSTCTL: u32 = 0x10;
    pub const GINTSTS: u32 = 0x14;
    pub const GINTMSK: u32 = 0x18;
    pub const GRXSTSR: u32 = 0x1C;
    pub const GRXSTSP: u32 = 0x20;
    pub const GRXFSIZ: u32 = 0x24;
    pub const DIEPTXF0: u32 = 0x28;
    pub const HNPTXSTS: u32 = 0x2C;
    pub const GCCFG: u32 = 0x38;
    pub const CID: u32 = 0x3C;
    /// Of the core that ST's is made with, as the next four.
    pub const GSNPSID: u32 = 0x40;
    pub const GHWCFG1: u32 = 0x44;
    pub const GHWCFG4: u32 = 0x50;
    pub const GLPMCFG: u32 = 0x54;
    pub const GDFIFOCFG: u32 = 0x5C;
    pub const HPTXFSIZ: u32 = 0x100;
    /// OTG_DIEPTXF1, with those of the other endpoints after it, and up to 15
    /// those that there are none of.
    pub const DIEPTXF1: u32 = 0x104;
    pub const DIEPTXF15: u32 = 0x13C;
    /// The first register of host mode, and the one after the last.
    pub const HCFG: u32 = 0x400;
    pub const HFIR: u32 = 0x404;
    pub const HFNUM: u32 = 0x408;
    pub const HPTXSTS: u32 = 0x410;
    pub const HAINT: u32 = 0x414;
    pub const HAINTMSK: u32 = 0x418;
    pub const HPRT: u32 = 0x440;
    /// The registers of channel 0, with those of the others each [`STRIDE`] on.
    pub const HCCHAR0: u32 = 0x500;
    pub const HOST_END: u32 = 0x800;
    pub const DCFG: u32 = 0x800;
    pub const DCTL: u32 = 0x804;
    pub const DSTS: u32 = 0x808;
    pub const DIEPMSK: u32 = 0x810;
    pub const DOEPMSK: u32 = 0x814;
    pub const DAINT: u32 = 0x818;
    pub const DAINTMSK: u32 = 0x81C;
    pub const DVBUSDIS: u32 = 0x828;
    pub const DVBUSPULSE: u32 = 0x82C;
    /// Of the OTG_HS.
    pub const DTHRCTL: u32 = 0x830;
    pub const DIEPEMPMSK: u32 = 0x834;
    pub const DEACHMSK: u32 = 0x83C;
    /// The registers of IN endpoint 0, with those of the others each
    /// [`STRIDE`] on.
    pub const DIEPCTL0: u32 = 0x900;
    pub const DOEPCTL0: u32 = 0xB00;
    pub const STRIDE: u32 = 0x20;
    /// OTG_DIEPINTx, OTG_DIEPTSIZx and OTG_DTXFSTSx, and those of an OUT
    /// endpoint, after its OTG_DIEPCTLx or OTG_DOEPCTLx.
    pub const INT: u32 = 0x08;
    pub const TSIZ: u32 = 0x10;
    /// OTG_DIEPDMAx and OTG_DOEPDMAx, of the OTG_HS.
    pub const DMA: u32 = 0x14;
    pub const DTXFSTS: u32 = 0x18;
    pub const PCGCCTL: u32 = 0xE00;
    /// Of the OTG_HS.
    pub const PCGCCTL1: u32 = 0xE04;
    /// The FIFO of endpoint 0, with those of the others each 0x1000 on.
    pub const FIFO: u32 = 0x1000;
}

// OTG_GOTGCTL, section 72.15.1.
pub const OTGVER: u32 = 1 << 20;
/// Of host mode.
const CURMOD: u32 = 1 << 21;
pub const BSVLD: u32 = 1 << 19;
/// Of host mode.
pub const ASVLD: u32 = 1 << 18;
pub const CIDSTS: u32 = 1 << 16;
pub const BVALOVAL: u32 = 1 << 7;
pub const BVALOEN: u32 = 1 << 6;
/// CURMOD, ASVLD, DBCT, CIDSTS, BSVLD, HNGSCS and SRQSCS, which are read-only.
const GOTGCTL_STATUS: u32 = 1 << 21 | 0b1111 << 16 | 1 << 8 | 1 << 0;

/// Section 72.15.2: SEDET, the only flag of OTG_GOTGINT that is set.
pub const SEDET: u32 = 1 << 2;

// OTG_GAHBCFG, section 72.15.3.
pub const PTXFELVL: u32 = 1 << 8;
pub const TXFELVL: u32 = 1 << 7;
/// Of the OTG_HS, section 73.14.3.
pub const DMAEN: u32 = 1 << 5;
const HBSTLEN: u32 = 0b1111 << 1;
pub const GINTMSK: u32 = 1 << 0;

// OTG_GUSBCFG, section 72.15.4.
pub const FDMOD: u32 = 1 << 30;
pub const FHMOD: u32 = 1 << 29;
pub const TRDT: u32 = 0b1111 << 10;
pub const HNPCAP: u32 = 1 << 9;
pub const SRPCAP: u32 = 1 << 8;
pub const PHYSEL: u32 = 1 << 6;
const TOCAL: u32 = 0b111;
/// Of the OTG_HS, section 73.14.4.
const TSDPS: u32 = 1 << 22;
pub const PHYLPC: u32 = 1 << 15;

// OTG_GRSTCTL, section 72.15.5.
pub const AHBIDL: u32 = 1 << 31;
/// TXFNUM of OTG_GRSTCTL.
const FLUSHED: u32 = 0b1_1111 << 6;
/// Its value for all FIFOs.
const ALL_FIFOS: u32 = 0b1_0000;
pub const TXFFLSH: u32 = 1 << 5;
pub const RXFFLSH: u32 = 1 << 4;
pub const FCRST: u32 = 1 << 2;
pub const PSRST: u32 = 1 << 1;
pub const CSRST: u32 = 1 << 0;

// OTG_GINTSTS, section 72.15.6, and OTG_GINTMSK with the same places.
pub const WKUPINT: u32 = 1 << 31;
pub const SRQINT: u32 = 1 << 30;
pub const DISCINT: u32 = 1 << 29;
pub const CIDSCHG: u32 = 1 << 28;
pub const PTXFE: u32 = 1 << 26;
pub const HCINT: u32 = 1 << 25;
pub const HPRTINT: u32 = 1 << 24;
pub const INCOMPISOOUT: u32 = 1 << 21;
/// In host mode, at the same place.
pub const IPXFR: u32 = INCOMPISOOUT;
pub const IISOIXFR: u32 = 1 << 20;
pub const OEPINT: u32 = 1 << 19;
pub const IEPINT: u32 = 1 << 18;
pub const EOPF: u32 = 1 << 15;
pub const ISOODRP: u32 = 1 << 14;
pub const ENUMDNE: u32 = 1 << 13;
pub const USBRST: u32 = 1 << 12;
pub const USBSUSP: u32 = 1 << 11;
pub const ESUSP: u32 = 1 << 10;
pub const GONAKEFF: u32 = 1 << 7;
pub const GINAKEFF: u32 = 1 << 6;
pub const NPTXFE: u32 = 1 << 5;
pub const RXFLVL: u32 = 1 << 4;
pub const SOF: u32 = 1 << 3;
pub const OTGINT: u32 = 1 << 2;
pub const MMIS: u32 = 1 << 1;
pub const CMOD: u32 = 1 << 0;
/// Those that host mode alone sets, or never: PTXFE and NPTXFE are levels there
/// and mean nothing here.
const HOST_FLAGS: u32 = PTXFE | NPTXFE;

// OTG_GCCFG, section 72.15.15.
pub const VBDEN: u32 = 1 << 21;
pub const PWRDWN: u32 = 1 << 16;
/// SDEN, PDEN, DCDEN and BCDEN.
const DETECTION: u32 = 0b1111 << 17;
// Those of the OTG_HS, section 73.14.18.
pub const FORCEHOSTPD: u32 = 1 << 25;
pub const VBVALOVEN: u32 = 1 << 24;
pub const VBVALOVAL: u32 = 1 << 23;
/// SDEN, PDEN, DCDEN, HVDMSRCEN, HCDPDETEN and HCDPEN.
const HS_DETECTION: u32 = 1 << 22 | 0b1_1111 << 16;
pub const SESSVLD: u32 = 1 << 3;
const FSVMINUS: u32 = 1 << 2;
const FSVPLUS: u32 = 1 << 1;

// OTG_DCFG, section 72.15.33.
pub const PFIVL: u32 = 0b11 << 11;
pub const DAD: u32 = 0x7F << 4;
pub const NZLSOHSK: u32 = 1 << 2;
const ERRATIM: u32 = 1 << 15;
pub const DSPD: u32 = 0b11;
/// Of the OTG_HS, section 73.14.38: the share of a frame for its DMA.
const PERSCHIVL: u32 = 0b11 << 24;
/// The reserved bits that are set after a reset.
pub const RSVD_DCFG: u32 = 0x0220_0000;

// OTG_DCTL, section 72.15.34.
const DSBESLRJCT: u32 = 1 << 18;
const POPRGDNE: u32 = 1 << 11;
pub const CGONAK: u32 = 1 << 10;
pub const SGONAK: u32 = 1 << 9;
pub const CGINAK: u32 = 1 << 8;
pub const SGINAK: u32 = 1 << 7;
pub const TCTL: u32 = 0b111 << 4;
pub const GONSTS: u32 = 1 << 3;
pub const GINSTS: u32 = 1 << 2;
pub const SDIS: u32 = 1 << 1;
pub const RWUSIG: u32 = 1 << 0;

// OTG_DSTS, section 72.15.35.
pub const SUSPSTS: u32 = 1 << 0;
const ENUMSPD_SHIFT: u32 = 1;

/// The bits of OTG_DIEPMSK and OTG_DOEPMSK, sections 72.15.36 and 72.15.37.
const DIEPMSK_BITS: u32 = 0b10_0000_0111_1011;
const DOEPMSK_BITS: u32 = 0b11_0001_0011_1011;
/// Those of the OTG_HS besides, sections 73.14.41 and 73.14.42: TXFURM and
/// AHBERRM, and NYETMSK, B2BSTUPM and AHBERRM. Without its DMA and high speed
/// only B2BSTUP is ever set.
const HS_DIEPMSK_BITS: u32 = 1 << 8 | 1 << 2;
const HS_DOEPMSK_BITS: u32 = 1 << 14 | 1 << 6 | 1 << 2;

// OTG_PCGCCTL, section 72.15.54.
pub const PHYSUSP: u32 = 1 << 4;
pub const GATEHCLK: u32 = 1 << 1;
pub const STPPCLK: u32 = 1 << 0;
/// SUSP, PHYSLEEP and PHYSUSP, which are read-only.
const PCGCCTL_STATUS: u32 = 0b1101 << 4;
pub const PCGCCTL_RESET: u32 = 0x200B_8000;

/// The flags that are always set in OTG_DIEPINTx and OTG_DOEPINTx, by their
/// reset values.
const OUT_FLAGS_RESET: u32 = 1 << 7;

macro_rules! modelled {
    ($($name:literal $offset:expr, $reset:expr;)*) => {
        &[$(ModelledRegister { name: $name, offset: $offset, reset: $reset },)*]
    };
}

pub(super) use modelled;

/// The registers of the OTG_FS, with the reset values of section 72.15.55.
///
/// OTG_HPTXSTS has 0x0100 free words after a reset by the manual, where
/// OTG_HPTXFSIZ has 0x0200. The model has those of OTG_HPTXFSIZ.
///
/// OTG_GINTSTS has CIDSCHG set after a reset by the erratum 2.25.5 of ES0499
/// rev 12. OTG_DIEPCTL0 resets to 0 by its description, whose USBAEP is "always
/// set to 1".
pub const REGISTERS: &[ModelledRegister] = modelled![
    "GOTGCTL" reg::GOTGCTL, Some(CIDSTS);
    "GOTGINT" reg::GOTGINT, Some(0);
    "GAHBCFG" reg::GAHBCFG, Some(0);
    "GUSBCFG" reg::GUSBCFG, Some(0x1440);
    "GRSTCTL" reg::GRSTCTL, Some(AHBIDL);
    "GINTSTS" reg::GINTSTS, None;
    "GINTMSK" reg::GINTMSK, Some(0);
    "GRXSTSR" reg::GRXSTSR, Some(0);
    "GRXSTSP" reg::GRXSTSP, Some(0);
    "GRXFSIZ" reg::GRXFSIZ, Some(0x200);
    "HNPTXFSIZ" reg::DIEPTXF0, Some(0x0200_0200);
    "GCCFG" reg::GCCFG, Some(0);
    "CID" reg::CID, Some(0x3000);
    "GLPMCFG" reg::GLPMCFG, Some(0);
    "DIEPTXF1" reg::DIEPTXF1, Some(0x0200_0400);
    "DIEPTXF2" reg::DIEPTXF1 + 0x04, Some(0x0200_0600);
    "DIEPTXF3" reg::DIEPTXF1 + 0x08, Some(0x0200_0800);
    "DIEPTXF4" reg::DIEPTXF1 + 0x0C, Some(0x0200_0A00);
    "DIEPTXF5" reg::DIEPTXF1 + 0x10, Some(0x0200_0C00);
    "DCFG" reg::DCFG, Some(RSVD_DCFG);
    "DCTL" reg::DCTL, Some(SDIS);
    "DSTS" reg::DSTS, None;
    "DIEPMSK" reg::DIEPMSK, Some(0);
    "DOEPMSK" reg::DOEPMSK, Some(0);
    "DAINT" reg::DAINT, Some(0);
    "DAINTMSK" reg::DAINTMSK, Some(0);
    "DVBUSDIS" reg::DVBUSDIS, Some(0x17D7);
    "DVBUSPULSE" reg::DVBUSPULSE, Some(0x5B8);
    "DIEPEMPMSK" reg::DIEPEMPMSK, Some(0);
    "DIEPCTL0" 0x900, None;
    "DIEPINT0" 0x908, Some(0x80);
    "DIEPTSIZ0" 0x910, Some(0);
    "DTXFSTS0" 0x918, Some(0x200);
    "DIEPCTL1" 0x920, Some(0);
    "DIEPINT1" 0x928, Some(0x80);
    "DIEPTSIZ1" 0x930, Some(0);
    "DTXFSTS1" 0x938, Some(0x200);
    "DIEPCTL2" 0x940, Some(0);
    "DIEPINT2" 0x948, Some(0x80);
    "DIEPTSIZ2" 0x950, Some(0);
    "DTXFSTS2" 0x958, Some(0x200);
    "DIEPCTL3" 0x960, Some(0);
    "DIEPINT3" 0x968, Some(0x80);
    "DIEPTSIZ3" 0x970, Some(0);
    "DTXFSTS3" 0x978, Some(0x200);
    "DIEPCTL4" 0x980, Some(0);
    "DIEPINT4" 0x988, Some(0x80);
    "DIEPTSIZ4" 0x990, Some(0);
    "DTXFSTS4" 0x998, Some(0x200);
    "DIEPCTL5" 0x9A0, Some(0);
    "DIEPINT5" 0x9A8, Some(0x80);
    "DIEPTSIZ5" 0x9B0, Some(0);
    "DTXFSTS5" 0x9B8, Some(0x200);
    "DOEPCTL0" 0xB00, Some(USBAEP);
    "DOEPINT0" 0xB08, Some(0x80);
    "DOEPTSIZ0" 0xB10, Some(0);
    "DOEPCTL1" 0xB20, Some(0);
    "DOEPINT1" 0xB28, Some(0x80);
    "DOEPTSIZ1" 0xB30, Some(0);
    "DOEPCTL2" 0xB40, Some(0);
    "DOEPINT2" 0xB48, Some(0x80);
    "DOEPTSIZ2" 0xB50, Some(0);
    "DOEPCTL3" 0xB60, Some(0);
    "DOEPINT3" 0xB68, Some(0x80);
    "DOEPTSIZ3" 0xB70, Some(0);
    "DOEPCTL4" 0xB80, Some(0);
    "DOEPINT4" 0xB88, Some(0x80);
    "DOEPTSIZ4" 0xB90, Some(0);
    "DOEPCTL5" 0xBA0, Some(0);
    "DOEPINT5" 0xBA8, Some(0x80);
    "DOEPTSIZ5" 0xBB0, Some(0);
    "HNPTXSTS" reg::HNPTXSTS, Some(0x0008_0200);
    "HPTXFSIZ" reg::HPTXFSIZ, Some(0x0200_0400);
    "HCFG" reg::HCFG, Some(0);
    "HFIR" reg::HFIR, Some(0xEA60);
    "HFNUM" reg::HFNUM, Some(0x3FFF);
    "HPTXSTS" reg::HPTXSTS, None;
    "HAINT" reg::HAINT, Some(0);
    "HAINTMSK" reg::HAINTMSK, Some(0);
    "HPRT" reg::HPRT, Some(0);
    "HCCHAR0" 0x500, Some(0);
    "HCINT0" 0x508, Some(0);
    "HCINTMSK0" 0x50C, Some(0);
    "HCTSIZ0" 0x510, Some(0);
    "HCCHAR1" 0x520, Some(0);
    "HCINT1" 0x528, Some(0);
    "HCINTMSK1" 0x52C, Some(0);
    "HCTSIZ1" 0x530, Some(0);
    "HCCHAR2" 0x540, Some(0);
    "HCINT2" 0x548, Some(0);
    "HCINTMSK2" 0x54C, Some(0);
    "HCTSIZ2" 0x550, Some(0);
    "HCCHAR3" 0x560, Some(0);
    "HCINT3" 0x568, Some(0);
    "HCINTMSK3" 0x56C, Some(0);
    "HCTSIZ3" 0x570, Some(0);
    "HCCHAR4" 0x580, Some(0);
    "HCINT4" 0x588, Some(0);
    "HCINTMSK4" 0x58C, Some(0);
    "HCTSIZ4" 0x590, Some(0);
    "HCCHAR5" 0x5A0, Some(0);
    "HCINT5" 0x5A8, Some(0);
    "HCINTMSK5" 0x5AC, Some(0);
    "HCTSIZ5" 0x5B0, Some(0);
    "HCCHAR6" 0x5C0, Some(0);
    "HCINT6" 0x5C8, Some(0);
    "HCINTMSK6" 0x5CC, Some(0);
    "HCTSIZ6" 0x5D0, Some(0);
    "HCCHAR7" 0x5E0, Some(0);
    "HCINT7" 0x5E8, Some(0);
    "HCINTMSK7" 0x5EC, Some(0);
    "HCTSIZ7" 0x5F0, Some(0);
    "HCCHAR8" 0x600, Some(0);
    "HCINT8" 0x608, Some(0);
    "HCINTMSK8" 0x60C, Some(0);
    "HCTSIZ8" 0x610, Some(0);
    "HCCHAR9" 0x620, Some(0);
    "HCINT9" 0x628, Some(0);
    "HCINTMSK9" 0x62C, Some(0);
    "HCTSIZ9" 0x630, Some(0);
    "HCCHAR10" 0x640, Some(0);
    "HCINT10" 0x648, Some(0);
    "HCINTMSK10" 0x64C, Some(0);
    "HCTSIZ10" 0x650, Some(0);
    "HCCHAR11" 0x660, Some(0);
    "HCINT11" 0x668, Some(0);
    "HCINTMSK11" 0x66C, Some(0);
    "HCTSIZ11" 0x670, Some(0);
    "PCGCCTL" reg::PCGCCTL, Some(PCGCCTL_RESET);
];

/// What an offset in the registers of the endpoints is.
pub(super) fn endpoint_register(offset: u32) -> (Way, usize, u32) {
    let (way, first) = match offset {
        ..reg::DOEPCTL0 => (Way::In, reg::DIEPCTL0),
        _ => (Way::Out, reg::DOEPCTL0),
    };
    (way, ((offset - first) / reg::STRIDE) as usize, offset % reg::STRIDE)
}

/// Refuse the bits of `value` that are not in `known`, which are `what`.
pub(super) fn known_check(
    value: u32,
    known: u32,
    what: &'static str,
) -> Result<(), PeripheralFault> {
    if value & !known == 0 { Ok(()) } else { unmodelled(what) }
}

impl Regs {
    fn endpoint(&self, way: Way, n: usize) -> &Endpoint {
        match way {
            Way::In => &self.ins[n],
            Way::Out => &self.outs[n],
        }
    }

    fn endpoint_mut(&mut self, way: Way, n: usize) -> &mut Endpoint {
        match way {
            Way::In => &mut self.ins[n],
            Way::Out => &mut self.outs[n],
        }
    }

    // ---- the flags ----

    pub(super) fn interrupts_now(&self) -> bool {
        self.gahbcfg & GINTMSK != 0 && self.interrupt_status() & self.gintmsk != 0
    }

    /// OTG_GINTSTS.
    pub(super) fn interrupt_status(&self) -> u32 {
        if self.host.is_on {
            return self.host_status();
        }
        let bit = |is_set, bit| if is_set { bit } else { 0 };
        let daint = self.endpoint_interrupts() & self.daintmsk;
        self.gintsts
            | HOST_FLAGS
            | bit(daint >> 16 != 0, OEPINT)
            | bit(daint & 0xFFFF != 0, IEPINT)
            | bit(self.is_out_nak_read, GONAKEFF)
            | bit(self.naks_in, GINAKEFF)
            | bit(self.receive.first().is_some(), RXFLVL)
            | bit(self.gotgint != 0, OTGINT)
    }

    /// OTG_DAINT.
    fn endpoint_interrupts(&self) -> u32 {
        let bits = |is_set: &dyn Fn(usize) -> bool| {
            (0..self.variant.endpoints).filter(|&n| is_set(n)).fold(0, |bits, n| bits | 1 << n)
        };
        let ins = bits(&|n| {
            let has_room = self.diepempmsk >> n & 1 != 0 && self.fifo_has_room(n);
            self.ins[n].flags & self.diepmsk != 0 || has_room
        });
        let outs: u32 = bits(&|n| self.outs[n].flags & self.doepmsk != 0);
        ins | outs << 16
    }

    /// TXFE of OTG_DIEPINTx.
    fn fifo_has_room(&self, n: usize) -> bool {
        let fifo = self.transmit.get(self.ins[n].fifo());
        fifo.is_some_and(|fifo| fifo.has_room(self.gahbcfg & TXFELVL != 0))
    }

    // ---- the modes ----

    /// Whether the register at `offset` is one of host mode, and the OTG is
    /// a host.
    fn is_host_register(&self, offset: u32) -> bool {
        self.host.is_on && matches!(offset, reg::HPTXFSIZ | reg::HCFG..reg::HOST_END)
    }

    /// Whether the register at `offset` is one of the mode that the OTG is
    /// not in, but for OTG_HPRT.
    fn is_other_mode(&self, offset: u32) -> bool {
        let is_other = match offset {
            reg::HPRT => false,
            reg::HPTXFSIZ | reg::HCFG..reg::HOST_END => !self.host.is_on,
            reg::DCFG..reg::PCGCCTL => self.host.is_on,
            _ => false,
        };
        is_other && self.names.at(offset).is_some()
    }

    // ---- reads ----

    pub(super) fn register_read(
        &mut self,
        offset: u32,
        cx: &BusCx,
    ) -> Result<u32, PeripheralFault> {
        if self.is_host_register(offset) {
            return self.host_read(offset, cx);
        }
        if self.is_other_mode(offset) {
            self.gintsts |= MMIS;
            return Ok(0);
        }
        Ok(match offset {
            reg::GOTGCTL => {
                let mode = match self.host.is_on {
                    true => CURMOD | if self.vbus { ASVLD } else { 0 },
                    false => {
                        if self.session {
                            BSVLD
                        } else {
                            0
                        }
                    }
                };
                self.gotgctl | mode | if self.is_cable_host(cx) { 0 } else { CIDSTS }
            }
            reg::GOTGINT => self.gotgint,
            reg::GAHBCFG => self.gahbcfg,
            reg::GUSBCFG => self.gusbcfg,
            reg::GRSTCTL => AHBIDL | self.pending.bits,
            reg::GINTSTS => self.interrupt_status(),
            reg::GINTMSK => self.gintmsk,
            reg::GRXSTSR => self.receive.first().map_or(0, Entry::word),
            reg::GRXSTSP | reg::FIFO.. if self.has_dma() => {
                return undefined("a read of the receive FIFO of the OTG_HS, which its DMA reads");
            }
            reg::GRXSTSP => return self.status_pop(),
            reg::GRXFSIZ => self.receive.size,
            reg::DIEPTXF0 => self.transmit[0].config,
            reg::HNPTXSTS if self.host.is_on => self.queue_status(0),
            reg::HNPTXSTS => {
                return undefined("a read of OTG_HNPTXSTS, which device mode has not");
            }
            reg::GCCFG if self.variant.is_hs => self.gccfg | self.gccfg_status(cx),
            reg::GCCFG => self.gccfg,
            reg::CID => self.cid,
            reg::GSNPSID..=reg::GHWCFG4 => self.variant.core[(offset - reg::GSNPSID) as usize / 4],
            reg::GLPMCFG | reg::GDFIFOCFG | reg::DEACHMSK => 0,
            reg::DIEPTXF1..=reg::DIEPTXF15 => {
                let n = 1 + (offset - reg::DIEPTXF1) as usize / 4;
                self.transmit.get(n).map_or(0, |fifo| fifo.config)
            }
            // It is there in both modes.
            reg::HPRT => 0,
            reg::DCFG => self.dcfg,
            reg::DCTL => {
                let naks = [(self.naks_in, GINSTS), (self.naks_out, GONSTS)];
                let naks = naks.into_iter().filter(|(is_set, _)| *is_set);
                naks.fold(self.dctl, |value, (_, bit)| value | bit)
            }
            reg::DSTS => self.device_status(cx),
            reg::DIEPMSK => self.diepmsk,
            reg::DOEPMSK => self.doepmsk,
            reg::DAINT => self.endpoint_interrupts(),
            reg::DAINTMSK => self.daintmsk,
            reg::DTHRCTL | reg::PCGCCTL1 if self.variant.is_hs => 0,
            reg::DVBUSDIS | reg::DVBUSPULSE if !self.variant.is_hs => {
                self.dvbus[(offset - reg::DVBUSDIS) as usize / 4]
            }
            reg::DIEPEMPMSK => self.diepempmsk,
            reg::DIEPCTL0..0xD00 => return self.endpoint_read(offset),
            reg::PCGCCTL => {
                let is_stopped = self.pcgcctl & STPPCLK != 0;
                self.pcgcctl | if is_stopped { PHYSUSP } else { 0 }
            }
            reg::FIFO.. => return self.data_read(),
            _ => return Err(self.names.no_model(offset)),
        })
    }

    /// The read-only bits of the OTG_HS's OTG_GCCFG. CHGDET stays clear without
    /// a detection.
    fn gccfg_status(&self, cx: &BusCx) -> u32 {
        let [dp, dm] = self.wires.phy.connection.levels(cx.nets, cx.time());
        let bits =
            [(self.vbus, SESSVLD), (dm == Level::High, FSVMINUS), (dp == Level::High, FSVPLUS)];
        bits.into_iter().filter(|(is_set, _)| *is_set).fold(0, |value, (_, bit)| value | bit)
    }

    /// OTG_DSTS.
    fn device_status(&self, cx: &BusCx) -> u32 {
        let line = |level, bit| if level == Level::High { bit } else { 0 };
        let [dp, dm] = self.wires.phy.connection.levels(cx.nets, cx.time());
        let suspended = if self.bus.quiet == Quiet::Suspended { SUSPSTS } else { 0 };
        let frame = u32::from(self.bus.frame) << 8;
        // 00 is high speed.
        let speed = if self.bus.is_high { 0 } else { self.variant.full_speed << ENUMSPD_SHIFT };
        // Section 72.15.35: bit 23 for D+, and bit 22 for D-.
        line(dp, 1 << 23) | line(dm, 1 << 22) | frame | speed | suspended
    }

    fn endpoint_read(&self, offset: u32) -> Result<u32, PeripheralFault> {
        let (way, n, which) = endpoint_register(offset);
        if n >= self.variant.endpoints {
            return if which == reg::INT { Ok(0) } else { Err(self.names.no_model(offset)) };
        }
        let endpoint = self.endpoint(way, n);
        Ok(match (which, way) {
            (0, Way::Out) if n == 0 => {
                // Its MPSIZ is that of OTG_DIEPCTL0.
                endpoint.control() | USBAEP | self.ins[0].config & 0b11
            }
            (0, _) => endpoint.control() | if n == 0 { USBAEP } else { 0 },
            (reg::INT, Way::In) => endpoint.flags | if self.fifo_has_room(n) { TXFE } else { 0 },
            (reg::INT, Way::Out) => endpoint.flags | OUT_FLAGS_RESET,
            (reg::TSIZ, _) => endpoint.size(),
            (reg::DMA, _) if self.variant.is_hs => endpoint.dma,
            (reg::DTXFSTS, Way::In) => {
                self.transmit.get(endpoint.fifo()).map_or(0, fifo::Transmit::free)
            }
            _ => return Err(self.names.no_model(offset)),
        })
    }

    // ---- writes ----

    pub(super) fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.is_host_register(offset) {
            return self.host_write(offset, value, cx);
        }
        if self.is_other_mode(offset) {
            self.gintsts |= MMIS;
            return Ok(());
        }
        match offset {
            reg::GOTGCTL => return self.gotgctl_write(value, cx),
            reg::GOTGINT => self.gotgint &= !value,
            reg::GAHBCFG => return self.gahbcfg_write(value),
            reg::GUSBCFG => return self.gusbcfg_write(value, cx),
            reg::GRSTCTL => return self.reset_write(value, cx),
            reg::GINTSTS => self.gintsts &= !value,
            reg::GINTMSK => {
                // Section 72.16.5: "NPTXFEM and RXFLVLM in the OTG_GINTMSK
                // register must be cleared", though its steps set RXFLVLM.
                if value & HOST_FLAGS != 0 && !self.host.is_on {
                    return undefined("NPTXFEM or PTXFEM of OTG_GINTMSK set in device mode");
                }
                self.gintmsk = value;
            }
            reg::GRXFSIZ if !self.receive.is_empty() => {
                return undefined("a write to OTG_GRXFSIZ with packets in the receive FIFO");
            }
            reg::GRXFSIZ => self.receive.size = value & 0xFFFF,
            reg::DIEPTXF0 => return self.fifo_configure(0, value),
            reg::DIEPTXF1..=reg::DIEPTXF15 => {
                let n = 1 + (offset - reg::DIEPTXF1) as usize / 4;
                if n < self.variant.endpoints {
                    return self.fifo_configure(n, value);
                }
            }
            reg::GCCFG => return self.gccfg_write(value, cx),
            reg::CID => self.cid = value,
            reg::GLPMCFG if value != 0 => {
                return unmodelled("link power management of the OTG (OTG_GLPMCFG)");
            }
            reg::HPRT => self.gintsts |= if value != 0 { MMIS } else { 0 },
            // Read-only, or not there: see the docs of the module.
            reg::GRXSTSR
            | reg::GRXSTSP
            | reg::HNPTXSTS
            | reg::GSNPSID..=reg::GHWCFG4
            | reg::GLPMCFG
            | reg::GDFIFOCFG
            | reg::DSTS
            | reg::DAINT
            | reg::DEACHMSK => {}
            reg::DCFG => return self.dcfg_write(value),
            reg::DCTL => return self.dctl_write(value, cx),
            reg::DIEPMSK | reg::DOEPMSK | reg::DAINTMSK | reg::DIEPEMPMSK => {
                return self.endpoint_mask_write(offset, value);
            }
            reg::DTHRCTL if self.variant.is_hs && value != 0 => {
                return unmodelled("the thresholds of the DMA of the OTG_HS (OTG_DTHRCTL)");
            }
            reg::PCGCCTL1 if self.variant.is_hs && value != 0 => {
                return unmodelled("the clock gating of the OTG_HS (OTG_PCGCCTL1)");
            }
            reg::DTHRCTL | reg::PCGCCTL1 if self.variant.is_hs => {}
            reg::DVBUSDIS | reg::DVBUSPULSE if !self.variant.is_hs => {
                self.dvbus[(offset - reg::DVBUSDIS) as usize / 4] = value;
            }
            reg::DIEPCTL0..0xD00 => return self.endpoint_write(offset, value, cx),
            reg::PCGCCTL => return self.pcgcctl_write(value, cx),
            reg::FIFO.. if self.has_dma() => {
                return undefined("a write to a transmit FIFO of the OTG_HS, which its DMA fills");
            }
            reg::FIFO.. => {
                let n = (offset / reg::FIFO - 1) as usize;
                return match self.host.is_on {
                    true => self.host_data_write(n, value, cx),
                    false => self.data_write(n, value),
                };
            }
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// The bits `common`, and on the OTG_HS `of_hs` too.
    fn known(&self, common: u32, of_hs: u32) -> u32 {
        if self.variant.is_hs { common | of_hs } else { common }
    }

    fn gahbcfg_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let known = self.known(PTXFELVL | TXFELVL | GINTMSK, DMAEN | HBSTLEN);
        known_check(value, known, "a reserved bit of OTG_GAHBCFG")?;
        let burst = (value & HBSTLEN) >> HBSTLEN.trailing_zeros();
        if value & DMAEN != 0 && !matches!(burst, 0b0000 | 0b0001 | 0b0011 | 0b0101 | 0b0111) {
            return undefined("the DMA of the OTG_HS with a reserved HBSTLEN of OTG_GAHBCFG");
        }
        if (self.gahbcfg ^ value) & DMAEN != 0 && self.is_transferring() {
            return undefined(
                "DMAEN of OTG_GAHBCFG changed with a transfer of the OTG_HS going on",
            );
        }
        self.gahbcfg = value;
        Ok(())
    }

    /// Take a new value of one of the masks for the endpoints.
    fn endpoint_mask_write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let each = (1 << self.variant.endpoints) - 1;
        match offset {
            reg::DIEPMSK => {
                let known = self.known(DIEPMSK_BITS, HS_DIEPMSK_BITS);
                known_check(value, known, "a reserved bit of OTG_DIEPMSK")?;
                self.diepmsk = value;
            }
            reg::DOEPMSK => {
                let known = self.known(DOEPMSK_BITS, HS_DOEPMSK_BITS);
                known_check(value, known, "a reserved bit of OTG_DOEPMSK")?;
                self.doepmsk = value;
            }
            reg::DAINTMSK => self.daintmsk = value & (each << 16 | each),
            _ => self.diepempmsk = value & each,
        }
        Ok(())
    }

    fn dcfg_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let known = self.known(ERRATIM | PFIVL | DAD | NZLSOHSK | DSPD | RSVD_DCFG, PERSCHIVL);
        known_check(value, known, "a reserved bit of OTG_DCFG")?;
        if self.variant.is_hs && self.is_attached && (self.dcfg ^ value) & DSPD != 0 {
            return undefined("DSPD of OTG_DCFG changed while the OTG_HS is attached");
        }
        self.dcfg = value;
        self.bus.is_address_stale = false;
        if !self.bus.is_in_control || value & DAD == 0 {
            self.bus.address = (value & DAD) >> DAD.trailing_zeros();
        }
        Ok(())
    }

    fn gotgctl_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(OTGVER | BVALOVAL | BVALOEN | GOTGCTL_STATUS) != 0 {
            return unmodelled(
                "HNP, SRP or a VBUS overridden for the host of the OTG (OTG_GOTGCTL)",
            );
        }
        self.gotgctl = value & (OTGVER | BVALOVAL | BVALOEN);
        self.attach(cx)
    }

    fn gusbcfg_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let old = self.gusbcfg;
        if self.variant.is_hs {
            if value & TSDPS != 0 {
                return unmodelled("SRP of the OTG_HS (TSDPS of OTG_GUSBCFG)");
            }
            const KNOWN: u32 = FDMOD | FHMOD | TRDT | PHYLPC | TOCAL;
            known_check(value, KNOWN, "a reserved bit of OTG_GUSBCFG")?;
            if (old ^ value) & PHYLPC != 0 && (self.is_attached || self.hosts) {
                return undefined("PHYLPC of OTG_GUSBCFG changed while the OTG_HS is on a bus");
            }
            self.gusbcfg = value;
        } else {
            if value & (HNPCAP | SRPCAP) != 0 {
                return unmodelled("HNP or SRP of the OTG (OTG_GUSBCFG)");
            }
            const KNOWN: u32 = FDMOD | FHMOD | TRDT | PHYSEL | TOCAL;
            known_check(value, KNOWN, "a reserved bit of OTG_GUSBCFG")?;
            // "Always 1 with read-only access" for PHYSEL.
            self.gusbcfg = value | PHYSEL;
        }
        self.mode_follow((old ^ value) & (FHMOD | FDMOD) != 0, cx)
    }

    fn gccfg_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let is_hs = self.variant.is_hs;
        if value & if is_hs { HS_DETECTION } else { DETECTION } != 0 {
            return unmodelled("battery charging detection of the OTG (OTG_GCCFG)");
        }
        // The detection's results are read-only.
        let kept = VBDEN | if is_hs { FORCEHOSTPD | VBVALOVEN | VBVALOVAL } else { PWRDWN };
        known_check(value, kept | 0b1111, "a reserved bit of OTG_GCCFG")?;
        self.gccfg = value & kept;
        self.vbus_follow(cx)
    }

    /// A write to OTG_GRSTCTL.
    fn reset_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & PSRST != 0 {
            return unmodelled("PSRST of OTG_GRSTCTL");
        }
        if value & FCRST != 0 && !self.host.is_on {
            return undefined("FCRST of OTG_GRSTCTL, which is of host mode, in device mode");
        }
        known_check(
            value,
            AHBIDL | FLUSHED | TXFFLSH | RXFFLSH | FCRST | CSRST,
            "a reserved bit of OTG_GRSTCTL",
        )?;
        if value & CSRST != 0 {
            self.soft_reset(cx)?;
            self.pend(CSRST, RESET_CLOCKS, cx);
            return Ok(());
        }
        if value & FCRST != 0 {
            self.host.frame_reset();
            self.pend(FCRST, RESET_CLOCKS, cx);
        }
        let busy = self.bus.busy;
        let which = (value & FLUSHED) >> FLUSHED.trailing_zeros();
        if value & TXFFLSH != 0 && self.host.is_on {
            self.host_flush(which)?;
        } else if value & TXFFLSH != 0 {
            let n = which as usize;
            if which != ALL_FIFOS && n >= self.variant.endpoints {
                return undefined("a flush of a transmit FIFO that the OTG has not");
            }
            let is_flushed = |fifo| which == ALL_FIFOS || fifo == n;
            if let Some((Way::In, busy)) = busy
                && is_flushed(self.ins[busy].fifo())
            {
                return undefined("a flush of a transmit FIFO of the OTG that it is sending from");
            }
            let flushed = self.transmit.iter_mut().enumerate().filter(|(n, _)| is_flushed(*n));
            flushed.for_each(|(_, fifo)| fifo.flush());
            let of_flushed = (0..self.ins.len()).filter(|&n| is_flushed(self.ins[n].fifo()));
            of_flushed.collect::<Vec<_>>().into_iter().for_each(|n| self.dma_fetch_drop(n));
            self.lacks_word = None;
        }
        if value & RXFFLSH != 0 {
            if let Some((Way::Out, _)) = busy {
                return undefined("a flush of the receive FIFO of the OTG as it receives");
            }
            self.host_receive_flushed()?;
            self.receive.flush();
        }
        let flushes = value & (TXFFLSH | RXFFLSH);
        if flushes != 0 {
            self.pend(flushes | value & FLUSHED, FLUSH_CLOCKS, cx);
        }
        Ok(())
    }

    /// Check TCTL in a `value` for OTG_DCTL. A device leaves a test mode only
    /// with its power (USB 2.0 section 7.1.20), or here with a detach.
    fn test_check(&self, value: u32) -> Result<(), PeripheralFault> {
        let (old, new) = (self.dctl & TCTL, value & TCTL);
        if new == old {
            return Ok(());
        }
        if !self.variant.is_hs {
            return unmodelled("a test mode of the OTG (TCTL of OTG_DCTL)");
        }
        if old != 0 && self.is_attached && value & SDIS == 0 {
            return undefined("a test mode of the OTG_HS (TCTL of OTG_DCTL) left while attached");
        }
        if new != 0 && test_mode(new >> TCTL.trailing_zeros()).is_none() {
            return unmodelled("Test_Force_Enable of the OTG_HS, or a reserved TCTL of OTG_DCTL");
        }
        if new != 0 && !self.is_at_high_speed() {
            return undefined("a test mode (TCTL of OTG_DCTL) on a bus that is not at high speed");
        }
        Ok(())
    }

    /// CSRST of OTG_GRSTCTL.
    fn soft_reset(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.test_check(self.dctl & SDIS)?;
        self.gotgctl = 0;
        self.gotgint = 0;
        self.gahbcfg = 0;
        // Section 73.14.5 has the OTG_HS keep more.
        let kept = if self.variant.is_hs { FDMOD | FHMOD | PHYLPC } else { 0 };
        self.gusbcfg = self.variant.gusbcfg | self.gusbcfg & kept;
        // ES0499 rev 12 section 2.25.5, as after a reset by RCC.
        self.gintsts = self.variant.gintsts;
        self.gintmsk = 0;
        self.cid = self.variant.cid;
        self.dcfg = RSVD_DCFG | self.dcfg & DSPD;
        self.dctl &= SDIS;
        (self.diepmsk, self.doepmsk, self.daintmsk, self.diepempmsk) = (0, 0, 0, 0);
        self.dvbus = [0x17D7, 0x5B8];
        self.pcgcctl = PCGCCTL_RESET | self.pcgcctl & (GATEHCLK | STPPCLK);
        self.ins = vec![Endpoint::default(); self.variant.endpoints];
        self.outs = vec![Endpoint::default(); self.variant.endpoints];
        self.receive = fifo::Receive::new(self.variant.grxfsiz);
        self.transmit = fifo::transmits(self.variant.endpoints);
        (self.naks_in, self.naks_out, self.is_out_nak_read) = (false, false, false);
        (self.setup_ends, self.is_status_out, self.lacks_word) = (false, false, None);
        self.dma = super::Dma::default();
        // Without FHMOD and FDMOD, the cable decides.
        let (is_host, mode_due) = match self.gusbcfg & (FDMOD | FHMOD) {
            0 => (self.is_cable_host(cx), None),
            _ => (self.host.is_on, self.host.mode_due),
        };
        self.host = self.host.reset(self.variant);
        (self.host.is_on, self.host.mode_due) = (is_host, mode_due);
        let super::BusState { is_resetting, is_high, is_reverted, .. } = self.bus;
        let heard = cx.time();
        // The PHY stays as it is.
        self.bus = super::BusState {
            heard,
            is_resetting,
            is_high,
            is_reverted,
            ..super::BusState::default()
        };
        self.vbus_follow(cx)
    }

    fn fifo_configure(&mut self, n: usize, value: u32) -> Result<(), PeripheralFault> {
        let is_empty = n != 0 || self.host.is_empty();
        let fifo = &mut self.transmit[n];
        if !fifo.is_empty() || !is_empty {
            return undefined("a write to the size of a transmit FIFO of the OTG with data in it");
        }
        fifo.config = value;
        Ok(())
    }

    fn dctl_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.test_check(value)?;
        if value & DSBESLRJCT != 0 {
            return unmodelled("link power management of the OTG (DSBESLRJCT of OTG_DCTL)");
        }
        let naks = CGONAK | SGONAK | CGINAK | SGINAK | GONSTS | GINSTS;
        known_check(value, POPRGDNE | naks | SDIS | RWUSIG | TCTL, "a reserved bit of OTG_DCTL")?;
        if value & CGINAK != 0 {
            self.naks_in = false;
        }
        if value & SGINAK != 0 {
            self.naks_in = true;
        }
        if value & CGONAK != 0 {
            (self.naks_out, self.is_out_nak_read) = (false, false);
        }
        if value & SGONAK != 0 && !self.naks_out {
            self.naks_out = true;
            self.receive.push(Entry::of(Status::GlobalNak, 0));
        }
        let old = std::mem::replace(&mut self.dctl, value & (POPRGDNE | SDIS | RWUSIG | TCTL));
        if value & !old & RWUSIG != 0 {
            if !self.is_attached || !self.is_suspended() {
                return undefined("RWUSIG of OTG_DCTL on a device that is not suspended");
            }
            if !self.is_clocked() {
                return undefined("RWUSIG of OTG_DCTL without the clock of the transceiver");
            }
            self.heard(cx.time());
        }
        self.attach(cx)
    }

    fn pcgcctl_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        known_check(
            value,
            PCGCCTL_RESET | PCGCCTL_STATUS | GATEHCLK | STPPCLK,
            "a reserved bit of OTG_PCGCCTL",
        )?;
        let is_in_use = self.is_attached && !self.is_suspended() || self.host.is_awake();
        if value & (STPPCLK | GATEHCLK) != 0 && is_in_use {
            return undefined("the clock of the OTG stopped (OTG_PCGCCTL) on a bus in use");
        }
        if value & STPPCLK != 0 && self.host.port.is_fast() {
            // TODO: measure on hardware what becomes of the bus.
            return unmodelled(
                "the clock of the OTG_HS's PHY stopped (STPPCLK of OTG_PCGCCTL) less than 4 ms \
                 after a host suspended a bus at high speed",
            );
        }
        self.pcgcctl = value & !PCGCCTL_STATUS;
        self.pending_follow(cx);
        Ok(())
    }

    // ---- endpoints ----

    fn endpoint_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (way, n, which) = endpoint_register(offset);
        if n >= self.variant.endpoints {
            return if which == reg::INT { Ok(()) } else { Err(self.names.no_model(offset)) };
        }
        match (which, way) {
            (0, _) => self.control_write(way, n, value, cx),
            (reg::INT, _) => {
                self.endpoint_mut(way, n).flags &= !value;
                Ok(())
            }
            (reg::TSIZ, _) => self.size_write(way, n, value),
            (reg::DTXFSTS, Way::In) => Ok(()),
            (reg::DMA, _) if self.variant.is_hs => {
                self.endpoint_mut(way, n).dma = value;
                Ok(())
            }
            _ => Err(self.names.no_model(offset)),
        }
    }

    /// A write to OTG_DIEPTSIZx or OTG_DOEPTSIZx.
    fn size_write(&mut self, way: Way, n: usize, value: u32) -> Result<(), PeripheralFault> {
        let masks = match (way, n) {
            (Way::In, 0) => [0, 0b11, 0x7F],
            (Way::Out, 0) => [0b11, 0b1, 0x7F],
            _ => [0b11, 0x3FF, 0x7_FFFF],
        };
        // Embassy sets the MCNT of the other endpoints in OTG_DIEPTSIZ0 too.
        let known = 0b11 << 29 | masks[1] << 19 | masks[2];
        known_check(value, known, "a reserved bit of OTG_DIEPTSIZx or OTG_DOEPTSIZx")?;
        let fifo = (way == Way::In).then(|| self.ins[n].fifo());
        let fifo = fifo.and_then(|fifo| self.transmit.get(fifo)).cloned();
        let has_dma = self.has_dma();
        let endpoint = self.endpoint_mut(way, n);
        // Section 72.6.3: "Once the endpoint is enabled, these fields are
        // read-only". Embassy gives a packet that the host did not collect to
        // the next frame so.
        // With the DMA endpoint 0 is enabled for a SETUP too, and a buffer for
        // data then takes the place of that one's: ST's HAL and TinyUSB do so.
        let is_for_setup = has_dma && way == Way::Out && n == 0 && endpoint.naks;
        let is_going_on = endpoint.is_enabled && !endpoint.is_stale && !is_for_setup;
        if is_going_on && !endpoint.is_isochronous() {
            return undefined("a write to the transfer size of an enabled endpoint of the OTG");
        }
        endpoint.size_set(value, masks, fifo.as_ref());
        endpoint.room = endpoint.bytes;
        Ok(())
    }

    /// A write to OTG_DIEPCTLx or OTG_DOEPCTLx.
    fn control_write(
        &mut self,
        way: Way,
        n: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & SNPM != 0 {
            return match way {
                Way::In => unmodelled("a reserved bit of OTG_DIEPCTLx"),
                Way::Out => unmodelled("Snoop mode of an endpoint of the OTG"),
            };
        }
        if value & (SNAK | CNAK) == SNAK | CNAK || value & SET_EVEN != 0 && value & SET_ODD != 0 {
            return undefined("a bit of an endpoint of the OTG set and cleared at once");
        }
        let fifo = if way == Way::In { TXFNUM } else { 0 };
        let endpoint = self.endpoint_mut(way, n);
        let old = *endpoint;
        endpoint.config = match (way, n) {
            (Way::In, 0) => value & (TXFNUM | 0b11),
            // Its MPSIZ is that of OTG_DIEPCTL0.
            (Way::Out, 0) => 0,
            _ => value & (fifo | EPTYP | USBAEP | MPSIZ),
        };
        // "The application can only set this bit, and the core clears it", of a
        // control endpoint.
        endpoint.stalls = value & STALL != 0 || n == 0 && old.stalls;
        if value & SET_ODD != 0 && way == Way::In && !endpoint.is_isochronous() {
            return undefined("SODDFRM of an IN endpoint of the OTG that is not isochronous");
        }
        if value & (SET_ODD | SET_EVEN) != 0 {
            endpoint.odd = value & SET_ODD != 0;
        }
        if value & SNAK != 0 {
            endpoint.naks = true;
            endpoint.flags |= if way == Way::In { INEPNE } else { 0 };
        }
        if value & CNAK != 0 {
            endpoint.naks = false;
            endpoint.is_opened_alone = !old.is_enabled && value & EPENA == 0;
            endpoint.flags &= if way == Way::In { !INEPNE } else { u32::MAX };
        }
        // EPENA is still 1 in what was read before a change to other bits.
        if value & EPENA != 0 && (!old.is_enabled || old.is_stale) {
            self.endpoint_enable(way, n, cx)?;
        }
        if value & EPDIS != 0 {
            self.endpoint_disable(way, n)?;
        }
        Ok(())
    }

    /// Start a transfer, by EPENA.
    fn endpoint_enable(&mut self, way: Way, n: usize, cx: &BusCx) -> Result<(), PeripheralFault> {
        let it = *self.endpoint(way, n);
        let most = it.most(n);
        if n != 0 && (it.config & USBAEP == 0 || most == 0) {
            return undefined("an endpoint of the OTG enabled without USBAEP or MPSIZ");
        }
        if n != 0 && it.config & EPTYP == 0 {
            return unmodelled("a control endpoint of the OTG other than endpoint 0");
        }
        if it.is_isochronous() {
            self.isochronous_check(way, &it)?;
        }
        fifo::receive_check(&self.receive, self.variant.words)?;
        if way == Way::In {
            self.fifo_check(n)?;
            self.dma_fifo_check(n)?;
            self.dma_fetch_drop(n);
            // Section 72.16.5: "If (sp > 0), then packet count[EPNUM] = x + 1.
            // Otherwise, packet count[EPNUM] = x".
            if it.packets != it.bytes.div_ceil(most).max(1) {
                return undefined("an IN transfer of the OTG whose PKTCNT does not fit XFRSIZ");
            }
        } else if n != 0 && it.packets == 0 {
            return undefined("an OUT transfer of the OTG with a PKTCNT of 0");
        }
        let cycle = cx.cycle;
        let endpoint = self.endpoint_mut(way, n);
        (endpoint.is_enabled, endpoint.is_stale) = (true, false);
        endpoint.sends_empty = way == Way::In && it.bytes == 0;
        (endpoint.room, endpoint.enabled_at) = (it.bytes, cycle);
        Ok(())
    }

    /// Check the packets of an isochronous transfer, which has one, or at high
    /// speed up to three in a microframe. "The application can only schedule
    /// data transfers one frame at a time" and "PKTCNT = MCNT" (RM0456 rev 7
    /// section 73.15.6).
    fn isochronous_check(&self, way: Way, it: &Endpoint) -> Result<(), PeripheralFault> {
        let count = if way == Way::In { it.count.max(1) } else { it.packets };
        if !self.bus.is_high && (it.packets > 1 || count > 1) {
            return unmodelled("more than one isochronous packet in a transfer of the OTG");
        }
        if it.packets > 3 {
            return undefined("more isochronous packets in a transfer than in a microframe");
        }
        if it.packets != count {
            return undefined("an isochronous transfer whose PKTCNT is not its MCNT");
        }
        Ok(())
    }

    /// Check the transmit FIFO of IN endpoint `n`.
    fn fifo_check(&self, n: usize) -> Result<(), PeripheralFault> {
        let which = self.ins[n].fifo();
        let Some(fifo) = self.transmit.get(which) else {
            return undefined("TXFNUM of an endpoint of the OTG beyond its FIFOs");
        };
        let is_active = |other: usize| other == 0 || self.ins[other].config & USBAEP != 0;
        let others = (0..self.variant.endpoints).filter(|&other| other != n && is_active(other));
        let others: Vec<_> = others.map(|other| self.ins[other].fifo()).collect();
        if others.contains(&which) {
            return undefined("two IN endpoints of the OTG with the same TXFNUM");
        }
        let others = others.iter().filter_map(|&other| self.transmit.get(other));
        let others = others.map(|other| other.config);
        fifo::transmit_check(fifo.config, &self.receive, self.variant.words, others)?;
        if !fifo.is_empty() {
            return undefined(
                "an IN transfer of the OTG with data of the last in its FIFO, without a flush",
            );
        }
        Ok(())
    }

    /// End a transfer, by EPDIS.
    fn endpoint_disable(&mut self, way: Way, n: usize) -> Result<(), PeripheralFault> {
        if way == Way::Out && n == 0 {
            // Section 72.15.49: "The application cannot disable control OUT
            // endpoint 0."
            return Ok(());
        }
        let is_busy = self.bus.busy == Some((way, n));
        let endpoint = self.endpoint_mut(way, n);
        if !endpoint.is_enabled {
            return undefined("EPDIS of an endpoint of the OTG that is not enabled");
        }
        if is_busy {
            endpoint.is_disabling = true;
        } else {
            endpoint.finish(EPDISD);
        }
        Ok(())
    }
}

/// The test mode that TCTL of OTG_DCTL or PTCTL of OTG_HPRT stands for.
pub fn test_mode(code: u32) -> Option<TestMode> {
    match code {
        0b001 => Some(TestMode::J),
        0b010 => Some(TestMode::K),
        0b011 => Some(TestMode::Se0Nak),
        0b100 => Some(TestMode::Packet),
        _ => None,
    }
}
