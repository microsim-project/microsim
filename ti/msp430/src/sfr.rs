//! The special function registers IE1, IE2, IFG1 and IFG2, which hold the
//! interrupt enables and flags of several peripherals. SLAU144K section
//! 1.4.4, SLAS735J tables 6 and 7.
//!
//! Each bit belongs to a peripheral, its owner, whose model gives it its
//! meaning: the WDT+'s interrupt enable WDTIE, or USCI_A0's receive flag
//! UCA0RXIFG. The registers are what the peripherals share, see [`Shared`],
//! so that an owner sets and reads its own bits there. A register with a
//! bit whose owner has no model faults when it is read or written, naming
//! the bit, as its value would be wrong. PORIFG and RSTIFG are the reset
//! logic's, which the SFRs set themselves.
//!
//! "SFRs must be accessed using byte instructions only", SLAU144K section
//! 1.4.4: a word access faults.
//!
//! A PUC resets the bits that SLAS735J marks rw-0 or rw-1, and only a POR
//! those marked rw-(0) or rw-(1): WDTIFG, PORIFG and RSTIFG. The power-on
//! values are the description's, PORIFG and OFIFG set, and UCA0TXIFG and
//! UCB0TXIFG.
//!
//! The bits are those of the MSP430G2x53 and MSP430G2x13, whose IE2 and
//! IFG2 hold USCI_A0's and USCI_B0's.

// TODO: check on an MSP430G2553 what the SFR bits that "are not physically
// present in the device" read as. The model reads them as 0, and ignores
// writes to them.

use microsim_chipdesc::Peripheral as Description;
use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

/// IE1's index among the SFRs, which is its address.
pub const IE1: usize = 0;
/// IE2's index among the SFRs, which is its address.
pub const IE2: usize = 1;
/// IFG1's index among the SFRs, which is its address.
pub const IFG1: usize = 2;
/// IFG2's index among the SFRs, which is its address.
pub const IFG2: usize = 3;

/// The names of the SFRs, by address.
const NAMES: [&str; 4] = ["IE1", "IE2", "IFG1", "IFG2"];

/// The bits of IFG1. SLAS735J table 7.
pub mod ifg1 {
    /// Set by a watchdog overflow in watchdog mode, or a security key
    /// violation.
    pub const WDTIFG: u8 = 0x01;
    /// Oscillator fault.
    pub const OFIFG: u8 = 0x02;
    /// Set on power-up.
    pub const PORIFG: u8 = 0x04;
    /// Set by a reset on RST/NMI.
    pub const RSTIFG: u8 = 0x08;
    /// Set by RST/NMI in NMI mode.
    pub const NMIIFG: u8 = 0x10;
}

/// What the peripherals of an MSP430G2xx share: the SFRs, by address.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Shared {
    pub sfr: [u8; 4],
}

impl Shared {
    /// The SFRs as the description's reset values give them, which are
    /// those after power-on.
    pub fn new(description: &Description) -> Result<Shared, String> {
        let mut sfr = [0; 4];
        for (value, name) in sfr.iter_mut().zip(NAMES) {
            let register = description.registers.iter().find(|r| r.name == name);
            let Some(register) = register else {
                return Err(format!("{} has no {name}", description.name));
            };
            if register.reset.defined != 0xFF {
                return Err(format!("{name} has bits that the reset does not define"));
            }
            *value = register.reset.value as u8;
        }
        Ok(Shared { sfr })
    }
}

/// The peripheral whose model gives a bit of the SFRs its meaning.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    Wdt,
    Bcs,
    Flash,
    UsciA0,
    UsciB0,
    /// The reset logic.
    Reset,
}

impl Owner {
    /// The owner that a peripheral of the description is, by its kind, if
    /// any.
    pub fn of(peripheral: &Description) -> Option<Owner> {
        match (&peripheral.kind[..], peripheral.n.as_deref()) {
            ("wdt_plus", _) => Some(Owner::Wdt),
            ("bcs_plus", _) => Some(Owner::Bcs),
            ("flash", _) => Some(Owner::Flash),
            ("usci_a", Some("0")) => Some(Owner::UsciA0),
            ("usci_b", Some("0")) => Some(Owner::UsciB0),
            _ => None,
        }
    }
}

/// A bit of the SFRs.
struct Bit {
    register: usize,
    mask: u8,
    owner: Owner,
    /// Only a POR resets it.
    por_only: bool,
    /// What a fault names it as while its owner has no model.
    what: &'static str,
}

/// The bits of the SFRs. SLAS735J tables 6 and 7.
const BITS: &[Bit] = &[
    Bit {
        register: IE1,
        mask: 0x01,
        owner: Owner::Wdt,
        por_only: false,
        what: "IE1.WDTIE, the WDT+'s interrupt enable",
    },
    Bit {
        register: IE1,
        mask: 0x02,
        owner: Owner::Bcs,
        por_only: false,
        what: "IE1.OFIE, the basic clock module's oscillator fault interrupt enable",
    },
    Bit {
        register: IE1,
        mask: 0x10,
        owner: Owner::Wdt,
        por_only: false,
        what: "IE1.NMIIE, the NMI's interrupt enable, which the WDT+ configures",
    },
    Bit {
        register: IE1,
        mask: 0x20,
        owner: Owner::Flash,
        por_only: false,
        what: "IE1.ACCVIE, the flash controller's access violation interrupt enable",
    },
    Bit {
        register: IE2,
        mask: 0x01,
        owner: Owner::UsciA0,
        por_only: false,
        what: "IE2.UCA0RXIE, USCI_A0's receive interrupt enable",
    },
    Bit {
        register: IE2,
        mask: 0x02,
        owner: Owner::UsciA0,
        por_only: false,
        what: "IE2.UCA0TXIE, USCI_A0's transmit interrupt enable",
    },
    Bit {
        register: IE2,
        mask: 0x04,
        owner: Owner::UsciB0,
        por_only: false,
        what: "IE2.UCB0RXIE, USCI_B0's receive interrupt enable",
    },
    Bit {
        register: IE2,
        mask: 0x08,
        owner: Owner::UsciB0,
        por_only: false,
        what: "IE2.UCB0TXIE, USCI_B0's transmit interrupt enable",
    },
    Bit {
        register: IFG1,
        mask: ifg1::WDTIFG,
        owner: Owner::Wdt,
        por_only: true,
        what: "IFG1.WDTIFG, the WDT+'s interrupt flag",
    },
    Bit {
        register: IFG1,
        mask: ifg1::OFIFG,
        owner: Owner::Bcs,
        por_only: false,
        what: "IFG1.OFIFG, the basic clock module's oscillator fault flag",
    },
    Bit {
        register: IFG1,
        mask: ifg1::PORIFG,
        owner: Owner::Reset,
        por_only: true,
        what: "IFG1.PORIFG, the power-on reset flag",
    },
    Bit {
        register: IFG1,
        mask: ifg1::RSTIFG,
        owner: Owner::Reset,
        por_only: true,
        what: "IFG1.RSTIFG, the external reset flag",
    },
    Bit {
        register: IFG1,
        mask: ifg1::NMIIFG,
        owner: Owner::Wdt,
        por_only: false,
        what: "IFG1.NMIIFG, the NMI's flag, which the WDT+ configures",
    },
    Bit {
        register: IFG2,
        mask: 0x01,
        owner: Owner::UsciA0,
        por_only: false,
        what: "IFG2.UCA0RXIFG, USCI_A0's receive interrupt flag",
    },
    Bit {
        register: IFG2,
        mask: 0x02,
        owner: Owner::UsciA0,
        por_only: false,
        what: "IFG2.UCA0TXIFG, USCI_A0's transmit interrupt flag",
    },
    Bit {
        register: IFG2,
        mask: 0x04,
        owner: Owner::UsciB0,
        por_only: false,
        what: "IFG2.UCB0RXIFG, USCI_B0's receive interrupt flag",
    },
    Bit {
        register: IFG2,
        mask: 0x08,
        owner: Owner::UsciB0,
        por_only: false,
        what: "IFG2.UCB0TXIFG, USCI_B0's transmit interrupt flag",
    },
];

/// The SFRs, on the bus at 0h to 3h.
#[derive(Clone, Debug)]
pub struct Sfr {
    /// For each register, the bits the chip has.
    present: [u8; 4],
    /// For each register, the bits that only a POR resets.
    por_only: [u8; 4],
    /// For each register, the first of its bits whose owner has no model.
    unmodelled: [Option<&'static str>; 4],
    /// The bits that only a POR resets, as they were when the SFRs were
    /// last polled: the chip puts back what the peripherals share before
    /// it resets them.
    kept: [u8; 4],
}

impl Sfr {
    /// The SFRs of a chip with the peripherals `present`, of which those in
    /// `modelled` have a model. The reset logic is always both.
    pub fn new(present: &[Owner], modelled: &[Owner]) -> Sfr {
        let mut sfr =
            Sfr { present: [0; 4], por_only: [0; 4], unmodelled: [None; 4], kept: [0; 4] };
        for bit in BITS {
            if bit.owner != Owner::Reset && !present.contains(&bit.owner) {
                continue;
            }
            sfr.present[bit.register] |= bit.mask;
            if bit.por_only {
                sfr.por_only[bit.register] |= bit.mask;
            }
            if bit.owner != Owner::Reset && !modelled.contains(&bit.owner) {
                sfr.unmodelled[bit.register].get_or_insert(bit.what);
            }
        }
        sfr
    }

    /// The register at `addr`, if the access may be made.
    fn check(&self, addr: u32, size: Size) -> Result<usize, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Undefined {
                what: "a word access to the SFRs, which SLAU144K section 1.4.4 says must be \
                       accessed with byte instructions",
            });
        }
        let register = addr as usize;
        match self.unmodelled.get(register) {
            None => Err(PeripheralFault::BadDataAddress { addr }),
            Some(&Some(what)) => Err(PeripheralFault::Unmodelled { what }),
            Some(None) => Ok(register),
        }
    }
}

impl MemoryMapped for Sfr {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let register = self.check(addr, size)?;
        Ok(u32::from(cx.shared::<Shared>().sfr[register] & self.present[register]))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let register = self.check(addr, size)?;
        cx.shared_mut::<Shared>().sfr[register] = value as u8 & self.present[register];
        Ok(())
    }
}

impl Peripheral for Sfr {
    fn poll(&mut self, cx: &mut BusCx) {
        let sfr = cx.shared::<Shared>().sfr;
        self.kept = std::array::from_fn(|register| sfr[register] & self.por_only[register]);
    }

    /// The chip has put the SFRs back to their power-on values. A PUC
    /// keeps the bits that only a POR resets, and the watchdog's sets
    /// WDTIFG.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let puc = match cause {
            Reset::PowerOn => false,
            Reset::Software | Reset::Watchdog => true,
            // SLAS735J table 7 marks PORIFG rw-(1), set by a POR, which a
            // reset on RST/NMI is, SLAU144K section 2.1, but says it is
            // "Set on VCC power-up".
            Reset::External => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reset on RST/NMI, after which SLAS735J table 7 leaves PORIFG open",
                });
            }
            Reset::WindowWatchdog => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a window watchdog's reset, which the chip has no window watchdog for",
                });
            }
        };
        if puc {
            let (kept, por_only) = (self.kept, self.por_only);
            let sfr = &mut cx.shared_mut::<Shared>().sfr;
            for register in 0..4 {
                sfr[register] = sfr[register] & !por_only[register] | kept[register];
            }
            if cause == Reset::Watchdog {
                sfr[IFG1] |= ifg1::WDTIFG;
            }
        }
        self.poll(cx);
        Ok(())
    }
}
