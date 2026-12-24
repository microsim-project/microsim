//! The special function registers IE1, IE2, IFG1 and IFG2, which hold the
//! interrupt enables and flags of several peripherals. SLAU144K section
//! 1.4.4, SLAS735J tables 6 and 7.
//!
//! Each bit belongs to a peripheral, its owner, whose model gives it its
//! meaning: the WDT+'s interrupt enable WDTIE, or USCI_A0's receive flag
//! UCA0RXIFG. The registers are what the peripherals share, see [`Shared`],
//! so that an owner sets and reads its own bits there. While an owner has
//! no model, a write that changes one of its bits faults, naming the bit.
//! Reads do not: an owner without a model never runs, as touching its
//! registers faults, so its flags keep the values a reset gives them.
//! PORIFG and RSTIFG are the reset logic's, which the SFRs set themselves:
//! a POR, at power-on or by RST/NMI, sets PORIFG, and one by RST/NMI sets
//! RSTIFG too (see [`crate::reset`]).
//!
//! A flag whose enable is set requests its owner's interrupt, which the
//! description numbers, and so does the flash controller's ACCVIFG, which
//! is in FCTL3. WDTIFG does only in the WDT+'s interval timer
//! mode, and is cleared as the core enters its handler then, SLAU144K
//! section 10.2.3. Entering the NMI's handler clears NMIIE, OFIE and
//! ACCVIE, section 2.2.1. GIE masks all but the NMI's, see
//! [`crate::chip`]. The SFRs keep when the core last entered each handler,
//! for [`crate::i2c`] to tell whether a request was taken.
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

use std::collections::BTreeSet;

use microsim_core::chip::oscillator::Pins;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::Time;
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::{Chip, Peripheral as Description};

use crate::bcs::Clocks;
use crate::port::Pin;
use crate::reset::Nmi;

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

/// The bits of IE1. SLAS735J table 6.
pub mod ie1 {
    pub const WDTIE: u8 = 0x01;
    pub const OFIE: u8 = 0x02;
    pub const NMIIE: u8 = 0x10;
    pub const ACCVIE: u8 = 0x20;
}

/// What the peripherals of an MSP430G2xx share: the SFRs, by address,
/// what decides whether their flags request an interrupt, and the clocks.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Shared {
    pub sfr: [u8; 4],
    /// The WDT+ is in interval timer mode, WDTTMSEL set.
    pub wdt_interval: bool,
    /// SMCLK and ACLK, see [`crate::bcs`].
    pub clocks: Clocks,
    /// The nets of XIN and XOUT, if the package has both, for LFXT1 to look
    /// for the crystal: see [`crate::bcs`].
    pub oscillator: Option<Pins>,
    /// P2SEL and P2SEL2 give P2.6 and P2.7 to XIN and XOUT, as after a PUC,
    /// and the port has let go of them: see [`crate::port`].
    pub xin: bool,
    /// The inputs of peripherals that the ports give pins to, named like
    /// `TA0.CCI1A`: see [`crate::port`].
    pub inputs: BTreeSet<String>,
    /// For each register, the bits that hold no defined value, which a read
    /// reports: see [`crate::i2c`].
    pub undefined: [u8; 4],
    /// USCI_B0 is in I2C mode, where UCB0RXIFG requests the transmit
    /// interrupt (SLAS735J table 5).
    pub i2c: bool,
    /// USCI_B0's I2C state change flags request its receive interrupt.
    pub i2c_state: bool,
    /// The flash controller's ACCVIFG, in FCTL3, which requests the NMI
    /// with ACCVIE set: see [`crate::flash`].
    pub accvifg: bool,
    /// The RST/NMI pin, if the package has it: see [`crate::reset`].
    pub rst: Option<Pin>,
    /// The NMI function of RST/NMI, if WDTCTL selects it: see
    /// [`crate::reset`].
    pub nmi: Option<Nmi>,
    /// When the core last entered each vector's handler: see
    /// [`crate::i2c`].
    pub entered: [Option<Time>; 32],
}

impl Shared {
    /// The flags at `masks` in IFG2, receive and transmit, as a module's
    /// engines have them: see [`crate::uart::flags`].
    pub fn flags(&self, (rx, tx): (u8, u8)) -> u8 {
        let ifg = self.sfr[IFG2];
        u8::from(ifg & rx != 0) | u8::from(ifg & tx != 0) << 1
    }

    /// Set the flags at `masks` in IFG2 to `flags`, as [`Shared::flags`]
    /// gives them.
    pub fn set_flags(&mut self, (rx, tx): (u8, u8), flags: u8) {
        let mut ifg = self.sfr[IFG2] & !(rx | tx);
        if flags & 1 != 0 {
            ifg |= rx;
        }
        if flags & 2 != 0 {
            ifg |= tx;
        }
        self.sfr[IFG2] = ifg;
    }

    /// The SFRs as the description's reset values give them, which are
    /// those after power-on, the clocks `clocks`, XIN and XOUT on the nets of
    /// `oscillator`, and RST/NMI on `rst`.
    pub fn new(
        description: &Description,
        clocks: Clocks,
        oscillator: Option<Pins>,
        rst: Option<Pin>,
    ) -> Result<Shared, String> {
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
        Ok(Shared {
            sfr,
            wdt_interval: false,
            clocks,
            oscillator,
            xin: true,
            inputs: BTreeSet::new(),
            undefined: [0; 4],
            i2c: false,
            i2c_state: false,
            accvifg: false,
            rst,
            nmi: None,
            entered: [None; 32],
        })
    }
}

/// The peripheral whose model gives a bit of the SFRs its meaning.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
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

/// A flag of the SFRs, with its enable, that requests an interrupt.
#[derive(Debug)]
struct Source {
    /// The register and mask of the enable.
    enable: (usize, u8),
    /// The register and mask of the flag.
    flag: (usize, u8),
    owner: Owner,
    /// The name of the owner's interrupt in its description.
    interrupt: &'static str,
    /// Only in the WDT+'s interval timer mode.
    interval: bool,
    /// The interrupt it requests instead in USCI_B0's I2C mode.
    i2c: Option<&'static str>,
}

/// The flags that request interrupts. SLAS735J tables 5 to 7.
const SOURCES: &[Source] = &[
    Source {
        enable: (IE1, ie1::WDTIE),
        flag: (IFG1, ifg1::WDTIFG),
        owner: Owner::Wdt,
        interrupt: "interval",
        interval: true,
        i2c: None,
    },
    Source {
        enable: (IE1, ie1::NMIIE),
        flag: (IFG1, ifg1::NMIIFG),
        owner: Owner::Wdt,
        interrupt: "nmi",
        interval: false,
        i2c: None,
    },
    Source {
        enable: (IE1, ie1::OFIE),
        flag: (IFG1, ifg1::OFIFG),
        owner: Owner::Bcs,
        interrupt: "oscillator_fault",
        interval: false,
        i2c: None,
    },
    Source {
        enable: (IE2, 0x01),
        flag: (IFG2, 0x01),
        owner: Owner::UsciA0,
        interrupt: "rx",
        interval: false,
        i2c: None,
    },
    Source {
        enable: (IE2, 0x02),
        flag: (IFG2, 0x02),
        owner: Owner::UsciA0,
        interrupt: "tx",
        interval: false,
        i2c: None,
    },
    Source {
        enable: (IE2, 0x04),
        flag: (IFG2, 0x04),
        owner: Owner::UsciB0,
        interrupt: "rx",
        interval: false,
        i2c: Some("tx"),
    },
    Source {
        enable: (IE2, 0x08),
        flag: (IFG2, 0x08),
        owner: Owner::UsciB0,
        interrupt: "tx",
        interval: false,
        i2c: None,
    },
];

/// The vector of the NMI, whose handler clears the NMI's enables. SLAU144K
/// section 2.2.1.
const NMI: u32 = 30;

/// The SFRs, on the bus at 0h to 3h.
#[derive(Clone, Debug)]
pub struct Sfr {
    /// For each register, the bits the chip has.
    present: [u8; 4],
    /// For each register, the bits that only a POR resets.
    por_only: [u8; 4],
    /// For each register, the bits whose owner has no model.
    unmodelled: [u8; 4],
    /// The flags of modelled owners that request interrupts, and their
    /// vectors.
    sources: Vec<(&'static Source, u32, Option<u32>)>,
    /// The vector of USCI_B0's I2C state change interrupt, if it is
    /// modelled.
    i2c_state: Option<u32>,
    /// The WDT+'s interval timer interrupt's vector, if it is modelled.
    wdt_interval: Option<u32>,
    /// The vector of the flash controller's access violation, if it is
    /// modelled.
    access_violation: Option<u32>,
    /// The SFRs as they were when last polled, as the chip puts back what
    /// the peripherals share before it resets them, and the interrupts they
    /// requested.
    seen: [u8; 4],
    /// The WDT+ was in interval timer mode when last polled.
    seen_interval: bool,
    lines: u64,
}

impl Sfr {
    /// The SFRs of `device`, whose peripherals of the owners `modelled` have
    /// models. The reset logic always has.
    pub fn new(device: &Chip, modelled: &[Owner]) -> Result<Sfr, String> {
        let mut present = vec![Owner::Reset];
        let mut vectors = Vec::new();
        for peripheral in &device.peripherals {
            let Some(owner) = Owner::of(peripheral) else { continue };
            present.push(owner);
            for interrupt in &peripheral.interrupts {
                vectors.push((owner, &interrupt.name[..], interrupt.number));
            }
        }
        let modelled = |owner| owner == Owner::Reset || modelled.contains(&owner);
        let mut sfr = Sfr {
            present: [0; 4],
            por_only: [0; 4],
            unmodelled: [0; 4],
            sources: Vec::new(),
            i2c_state: None,
            wdt_interval: None,
            access_violation: None,
            seen: [0; 4],
            seen_interval: false,
            lines: 0,
        };
        for bit in BITS.iter().filter(|bit| present.contains(&bit.owner)) {
            sfr.present[bit.register] |= bit.mask;
            if bit.por_only {
                sfr.por_only[bit.register] |= bit.mask;
            }
            if !modelled(bit.owner) {
                sfr.unmodelled[bit.register] |= bit.mask;
            }
        }
        let find = |owner: Owner, interrupt: &str| {
            let found = vectors.iter().find(|&&(o, name, _)| o == owner && name == interrupt);
            found
                .map(|&(_, _, vector)| vector)
                .ok_or(format!("the SFRs' {interrupt} has no interrupt"))
        };
        if modelled(Owner::UsciB0) {
            sfr.i2c_state = Some(find(Owner::UsciB0, "rx")?);
        }
        if modelled(Owner::Flash) {
            sfr.access_violation = Some(find(Owner::Flash, "access_violation")?);
        }
        for source in SOURCES.iter().filter(|source| modelled(source.owner)) {
            let i2c = source.i2c.map(|interrupt| find(source.owner, interrupt)).transpose()?;
            let vector = find(source.owner, source.interrupt)?;
            sfr.sources.push((source, vector, i2c));
            if source.interval {
                sfr.wdt_interval = Some(vector);
            }
        }
        Ok(sfr)
    }

    /// The register at `addr`, if the access may be made.
    fn register(addr: u32, size: Size) -> Result<usize, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Undefined {
                what: "a word access to the SFRs, which SLAU144K section 1.4.4 says must be \
                       accessed with byte instructions",
            });
        }
        match addr {
            0..4 => Ok(addr as usize),
            _ => Err(PeripheralFault::BadDataAddress { addr }),
        }
    }

    /// The fault for the first of `bits` of `register`.
    pub(crate) fn unmodelled(register: usize, bits: u8) -> Result<(), PeripheralFault> {
        match BITS.iter().find(|bit| bit.register == register && bit.mask & bits != 0) {
            Some(bit) => Err(PeripheralFault::Unmodelled { what: bit.what }),
            None => Ok(()),
        }
    }
}

impl MemoryMapped for Sfr {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let register = Sfr::register(addr, size)?;
        let shared = cx.shared::<Shared>();
        let value = shared.sfr[register] & self.present[register];
        if shared.undefined[register] & self.present[register] != 0 {
            cx.report(Finding::undefined_register(cx.time(), "an SFR's interrupt flag"));
        }
        Ok(u32::from(value))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let register = Sfr::register(addr, size)?;
        let value = value as u8 & self.present[register];
        let shared = cx.shared_mut::<Shared>();
        Sfr::unmodelled(register, (shared.sfr[register] ^ value) & self.unmodelled[register])?;
        let enabled = value & !shared.sfr[register];
        let unsettled = SOURCES.iter().any(|source| {
            source.enable.0 == register
                && enabled & source.enable.1 != 0
                && shared.undefined[source.flag.0] & source.flag.1 != 0
        });
        if unsettled {
            return Err(PeripheralFault::Unmodelled {
                what: "an interrupt enable set while its flag holds no defined value",
            });
        }
        shared.sfr[register] = value;
        shared.undefined[register] = 0;
        Ok(())
    }
}

impl Peripheral for Sfr {
    /// Take what the peripherals share as it is now, and the interrupts it
    /// requests.
    fn poll(&mut self, cx: &mut BusCx) {
        let shared = cx.shared::<Shared>();
        (self.seen, self.seen_interval) = (shared.sfr, shared.wdt_interval);
        let (sfr, wdt_interval) = (&self.seen, &self.seen_interval);
        let requests = |&&(source, _, _): &&(&Source, u32, Option<u32>)| {
            let (enable, flag) = (source.enable, source.flag);
            sfr[enable.0] & enable.1 != 0
                && sfr[flag.0] & flag.1 != 0
                && (!source.interval || *wdt_interval)
        };
        let vectors = self
            .sources
            .iter()
            .filter(requests)
            .map(|&(_, vector, i2c)| i2c.filter(|_| shared.i2c).unwrap_or(vector));
        let state = self.i2c_state.filter(|_| shared.i2c && shared.i2c_state);
        let accvie = sfr[IE1] & ie1::ACCVIE != 0;
        let violation = self.access_violation.filter(|_| accvie && shared.accvifg);
        let vectors = vectors.chain(state).chain(violation);
        self.lines = vectors.fold(0, |lines, vector| lines | 1 << vector);
    }

    fn interrupts(&self, _: u64) -> u64 {
        self.lines
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) {
        let time = cx.time();
        let shared = cx.shared_mut::<Shared>();
        if let Some(entered) = shared.entered.get_mut(vector as usize) {
            *entered = Some(time);
        }
        if vector == NMI {
            shared.sfr[IE1] &= !(ie1::NMIIE | ie1::OFIE | ie1::ACCVIE);
        }
        if self.wdt_interval == Some(vector) && shared.wdt_interval {
            shared.sfr[IFG1] &= !ifg1::WDTIFG;
        }
    }

    /// The chip has put the SFRs back to their power-on values. A PUC
    /// keeps the bits that only a POR resets, and the watchdog's sets
    /// WDTIFG.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let puc = match cause {
            Reset::PowerOn => false,
            Reset::Software | Reset::Watchdog => true,
            // A reset on RST/NMI is a POR, SLAU144K section 2.1, which sets
            // PORIFG: figure 2-4 has the POR set it, and SLAS735J table 7
            // marks it rw-(1), "set by POR", although the table says it is
            // "Set on VCC power-up". It clears WDTIFG and sets RSTIFG, as
            // the table says.
            Reset::External => {
                cx.shared_mut::<Shared>().sfr[IFG1] |= ifg1::RSTIFG;
                false
            }
            Reset::WindowWatchdog => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a window watchdog's reset, which the chip has no window watchdog for",
                });
            }
            Reset::OptionBytes => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reset to load option bytes, which the chip does not have",
                });
            }
            Reset::Standby | Reset::Shutdown => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a Standby or Shutdown mode, which the chip does not have",
                });
            }
            Reset::BrownOut => {
                return Err(PeripheralFault::Unmodelled { what: "a reset by a low supply" });
            }
            Reset::SoftwareBrownout | Reset::SoftwarePowerOn => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a software brownout or power-on reset, which the chip cannot have",
                });
            }
            _ => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reset by a cause that the chip does not have",
                });
            }
        };
        if puc {
            let (kept, por_only) = (self.seen, self.por_only);
            let sfr = &mut cx.shared_mut::<Shared>().sfr;
            for register in 0..4 {
                sfr[register] =
                    sfr[register] & !por_only[register] | kept[register] & por_only[register];
            }
            if cause == Reset::Watchdog {
                sfr[IFG1] |= ifg1::WDTIFG;
            }
        }
        self.poll(cx);
        Ok(())
    }
}
