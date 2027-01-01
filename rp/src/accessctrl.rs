//! The RP2350's ACCESSCTRL, which filters accesses on the bus: RP2350
//! datasheet section 10.6.
//!
//! It is as after reset, and stays so. Only CFGRESET has a model, with which
//! the boot ROM makes sure of that. [`Filter`] has what the registers hold
//! then, and applies it to the accesses of the Cortex-M33. A write "with the
//! upper 16 bits not equal to 0xacce" returns a bus fault.

use std::ops::RangeInclusive;

use microsim_core::chip::IoAccess;
use microsim_core::peripheral::{BusCx, Rights};
use microsim_core::{ComponentFault, PeripheralFault};
use microsim_desc::{Chip, Peripheral};

use crate::bus::{Block, Modelled, Refused};

const CFGRESET: u32 = 0x08;
/// "All ACCESSCTRL registers, except GPIO_NSMASK0 and GPIO_NSMASK1, require"
/// the password.
const GPIO_NSMASK0: u32 = 0x0C;
const GPIO_NSMASK1: u32 = 0x10;

const PASSWORD: u32 = 0xACCE;

/// The register the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] =
    &[Modelled { name: "CFGRESET", offset: CFGRESET, reset: Some(0) }];

pub(crate) struct Accessctrl;

impl Block for Accessctrl {
    fn password_check(&mut self, offset: u32, data: u32) -> Result<bool, Refused> {
        match matches!(offset, GPIO_NSMASK0 | GPIO_NSMASK1) || data >> 16 == PASSWORD {
            true => Ok(true),
            false => Err(Refused::BusError),
        }
    }

    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        // It clears itself (type SC in table 947).
        if offset == CFGRESET { Ok(0) } else { Err(Refused::NoModel) }
    }

    fn write(&mut self, offset: u32, _: u32, _: &mut BusCx) -> Result<(), Refused> {
        if offset == CFGRESET { Ok(()) } else { Err(Refused::NoModel) }
    }

    /// RESETS has no reset for it.
    fn reset(&mut self) {}
}

/// The bits of a register of ACCESSCTRL for a processor's accesses (section
/// 10.6.2): "The SU bit must be set, in addition to the SP bit", and the NSU
/// bit in addition to the NSP bit.
const NSU: u32 = 1 << 0;
const NSP: u32 = 1 << 1;
const SU: u32 = 1 << 2;
const SP: u32 = 1 << 3;
/// The bit that lets the DMA through, "in addition to the relevant
/// security/privilege bits".
const DMA: u32 = 1 << 6;

/// "Any bus endpoint not in any of the above lists defaults to Secure access
/// only" (section 10.6.2.1), and "Boot RAM is hardwired to permit Secure access
/// only" (section 4.3).
const SECURE: u32 = SP | SU | DMA;

/// What ACCESSCTRL lets through to the peripherals, as after reset.
#[derive(Clone, Debug)]
pub(crate) struct Filter {
    /// The registers of ACCESSCTRL itself.
    own: RangeInclusive<u32>,
    permissions: Vec<Permission>,
}

/// What a peripheral's register lets through to it.
#[derive(Clone, Debug)]
struct Permission {
    peripheral: String,
    range: RangeInclusive<u32>,
    access: u32,
}

impl Filter {
    /// The filter of `chip`, whose peripherals have `size` bytes each, but for
    /// those of `others`, each named after its peripheral.
    pub(crate) fn new(chip: &Chip, size: u32, others: &[(&str, RangeInclusive<u32>)]) -> Filter {
        let own = chip.peripheral("ACCESSCTRL").expect("the description has ACCESSCTRL");
        let range = |one: &Peripheral| {
            let base = one.base.expect("a peripheral has an address");
            base..=base + (size - 1)
        };
        // These two are not behind it.
        let behind = |one: &&Peripheral| !matches!(&one.kind[..], "sio" | "eppb" | "accessctrl");
        let peripherals = chip.peripherals.iter().filter(behind);
        let ranges = peripherals.map(|one| (&one.name[..], range(one)));
        let permissions = ranges
            .chain(others.iter().cloned())
            .map(|(name, range)| {
                let register = own.registers.iter().find(|one| one.name == register(name));
                let access = register.map_or(SECURE, |register| register.reset.value);
                Permission { peripheral: name.to_owned(), range, access }
            })
            .collect();
        Filter { own: range(own), permissions }
    }

    /// The addresses at which an access of the DMA is a bus error: "ACCESSCTRL
    /// forbids DMA access to the addressed region, irrespective of privilege"
    /// (section 12.6.7), for those of section 10.6.2.1 "with DMA access
    /// forbidden by default".
    ///
    /// ACCESSCTRL's own registers are "always fully readable by the
    /// processors", and "writes from the DMA, return a bus fault" (section
    /// 10.6). What a read by the DMA returns it does not say, and here that is
    /// a bus error too.
    pub(crate) fn dma_refused(&self) -> Vec<RangeInclusive<u32>> {
        let closed = self.permissions.iter().filter(|one| one.access & DMA == 0);
        closed.map(|one| one.range.clone()).chain([self.own.clone()]).collect()
    }

    /// The fault with which an access with these rights ends, if it is refused:
    /// "a bus error is returned directly from the bus fabric" (section 10.6.2).
    ///
    /// An access that is not Secure and privileged stops the run where what it
    /// does has no model.
    pub(crate) fn check(&self, access: IoAccess, rights: Rights) -> Result<(), ComponentFault> {
        let addr = access.addr();
        let refused = |peripheral: &str| {
            let fault = PeripheralFault::Refused { addr };
            Err(ComponentFault::Peripheral { peripheral: peripheral.to_owned(), fault })
        };
        let unmodelled = |what| Err(ComponentFault::Unmodelled { what });
        let writes = !matches!(access, IoAccess::Read(..));
        match addr {
            // MAINT_NONSEC and NO_UNTRANSLATED_NONSEC (table 450).
            0x1800_0000..=0x1FFF_FFFF if !rights.secure => return refused("XIP"),
            0xD000_0000..=0xDFFF_FFFF if !rights.secure => {
                return unmodelled("an access of Non-secure code to the SIO");
            }
            0xE000_0000.. => {
                return unmodelled("an access to the EPPB of code not Secure and privileged");
            }
            // They "are always fully readable by the processors in any security
            // or privilege state", and "Unprivileged writes" "return a bus
            // fault".
            _ if writes && self.own.contains(&addr) => {
                return match rights {
                    Rights { privileged: false, .. } => refused("ACCESSCTRL"),
                    Rights { secure: false, .. } => {
                        unmodelled("a write of Non-secure code to ACCESSCTRL")
                    }
                    _ => Ok(()),
                };
            }
            _ => {}
        }
        let needs = match (rights.secure, rights.privileged) {
            (true, true) => SP,
            (true, false) => SP | SU,
            (false, true) => NSP,
            (false, false) => NSP | NSU,
        };
        match self.permissions.iter().find(|one| one.range.contains(&addr)) {
            Some(one) if one.access & needs != needs => refused(&one.peripheral),
            _ => Ok(()),
        }
    }
}

/// The name of the register for the peripheral `name`.
fn register(name: &str) -> &str {
    match name {
        "HSTX_CTRL" | "HSTX_FIFO" => "HSTX",
        "IO_QSPI" => "IO_BANK1",
        "QMI" => "XIP_QMI",
        "USBCTRL_REGS" | "USBCTRL_DPRAM" => "USBCTRL",
        name => name,
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::peripheral::Size;

    use super::*;
    use crate::rp2350::device;

    const SIZE: u32 = 0x4000;
    const SECURE: Rights = Rights::ALL;
    const SECURE_USER: Rights = Rights { privileged: false, ..Rights::ALL };
    const NON_SECURE: Rights = Rights { secure: false, ..Rights::ALL };
    const NON_SECURE_USER: Rights = Rights { secure: false, privileged: false };
    const ALL: [Rights; 4] = [SECURE, SECURE_USER, NON_SECURE, NON_SECURE_USER];

    fn filter() -> Filter {
        Filter::new(device(), SIZE, &[("OTHER", 0x4014_0000..=0x4014_3FFF)])
    }

    fn is_refusal(fault: &ComponentFault) -> bool {
        matches!(fault, ComponentFault::Peripheral { fault: PeripheralFault::Refused { .. }, .. })
    }

    /// For which of [`ALL`] a read of `addr` goes through. The others are bus
    /// errors.
    fn readers(addr: u32) -> [bool; 4] {
        ALL.map(|rights| match filter().check(IoAccess::Read(addr, Size::Word), rights) {
            Ok(()) => true,
            Err(fault) => {
                assert!(is_refusal(&fault), "{fault:?}");
                false
            }
        })
    }

    /// Tables 963 to 1004, the registers after reset: 0xFF for SYSINFO, 0xFC
    /// for TIMER0, IO_QSPI as IO_BANK1 and USBCTRL, and 0xB8 for CLOCKS and the
    /// QMI as XIP_QMI. Section 10.6.2.1: "Any bus endpoint not in any of the
    /// above lists defaults to Secure access only".
    #[test]
    fn each_peripheral_has_the_permissions_of_its_register() {
        for (addr, expected) in [
            (0x4000_0000, [true; 4]),
            (0x400B_0000, [true, true, false, false]),
            (0x4003_0000, [true, true, false, false]),
            (0x5011_0000, [true, true, false, false]),
            (0x4001_0000, [true, false, false, false]),
            (0x4001_3FFC, [true, false, false, false]),
            (0x400D_0000, [true, false, false, false]),
            (0x4014_0000, [true, true, false, false]),
        ] {
            assert_eq!(readers(addr), expected, "{addr:#x}");
        }
    }

    /// Section 10.6: ACCESSCTRL's registers "are always fully readable by the
    /// processors in any security or privilege state", and "Unprivileged
    /// writes, and writes from the DMA, return a bus fault".
    #[test]
    fn everyone_reads_accessctrl_and_privileged_code_writes_it() {
        let addr = 0x4006_0008;
        assert_eq!(readers(addr), [true; 4]);
        let what = "a write of Non-secure code to ACCESSCTRL";
        let unmodelled = Err(ComponentFault::Unmodelled { what });
        let write = |rights| filter().check(IoAccess::Write(addr, Size::Word, 0), rights);
        assert_eq!([write(SECURE), write(NON_SECURE)], [Ok(()), unmodelled]);
        for rights in [SECURE_USER, NON_SECURE_USER] {
            assert!(is_refusal(&write(rights).unwrap_err()));
        }
    }

    /// Table 450: MAINT_NONSEC and NO_UNTRANSLATED_NONSEC of XIP_CTRL keep
    /// Non-secure code out after reset.
    #[test]
    fn the_cache_maintenance_and_the_untranslated_flash_are_for_secure_code() {
        for addr in [0x1800_0000, 0x1C00_0000] {
            assert_eq!(readers(addr), [true, true, false, false], "{addr:#x}");
        }
    }

    #[test]
    fn what_has_no_model_for_less_than_every_right_stops_the_run() {
        let what = "an access to the EPPB of code not Secure and privileged";
        for rights in [SECURE_USER, NON_SECURE, NON_SECURE_USER] {
            let found = filter().check(IoAccess::Read(0xE008_0000, Size::Word), rights);
            assert_eq!(found, Err(ComponentFault::Unmodelled { what }));
        }
    }
}
