//! The boot ROM's functions, which firmware calls to erase and program the
//! flash and to go into a low-power mode: UM11126 rev 2.8 chapters 9 and 14.
//!
//! NXP's ROM is not here. `rom/rom.c` of this crate stands in for it: code for
//! the core, which does what the manual says that the functions do, by the
//! flash controller's commands. It is at the addresses that NXP's `fsl_iap.c`
//! knows, and `rom/build.sh` builds it. How long it takes is not how long NXP's
//! takes, but for the times of the flash.
//!
//! That is the ROM of revision 1B. Revision 0A has other addresses, some of
//! which are only in `fsl_iap.c`, and no model. Neither has a call by a program
//! in Non-secure state, as the functions are at Secure addresses.
//!
//! `set_lowpower_mode`, which the library of chapter 14 calls, `fsl_power.c`,
//! is not in the manual. The stand-in has the NVIC enable the interrupts that
//! wake the chip, tells [`crate::power`] of the mode and waits for an interrupt
//! with SLEEPDEEP set. The library puts the interrupts back.
//!
//! It also has the code that sets TrustZone up by the preset of an image, which
//! [`crate::boot`] runs before the program.
//!
//! # What differs from the ROM
//!
//! `flash_init` does not set the wait states of the controller, and the size of
//! a sector is 0 in the configuration, as the manual has neither. Of several
//! errors in a call, which one it returns is a choice of this model.
//!
//! `ffr_cust_factory_page_write` does not set CMPA_PROG_IN_PROGRESS of the
//! CFPA, of which the manual has only the name. A read of an erased page of the
//! CFPA or CMPA is the error 133, "Blank page cannot be read".
//!
//! `ffr_infield_page_write` writes the scratch page of the CFPA, which the next
//! start makes the active one: see [`crate::pfr`]. It compares the version of
//! the page with that of the active one, and the error for a page that is not
//! newer is what the manual has as "CFPA page version is out of date".
//!
//! The functions turn FMCCR's prefetch off for each command and then back on,
//! as the controller needs it off. The manual does not say who does that, but
//! NXP's SDK turns it on at the start and leaves it on for the calls.
//!
//! # What is a fault
//!
//! - a call of a function without a model, which the fault names: the start of
//!   the boot loader, `ffr_deinit` and the two that read the key store, of
//!   whose layout the manual says little, and the functions of the boot
//!   loader's API and of the authentication of images, and
//!   `power_cycle_cpu_and_flash`
//! - deep sleep by SLEEPDEEP without `set_lowpower_mode`
//! - `ffr_cust_factory_page_write` with `seal_part`, which needs a SHA-256
//! - what the manual leaves open: an erase, a program or a verification of no
//!   bytes or of the protected flash region, a read that is not of whole words
//!   of 16 bytes, one of the CFPA or CMPA that leaves the page, and the
//!   properties that only NXP's SDK has
//! - a read of the rest of the ROM, which has the versions and the copyright
// TODO: measure on hardware:
// - that the key of the manual's example, 0x6B65666B, does not erase
// - whether the functions turn the prefetch off, and leave it so
// - the version of the flash driver and the sector size of flash_init
// - which error comes first, for each pair of wrong arguments
// - the calls that are left open above
// - what flash_erase and flash_program return for the protected flash region
//   (without a chip to lose, only by a wrong key)
// - whether ffr_infield_page_write takes a page with the version of the active
//   one, and what else of the page it checks
// - which page ffr_init picks of a ping and a pong page of the same version
// - what flash_verify_program returns for an erased page, and whether
//   flash_program checks that its pages are erased

use microsim_arm::mcu::Builder;
use microsim_arm::v8m;
use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_loader::{EM_ARM, elf_parse};

use crate::power::{self, LowPower};
use crate::{SECURE, Shared, security};

/// The stand-in, with a segment for each run of words that it has.
const IMAGE: &[u8] = include_bytes!("../rom/rom.elf");

/// Where the functions without a model are, a word for each.
const UNMODELLED: u32 = 0x0301_F000;

/// Where `set_lowpower_mode` of `rom/rom.c` hands the words of a mode over.
const LOW_POWER: u32 = 0x0301_F800;

/// The vector table of the code that sets TrustZone up by the preset of an
/// image, `preset_table` in `rom/rom.c`.
pub(crate) const PRESET: u32 = 0x1301_0100;

/// Their names, in the order of `rom/rom.h`.
const NAMES: [&str; 17] = [
    "the boot ROM's runBootloader",
    "the boot ROM's ffr_deinit",
    "the boot ROM's ffr_keystore_get_ac",
    "the boot ROM's ffr_keystore_get_kc",
    "the boot ROM's iap_api_init",
    "the boot ROM's iap_api_deinit",
    "the boot ROM's iap_api_execute",
    "the boot ROM's skboot_authenticate",
    "the boot ROM's handler of the Hash-Crypt interrupt",
    "a property of the boot ROM's flash_get_property that the manual does not list",
    "a call of the boot ROM's flash driver for no bytes",
    "a read by the boot ROM's flash driver of other than whole words of 16 bytes",
    "a call of the boot ROM's flash driver for the end of the flash, with the protected flash region,",
    "the seal_part of the boot ROM's ffr_cust_factory_page_write",
    "a read by the boot ROM of more than a page of the CFPA or CMPA",
    "the boot ROM's ffr_get_customer_infield_data without a page chosen by ffr_init",
    "the boot ROM's power_cycle_cpu_and_flash",
];

/// Put the functions in the memory of the chip, at their Secure addresses,
/// which firmware calls, and at the Non-secure ones. Returns where the latter
/// start, and their sizes.
pub(crate) fn add(builder: &mut Builder<v8m::Config>) -> Result<Vec<(u32, u32)>, String> {
    let segments = elf_parse(IMAGE, EM_ARM).map_err(|error| error.to_string())?;
    let mut memories = Vec::new();
    for (name, segment) in REGIONS.into_iter().zip(segments) {
        let addr = segment.addr;
        memories.push((addr & !SECURE, segment.data.len() as u32));
        builder.rom(name, addr & !SECURE, segment.data).alias(addr, name);
    }
    Ok(memories)
}

/// The memories of the segments, in their order.
const REGIONS: [&str; 8] = [
    "rom_tree",
    "rom_tree_drivers",
    "rom_tree_authentication",
    "rom_tree_power",
    "rom_flash_read",
    "rom_flash_driver",
    "rom_ffr_driver",
    "rom_code",
];

/// The rest of the ROM.
#[derive(Default)]
pub(crate) struct Rom {
    /// What `set_lowpower_mode` has handed over so far.
    low_power: [u32; power::WORDS],
}

impl MemoryMapped for Rom {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        security::check(addr, false, cx)?;
        let function = (addr & !SECURE).checked_sub(UNMODELLED);
        let name = function.and_then(|offset| NAMES.get(offset as usize / 4));
        Err(PeripheralFault::Unmodelled { what: name.copied().unwrap_or("the boot ROM") })
    }

    /// The words of a low-power mode, and one more once the chip is out of it.
    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        security::check(addr, true, cx)?;
        let refused = |what| PeripheralFault::Unmodelled { what };
        let word = (addr & !SECURE).checked_sub(LOW_POWER).map(|offset| offset as usize / 4);
        match word.filter(|&word| word <= power::WORDS) {
            None => return Err(refused("a write to the boot ROM")),
            Some(power::WORDS) => cx.shared_mut::<Shared>().low_power = None,
            Some(word) => {
                self.low_power[word] = value;
                if word == power::WORDS - 1 {
                    let low_power = LowPower::new(self.low_power).map_err(refused)?;
                    cx.shared_mut::<Shared>().low_power = Some(low_power);
                }
            }
        }
        Ok(())
    }
}

impl Peripheral for Rom {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        *self = Rom::default();
        Ok(())
    }

    /// "Power modes are controlled exclusively via a power API" (section
    /// 13.2.3).
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if mode.is_some() && cx.shared::<Shared>().low_power.is_none() {
            return Err(PeripheralFault::Unmodelled {
                what: "deep sleep (SCR SLEEPDEEP) without the boot ROM's set_lowpower_mode",
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `rom/rom.h` has the functions without a model as the numbers of
    /// [`NAMES`].
    #[test]
    fn the_names_are_those_of_the_header() {
        let header = include_str!("../rom/rom.h");
        let numbers = header.lines().filter_map(|line| {
            let (_, number) = line.strip_prefix("#define ")?.split_once(" UNMODELLED(")?;
            number.strip_suffix(')')?.parse::<usize>().ok()
        });
        assert!(numbers.eq(0..NAMES.len()));
    }

    /// `preset_table` is where the boot starts it.
    #[test]
    fn the_code_for_a_preset_is_first() {
        let segments = elf_parse(IMAGE, EM_ARM).unwrap();
        let code = segments.iter().find(|segment| segment.addr == PRESET).unwrap();
        let word = |at: usize| u32::from_le_bytes(code.data[at..at + 4].try_into().unwrap());
        assert_eq!(word(0), 0x3000_4000);
        assert!(word(4) & 1 == 1 && word(4) > PRESET);
    }

    #[test]
    fn each_segment_of_the_image_has_a_memory() {
        assert_eq!(elf_parse(IMAGE, EM_ARM).unwrap().len(), REGIONS.len());
    }
}
