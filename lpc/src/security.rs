//! The secure AHB controller: UM11126 rev 2.8 sections 46.3.3 and 46.4.
//!
//! Each peripheral and each part of a memory has a rule, which is one of four
//! levels: Secure or not, and privileged or not. Once
//! `ENABLE_SECURE_CHECKING` is on, an access of another level is a violation:
//!
//! - a CPU's has the level of the code that makes it. CPU1, which has no
//!   Security Extension, has the one that `MASTER_SEC_LEVEL` gives it
//! - a DMA's or USB0's has that of `MASTER_SEC_LEVEL`
//!
//! In tier mode, data may also be at a lower level than the access. The
//! privilege counts only with `ENABLE_S_PRIV_CHECK` or `ENABLE_NS_PRIV_CHECK`,
//! for the Security state that it names.
//!
//! A violation is a bus error: a precise BusFault for a CPU's load or store. It
//! is kept in the registers of the AHB port it happened at, and requests the
//! interrupt SEC_VIO while the port's flag in `SEC_VIO_INFO_VALID` is set.
//!
//! The registers take writes of Secure privileged code alone. Any other write
//! is a violation, and a Non-secure one also requests the interrupt HYPERVISOR,
//! once (section 46.4.80).
//!
//! The fields of `MISC_CTRL_REG` that differ from those of `MISC_CTRL_DP_REG`
//! have their restrictive value, and if `WRITE_LOCK` does, both registers and
//! the rules are locked.
//!
//! A rule of 0 for a whole memory or APB bridge leaves the decision to those of
//! its parts, as in NXP's examples. Any other goes before them.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - a fetch that a rule refuses
//! - a violation that does not abort, with `DISABLE_VIOLATION_ABORT`, and one
//!   while the two registers differ in that field
//! - turning the IDAU off with `IDAU_ALL_NS`, and the locks of the CPUs'
//!   registers in `CPU0_LOCK_REG` and `CPU1_LOCK_REG`
//! - a level in `MASTER_SEC_LEVEL` that `MASTER_SEC_ANTI_POL_REG` does not have
//!   the inverse of, for a master that is used while the checking is on, or for
//!   CPU1 as soon as both are
//! - CPU1 as a Secure master, and a DMA or USB0 as one at an address with bit
//!   28 clear. A Secure master "must output the address with AHB address bit 28
//!   to be 1" (section 46.3.3.3)
//! - a bus master's access to these registers, a read of them that is not
//!   Secure and privileged but that `SEC_CTRL_AHB_SEC_CTRL_MEM_RULE` admits,
//!   and one that is not Secure and privileged while the checking is off. Their
//!   mirrors at 0x400A_D000 to 0x400A_FFFF have nothing
//! - what the manual reserves, but for the bits between the rules
//!
//! USB1 is not in the manual's list of masters. Every memory takes its
//! accesses.
// TODO: measure on hardware:
// - whether a rule of 0 for a whole memory leaves it to those of its parts
// - what an access without an abort reads, and whether its write is made
// - whether the addresses of violations have bit 28, as here
// - how long the interrupt HYPERVISOR is requested: here 32 cycles
// - what the bits between the rules read as: here 0
// - what a Non-secure master's access to an address with bit 28 set does: here
//   it is as any other of its level

use std::sync::Arc;

use microsim_core::peripheral::{
    Allowed, Block as Blocks, BusCx, MemoryMapped, MemoryRequest, Partition, Peripheral, Reset,
    Rights, Size, WaitFor,
};
use microsim_core::{Lines, PeripheralFault};
use microsim_desc::Chip;

use crate::bus::{Block, Modelled, Refused, Requests};
use crate::cpu1::CPU1;
use crate::{SECURE, Shared};

const MEM_RULE: u32 = 0x150;
const RULES_END: u32 = 0x174;
const VIO_ADDR: u32 = 0xE00;
const VIO_MISC_INFO: u32 = 0xE80;
const VIO_INFO_VALID: u32 = 0xF00;
const GPIO_MASK0: u32 = 0xF80;
const GPIO_MASK1: u32 = 0xF84;
const CPU_INT_MASK0: u32 = 0xF90;
const CPU_INT_MASK1: u32 = 0xF94;
const MASK_LOCK: u32 = 0xFBC;
const SEC_LEVEL: u32 = 0xFD0;
const ANTI_POL: u32 = 0xFD4;
const CPU0_LOCK: u32 = 0xFEC;
const CPU1_LOCK: u32 = 0xFF0;
const MISC_CTRL_DP: u32 = 0xFF8;
const MISC_CTRL: u32 = 0xFFC;

/// The values after reset of the registers whose fields are 0x2 while they
/// restrict nothing and lock nothing. Table 873 has 0 for them, against the
/// tables of their fields and NXP's SVD.
const CONTROL_RESET: u32 = 0xAAAA;
const LOCKS_RESET: u32 = 0xAAA;
const SEC_LEVEL_RESET: u32 = 0x8000_0000;
const ANTI_POL_RESET: u32 = 0xBFFF_FFFF;
const CPU_LOCKS_RESET: [u32; 2] = [0x8000_02AA, 0x8000_000A];

/// The fields of `MISC_CTRL_REG` and `MISC_CTRL_DP_REG` (table 950), of two
/// bits, by their first.
const WRITE_LOCK: u32 = 0;
const SECURE_CHECKING: u32 = 2;
const S_PRIV_CHECK: u32 = 4;
const NS_PRIV_CHECK: u32 = 6;
const VIOLATION_ABORT: u32 = 8;
const SIMPLE_STRICT: u32 = 10;
const SMART_STRICT: u32 = 12;
const IDAU_ALL_NS: u32 = 14;

/// The value of a field that leaves a register open to writes.
const OPEN: u32 = 2;
/// Where the field is that locks the register it is in.
const LOCK: u32 = 30;

/// Whether the value `control` of `MISC_CTRL_REG` or its duplicate locks both.
pub(crate) fn is_write_locked(control: u32) -> bool {
    field(control, WRITE_LOCK) != OPEN
}

/// Whether the value `control` of one of them has the accesses checked.
pub(crate) fn is_checking(control: u32) -> bool {
    field(control, SECURE_CHECKING) != OPEN
}

pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "SEC_CTRL_FLASH_ROM_SLAVE_RULE", offset: 0x00, reset: Some(0) },
    Modelled { name: "SEC_CTRL_FLASH_MEM_RULE0", offset: 0x10, reset: Some(0) },
    Modelled { name: "SEC_CTRL_FLASH_MEM_RULE1", offset: 0x14, reset: Some(0) },
    Modelled { name: "SEC_CTRL_FLASH_MEM_RULE2", offset: 0x18, reset: Some(0) },
    Modelled { name: "SEC_CTRL_ROM_MEM_RULE0", offset: 0x20, reset: Some(0) },
    Modelled { name: "SEC_CTRL_ROM_MEM_RULE1", offset: 0x24, reset: Some(0) },
    Modelled { name: "SEC_CTRL_ROM_MEM_RULE2", offset: 0x28, reset: Some(0) },
    Modelled { name: "SEC_CTRL_ROM_MEM_RULE3", offset: 0x2C, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAMX_SLAVE_RULE", offset: 0x30, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAMX_MEM_RULE0", offset: 0x40, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM0_SLAVE_RULE", offset: 0x50, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM0_MEM_RULE0", offset: 0x60, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM0_MEM_RULE1", offset: 0x64, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM1_SLAVE_RULE", offset: 0x70, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM1_MEM_RULE0", offset: 0x80, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM1_MEM_RULE1", offset: 0x84, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM2_SLAVE_RULE", offset: 0x90, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM2_MEM_RULE0", offset: 0xA0, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM2_MEM_RULE1", offset: 0xA4, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM3_SLAVE_RULE", offset: 0xB0, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM3_MEM_RULE0", offset: 0xC0, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM3_MEM_RULE1", offset: 0xC4, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM4_SLAVE_RULE", offset: 0xD0, reset: Some(0) },
    Modelled { name: "SEC_CTRL_RAM4_MEM_RULE0", offset: 0xE0, reset: Some(0) },
    Modelled { name: "SEC_CTRL_APB_BRIDGE_SLAVE_RULE", offset: 0xF0, reset: Some(0) },
    Modelled { name: "SEC_CTRL_APB_BRIDGE0_MEM_CTRL0", offset: 0x100, reset: Some(0) },
    Modelled { name: "SEC_CTRL_APB_BRIDGE0_MEM_CTRL1", offset: 0x104, reset: Some(0) },
    Modelled { name: "SEC_CTRL_APB_BRIDGE0_MEM_CTRL2", offset: 0x108, reset: Some(0) },
    Modelled { name: "SEC_CTRL_APB_BRIDGE1_MEM_CTRL0", offset: 0x110, reset: Some(0) },
    Modelled { name: "SEC_CTRL_APB_BRIDGE1_MEM_CTRL1", offset: 0x114, reset: Some(0) },
    Modelled { name: "SEC_CTRL_APB_BRIDGE1_MEM_CTRL2", offset: 0x118, reset: Some(0) },
    Modelled { name: "SEC_CTRL_APB_BRIDGE1_MEM_CTRL3", offset: 0x11C, reset: Some(0) },
    Modelled { name: "SEC_CTRL_AHB_LAYER8_SLAVE0_RULE", offset: 0x120, reset: Some(0) },
    Modelled { name: "SEC_CTRL_AHB_LAYER8_SLAVE1_RULE", offset: 0x124, reset: Some(0) },
    Modelled { name: "SEC_CTRL_AHB_LAYER9_SLAVE0_RULE", offset: 0x130, reset: Some(0) },
    Modelled { name: "SEC_CTRL_AHB_LAYER9_SLAVE1_RULE", offset: 0x134, reset: Some(0) },
    Modelled { name: "SEC_CTRL_AHB_LAYER10_SLAVE0_RULE", offset: 0x140, reset: Some(0) },
    Modelled { name: "SEC_CTRL_AHB_LAYER10_SLAVE1_RULE", offset: 0x144, reset: Some(0) },
    Modelled { name: "SEC_CTRL_AHB_SEC_CTRL_MEM_RULE", offset: 0x150, reset: Some(0) },
    Modelled { name: "SEC_CTRL_USB_HS_SLAVE_RULE", offset: 0x160, reset: Some(0) },
    Modelled { name: "SEC_CTRL_USB_HS_MEM_RULE", offset: 0x170, reset: Some(0) },
    Modelled { name: "SEC_VIO_ADDR0", offset: 0xE00, reset: Some(0) },
    Modelled { name: "SEC_VIO_ADDR1", offset: 0xE04, reset: Some(0) },
    Modelled { name: "SEC_VIO_ADDR2", offset: 0xE08, reset: Some(0) },
    Modelled { name: "SEC_VIO_ADDR3", offset: 0xE0C, reset: Some(0) },
    Modelled { name: "SEC_VIO_ADDR4", offset: 0xE10, reset: Some(0) },
    Modelled { name: "SEC_VIO_ADDR5", offset: 0xE14, reset: Some(0) },
    Modelled { name: "SEC_VIO_ADDR6", offset: 0xE18, reset: Some(0) },
    Modelled { name: "SEC_VIO_ADDR7", offset: 0xE1C, reset: Some(0) },
    Modelled { name: "SEC_VIO_ADDR8", offset: 0xE20, reset: Some(0) },
    Modelled { name: "SEC_VIO_ADDR9", offset: 0xE24, reset: Some(0) },
    Modelled { name: "SEC_VIO_ADDR10", offset: 0xE28, reset: Some(0) },
    Modelled { name: "SEC_VIO_ADDR11", offset: 0xE2C, reset: Some(0) },
    Modelled { name: "SEC_VIO_MISC_INFO0", offset: 0xE80, reset: Some(0) },
    Modelled { name: "SEC_VIO_MISC_INFO1", offset: 0xE84, reset: Some(0) },
    Modelled { name: "SEC_VIO_MISC_INFO2", offset: 0xE88, reset: Some(0) },
    Modelled { name: "SEC_VIO_MISC_INFO3", offset: 0xE8C, reset: Some(0) },
    Modelled { name: "SEC_VIO_MISC_INFO4", offset: 0xE90, reset: Some(0) },
    Modelled { name: "SEC_VIO_MISC_INFO5", offset: 0xE94, reset: Some(0) },
    Modelled { name: "SEC_VIO_MISC_INFO6", offset: 0xE98, reset: Some(0) },
    Modelled { name: "SEC_VIO_MISC_INFO7", offset: 0xE9C, reset: Some(0) },
    Modelled { name: "SEC_VIO_MISC_INFO8", offset: 0xEA0, reset: Some(0) },
    Modelled { name: "SEC_VIO_MISC_INFO9", offset: 0xEA4, reset: Some(0) },
    Modelled { name: "SEC_VIO_MISC_INFO10", offset: 0xEA8, reset: Some(0) },
    Modelled { name: "SEC_VIO_MISC_INFO11", offset: 0xEAC, reset: Some(0) },
    Modelled { name: "SEC_VIO_INFO_VALID", offset: 0xF00, reset: Some(0) },
    Modelled { name: "SEC_GPIO_MASK0", offset: 0xF80, reset: Some(!0) },
    Modelled { name: "SEC_GPIO_MASK1", offset: 0xF84, reset: Some(!0) },
    Modelled { name: "SEC_CPU_INT_MASK0", offset: 0xF90, reset: Some(!0) },
    Modelled { name: "SEC_CPU_INT_MASK1", offset: 0xF94, reset: Some(!0) },
    Modelled { name: "SEC_MASK_LOCK", offset: MASK_LOCK, reset: Some(LOCKS_RESET) },
    Modelled { name: "MASTER_SEC_LEVEL", offset: SEC_LEVEL, reset: Some(SEC_LEVEL_RESET) },
    Modelled { name: "MASTER_SEC_ANTI_POL_REG", offset: ANTI_POL, reset: Some(ANTI_POL_RESET) },
    Modelled { name: "CPU0_LOCK_REG", offset: CPU0_LOCK, reset: Some(CPU_LOCKS_RESET[0]) },
    Modelled { name: "CPU1_LOCK_REG", offset: CPU1_LOCK, reset: Some(CPU_LOCKS_RESET[1]) },
    Modelled { name: "MISC_CTRL_DP_REG", offset: MISC_CTRL_DP, reset: Some(CONTROL_RESET) },
    Modelled { name: "MISC_CTRL_REG", offset: MISC_CTRL, reset: Some(CONTROL_RESET) },
];

/// The CPU interrupts that `SEC_CPU_INT_MASK0` and `1` have a bit for.
const INTERRUPTS: u32 = 60;

/// A CPU's code bus has the addresses below this one, and its system bus the
/// others.
const SYSTEM_BUS: u32 = 0x2000_0000;

const PORTS: usize = 12;

fn field(value: u32, shift: u32) -> u32 {
    value >> shift & 3
}

/// The two bits of a rule or a level.
fn bits(rights: Rights) -> u32 {
    u32::from(rights.secure) << 1 | u32::from(rights.privileged)
}

fn level(bits: u32) -> Rights {
    Rights { secure: bits & 2 != 0, privileged: bits & 1 != 0 }
}

/// A bus master but for the CPUs, by the first bit of its level in
/// `MASTER_SEC_LEVEL`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Master {
    Usb0 = 8,
    Dma0 = 10,
    Hash = 20,
    Dma1 = 24,
}

impl Master {
    /// Its number in the information on a violation (table 927).
    fn number(self) -> u32 {
        match self {
            Master::Usb0 => 4,
            Master::Dma0 => 5,
            Master::Hash => 10,
            Master::Dma1 => 12,
        }
    }
}

/// Why a bus master's access is not made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Denied {
    BusError,
    Unmodelled(&'static str),
}

/// Where a rule is: in the register at this offset, from this bit on.
type At = (u32, u32);

/// A memory with rules for its parts: its name in the description, its port,
/// the rule for all of it, the offset of the first register of those for its
/// parts, and how many parts of how many bytes there are.
struct Parts(&'static str, usize, At, u32, u32, u32);

/// Tables 868, 874 to 897, 913 and 914.
const MEMORIES: &[Parts] = &[
    Parts("flash", 0, (0x00, 0), 0x10, 20, 0x8000),
    Parts("rom", 0, (0x00, 4), 0x20, 32, 0x1000),
    Parts("sramx", 1, (0x30, 0), 0x40, 8, 0x1000),
    Parts("sram0", 2, (0x50, 0), 0x60, 16, 0x1000),
    Parts("sram1", 3, (0x70, 0), 0x80, 16, 0x1000),
    Parts("sram2", 4, (0x90, 0), 0xA0, 16, 0x1000),
    Parts("sram3", 5, (0xB0, 0), 0xC0, 16, 0x1000),
    Parts("sram4", 6, (0xD0, 0), 0xE0, 4, 0x1000),
    Parts("usb_sram", 11, (0x160, 0), 0x170, 4, 0x1000),
];

/// The rules for all of an APB bridge (table 898).
const BRIDGE0: Option<At> = Some((0xF0, 0));
const BRIDGE1: Option<At> = Some((0xF0, 4));

/// A peripheral by its name in the description, with its port, the rule for the
/// whole of its bridge if it is on one, and its own.
struct Slave(&'static str, usize, Option<At>, At);

/// Tables 899 to 911. What the manual calls GPIO1 is the secure GPIO.
const SLAVES: &[Slave] = &[
    Slave("SYSCON", 7, BRIDGE0, (0x100, 0)),
    Slave("IOCON", 7, BRIDGE0, (0x100, 4)),
    Slave("GINT0", 7, BRIDGE0, (0x100, 8)),
    Slave("GINT1", 7, BRIDGE0, (0x100, 12)),
    Slave("PINT", 7, BRIDGE0, (0x100, 16)),
    Slave("SECPINT", 7, BRIDGE0, (0x100, 20)),
    Slave("INPUTMUX", 7, BRIDGE0, (0x100, 24)),
    Slave("CTIMER0", 7, BRIDGE0, (0x104, 0)),
    Slave("CTIMER1", 7, BRIDGE0, (0x104, 4)),
    Slave("WWDT", 7, BRIDGE0, (0x104, 16)),
    Slave("MRT0", 7, BRIDGE0, (0x104, 20)),
    Slave("UTICK0", 7, BRIDGE0, (0x104, 24)),
    Slave("ANACTRL", 7, BRIDGE0, (0x108, 12)),
    Slave("PMC", 7, BRIDGE1, (0x110, 0)),
    Slave("SYSCTL", 7, BRIDGE1, (0x110, 12)),
    Slave("CTIMER2", 7, BRIDGE1, (0x114, 0)),
    Slave("CTIMER3", 7, BRIDGE1, (0x114, 4)),
    Slave("CTIMER4", 7, BRIDGE1, (0x114, 8)),
    Slave("RTC", 7, BRIDGE1, (0x114, 16)),
    Slave("OSTIMER", 7, BRIDGE1, (0x114, 20)),
    Slave("FLASH", 7, BRIDGE1, (0x118, 16)),
    Slave("PRINCE", 7, BRIDGE1, (0x118, 20)),
    Slave("USBPHY", 7, BRIDGE1, (0x11C, 0)),
    Slave("RNG", 7, BRIDGE1, (0x11C, 8)),
    Slave("PUF", 7, BRIDGE1, (0x11C, 12)),
    Slave("PLU", 7, BRIDGE1, (0x11C, 20)),
    Slave("DMA0", 8, None, (0x120, 8)),
    Slave("USB0", 8, None, (0x120, 16)),
    Slave("SCT0", 8, None, (0x120, 20)),
    Slave("FLEXCOMM0", 8, None, (0x120, 24)),
    Slave("FLEXCOMM1", 8, None, (0x120, 28)),
    Slave("FLEXCOMM2", 8, None, (0x124, 0)),
    Slave("FLEXCOMM3", 8, None, (0x124, 4)),
    Slave("FLEXCOMM4", 8, None, (0x124, 8)),
    Slave("MAILBOX", 8, None, (0x124, 12)),
    Slave("GPIO", 8, None, (0x124, 16)),
    Slave("USBHSD", 9, None, (0x130, 16)),
    Slave("CRC_ENGINE", 9, None, (0x130, 20)),
    Slave("FLEXCOMM5", 9, None, (0x130, 24)),
    Slave("FLEXCOMM6", 9, None, (0x130, 28)),
    Slave("FLEXCOMM7", 9, None, (0x134, 0)),
    Slave("SDIF", 9, None, (0x134, 12)),
    Slave("DBGMAILBOX", 9, None, (0x134, 16)),
    Slave("FLEXCOMM8", 9, None, (0x134, 28)),
    Slave("ADC0", 10, None, (0x140, 0)),
    Slave("USBFSH", 10, None, (0x140, 8)),
    Slave("USBHSH", 10, None, (0x140, 12)),
    Slave("HASHCRYPT", 10, None, (0x140, 16)),
    Slave("CASPER", 10, None, (0x140, 20)),
    Slave("POWERQUAD", 10, None, (0x140, 24)),
    Slave("DMA1", 10, None, (0x140, 28)),
    Slave("SECGPIO", 10, None, (0x144, 0)),
];

/// The addresses that have rules together, without bit 28.
struct Area {
    first: u32,
    last: u32,
    port: usize,
    /// The rule that goes before the others.
    whole: Option<At>,
    /// Where the rules of its parts start, eight in a register.
    parts: At,
    /// The bytes of a part, of which there is one if it has the whole area.
    granule: u32,
}

impl Area {
    /// The rule of the part that has `address`.
    fn rule_at(&self, address: u32) -> At {
        let (register, shift) = self.parts;
        let part = (address - self.first) / self.granule;
        (register + part / 8 * 4, shift + part % 8 * 4)
    }
}

/// What the description `chip` has with a rule, in the order of the addresses.
fn areas(chip: &Chip) -> Result<Vec<Area>, String> {
    let mut areas = Vec::new();
    for &Parts(name, port, whole, register, count, granule) in MEMORIES {
        let memory = chip.memories.iter().find(|memory| memory.name == name);
        let first = memory.ok_or_else(|| format!("its description has no memory {name}"))?.start;
        let last = first + (count * granule - 1);
        let (whole, parts) = (Some(whole), (register, 0));
        areas.push(Area { first, last, port, whole, parts, granule });
    }
    for peripheral in &chip.peripherals {
        let Some(&Slave(name, port, whole, parts)) =
            SLAVES.iter().find(|Slave(name, ..)| *name == peripheral.name)
        else {
            continue;
        };
        let (Some(first), Some(size)) = (peripheral.base, peripheral.size) else {
            return Err(format!("its {name} has no base or no size"));
        };
        areas.push(Area { first, last: first + (size - 1), port, whole, parts, granule: size });
    }
    areas.sort_by_key(|area| area.first);
    for peripheral in &chip.peripherals {
        let has_rule = |base| areas.iter().any(|area| (area.first..=area.last).contains(&base));
        if peripheral.name != NAME && !peripheral.base.is_some_and(has_rule) {
            return Err(format!("its {} has no rule of {NAME}", peripheral.name));
        }
    }
    Ok(areas)
}

/// The controller's name in the description.
pub(crate) const NAME: &str = "AHB_SECURE_CTRL";

/// The most recent violation on a port.
#[derive(Clone, Copy, Default)]
struct Violation {
    address: u32,
    info: u32,
}

/// What the registers have, which decides on the accesses of the whole chip.
#[derive(Clone)]
pub(crate) struct Security {
    areas: Arc<[Area]>,
    /// Where the controller is.
    base: u32,
    /// The registers up to [`RULES_END`], by word.
    rules: [u32; RULES_END as usize / 4],
    control: u32,
    duplicate: u32,
    levels: u32,
    inverse: u32,
    cpu_locks: [u32; 2],
    mask_locks: u32,
    gpio_masks: [u32; 2],
    interrupt_masks: [u32; 2],
    violations: [Violation; PORTS],
    valid: u32,
}

impl Security {
    pub fn new(chip: &Chip) -> Result<Security, String> {
        let base = chip.peripheral(NAME).and_then(|peripheral| peripheral.base);
        Ok(Security {
            areas: areas(chip)?.into(),
            base: base.ok_or_else(|| format!("its {NAME} has no base"))?,
            rules: [0; RULES_END as usize / 4],
            control: CONTROL_RESET,
            duplicate: CONTROL_RESET,
            levels: SEC_LEVEL_RESET,
            inverse: ANTI_POL_RESET,
            cpu_locks: CPU_LOCKS_RESET,
            mask_locks: LOCKS_RESET,
            gpio_masks: [!0; 2],
            interrupt_masks: [!0; 2],
            violations: [Violation::default(); PORTS],
            valid: 0,
        })
    }

    /// The pins of `port` whose levels the GPIO can read.
    ///
    /// Tables 940 and 941 have a 1 for a pin that it cannot read, by which it
    /// could read none after reset. NXP's header `PERI_AHB_SECURE_CTRL.h` and
    /// its examples have a 1 for one that it can, as here.
    pub fn readable(&self, port: usize) -> u32 {
        self.gpio_masks[port]
    }

    /// Whether the field at `shift` restricts, which it does with the value
    /// `restrictive`, and where the two registers differ.
    fn restricts(&self, shift: u32, restrictive: u32) -> bool {
        let value = field(self.control, shift);
        value == restrictive || value != field(self.duplicate, shift)
    }

    fn is_on(&self) -> bool {
        self.restricts(SECURE_CHECKING, 1)
    }

    fn is_locked(&self) -> bool {
        self.restricts(WRITE_LOCK, 1)
    }

    fn rule(&self, (register, shift): At) -> u32 {
        field(self.rules[register as usize / 4], shift)
    }

    /// The rule for `address`, and its port.
    fn rule_of(&self, address: u32) -> Option<(usize, u32)> {
        let address = address & !SECURE;
        let after = self.areas.partition_point(|area| area.first <= address);
        let area = self.areas[..after].last().filter(|area| address <= area.last)?;
        let whole = area.whole.map_or(0, |at| self.rule(at));
        let rule = if whole == 0 { self.rule(area.rule_at(address)) } else { whole };
        Some((area.port, rule))
    }

    /// Whether what has `rule` takes an access with `rights`: one of a CPU, or
    /// of another master if `is_simple`.
    fn takes(&self, rule: u32, rights: Rights, is_simple: bool, is_code: bool) -> bool {
        let strict = self.restricts(if is_simple { SIMPLE_STRICT } else { SMART_STRICT }, 2);
        let strict = strict || is_code;
        let wanted = level(rule);
        if rights.secure != wanted.secure {
            return rights.secure && !strict;
        }
        let checks = if wanted.secure { S_PRIV_CHECK } else { NS_PRIV_CHECK };
        !self.restricts(checks, 1)
            || rights.privileged == wanted.privileged
            || rights.privileged && !strict
    }

    /// Keep the violation on `port` of the master `number`, with `rights`.
    /// Returns what to answer it with.
    fn violate(
        &mut self,
        port: usize,
        address: u32,
        is_write: bool,
        number: u32,
        rights: Rights,
    ) -> Result<(), &'static str> {
        let level = bits(rights);
        let info = u32::from(is_write) | 1 << 1 | level << 4 | (level ^ 3) << 6 | number << 8;
        self.violations[port] = Violation { address, info };
        self.valid |= 1 << port;
        let abort = field(self.control, VIOLATION_ABORT);
        if abort != field(self.duplicate, VIOLATION_ABORT) {
            return Err("a security violation while MISC_CTRL_REG and MISC_CTRL_DP_REG differ in \
                        DISABLE_VIOLATION_ABORT");
        }
        if abort != 2 {
            return Err("a security violation without an abort (DISABLE_VIOLATION_ABORT)");
        }
        Ok(())
    }

    /// The rules for the memory from `start` on, of `size` bytes, as the CPUs
    /// find them. None while nothing is checked.
    fn partition(&self, start: u32, size: u32) -> Option<Partition> {
        if !self.is_on() {
            return None;
        }
        let area = self.areas.iter().find(|area| (area.first..=area.last).contains(&start))?;
        // A memory may start within a part of its area.
        let offset = start - area.first;
        let block = area.granule.min(1 << offset.trailing_zeros().min(31));
        let blocks = (start..start + size).step_by(block as usize).map(|at| {
            let (_, rule) = self.rule_of(at).expect("the area has a rule for it");
            let by = |is_code| Allowed::by(|rights| self.takes(rule, rights, false, is_code));
            Blocks { data: by(false), code: by(true) }
        });
        Some(Partition { size: block, blocks: blocks.collect() })
    }

    /// Write `value` to the register at `offset`. One that is locked stays as
    /// it is.
    fn write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        match offset {
            _ if is_rule(offset) => {
                if !self.is_locked() {
                    self.rules[offset as usize / 4] = value;
                }
            }
            VIO_INFO_VALID => self.valid &= !value,
            MISC_CTRL | MISC_CTRL_DP => self.control_write(offset, value)?,
            SEC_LEVEL | ANTI_POL => {
                // Table 945: "only zero should be written".
                if offset == SEC_LEVEL && value & 0x3C00_F00F != 0 {
                    return Err(Refused::Unmodelled(RESERVED));
                }
                let register =
                    if offset == SEC_LEVEL { &mut self.levels } else { &mut self.inverse };
                if field(*register, LOCK) == OPEN {
                    *register = value;
                }
            }
            CPU0_LOCK | CPU1_LOCK => {
                let number = usize::from(offset == CPU1_LOCK);
                if field(self.cpu_locks[number], LOCK) != OPEN {
                    return Ok(());
                }
                if (value ^ CPU_LOCKS_RESET[number]) & !(3 << LOCK) != 0 {
                    return Err(Refused::Unmodelled("locking the registers of a CPU"));
                }
                self.cpu_locks[number] = value;
            }
            _ => self.mask_write(offset, value)?,
        }
        Ok(())
    }

    /// Write `value` to `MISC_CTRL_REG` or its duplicate.
    fn control_write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        if self.is_locked() {
            return Ok(());
        }
        let fields = [
            WRITE_LOCK,
            SECURE_CHECKING,
            S_PRIV_CHECK,
            NS_PRIV_CHECK,
            SIMPLE_STRICT,
            SMART_STRICT,
            IDAU_ALL_NS,
        ];
        if value >> 16 != 0 || fields.iter().any(|&shift| matches!(field(value, shift), 0 | 3)) {
            return Err(Refused::Unmodelled(RESERVED));
        }
        if field(value, IDAU_ALL_NS) == 1 {
            return Err(Refused::Unmodelled("turning the IDAU off (IDAU_ALL_NS)"));
        }
        *(if offset == MISC_CTRL { &mut self.control } else { &mut self.duplicate }) = value;
        Ok(())
    }

    /// Write `value` to a mask, or to the register that locks them.
    fn mask_write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        let is_open = |shift| field(self.mask_locks, shift) == OPEN;
        let (mask, lock) = match offset {
            GPIO_MASK0 => (&mut self.gpio_masks[0], 0),
            GPIO_MASK1 => (&mut self.gpio_masks[1], 2),
            CPU_INT_MASK0 => (&mut self.interrupt_masks[0], 8),
            CPU_INT_MASK1 => (&mut self.interrupt_masks[1], 10),
            MASK_LOCK if value & !0xFFF != 0 => return Err(Refused::Unmodelled(RESERVED)),
            MASK_LOCK => {
                // A field that has locked its register stays as it is.
                let open = [0, 2, 8, 10].into_iter().filter(|&shift| is_open(shift));
                let open = open.fold(0, |mask, shift| mask | 3 << shift);
                self.mask_locks = self.mask_locks & !open | value & open;
                return Ok(());
            }
            VIO_ADDR..VIO_INFO_VALID => {
                return Err(Refused::Unmodelled("a write of a register that is only read"));
            }
            _ => return Err(Refused::NoModel),
        };
        if is_open(lock) {
            *mask = value;
        }
        Ok(())
    }

    /// What about the levels has no model while the accesses are checked.
    fn cpu1_check(&self) -> Result<(), Refused> {
        let [code, system] = [4, 6].map(|shift| field(self.levels, shift));
        let what = if (self.levels ^ !self.inverse) & 0xF0 != 0 {
            INVERSE
        } else if code != system {
            "a level of CPU1's code bus (MCM33C) other than that of its system bus (MCM33S)"
        } else if level(code).secure {
            "CPU1 as a Secure master"
        } else {
            return Ok(());
        };
        if self.is_on() { Err(Refused::Unmodelled(what)) } else { Ok(()) }
    }
}

const INVERSE: &str = "a level in MASTER_SEC_LEVEL that MASTER_SEC_ANTI_POL_REG does not have the \
                       inverse of";
const RESERVED: &str = "a reserved value";

/// The number of the CPU that makes an access to `address`, by the bus that it
/// uses (table 927).
fn cpu_number(core: usize, address: u32) -> u32 {
    2 * core as u32 + u32::from(address >= SYSTEM_BUS)
}

/// Check a CPU's access to `address`, which a rule may not admit. Those of a
/// test are admitted, and so are those of a bus master, which has come here
/// with the rights that [`master_check`] gave it.
pub(crate) fn check(address: u32, is_write: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
    let security = &cx.shared::<Shared>().security;
    if !security.is_on() || cx.outside() {
        return Ok(());
    }
    let rights = cx.rights();
    match security.rule_of(address) {
        Some((port, rule)) if !security.takes(rule, rights, false, false) => {
            let number = cpu_number(cx.core(), address);
            let security = &mut cx.shared_mut::<Shared>().security;
            security
                .violate(port, address, is_write, number, rights)
                .map_err(|what| PeripheralFault::Unmodelled { what })?;
            Err(PeripheralFault::Refused { addr: address })
        }
        _ => Ok(()),
    }
}

/// Check an access of `master` to `address`. Returns the rights to make it
/// with.
pub(crate) fn master_check(
    master: Master,
    address: u32,
    is_write: bool,
    cx: &mut BusCx,
) -> Result<Rights, Denied> {
    let security = &cx.shared::<Shared>().security;
    if (address & !SECURE) & !0xFFF == security.base {
        return Err(Denied::Unmodelled("a bus master's access to AHB_SECURE_CTRL"));
    }
    if !security.is_on() {
        return Ok(Rights::ALL);
    }
    let shift = master as u32;
    if field(security.levels, shift) ^ field(security.inverse, shift) != 3 {
        return Err(Denied::Unmodelled(INVERSE));
    }
    let rights = level(field(security.levels, shift));
    if rights.secure && address & SECURE == 0 {
        let what = "an access of a Secure bus master to an address with bit 28 clear";
        return Err(Denied::Unmodelled(what));
    }
    let Some((port, rule)) = security.rule_of(address) else { return Ok(rights) };
    if security.takes(rule, rights, true, false) {
        return Ok(level(rule));
    }
    let security = &mut cx.shared_mut::<Shared>().security;
    let violated = security.violate(port, address, is_write, master.number(), rights);
    Err(violated.map_or_else(Denied::Unmodelled, |()| Denied::BusError))
}

/// The rights with which every check admits an access to `address`.
pub(crate) fn admitted(address: u32, cx: &BusCx) -> Rights {
    let security = &cx.shared::<Shared>().security;
    security.rule_of(address).map_or(Rights::ALL, |(_, rule)| level(rule))
}

/// For how many cycles a Non-secure access to the registers requests
/// HYPERVISOR, which the manual does not say. A CPU looks at its interrupts
/// between its steps, of which the longest is the entry to the BusFault.
const CALL: u64 = 32;

/// The registers.
pub(crate) struct Controller {
    /// The interrupts SEC_VIO and HYPERVISOR, whose bits in `requests` are in
    /// this order.
    irqs: [u32; 2],
    /// The start and the size of each memory that the CPUs reach without a
    /// peripheral.
    memories: Vec<(u32, u32)>,
    requests: Requests,
    /// A Non-secure access to the registers has not been polled for yet.
    is_called: bool,
    /// The cycle of the poll that found one.
    called: Option<u64>,
}

impl Controller {
    pub fn new(irqs: [u32; 2], memories: Vec<(u32, u32)>) -> Controller {
        Controller { irqs, memories, requests: Requests::default(), is_called: false, called: None }
    }

    /// Check an access to the register at `offset`: section 46.4.40, "Write
    /// access attributes for this module are tier-4 (secure privileged)", which
    /// may read too.
    fn own_check(&mut self, offset: u32, is_write: bool, cx: &mut BusCx) -> Result<(), Refused> {
        let rights = cx.rights();
        if cx.outside() || rights == Rights::ALL {
            return Ok(());
        }
        let security = &cx.shared::<Shared>().security;
        if !security.is_on() {
            return Err(Refused::Unmodelled(
                "an access that is not Secure and privileged without ENABLE_SECURE_CHECKING",
            ));
        }
        if !is_write && security.takes(security.rule((MEM_RULE, 0)), rights, false, false) {
            return Err(Refused::Unmodelled(
                "a read that is not Secure and privileged, which its rule admits,",
            ));
        }
        if !rights.secure {
            self.is_called = true;
        }
        let address = security.base + offset + if rights.secure { SECURE } else { 0 };
        let number = cpu_number(cx.core(), address);
        let security = &mut cx.shared_mut::<Shared>().security;
        // Its port is P10 (section 46.4.39).
        let violated = security.violate(10, address, is_write, number, rights);
        Err(violated.map_or_else(Refused::Unmodelled, |()| Refused::BusError))
    }

    /// Have the memories follow the rules.
    fn partitions_set(&self, cx: &mut BusCx) {
        let security = &cx.shared::<Shared>().security;
        let partitions: Vec<_> = (self.memories.iter())
            .map(|&(addr, size)| (addr, security.partition(addr, size)))
            .collect();
        for (addr, partition) in partitions {
            cx.memory(MemoryRequest::Partition { addr, partition });
        }
    }
}

/// Have CPU1's accesses have their level, and hide the interrupts from it that
/// are not for it.
fn cpu1_follow(cx: &mut BusCx) {
    let Security { levels, interrupt_masks: [low, high], .. } = cx.shared::<Shared>().security;
    cx.core_rights_set(CPU1, Some(level(field(levels, 4))));
    let visible = u64::from(high) << 32 | u64::from(low);
    cx.core_lines_hide(CPU1, Lines::from_word(!visible & ((1 << INTERRUPTS) - 1), 0));
}

impl Block for Controller {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.own_check(offset, false, cx)?;
        let security = &cx.shared::<Shared>().security;
        let port = |first: u32| (offset.wrapping_sub(first) / 4) as usize;
        Ok(match offset {
            _ if is_rule(offset) => security.rules[port(0)] & 0x3333_3333,
            VIO_ADDR.. if port(VIO_ADDR) < PORTS => security.violations[port(VIO_ADDR)].address,
            VIO_MISC_INFO.. if port(VIO_MISC_INFO) < PORTS => {
                security.violations[port(VIO_MISC_INFO)].info
            }
            VIO_INFO_VALID => security.valid,
            GPIO_MASK0 => security.gpio_masks[0],
            GPIO_MASK1 => security.gpio_masks[1],
            CPU_INT_MASK0 => security.interrupt_masks[0],
            CPU_INT_MASK1 => security.interrupt_masks[1],
            MASK_LOCK => security.mask_locks,
            SEC_LEVEL => security.levels,
            ANTI_POL => security.inverse,
            CPU0_LOCK => security.cpu_locks[0],
            CPU1_LOCK => security.cpu_locks[1],
            MISC_CTRL_DP => security.duplicate,
            MISC_CTRL => security.control,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.own_check(offset, true, cx)?;
        let security = &mut cx.shared_mut::<Shared>().security;
        let was_on = security.is_on();
        security.write(offset, value)?;
        security.cpu1_check()?;
        let is_on = security.is_on();
        let decides = is_rule(offset) || matches!(offset, MISC_CTRL | MISC_CTRL_DP);
        if was_on != is_on || is_on && decides {
            self.partitions_set(cx);
        }
        if matches!(offset, CPU_INT_MASK0 | CPU_INT_MASK1 | SEC_LEVEL) {
            cpu1_follow(cx);
        }
        Ok(())
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        self.requests = Requests::default();
        (self.is_called, self.called) = (false, None);
        self.partitions_set(cx);
        cpu1_follow(cx);
    }

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        unreachable!("SYSCON has no reset for it")
    }

    fn poll(&mut self, cx: &mut BusCx) {
        let violated = cx.shared::<Shared>().security.valid != 0;
        if std::mem::take(&mut self.is_called) {
            self.called = Some(cx.cycle);
        }
        let called = self.called.is_some_and(|at| cx.cycle < at + CALL);
        self.requests.set(cx.cycle, u32::from(violated) | u32::from(called) << 1);
    }

    /// The end of the request of HYPERVISOR.
    fn waits(&self, cx: &BusCx) -> Vec<WaitFor> {
        let end = self.called.map(|at| at + CALL).filter(|&end| cx.cycle < end);
        end.map(WaitFor::Cycle).into_iter().collect()
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        let requests = self.requests.at(cycle);
        (0..)
            .zip(self.irqs)
            .fold(0, |lines, (bit, irq)| lines | u64::from(requests >> bit & 1) << irq)
    }
}

/// Whether a register with rules is at `offset`.
fn is_rule(offset: u32) -> bool {
    offset < RULES_END && REGISTERS.iter().any(|register| register.offset == offset)
}

/// What has the addresses of the RAMs, and answers the accesses to them that
/// the rules do not admit.
pub(crate) struct Ram;

impl MemoryMapped for Ram {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        check(addr, false, cx)?;
        Err(PeripheralFault::BadDataAddress { addr })
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        check(addr, true, cx)?;
        Err(PeripheralFault::BadDataAddress { addr })
    }
}

impl Peripheral for Ram {
    fn poll(&mut self, _: &mut BusCx) {}

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
