//! The flash memory interface: PY32F030 Reference Manual V1.6 ("RM") chapter
//! 4. It programs and erases the main flash, and the option bytes.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], which take the writes to the flash too, and the function runs
//! each operation. It has the flash closed meanwhile: an access of the core
//! waits until the operation is over (section 4.2.3).
//!
//! # The wait state
//!
//! FLASH_ACR's LATENCY sets the wait state of a flash read, which limits HCLK:
//! 24 MHz without and 48 MHz with (section 4.8.1). RCC refuses to raise HCLK
//! beyond that, and FLASH to clear LATENCY while HCLK is above 24 MHz. What the
//! wait state costs in time is not modelled: instructions take the cycles they
//! take without.
// TODO: measure on hardware what the wait state costs, and model it. The
// manual gives "two system clock cycles" for each read, and no prefetch or
// cache.
//!
//! # Programming and erasing
//!
//! The two keys in FLASH_KEYR unlock FLASH_CR (section 4.2.3.1). With PG set,
//! 32 words written to a page of 128 bytes, in the order of their addresses and
//! with PGSTRT set before the last, program the page (section 4.2.3.2). With
//! PER, SER or MER set, a word written to the flash erases its page, its sector
//! of 4 KB or all of the flash (sections 4.2.3.3 to 4.2.3.5). BSY is set until
//! the operation is over, which takes tprog or tERASE, parameters of the chip
//! (Datasheet V1.8 table 5-18). Then EOP is set if EOPIE is.
//!
//! A sector whose bit in FLASH_WRPR is 0 is neither programmed nor erased, and
//! with any such sector the whole flash is not erased. WRPERR is set instead
//! (section 4.6.3).
// TODO: check on hardware when WRPERR is set, and that BSY and EOP are not.
// The model sets it with the write that would have started the operation.
//!
//! The controller counts the operation's phases in cycles of the HSI, which has
//! to be on. FLASH_TS0 to FLASH_PRETPE hold the counts, which firmware copies
//! from the factory's configuration for the HSI's frequency: see [`FACTORY`].
//! With any others "the operation may fail" (section 4.2.3.6), so it is a
//! fault.
//!
//! # Option bytes
//!
//! They are in a page of their own, each halfword with its complement, which
//! firmware can read (section 4.4.1). A power reset loads them into FLASH_OPTR,
//! FLASH_SDKR and FLASH_WRPR. To change them, firmware unlocks them with two
//! keys in FLASH_OPTKEYR, writes these registers, sets OPTSTRT and writes to
//! 0x4002_2080. That programs what the three registers hold. The registers then
//! show the option bytes in use again, until OBL_LAUNCH resets the chip and
//! loads the new ones (section 4.4.2).
// TODO: check on hardware that the registers go back at the operation's end.
//!
//! The chip takes new options in this way, but for a WWDG_SW, which is a fault
//! if it is loaded with another value than the chip was built with. nBOOT1 has
//! an effect only with BOOT0 high: see [`crate::gpio`].
// TODO: a WWDG_SW that firmware changes, once a hardware window watchdog is
// modelled.
//!
//! BOR_EN switches on the brown-out reset, a power reset while VCC is too low
//! (sections 5.4.1 and 7.1.1), at one of the eight levels of BOR_LEV. The
//! thresholds for a rising VCC, VBOR1 to VBOR8, are parameters of the chip, and
//! those for a falling one 0.1 V lower (Datasheet V1.8 table 5-6). See
//! [`microsim_stm32::reset`].
// TODO: check on hardware that the RAM keeps what it holds through a brown-out
// reset, and what the detector says as BOR_EN is loaded with VCC between the
// two thresholds, which is a fault here.
//!
//! # The SDK area and the read protection
//!
//! FLASH_SDKR's area of the flash, in steps of 2 KB, is for code in it alone:
//! no other code and no DMA reads, programs or erases it, but by erasing all of
//! the flash (section 4.6.1 and table 4-6). Other code can call it. With RDP at
//! anything but 0xAA, the read protection's level 1, code in the RAM and the
//! DMA do not reach the flash (section 4.6.2). An access that either forbids is
//! a fault: the manual has a bus error for the read protection, and does not
//! say what the SDK area does.
// TODO: check on hardware what the SDK area does with such an access, and that
// level 1 stops code in the RAM of a chip that booted from the flash, as note 4
// of table 4-6 has it.
//!
//! The option bytes are programmed with no SDK area, where there was one, or
//! with RDP back at 0xAA only after all of the flash is erased, which takes
//! another tERASE. A test reads the flash as it is, whatever protects it. It is
//! not a debugger, which the chip would keep out.
//!
//! A fault, as the manual does not say what the chip does: an SDK area that
//! becomes another, that erase with sectors under write protection, the erase
//! of a sector that is only in part in the SDK area, and taking back a
//! protection that was programmed but never loaded.
//!
//! # The PY32F002B
//!
//! PY32F002B Reference Manual V1.0 chapter 4 has no read protection, no
//! WWDG_SW, 6 sectors, and only a HSI of 24 MHz. FLASH_BTCR's nBOOT1 and BOOT0
//! select what the chip boots from: main flash, the SRAM or the Load Flash,
//! which is the last 1 to 4 KB of the main flash by BOOT_SIZE (section 4.4.1).
//! See [`crate::f002b`].
//!
//! A page and a sector in the Load Flash are not erased, and set WRPERR
//! (section 4.6.3). Firmware can program them, as nothing else could fill them
//! after BOOT_SIZE has changed: that erases all of the flash first.
// TODO: check on hardware that programming a page of the Load Flash works.
//!
//! The user OTP memory is a page of the information block, which firmware
//! programs and erases as a page of the main flash. With 0xAA55 in its first
//! halfword, it can do neither from the next power reset on (section 4.5.10).
//!
//! A fault, as the manual does not say what the chip does: a mass erase by
//! firmware with a Load Flash, one of the user OTP memory, a write to that once
//! it is locked, and booting from a Load Flash with BOOT_SIZE at 0, which is
//! "N/A" (table 3-3). A change of the pin that has SWDIO is one too, as the
//! ports are built with it.
//!
//! # The PY32F002B-C
//!
//! It has the PY32F002B's registers and option bytes (PY32F002B-C Reference
//! Manual V1.0 chapter 4), but the factory's timing for an HSI of 4, 8, 24 and
//! 48 MHz (section 4.2.3.6), and IWDG_STOP in FLASH_OPTR, which at 0 has Stop
//! mode freeze the watchdog (section 4.8.6, see [`crate::iwdg`]).
//!
//! It does not program a page in the Load Flash either, nor erase all of the
//! flash while there is one, and sets WRPERR (sections 4.2.3.2 and 4.2.3.4).
// TODO: check on hardware how firmware fills a Load Flash then: another
// BOOT_SIZE erases all of the flash.
//!
//! # The PY32L020
//!
//! It is as the PY32F002B-C, but has the factory's timing for 24 and 48 MHz
//! alone (PY32L020 Reference Manual V1.3 section 4.2.3.6).
//!
//! # The PY32F040
//!
//! It has pages of 256 bytes, sectors of 8 KB, steps of 4 KB of the SDK area
//! and up to two wait states, for 72 MHz (PY32F040 Reference Manual V0.2
//! chapter 4). The option bytes and the factory's words are 8 bytes apart, and
//! the brown-out reset's options are in FLASH_SDKR. IWDG_STOP is as on the
//! PY32F002B-C.
//!
//! # The PY32F040-E
//!
//! It is the PY32F040's without an SDK area. FLASH_BORCR is in the place of
//! FLASH_SDKR, with the brown-out reset's options alone (PY32F040-E Reference
//! Manual V0.2 sections 4.5 and 4.7.7). The registers of the timing have other
//! values after reset.
//!
//! # The PY32F031
//!
//! It is laid out as the PY32F030's, with up to three wait states, for 72 MHz
//! (PY32F031 Reference Manual V0.6 chapter 4). LATENCY takes 0 to 2, and a 3 is
//! "configured as 2" (section 4.8.1). The brown-out reset's options have an
//! option word of their own, and FLASH_OPTR shows them in its upper half
//! (sections 4.4.1 and 4.8.6). A write to 0x1FFF_0E80 programs the option bytes
//! (section 4.4.2). A FLASH_SDKR with another SDK area than the one in force is
//! ignored (section 4.6.1).
//!
//! The user data is a page of the information block like the PY32F002B's user
//! OTP memory, with bits of its own in FLASH_CR for programming and erasing it.
//! USRLOCK in FLASH_SR says that it is locked, and a write to it then sets
//! WRPERR (sections 4.5.7, 4.8.4 and 4.8.5).
//!
//! Section 4.5.7 has PG and PGSTRT program the user data, and sections 4.8.4
//! and 4.8.5 UPG and UPGSTRT, as Puya's HAL does. The model takes those alone.
//!
//! # Code in the SRAM
//!
//! During an operation the core waits for the flash, and code in the SRAM runs
//! on. On the PY32F031 and the PY32F071-E the CPU "will stop functioning" then
//! (PY32F031 Datasheet V1.1 table 5-20 note 2, PY32F071-E Datasheet V1.4 table
//! 5-19 note 2), and the model faults. It does so on the PY32F021 too, which is
//! a PY32F031 with less in it. Its documents do not say so, nor do those of
//! the other chips.
// TODO: check on hardware which chips stop.
//!
//! # Not modelled
//!
//! A fault: what the manual has raise a HardFault, which is a wrong key and a
//! write to the flash narrower than a word, a page that is not programmed as
//! above or that is not erased, a write to the flash through its addresses from
//! 0, or by anything but the core, or while BSY is set, a reset during an
//! operation, after which the contents of the flash are not known, reserved
//! bits, and the flash's sleep (FLASH_STCR).

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Deferred, Registers};
use microsim_core::peripheral::{BusCx, Guard, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_stm32::rcc::lanes;
use microsim_stm32::reset::Thresholds;
use microsim_stm32::{
    BootMemory, Context, LoadedOptions, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::Description;
use crate::f0::nrst_mode;
use crate::pwr::HYSTERESIS;
use crate::rcc::HSI;

pub mod f032;
pub mod l090;

pub mod reg {
    pub const ACR: u32 = 0x00;
    pub const KEYR: u32 = 0x08;
    pub const OPTKEYR: u32 = 0x0C;
    pub const SR: u32 = 0x10;
    pub const CR: u32 = 0x14;
    pub const OPTR: u32 = 0x20;
    pub const SDKR: u32 = 0x24;
    /// The PY32F002B's.
    pub const BTCR: u32 = 0x28;
    pub const WRPR: u32 = 0x2C;
    /// Not a register: a write here programs the option bytes (section 4.4.2).
    pub const OPTION_START: u32 = 0x80;
    pub const STCR: u32 = 0x90;
    pub const TS0: u32 = 0x100;
    pub const TS1: u32 = 0x104;
    pub const TS2P: u32 = 0x108;
    pub const TPS3: u32 = 0x10C;
    pub const TS3: u32 = 0x110;
    pub const PERTPE: u32 = 0x114;
    pub const SMERTPE: u32 = 0x118;
    pub const PRGTPE: u32 = 0x11C;
    pub const PRETPE: u32 = 0x120;
}

/// FLASH_ACR's bits that are reserved and read as 1 on the PY32F040, by the
/// reset value of PY32F040 Reference Manual V0.2 section 4.7.1.
// TODO: measure on hardware. Puya's SVD has 0x500.
const F040_ACR: u32 = 0x700;

/// The same bits in Puya's SVDs of the PY32F040 and the others, for which the
/// manuals' reset value is 0. The register crate of py32f0xx-hal is made from
/// them and writes these.
const F040_SVD_ACR: u32 = 0x500;
const SVD_ACR: u32 = 0x600;

// Sections 4.8.2 and 4.8.3.
pub const KEYS: [u32; 2] = [0x4567_0123, 0xCDEF_89AB];
pub const OPTION_KEYS: [u32; 2] = [0x0819_2A3B, 0x4C5D_6E7F];

// FLASH_SR, section 4.8.4.
pub const EOP: u32 = 1 << 0;
pub const WRPERR: u32 = 1 << 4;
/// The PY32F031's: PY32F031 Reference Manual V0.6 section 4.8.4.
pub const USRLOCK: u32 = 1 << 13;
pub const OPTVERR: u32 = 1 << 15;
pub const BSY: u32 = 1 << 16;

// FLASH_CR, section 4.8.5.
pub const PG: u32 = 1 << 0;
pub const PER: u32 = 1 << 1;
pub const MER: u32 = 1 << 2;
/// The PY32F031's for the user data: PY32F031 Reference Manual V0.6 section
/// 4.8.5.
pub const UPG: u32 = 1 << 3;
pub const UPER: u32 = 1 << 4;
pub const UPGSTRT: u32 = 1 << 18;
pub const SER: u32 = 1 << 11;
pub const OPTSTRT: u32 = 1 << 17;
pub const PGSTRT: u32 = 1 << 19;
pub const EOPIE: u32 = 1 << 24;
pub const ERRIE: u32 = 1 << 25;
pub const OBL_LAUNCH: u32 = 1 << 27;
pub const OPTLOCK: u32 = 1 << 30;
pub const LOCK: u32 = 1 << 31;
/// The bits that select an operation on the main flash.
const MODES: u32 = PG | PER | MER | SER;
/// The bits that may change while a page is written, but for those that start
/// its operation.
const FREE: u32 = EOPIE | ERRIE;
const CR_BITS: u32 = MODES | OPTSTRT | PGSTRT | FREE | OBL_LAUNCH | OPTLOCK | LOCK;

/// FLASH_STCR after reset, section 4.8.9: SLEEP_TIME, which matters only with
/// SLEEP_EN, bit 0.
const STCR_RESET: u32 = 0x6400;
/// The same on the PY32F031: PY32F031 Reference Manual V0.6 section 4.8.9.
const F031_STCR_RESET: u32 = 0x5000;
const SLEEP_TIME: u32 = 0xFF00;

/// A page of the information block.
const USER_PAGE: u32 = 128;

/// The RDP without read protection, section 4.6.2.
const UNPROTECTED: u32 = 0xAA;

/// The options: what the registers FLASH_OPTR, FLASH_SDKR, FLASH_BTCR and
/// FLASH_WRPR load. The words of the option bytes are the first of their page
/// in this order (section 4.4.1), or in that of [`Order::F031`].
type Options = [u32; 4];
const USER: usize = 0;
const SDK: usize = 1;
const BOOT: usize = 2;
const WRP: usize = 3;

/// The order of the words of the option bytes.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Order {
    /// That of [`Options`].
    Registers,
    /// FLASH_OPTR's lower half, its upper one, FLASH_SDKR and FLASH_WRPR:
    /// PY32F031 Reference Manual V0.6 table 4-3.
    // Section 4.4.1 has the address of the second for the third too.
    F031,
}

/// Where the loaded options have those that the chips have in different places.
#[derive(Clone, Copy)]
struct Places {
    nboot1: u32,
    nrst_mode: u32,
    /// The PY32F030's and the PY32F040's.
    wwdg_sw: u32,
    iwdg_sw: u32,
    /// IWDG_STOP, or 0 without one.
    iwdg_stop: u32,
    /// The word with the brown-out reset's options, BOR_EN and the shift of
    /// BOR_LEV.
    brown_out: (usize, u32, u32),
}

/// Section 4.8.6.
const F030_PLACES: Places = Places {
    nboot1: 1 << 15,
    nrst_mode: 1 << 14,
    wwdg_sw: 1 << 13,
    iwdg_sw: 1 << 12,
    iwdg_stop: 0,
    brown_out: (USER, 1 << 8, 9),
};

// FLASH_OPTR's SWD_MODE and NRST_MODE, PY32F002B Reference Manual V1.0 section
// 4.8.6. With both, SWDIO is on PC0.
pub const SWDIO_ON_PC0: u32 = 1 << 13 | 1 << 14;
// FLASH_BTCR, section 4.8.8 there.
const BOOT_SIZE: u32 = 0b111;
const BOOT0: u32 = 1 << 14;
const NBOOT1: u32 = 1 << 15;

/// The page of the PY32F002B's user OTP memory, and what locks it: PY32F002B
/// Reference Manual V1.0 section 4.5.10.
pub const OTP: u32 = 0x1FFF_0280;
const USER_LOCK: u32 = 0xAA55;

/// A page of the information block that is for the user, and how firmware
/// programs and erases it.
#[derive(Clone, Copy)]
struct UserPage {
    address: u32,
    /// The bits of FLASH_CR that select the two, and the one that starts the
    /// first.
    program: u32,
    erase: u32,
    start: u32,
    /// The bit of FLASH_SR that says that it is locked, if there is one. A
    /// write sets WRPERR then.
    locked: u32,
}

const F002B_USER: UserPage =
    UserPage { address: OTP, program: PG, erase: PER, start: PGSTRT, locked: 0 };

/// PY32F031 Reference Manual V0.6 sections 4.2.1, 4.8.4 and 4.8.5.
const F031_USER: UserPage =
    UserPage { address: 0x1FFF_0D00, program: UPG, erase: UPER, start: UPGSTRT, locked: USRLOCK };

/// The chips whose CPU stops if it runs code from the SRAM during an operation.
const STOPS_IN_SRAM: [&str; 3] = ["PY32F021", "PY32F031", "PY32F071-E"];

/// The registers of the controller's timing, FLASH_TS0 to FLASH_PRETPE.
const TIMING: [u32; 9] = [
    reg::TS0,
    reg::TS1,
    reg::TS2P,
    reg::TPS3,
    reg::TS3,
    reg::PERTPE,
    reg::SMERTPE,
    reg::PRGTPE,
    reg::PRETPE,
];

/// What the flash of a chip of the series has of its own.
#[derive(Clone, Copy)]
struct Traits {
    /// The sizes of a page and of a sector, section 4.1.
    page: u32,
    sector: u32,
    /// A step of FLASH_SDKR, section 4.8.7, or 0 without an SDK area.
    sdk_step: u32,
    /// The words of the option bytes, and the address in their page, or among
    /// the registers, where a write programs them.
    order: Order,
    option_start: u32,
    /// What the user can program besides the main flash.
    user: Option<UserPage>,
    /// FLASH_STCR after reset.
    sleep_time: u32,
    /// The highest LATENCY of FLASH_ACR, what its reserved bits read, and what
    /// Puya's SVD has them at instead.
    latency: (u32, u32, u32),
    /// The page of the option bytes, section 4.2.1.
    options: u32,
    /// How far apart the option bytes' words are, and those of the factory's
    /// timing.
    stride: u32,
    places: Places,
    /// What it holds as shipped, but for the user options.
    shipped: Options,
    /// The bits that the option registers load, and those that are not
    /// reserved.
    loads: Options,
    bits: Options,
    /// The bits of the registers of [`TIMING`], and their reset values.
    timing_bits: [u32; 9],
    timing_reset: [u32; 9],
    /// How many bits FLASH_TS0 and FLASH_TS3 have in the factory's words.
    ts_bits: u32,
    /// The first of the factory's five words for each frequency of the HSI.
    factory: [Option<u32>; 6],
    /// A Load Flash keeps firmware from programming it, and from erasing all of
    /// the flash.
    load_flash_is_protected: bool,
    /// FLASH_OPTR has RDP and WWDG_SW. Without, the chip has FLASH_BTCR and the
    /// user OTP memory.
    is_f030: bool,
}

const F030: Traits = Traits {
    page: 128,
    sector: 4096,
    sdk_step: 2048,
    // Section 4.8.1.
    latency: (1, 0, SVD_ACR),
    order: Order::Registers,
    // Section 4.4.2: 0x4002_2080.
    option_start: 0x4002_2000 + reg::OPTION_START,
    user: None,
    sleep_time: STCR_RESET,
    stride: 4,
    places: F030_PLACES,
    options: 0x1FFF_0E80,
    shipped: [0, 0xFF00_00FF, 0, 0x0000_FFFF],
    // Sections 4.8.6 to 4.8.8.
    loads: [0xFFFF, 0x1F1F, 0, 0xFFFF],
    bits: [0xFFFF, 0x1F1F, 0, 0xFFFF],
    // Sections 4.8.10 to 4.8.18.
    timing_bits: [0xFF, 0x1FF, 0xFF, 0x7FF, 0xFF, 0x1_FFFF, 0x1_FFFF, 0xFFFF, 0x3FFF],
    timing_reset: TIMING_24_MHZ,
    ts_bits: 8,
    factory: [
        Some(EPPARA),
        Some(EPPARA + 0x14),
        Some(EPPARA + 0x28),
        Some(EPPARA + 0x3C),
        Some(EPPARA + 0x50),
        None,
    ],
    load_flash_is_protected: false,
    is_f030: true,
};

/// PY32F040 Reference Manual V0.2.
// Section 4.7.5 has SER erase "4 kbyte". Sections 4.1, 4.2.3.5 and 4.5.3 have a
// sector of 8 KB, and Puya's flash loader for the chip erases that much.
const F040: Traits = Traits {
    page: 256,
    sector: 8192,
    // Section 4.5.1.
    sdk_step: 4096,
    latency: (2, F040_ACR, F040_SVD_ACR),
    options: 0x1FFF_3100,
    stride: 8,
    // Sections 4.7.6 and 4.7.7.
    places: Places {
        nboot1: 1 << 14,
        nrst_mode: 1 << 13,
        wwdg_sw: 1 << 12,
        iwdg_sw: 1 << 11,
        iwdg_stop: 1 << 15,
        brown_out: (SDK, 1 << 5, 13),
    },
    // Section 4.3.1. FLASH_SDKR's is an option of the config.
    shipped: [0, 0, 0, 0x0000_FFFF],
    // Sections 4.7.6 to 4.7.8.
    loads: [0xFFFF, 0xFF3F, 0, 0xFFFF],
    bits: [0xF8FF, 0xFF3F, 0, 0xFFFF],
    // Sections 4.7.10 to 4.7.18 give the PY32F002B's reset values.
    timing_reset: F002B_TIMING,
    factory: [
        Some(F040_EPPARA),
        Some(F040_EPPARA + 0x28),
        Some(F040_EPPARA + 0x50),
        Some(F040_EPPARA + 0x78),
        Some(F040_EPPARA + 0xA0),
        None,
    ],
    ..F030
};

/// PY32F040-E Reference Manual V0.2.
const F040_E: Traits = Traits {
    // Section 4.5.
    sdk_step: 0,
    // Section 4.7.7.
    loads: [0xFFFF, 0xE020, 0, 0xFFFF],
    bits: [0xF8FF, 0xE020, 0, 0xFFFF],
    timing_reset: F040_E_TIMING,
    ..F040
};

/// PY32F031 Reference Manual V0.6. The timing registers and the factory's words
/// are the PY32F030's (sections 4.5.2 to 4.5.6 and 4.8.10 to 4.8.18).
const F031: Traits = Traits {
    // Section 4.8.1.
    latency: (2, F031_ACR, SVD_ACR),
    order: Order::F031,
    // Section 4.4.2.
    option_start: 0x1FFF_0E80,
    user: Some(F031_USER),
    sleep_time: F031_STCR_RESET,
    // Section 4.8.6.
    places: Places { iwdg_stop: 1 << 11, brown_out: (USER, 1 << 16, 17), ..F030_PLACES },
    // Section 4.4.1.
    shipped: [0, 0xFFE0_001F, 0, 0x0000_FFFF],
    // Sections 4.8.6 to 4.8.8.
    loads: [0x000F_FFFF, 0x1F1F, 0, 0xFFFF],
    bits: [0x000F_F8FF, 0x1F1F, 0, 0xFFFF],
    timing_reset: F002B_TIMING,
    ..F030
};

/// FLASH_ACR's reserved bits that read as 1 on the PY32F031, by the reset value
/// of PY32F031 Reference Manual V0.6 section 4.8.1.
// TODO: measure on hardware. Puya's SVD has 0x600.
const F031_ACR: u32 = 0x700;

/// PY32F002B Reference Manual V1.0.
const F002B: Traits = Traits {
    user: Some(F002B_USER),
    options: 0x1FFF_0080,
    // Section 4.4.1, but for the SDK area. The manual has 0xF4FF_0B00 there,
    // which would have it cover all of the flash, and keep every loader in the
    // RAM from a new chip. The PY32F030's and its siblings have none as
    // shipped, so the model takes the two halves of the value to be swapped.
    // TODO: check on hardware.
    shipped: [0, 0xFFF4_000B, 0xFFFF_0000, 0xFFC0_003F],
    // Sections 4.8.6 to 4.8.9. FLASH_OPTR shows its reserved bits too, of which
    // some are set as shipped.
    loads: [0xFFFF, 0x0F0F, NBOOT1 | BOOT0 | BOOT_SIZE, 0x3F],
    bits: [0x7F00, 0x0F0F, NBOOT1 | BOOT0 | BOOT_SIZE, 0x3F],
    // Sections 4.8.11 to 4.8.19.
    timing_bits: [0x1FF, 0x3FF, 0x1FF, 0xFFF, 0x1FF, 0x3_FFFF, 0x3_FFFF, 0xFFFF, 0x3FFF],
    timing_reset: F002B_TIMING,
    ts_bits: 9,
    // Section 4.5.3.
    factory: [None, None, None, None, Some(0x1FFF_011C), None],
    load_flash_is_protected: false,
    is_f030: false,
    ..F030
};

/// PY32F002B-C Reference Manual V1.0. The registers' widths and reset values in
/// sections 4.8.6 to 4.8.19 are the PY32F002B's.
const F002B_C: Traits = Traits {
    // Section 4.4.1.
    shipped: [0, 0xFFF8_0007, 0xFFFF_0000, 0xFFC0_003F],
    // Section 4.8.6.
    bits: [0xFF00, 0x0F0F, NBOOT1 | BOOT0 | BOOT_SIZE, 0x3F],
    // Table 4-2.
    factory: [
        Some(F002B_C_EPPARA[0].0),
        Some(F002B_C_EPPARA[1].0),
        None,
        None,
        Some(F002B_C_EPPARA[2].0),
        Some(F002B_C_EPPARA[3].0),
    ],
    load_flash_is_protected: true,
    places: Places { iwdg_stop: 1 << 15, ..F030_PLACES },
    ..F002B
};

/// PY32L020 Reference Manual V1.3 table 4-5.
const L020: Traits = Traits {
    factory: [None, None, None, None, Some(L020_FACTORY[0].0), Some(L020_FACTORY[5].0)],
    ..F002B_C
};

/// What the registers of [`TIMING`] hold for an HSI of 24 MHz.
///
/// No document gives typical values. Puya's SVD resets FLASH_TS0 to FLASH_TS3
/// to these, and section 4.8 FLASH_SMERTPE and FLASH_PRETPE. FLASH_PERTPE is
/// the same here as FLASH_SMERTPE, 3 ms, which is the typical tERASE (Datasheet
/// V1.8 table 5-18), and FLASH_PRGTPE is 1 ms, the typical tprog.
const TIMING_24_MHZ: [u32; 9] = [180, 432, 180, 1728, 180, 72_000, 72_000, 24_000, 4_800];

/// The same for the PY32F002B, whose typical tERASE is 3.5 ms (PY32F002B
/// Datasheet V1.8 table 5-18). Its manual gives FLASH_PRETPE. PY32F031
/// Reference Manual V0.6 sections 4.8.10 to 4.8.16 give all but the last two
/// for the PY32F031.
const F002B_TIMING: [u32; 9] = [180, 432, 180, 1728, 180, 84_000, 84_000, 24_000, 4_800];

/// What the registers of [`TIMING`] hold on the PY32F040-E after reset:
/// PY32F040-E Reference Manual V0.2 sections 4.7.10 to 4.7.18.
///
/// Section 4.7 also has a table with the values for each frequency of the HSI,
/// in which FLASH_PERTPE, FLASH_SMERTPE and FLASH_PRGTPE are [`F002B_TIMING`]'s
/// at 24 MHz. The factory's words have those.
// TODO: read the registers and the factory's words on hardware.
const F040_E_TIMING: [u32; 9] = [180, 432, 180, 1728, 180, 72_000, 72_000, 43_200, 4_800];

/// The first of the factory's words, HSI_4M_EPPARA0. Section 4.5, table 4-4.
const EPPARA: u32 = 0x1FFF_0F1C;

/// The factory configuration that the flash uses: the values of FLASH_TS0 to
/// FLASH_PRETPE for each of the HSI's frequencies, in five words. Sections
/// 4.5.3 to 4.5.7.
///
/// Each chip has its own. These are the reset values of the registers, for 24
/// MHz, and in proportion for the other frequencies.
pub const FACTORY: [(u32, u32); 25] = {
    let mut words = [(0, 0); 25];
    let mut index = 0;
    while index < words.len() {
        let timing = timing_at(HSI[index / 5], TIMING_24_MHZ);
        words[index] = (EPPARA + 4 * index as u32, factory_word(timing, 8, index % 5));
        index += 1;
    }
    words
};

/// The PY32F031's: PY32F031 Reference Manual V0.6 table 4-4. They are the reset
/// values of the registers, for 24 MHz, and in proportion for the other
/// frequencies.
pub const F031_FACTORY: [(u32, u32); 25] = {
    let mut words = [(0, 0); 25];
    let mut index = 0;
    while index < words.len() {
        let timing = timing_at(HSI[index / 5], F002B_TIMING);
        words[index] = (EPPARA + 4 * index as u32, factory_word(timing, 8, index % 5));
        index += 1;
    }
    words
};

/// `timing`, for 24 MHz, in proportion for an HSI of `hsi`.
const fn timing_at(hsi: u64, mut timing: [u32; 9]) -> [u32; 9] {
    let mut register = 0;
    while register < timing.len() {
        timing[register] = (timing[register] as u64 * hsi / HSI[4]) as u32;
        register += 1;
    }
    timing
}

/// The first of the PY32F002B-C's five words for a frequency of the HSI, with
/// its index in [`HSI`]: PY32F002B-C Reference Manual V1.0 table 4-2.
const F002B_C_EPPARA: [(u32, usize); 4] =
    [(0x1FFF_0158, 0), (0x1FFF_016C, 1), (0x1FFF_011C, 4), (0x1FFF_0130, 5)];

/// The PY32F002B-C's: PY32F002B-C Reference Manual V1.0 sections 4.5.2 to
/// 4.5.6. They are the reset values of the registers, for 24 MHz, and in
/// proportion for the other frequencies.
pub const F002B_C_FACTORY: [(u32, u32); 20] = {
    let mut words = [(0, 0); 20];
    let mut index = 0;
    while index < words.len() {
        let (first, hsi) = F002B_C_EPPARA[index / 5];
        let timing = timing_at(HSI[hsi], F002B_TIMING);
        words[index] = (first + 4 * (index % 5) as u32, factory_word(timing, 9, index % 5));
        index += 1;
    }
    words
};

/// The PY32L020's, which are the last ten of those: PY32L020 Reference Manual
/// V1.3 sections 4.5.2 to 4.5.6.
pub const L020_FACTORY: [(u32, u32); 10] = {
    let mut words = [(0, 0); 10];
    let mut index = 0;
    while index < words.len() {
        words[index] = F002B_C_FACTORY[index + 10];
        index += 1;
    }
    words
};

/// The PY32F002B's: PY32F002B Reference Manual V1.0 sections 4.5.3 to 4.5.7.
pub const F002B_FACTORY: [(u32, u32); 5] = {
    let mut words = [(0, 0); 5];
    let mut index = 0;
    while index < words.len() {
        words[index] = (0x1FFF_011C + 4 * index as u32, factory_word(F002B_TIMING, 9, index));
        index += 1;
    }
    words
};

/// The first of the PY32F040's words: PY32F040 Reference Manual V0.2 table 4-4.
// Section 4.7.10 has 0x1FFF_3240 for FLASH_TS0 at 4 MHz. Table 4-4, section
// 4.4.3 and Puya's flash loader for the chip have 0x1FFF_3238.
const F040_EPPARA: u32 = 0x1FFF_3238;

/// The PY32F040's: PY32F040 Reference Manual V0.2 sections 4.4.3 to 4.4.7. They
/// are the reset values of the registers, for 24 MHz, and in proportion for the
/// other frequencies.
pub const F040_FACTORY: [(u32, u32); 25] = {
    let mut words = [(0, 0); 25];
    let mut index = 0;
    while index < words.len() {
        let timing = timing_at(HSI[index / 5], F002B_TIMING);
        words[index] = (F040_EPPARA + 8 * index as u32, factory_word(timing, 8, index % 5));
        index += 1;
    }
    words
};

/// The word `index` of the five that the factory stores for `timing`, with
/// `ts_bits` bits for each of FLASH_TS0 and FLASH_TS3.
const fn factory_word(timing: [u32; 9], ts_bits: u32, index: usize) -> u32 {
    let [ts0, ts1, ts2p, tps3, ts3, pertpe, smertpe, prgtpe, pretpe] = timing;
    match index {
        0 => ts1 << (2 * ts_bits) | ts3 << ts_bits | ts0,
        1 => tps3 << 16 | ts2p,
        2 => pertpe,
        3 => smertpe,
        _ => pretpe << 16 | prgtpe,
    }
}

/// What the registers of [`TIMING`] take from five words of the factory's,
/// each cut to the bits the register has.
fn timing(traits: &Traits, [one, two, pertpe, smertpe, five]: [u32; 5]) -> [u32; 9] {
    let (ts0, ts1, ts3) = (one, one >> (2 * traits.ts_bits), one >> traits.ts_bits);
    let (ts2p, tps3, prgtpe, pretpe) = (two, two >> 16, five, five >> 16);
    let mut values = [ts0, ts1, ts2p, tps3, ts3, pertpe, smertpe, prgtpe, pretpe];
    for (value, bits) in values.iter_mut().zip(traits.timing_bits) {
        *value &= bits;
    }
    values
}

/// The registers of the flash memory interface, with their reset values.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ACR", offset: reg::ACR, reset: Some(0) },
    ModelledRegister { name: "KEYR", offset: reg::KEYR, reset: Some(0) },
    ModelledRegister { name: "OPTKEYR", offset: reg::OPTKEYR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(LOCK | OPTLOCK) },
    ModelledRegister { name: "OPTR", offset: reg::OPTR, reset: None },
    ModelledRegister { name: "SDKR", offset: reg::SDKR, reset: None },
    ModelledRegister { name: "WRPR", offset: reg::WRPR, reset: None },
    ModelledRegister { name: "STCR", offset: reg::STCR, reset: Some(STCR_RESET) },
    ModelledRegister { name: "TS0", offset: reg::TS0, reset: Some(TIMING_24_MHZ[0]) },
    ModelledRegister { name: "TS1", offset: reg::TS1, reset: Some(TIMING_24_MHZ[1]) },
    ModelledRegister { name: "TS2P", offset: reg::TS2P, reset: Some(TIMING_24_MHZ[2]) },
    ModelledRegister { name: "TPS3", offset: reg::TPS3, reset: Some(TIMING_24_MHZ[3]) },
    ModelledRegister { name: "TS3", offset: reg::TS3, reset: Some(TIMING_24_MHZ[4]) },
    ModelledRegister { name: "PERTPE", offset: reg::PERTPE, reset: Some(TIMING_24_MHZ[5]) },
    ModelledRegister { name: "SMERTPE", offset: reg::SMERTPE, reset: Some(TIMING_24_MHZ[6]) },
    ModelledRegister { name: "PRGTPE", offset: reg::PRGTPE, reset: Some(TIMING_24_MHZ[7]) },
    ModelledRegister { name: "PRETPE", offset: reg::PRETPE, reset: Some(TIMING_24_MHZ[8]) },
];

/// The registers of the PY32F040's.
pub const F040_REGISTERS: &[ModelledRegister] = &{
    let mut registers = [REGISTERS[0]; REGISTERS.len()];
    let mut index = 0;
    while index < registers.len() {
        let register = REGISTERS[index];
        let reset = match register.offset {
            reg::ACR => Some(F040_ACR),
            reg::PERTPE => Some(F002B_TIMING[5]),
            reg::SMERTPE => Some(F002B_TIMING[6]),
            _ => register.reset,
        };
        registers[index] = ModelledRegister { reset, ..register };
        index += 1;
    }
    registers
};

/// The registers of the PY32F031's.
pub const F031_REGISTERS: &[ModelledRegister] = &{
    let mut registers = [REGISTERS[0]; REGISTERS.len()];
    let mut index = 0;
    while index < registers.len() {
        let register = REGISTERS[index];
        let reset = match register.offset {
            reg::ACR => Some(F031_ACR),
            reg::STCR => Some(F031_STCR_RESET),
            reg::PERTPE => Some(F002B_TIMING[5]),
            reg::SMERTPE => Some(F002B_TIMING[6]),
            _ => register.reset,
        };
        registers[index] = ModelledRegister { reset, ..register };
        index += 1;
    }
    registers
};

/// The registers of the PY32F040-E's.
pub const F040_E_REGISTERS: &[ModelledRegister] = &{
    let mut registers = [REGISTERS[0]; REGISTERS.len()];
    let mut index = 0;
    while index < registers.len() {
        let register = F040_REGISTERS[index];
        registers[index] = match register.offset {
            reg::SDKR => ModelledRegister { name: "BORCR", ..register },
            reg::PERTPE => ModelledRegister { reset: Some(F040_E_TIMING[5]), ..register },
            reg::SMERTPE => ModelledRegister { reset: Some(F040_E_TIMING[6]), ..register },
            reg::PRGTPE => ModelledRegister { reset: Some(F040_E_TIMING[7]), ..register },
            _ => register,
        };
        index += 1;
    }
    registers
};

/// The registers of the PY32F002B's.
pub const F002B_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ACR", offset: reg::ACR, reset: Some(0) },
    ModelledRegister { name: "KEYR", offset: reg::KEYR, reset: Some(0) },
    ModelledRegister { name: "OPTKEYR", offset: reg::OPTKEYR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(LOCK | OPTLOCK) },
    ModelledRegister { name: "OPTR", offset: reg::OPTR, reset: None },
    ModelledRegister { name: "SDKR", offset: reg::SDKR, reset: None },
    ModelledRegister { name: "BTCR", offset: reg::BTCR, reset: None },
    ModelledRegister { name: "WRPR", offset: reg::WRPR, reset: None },
    ModelledRegister { name: "STCR", offset: reg::STCR, reset: Some(STCR_RESET) },
    ModelledRegister { name: "TS0", offset: reg::TS0, reset: Some(F002B_TIMING[0]) },
    ModelledRegister { name: "TS1", offset: reg::TS1, reset: Some(F002B_TIMING[1]) },
    ModelledRegister { name: "TS2P", offset: reg::TS2P, reset: Some(F002B_TIMING[2]) },
    ModelledRegister { name: "TPS3", offset: reg::TPS3, reset: Some(F002B_TIMING[3]) },
    ModelledRegister { name: "TS3", offset: reg::TS3, reset: Some(F002B_TIMING[4]) },
    ModelledRegister { name: "PERTPE", offset: reg::PERTPE, reset: Some(F002B_TIMING[5]) },
    ModelledRegister { name: "SMERTPE", offset: reg::SMERTPE, reset: Some(F002B_TIMING[6]) },
    ModelledRegister { name: "PRGTPE", offset: reg::PRGTPE, reset: Some(F002B_TIMING[7]) },
    ModelledRegister { name: "PRETPE", offset: reg::PRETPE, reset: Some(F002B_TIMING[8]) },
];

/// Add the flash memory interface, which programs the chip's flash.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[user] = cx.options.as_slice() else { panic!("the user options are one word") };
    // Section 4.4.1: the production values. Of the user options, the config
    // has the lower half, and the upper one is taken to be its complement.
    let page = [with_complement(user), F030.shipped[SDK], 0, F030.shipped[WRP]];
    add_with(F030, page, description, chip, cx);
}

/// Add the PY32F040's.
pub fn f040_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with_sdk(F040, description, chip, cx);
}

/// Add the PY32F040-E's.
pub fn f040_e_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with_sdk(F040_E, description, chip, cx);
}

/// Add the PY32F031's.
pub fn f031_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[user, brown_out] = cx.options.as_slice() else { panic!("the options are two words") };
    let [sdk, wrp] = [F031.shipped[SDK], F031.shipped[WRP]];
    let page = [with_complement(user), with_complement(brown_out), sdk, wrp];
    add_with(F031, page, description, chip, cx);
}

/// Add one whose second option is the word [`SDK`].
fn add_with_sdk(
    traits: Traits,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let &[user, sdk] = cx.options.as_slice() else { panic!("the options are two words") };
    let page = [with_complement(user), with_complement(sdk), 0, traits.shipped[WRP]];
    add_with(traits, page, description, chip, cx);
}

/// Add the PY32F002B's. The function that boots the chip is
/// [`crate::f002b`]'s.
pub(crate) fn f002b_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with_boot(F002B, description, chip, cx);
}

/// Add the PY32F002B-C's, the same way.
pub(crate) fn f002b_c_add(
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    add_with_boot(F002B_C, description, chip, cx);
}

/// Add the PY32L020's, the same way.
pub(crate) fn l020_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with_boot(L020, description, chip, cx);
}

/// Add one that has FLASH_BTCR.
fn add_with_boot(
    traits: Traits,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let &[user, boot] = cx.options.as_slice() else { panic!("the options are two words") };
    let words = [with_complement(user), traits.shipped[SDK], with_complement(boot)];
    let page = [words[0], words[1], words[2], traits.shipped[WRP]];
    add_with(traits, page, description, chip, cx);
}

fn add_with(
    traits: Traits,
    page: [u32; 4],
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let &[irq] = description.interrupts.as_slice() else { panic!("FLASH has one interrupt") };
    let word = |address: u32| {
        let found = cx.factory.iter().find(|&&(at, _)| at == address);
        found.map(|&(_, word)| word)
    };
    let factory = traits.factory.map(|first| {
        let first = first?;
        let [one, two, three, four, five] =
            [0, 1, 2, 3, 4].map(|index| word(first + traits.stride * index));
        Some(timing(&traits, [one?, two?, three?, four?, five?]))
    });
    let brown_out = brown_out_levels(cx);
    let loaded = options(&traits, page);
    let regs = Regs {
        traits,
        base: description.base,
        names: Names::new(description),
        irq,
        flash: chip.flash,
        codeless: STOPS_IN_SRAM.contains(&&chip.chip[..]).then_some(chip.ram.0),
        program_time: cx.time("tprog"),
        erase_time: cx.time("tERASE"),
        factory,
        built: loaded,
        page,
        loaded,
        options: loaded,
        user: [u32::MAX; 32],
        user_is_locked: false,
        cr: LOCK | OPTLOCK,
        sr: 0,
        raised_at: 0,
        first_key: false,
        first_option_key: false,
        sleep_time: traits.sleep_time,
        timing: traits.timing_reset,
        written: None,
        operation: None,
        busy: false,
        waiting: false,
        interrupted: false,
        brown_out,
    };
    cx.shared.loaded = regs.options_for_others();
    let last = description.base + description.size - 1;
    let peripheral = Async::new(regs, behaviour);
    let id = cx.builder.peripheral(&description.name, description.base, last, peripheral);
    cx.builder.programs(id, "flash");
    cx.builder.claim(id, traits.options, traits.options + (traits.page - 1));
    if let Some(user) = traits.user {
        cx.builder.claim(id, user.address, user.address + (USER_PAGE - 1));
    }
}

/// VBOR1 to VBOR8, the thresholds of a rising VCC by BOR_LEV.
fn brown_out_levels(cx: &Context) -> [Voltage; 8] {
    [1, 2, 3, 4, 5, 6, 7, 8].map(|level| {
        let rising = cx.voltages.get(&format!("VBOR{level}"));
        *rising.expect("the description has the brown-out reset's thresholds")
    })
}

/// A word of the option bytes, with the complement of `value` in its upper
/// half (section 4.4.1).
fn with_complement(value: u32) -> u32 {
    !value << 16 | value
}

/// What the option registers load from the words `page`. The model's always
/// have their complements.
fn options(traits: &Traits, page: [u32; 4]) -> Options {
    let words = match (traits.order, page) {
        (Order::Registers, words) => words,
        (Order::F031, [user, brown_out, sdk, wrp]) => {
            [user & 0xFFFF | brown_out << 16, sdk, 0, wrp]
        }
    };
    [0, 1, 2, 3].map(|word| words[word] & traits.loads[word])
}

/// The words of the option bytes that hold `options`, with their complements.
fn option_page(traits: &Traits, options: Options) -> [u32; 4] {
    let words = match (traits.order, options) {
        (Order::Registers, words) => words,
        (Order::F031, [user, sdk, _, wrp]) => [user & 0xFFFF, user >> 16, sdk, wrp],
    };
    words.map(with_complement)
}

/// The first and the last step of the SDK area that these options have, if
/// they have one: "When SDK_STRT[4:0] is greater than SDK_END[4:0], SDK
/// protection is invalid" (section 4.6.1).
fn sdk_area(traits: &Traits, options: Options) -> Option<(u32, u32)> {
    let sdk = options[SDK];
    let (start, end) = (sdk & 0x1F, sdk >> 8 & 0x1F);
    (traits.sdk_step != 0 && start <= end).then_some((start, end))
}

async fn behaviour(cx: Cx<Regs>) {
    if cx.regs(|regs| regs.interrupted) {
        cx.fault(PeripheralFault::Undefined {
            what: "the flash's contents after a reset during a program or erase operation",
        });
    }
    if let Some(what) = cx.regs(|regs| regs.unmodelled_option()) {
        cx.fault(PeripheralFault::Unmodelled { what });
    }
    cx.access(|regs, bus| regs.guard(true, bus));
    loop {
        if let Some(operation) = cx.regs(|regs| regs.operation.take()) {
            run(&cx, operation).await;
            continue;
        }
        // A flag requests the interrupt from the cycle after it rose.
        let request = cx.regs(|regs| regs.raised_at + 1);
        let request = (request > cx.now()).then(|| cx.until(request));
        first(std::iter::once(cx.written()).chain(request)).await;
    }
}

/// Read the flash for the controller itself, past what protects it. The core
/// waits, or the operation is about to start.
async fn read(cx: &Cx<Regs>, addr: u32, size: Size) -> u32 {
    cx.access(|regs, bus| regs.guard(false, bus));
    let value = cx.bus_read(addr, size).await;
    cx.access(|regs, bus| regs.guard(true, bus));
    value.expect("the flash is open")
}

/// See an operation through, and answer the access that waited for its end.
async fn run(cx: &Cx<Regs>, operation: Operation) {
    if let Operation::Program { page, words } = &operation {
        for (index, addr) in (*page..page + 4 * words.len() as u32).step_by(4).enumerate() {
            // AN1065 V1.6 section 14: a page has to be erased before it is
            // written.
            let user = cx.regs(|regs| regs.is_user(addr).then(|| regs.user[index]));
            let word = match user {
                Some(word) => word,
                None => read(cx, addr, Size::Word).await,
            };
            if word != u32::MAX {
                return cx.fault(PeripheralFault::Undefined {
                    what: "programming a page of the flash that is not erased",
                });
            }
        }
    }
    let (start, hsi) = cx.access(|regs, bus| {
        bus.memory(MemoryRequest::Close(regs.flash.0));
        regs.code_forbid(true, bus);
        (bus.clock.time_of_edge(bus.cycle), bus.shared::<Shared>().hsi)
    });
    let end = start + cx.regs(|regs| regs.duration(&operation));
    loop {
        let cycle = cx.nets(|_, clock| clock.edge_at_or_after(end));
        if cx.access(|_, bus| bus.shared::<Shared>().hsi) != hsi {
            return cx.fault(PeripheralFault::Undefined {
                what: "a program or erase operation while RCC changes the HSI",
            });
        }
        if cx.now() >= cycle {
            break;
        }
        first([cx.until(cycle), cx.clock_changed()]).await;
    }
    cx.access(|regs, bus| regs.finish(operation, bus));
    if !cx.regs(|regs| std::mem::take(&mut regs.waiting)) {
        return;
    }
    let access = cx.deferred().await;
    let answer = if cx.access(|regs, bus| regs.is_flash(access.addr, bus)) {
        Ok(read(cx, access.addr, access.size).await)
    } else {
        cx.access(|regs, bus| regs.perform(&access, bus))
    };
    cx.answer(access, answer);
}

/// What the controller does to a memory.
#[derive(Clone, Debug)]
enum Operation {
    Program {
        page: u32,
        words: Vec<u32>,
    },
    Erase {
        first: u32,
        size: u32,
    },
    /// Erase the option bytes, and program them with these words, after erasing
    /// all of the flash if `erase`.
    Options {
        words: Options,
        erase: bool,
    },
}

/// The registers.
#[derive(Clone)]
pub struct Regs {
    traits: Traits,
    base: u32,
    names: Names,
    irq: u32,
    /// Where the main flash is, and its size.
    flash: (u32, u32),
    /// Where the SRAM is, on a chip that cannot run code from it during an
    /// operation.
    codeless: Option<u32>,
    /// The chip's tprog and tERASE.
    program_time: Time,
    erase_time: Time,
    /// What [`Regs::timing`] has to be for each frequency of the HSI.
    factory: [Option<[u32; 9]>; 6],
    /// The options that the chip was built with.
    built: Options,
    /// The option bytes in the flash, with their complements.
    page: [u32; 4],
    /// The options that were loaded from them last.
    loaded: Options,
    /// The option registers.
    options: Options,
    /// The [`UserPage`], and whether the last power reset locked it.
    user: [u32; 32],
    user_is_locked: bool,
    cr: u32,
    /// FLASH_SR without BSY.
    sr: u32,
    /// The cycle at which a flag of FLASH_SR last rose.
    raised_at: u64,
    first_key: bool,
    first_option_key: bool,
    /// FLASH_STCR.
    sleep_time: u32,
    /// The registers of [`TIMING`].
    timing: [u32; 9],
    /// The page that is being written, and its words so far.
    written: Option<(u32, Vec<u32>)>,
    /// The operation that was started, until the function takes it.
    operation: Option<Operation>,
    busy: bool,
    /// An access was deferred until the operation is over.
    waiting: bool,
    /// A reset came during an operation.
    interrupted: bool,
    /// VBOR1 to VBOR8: what VCC has to rise above, by BOR_LEV.
    brown_out: [Voltage; 8],
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// Take a key of `keys`, of which `first` says whether the first came. Returns
/// whether it was the second.
fn key(value: u32, keys: [u32; 2], first: &mut bool) -> Result<bool, PeripheralFault> {
    let second = std::mem::replace(first, true);
    if value != keys[usize::from(second)] {
        return refused("a wrong key in FLASH_KEYR or FLASH_OPTKEYR, which is a HardFault");
    }
    *first = !second;
    Ok(second)
}

impl Regs {
    /// Whether `addr` is in the main flash, or where it shows at 0.
    fn is_flash(&self, addr: u32, cx: &BusCx) -> bool {
        let (start, size) = self.flash;
        let shown = match cx.shared::<Shared>().at_zero {
            BootMemory::Flash => size,
            BootMemory::FlashFrom(from) => start + size - from,
            BootMemory::Sram => 0,
        };
        addr < shown || (start..start + size).contains(&addr)
    }

    /// What shows at 0 can be smaller than the flash, whose addresses from
    /// 0 are this peripheral's.
    fn address_check(&self, addr: u32) -> Result<(), PeripheralFault> {
        if addr < self.flash.1 { Err(PeripheralFault::BadDataAddress { addr }) } else { Ok(()) }
    }

    /// The option that was loaded with a value that the model cannot follow.
    fn unmodelled_option(&self) -> Option<&'static str> {
        let (built, user, boot) = (self.built[USER], self.loaded[USER], self.loaded[BOOT]);
        if self.traits.is_f030 {
            // Section 4.8.6.
            let changed = (user ^ built) & self.traits.places.wwdg_sw != 0;
            return changed.then_some("a WWDG_SW that firmware changed (FLASH_OPTR)");
        }
        let on_pc0 = |user| user & SWDIO_ON_PC0 == SWDIO_ON_PC0;
        if on_pc0(user) != on_pc0(built) {
            return Some("another pin for SWDIO that firmware chose (FLASH_OPTR SWD_MODE)");
        }
        let without = boot & NBOOT1 != 0 && boot & BOOT0 != 0 && boot & BOOT_SIZE == 0;
        without.then_some("booting from a Load Flash with FLASH_BTCR's BOOT_SIZE at 0")
    }

    /// Whether these options have the read protection at level 1.
    fn is_read_protected(&self, options: Options) -> bool {
        self.traits.is_f030 && options[USER] & 0xFF != UNPROTECTED
    }

    /// Where the Load Flash starts, if there is one: PY32F002B Reference Manual
    /// V1.0 section 4.8.8. It ends with the flash.
    ///
    /// Section 3.6 there has other addresses for some of its sizes. These are
    /// those of the size.
    fn load_flash(&self) -> Option<u32> {
        let size = [0, 1, 2, 3, 4, 4, 4, 4][(self.loaded[BOOT] & BOOT_SIZE) as usize];
        (size != 0).then(|| self.flash.0 + self.flash.1 - size * 1024)
    }

    /// What FLASH_BTCR has the chip boot from: the same, table 3-3.
    fn boots_from(&self) -> BootMemory {
        let boot = self.loaded[BOOT];
        match self.load_flash() {
            _ if boot & BOOT0 == 0 => BootMemory::Flash,
            _ if boot & NBOOT1 == 0 => BootMemory::Sram,
            Some(start) => BootMemory::FlashFrom(start),
            None => BootMemory::Flash,
        }
    }

    /// The addresses of the SDK area in the flash, first and last.
    fn private(&self) -> Option<(u32, u32)> {
        let (start, size) = self.flash;
        let (first, last) = sdk_area(&self.traits, self.loaded)?;
        let step = self.traits.sdk_step;
        let end = ((last + 1) * step).min(size);
        (first * step < end).then(|| (start + first * step, start + end - 1))
    }

    /// Have the flash keep out whom the loaded options do, or nobody unless
    /// `on`. Section 4.6, table 4-6.
    fn guard(&self, on: bool, cx: &mut BusCx) {
        let (private, own_code) = (self.private(), self.is_read_protected(self.loaded));
        let guard = (on && (private.is_some() || own_code)).then_some(Guard {
            private,
            own_code,
            read_only: Vec::new(),
            what: "an access to the flash that its read protection or its SDK area forbids \
                   (FLASH_OPTR RDP, FLASH_SDKR)",
        });
        cx.memory(MemoryRequest::Guard { addr: self.flash.0, guard });
    }

    /// The loaded options that others go by.
    fn options_for_others(&self) -> LoadedOptions {
        // Section 4.8.6: IWDG_SW 0 is "Hardware watchdog".
        let (user, places) = (self.loaded[USER], self.traits.places);
        let gpio = u32::from(user & places.nrst_mode != 0);
        let nrst_mode = nrst_mode(gpio).expect("both values have a mode");
        let (word, enable, level) = places.brown_out;
        let brown_out = (self.loaded[word] & enable != 0).then(|| {
            let rising = self.brown_out[(self.loaded[word] >> level & 0b111) as usize];
            Thresholds { rising, falling: Voltage::from_uv(rising.as_uv() - HYSTERESIS.as_uv()) }
        });
        LoadedOptions {
            nrst_mode,
            hardware_watchdog: user & places.iwdg_sw == 0,
            // PY32F002B-C Reference Manual V1.0 section 4.8.6: "0: Freeze
            // timer". PY32F040 Reference Manual V0.2 section 4.7.6 says the
            // same.
            watchdog_freezes: places.iwdg_stop & !user != 0,
            brown_out,
            nboot1: user & places.nboot1 != 0,
            boot: self.boots_from(),
            boot_is_locked: false,
            read_protected: self.is_read_protected(self.loaded),
            standby_resets: false,
        }
    }

    fn duration(&self, operation: &Operation) -> Time {
        match operation {
            Operation::Program { .. } => self.program_time,
            Operation::Erase { .. } => self.erase_time,
            // Section 4.4.2: "the hardware will first erase the entire page
            // to the option byte, and then program".
            Operation::Options { erase, .. } => {
                let flash = if *erase { self.erase_time } else { Time::ZERO };
                flash + self.erase_time + self.program_time
            }
        }
    }

    // ---- operations ----

    /// Start an operation, if the HSI and the timing registers allow it.
    fn start(&mut self, operation: Operation, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(hsi) = cx.shared::<Shared>().hsi else {
            return refused("programming or erasing the flash with the HSI off (RCC_CR HSION)");
        };
        if Some(self.timing) != self.factory[hsi] {
            return refused(
                "programming or erasing the flash with a timing in FLASH_TS0 to FLASH_PRETPE \
                 other than the factory's for the HSI's frequency",
            );
        }
        self.operation = Some(operation);
        self.busy = true;
        Ok(())
    }

    /// An operation is over: change the memory, and open the flash again.
    fn finish(&mut self, operation: Operation, cx: &mut BusCx) {
        match operation {
            Operation::Program { page, words } if self.is_user(page) => {
                self.user.copy_from_slice(&words);
            }
            Operation::Erase { first, .. } if self.is_user(first) => self.user.fill(u32::MAX),
            Operation::Program { page, words } => {
                let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
                cx.memory(MemoryRequest::Program { addr: page, data });
            }
            Operation::Erase { first, size } => {
                let data = vec![0xFF; size as usize];
                cx.memory(MemoryRequest::Program { addr: first, data });
            }
            Operation::Options { words, erase } => {
                if erase {
                    let (addr, size) = self.flash;
                    cx.memory(MemoryRequest::Program { addr, data: vec![0xFF; size as usize] });
                }
                self.page = option_page(&self.traits, words);
                self.options = self.loaded;
            }
        }
        cx.memory(MemoryRequest::Open(self.flash.0));
        self.code_forbid(false, cx);
        self.busy = false;
        self.cr &= !(PGSTRT | UPGSTRT | OPTSTRT);
        if self.cr & EOPIE != 0 {
            self.raise(EOP, cx);
        }
    }

    /// Have the SRAM run no code while an operation is `on`, on a chip whose
    /// CPU stops then.
    fn code_forbid(&self, on: bool, cx: &mut BusCx) {
        let what = on.then_some(
            "code in the SRAM while the flash is programmed or erased, which stops the CPU \
             (datasheet, \"Memory characteristics\")",
        );
        if let Some(addr) = self.codeless {
            cx.memory(MemoryRequest::ForbidCode { addr, what });
        }
    }

    fn raise(&mut self, flag: u32, cx: &BusCx) {
        self.sr |= flag;
        self.raised_at = cx.cycle;
    }

    /// Whether WRP protects any of `sectors`, a bit each, which sets WRPERR.
    fn protected(&mut self, sectors: u32, cx: &BusCx) -> bool {
        let protected = !self.loaded[WRP] & sectors != 0;
        if protected {
            self.raise(WRPERR, cx);
            self.cr &= !PGSTRT;
        }
        protected
    }

    /// The core writes a word to the user's page: PY32F002B Reference Manual
    /// V1.0 section 4.5.10, and PY32F031 Reference Manual V0.6 section 4.5.7.
    fn user_write(
        &mut self,
        page: UserPage,
        addr: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.user_is_locked && page.locked == 0 {
            return refused("a write to the user OTP memory, which is locked");
        }
        match self.cr & (MODES | UPG | UPER | OPTSTRT) {
            mode if mode == page.program => self.page_write(addr, value, 0, cx),
            mode if mode != page.erase => refused(
                "a write to the user OTP memory or the user data with neither its program nor its \
                 erase operation alone selected in FLASH_CR",
            ),
            _ if self.user_is_locked => {
                self.raise(WRPERR, cx);
                Ok(())
            }
            _ => self.start(Operation::Erase { first: page.address, size: USER_PAGE }, cx),
        }
    }

    /// The core writes a word to the flash, which FLASH_CR gives its meaning.
    fn flash_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if cx.outside() {
            return refused("a write to the flash by a debugger or a DMA");
        }
        if self.busy {
            return refused("a write to the flash while FLASH_SR's BSY is set");
        }
        if size != Size::Word {
            return refused("a write to the flash narrower than a word, which is a HardFault");
        }
        if let Some(page) = self.user_page(addr) {
            return self.user_write(page, addr, value, cx);
        }
        let (start, flash_size) = self.flash;
        let Some(offset) = addr.checked_sub(start) else {
            return refused("a write to the flash through its addresses from 0");
        };
        if self.cr & OPTSTRT != 0 {
            return refused("a write to the flash with FLASH_CR's OPTSTRT set");
        }
        let Traits { page, sector: sector_size, .. } = self.traits;
        let sector = 1 << (offset / sector_size);
        let (first, size, sectors) = match self.cr & (MODES | UPG | UPER) {
            0 => return refused("a write to the flash with no operation selected in FLASH_CR"),
            PG => return self.page_write(addr, value, sector, cx),
            PER => (addr & !(page - 1), page, sector),
            SER => (addr & !(sector_size - 1), sector_size, sector),
            // Section 4.6.3: "the mass erase function does not work even if
            // only one area is set as write-protected".
            MER if self.load_flash().is_some() && !self.traits.load_flash_is_protected => {
                return refused("a mass erase of a flash that has a Load Flash (FLASH_CR MER)");
            }
            MER => (start, flash_size, self.traits.bits[WRP]),
            _ => return refused("more than one operation selected in FLASH_CR"),
        };
        let part = self.private().is_some_and(|(from, to)| {
            let last = first + (size - 1);
            size == sector_size && first <= to && last >= from && (first < from || last > to)
        });
        if part {
            return refused("erasing a sector of the flash that is in part in the SDK area");
        }
        if self.protected(sectors, cx) {
            return Ok(());
        }
        if self.load_flash().is_some_and(|load| first + size > load) {
            self.raise(WRPERR, cx);
            return Ok(());
        }
        self.start(Operation::Erase { first, size }, cx)
    }

    /// Whether the chip does not program its Load Flash, which sets WRPERR.
    fn refuses_load_flash(&mut self, cx: &BusCx) -> bool {
        if self.traits.load_flash_is_protected {
            self.raise(WRPERR, cx);
            self.cr &= !PGSTRT;
        }
        self.traits.load_flash_is_protected
    }

    /// The user's page, if `addr` is in it.
    fn user_page(&self, addr: u32) -> Option<UserPage> {
        let page = self.traits.user?;
        (page.address..page.address + USER_PAGE).contains(&addr).then_some(page)
    }

    fn is_user(&self, addr: u32) -> bool {
        self.user_page(addr).is_some()
    }

    /// The core writes a word of a page that is to be programmed. The last one
    /// starts the operation.
    fn page_write(
        &mut self,
        addr: u32,
        value: u32,
        sector: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let user = self.user_page(addr);
        let size = if user.is_some() { USER_PAGE } else { self.traits.page };
        let page = addr & !(size - 1);
        let (first, words) = self.written.get_or_insert((page, vec![]));
        if addr != *first + 4 * words.len() as u32 {
            return refused(
                "a page of the flash that is not written word by word from its first to its last",
            );
        }
        words.push(value);
        if words.len() < (size / 4) as usize {
            return Ok(());
        }
        if self.cr & user.map_or(PGSTRT, |user| user.start) == 0 {
            return refused(
                "the last word of a page of the flash without FLASH_CR's PGSTRT, or UPGSTRT for \
                 the user data",
            );
        }
        let (page, words) = self.written.take().expect("a word was written");
        if user.is_some() && self.user_is_locked {
            self.raise(WRPERR, cx);
            self.cr &= !UPGSTRT;
            return Ok(());
        }
        let loads = user.is_none() && self.load_flash().is_some_and(|load| page >= load);
        if self.protected(sector, cx) || loads && self.refuses_load_flash(cx) {
            return Ok(());
        }
        self.start(Operation::Program { page, words }, cx)
    }

    // ---- registers ----

    fn register_read(&self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::ACR => cx.shared::<Shared>().clocks.flash_latency() | self.traits.latency.1,
            // "All register bits are write-only and read as 0."
            reg::KEYR | reg::OPTKEYR => 0,
            reg::SR => {
                let locked = self.traits.user.map_or(0, |user| user.locked);
                let locked = if self.user_is_locked { locked } else { 0 };
                self.sr | locked | if self.busy { BSY } else { 0 }
            }
            reg::CR => self.cr,
            reg::OPTR => self.options[USER],
            reg::SDKR => self.options[SDK],
            reg::BTCR if !self.traits.is_f030 => self.options[BOOT],
            reg::WRPR => self.options[WRP],
            reg::STCR => self.sleep_time,
            offset => match TIMING.iter().position(|&register| register == offset) {
                Some(index) => self.timing[index],
                None => return Err(self.names.no_model(offset)),
            },
        })
    }

    fn acr_write(&self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (highest, reserved, in_svd) = self.traits.latency;
        // PY32F040 Reference Manual V0.2 section 4.7.1: LATENCY 11 is reserved.
        // The manual and Puya's SVD disagree on the reset value of the reserved
        // bits, so firmware writes either.
        // TODO: measure on hardware what the bits read after both.
        let latency = value ^ if value & 0x700 == in_svd { in_svd } else { reserved };
        // PY32F031 Reference Manual V0.6 section 4.8.1: "If 3 is configured for
        // latency, it will be configured as 2".
        let latency = if self.traits.order == Order::F031 && latency == 3 { 2 } else { latency };
        if latency > highest {
            return refused("changing a reserved bit of FLASH_ACR, or a reserved LATENCY");
        }
        cx.shared_mut::<Shared>().clocks.flash_latency_set(latency)
    }

    /// Write FLASH_CR, section 4.8.5. It ignores writes while it is locked, and
    /// those to OPTSTRT while the option bytes are.
    ///
    /// OBL_LAUNCH "cannot be written if the OPTLOCK bit is set" by the manual.
    /// The option byte examples for Puya's LL library set LOCK and OPTLOCK
    /// before it, and expect the reset. So it is a fault then.
    // TODO: check on hardware whether OBL_LAUNCH resets the chip while OPTLOCK
    // or LOCK is set.
    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & OBL_LAUNCH != 0 && self.cr & (LOCK | OPTLOCK) != 0 {
            return refused(
                "setting FLASH_CR's OBL_LAUNCH while OPTLOCK is set (the manual ignores \
                 it, the examples for Puya's LL library expect a reset)",
            );
        }
        if self.cr & LOCK != 0 {
            return Ok(());
        }
        // What programs and erases the user's page, and what starts either
        // program operation.
        let user = self.traits.user.unwrap_or(F002B_USER);
        let (modes, starts) = (MODES | user.program | user.erase, PGSTRT | user.start);
        if value & !(CR_BITS | modes | starts) != 0 {
            return refused("setting a reserved bit of FLASH_CR");
        }
        let options_locked = self.cr & OPTLOCK != 0;
        let mut cr = value & (modes | starts | FREE | LOCK) | (self.cr | value) & OPTLOCK;
        if value & LOCK != 0 {
            cr |= OPTLOCK;
        }
        if !options_locked {
            cr |= value & OPTSTRT;
        }
        let words = self.written.as_ref().map_or(0, |(_, words)| words.len());
        if words != 0 && (cr ^ self.cr) & !(FREE | starts) != 0 {
            return refused("a change of FLASH_CR's operation or lock with part of a page written");
        }
        // The user's page is as large as one of the main flash, on the chips
        // that have it.
        let before_last = words + 1 == (self.traits.page / 4) as usize;
        let rises =
            |start, program| cr & !self.cr & start != 0 && !(before_last && cr & program != 0);
        if rises(PGSTRT, PG) || rises(user.start, user.program) {
            return refused(
                "setting FLASH_CR's PGSTRT or UPGSTRT other than before the last word of a page",
            );
        }
        self.cr = cr;
        if value & OBL_LAUNCH != 0 {
            cx.hold_in_reset(Reset::OptionBytes);
        }
        Ok(())
    }

    /// Program the option bytes with what their registers hold, section 4.4.2.
    fn option_start_write(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.cr & OPTSTRT == 0 {
            return refused(
                "a write to 0x4002_2080, or to the option bytes, with FLASH_CR's OPTSTRT clear",
            );
        }
        if self.cr & (MODES | UPG | UPER) != 0 {
            return refused("programming the option bytes with another operation in FLASH_CR");
        }
        let words = self.options;
        let erase = self.lifts_protection(words)?;
        if erase && self.loaded[WRP] != self.traits.bits[WRP] {
            return refused(
                "the erase of the flash that comes with taking back its read protection or its \
                 SDK area or with another BOOT_SIZE, with sectors under write protection (FLASH_WRPR)",
            );
        }
        self.start(Operation::Options { words, erase }, cx)
    }

    /// Whether programming the option bytes with `words` takes back a
    /// protection that is in force, so that the chip erases the flash first:
    /// sections 4.6.1 and 4.6.2. Another size of the Load Flash does so too
    /// (PY32F002B Reference Manual V1.0 section 4.6.3).
    fn lifts_protection(&self, words: Options) -> Result<bool, PeripheralFault> {
        let (loaded, page) = (self.loaded, options(&self.traits, self.page));
        let (old, new) = (sdk_area(&self.traits, loaded), sdk_area(&self.traits, words));
        if old.is_some() && new.is_some() && old != new {
            return refused("changing the SDK area to another one (FLASH_SDKR)");
        }
        let resized = |words: Options| (words[BOOT] ^ loaded[BOOT]) & BOOT_SIZE != 0;
        if resized(page) {
            return refused(
                "programming the option bytes with a BOOT_SIZE that was programmed but never \
                 loaded (FLASH_BTCR)",
            );
        }
        let has_area = |words| sdk_area(&self.traits, words).is_some();
        let is_protected = |words| self.is_read_protected(words);
        let has: [&dyn Fn(Options) -> bool; 2] = [&has_area, &is_protected];
        if has.iter().any(|has| has(page) && !has(loaded) && !has(words)) {
            return refused(
                "taking back a read protection or an SDK area that was programmed but never \
                 loaded (FLASH_OPTR RDP, FLASH_SDKR)",
            );
        }
        Ok(resized(words) || has.iter().any(|has| has(loaded) && !has(words)))
    }

    /// Write a register, all of it.
    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::ACR => return self.acr_write(value, cx),
            // Only these say what a write during an operation does.
            reg::SR | reg::CR => {}
            _ if self.busy => {
                return refused("a write to a register of FLASH while FLASH_SR's BSY is set");
            }
            _ => {}
        }
        match offset {
            reg::KEYR => {
                if self.cr & LOCK == 0 {
                    return refused("a key in FLASH_KEYR while FLASH_CR is not locked");
                }
                if key(value, KEYS, &mut self.first_key)? {
                    self.cr &= !LOCK;
                }
            }
            reg::OPTKEYR => {
                if self.cr & LOCK != 0 || self.cr & OPTLOCK == 0 {
                    return refused(
                        "a key in FLASH_OPTKEYR with FLASH_CR locked or the option bytes unlocked",
                    );
                }
                if key(value, OPTION_KEYS, &mut self.first_option_key)? {
                    self.cr &= !OPTLOCK;
                }
            }
            reg::SR if value & !(EOP | WRPERR | OPTVERR | BSY) != 0 => {
                return refused("setting a reserved bit of FLASH_SR");
            }
            reg::SR => self.sr &= !value,
            reg::CR => return self.cr_write(value, cx),
            reg::BTCR if self.traits.is_f030 => return Err(self.names.no_model(offset)),
            reg::OPTR | reg::SDKR | reg::BTCR | reg::WRPR => {
                let word = ((offset - reg::OPTR) / 4) as usize;
                if (value ^ self.loaded[word]) & !self.traits.bits[word] != 0 {
                    return refused(
                        "a change of a reserved bit of FLASH_OPTR, FLASH_SDKR, FLASH_BORCR, \
                         FLASH_BTCR or FLASH_WRPR",
                    );
                }
                // PY32F031 Reference Manual V0.6 section 4.6.1: "The
                // configuration operation is ignored when the FLASH_SDKR
                // register is configured while the protection is active and the
                // protection is not released".
                let mut options = self.options;
                options[word] = value;
                let areas = [self.loaded, options].map(|options| sdk_area(&self.traits, options));
                let ignored = word == SDK
                    && self.traits.order == Order::F031
                    && areas.iter().all(Option::is_some);
                // Section 4.6.4: the option bytes are write-protected while
                // OPTLOCK is set.
                if self.cr & OPTLOCK == 0 && !ignored {
                    self.options = options;
                }
            }
            _ if self.base + offset == self.traits.option_start => {
                return self.option_start_write(cx);
            }
            reg::STCR if value & !SLEEP_TIME != 0 => {
                return refused("the flash's sleep (FLASH_STCR SLEEP_EN)");
            }
            reg::STCR => self.sleep_time = value,
            offset => {
                let Some(index) = TIMING.iter().position(|&register| register == offset) else {
                    return Err(self.names.no_model(offset));
                };
                if value & !self.traits.timing_bits[index] != 0 {
                    return refused("setting a reserved bit of FLASH_TS0 to FLASH_PRETPE");
                }
                self.timing[index] = value;
            }
        }
        Ok(())
    }

    /// Leave an access of the core until the operation is over.
    fn defer(&mut self, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        cx.defer()?;
        self.waiting = true;
        Ok(0)
    }

    /// The access that waited, now that the operation is over.
    fn perform(&mut self, access: &Deferred, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match access.write {
            Some(value) => self.write(access.addr, access.size, value, cx).map(|()| 0),
            None => self.read(access.addr, access.size, cx),
        }
    }
}

impl MemoryMapped for Regs {
    /// The flash's memory answers itself, but not while an operation has it
    /// closed.
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.is_flash(addr, cx) {
            return self.defer(cx);
        }
        self.address_check(addr)?;
        let (mask, shift) = lanes(addr, size);
        let options = self.traits.options;
        if (options..options + self.traits.page).contains(&addr) {
            if self.busy {
                return self.defer(cx);
            }
            let (word, offset) =
                ((addr - options) / self.traits.stride, (addr - options) % self.traits.stride);
            let word = word as usize;
            let is_reserved = word >= self.page.len()
                || self.traits.order == Order::Registers && self.traits.loads[word] == 0;
            if offset >= 4 || is_reserved {
                return refused("reading a reserved word of the option bytes");
            }
            return Ok((self.page[word] & mask) >> shift);
        }
        if let Some(page) = self.user_page(addr) {
            if self.busy {
                return self.defer(cx);
            }
            return Ok((self.user[((addr - page.address) / 4) as usize] & mask) >> shift);
        }
        Ok((self.register_read((addr - self.base) & !3, cx)? & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.is_flash(addr, cx) || self.is_user(addr) {
            return self.flash_write(addr, size, value, cx);
        }
        self.address_check(addr)?;
        let options = self.traits.options;
        if (options..options + self.traits.page).contains(&addr) {
            if addr == self.traits.option_start && size == Size::Word {
                if self.busy {
                    return refused("a write to the option bytes while FLASH_SR's BSY is set");
                }
                return self.option_start_write(cx);
            }
            return refused("a write to the option bytes other than through FLASH_OPTR");
        }
        let offset = addr - self.base;
        if offset & !3 == reg::ACR {
            let (mask, shift) = lanes(offset, size);
            let old = self.register_read(reg::ACR, cx)?;
            return self.acr_write(old & !mask | value << shift & mask, cx);
        }
        if size != Size::Word {
            return refused("a write to a register of FLASH narrower than a word");
        }
        // Section 4.2.3.1: "any attempt to write FLASH_CR register will cause
        // the AHB bus to stall until the BSY1 bit is cleared".
        if offset == reg::CR && self.busy {
            return self.defer(cx).map(|_| ());
        }
        self.register_write(offset, value, cx)
    }
}

impl Registers for Regs {
    /// Section 4.7.
    fn interrupts(&self, cycle: u64) -> u64 {
        let requests = |flag, enable| self.sr & flag != 0 && self.cr & enable != 0;
        let requested = requests(EOP, EOPIE) || requests(WRPERR, ERRIE);
        if requested && self.raised_at < cycle { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.busy {
            return refused("Stop mode while FLASH_SR's BSY is set, which delays the entry");
        }
        Ok(false)
    }

    /// A power reset and OBL_LAUNCH load the option bytes, section 4.4.2.
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        let (page, user, interrupted) = (self.page, self.user, self.busy);
        let loaded = match cause {
            Reset::PowerOn | Reset::OptionBytes => options(&self.traits, page),
            _ => self.loaded,
        };
        let user_is_locked = match cause {
            Reset::PowerOn => user[0] & 0xFFFF == USER_LOCK,
            _ => self.user_is_locked,
        };
        let kept = Regs { page, loaded, options: loaded, user, user_is_locked, ..initial.clone() };
        *self = Regs { interrupted, ..kept };
        // The chip has put back those it was built with.
        cx.shared_mut::<Shared>().options_load(self.options_for_others());
    }

    /// RCC's FLASHRST. As after a reset by software, the options are those of
    /// the last load.
    ///
    /// TODO: measure on hardware: what a fetch gets while the reset is held,
    /// and whether it reaches the option registers. The model has the core
    /// read on.
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().clocks.flash_latency_set(0)?;
        self.reset(initial, Reset::Software, cx);
        Ok(())
    }
}

#[cfg(test)]
mod brown_out_tests;
#[cfg(test)]
mod tests;
