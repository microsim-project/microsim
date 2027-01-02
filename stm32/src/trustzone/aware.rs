//! Which bits of RCC, PWR, SYSCFG, EXTI, the RTC, the GPIO ports, LPGPIO1,
//! OTFDEC1 and DBGMCU an access reaches, as the TrustZone-aware peripherals of
//! table 5 in RM0456 rev 7 decide it themselves. The models of TAMP and the
//! DMAs do so on their own.
//!
//! A bit that is out of reach reads 0 and keeps its value. Which are secure or
//! privileged goes by a peripheral's own SECCFGR and PRIVCFGR, which are here,
//! and by what others have as secure: RCC's clock and reset bits follow their
//! peripheral (section 11.5.1), PWR's pulls the pin (section 10.8.1), and
//! PWR_VOSR the choice of SYSCLK.
//!
//! PRIVCFGR works with TrustZone off too, and SECCFGR then reads 0 and ignores
//! writes (section 3.5.7).
//!
//! # Not modelled
//!
//! A fault: SYSCFG_CSLCKR's locks of the core's registers, and SYSCFG_RSSCMDR's
//! commands to the root security services.
// TODO: measure on hardware what no document says:
//
// - whether the clock bits of the GTZCs and of OTFDEC1 are always secure, as
//   here: TZIC and OTFDEC1 are
// - whether BKPSRAMEN goes by the watermark as SRAMxEN by the blocks, as here
// - whether an access to SYSCFG_RSSCMDR that is not Secure is an illegal one,
//   as here by section 15.2.2, which table 131 leaves out
// - whether a write to OTFDEC1 that is not Secure is an illegal one, as here
// - whether the clock of LPGPIO1 goes by the pins that can have a line, as
//   here, or by those that select it

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, Peripheral, Rights, Size};

use crate::dbg::u5::reg as freeze;
use crate::gtzc::{self, Source, Verdict};
use crate::rcc::lanes;
use crate::rtc::Protected;
use crate::{Description, PeripheralDescription, Shared, rtc};

/// SPRIV and NSPRIV of RCC_PRIVCFGR and PWR_PRIVCFGR: sections 11.8.52 and
/// 10.10.14.
const SPRIV: u32 = 1 << 0;
const NSPRIV: u32 = 1 << 1;

/// RCC_SECCFGR and PWR_SECCFGR, with the PRIVCFGR that goes with each.
#[derive(Clone, Copy, Debug, Default)]
struct Functions {
    secure: u32,
    privileged: u32,
}

impl Functions {
    /// The bits of a register out of reach, of which `secure` are those of
    /// secure functions.
    fn hidden(self, secure: u32, rights: Rights) -> u32 {
        let mut hidden = if rights.secure { 0 } else { secure };
        if !rights.privileged && self.privileged & SPRIV != 0 {
            hidden |= secure;
        }
        if !rights.privileged && self.privileged & NSPRIV != 0 {
            hidden |= !secure;
        }
        hidden
    }
}

/// What the peripherals have as secure and privileged.
#[derive(Clone, Debug, Default)]
pub struct State {
    rcc: Functions,
    pwr: Functions,
    /// EXTI_SECCFGR1, EXTI_PRIVCFGR1 and EXTI_LOCKR.
    secure_lines: u32,
    privileged_lines: u32,
    are_lines_locked: bool,
    /// SYSCFG_SECCFGR.
    syscfg: u32,
    /// GPIOx_SECCFGR of ports A to J, and what they reset to.
    pins: [u16; PORTS],
    pins_reset: [u16; PORTS],
    /// The enable bits of RCC, with whose they are: the offset of the register,
    /// the bit and the owner.
    clocks: Vec<(u32, u32, Owner)>,
    /// PRIV of OTFDEC_PRIVCFGR.
    are_otfdecs_privileged: [bool; 2],
    /// The lines of LPGPIO1, each with its port and its pin there.
    lines: Vec<(usize, usize, usize)>,
    /// The flash's security attribute, which the flash tells: section 7.5.5.
    pub is_flash_secure: bool,
    /// The secure channels of the GPDMA and of the LPDMA, which they tell.
    pub gpdma: u32,
    pub lpdma: u32,
    /// Whether something of TAMP is secure, which it tells.
    pub is_tamp_secure: bool,
}

const PORTS: usize = 10;

impl State {
    /// As after a reset of `chip`, with TrustZone on or not.
    pub(crate) fn new(chip: &Description, has_trustzone: bool) -> State {
        let mut state = State::default();
        for port in chip.peripherals.iter().filter(|_| has_trustzone) {
            if let Some(index) = port_of(&port.name) {
                let register = port.register("SECCFGR").expect("a port of a U5 has SECCFGR");
                // The description has bits 31:16 as reserved.
                state.pins_reset[index] = register.reset.value as u16;
            }
        }
        state.pins = state.pins_reset;
        let lines = chip.routes.iter().filter_map(|route| {
            let line = route.signal.strip_prefix("LPGPIO1_P")?.parse().ok()?;
            let (port, pin) = route.pin.strip_prefix('P')?.split_at(1);
            Some((line, port_of(&format!("GPIO{port}"))?, pin.parse().ok()?))
        });
        state.lines = lines.collect();
        let is_there = |(.., owner): &(u32, u32, Owner)| match owner {
            Owner::Securable(_) => chip.peripheral("OTG_HS").is_some(),
            Owner::Sram(2) => chip.sram3.is_some(),
            Owner::Sram(4) => chip.sram5.is_some(),
            _ => true,
        };
        let gates = chip.gates.iter();
        let owned = gates
            .filter_map(|gate| Some((gate.register, 1 << gate.bit, Owner::of(&gate.peripheral)?)));
        state.clocks = owned.chain(MORE_CLOCKS.into_iter().filter(is_there)).collect();
        state
    }

    /// The secure pins of the port `letter`, a bit each.
    pub(crate) fn secure_pins(&self, letter: char) -> u16 {
        self.pins[letter as usize - 'A' as usize]
    }

    /// The secure lines of LPGPIO1: its security "is directly issued from
    /// GPIOx_SECCFGR" (section 14.3.5).
    fn secure_lines_of_lpgpio(&self) -> u32 {
        let secure = self.lines.iter().filter(|&&(_, port, pin)| self.pins[port] >> pin & 1 != 0);
        secure.fold(0, |lines, (line, ..)| lines | 1 << line)
    }
}

/// The place of the port `name`, such as `"GPIOA"`, in [`State::pins`].
fn port_of(name: &str) -> Option<usize> {
    let letter = name.strip_prefix("GPIO")?.bytes().next()?;
    Some(usize::from(letter - b'A'))
}

// ---- whose RCC's bits are ----

/// Whose a clock or reset bit of RCC is, which is secure as that is.
#[derive(Clone, Copy, Debug)]
enum Owner {
    /// "For securable peripherals by TZSC", section 11.5.1.
    Securable(Source),
    /// "The GPIO clock and reset control bits in the RCC are automatically
    /// configured as secure as soon as at least one I/O in the GPIO is secure"
    /// (section 13.3.18).
    Port(usize),
    /// "As soon as at least one function is configured to be secure, the PWR
    /// clock control is also secure in the RCC" (section 10.8.1).
    Pwr,
    /// SYSCFGSEC, section 15.3.1.
    Syscfg,
    /// Section 7.5.5.
    Flash,
    /// An SRAM behind an MPCBB, by its place among them.
    Sram(usize),
    BackupSram,
    Gpdma,
    Lpdma,
    /// The RTC and TAMP, which share their bits. "As soon as at least one
    /// function is configured to be secured", sections 63.3.4 and 64.4.5.
    RtcAndTamp,
    /// "As soon as at least one I/O with LPGPIO alternate function is secure",
    /// section 14.3.6.
    Lpgpio,
    /// The GTZCs and OTFDEC1, which are secure whatever their setup.
    Always,
}

impl Owner {
    /// The owner of the bits of the peripheral `name`. One without an owner has
    /// nothing that can be secure in the model, or shares its bits with one
    /// that has.
    fn of(name: &str) -> Option<Owner> {
        if let Some(source) = gtzc::securable(name) {
            return Some(Owner::Securable(source));
        }
        match name {
            "PWR" => Some(Owner::Pwr),
            "SYSCFG" => Some(Owner::Syscfg),
            "FLASH" => Some(Owner::Flash),
            "GPDMA1" => Some(Owner::Gpdma),
            "LPDMA1" => Some(Owner::Lpdma),
            "RTC" | "TAMP" => Some(Owner::RtcAndTamp),
            "LPGPIO1" => Some(Owner::Lpgpio),
            "OTFDEC1" | "OTFDEC2" => Some(Owner::Always),
            _ if name.starts_with("GTZC") => Some(Owner::Always),
            _ => port_of(name).map(Owner::Port),
        }
    }

    fn is_secure(self, shared: &Shared) -> bool {
        let (state, gtzc) = (&shared.u5.aware, &shared.u5.gtzc);
        match self {
            Owner::Securable(source) => gtzc.is_secure(source),
            Owner::Port(port) => state.pins[port] != 0,
            Owner::Pwr => state.pwr.secure != 0,
            Owner::Syscfg => state.syscfg & SYSCFGSEC != 0,
            Owner::Flash => state.is_flash_secure,
            Owner::Sram(sram) => gtzc.is_sram_clock_secure(sram),
            Owner::BackupSram => gtzc.is_backup_sram_secure(),
            Owner::Gpdma => state.gpdma != 0,
            Owner::Lpdma => state.lpdma != 0,
            Owner::RtcAndTamp => shared.rtc_protected.secure != 0 || state.is_tamp_secure,
            Owner::Lpgpio => state.secure_lines_of_lpgpio() != 0,
            Owner::Always => true,
        }
    }
}

// ---- RCC ----

/// The offsets of RCC's registers.
mod rcc {
    pub const CR: u32 = 0x00;
    pub const ICSCR1: u32 = 0x08;
    pub const ICSCR2: u32 = 0x0C;
    pub const ICSCR3: u32 = 0x10;
    pub const CRRCR: u32 = 0x14;
    pub const CFGR1: u32 = 0x1C;
    pub const CFGR2: u32 = 0x20;
    pub const CFGR3: u32 = 0x24;
    pub const PLL1CFGR: u32 = 0x28;
    pub const PLL2CFGR: u32 = 0x2C;
    pub const PLL3CFGR: u32 = 0x30;
    pub const PLL1DIVR: u32 = 0x34;
    pub const PLL1FRACR: u32 = 0x38;
    pub const PLL2DIVR: u32 = 0x3C;
    pub const PLL2FRACR: u32 = 0x40;
    pub const PLL3DIVR: u32 = 0x44;
    pub const PLL3FRACR: u32 = 0x48;
    pub const CIER: u32 = 0x50;
    pub const CIFR: u32 = 0x54;
    pub const CICR: u32 = 0x58;
    pub const AHB1RSTR: u32 = 0x60;
    pub const AHB1ENR: u32 = 0x88;
    pub const AHB2ENR1: u32 = 0x8C;
    pub const AHB2ENR2: u32 = 0x90;
    pub const AHB3ENR: u32 = 0x94;
    pub const AHB1SMENR: u32 = 0xB0;
    pub const SRDAMR: u32 = 0xD8;
    pub const CCIPR1: u32 = 0xE0;
    pub const CCIPR2: u32 = 0xE4;
    pub const CCIPR3: u32 = 0xE8;
    pub const BDCR: u32 = 0xF0;
    pub const CSR: u32 = 0xF4;
    pub const SECCFGR: u32 = 0x110;
    pub const PRIVCFGR: u32 = 0x114;
    /// The reset registers are as far apart as the enable registers, and those
    /// of Sleep and Stop mode: sections 11.8.21 to 11.8.44.
    pub const RESETS: std::ops::Range<u32> = AHB1RSTR..AHB1RSTR + BANK;
    pub const ENABLES: std::ops::Range<u32> = AHB1ENR..AHB1ENR + BANK;
    pub const SLEEPS: std::ops::Range<u32> = AHB1SMENR..AHB1SMENR + BANK;
    const BANK: u32 = 0x24;
}

/// BKPSRAMEN, SRAM1EN to SRAM5EN, and OTGHSPHYEN of the PHY of the OTG_HS,
/// sections 11.8.29 to 11.8.32.
const MORE_CLOCKS: [(u32, u32, Owner); 7] = [
    (rcc::AHB1ENR, 1 << 28, Owner::BackupSram),
    (rcc::AHB1ENR, 1 << 31, Owner::Sram(0)),
    (rcc::AHB2ENR1, 1 << 15, Owner::Securable(gtzc::OTG)),
    (rcc::AHB2ENR1, 1 << 30, Owner::Sram(1)),
    (rcc::AHB2ENR1, 1 << 31, Owner::Sram(2)),
    (rcc::AHB3ENR, 1 << 31, Owner::Sram(3)),
    (rcc::AHB2ENR2, 1 << 31, Owner::Sram(4)),
];

/// RTCAPBAMEN, LPGPIO1AMEN, LPDMA1AMEN and SRAM4AMEN of RCC_SRDAMR, section
/// 11.8.45.
const AUTONOMOUS: [(u32, Owner); 4] = [
    (1 << 21, Owner::RtcAndTamp),
    (1 << 26, Owner::Lpgpio),
    (1 << 28, Owner::Lpdma),
    (1 << 31, Owner::Sram(3)),
];

/// RTCSEL, RTCEN and BDRST of RCC_BDCR, section 11.8.49.
const RTC_CLOCK: u32 = 0b11 << 8 | 1 << 15 | 1 << 16;

// RCC_SECCFGR, section 11.8.51.
const HSISEC: u32 = 1 << 0;
const HSESEC: u32 = 1 << 1;
const MSISEC: u32 = 1 << 2;
const LSISEC: u32 = 1 << 3;
const LSESEC: u32 = 1 << 4;
const SYSCLKSEC: u32 = 1 << 5;
const PRESCSEC: u32 = 1 << 6;
const PLL1SEC: u32 = 1 << 7;
const PLL2SEC: u32 = 1 << 8;
const PLL3SEC: u32 = 1 << 9;
const ICLKSEC: u32 = 1 << 10;
const HSI48SEC: u32 = 1 << 11;
const RMVFSEC: u32 = 1 << 12;
const RCC_SECCFGR: u32 = 0x1FFF;

/// The bits that each of RCC_SECCFGR makes secure: table 117. RCC_CIER,
/// RCC_CIFR and RCC_CICR are in [`READY_FLAGS`].
const SECURED: &[(u32, u32, u32)] = &[
    (HSISEC, rcc::CR, 0b111 << 8),
    (HSISEC, rcc::ICSCR3, u32::MAX),
    (HSESEC, rcc::CR, 0b1_1111 << 16),
    (MSISEC, rcc::CR, 0xFF),
    (MSISEC, rcc::ICSCR1, u32::MAX),
    (MSISEC, rcc::ICSCR2, u32::MAX),
    (MSISEC, rcc::CSR, 0xFF00),
    (LSISEC, rcc::BDCR, 0b1_1111 << 24),
    (LSESEC, rcc::BDCR, 0b11 << 24 | 0b1_1000_1111_1111),
    (SYSCLKSEC, rcc::CFGR1, 0x7F00_003F),
    (SYSCLKSEC, rcc::CCIPR1, 0b11 << 22),
    (PRESCSEC, rcc::CFGR2, 0x77F),
    (PRESCSEC, rcc::CFGR3, 0b111 << 4),
    (PLL1SEC, rcc::PLL1CFGR, u32::MAX),
    (PLL1SEC, rcc::PLL1DIVR, u32::MAX),
    (PLL1SEC, rcc::PLL1FRACR, u32::MAX),
    (PLL1SEC, rcc::CR, 0b11 << 24),
    (PLL2SEC, rcc::PLL2CFGR, u32::MAX),
    (PLL2SEC, rcc::PLL2DIVR, u32::MAX),
    (PLL2SEC, rcc::PLL2FRACR, u32::MAX),
    (PLL2SEC, rcc::CR, 0b11 << 26),
    (PLL3SEC, rcc::PLL3CFGR, u32::MAX),
    (PLL3SEC, rcc::PLL3DIVR, u32::MAX),
    (PLL3SEC, rcc::PLL3FRACR, u32::MAX),
    (PLL3SEC, rcc::CR, 0b11 << 28),
    (HSI48SEC, rcc::CR, 0b11 << 12),
    (HSI48SEC, rcc::CRRCR, u32::MAX),
    (ICLKSEC, rcc::CCIPR1, 0b11 << 26),
    (RMVFSEC, rcc::CSR, 1 << 23),
];

/// The flags of RCC_CIFR that each bit of RCC_SECCFGR makes secure, which have
/// the same places in RCC_CIER and RCC_CICR: table 117. CSSF has no enable.
const READY_FLAGS: &[(u32, u32)] = &[
    (LSISEC, 1 << 0),
    (LSESEC, 1 << 1),
    (MSISEC, 1 << 2 | 1 << 11),
    (HSISEC, 1 << 3),
    (HSESEC, 1 << 4 | 1 << 10),
    (HSI48SEC, 1 << 5),
    (PLL1SEC, 1 << 6),
    (PLL2SEC, 1 << 7),
    (PLL3SEC, 1 << 8),
];
/// SHSIRDYF, and SHSION and SHSIRDY of RCC_CR: "The SHSI configuration and
/// status bits are secured wen the SAES is configured as secure" (section
/// 11.5.1).
const SHSI_FLAG: u32 = 1 << 12;
const SHSI: u32 = 0b11 << 14;

/// The peripherals of the fields that select a kernel clock, and of those of
/// RCC_SRDAMR: sections 11.8.45 to 11.8.48. A field of several is secure as one
/// of them is.
const SELECTIONS: &[(u32, u32, &[&str])] = &[
    (rcc::SRDAMR, 1 << 5, &["SPI3"]),
    (rcc::SRDAMR, 1 << 6, &["LPUART1"]),
    (rcc::SRDAMR, 1 << 7, &["I2C3"]),
    (rcc::SRDAMR, 1 << 11, &["LPTIM1"]),
    (rcc::SRDAMR, 1 << 12, &["LPTIM3"]),
    (rcc::SRDAMR, 1 << 13, &["LPTIM4"]),
    (rcc::SRDAMR, 1 << 14, &["OPAMP"]),
    (rcc::SRDAMR, 1 << 15, &["COMP"]),
    (rcc::SRDAMR, 1 << 20, &["VREFBUF"]),
    (rcc::SRDAMR, 1 << 25, &["ADC4"]),
    (rcc::SRDAMR, 1 << 27, &["DAC1"]),
    (rcc::SRDAMR, 1 << 29, &["ADF1"]),
    (rcc::CCIPR1, 0b11, &["USART1"]),
    (rcc::CCIPR1, 0b11 << 2, &["USART2"]),
    (rcc::CCIPR1, 0b11 << 4, &["USART3"]),
    (rcc::CCIPR1, 0b11 << 6, &["UART4"]),
    (rcc::CCIPR1, 0b11 << 8, &["UART5"]),
    (rcc::CCIPR1, 0b11 << 10, &["I2C1"]),
    (rcc::CCIPR1, 0b11 << 12, &["I2C2"]),
    (rcc::CCIPR1, 0b11 << 14, &["I2C4"]),
    (rcc::CCIPR1, 0b11 << 16, &["SPI2"]),
    (rcc::CCIPR1, 0b11 << 18, &["LPTIM2"]),
    (rcc::CCIPR1, 0b11 << 20, &["SPI1"]),
    (rcc::CCIPR1, 0b11 << 24, &["FDCAN1"]),
    (rcc::CCIPR1, 0b111 << 29, &["TIM16", "TIM17", "LPTIM2"]),
    (rcc::CCIPR2, 0b111, &["MDF1"]),
    (rcc::CCIPR2, 0b111 << 5, &["SAI1"]),
    (rcc::CCIPR2, 0b111 << 8, &["SAI2"]),
    (rcc::CCIPR2, 1 << 11, &["SAES"]),
    (rcc::CCIPR2, 0b11 << 12, &["RNG"]),
    (rcc::CCIPR2, 1 << 14, &["SDMMC1", "SDMMC2"]),
    (rcc::CCIPR2, 0b11 << 16, &["USART6"]),
    (rcc::CCIPR2, 0b11 << 20, &["OCTOSPI1", "OCTOSPI2"]),
    (rcc::CCIPR2, 0b11 << 22, &["HSPI1"]),
    (rcc::CCIPR2, 0b11 << 24, &["I2C5"]),
    (rcc::CCIPR2, 0b11 << 26, &["I2C6"]),
    (rcc::CCIPR2, 0b11 << 30, &["OTG_HS"]),
    (rcc::CCIPR3, 0b111, &["LPUART1"]),
    (rcc::CCIPR3, 0b11 << 3, &["SPI3"]),
    (rcc::CCIPR3, 0b11 << 6, &["I2C3"]),
    (rcc::CCIPR3, 0b11 << 8, &["LPTIM3", "LPTIM4"]),
    (rcc::CCIPR3, 0b11 << 10, &["LPTIM1"]),
    (rcc::CCIPR3, 0b111 << 12, &["ADC1", "ADC4", "DAC1"]),
    (rcc::CCIPR3, 1 << 15, &["DAC1"]),
    (rcc::CCIPR3, 0b111 << 16, &["ADF1"]),
];

/// Whether the analog switch between GPIO `pin` of the port `letter` and an
/// input of the peripheral `name` stays open, as the pin is secure and the
/// peripheral is not: table 13 and section 13.3.18.
pub(crate) fn is_switch_blocked((letter, pin): (char, usize), name: &str, shared: &Shared) -> bool {
    let is_pin_secure = shared.u5.aware.secure_pins(letter) >> pin & 1 != 0;
    is_pin_secure && !is_one_secure(&[name], shared)
}

/// Whether a TZSC has one of the peripherals `names` as secure.
fn is_one_secure(names: &[&str], shared: &Shared) -> bool {
    let gtzc = &shared.u5.gtzc;
    names.iter().any(|name| gtzc::securable(name).is_some_and(|source| gtzc.is_secure(source)))
}

/// The flags of RCC_CIFR that are secure, for which RCC requests RCC_S: table
/// 118.
pub(crate) fn secure_ready_flags(shared: &Shared) -> u32 {
    let secure = shared.u5.aware.rcc.secure;
    let flags = READY_FLAGS.iter().filter(|(function, _)| secure & function != 0);
    let shsi = if is_one_secure(&["SAES"], shared) { SHSI_FLAG } else { 0 };
    flags.fold(shsi, |flags, (_, flag)| flags | flag)
}

/// The bits of RCC's register at `offset` that are secure.
fn rcc_secure(offset: u32, shared: &Shared) -> u32 {
    let state = &shared.u5.aware;
    if matches!(offset, rcc::CIER | rcc::CIFR | rcc::CICR) {
        return secure_ready_flags(shared);
    }
    let mut secure = SECURED
        .iter()
        .filter(|(function, at, _)| *at == offset && state.rcc.secure & function != 0)
        .fold(0, |bits, (.., of)| bits | of);
    if offset == rcc::CR && is_one_secure(&["SAES"], shared) {
        secure |= SHSI;
    }
    if offset == rcc::SRDAMR {
        let owned = AUTONOMOUS.iter().filter(|(_, owner)| owner.is_secure(shared));
        secure |= owned.fold(0, |bits, (bit, _)| bits | bit);
    }
    if offset == rcc::BDCR && Owner::RtcAndTamp.is_secure(shared) {
        secure |= RTC_CLOCK;
    }
    let banks = [rcc::RESETS, rcc::ENABLES, rcc::SLEEPS];
    if let Some(bank) = banks.iter().find(|bank| bank.contains(&offset)) {
        let enable = offset - bank.start + rcc::ENABLES.start;
        let owned =
            state.clocks.iter().filter(|(at, _, owner)| *at == enable && owner.is_secure(shared));
        secure |= owned.fold(0, |bits, (_, bit, _)| bits | bit);
    }
    let selections =
        SELECTIONS.iter().filter(|(at, _, of)| *at == offset && is_one_secure(of, shared));
    selections.fold(secure, |bits, (_, of, _)| bits | of)
}

// ---- PWR ----

/// The offsets of PWR's registers.
mod pwr {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const CR3: u32 = 0x08;
    pub const VOSR: u32 = 0x0C;
    pub const SVMCR: u32 = 0x10;
    pub const WUCR1: u32 = 0x14;
    pub const WUCR2: u32 = 0x18;
    pub const WUCR3: u32 = 0x1C;
    pub const BDCR1: u32 = 0x20;
    pub const DBPR: u32 = 0x28;
    pub const UCPDR: u32 = 0x2C;
    pub const SECCFGR: u32 = 0x30;
    pub const PRIVCFGR: u32 = 0x34;
    pub const SR: u32 = 0x38;
    pub const SVMSR: u32 = 0x3C;
    pub const BDSR: u32 = 0x40;
    pub const WUSR: u32 = 0x44;
    pub const WUSCR: u32 = 0x48;
    pub const APCR: u32 = 0x4C;
    pub const PUCRA: u32 = 0x50;
    pub const PDCRJ: u32 = 0x9C;
    pub const CR4: u32 = 0xA8;
}

// PWR_SECCFGR, section 10.10.13.
const WUPSEC: u32 = 0xFF;
const LPMSEC: u32 = 1 << 12;
const VDMSEC: u32 = 1 << 13;
const VBSEC: u32 = 1 << 14;
const APCSEC: u32 = 1 << 15;
const PWR_SECCFGR: u32 = WUPSEC | LPMSEC | VDMSEC | VBSEC | APCSEC;

/// USBBOOSTRDY, BOOSTRDY and VOSRDY of PWR_VOSR, section 10.10.4.
const VOS_READY: u32 = 0b111 << 13;
/// VOS, BOOSTEN, USBPWREN, USBBOOSTEN and VDD11USBDIS. Table 109 lacks the
/// last, which section 10.10.4 has with the others.
const VOS: u32 = 0b11_1111 << 16;

/// The bits of PWR's register at `offset` that are secure: table 109.
fn pwr_secure(offset: u32, shared: &Shared) -> u32 {
    let state = &shared.u5.aware;
    let secure = state.pwr.secure;
    let all_if = |function: u32| if secure & function != 0 { u32::MAX } else { 0 };
    match offset {
        pwr::CR1 | pwr::CR2 | pwr::CR4 => all_if(LPMSEC),
        // CSSF.
        pwr::SR => all_if(LPMSEC) & 1,
        pwr::CR3 | pwr::SVMCR => all_if(VDMSEC),
        pwr::BDCR1..=pwr::DBPR => all_if(VBSEC),
        // "When UCPD1SEC = 1 in TZSC_SECCFGR", section 10.10.12.
        pwr::UCPDR if shared.u5.gtzc.is_secure(gtzc::UCPD1) => u32::MAX,
        pwr::APCR => all_if(APCSEC),
        pwr::WUCR1 | pwr::WUCR2 | pwr::WUSCR => secure & WUPSEC,
        pwr::WUCR3 => fields(secure & WUPSEC, 2),
        pwr::VOSR if state.rcc.secure & SYSCLKSEC != 0 => VOS,
        pwr::PUCRA..=pwr::PDCRJ => state.pins[(offset - pwr::PUCRA) as usize / 8].into(),
        _ => 0,
    }
}

/// The bits of PWR's register at `offset` that everybody may read: "can be read
/// with privileged or unprivileged accesses" (section 10.8.2).
fn pwr_readable(offset: u32) -> u32 {
    match offset {
        pwr::SR | pwr::SVMSR | pwr::BDSR | pwr::WUSR => u32::MAX,
        pwr::VOSR => VOS_READY,
        _ => 0,
    }
}

/// The fields of `width` bits, from the lowest, of the bits that are set in
/// `bits`.
fn fields(bits: u32, width: u32) -> u32 {
    let field = (1 << width) - 1;
    let set = (0..32 / width).filter(|index| bits >> index & 1 != 0);
    set.fold(0, |fields, index| fields | field << (index * width))
}

// ---- the GPIO ports ----

/// The offsets of a port's registers.
mod gpio {
    pub const MODER: u32 = 0x00;
    pub const OSPEEDR: u32 = 0x08;
    pub const PUPDR: u32 = 0x0C;
    pub const ODR: u32 = 0x14;
    pub const BSRR: u32 = 0x18;
    pub const AFRL: u32 = 0x20;
    pub const AFRH: u32 = 0x24;
    pub const SECCFGR: u32 = 0x30;
}

/// The bits of a port's register at `offset` that are those of `pins`: table
/// 128.
fn port_bits(offset: u32, pins: u16) -> u32 {
    let pins = u32::from(pins);
    match offset {
        gpio::MODER | gpio::OSPEEDR | gpio::PUPDR => fields(pins, 2),
        gpio::BSRR => pins | pins << 16,
        gpio::AFRL => fields(pins, 4),
        gpio::AFRH => fields(pins >> 8, 4),
        _ => pins,
    }
}

// ---- EXTI ----

/// The offsets of EXTI's registers.
mod exti {
    pub const RPR1: u32 = 0x0C;
    pub const FPR1: u32 = 0x10;
    pub const SECCFGR1: u32 = 0x14;
    pub const PRIVCFGR1: u32 = 0x18;
    pub const EXTICR1: u32 = 0x60;
    pub const EXTICR4: u32 = 0x6C;
    pub const LOCKR: u32 = 0x70;
}

/// The lines that EXTI_SECCFGR1 and EXTI_PRIVCFGR1 have: sections 23.6.6 and
/// 23.6.7.
const LINES: u32 = 0x03FF_FFFF;

/// The bits of EXTI's register at `offset` that are those of `lines`: table
/// 191.
fn line_bits(offset: u32, lines: u32) -> u32 {
    match offset {
        exti::EXTICR1..=exti::EXTICR4 => fields(lines >> (offset - exti::EXTICR1) & 0xF, 8),
        _ => lines,
    }
}

// ---- SYSCFG ----

/// The offsets of SYSCFG's registers.
mod syscfg {
    pub const SECCFGR: u32 = 0x00;
    pub const CFGR1: u32 = 0x04;
    pub const FPUIMR: u32 = 0x08;
    pub const CNSLCKR: u32 = 0x0C;
    pub const CSLCKR: u32 = 0x10;
    pub const CFGR2: u32 = 0x14;
    pub const MESR: u32 = 0x18;
    pub const CCCSR: u32 = 0x1C;
    pub const CCVR: u32 = 0x20;
    pub const CCCR: u32 = 0x24;
    pub const RSSCMDR: u32 = 0x2C;
    pub const OTGHSPHYCR: u32 = 0x74;
    pub const OTGHSPHYTUNER2: u32 = 0x7C;
}

// SYSCFG_SECCFGR, section 15.3.1.
const SYSCFGSEC: u32 = 1 << 0;
const CLASSBSEC: u32 = 1 << 1;
const FPUSEC: u32 = 1 << 3;

/// What becomes of an access to SYSCFG's register at `offset`: table 131.
fn syscfg_verdict(offset: u32, rights: Rights, shared: &Shared) -> Verdict {
    let secure = shared.u5.aware.syscfg;
    let is_secure = match offset {
        syscfg::CSLCKR | syscfg::RSSCMDR => shared.u5.gtzc.has_trustzone(),
        syscfg::FPUIMR => secure & FPUSEC != 0,
        syscfg::CFGR2 => secure & CLASSBSEC != 0,
        syscfg::MESR | syscfg::CCCSR | syscfg::CCVR | syscfg::CCCR => secure & SYSCFGSEC != 0,
        syscfg::OTGHSPHYCR | syscfg::OTGHSPHYTUNER2 => shared.u5.gtzc.is_secure(gtzc::OTG),
        _ => false,
    };
    let is_privileged = matches!(offset, syscfg::FPUIMR | syscfg::CNSLCKR | syscfg::CSLCKR);
    if is_secure && !rights.secure {
        Verdict::Illegal
    } else if is_privileged && !rights.privileged {
        Verdict::Denied
    } else {
        Verdict::Open
    }
}

/// The bits of SYSCFG_CFGR1 that are secure: section 15.3.2. PBx_FMP goes by
/// the pin, and BOOSTEN and ANASWVDD by the ADCs.
fn cfgr1_secure(shared: &Shared) -> u32 {
    let pins = u32::from(shared.u5.aware.secure_pins('B'));
    let switches = if is_one_secure(&["ADC1", "ADC4"], shared) { 0b11 << 8 } else { 0 };
    (pins >> 6 & 0xF) << 16 | switches
}

// ---- OTFDEC1 ----

/// The offset of OTFDEC_PRIVCFGR.
const OTFDEC_PRIVCFGR: u32 = 0x10;

/// What becomes of an access to a register of an OTFDEC but OTFDEC_PRIVCFGR.
/// "Any application (secure or nonsecure) can verify the initialization
/// context" (section 3.5.5), and "Nonsecure AHB write access […] is discarded"
/// (section 52.6.3).
fn otfdec_verdict(index: usize, reads: bool, rights: Rights, shared: &Shared) -> Verdict {
    if !reads && !rights.secure && shared.u5.gtzc.has_trustzone() {
        Verdict::Illegal
    } else if shared.u5.aware.are_otfdecs_privileged[index] && !rights.privileged {
        Verdict::Denied
    } else {
        Verdict::Open
    }
}

// ---- the RTC ----

/// What becomes of an access to a register of the RTC: "In case the register
/// has a global protection", an access that is not Secure is an illegal one,
/// and "In case only a few bits of the register are protected […], no
/// notification is generated" (section 63.3.4).
fn rtc_verdict(offset: u32, reads: bool, rights: Rights, shared: &Shared) -> Verdict {
    let Protected { secure, privileged } = shared.rtc_protected;
    let is_closed = |functions, by_privilege| {
        rtc::u5::hidden(offset, reads, functions, by_privilege) == u32::MAX
    };
    if !rights.secure && is_closed(secure, false) {
        Verdict::Illegal
    } else if !rights.privileged && is_closed(privileged, true) {
        Verdict::Denied
    } else {
        Verdict::Open
    }
}

// ---- DBGMCU ----

/// The bits of DBGMCU's freeze registers, with whose they are: section 75.12.4.
const FREEZES: &[(u32, u32, &str)] = &[
    (freeze::APB1LFZR, 1 << 0, "TIM2"),
    (freeze::APB1LFZR, 1 << 1, "TIM3"),
    (freeze::APB1LFZR, 1 << 2, "TIM4"),
    (freeze::APB1LFZR, 1 << 3, "TIM5"),
    (freeze::APB1LFZR, 1 << 4, "TIM6"),
    (freeze::APB1LFZR, 1 << 5, "TIM7"),
    (freeze::APB1LFZR, 1 << 11, "WWDG"),
    (freeze::APB1LFZR, 1 << 12, "IWDG"),
    (freeze::APB1LFZR, 1 << 21, "I2C1"),
    (freeze::APB1LFZR, 1 << 22, "I2C2"),
    (freeze::APB1HFZR, 1 << 1, "I2C4"),
    (freeze::APB1HFZR, 1 << 5, "LPTIM2"),
    (freeze::APB1HFZR, 1 << 6, "I2C5"),
    (freeze::APB1HFZR, 1 << 7, "I2C6"),
    (freeze::APB2FZR, 1 << 11, "TIM1"),
    (freeze::APB2FZR, 1 << 13, "TIM8"),
    (freeze::APB2FZR, 1 << 16, "TIM15"),
    (freeze::APB2FZR, 1 << 17, "TIM16"),
    (freeze::APB2FZR, 1 << 18, "TIM17"),
    (freeze::APB3FZR, 1 << 10, "I2C3"),
    (freeze::APB3FZR, 1 << 17, "LPTIM1"),
    (freeze::APB3FZR, 1 << 18, "LPTIM3"),
    (freeze::APB3FZR, 1 << 19, "LPTIM4"),
];
const DBG_RTC_STOP: u32 = 1 << 30;

/// The bits of DBGMCU's register at `offset` that are of something secure,
/// which "can only be modified by a secure access" (section 75.12.3).
fn dbgmcu_secure(offset: u32, shared: &Shared) -> u32 {
    let of_peripherals =
        FREEZES.iter().filter(|(at, _, name)| *at == offset && is_one_secure(&[name], shared));
    let others = match offset {
        freeze::APB3FZR if shared.rtc_protected.secure != 0 => DBG_RTC_STOP,
        freeze::AHB1FZR => shared.u5.aware.gpdma,
        freeze::AHB3FZR => shared.u5.aware.lpdma,
        _ => 0,
    };
    of_peripherals.fold(others, |bits, (_, bit, _)| bits | bit)
}

// ---- accesses ----

/// A peripheral that has rules of its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Aware {
    Rcc,
    Pwr,
    Syscfg,
    Exti,
    Rtc,
    /// OTFDEC1 or OTFDEC2, by its place.
    Otfdec(usize),
    Lpgpio,
    Dbgmcu,
    /// A GPIO port, by its place among them.
    Port(usize),
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// `new` with the bits of `kept` as they are in `old`.
fn merge(old: u32, new: u32, kept: u32) -> u32 {
    old & kept | new & !kept
}

impl Aware {
    /// The rules of `peripheral`, if it has any here. A port has none with
    /// TrustZone off, nor have LPGPIO1 and DBGMCU: "All GPIO registers can be
    /// read and written by privileged and unprivileged accesses" (section
    /// 13.3.19).
    pub(super) fn of(peripheral: &PeripheralDescription, has_trustzone: bool) -> Option<Aware> {
        match peripheral.kind.as_str() {
            "rcc" => Some(Aware::Rcc),
            "pwr" => Some(Aware::Pwr),
            "syscfg" => Some(Aware::Syscfg),
            "exti" => Some(Aware::Exti),
            "rtc" => Some(Aware::Rtc),
            "otfdec" => Some(Aware::Otfdec(crate::instance_index(&peripheral.name))),
            "lpgpio" if has_trustzone => Some(Aware::Lpgpio),
            "dbgmcu" if has_trustzone => Some(Aware::Dbgmcu),
            "gpio" if has_trustzone => port_of(&peripheral.name).map(Aware::Port),
            _ => None,
        }
    }

    /// What the TZIC has the peripheral's registers as. It has none for those
    /// that hide only bits.
    fn source(self) -> Source {
        match self {
            Aware::Rcc => gtzc::RCC,
            Aware::Pwr => gtzc::PWR,
            Aware::Syscfg => gtzc::SYSCFG,
            Aware::Exti => gtzc::EXTI,
            Aware::Rtc => gtzc::RTC,
            Aware::Otfdec(index) => [gtzc::OTFDEC1, gtzc::OTFDEC2][index],
            Aware::Lpgpio | Aware::Dbgmcu | Aware::Port(_) => {
                unreachable!("a peripheral without illegal accesses")
            }
        }
    }

    /// Whether the register at `offset` is kept here.
    fn is_own(self, offset: u32) -> bool {
        match self {
            Aware::Rcc => matches!(offset, rcc::SECCFGR | rcc::PRIVCFGR),
            Aware::Pwr => matches!(offset, pwr::SECCFGR | pwr::PRIVCFGR),
            Aware::Syscfg => {
                matches!(offset, syscfg::SECCFGR | syscfg::CSLCKR | syscfg::RSSCMDR)
            }
            Aware::Exti => matches!(offset, exti::SECCFGR1 | exti::PRIVCFGR1 | exti::LOCKR),
            Aware::Rtc => matches!(offset, rtc::u5::reg::SECCFGR | rtc::u5::reg::PRIVCFGR),
            Aware::Otfdec(_) => offset == OTFDEC_PRIVCFGR,
            Aware::Lpgpio | Aware::Dbgmcu => false,
            Aware::Port(_) => offset == gpio::SECCFGR,
        }
    }

    /// What becomes of an access to the whole register at `offset`.
    fn verdict(self, offset: u32, reads: bool, rights: Rights, shared: &Shared) -> Verdict {
        match self {
            Aware::Syscfg => syscfg_verdict(offset, rights, shared),
            Aware::Otfdec(index) => otfdec_verdict(index, reads, rights, shared),
            Aware::Rtc => rtc_verdict(offset, reads, rights, shared),
            _ => Verdict::Open,
        }
    }

    /// The bits of the register at `offset` out of reach of a read or a write,
    /// if the access reaches others.
    pub(super) fn hidden(self, offset: u32, reads: bool, rights: Rights, shared: &Shared) -> u32 {
        let state = &shared.u5.aware;
        // With TrustZone off, nothing is secure.
        let if_on = |secure: u32| if shared.u5.gtzc.has_trustzone() { secure } else { 0 };
        match self {
            Aware::Rcc => state.rcc.hidden(if_on(rcc_secure(offset, shared)), rights),
            Aware::Pwr => {
                let readable = if reads { pwr_readable(offset) } else { 0 };
                state.pwr.hidden(if_on(pwr_secure(offset, shared)), rights) & !readable
            }
            Aware::Syscfg if offset == syscfg::CFGR1 && !rights.secure => cfgr1_secure(shared),
            Aware::Syscfg | Aware::Otfdec(_) => 0,
            Aware::Exti => {
                let secure = if rights.secure { 0 } else { state.secure_lines };
                let privileged = if rights.privileged { 0 } else { state.privileged_lines };
                line_bits(offset, secure | privileged)
            }
            Aware::Rtc => {
                let Protected { secure, privileged } = shared.rtc_protected;
                let secure = if rights.secure { 0 } else { secure };
                let privileged = if rights.privileged { 0 } else { privileged };
                rtc::u5::hidden(offset, reads, secure, false)
                    | rtc::u5::hidden(offset, reads, privileged, true)
            }
            Aware::Port(_) | Aware::Lpgpio | Aware::Dbgmcu if rights.secure => 0,
            Aware::Lpgpio => {
                let lines = state.secure_lines_of_lpgpio();
                // LPGPIO_BSRR is a port's.
                port_bits(if offset == gpio::BSRR { offset } else { gpio::ODR }, lines as u16)
            }
            Aware::Dbgmcu if reads => 0,
            Aware::Dbgmcu => dbgmcu_secure(offset, shared),
            Aware::Port(port) => port_bits(offset, state.pins[port]),
        }
    }

    /// Whether a write of a bit of the register at `offset` as it reads would
    /// do something. The write-only registers read 0, which does nothing.
    fn is_set_by_ones(self, offset: u32) -> bool {
        self == Aware::Exti && matches!(offset, exti::RPR1 | exti::FPR1)
    }

    /// Read `size` at `offset` from the peripheral at `base`, whose model is
    /// `inner`.
    pub(super) fn read(
        self,
        inner: &mut dyn Peripheral,
        (base, offset): (u32, u32),
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        let (register, (_, shift)) = (offset & !3, lanes(offset, size));
        let rights = cx.rights();
        let shared = cx.shared::<Shared>();
        if self.is_own(register) {
            // The model checks the clock and the size.
            inner.read(base + offset, size, cx)?;
            let (mask, _) = lanes(offset, size);
            return Ok((self.own_read(register, cx) & mask) >> shift);
        }
        if rights.privileged && (rights.secure || !shared.u5.gtzc.has_trustzone()) {
            return inner.read(base + offset, size, cx);
        }
        let verdict = self.verdict(register, true, rights, shared);
        if verdict != Verdict::Open {
            self.refuse(verdict, inner, (base, offset), size, cx)?;
            return Ok(0);
        }
        let hidden = self.hidden(register, true, rights, shared);
        Ok(inner.read(base + offset, size, cx)? & !(hidden >> shift))
    }

    /// Write `value` of `size` at `offset`, as [`Aware::read`] reads.
    pub(super) fn write(
        self,
        inner: &mut dyn Peripheral,
        (base, offset): (u32, u32),
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (register, (mask, shift)) = (offset & !3, lanes(offset, size));
        let rights = cx.rights();
        let shared = cx.shared::<Shared>();
        if self.is_own(register) {
            inner.read(base + offset, size, cx)?;
            self.own_write(register, mask, value << shift & mask, cx)?;
            // The model looks at what has changed.
            return inner.write(base + offset, size, 0, cx);
        }
        if rights.privileged && (rights.secure || !shared.u5.gtzc.has_trustzone()) {
            return inner.write(base + offset, size, value, cx);
        }
        let verdict = self.verdict(register, false, rights, shared);
        if verdict != Verdict::Open {
            return self.refuse(verdict, inner, (base, offset), size, cx);
        }
        let hidden = (self.hidden(register, false, rights, shared) & mask) >> shift;
        let value = if hidden == 0 {
            value
        } else if self.is_set_by_ones(register) {
            value & !hidden
        } else {
            merge(inner.read(base + offset, size, cx)?, value, hidden)
        };
        inner.write(base + offset, size, value, cx)
    }

    /// Take an access that reaches nothing of its register, which has the
    /// `verdict`. The model still checks the clock and the size, with a read
    /// that does nothing.
    fn refuse(
        self,
        verdict: Verdict,
        inner: &mut dyn Peripheral,
        (base, offset): (u32, u32),
        size: Size,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let quiet = match self {
            Aware::Rtc => rtc::u5::reg::PRIVCFGR,
            Aware::Otfdec(_) => OTFDEC_PRIVCFGR,
            _ => syscfg::SECCFGR,
        };
        inner.read(base + quiet + (offset & 3), size, cx)?;
        gtzc::passes(verdict, self.source(), cx);
        Ok(())
    }

    // ---- the registers here ----

    /// Read the register at `offset`, which is one of those here. Everybody may
    /// read a SECCFGR and a PRIVCFGR.
    fn own_read(self, offset: u32, cx: &mut BusCx) -> u32 {
        let state = &cx.shared::<Shared>().u5.aware;
        match (self, offset) {
            (Aware::Rcc, rcc::SECCFGR) => state.rcc.secure,
            (Aware::Rcc, _) => state.rcc.privileged,
            (Aware::Pwr, pwr::SECCFGR) => state.pwr.secure,
            (Aware::Pwr, _) => state.pwr.privileged,
            (Aware::Syscfg, syscfg::SECCFGR) => state.syscfg,
            (Aware::Exti, exti::SECCFGR1) => state.secure_lines,
            (Aware::Exti, exti::PRIVCFGR1) => state.privileged_lines,
            // "A read access returns zero data, and both generates an illegal
            // access event" (section 23.6.9).
            (Aware::Exti, _) => {
                let is_locked = state.are_lines_locked;
                u32::from(self.secure_passes(cx) && is_locked)
            }
            (Aware::Port(port), _) => state.pins[port].into(),
            (Aware::Rtc, rtc::u5::reg::SECCFGR) => cx.shared::<Shared>().rtc_protected.secure,
            (Aware::Rtc, _) => cx.shared::<Shared>().rtc_protected.privileged,
            (Aware::Otfdec(index), _) => state.are_otfdecs_privileged[index].into(),
            (Aware::Lpgpio | Aware::Dbgmcu, _) => unreachable!("it has no register here"),
            // The model has nothing in SYSCFG_CSLCKR and SYSCFG_RSSCMDR.
            (Aware::Syscfg, _) => {
                let verdict = syscfg_verdict(offset, cx.rights(), cx.shared::<Shared>());
                gtzc::passes(verdict, self.source(), cx);
                0
            }
        }
    }

    /// Whether the access may write a register for Secure code alone, with
    /// TrustZone on. If not, it is an illegal one.
    fn secure_passes(self, cx: &mut BusCx) -> bool {
        let verdict = match cx.shared::<Shared>().u5.gtzc.has_trustzone() {
            // "All secure registers in TrustZone-aware peripherals are RAZ/WI."
            false => Verdict::Denied,
            true if !cx.rights().secure => Verdict::Illegal,
            true => Verdict::Open,
        };
        gtzc::passes(verdict, self.source(), cx)
    }

    /// Write the bits under `mask` of the register at `offset`, which is one of
    /// those here.
    fn own_write(
        self,
        offset: u32,
        mask: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let rights = cx.rights();
        let has_trustzone = cx.shared::<Shared>().u5.gtzc.has_trustzone();
        match (self, offset) {
            (Aware::Rcc, rcc::SECCFGR) | (Aware::Pwr, pwr::SECCFGR) => {
                self.functions_secure_write(mask, value, cx)
            }
            (Aware::Rcc | Aware::Pwr, _) => {
                // "SPRIV [...] can be written with secure privileged access
                // only", and NSPRIV with a privileged one.
                if !rights.privileged {
                    return Ok(());
                }
                if value & !(SPRIV | NSPRIV) != 0 {
                    return refused("setting a reserved bit of RCC_PRIVCFGR or PWR_PRIVCFGR");
                }
                let spriv = if rights.secure && has_trustzone { 0 } else { SPRIV };
                let functions = self.functions(cx);
                functions.privileged = merge(functions.privileged, value, !mask | spriv);
                Ok(())
            }
            (Aware::Syscfg, syscfg::SECCFGR) => {
                if !self.secure_passes(cx) {
                    return Ok(());
                }
                if value & !(SYSCFGSEC | CLASSBSEC | FPUSEC) != 0 {
                    return refused("setting a reserved bit of SYSCFG_SECCFGR");
                }
                let kept = if rights.privileged { 0 } else { FPUSEC };
                let state = &mut cx.shared_mut::<Shared>().u5.aware;
                state.syscfg = merge(state.syscfg, value, kept);
                Ok(())
            }
            (Aware::Syscfg, _) => {
                let verdict = syscfg_verdict(offset, rights, cx.shared::<Shared>());
                let passes = gtzc::passes(verdict, self.source(), cx);
                match offset {
                    _ if !passes || !has_trustzone || value == 0 => Ok(()),
                    syscfg::CSLCKR => {
                        refused("a lock of the core's secure registers (SYSCFG_CSLCKR)")
                    }
                    _ => refused("a command to the root security services (SYSCFG_RSSCMDR)"),
                }
            }
            (Aware::Exti, _) => self.exti_write(offset, mask, value, cx),
            (Aware::Rtc, _) => self.rtc_write(offset, value, cx),
            (Aware::Otfdec(index), _) => {
                if has_trustzone && !self.secure_passes(cx) || !rights.privileged {
                    return Ok(());
                }
                if value & !1 != 0 {
                    return refused("setting a reserved bit of OTFDEC_PRIVCFGR");
                }
                cx.shared_mut::<Shared>().u5.aware.are_otfdecs_privileged[index] = value != 0;
                Ok(())
            }
            (Aware::Lpgpio | Aware::Dbgmcu, _) => unreachable!("it has no register here"),
            (Aware::Port(port), _) => {
                // "A nonsecure write access to this register is discarded."
                if rights.secure {
                    let state = &mut cx.shared_mut::<Shared>().u5.aware;
                    if value & !u32::from(state.pins_reset[port]) != 0 {
                        return refused("a pin that the port does not have in GPIOx_SECCFGR");
                    }
                    state.pins[port] = merge(state.pins[port].into(), value, !mask) as u16;
                }
                Ok(())
            }
        }
    }

    fn functions<'a>(self, cx: &'a mut BusCx) -> &'a mut Functions {
        let state = &mut cx.shared_mut::<Shared>().u5.aware;
        if self == Aware::Rcc { &mut state.rcc } else { &mut state.pwr }
    }

    /// Write RCC_SECCFGR or PWR_SECCFGR: "write-protected against unprivileged
    /// write access when SPRIV = 1" (section 10.10.13).
    fn functions_secure_write(
        self,
        mask: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if !self.secure_passes(cx) {
            return Ok(());
        }
        let is_privileged = cx.rights().privileged;
        let bits = if self == Aware::Rcc { RCC_SECCFGR } else { PWR_SECCFGR };
        let functions = self.functions(cx);
        if functions.privileged & SPRIV != 0 && !is_privileged {
            return Ok(());
        }
        if value & !bits != 0 {
            return refused("setting a reserved bit of RCC_SECCFGR or PWR_SECCFGR");
        }
        functions.secure = merge(functions.secure, value, !mask);
        Ok(())
    }

    /// Write EXTI_SECCFGR1, EXTI_PRIVCFGR1 or EXTI_LOCKR: sections 23.6.6,
    /// 23.6.7 and 23.6.9.
    fn exti_write(
        self,
        offset: u32,
        mask: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let rights = cx.rights();
        let passes = match offset {
            exti::PRIVCFGR1 => rights.privileged,
            _ => self.secure_passes(cx),
        };
        if !passes {
            return Ok(());
        }
        let bits = if offset == exti::LOCKR { 1 } else { LINES };
        if value & !bits != 0 {
            return refused(
                "setting a reserved bit of EXTI_SECCFGR1, EXTI_PRIVCFGR1 or EXTI_LOCKR",
            );
        }
        let state = &mut cx.shared_mut::<Shared>().u5.aware;
        let (secure, privileged) = (state.secure_lines, state.privileged_lines);
        match offset {
            exti::LOCKR => state.are_lines_locked |= value != 0,
            _ if state.are_lines_locked => {}
            exti::SECCFGR1 => {
                let kept = if rights.privileged { 0 } else { privileged };
                state.secure_lines = merge(secure, value, !mask | kept);
            }
            _ => {
                let kept = if rights.secure { 0 } else { secure };
                state.privileged_lines = merge(privileged, value, !mask | kept);
            }
        }
        Ok(())
    }

    /// Write RTC_SECCFGR or RTC_PRIVCFGR, a word: sections 63.3.4 and 63.3.5.
    /// The bit of a function in one is kept by that in the other, and all are
    /// by SEC and PRIV.
    fn rtc_write(self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        const FUNCTIONS: u32 = Protected::ALRA
            | Protected::ALRB
            | Protected::WUT
            | Protected::TS
            | Protected::CAL
            | Protected::INIT
            | Protected::ALL;
        let rights = cx.rights();
        let Protected { secure, privileged } = cx.shared::<Shared>().rtc_protected;
        let of = |functions| if functions & Protected::ALL != 0 { u32::MAX } else { functions };
        let is_seccfgr = offset == rtc::u5::reg::SECCFGR;
        let needs_secure = is_seccfgr || !rights.secure && secure & Protected::ALL != 0;
        if needs_secure && !self.secure_passes(cx) {
            return Ok(());
        }
        if !is_seccfgr && !rights.privileged {
            return Ok(());
        }
        if value & !FUNCTIONS != 0 {
            return refused("setting a reserved bit of RTC_SECCFGR or RTC_PRIVCFGR");
        }
        let protected = &mut cx.shared_mut::<Shared>().rtc_protected;
        if is_seccfgr {
            let kept = if rights.privileged { 0 } else { of(privileged) };
            protected.secure = merge(secure, value, kept);
        } else {
            let kept = if rights.secure { 0 } else { of(secure) };
            protected.privileged = merge(privileged, value, kept);
        }
        Ok(())
    }

    /// Put the registers here back, as a reset of the peripheral does. The
    /// RTC's are in the backup domain.
    pub(super) fn reset(self, cx: &mut BusCx) {
        let state = &mut cx.shared_mut::<Shared>().u5.aware;
        match self {
            Aware::Rcc => state.rcc = Functions::default(),
            Aware::Pwr => state.pwr = Functions::default(),
            Aware::Syscfg => state.syscfg = 0,
            Aware::Exti => {
                (state.secure_lines, state.privileged_lines) = (0, 0);
                state.are_lines_locked = false;
            }
            Aware::Otfdec(index) => state.are_otfdecs_privileged[index] = false,
            Aware::Port(port) => state.pins[port] = state.pins_reset[port],
            Aware::Rtc | Aware::Lpgpio | Aware::Dbgmcu => {}
        }
    }
}
