//! The power controller, PWR, as on the STM32C031 and the STM32G071: RM0490
//! rev 6 chapter 5 and RM0444 rev 6 chapter 4.
//!
//! The sections cited are RM0490's, unless they say otherwise.
//!
//! PWR selects the low-power mode that deep sleep enters, what ends Standby and
//! Shutdown, and the pulls that hold the pins there. The backup registers
//! PWR_BKPxR keep what is written to them.
//!
//! A wake-up pin that PWR_CR3 enables sets its flag in PWR_SR1 when it goes
//! to the level that PWR_CR4 selects, whatever mode the chip is in, and
//! PWR_SCR clears it. The flag wakes nothing from Stop mode, which only EXTI
//! does (table 28). The pin is read by its thresholds whatever its GPIO is
//! set to, analog mode included, as WKUPx "have priority over the
//! configuration through the standard GPIO registers" (section 8.3.2). A
//! floating or unknown pin reads as low, and is a finding.
//!
//! Section 5.4.4 gives the polarities as "High level or rising edge" and "Low
//! level or falling edge". The model takes that for the rising edge of the
//! level and the enable together: a pin that is enabled, or whose polarity
//! changes, while it is at the active level sets its flag at once, and one
//! that stays there does not set it again once it is cleared. ES0418 rev 6
//! section 2.2.2 has the first for the G0, as "the corresponding wakeup flag
//! (WUFx) might spuriously go high depending on the state and configuration
//! of the wakeup pin", and the second as its workaround, to clear the flag
//! after the pin is configured.
//!
//! A revision B STM32G071 on a NUCLEO-G071RB did all of this on WKUP2: its
//! flag rose at every enable at the active level, stayed clear after CWUF2 at
//! that level, and read 1 in the same poll as PC13's IDR saw an edge.
// TODO: measure on hardware: the same on the C0.
//!
//! Deep sleep with LPMS at 0 is Stop mode, which "stops all the clocks in
//! the VCORE domain" (section 6.3). HCLK and PCLK stop, and with them the
//! core, SysTick and the peripherals of [`stops`], which hold where they
//! were. The LSI and the LSE run on as they are enabled, and so do the IWDG
//! and the RTC on them. The pins keep their levels. RCC makes HSISYS the
//! system clock (see [`crate::rcc`]).
//!
//! An interrupt from an EXTI line wakes the chip: of a pin, or the RTC's
//! alarm through line 19 (tables 28 and 29). If WFE entered Stop mode, a line's
//! event does too. HCLK runs again, and the core
//! with it, the wake-up time after that, which is longer if FPD_STOP powered
//! the flash memory down. The wake-up times are parameters of the chip, such as
//! tWUSTOP0.
//!
//! On the G0, 13 cycles of the wake-up time are cycles of HCLK, and the rest
//! is a time, as a revision B STM32G071 on a NUCLEO-G071RB showed at HCLK of
//! 2 to 16 MHz. The times of DS12232 rev 5 table 34 are for 16 MHz, so a
//! slower HCLK wakes the chip later. That chip, from SRAM, woke as fast with
//! FPD_STOP set as without, and in 2.06 µs from Stop 0 and 4.3 µs from Stop 1
//! at 16 MHz, near the table's 2 µs and 5 µs for SRAM.
// TODO: measure on hardware: the wake-up time at another HCLK than 12 MHz on
// the C0, the only one DS13867 rev 4 table 36 has (the model: the same time);
// when HCLK reaches the peripherals as the chip wakes (the model: as the core
// runs); and how the edges of PCLK fall after it.
//!
//! The model does not tell where the code that runs next is. DS13867 rev 4
//! table 36 gives code in the SRAM a wake-up time of its own, 2.5 µs, and
//! DS12232 rev 5 table 34 gives it that of a flash memory left on. The model
//! takes the flash memory's for it, as FPD_STOP has it.
//!
//! A peripheral that Stop mode would leave in a state the model does not
//! have refuses it, by its own name: an EXTI line or the RTC's alarm that
//! is pending already, with which "the low-power mode entry is aborted"
//! (section 5.3), an alarm whose EXTI line is masked, an I2C or a USART
//! receiver that is on, a timer that captures or has a break input, and
//! DBG_STOP, which keeps HCLK running.
//!
//! Deep sleep with LPMS at 3 is Standby, which switches the VCORE domain off
//! (section 5.3.2). The model resets the chip with [`Reset::Standby`] as it
//! goes in, and holds it so. The SRAM loses what it holds, which then reads as
//! at power-on. The C0's RTC and LSE have no supply (table 27), and the pins
//! are in analog mode (table 39). What is left running is PWR's wake-up pins,
//! NRST, and the watchdog on the LSI (see [`crate::iwdg`]).
//!
//! The flag of a wake-up pin wakes the chip, which starts from its reset
//! vector tWUSTBY later, a parameter of the chip. PWR keeps its registers but
//! PWR_CR1, and SBF is set. NRST and the watchdog wake the chip with a
//! system reset, which leaves SBF alone. A wake-up flag that is set already
//! "aborts" the entry (table 28), which is a fault, and so are the pending EXTI
//! line and alarm, and DBG_STANDBY, as for Stop mode.
// TODO: measure on hardware: how long NRST and the watchdog take to wake the
// chip from Standby (the model: as long as they take to reset a running one),
// and how long after the pin's edge the wake-up time starts.
//!
//! Deep sleep with LPMS at 4 to 7 is Shutdown, which is as Standby, but that
//! the LSI and the watchdog stop too (table 27), and that the chip leaves it
//! with a brown-out reset, "resetting all registers" (section 6.1.1). So PWR
//! loses its registers, SBF and the wake-up flag among them, and the pins their
//! pulls, as a wake-up pin wakes the chip, which takes longer. NRST ends it
//! too.
// TODO: measure on hardware: how long NRST takes to wake the chip from Shutdown
// (the model: as long as it takes to reset a running one).
//!
//! While PWR_CR3's APC is set, the pads have the pulls of PWR_PUCRx and
//! PWR_PDCRx beside those of GPIOx_PUPDR, with the pull-down for a pad that is
//! set in both. They hold the pads through Shutdown, and Standby and after it,
//! until firmware clears APC or a system reset does. Opposite pulls from PWR
//! and the port, which section 8.5.4 rules out, leave the pin at an unknown
//! level.
//!
//! The model has them act in every mode. Sections 5.4.8 to 5.4.17 have a bit
//! "activate" a pull while APC is set, without naming a mode, section 8.5.4
//! warns of the opposite pull in GPIOx_PUPDR, which acts only while the chip
//! runs, and note 10 of table 27 has the configuration "kept when exiting
//! Standby mode". But that note, table 39 and RM0444 rev 6 section 7.3.4 write
//! of the pulls for Standby and Shutdown alone.
//!
//! A revision B STM32G071 on a NUCLEO-G071RB had them act in Run mode: PWR's
//! pull-up and pull-down took pins of port C that float on the board to 1 and
//! to 0 with APC set, both bits left them at 0, and without APC none acted. A
//! PWR pull against the opposite one of the port read 0 either way, which
//! does not tell a pull that wins from a level in between.
// TODO: measure on hardware: whether the pulls act in Stop mode, on the C0
// and the G0, and in Run mode on the C0.
//!
//! The C0's internal wake-up line has no source in the model: the manual names
//! none, and the RTC has no supply in Standby. EIWUL is kept, and WUFI reads 0.
//! PWR_SR2's FLASH_RDY reads 1, as the flash memory is powered down only in
//! Stop mode, when nothing reads it. Section 5.4.6 gives the register the reset
//! value 0, whose FLASH_RDY would mean "Flash memory in power-down".
// TODO: measure on hardware: PWR_SR2 after reset, and whether an alarm of the
// C0's RTC sets WUFI in Run mode.
//!
//! Every reset puts the registers back. Section 6.1.2: "System reset sets
//! all registers to their reset values" but RCC_CSR2's flags and the RTC
//! domain. Only SBF survives one (section 5.4.5). RCC's
//! PWRRST leaves alone PWR_CR3, PWR_CR4, PWR_SR1, the pulls and PWR_BKPxR,
//! each of which "is not reset [...] with the PWRRST bit" (sections 5.4.3 to
//! 5.4.5 and 5.4.8 to 5.4.18).
//!
//! Not modelled, and a fault: byte accesses, which section 5.4 rules out
//! ("accessed by half-words (16-bit) or words (32-bit)"),
//! and, on the C0, accesses with the clock disabled in RCC. So are the reserved
//! values of LPMS, the flash power-down in Sleep (FPD_SLP), which the core
//! enters and whose wake-up the model does not delay, and a wake-up pin that
//! the part's package has no pin for.
//!
//! Sections 5.4.3 to 5.4.18 give accesses to most registers extra APB
//! cycles, which [`extra_apb_cycles`] says. The DMA takes them. The core's
//! accesses to peripherals take no bus time (see `docs/peripherals.md`).
//!
//! # The STM32G071
//!
//! The G071's PWR also scales the voltage of the core (RM0444 section 4.1.4).
//! PWR_CR1's VOS selects range 1, or range 2, in which clocks have lower
//! limits: see [`crate::clocks::Clocks::set_range`]. The regulator takes
//! tVOST to change, a parameter of the chip, and PWR_SR2's VOSF is set until
//! then. The lower limits hold from the write that selects range 2, and until
//! VOSF clears on the way back to range 1, as the firmware is to wait for it
//! before it raises the clock. Selecting range 2 while the clocks are above
//! its limits is a fault.
//!
//! A revision B STM32G071 on a NUCLEO-G071RB, at 16 MHz, had VOSF set at once
//! and for 24.3 µs from range 1 to range 2 and 21.3 µs back, within table 35's
//! 20 µs typical and 40 µs most, which the model keeps. A change of VOS while
//! VOSF was set took, and VOSF cleared about tVOST after it. VOS kept its range
//! on a write of 0b00 or 0b11.
//!
//! PWR_CR1's DBP lets firmware write RCC_BDCR (RM0444 section 4.1.2): see
//! [`Shared::dbp`].
//!
//! Kept, and changing nothing: PWR_CR3's ENB_ULP, which has the supply sampled
//! in Stop and Standby, PWR_CR4's VBRS while VBE is clear, PWR_CR2's
//! thresholds while PVDE is clear, and FPD_LPSLP, as Low-power sleep mode
//! needs LPR.
//!
//! Not modelled, and a fault: Low-power run mode (LPR and FPD_LPRUN), the
//! voltage detectors (PVDE and PVMENDAC), as the model does not see VDD, and
//! charging a battery on VBAT (VBE). The G071 has no PWR_BKPxR: its backup
//! registers are TAMP's.
//!
//! In Standby, it keeps the SRAM if PWR_CR3's RRS is set (RM0444 section
//! 4.3.8), and the RTC domain, with the LSE and RCC_BDCR, in any case (section
//! 5.1.1), and in Shutdown. An interrupt of its RTC or of TAMP wakes it from
//! either by the internal wake-up line, as a wake-up pin does, while PWR_CR3's
//! EIWUL is set (RM0444 sections 4.3.10 and 30.4). WUFI reads 1 while EIWUL is
//! set and the line is high, which is until firmware has cleared the flag
//! (section 4.4.5).
// TODO: measure on hardware: whether WUFI follows the line in Run mode, and
// whether EIWUL gates it, as in the model.
//!
//! It has two Stop modes. LPMS at 0 is Stop 0, and at 1
//! Stop 1, which turns the main regulator off too and takes longer to wake from
//! (RM0444 sections 4.3.6 and 4.3.7). The lines of the pins, the RTC and
//! TAMP wake it in the model. The LPTIMs and LPUART1 wake the chip on the LSI,
//! the LSE or HSI16 (RM0444 section 5.2), and the model has them on PCLK, which
//! stops. Stop mode while VOSF is set is a fault, as the manual does not say
//! what becomes of the regulator's change.
//!
//! ES0418 rev 6 section 2.2.12, on revisions B and Y: leaving Stop 1 less than
//! 400 µs after going into it "may leave the internal voltage reference in an
//! erroneous state", under "rare internal timing conditions". That is a
//! finding, [`FindingKind::Erratum`](microsim_core::FindingKind::Erratum). Section
//! 2.2.6 is RCC's: see [`crate::rcc`]. Section 2.2.13, a few microamperes more
//! after the first Stop 1, is not modelled.
//!
//! PWR_SR2's REGLPS reads 1: the low-power regulator is "always enabled after
//! a reset" (RM0444 section 4.1.3), and has started by the time the core runs.
//! A reset puts the regulator back in range 1 at once. A revision B STM32G071
//! on a NUCLEO-G071RB reads PWR_SR2 as 0x0000_0180 from its first instructions
//! on, after a reset in range 2 and after Standby.
// TODO: measure on hardware: REGLPS after a power-on reset.
//!
//! On the G0, PWR takes accesses with PWREN clear in RCC_APBENR1, which
//! RM0444 section 5.4.15 leaves open. A revision B STM32G071 on a
//! NUCLEO-G071RB reads the registers' values, but PWR_SR2 as 0x0000_0300,
//! REGLPF and REGLPS, and ignores writes. The model does the same. Its reads
//! see what the core sees, where the chip's debugger reads PWR_SR2 as
//! 0x0000_0180. An access with PWREN clear while VOSF is set is a fault.
// TODO: measure on hardware: the C0 with PWREN clear, and PWR_SR2 then while
// VOSF is set.

use std::task::Waker;

use microsim_core::chip::DomainId;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, MemoryRequest, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Change, Cursor, Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::gate::{self, Gate};
use crate::rcc::lanes;
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Pin, Shared, reset,
};

pub mod reg {
    pub const CR1: u32 = 0x00;
    /// On the G0 only.
    pub const CR2: u32 = 0x04;
    pub const CR3: u32 = 0x08;
    pub const CR4: u32 = 0x0C;
    pub const SR1: u32 = 0x10;
    pub const SR2: u32 = 0x14;
    pub const SCR: u32 = 0x18;
    pub const PUCRA: u32 = 0x20;
    pub const PDCRA: u32 = 0x24;
    pub const PUCRB: u32 = 0x28;
    pub const PDCRB: u32 = 0x2C;
    pub const PUCRC: u32 = 0x30;
    pub const PDCRC: u32 = 0x34;
    pub const PUCRD: u32 = 0x38;
    pub const PDCRD: u32 = 0x3C;
    pub const PUCRF: u32 = 0x48;
    pub const PDCRF: u32 = 0x4C;
    pub const BKP0R: u32 = 0x70;
    pub const BKP3R: u32 = 0x7C;
}

// PWR_CR1, section 5.4.1.
pub const LPMS: u32 = 0b111;
pub const LPMS_STOP: u32 = 0b000;
pub const LPMS_STANDBY: u32 = 0b011;
pub const LPMS_SHUTDOWN: u32 = 0b100;
pub const FPD_STOP: u32 = 1 << 3;
pub const FPD_SLP: u32 = 1 << 5;
/// PWR_CR1 after reset: FPD_STOP, and bit 9, which is reserved on the C0 and
/// VOS at range 1 on the G0.
pub const CR1_RESET: u32 = 0x0000_0208;

// PWR_CR1's bits on the G0, RM0444 rev 6 section 4.4.1.
pub const LPMS_STOP_1: u32 = 0b001;
pub const FPD_LPRUN: u32 = 1 << 4;
pub const FPD_LPSLP: u32 = 1 << 5;
pub const DBP: u32 = 1 << 8;
pub const VOS: u32 = 0b11 << 9;
pub const VOS_RANGE_1: u32 = 0b01 << 9;
pub const VOS_RANGE_2: u32 = 0b10 << 9;
pub const LPR: u32 = 1 << 14;

// PWR_CR2, RM0444 rev 6 section 4.4.2.
pub const PVDE: u32 = 1 << 0;
pub const PVDFT: u32 = 0b111 << 1;
pub const PVDRT: u32 = 0b111 << 4;
pub const PVMENDAC: u32 = 1 << 7;
/// PWR_CR2 after reset, as a revision B STM32G071 reads it.
///
/// RM0444 rev 6 section 4.4.2 gives 0x0000_0100, with bit 8 of PVM_VDDIO2,
/// which only the STM32G0B1 and STM32G0C1 have. The chip reads 0, also after
/// a write of 0x04 and a reset by NRST. The hardware decides.
pub const CR2_RESET: u32 = 0;

// PWR_CR3, section 5.4.3. EWUP1 is bit 0, up to EWUP6 at bit 5.
pub const APC: u32 = 1 << 10;
pub const EIWUL: u32 = 1 << 15;
pub const CR3_RESET: u32 = EIWUL;
// On the G0, RM0444 rev 6 section 4.4.3.
pub const RRS: u32 = 1 << 8;
pub const ENB_ULP: u32 = 1 << 9;

// PWR_CR4 on the G0, RM0444 rev 6 section 4.4.4.
pub const VBE: u32 = 1 << 8;
pub const VBRS: u32 = 1 << 9;

// PWR_SR1, section 5.4.5. WUF1 is bit 0, up to WUF6 at bit 5.
pub const SBF: u32 = 1 << 8;
pub const WUFI: u32 = 1 << 15;

// PWR_SR2, section 5.4.6.
pub const FLASH_RDY: u32 = 1 << 7;
// On the G0, RM0444 rev 6 section 4.4.6.
pub const REGLPS: u32 = 1 << 8;
pub const REGLPF: u32 = 1 << 9;
pub const VOSF: u32 = 1 << 10;

// PWR_SCR, section 5.4.7. CWUF1 is bit 0, up to CWUF6 at bit 5.
pub const CSBF: u32 = 1 << 8;

/// A Stop mode, and what waking from it is like.
struct StopMode {
    /// The value of PWR_CR1's LPMS that selects it.
    lpms: u32,
    /// The symbol of the chip's wake-up time, "the latency between the event
    /// and the execution of the first user instruction".
    ///
    /// The chip has a parameter of this name followed by `(FPD_STOP=0)`, for
    /// the flash memory powered in the mode, and one followed by
    /// `(FPD_STOP=1)`.
    wake_up: &'static str,
    /// The time from the entry to the return to Run mode below which an
    /// erratum may strike, and the erratum.
    shortest: Option<(Time, &'static str)>,
    /// How many cycles of HCLK the wake-up time has, and the HCLK it is given
    /// for: at another HCLK, they take as long as its cycles do, and the rest
    /// takes the same time.
    hclk_cycles: Option<(u64, u64)>,
}

/// The HCLK cycles of the G0's wake-up from Stop mode, at the 16 MHz that
/// DS12232 rev 5 table 34 gives its times for.
///
/// A revision B STM32G071 on a NUCLEO-G071RB, from SRAM, took 33, 19, 17 and
/// 15.5 cycles to wake from Stop 0 at HCLK of 16, 8, 4 and 2 MHz, and 69, 41,
/// 27 and 20.5 from Stop 1, each the same in 8 trials. A time with 13 cycles
/// of HCLK fits Stop 1 within 0.25 µs, and Stop 0 within 0.5 µs.
const G0_HCLK_CYCLES: Option<(u64, u64)> = Some((13, 16_000_000));

/// Stop mode of the C0.
const C0_STOP: StopMode =
    StopMode { lpms: LPMS_STOP, wake_up: "tWULPSTOP", shortest: None, hclk_cycles: None };

/// Stop 0 mode of the G0.
const G0_STOP_0: StopMode =
    StopMode { lpms: LPMS_STOP, wake_up: "tWUSTOP0", shortest: None, hclk_cycles: G0_HCLK_CYCLES };

/// Stop 1 mode of the G0.
const G0_STOP_1: StopMode = StopMode {
    lpms: LPMS_STOP_1,
    wake_up: "tWUSTOP1",
    shortest: None,
    hclk_cycles: G0_HCLK_CYCLES,
};

/// Stop 1 mode of the G071's revisions B and Y: [`G0_STOP_1`] with an erratum,
/// ES0418 rev 6 section 2.2.12, which revision X does not have (table 3).
const G0_STOP_1_B_Y: StopMode = StopMode {
    shortest: Some((
        Time::from_us(400),
        "Stop 1 mode for less than 400 µs (ES0418 rev 6 section 2.2.12)",
    )),
    ..G0_STOP_1
};

/// What a chip's Standby mode is like.
#[derive(Debug)]
struct StandbyMode {
    /// PWR_CR3's RRS keeps the SRAM.
    retention: bool,
    /// As [`StopMode::shortest`].
    shortest: Option<(Time, &'static str)>,
}

/// Standby mode of the C0.
const C0_STANDBY: StandbyMode = StandbyMode { retention: false, shortest: None };

/// Standby mode of the G0.
const G0_STANDBY: StandbyMode = StandbyMode {
    retention: true,
    shortest: Some((
        Time::from_us(400),
        "Standby mode for less than 400 µs (ES0418 rev 6 section 2.2.12)",
    )),
};

/// How long the chip takes to wake, by its parameters.
#[derive(Clone)]
struct WakeUpTimes {
    /// From each of [`Layout::stop_modes`], with FPD_STOP clear and set.
    stop: Vec<[Time; 2]>,
    /// tWUSTBY, from Standby by a wake-up pin or the RTC.
    standby: Time,
    /// tWUSHDN, from Shutdown by a wake-up pin or the RTC.
    shutdown: Time,
}

impl WakeUpTimes {
    fn new(layout: &Layout, cx: &Context) -> WakeUpTimes {
        let stop = layout.stop_modes.iter().map(|mode| {
            [0, 1].map(|fpd_stop| cx.time(&format!("{}(FPD_STOP={fpd_stop})", mode.wake_up)))
        });
        WakeUpTimes {
            stop: stop.collect(),
            standby: cx.time("tWUSTBY"),
            shutdown: cx.time("tWUSHDN"),
        }
    }
}

/// Whether a peripheral of `kind` runs on HCLK or PCLK alone, so that Stop
/// mode freezes it.
///
/// The others stay on the chip's clock, which goes on in Stop mode as a
/// measure of time. The IWDG and the RTC count the LSI or the LSE, EXTI and
/// the ports see the pins, and RCC and PWR stop and start the clocks. CRC,
/// SYSCFG, DBG and FLASH do nothing by themselves.
///
/// The model has the LPTIMs and LPUART1 on PCLK only, though the chip can
/// clock them from the LSI, the LSE or HSI16 too.
pub fn stops(kind: &str) -> bool {
    kind.starts_with("tim")
        || matches!(kind, "usart" | "lpuart" | "lptim" | "spi" | "i2c" | "dma" | "dmamux" | "wwdg")
}

/// The bits of PWR_BKPxR, section 5.4.18.
pub const BKP: u32 = 0xFFFF;

/// The APB clock cycles that an access to the register at `offset`, a
/// write if `write`, takes beyond a standard APB access.
///
/// Sections 5.4.1 to 5.4.18: none for PWR_CR1 and PWR_SR2, two for PWR_SR1,
/// three for PWR_SCR, and "three (writing) or two (reading)" for the others.
/// RM0444 rev 6 sections 4.4.1 to 4.4.19 give the G0's the same, and PWR_CR2
/// none.
pub fn extra_apb_cycles(offset: u32, write: bool) -> u64 {
    match offset & !3 {
        reg::CR1 | reg::CR2 | reg::SR2 => 0,
        reg::SR1 => 2,
        reg::SCR => 3,
        _ if write => 3,
        _ => 2,
    }
}

/// The bits of EWUPx, WPx, WUFx and CWUFx, by wake-up pin. The chip's
/// description says which pins it has.
const WAKE_UP_PINS: u32 = 0b11_1111;

/// Who reports an unclear input.
const BY: &str = "a wake-up pin";

/// The number of the first of PWR's waits for the wake-up pins' nets, one
/// for each. Those before it are for cycles and the clock.
const FIRST_PIN_WAIT: u64 = 2;

/// The number of the first of PWR's waits for what is on the internal wake-up
/// line, after the six pins'.
const LINE_WAIT: u64 = FIRST_PIN_WAIT + 6;

/// The signal by which the RTC drives the internal wake-up line: high while it
/// requests its interrupt.
pub const RTC_WAKES: &str = "RTC_WAKES";

/// The signal by which TAMP drives the internal wake-up line, as [`RTC_WAKES`].
pub const TAMP_WAKES: &str = "TAMP_WAKES";

/// Bits that the model refuses to have set, and what they are.
type Refused = (u32, &'static str);

/// What differs between the PWRs of the series.
pub struct Layout {
    /// The bits of PWR_CR1 that are not reserved. The others keep their reset
    /// value.
    cr1_bits: u32,
    /// The reserved values of LPMS.
    reserved_lpms: &'static [u32],
    /// The Stop modes that LPMS selects.
    stop_modes: &'static [StopMode],
    cr1_refused: &'static [Refused],
    standby: StandbyMode,
    /// The bits of PWR_CR3 and PWR_CR4 beside the wake-up pins'.
    cr3_bits: u32,
    cr4_bits: u32,
    cr4_refused: &'static [Refused],
    /// PWR_SR2, but for VOSF.
    sr2: u32,
    /// What PWR_SR2 reads while RCC gates PWR's clock, if PWR takes accesses
    /// then.
    unclocked_sr2: Option<u32>,
    /// The regulator has two voltage ranges, and PWR_CR1 the bits VOS and DBP.
    voltage_scaling: bool,
    backup_registers: bool,
    /// What drives the internal wake-up line.
    line: &'static [&'static str],
    /// The bits of port F's pulls that the manual reserves although the chip
    /// has the pads.
    port_f_reserved: u32,
}

/// PWR of the STM32C0 series.
pub const C0: Layout = Layout {
    cr1_bits: LPMS | FPD_STOP | FPD_SLP,
    reserved_lpms: &[0b001, 0b010],
    stop_modes: &[C0_STOP],
    standby: C0_STANDBY,
    cr1_refused: &[(FPD_SLP, "PWR_CR1's FPD_SLP, the flash memory powered down in Sleep mode")],
    cr3_bits: EIWUL | APC,
    cr4_bits: 0,
    cr4_refused: &[],
    sr2: FLASH_RDY,
    unclocked_sr2: None,
    voltage_scaling: false,
    backup_registers: true,
    line: &[],
    // Not settled: section 5.4.16 gives port F "only PU2 to PU0", but DS13867
    // rev 4 table 12 has a pad PF3 on the 48-pin packages.
    port_f_reserved: 1 << 3,
};

/// PWR of the STM32G0 series, as the STM32G071 has it.
pub const G0: Layout = Layout {
    cr1_bits: LPMS | FPD_STOP | FPD_LPRUN | FPD_LPSLP | DBP | VOS | LPR,
    reserved_lpms: &[0b010],
    stop_modes: &[G0_STOP_0, G0_STOP_1],
    standby: G0_STANDBY,
    cr1_refused: &[
        (LPR, "Low-power run mode (PWR_CR1 LPR)"),
        (FPD_LPRUN, "PWR_CR1's FPD_LPRUN, the flash memory powered down in Low-power run mode"),
    ],
    cr3_bits: EIWUL | APC | ENB_ULP | RRS,
    cr4_bits: VBE | VBRS,
    cr4_refused: &[(VBE, "charging a battery on VBAT (PWR_CR4 VBE)")],
    sr2: FLASH_RDY | REGLPS,
    unclocked_sr2: Some(REGLPF | REGLPS),
    voltage_scaling: true,
    backup_registers: false,
    line: &[RTC_WAKES, TAMP_WAKES],
    port_f_reserved: 0,
};

/// The registers of the C0's PWR.
pub const C0_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(CR1_RESET) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(CR3_RESET) },
    ModelledRegister { name: "CR4", offset: reg::CR4, reset: Some(0) },
    ModelledRegister { name: "SR1", offset: reg::SR1, reset: Some(0) },
    ModelledRegister { name: "SR2", offset: reg::SR2, reset: Some(FLASH_RDY) },
    ModelledRegister { name: "SCR", offset: reg::SCR, reset: Some(0) },
    ModelledRegister { name: "PUCRA", offset: reg::PUCRA, reset: Some(0) },
    ModelledRegister { name: "PDCRA", offset: reg::PDCRA, reset: Some(0) },
    ModelledRegister { name: "PUCRB", offset: reg::PUCRB, reset: Some(0) },
    ModelledRegister { name: "PDCRB", offset: reg::PDCRB, reset: Some(0) },
    ModelledRegister { name: "PUCRC", offset: reg::PUCRC, reset: Some(0) },
    ModelledRegister { name: "PDCRC", offset: reg::PDCRC, reset: Some(0) },
    ModelledRegister { name: "PUCRD", offset: reg::PUCRD, reset: Some(0) },
    ModelledRegister { name: "PDCRD", offset: reg::PDCRD, reset: Some(0) },
    ModelledRegister { name: "PUCRF", offset: reg::PUCRF, reset: Some(0) },
    ModelledRegister { name: "PDCRF", offset: reg::PDCRF, reset: Some(0) },
    ModelledRegister { name: "BKP0R", offset: reg::BKP0R, reset: Some(0) },
    ModelledRegister { name: "BKP1R", offset: reg::BKP0R + 4, reset: Some(0) },
    ModelledRegister { name: "BKP2R", offset: reg::BKP0R + 8, reset: Some(0) },
    ModelledRegister { name: "BKP3R", offset: reg::BKP3R, reset: Some(0) },
];

/// [`G0`] on the G071's revisions B and Y.
pub const G0_B_Y: Layout = Layout { stop_modes: &[G0_STOP_0, G0_STOP_1_B_Y], ..G0 };

/// The registers of the G0's PWR.
pub const G0_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(CR1_RESET) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(CR2_RESET) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(CR3_RESET) },
    ModelledRegister { name: "CR4", offset: reg::CR4, reset: Some(0) },
    ModelledRegister { name: "SR1", offset: reg::SR1, reset: Some(0) },
    ModelledRegister { name: "SR2", offset: reg::SR2, reset: Some(FLASH_RDY | REGLPS) },
    ModelledRegister { name: "SCR", offset: reg::SCR, reset: Some(0) },
    ModelledRegister { name: "PUCRA", offset: reg::PUCRA, reset: Some(0) },
    ModelledRegister { name: "PDCRA", offset: reg::PDCRA, reset: Some(0) },
    ModelledRegister { name: "PUCRB", offset: reg::PUCRB, reset: Some(0) },
    ModelledRegister { name: "PDCRB", offset: reg::PDCRB, reset: Some(0) },
    ModelledRegister { name: "PUCRC", offset: reg::PUCRC, reset: Some(0) },
    ModelledRegister { name: "PDCRC", offset: reg::PDCRC, reset: Some(0) },
    ModelledRegister { name: "PUCRD", offset: reg::PUCRD, reset: Some(0) },
    ModelledRegister { name: "PDCRD", offset: reg::PDCRD, reset: Some(0) },
    ModelledRegister { name: "PUCRF", offset: reg::PUCRF, reset: Some(0) },
    ModelledRegister { name: "PDCRF", offset: reg::PDCRF, reset: Some(0) },
];

/// Add PWR, laid out as `layout`.
pub fn add(
    layout: &'static Layout,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let mut ports = [0; 6];
    for (&letter, &bits) in &chip.ports {
        if let Some(port) = (letter as usize).checked_sub('A' as usize)
            && let Some(port) = ports.get_mut(port)
        {
            *port = bits;
        }
    }
    ports[5] &= !layout.port_f_reserved;
    let voltage_scaling = if layout.voltage_scaling { cx.time("tVOST") } else { Time::ZERO };
    let wake_up_pins = chip.wake_up_pins.iter().map(|(&number, pad)| {
        let input = |pad: &String| {
            let mut name = pad.strip_prefix('P')?.chars();
            let inputs = cx.shared.inputs.get(&name.next()?)?;
            inputs.pads.get(name.as_str().parse::<usize>().ok()?).copied()
        };
        let pin = pad.as_ref().map(|pad| {
            input(pad).unwrap_or_else(|| panic!("no port before PWR has the wake-up pin on {pad}"))
        });
        WakeUpPin { bit: number - 1, pin, seen: None }
    });
    let wake_up_pins = wake_up_pins.collect();
    let mut pads = Vec::new();
    for (port, letter) in ('A'..='F').enumerate() {
        for pin in (0..16).filter(|pin| ports[port] >> pin & 1 != 0) {
            let net = cx.shared.inputs[&letter].pads[pin].net;
            let electrical = cx.pad_drivers.of(&format!("P{letter}{pin}"));
            let driver = cx.sim.add_driver(net, electrical);
            pads.push(Pull { port, pin, driver, driven: Drive::HighZ });
        }
    }
    let line = layout.line.iter().map(|signal| cx.signal(signal)).collect();
    let woken = cx.signal(reset::WOKEN);
    let woken = cx.sim.add_driver(woken, Electrical::PLACEHOLDER);
    let pwr = Pwr {
        layout,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        wake_up_pins,
        line,
        ports,
        voltage_scaling,
        wake_up_times: WakeUpTimes::new(layout, cx),
        cr1: CR1_RESET,
        cr2: CR2_RESET,
        cr3: CR3_RESET,
        cr4: 0,
        flags: 0,
        standby: Standby::No,
        shutdown: false,
        sram: chip.ram.0,
        woken: (woken, false),
        pulls: [0; 12],
        pads,
        bkp: [0; 4],
        waker: None,
        entered: Time::ZERO,
        starts: None,
        settles: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, pwr);
}

/// A wake-up pin of the chip.
#[derive(Clone)]
struct WakeUpPin {
    /// Its bit in PWR_CR3, PWR_CR4, PWR_SR1 and PWR_SCR.
    bit: u32,
    /// The pin that carries it, if the part's package has one.
    pin: Option<Pin>,
    /// How far the pin has been read, while it is enabled, and the level
    /// there.
    seen: Option<(Cursor, Level)>,
}

/// Where the chip stands with Standby or Shutdown.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Standby {
    /// It is not in it.
    No,
    /// It has gone into it, and the SRAM is still to lose its supply.
    Entering,
    /// It waits for something to wake it.
    Asleep,
}

/// PWR's own pull on a pad.
#[derive(Clone, Debug)]
struct Pull {
    /// The port, from 0 for A, and the pin.
    port: usize,
    pin: usize,
    driver: DriverId,
    driven: Drive,
}

/// The bits of `pins`.
fn mask<'a>(pins: impl Iterator<Item = &'a WakeUpPin>) -> u32 {
    pins.fold(0, |bits, pin| bits | 1 << pin.bit)
}

/// PWR's registers.
#[derive(Clone)]
pub struct Pwr {
    layout: &'static Layout,
    base: u32,
    names: Names,
    gate: Gate,
    /// The chip's wake-up pins: see [`Description::wake_up_pins`].
    wake_up_pins: Vec<WakeUpPin>,
    /// The nets of what is on the internal wake-up line, which is high while
    /// one of them is.
    line: Vec<NetId>,
    /// The bits of the pull registers of ports A to F, 0 for a port the chip
    /// lacks.
    ports: [u32; 6],
    /// tVOST.
    voltage_scaling: Time,
    wake_up_times: WakeUpTimes,
    cr1: u32,
    cr2: u32,
    cr3: u32,
    cr4: u32,
    /// PWR_SR1's WUFx and SBF.
    flags: u32,
    standby: Standby,
    /// It is Shutdown, and not Standby.
    shutdown: bool,
    /// Where the SRAM is.
    sram: u32,
    /// The driver of [`reset::WOKEN`], and whether it drives it high.
    woken: (DriverId, bool),
    /// PWR_PUCRx and PWR_PDCRx, by `(offset - PUCRA) / 4`, with those of a
    /// port the chip lacks unused.
    pulls: [u32; 12],
    /// The pads that have pulls.
    pads: Vec<Pull>,
    bkp: [u32; 4],
    waker: Option<Waker>,
    /// When the chip last went into Stop mode.
    entered: Time,
    /// The last cycle without HCLK, while the chip wakes from Stop mode.
    starts: Option<u64>,
    /// When the regulator reaches the range that VOS selects, while VOSF is
    /// set.
    settles: Option<Time>,
}

/// Refuse `value` if it has a bit of `refused` set.
fn refuse(value: u32, refused: &[Refused]) -> Result<(), PeripheralFault> {
    match refused.iter().find(|(bits, _)| value & bits != 0) {
        Some(&(_, what)) => Err(PeripheralFault::Unmodelled { what }),
        None => Ok(()),
    }
}

/// The voltage range that PWR_CR1 `cr1` selects, from 1.
fn range(cr1: u32) -> usize {
    if cr1 & VOS == VOS_RANGE_2 { 2 } else { 1 }
}

impl Pwr {
    /// Refuse an access of `size` that the model does not take, and say
    /// whether PWR's clock runs.
    fn check(&self, size: Size, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let clocked = self.gate.is_on(cx);
        if !clocked && self.layout.unclocked_sr2.is_none() {
            return Err(PeripheralFault::Unmodelled {
                what: "PWR with its clock disabled in RCC_APBENR1",
            });
        }
        if size == Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: "a byte access to PWR" });
        }
        if !clocked && self.settles.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "PWR with its clock disabled in RCC_APBENR1 while PWR_SR2's VOSF is set",
            });
        }
        Ok(clocked)
    }

    /// The bits of the pull register at `offset`, if the chip has it.
    fn pull_bits(&self, offset: u32) -> Option<u32> {
        let port = offset.checked_sub(reg::PUCRA)? / 8;
        self.ports.get(port as usize).copied().filter(|&bits| bits != 0)
    }

    /// PWR_SR1's WUFI: the internal wake-up line is on and high.
    fn wufi(&self, cx: &BusCx) -> bool {
        self.cr3 & EIWUL != 0 && self.line.iter().any(|&net| cx.nets.level(net) == Level::High)
    }

    fn register(&self, offset: u32, cx: &BusCx) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 if self.layout.voltage_scaling => self.cr2,
            reg::CR3 => self.cr3,
            reg::CR4 => self.cr4,
            reg::SR1 => self.flags | if self.wufi(cx) { WUFI } else { 0 },
            reg::SCR => 0,
            reg::SR2 => self.layout.sr2 | if self.settles.is_some() { VOSF } else { 0 },
            reg::BKP0R..=reg::BKP3R if self.layout.backup_registers => {
                self.bkp[((offset - reg::BKP0R) / 4) as usize]
            }
            _ if self.pull_bits(offset).is_some() => {
                self.pulls[((offset - reg::PUCRA) / 4) as usize]
            }
            _ => return Err(self.names.no_model(offset)),
        })
    }

    /// Pull the pads as PWR_PUCRx, PWR_PDCRx and APC say.
    ///
    /// Sections 5.4.8 to 5.4.17: a pull-up acts only "while the corresponding
    /// PDi bit is zero", and a pull-down whatever PUi is.
    fn apply_pulls(&mut self, cx: &mut BusCx) {
        let applied = self.cr3 & APC != 0;
        for Pull { port, pin, driver, driven } in &mut self.pads {
            let set = |register: usize| applied && self.pulls[register] >> *pin & 1 != 0;
            let drive = if set(2 * *port + 1) {
                Drive::PullDown
            } else if set(2 * *port) {
                Drive::PullUp
            } else {
                Drive::HighZ
            };
            if drive != *driven {
                *driven = drive;
                cx.drive(*driver, drive);
            }
        }
    }

    /// Refuse a register's `value` with a bit set that is neither one of
    /// `bits` nor of a wake-up pin the chip has. `reserved` says which
    /// register.
    fn check_pins(
        &self,
        value: u32,
        bits: u32,
        reserved: &'static str,
    ) -> Result<(), PeripheralFault> {
        let pins = mask(self.wake_up_pins.iter());
        refuse(
            value,
            &[
                (!(bits | WAKE_UP_PINS), reserved),
                (WAKE_UP_PINS & !pins, "a bit in PWR of a wake-up pin that the chip does not have"),
            ],
        )
    }

    fn write_register(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CR1 => self.write_cr1(value, cx)?,
            reg::CR2 if self.layout.voltage_scaling => {
                refuse(
                    value ^ CR2_RESET,
                    &[(!(PVDE | PVDFT | PVDRT | PVMENDAC), "a reserved bit of PWR_CR2")],
                )?;
                refuse(
                    value,
                    &[
                        (PVDE, "the programmable voltage detector (PWR_CR2 PVDE)"),
                        (PVMENDAC, "the monitoring of the DAC's supply (PWR_CR2 PVMENDAC)"),
                    ],
                )?;
                self.cr2 = value;
            }
            reg::CR3 => {
                self.check_pins(value, self.layout.cr3_bits, "a reserved bit of PWR_CR3")?;
                let without = self.wake_up_pins.iter().filter(|pin| pin.pin.is_none());
                refuse(
                    value,
                    &[(
                        mask(without),
                        "a wake-up pin enabled in PWR_CR3 that the package has no pin for",
                    )],
                )?;
                self.configure_pins(value, self.cr4, cx);
                self.apply_pulls(cx);
            }
            reg::CR4 => {
                self.check_pins(value, self.layout.cr4_bits, "a reserved bit of PWR_CR4")?;
                refuse(value, self.layout.cr4_refused)?;
                self.configure_pins(self.cr3, value, cx);
            }
            // Read-only.
            reg::SR1 | reg::SR2 => {}
            reg::SCR => {
                self.check_pins(value, CSBF, "a reserved bit of PWR_SCR")?;
                self.flags &= !value;
            }
            reg::BKP0R..=reg::BKP3R if self.layout.backup_registers => {
                refuse(value, &[(!BKP, "a reserved bit of PWR_BKPxR")])?;
                self.bkp[((offset - reg::BKP0R) / 4) as usize] = value;
            }
            _ => {
                let Some(bits) = self.pull_bits(offset) else {
                    return Err(self.names.no_model(offset));
                };
                let what = if offset & 4 == 0 {
                    "a reserved bit of PWR_PUCRx"
                } else {
                    "a reserved bit of PWR_PDCRx"
                };
                refuse(value, &[(!bits, what)])?;
                self.pulls[((offset - reg::PUCRA) / 4) as usize] = value;
                self.apply_pulls(cx);
            }
        }
        Ok(())
    }

    /// The wake-up pins at their active level, which are enabled.
    fn active_pins(&self) -> u32 {
        let active = |pin: &&WakeUpPin| pin.seen.is_some_and(|(_, level)| self.wakes(pin, level));
        mask(self.wake_up_pins.iter().filter(active))
    }

    /// Whether `level` is the one at which `pin` wakes the chip. An unclear
    /// one is taken for low.
    fn wakes(&self, pin: &WakeUpPin, level: Level) -> bool {
        (level == Level::High) != (self.cr4 >> pin.bit & 1 != 0)
    }

    /// Take new values of PWR_CR3 and PWR_CR4, with the wake-up pins read up
    /// to now: a pin that they put at its active level sets its flag.
    fn configure_pins(&mut self, cr3: u32, cr4: u32, cx: &mut BusCx) {
        let before = self.active_pins();
        (self.cr3, self.cr4) = (cr3, cr4);
        let now = cx.clock.time_of_edge(cx.cycle);
        for wake_up in &mut self.wake_up_pins {
            let Some(pin) = wake_up.pin.filter(|_| cr3 >> wake_up.bit & 1 != 0) else {
                wake_up.seen = None;
                continue;
            };
            if wake_up.seen.is_none() {
                let level = cx.nets.reading_at(pin.input, now);
                wake_up.seen = Some((cx.nets.reading_cursor(pin.input, now), level));
                if let Some(finding) = Finding::unclear_input(level, pin.net, now, BY) {
                    cx.report(finding);
                }
            }
        }
        self.flags |= self.active_pins() & !before;
        self.watch_pins(cx);
    }

    /// Read the enabled wake-up pins up to now, and set the flags of those
    /// that went to their active level.
    fn read_pins(&mut self, cx: &mut BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        for index in 0..self.wake_up_pins.len() {
            let wake_up = &mut self.wake_up_pins[index];
            let (Some(pin), Some((cursor, level))) = (wake_up.pin, &mut wake_up.seen) else {
                continue;
            };
            let changes: Vec<Change> =
                cx.nets.reading_changes_since(pin.input, cursor, now).collect();
            if let Some(last) = changes.last() {
                *level = last.to;
            }
            let wake_up = &self.wake_up_pins[index];
            for Change { time, from, to } in changes {
                if let Some(finding) = Finding::unclear_input(to, pin.net, time, BY) {
                    cx.report(finding);
                }
                if self.wakes(wake_up, to) && !self.wakes(wake_up, from) {
                    self.flags |= 1 << wake_up.bit;
                }
            }
        }
    }

    /// Have the chip poll PWR when an enabled wake-up pin or the internal
    /// wake-up line changes.
    fn watch_pins(&self, cx: &mut BusCx) {
        let Some(waker) = &self.waker else { return };
        for wake_up in &self.wake_up_pins {
            let Some(pin) = wake_up.pin else { continue };
            let (wait, on) = (FIRST_PIN_WAIT + u64::from(wake_up.bit), WaitFor::Net(pin.net));
            cx.wait(WaitRequest::Cancel(wait, on));
            if wake_up.seen.is_some() {
                cx.wait(WaitRequest::Wait(wait, on, waker.clone()));
            }
        }
        for (wait, &net) in (LINE_WAIT..).zip(&self.line) {
            cx.wait(WaitRequest::Cancel(wait, WaitFor::Net(net)));
            cx.wait(WaitRequest::Wait(wait, WaitFor::Net(net), waker.clone()));
        }
    }

    /// Take a new PWR_CR1.
    fn write_cr1(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // A reserved bit "must be kept at reset value", which is 1 for the
        // C0's bit 9.
        refuse(value ^ CR1_RESET, &[(!self.layout.cr1_bits, "a reserved bit of PWR_CR1")])?;
        if self.layout.reserved_lpms.contains(&(value & LPMS)) {
            return Err(PeripheralFault::Unmodelled { what: "a reserved value of PWR_CR1's LPMS" });
        }
        refuse(value, self.layout.cr1_refused)?;
        let mut value = value;
        if self.layout.voltage_scaling {
            value = self.scale(value, cx)?;
            cx.shared_mut::<Shared>().dbp = value & DBP != 0;
        }
        cx.shared_mut::<Shared>().standby = match value & LPMS {
            LPMS_STANDBY => Some(Reset::Standby),
            lpms if lpms & LPMS_SHUTDOWN != 0 => Some(Reset::Shutdown),
            _ => None,
        };
        self.cr1 = value;
        Ok(())
    }

    /// Start the regulator towards the voltage range of a new PWR_CR1,
    /// `value`, if it changes, and return `value` with the VOS it keeps.
    ///
    /// As on a revision B STM32G071 on a NUCLEO-G071RB, VOS keeps its range
    /// on a write of 0b00 or 0b11, which "Cannot be written" (RM0444 rev 6
    /// section 4.4.1), and a change while VOSF is set starts the regulator
    /// again, with VOSF set until tVOST after it.
    fn scale(&mut self, value: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match value & VOS {
            VOS_RANGE_1 | VOS_RANGE_2 => value,
            _ => value & !VOS | self.cr1 & VOS,
        };
        if (value ^ self.cr1) & VOS == 0 {
            return Ok(value);
        }
        if range(value) == 2 {
            cx.shared_mut::<Shared>().clocks.set_range(2)?;
        }
        self.settles = Some(cx.clock.time_of_edge(cx.cycle) + self.voltage_scaling);
        Ok(value)
    }

    /// Clear VOSF once the regulator is in the new range, or have the chip
    /// poll PWR when it will be.
    fn settle(&mut self, cx: &mut BusCx) {
        let Some(at) = self.settles else { return };
        if cx.clock.time_of_edge(cx.cycle) >= at {
            self.settles = None;
            let clocks = &mut cx.shared_mut::<Shared>().clocks;
            clocks.set_range(range(self.cr1)).expect("range 1 allows what range 2 does");
        } else if let Some(waker) = &self.waker {
            // The cycle at that time is another once HCLK changes.
            for wait in [WaitFor::Cycle(cx.clock.edge_at_or_after(at)), WaitFor::Clock] {
                cx.wait(WaitRequest::Cancel(1, wait));
                cx.wait(WaitRequest::Wait(1, wait, waker.clone()));
            }
        }
    }
}

impl Pwr {
    fn read_register(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        self.settle(cx);
        let clocked = self.check(size, cx)?;
        self.read_pins(cx);
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        let value = match self.layout.unclocked_sr2 {
            Some(sr2) if !clocked && offset & !3 == reg::SR2 => sr2,
            _ => self.register(offset & !3, cx)?,
        };
        Ok((value & mask) >> shift)
    }

    /// A half-word write keeps the other half as it reads.
    fn write_lanes(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.settle(cx);
        let clocked = self.check(size, cx)?;
        self.read_pins(cx);
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        let register = offset & !3;
        let old = self.register(register, cx)?;
        if !clocked {
            return Ok(());
        }
        self.write_register(register, (old & !mask) | (value << shift & mask), cx)
    }
}

impl MemoryMapped for Pwr {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.read_register(addr, size, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.write_lanes(addr, size, value, cx)
    }
}

impl Pwr {
    /// Go into the mode that LPMS selects.
    fn enter(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if let Some(cause) = cx.shared::<Shared>().standby {
            self.read_pins(cx);
            refuse(
                self.flags,
                &[(
                    WAKE_UP_PINS,
                    "Standby or Shutdown mode with a wake-up flag set in PWR_SR1, which \
                     aborts the entry",
                )],
            )?;
            self.entered = cx.clock.time_of_edge(cx.cycle);
            cx.hold_in_reset(cause);
            return Ok(());
        }
        self.settle(cx);
        if self.settles.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode while PWR_SR2's VOSF is set",
            });
        }
        self.entered = cx.clock.time_of_edge(cx.cycle);
        cx.gate(Pwr::stopped(cx), false);
        gate::stop_oscillators(true, cx);
        Ok(())
    }

    /// The Stop mode that LPMS selects, if it selects one, with its wake-up
    /// times.
    fn stop_mode(&self) -> Option<(&'static StopMode, [Time; 2])> {
        let mut modes = self.layout.stop_modes.iter().zip(self.wake_up_times.stop.iter().copied());
        modes.find(|(mode, _)| mode.lpms == self.cr1 & LPMS)
    }

    /// While the chip is in Standby or Shutdown, take the supply from the SRAM,
    /// and wake the chip once a wake-up pin has set its flag or the internal
    /// wake-up line is high.
    fn follow_standby(&mut self, cx: &mut BusCx) {
        if self.standby == Standby::Entering {
            self.standby = Standby::Asleep;
            if self.shutdown || !self.layout.standby.retention || self.cr3 & RRS == 0 {
                cx.memory(MemoryRequest::PowerOff(self.sram));
            }
        }
        let wakes = self.flags & WAKE_UP_PINS != 0 || self.wufi(cx);
        if self.standby == Standby::Asleep && wakes {
            self.standby = Standby::No;
            let now = cx.clock.time_of_edge(cx.cycle);
            let until = if self.shutdown {
                self.clear(cx);
                now + self.wake_up_times.shutdown
            } else {
                let until = now + self.wake_up_times.standby;
                self.check_duration(self.layout.standby.shortest, until, cx);
                until
            };
            cx.shared_mut::<Shared>().woken_until = Some(until);
            let (driver, high) = &mut self.woken;
            *high = !*high;
            cx.drive(*driver, if *high { Drive::High } else { Drive::Low });
        }
    }

    /// Clear the registers that Standby keeps.
    fn clear(&mut self, cx: &mut BusCx) {
        self.flags = 0;
        self.cr3 = CR3_RESET;
        self.cr4 = 0;
        for pin in &mut self.wake_up_pins {
            pin.seen = None;
        }
        self.pulls = [0; 12];
        self.apply_pulls(cx);
        self.bkp = [0; 4];
    }

    /// Report the erratum of a mode if the chip, which leaves it now, is back
    /// in Run mode at `end` before the time has passed that avoids it.
    fn check_duration(&self, shortest: Option<(Time, &'static str)>, end: Time, cx: &mut BusCx) {
        if let Some((shortest, erratum)) = shortest
            && end < self.entered + shortest
        {
            cx.report(Finding::erratum(cx.clock.time_of_edge(cx.cycle), erratum));
        }
    }

    /// Wake from Stop mode, on HSISYS, which RCC selected on the way in.
    fn wake(&mut self, cx: &mut BusCx) {
        let (mode, [flash_on, flash_off]) = self.stop_mode().expect("the chip went into the mode");
        let time = if self.cr1 & FPD_STOP == 0 { flash_on } else { flash_off };
        let now = cx.clock.time_of_edge(cx.cycle);
        self.check_duration(mode.shortest, now + time, cx);
        let hz = u128::from(cx.shared::<Shared>().clocks.rate().hz);
        let (hclk, at) = mode.hclk_cycles.unwrap_or((0, 1));
        let ps = u128::from(time.as_ps()) - u128::from(hclk) * 1_000_000_000_000 / u128::from(at);
        let cycles = (ps * hz).div_ceil(1_000_000_000_000) as u64 + hclk;
        cx.halt_core(cycles);
        // A domain runs from the edge after the one that opens it.
        self.starts = Some(cx.cycle + cycles - 1);
    }

    /// The domain of what Stop mode stops.
    fn stopped(cx: &BusCx) -> DomainId {
        cx.shared::<Shared>().stopped.expect("a chip with a PWR has the domain")
    }
}

impl Peripheral for Pwr {
    /// HCLK starts again once the chip has woken, VOSF clears once the
    /// regulator is in its new range, and the wake-up pins set their flags.
    fn poll(&mut self, cx: &mut BusCx) {
        self.settle(cx);
        self.read_pins(cx);
        self.watch_pins(cx);
        self.follow_standby(cx);
        let Some(cycle) = self.starts else { return };
        if cx.cycle >= cycle {
            self.starts = None;
            cx.gate(Pwr::stopped(cx), true);
            gate::stop_oscillators(false, cx);
        } else if let Some(waker) = &self.waker {
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(cycle)));
            cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(cycle), waker.clone()));
        }
    }

    fn set_waker(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match mode {
            Some(_) => self.enter(cx)?,
            None => self.wake(cx),
        }
        Ok(())
    }

    /// Every reset puts the registers back: RM0490 rev 6 section 6.1.2, and
    /// RM0444 rev 6 section 5.1.2. The chip puts back what is shared.
    ///
    /// Only a power-on reset clears SBF (RM0490 rev 6 section 5.4.5). Standby
    /// sets it, and resets PWR_CR1 and the G0's PWR_CR2 only (sections 5.4.1 to
    /// 5.4.18, and RM0444 rev 6 sections 4.4.1 to 4.4.19). RM0444 section 4.3.8
    /// disagrees: "All registers are reset after wake-up from Standby except
    /// for Power control register 3".
    ///
    /// Shutdown takes the registers too, but for those that the wake-up needs,
    /// which the wake-up clears.
    ///
    /// A reset that ends Standby returns the chip to Run mode at once here,
    /// though NRST may hold it for longer.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cr1 = CR1_RESET;
        self.cr2 = CR2_RESET;
        self.starts = None;
        self.settles = None;
        if matches!(cause, Reset::Standby | Reset::Shutdown) {
            self.standby = Standby::Entering;
            self.shutdown = cause == Reset::Shutdown;
            if self.shutdown {
                self.flags = 0;
            } else {
                self.flags |= SBF;
            }
            return Ok(());
        }
        if self.standby != Standby::No && !self.shutdown && cause != Reset::PowerOn {
            let now = cx.clock.time_of_edge(cx.cycle);
            self.check_duration(self.layout.standby.shortest, now, cx);
        }
        self.standby = Standby::No;
        let kept = if cause == Reset::PowerOn { 0 } else { self.flags & SBF };
        self.clear(cx);
        self.flags = kept;
        Ok(())
    }

    /// RCC's PWRRST resets PWR_CR1 and PWR_CR2 only: RM0490 rev 6 sections
    /// 5.4.3 to 5.4.5 and 5.4.8 to 5.4.18, and RM0444 rev 6 sections 4.4.3 to
    /// 4.4.5 and 4.4.8 to 4.4.19.
    ///
    /// The regulator goes back to range 1 as after a write of PWR_CR1.
    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.settle(cx);
        self.write_cr1(CR1_RESET, cx)?;
        self.cr2 = CR2_RESET;
        Ok(())
    }
}

pub mod f3;
pub mod f4;
pub mod u5;

#[cfg(test)]
mod g0_standby_tests;
#[cfg(test)]
mod g0_stop_tests;
#[cfg(test)]
mod g0_tests;
#[cfg(test)]
mod shutdown_tests;
#[cfg(test)]
mod standby_tests;
#[cfg(test)]
mod stop_tests;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod wake_up_tests;
