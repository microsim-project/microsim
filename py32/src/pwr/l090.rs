//! The PY32L090's PWR: PY32L090 Reference Manual (Chinese) V0.2 chapter 5,
//! cited here as RM, PY32T090 Reference Manual V0.3 chapter 5 for what that
//! does not say, and PY32L090 Datasheet V1.4, cited as DS.
//!
//! DBP and the voltage detector do what they do on the PY32F032 (see
//! [`crate::pwr`]), but the detector is off and its threshold the lowest after
//! reset. A system reset clears PWR_CR1 and PWR_CR2 (RM sections 5.4.1 and
//! 5.4.2).
//!
//! VCC_PORF tells a power-on, and firmware clears it in PWR_SCR. Only a
//! power-on sets it, and no reset clears it: section 5.4.5 of the PY32T090's
//! manual, which also has the reset value of PWR_SR, 0x4200. The PY32L090's
//! manual prints 0x0100, which is SBF, and has MR_RDY at 1 next to it.
//!
//! MR_VSEL at 10 lowers the voltage for a system clock of up to 8 MHz, and the
//! higher one is back 3 us after it is selected (sections 5.1.2 and 5.4.1). RCC
//! and the flash refuse a faster clock until then. What LPR_VSEL and DLPR_VSEL
//! select changes nothing in the model.
//!
//! # Low-power run mode
//!
//! LPMS at 110 selects it, and the system clock has to be the MSI (section
//! 5.3.1 and table 5-4). VR_MODE may give the chip the low-power regulator.
//! Puya's HAL writes LPMS first. Low-power sleep mode is light sleep in it.
//!
//! To leave it, firmware selects the main regulator, clears LPMS and waits for
//! MR_RDY and LPRUN_RUN_SWF in PWR_SR (the table's note 4). RCC refuses another
//! system clock until both are set. Each is set tWULPRUN after the write that
//! asks for it, 5 us (DS table 5-17). Going into the mode takes no time.
//!
//! LPRUN_RUN_SWF is 0 after reset, as section 5.4.5 has its reset value, though
//! the same table says that 1 is run mode.
// TODO: measure on hardware those times, and LPRUN_RUN_SWF after reset.
//!
//! # Stop modes
//!
//! Deep sleep with LPMS at 001 to 100 is one of the modes Stop 0 to Stop 3,
//! with the regulator of VR_MODE. Table 5-4 prints 000 to 011 for them, which
//! section 5.4.1, Puya's HAL and the PY32T090's manual contradict. The PLL, the
//! HSI, the HSE and the MSI stop, and what [`super::stops`] names stands still.
//!
//! From run mode, the HSI has to be on and at 8 MHz, with HSIDIV, HPRE and PPRE
//! at 1, and the chip wakes on it, on the main regulator. From low-power run
//! mode, the chip wakes on the MSI, back in that mode. VR_MODE and LPMS stay as
//! firmware wrote them.
//!
//! Stop 1 and Stop 3 switch SRAM2 off, the SRAM from 0x2000_2000, which loses
//! what it holds (table 5-3). Stop 2 and Stop 3 switch the peripherals off that
//! cannot wake the chip, which the model resets: see [`loses_power`]. The other
//! registers and SRAM1 keep what they hold.
//!
//! The wake-up times are in DS table 5-17, for two settings: with HSION_CTRL at
//! 1 and FLS_SLPTIME at 00 after the low-power regulator, and with 0 and 01
//! after the deep one. The model splits them as it does for the other chips:
//! the HSI takes its start-up time, after the regulator's with HSION_CTRL at 0
//! and beside it with 1, and the flash the time of FLS_SLPTIME. That leaves 3
//! us from run mode, with 5 us for the low-power regulator, which is tWULPRUN,
//! and 11 us for the deep one. To low-power run mode, the MSI's start-up time
//! and the flash's leave 13 us, and the deep regulator takes 6 us more. With
//! FLSSLP_CTRL at 1, the flash wakes while the MSI starts.
// TODO: measure on hardware the times with other settings, and with the main
// regulator, for which the table has none.
//!
//! # Standby mode
//!
//! Deep sleep with LPMS at 101 is Standby mode, which the model takes for a
//! reset that lasts until a wake-up pin, NRST or the watchdog ends it. SBF, and
//! IWDGRST_WUF or PINRST_WUF, tell firmware (section 5.4.5). PWR_CR3, PWR_CR4,
//! PWR_SR and the registers of the pulls keep their values, and so does SRAM1
//! unless SRAM1PDSTD is set. The manual calls that bit 0 after reset and prints
//! the register's reset value as 0x0500, with the bit and LD_EN set. The
//! PY32T090's has 0, and so has the model.
//!
//! A wake-up pin sets its flag at each edge that WPx selects, in every mode,
//! while EWUPx is set. In Standby mode, the pads are in analog mode, with the
//! pulls of PWR_PUCRx and PWR_PDCRx if APC is set.
//!
//! The chip wakes in tWUSTB, 25 us, or 230 us with LD_EN, which has the flash
//! load the option bytes again (DS table 5-17). STDBY_MRRDY_WAIT adds its time.
// TODO: check on hardware the reset value of PWR_CR3, whether a wake-up pin that
// is at its level already wakes the chip, and how long PWR's pulls last after
// Standby mode.
//!
//! Not modelled, and a fault: the DLPR_VSEL for which only a pin wakes the
//! chip, Stop mode with an FLS_SLPTIME shorter than the 3 us that the flash
//! needs, for code in the SRAM, unless FLSSLP_CTRL has it wake with the MSI,
//! Standby mode with a flag of a wake-up pin set, or without PU13 while PD13 is
//! NRST, which section 5.4.6 rules out, a reset in low-power run mode but by
//! NRST, the watchdog or the supply (AN1112 V1.1 section 2), reserved bits and
//! values, and byte accesses.

use microsim_core::PeripheralFault;
use microsim_core::chip::DomainId;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_stm32::gate::{self, Gate};
use microsim_stm32::pulls::Pulls;
use microsim_stm32::rcc::lanes;
use microsim_stm32::reset::{NrstMode, WOKEN};
use microsim_stm32::wake_up::WakeUpPins;
use microsim_stm32::{
    Context, ModelledRegister, Names, PeripheralDescription, RTC_WAKES, Shared, TAMP_WAKES,
};

use super::low_power_run::{Flag, VR_MODE_LPR};
use super::pvd::Pvd;
use super::{
    DBP, F032_PVDO, FLS_SLPTIME, FLSSLP_CTRL, LPMS, LPR_VSEL, LPRUN2RUN_RDY as LPRUN_RUN_SWF,
    MR_RDY, MR_VSEL, VR_MODE, VR_MODE_DLPR, common_kind, refused,
};
use crate::Description;
use crate::rcc::l090::LOW_VOLTAGE_HZ;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const CR3: u32 = 0x08;
    pub const CR4: u32 = 0x0C;
    pub const SR: u32 = 0x10;
    pub const SCR: u32 = 0x14;
    pub const PUCRA: u32 = 0x20;
    pub const PUCRD: u32 = 0x38;
    pub const PDCRD: u32 = 0x3C;
}

// PWR_CR1, RM section 5.4.1.
const CR1_RESET: u32 = 0x0200_0000;
const LPMS_RUN: u32 = 0b000;
const LPMS_STOP_3: u32 = 0b100;
const LPMS_STANDBY: u32 = 0b101;
const LPMS_LPRUN: u32 = 0b110;
const MR_VSEL_LOW: u32 = 0b10 << 16;
const DLPR_VSEL: u32 = 0b11 << 20;
const HSION_CTRL: u32 = 1 << 25;
const STDBY_MRRDY_WAIT: u32 = 0b11 << 26;
const CR1_BITS: u32 = LPMS
    | DBP
    | VR_MODE
    | FLS_SLPTIME
    | MR_VSEL
    | LPR_VSEL
    | DLPR_VSEL
    | FLSSLP_CTRL
    | HSION_CTRL
    | STDBY_MRRDY_WAIT;
/// The microseconds of FLS_SLPTIME and STDBY_MRRDY_WAIT.
const FLASH_US: [u64; 4] = [3, 5, 1, 0];
const STANDBY_WAIT_US: [u64; 4] = [0, 5, 10, 20];

// PWR_CR3, RM section 5.4.3.
const EWUP: u32 = 0xFF;
const LD_EN: u32 = 1 << 8;
const APC: u32 = 1 << 9;
const SRAM1PDSTD: u32 = 1 << 10;

// PWR_SR and PWR_SCR, RM sections 5.4.5 and 5.4.6.
const WUF: u32 = 0xFF;
const SBF: u32 = 1 << 8;
const IWDGRST_WUF: u32 = 1 << 12;
const PINRST_WUF: u32 = 1 << 13;
const VCC_PORF: u32 = 1 << 14;
/// The flags that stay set until PWR_SCR clears them.
const SCR_BITS: u32 = WUF | SBF | IWDGRST_WUF | PINRST_WUF | VCC_PORF;

/// PWR_PUCRD after a power-on: PU13, for NRST.
const PUCRD_RESET: u32 = 1 << 13;

/// tWULPRUN, DS table 5-17.
const RUN_TIME: Time = Time::from_us(5);
/// Until the higher voltage of MR_VSEL is there, RM section 5.1.2.
const VOLTAGE_TIME: Time = Time::from_us(3);
/// tWUSTB without and with LD_EN, DS table 5-17.
const STANDBY_TIMES: [Time; 2] = [Time::from_us(25), Time::from_us(230)];

/// Where SRAM2 starts, RM table 3-1.
const SRAM2: u32 = 0x2000_2000;

/// The registers of PWR on the PY32L090.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(CR1_RESET) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    // The manuals do not agree on the reset values of these: see above.
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: None },
    ModelledRegister { name: "CR4", offset: reg::CR4, reset: None },
    ModelledRegister { name: "SR", offset: reg::SR, reset: None },
    ModelledRegister { name: "SCR", offset: reg::SCR, reset: Some(0) },
    ModelledRegister { name: "PUCRA", offset: 0x20, reset: Some(0) },
    ModelledRegister { name: "PDCRA", offset: 0x24, reset: Some(0) },
    ModelledRegister { name: "PUCRB", offset: 0x28, reset: Some(0) },
    ModelledRegister { name: "PDCRB", offset: 0x2C, reset: Some(0) },
    ModelledRegister { name: "PUCRC", offset: 0x30, reset: Some(0) },
    ModelledRegister { name: "PDCRC", offset: 0x34, reset: Some(0) },
    ModelledRegister { name: "PUCRD", offset: reg::PUCRD, reset: Some(PUCRD_RESET) },
    ModelledRegister { name: "PDCRD", offset: reg::PDCRD, reset: Some(0) },
];

/// Whether Stop 2 and Stop 3 switch a peripheral of `kind` off, which then
/// loses its registers: RM table 5-3, note 7.
fn loses_power(kind: &str) -> bool {
    let kind = common_kind(kind);
    kind.starts_with("tim")
        || matches!(
            kind,
            "dma" | "usart" | "uart" | "spi" | "adc" | "dac" | "opa" | "pwm" | "wwdg" | "crc"
        )
}

/// Where the chip stands with Standby mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Standby {
    No,
    /// The reset that starts it is over, and the memory still has its supply.
    Entering,
    Asleep,
}

#[derive(Clone)]
struct Pwr {
    base: u32,
    names: Names,
    gate: Gate,
    cr1: u32,
    cr3: u32,
    cr4: u32,
    pvd: Pvd,
    /// The flags that PWR_SCR clears.
    flags: u32,
    mr_ready: Flag,
    run_ready: Flag,
    /// The chip is in low-power run mode, or was as LPMS selected a mode that
    /// deep sleep goes into from there.
    in_low_power_run: bool,
    /// The last reset was one that low-power run mode does not support.
    reset_in_low_power_run: bool,
    wake_up_pins: WakeUpPins,
    /// The nets of [`RTC_WAKES`] and [`TAMP_WAKES`].
    lines: [NetId; 2],
    pulls: Pulls,
    standby: Standby,
    /// The driver of [`WOKEN`], and whether it drives it high.
    woken: (DriverId, bool),
    /// PWR_CR1's STDBY_MRRDY_WAIT as the chip went into Standby mode.
    standby_wait: usize,
    /// SRAM1, and the size of SRAM2.
    sram: (u32, u32),
    /// The peripherals of [`loses_power`], by their base addresses.
    unpowered: Vec<u32>,
    /// The start-up times of the HSI and the MSI.
    start_ups: [Time; 2],
    /// The last cycle without HCLK, while the chip wakes from Stop mode.
    starts: Option<u64>,
}

/// Add PWR.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    // The pins of SWD have the port's pulls, and PA6 to PA8 are in the backup
    // domain: RM sections 5.4.7 and 5.4.8. The manual ends the port at PA13.
    let reserved = |port| if port == 'A' { [0xC1D0, 0xC1E0] } else { [0; 2] };
    let mut pulls = Pulls::new('D', reserved, chip, cx);
    pulls.value_set(reg::PUCRD - reg::PUCRA, PUCRD_RESET);
    let woken = cx.signal(WOKEN);
    let unpowered = chip.peripherals.iter().filter(|other| loses_power(&other.kind));
    let (sram, size) = chip.ram;
    let pwr = Pwr {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        cr1: CR1_RESET,
        cr3: 0,
        cr4: 0,
        pvd: Pvd::new(0, true, cx),
        flags: VCC_PORF,
        mr_ready: Flag::set(),
        run_ready: Flag::default(),
        in_low_power_run: false,
        reset_in_low_power_run: false,
        wake_up_pins: WakeUpPins::of(chip, 0, cx),
        lines: [RTC_WAKES, TAMP_WAKES].map(|line| cx.signal(line)),
        pulls,
        standby: Standby::No,
        standby_wait: 0,
        woken: (cx.sim.driver_add(woken, Electrical::PLACEHOLDER), false),
        sram: (sram, sram + size - SRAM2),
        unpowered: unpowered.map(|other| other.base).collect(),
        start_ups: [cx.hsi.start_up, cx.time("tStab(MSI)")],
        starts: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(pwr, behaviour));
}

/// Tell the other peripherals what a reset left, and catch up when a register,
/// a wake-up pin or VCC changes, or something is due.
async fn behaviour(cx: Cx<Pwr>) {
    cx.access(|pwr, bus| {
        if pwr.reset_in_low_power_run {
            bus.fault(PeripheralFault::Unmodelled {
                what: "a reset by software, the window watchdog or the option bytes in low-power \
                       run mode",
            });
        }
        pwr.publish(bus);
        pwr.pvd.publish(bus);
    });
    loop {
        let (wake, nets) = cx.access(|pwr, bus| {
            let due = pwr.pvd.catch_up(bus).unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            });
            let flag = pwr.flags_follow(bus);
            pwr.pins_read(bus);
            pwr.standby_follow(bus);
            let nets = pwr.wake_up_pins.nets().chain(pwr.lines).chain(pwr.pvd.input());
            let nets = nets.collect::<Vec<_>>();
            (pwr.start(bus).into_iter().chain(due).chain(flag).min(), nets)
        });
        let wake = wake.map(|cycle| cx.until(cycle));
        let nets = nets.into_iter().map(|net| cx.changed(net));
        first([cx.written(), cx.clock_changed()].into_iter().chain(wake).chain(nets)).await;
    }
}

impl Pwr {
    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("PWR with its clock disabled in RCC_APBENR1");
        }
        if size == Size::Byte {
            return refused("a byte access to a PWR register");
        }
        Ok(())
    }

    /// PWR_CR1's field `field`.
    fn field(&self, field: u32) -> usize {
        ((self.cr1 & field) >> field.trailing_zeros()) as usize
    }

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.pvd.cr2,
            reg::CR3 => self.cr3,
            reg::CR4 => self.cr4,
            reg::SR => {
                let flags = [
                    (self.mr_ready.is_set, MR_RDY),
                    (self.run_ready.is_set, LPRUN_RUN_SWF),
                    (self.pvd.out, F032_PVDO),
                ];
                flags.iter().filter(|(is_set, _)| *is_set).fold(self.flags, |sr, (_, bit)| sr | bit)
            }
            reg::SCR => 0,
            reg::PUCRA..=reg::PDCRD => self.pulls.value(offset - reg::PUCRA),
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// Refuse the values of PWR_CR1 that are reserved or have no model.
    fn cr1_check(value: u32) -> Result<(), PeripheralFault> {
        if value & !CR1_BITS != 0 {
            return refused("a reserved bit of PWR_CR1");
        }
        if value & LPMS > LPMS_LPRUN {
            return refused("a reserved value of PWR_CR1's LPMS");
        }
        if value & VR_MODE == VR_MODE || value & LPR_VSEL == LPR_VSEL {
            return refused("a reserved value of PWR_CR1's VR_MODE or LPR_VSEL");
        }
        if !matches!(value & MR_VSEL, 0 | MR_VSEL_LOW) {
            return refused("a reserved value of PWR_CR1's MR_VSEL");
        }
        if value & DLPR_VSEL == DLPR_VSEL {
            return refused(
                "the lowest voltage of the deep low-power regulator, for which only a pin wakes \
                 the chip (PWR_CR1 DLPR_VSEL)",
            );
        }
        Ok(())
    }

    fn cr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        Pwr::cr1_check(value)?;
        let now = cx.clock.time_of_edge(cx.cycle);
        let (old, mode) = (self.cr1, value & LPMS);
        let leaves = self.in_low_power_run && mode == LPMS_RUN;
        let runs_low = mode == LPMS_LPRUN || self.in_low_power_run && !leaves;
        // Before deep sleep, firmware selects the regulator for it, at any
        // clock.
        let is_awake = matches!(mode, LPMS_RUN | LPMS_LPRUN);
        if is_awake && value & VR_MODE == VR_MODE_DLPR {
            return refused(
                "the deep low-power regulator in run mode or low-power run mode (PWR_CR1 VR_MODE)",
            );
        }
        let needs_slow = mode == LPMS_LPRUN || is_awake && value & VR_MODE == VR_MODE_LPR;
        if needs_slow && !cx.shared::<Shared>().low_power_sysclk {
            return refused(
                "low-power run mode or the low-power regulator with another system clock than the \
                 MSI (PWR_CR1 LPMS, VR_MODE)",
            );
        }
        if leaves && value & VR_MODE != 0 {
            return refused(
                "leaving low-power run mode without the main regulator (PWR_CR1 LPMS, VR_MODE)",
            );
        }
        if (value ^ old) & MR_VSEL != 0 {
            self.voltage_change(value & MR_VSEL != 0, now, cx)?;
        }
        if value & VR_MODE != 0 {
            self.mr_ready = Flag::default();
        } else if old & VR_MODE != 0 {
            // The chip only waits for a regulator that it did run without.
            let ran_without = self.in_low_power_run || old & LPMS == LPMS_RUN;
            self.mr_ready = if ran_without { Flag::at(now + RUN_TIME) } else { Flag::set() };
        }
        if leaves {
            self.run_ready = Flag::at(now + RUN_TIME);
        } else if runs_low {
            self.run_ready = Flag::default();
        }
        self.in_low_power_run = runs_low;
        self.cr1 = value;
        self.publish(cx);
        Ok(())
    }

    /// Change the voltage of the main regulator, to the lower one if `low`.
    fn voltage_change(&self, low: bool, now: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.settle(now)?;
        if shared.clocks.is_rising() {
            return refused("a change of PWR_CR1's MR_VSEL within 3 us of the one before");
        }
        if low {
            let sysclk = shared.clocks.rate().nominal_hz * shared.hpre;
            if sysclk > LOW_VOLTAGE_HZ {
                return refused("a system clock above 8 MHz for PWR_CR1's MR_VSEL at 10");
            }
            return shared.clocks.range_set(2);
        }
        shared.clocks.range_raise(1, now + VOLTAGE_TIME);
        Ok(())
    }

    /// Whether the chip is on its way back from low-power run mode.
    fn is_leaving_low_power_run(&self) -> bool {
        self.mr_ready.due.is_some() || self.run_ready.due.is_some()
    }

    /// Set the flags that are due, and tell RCC and the flash. The cycle of the
    /// next flag.
    fn flags_follow(&mut self, cx: &mut BusCx) -> Option<u64> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let flags = [&mut self.mr_ready, &mut self.run_ready];
        let next = flags.into_iter().filter_map(|flag| {
            flag.follow(now);
            flag.due
        });
        let next = next.min().map(|due| cx.clock.edge_at_or_after(due));
        self.publish(cx);
        next
    }

    /// Read the enabled wake-up pins up to now, and set the flags of those that
    /// had their edge.
    fn pins_read(&mut self, cx: &mut BusCx) {
        self.flags |= self.wake_up_pins.read(falling(self.cr4), cx);
    }

    fn cr3_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(EWUP | LD_EN | APC | SRAM1PDSTD) != 0 {
            return refused("a reserved bit of PWR_CR3");
        }
        if value & EWUP & self.wake_up_pins.without_pin() != 0 {
            return refused("a wake-up pin that the package does not have (PWR_CR3 EWUPx)");
        }
        self.cr3 = value;
        self.wake_up_pins.enable(value & EWUP, cx);
        self.publish(cx);
        Ok(())
    }

    fn cr4_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !0x5555 != 0 {
            return refused("a reserved bit or value of PWR_CR4");
        }
        self.cr4 = value;
        Ok(())
    }

    fn pulls_write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let register = offset - reg::PUCRA;
        let bits = self.pulls.bits(register).expect("the chip has ports A to D");
        // PU13 is there on every package, and PD13 has no other pad.
        if value & !bits != 0 {
            return refused("a reserved bit of a PWR_PUCRx or PWR_PDCRx, or one without a pad");
        }
        self.pulls.value_set(register, value);
        Ok(())
    }

    /// Go into the mode that LPMS selects.
    fn enter(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.is_leaving_low_power_run() {
            return refused("deep sleep before PWR_SR's MR_RDY and LPRUN_RUN_SWF are set");
        }
        match self.cr1 & LPMS {
            LPMS_RUN | LPMS_LPRUN => {
                refused("deep sleep without a Stop mode or Standby mode in PWR_CR1's LPMS")
            }
            LPMS_STANDBY => self.standby_enter(cx),
            stop => self.stop_enter(stop, cx),
        }
    }

    fn stop_enter(&self, mode: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let wakes_with_msi = self.in_low_power_run && self.cr1 & FLSSLP_CTRL != 0;
        if FLASH_US[self.field(FLS_SLPTIME)] < 3 && !wakes_with_msi {
            return refused(
                "Stop mode with PWR_CR1's FLS_SLPTIME at a value that rules out the flash after it",
            );
        }
        if self.pvd.stops(cx) {
            return refused("Stop mode while the voltage detector's filter has PCLK, which stops");
        }
        cx.gate(Self::stopped(cx), false);
        for gate in cx.shared::<Shared>().selected.clone() {
            // One that works there is on the LSI or the LSE, which run on.
            let gates = &cx.shared::<Shared>().gates;
            let kernel = gates.kernel(gate).filter(|_| gates.is_on(gate));
            let kernel = kernel.filter(|_| gates.in_stop(gate).works);
            gate::clock_in_stop(gate, kernel, cx);
        }
        gate::oscillators_stop(true, cx);
        if matches!(mode, 0b010 | LPMS_STOP_3) {
            cx.memory(MemoryRequest::PowerOffPart { addr: SRAM2, len: self.sram.1 });
        }
        if matches!(mode, 0b011 | LPMS_STOP_3) {
            for &base in &self.unpowered {
                cx.peripheral_reset(base, true);
                cx.peripheral_reset(base, false);
            }
        }
        Ok(())
    }

    /// How long the chip takes to wake from a Stop mode: see the module's
    /// documentation.
    fn wake_up_time(&self) -> Time {
        let mode = self.field(LPMS) - 1;
        let flash = Time::from_us(FLASH_US[self.field(FLS_SLPTIME)]);
        let [hsi, msi] = self.start_ups;
        if self.in_low_power_run {
            let regulator = if self.cr1 & VR_MODE == VR_MODE_DLPR { 6 } else { 0 };
            let start = if self.cr1 & FLSSLP_CTRL == 0 { msi + flash } else { msi.max(flash) };
            return start + Time::from_us(13 + regulator + [0, 1, 9, 9][mode]);
        }
        let regulator = Time::from_us([0, 5, 11][self.field(VR_MODE)]);
        let hsi = match self.cr1 & HSION_CTRL {
            0 => regulator + hsi,
            _ => regulator.max(hsi),
        };
        hsi + flash + Time::from_us(3 + [0, 0, 1, 1][mode])
    }

    /// Wake from a Stop mode, on the clock that RCC selected on the way in.
    fn wake(&mut self, cx: &mut BusCx) {
        let hz = u128::from(cx.shared::<Shared>().clocks.rate().hz);
        let time = u128::from(self.wake_up_time().as_ps());
        let cycles = (time * hz).div_ceil(1_000_000_000_000) as u64;
        cx.core_halt(cycles);
        // A domain runs from the edge after the one that opens it.
        self.starts = Some(cx.cycle + cycles - 1);
    }

    /// HCLK starts again once the chip has woken. The cycle of that, if it is
    /// still to come.
    fn start(&mut self, cx: &mut BusCx) -> Option<u64> {
        let cycle = self.starts?;
        if cx.cycle < cycle {
            return Some(cycle);
        }
        self.starts = None;
        cx.gate(Self::stopped(cx), true);
        gate::oscillators_stop(false, cx);
        None
    }

    /// The domain of what Stop mode stops.
    fn stopped(cx: &BusCx) -> DomainId {
        cx.shared::<Shared>().stopped.expect("a chip with a PWR has the domain")
    }

    fn standby_enter(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.pins_read(cx);
        if self.flags & WUF != 0 {
            return refused("Standby mode with the flag of a wake-up pin set (PWR_SR WUFx)");
        }
        let is_nrst = cx.shared::<Shared>().loaded.nrst_mode != NrstMode::Gpio;
        if is_nrst && self.pulls.value(reg::PUCRD - reg::PUCRA) & PUCRD_RESET == 0 {
            return refused("Standby mode with PD13 as NRST and PWR_PUCRD's PU13 clear");
        }
        cx.hold_in_reset(Reset::Standby);
        Ok(())
    }

    /// While the chip is in Standby mode, take the supply from the SRAM, and
    /// wake the chip once a wake-up pin has set its flag, or the RTC or TAMP
    /// requests its interrupt.
    fn standby_follow(&mut self, cx: &mut BusCx) {
        if self.standby == Standby::Entering {
            self.standby = Standby::Asleep;
            self.pulls.apply(self.cr3 & APC != 0, cx);
            let (sram1, sram2) = self.sram;
            cx.memory(match self.cr3 & SRAM1PDSTD {
                0 => MemoryRequest::PowerOffPart { addr: SRAM2, len: sram2 },
                _ => MemoryRequest::PowerOff(sram1),
            });
        }
        let requested = self.lines.iter().any(|&line| cx.nets.level(line) == Level::High);
        if self.standby == Standby::Asleep && (self.flags & WUF != 0 || requested) {
            self.standby = Standby::No;
            self.pulls.apply(false, cx);
            let wait = Time::from_us(STANDBY_WAIT_US[self.standby_wait]);
            let wakes = STANDBY_TIMES[usize::from(self.cr3 & LD_EN != 0)] + wait;
            let until = cx.clock.time_of_edge(cx.cycle) + wakes;
            cx.shared_mut::<Shared>().woken_until = Some(until);
            let (driver, high) = &mut self.woken;
            *high = !*high;
            cx.drive(*driver, if *high { Drive::High } else { Drive::Low });
        }
    }

    /// Tell RCC and the RTC whether DBP lets them be written, the flash and RCC
    /// whether the chip is in low-power run mode, and everyone whether deep
    /// sleep is Standby mode.
    fn publish(&self, cx: &mut BusCx) {
        let low = self.in_low_power_run
            || self.is_leaving_low_power_run()
            || self.cr1 & (LPMS | VR_MODE) == LPMS_RUN | VR_MODE_LPR;
        let standby = (self.cr1 & LPMS == LPMS_STANDBY).then_some(Reset::Standby);
        let new = (self.cr1 & DBP != 0, low, standby, self.cr3 & LD_EN != 0);
        let shared = cx.shared::<Shared>();
        let old = (shared.dbp, shared.low_power_run, shared.standby, shared.standby_loads_options);
        if old != new {
            let shared = cx.shared_mut::<Shared>();
            (shared.dbp, shared.low_power_run, shared.standby, shared.standby_loads_options) = new;
        }
    }
}

/// The wake-up pins for whose falling edge PWR_CR4 at `cr4` has WPx, by their
/// bits in PWR_CR3.
fn falling(cr4: u32) -> u32 {
    (0..8).fold(0, |bits, pin| bits | (cr4 >> (2 * pin) & 1) << pin)
}

impl MemoryMapped for Pwr {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        self.pins_read(cx);
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        Ok((self.register(offset & !3)? & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        self.pins_read(cx);
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        let value = self.register(offset & !3)? & !mask | value << shift & mask;
        match offset & !3 {
            reg::CR1 => self.cr1_write(value, cx)?,
            reg::CR2 => self.pvd.cr2_write(value, cx)?,
            reg::CR3 => self.cr3_write(value, cx)?,
            reg::CR4 => self.cr4_write(value)?,
            reg::SCR if value & !SCR_BITS != 0 => {
                return refused("a reserved bit of PWR_SCR");
            }
            reg::SCR => self.flags &= !value,
            offset @ reg::PUCRA..=reg::PDCRD => self.pulls_write(offset, value)?,
            // PWR_SR is read-only.
            _ => {}
        }
        Ok(())
    }
}

impl Registers for Pwr {
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        match mode {
            Some(_) => self.enter(cx)?,
            None => self.wake(cx),
        }
        Ok(true)
    }

    /// Only a power-on resets PWR_CR3, PWR_CR4, the flags and the pulls (RM
    /// sections 5.4.3 to 5.4.14, and those of the PY32T090's manual).
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        // The chip, which has forgotten the pins, drives none of them.
        self.pulls.apply(false, cx);
        let was_low = self.in_low_power_run;
        if matches!(cause, Reset::PowerOn | Reset::BrownOut) {
            let woken = self.woken;
            self.clone_from(initial);
            self.woken = woken;
        } else {
            let ends = match cause {
                _ if self.standby == Standby::No => 0,
                Reset::Watchdog => IWDGRST_WUF,
                Reset::External => PINRST_WUF,
                _ => 0,
            };
            self.flags |= ends;
            self.standby_wait = self.field(STDBY_MRRDY_WAIT);
            self.standby = Standby::No;
            self.control_reset(initial);
        }
        if cause == Reset::Standby {
            self.flags |= SBF;
            self.standby = Standby::Entering;
        } else {
            let is_supported = matches!(
                cause,
                Reset::PowerOn | Reset::BrownOut | Reset::External | Reset::Watchdog
            );
            self.reset_in_low_power_run = was_low && !is_supported;
        }
        self.pvd.restart();
    }

    /// RCC's PWRRST resets the pulls too (RM sections 5.4.7 to 5.4.14).
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.in_low_power_run || self.cr1 & (VR_MODE | MR_VSEL) != 0 {
            return refused(
                "a reset of PWR by RCC_APBRSTR1 on another regulator or voltage than after reset",
            );
        }
        self.pvd.release(cx);
        self.control_reset(initial);
        self.pulls.clear();
        self.pulls.value_set(reg::PUCRD - reg::PUCRA, PUCRD_RESET);
        Ok(())
    }
}

impl Pwr {
    /// Put back what every reset of PWR does.
    fn control_reset(&mut self, initial: &Pwr) {
        self.cr1 = CR1_RESET;
        self.pvd = initial.pvd.clone();
        (self.mr_ready, self.run_ready) = (Flag::set(), Flag::default());
        (self.in_low_power_run, self.reset_in_low_power_run) = (false, false);
        self.starts = None;
    }
}

#[cfg(test)]
mod low_power_run_tests;
#[cfg(test)]
mod standby_tests;
#[cfg(test)]
mod stop_tests;
#[cfg(test)]
pub mod testing;
#[cfg(test)]
mod tests;
