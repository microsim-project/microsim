//! The voltage detector (PVD) behind PWR_CR2 and PWR_SR: PY32F030 Reference
//! Manual V1.6 sections 5.4.2, 6.6.2 and 6.6.3.
//!
//! See [`crate::pwr`] for what it does.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, InputId, Level, NetId, Rails};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::{Context, Shared};

use super::refused;
use crate::kernel::Kernel;
use crate::rcc::PVDSEL;

// PWR_CR2, section 6.6.2.
pub const PVDE: u32 = 1 << 0;
pub const SRCSEL: u32 = 1 << 2;
pub const PVDT: u32 = 0b111 << 4;
/// The PY32F032's, with SRCSEL's place reserved: PY32F032 Reference Manual
/// (Chinese) V0.3 section 6.4.2.
pub const PVD_OUT_SEL: u32 = 1 << 7;
pub const FLTEN: u32 = 1 << 8;
pub const FLT_TIME: u32 = 0b111 << 9;
pub const BITS: u32 = PVDE | SRCSEL | PVDT | FLTEN | FLT_TIME;
const F032_BITS: u32 = PVDE | PVDT | PVD_OUT_SEL | FLTEN | FLT_TIME;

/// The clocks that the filter counts, by FLT_TIME.
///
/// The manual lists 1024 without a value. Puya's HAL has it as 110, which
/// leaves 111 reserved.
const FILTER: [u64; 7] = [1, 2, 4, 16, 64, 128, 1024];

/// How far the threshold of a falling VCC is below that of a rising one, also
/// for the brown-out reset.
///
/// Section 6.6.2, and VPVD_BOR_hyst of Datasheet V1.8 table 5-6.
pub const HYSTERESIS: Voltage = Voltage::from_uv(100_000);

/// Who reports an unclear input.
const BY: &str = "the voltage detector's input";

/// What the detector is connected to.
#[derive(Clone)]
struct Wiring {
    /// PVDO, which EXTI's line 16 sees.
    out: DriverId,
    /// The comparator proper, which PWR_CR2 aims.
    crossing: InputId,
    rails: Rails,
    /// VPVD0 to VPVD7 for a rising VCC. A chip without the detector has none.
    thresholds: Vec<Voltage>,
    vrefint: Voltage,
}

/// What the detector compares: a net against a voltage above ground.
type Aim = (NetId, Voltage);

/// A change that the filter holds back.
#[derive(Clone, Copy)]
struct Pending {
    kernel: Kernel,
    /// The edge of the clock at which the output changes.
    edge: u64,
}

/// The detector.
#[derive(Clone)]
pub struct Pvd {
    wiring: Wiring,
    /// PWR_CR2 has the PY32F032's bits.
    f032: bool,
    /// PWR_CR2.
    pub cr2: u32,
    /// The input is above its threshold.
    above: bool,
    /// The voltage of the input was known when last looked at.
    clear: bool,
    pending: Option<Pending>,
    /// PVDO.
    pub out: bool,
    /// What PVDO's net was last driven to.
    driven: Option<bool>,
    aimed: Option<Aim>,
    /// When what the detector compares last changed.
    since: Time,
}

impl Pvd {
    /// The detector, off, with PWR_CR2 at `cr2`, which has the PY32F032's bits
    /// with `f032`.
    pub fn new(cr2: u32, f032: bool, cx: &mut Context) -> Pvd {
        let out = cx.signal("PVD_OUT");
        let rails = cx.sim.rails(cx.sim.component()).expect("a chip with a PWR has rails");
        let volts = resting(rails).1.as_volts();
        let crossing =
            cx.sim.nets_mut().crossing_add_movable(rails.gnd, rails.gnd, volts, Time::ZERO);
        let thresholds = (0..8).map(|n| cx.voltages.get(&format!("VPVD{n}")).copied());
        let wiring = Wiring {
            out: cx.sim.driver_add(out, Electrical::PLACEHOLDER),
            crossing,
            rails,
            thresholds: thresholds.collect::<Option<_>>().unwrap_or_default(),
            vrefint: *cx.voltages.get("VREFINT").expect("the chip has a VREFINT"),
        };
        Pvd {
            wiring,
            f032,
            cr2,
            above: false,
            clear: true,
            pending: None,
            out: false,
            driven: None,
            aimed: None,
            since: Time::ZERO,
        }
    }

    fn is_on(&self) -> bool {
        self.cr2 & PVDE != 0
    }

    /// PVD_OUT_SEL, where there is one.
    fn output_select(&self) -> u32 {
        if self.f032 { PVD_OUT_SEL } else { 0 }
    }

    /// The filter is at work.
    fn filters(&self) -> bool {
        let bits = PVDE | FLTEN | self.output_select();
        self.cr2 & bits == bits
    }

    /// The net whose changes matter while the detector is on.
    pub fn input(&self) -> Option<NetId> {
        self.aimed.filter(|_| self.is_on()).map(|(net, _)| net)
    }

    pub fn cr2_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(if self.f032 { F032_BITS } else { BITS }) != 0 {
            return refused("a reserved bit of PWR_CR2");
        }
        if value & FLT_TIME == FLT_TIME {
            return refused("the reserved value 111 of PWR_CR2's FLT_TIME");
        }
        let locked = if self.f032 { PVDE | PVDT } else { PVDE };
        let writable = if cx.shared::<Shared>().detector_locked { !locked } else { !0 };
        let value = self.cr2 & !writable | value & writable;
        let changed = self.cr2 ^ value;
        let stays_on = self.is_on() && value & PVDE != 0;
        if self.f032 && stays_on && changed & PVDT != 0 {
            return refused("a change of the voltage detector's PVDT while the detector is on");
        }
        if stays_on && changed & (FLTEN | FLT_TIME | self.output_select()) != 0 {
            return refused("a change of the voltage detector's filter while the detector is on");
        }
        let old = std::mem::replace(&mut self.cr2, value);
        if self.filters() && !Pvd::kernel(cx).is_running(cx) {
            self.cr2 = old;
            return refused(
                "the voltage detector's filter while the oscillator that clocks it is off",
            );
        }
        self.since = cx.time();
        if changed & PVDE != 0 {
            self.hold_back(None, cx);
            (self.above, self.clear, self.out) = (false, true, false);
        }
        self.publish(cx);
        Ok(())
    }

    /// Tell RCC whether the filter needs its clock.
    pub fn publish(&self, cx: &mut BusCx) {
        if cx.shared::<Shared>().detector_filters != self.filters() {
            cx.shared_mut::<Shared>().detector_filters = self.filters();
        }
    }

    /// Let go of PCLK, for a reset of PWR alone.
    pub fn release(&mut self, cx: &mut BusCx) {
        self.hold_back(None, cx);
    }

    /// Keep the settings and PVDO through a reset of the chip, which has
    /// forgotten the pins and the clocks.
    pub fn restart(&mut self) {
        (self.pending, self.driven, self.aimed) = (None, None, None);
    }

    /// The clock that RCC_CCIPR selects.
    fn kernel(cx: &BusCx) -> Kernel {
        let shared = cx.shared::<Shared>();
        match (shared.ccipr & PVDSEL != 0, shared.lsc_is_lse) {
            (false, _) => Kernel::pclk(cx),
            (true, false) => Kernel::Lsi,
            (true, true) => Kernel::Lse,
        }
    }

    /// Whether Stop mode leaves the detector without its clock.
    pub fn stops(&self, cx: &BusCx) -> bool {
        self.filters() && matches!(Pvd::kernel(cx), Kernel::Pclk { .. })
    }

    /// What the crossing compares, by the comparison so far.
    fn aim_at(&self, cx: &BusCx) -> Aim {
        if self.cr2 & SRCSEL != 0 {
            return (cx.shared::<Shared>().inputs[&'B'].pads[7].net, self.wiring.vrefint);
        }
        let rising = self.wiring.thresholds[((self.cr2 & PVDT) >> 4) as usize];
        let falling = Voltage::from_uv(rising.as_uv() - HYSTERESIS.as_uv());
        (self.wiring.rails.vcc, if self.above { falling } else { rising })
    }

    /// Have the crossing compare `aim`, so that it wakes PWR.
    fn aim(&mut self, aim: Aim, cx: &mut BusCx) {
        if self.aimed != Some(aim) {
            (self.aimed, self.since) = (Some(aim), cx.time());
            cx.crossing_aim(self.wiring.crossing, aim.0, self.wiring.rails.gnd, aim.1);
        }
    }

    /// Whether the input is above its threshold now. A voltage that nobody
    /// knows is a finding, and below.
    fn compare(&mut self, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let ((net, volts), Rails { vcc, gnd, .. }) = (self.aim_at(cx), self.wiring.rails);
        let level = cx.nets.crossing(net, gnd, volts);
        let clear = matches!(level, Level::High | Level::Low);
        if !clear && net == vcc {
            return refused("the voltage detector with no voltage known for VCC");
        }
        if std::mem::replace(&mut self.clear, clear) && !clear {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        Ok(level == Level::High)
    }

    /// Bring PVDO up to the cycle being processed. The next cycle at which it
    /// changes by itself.
    pub fn catch_up(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        if self.aimed.is_none() {
            self.since = cx.time();
        }
        if self.is_on() {
            self.above = self.compare(cx)?;
            self.filter(cx);
            // The threshold moves with the comparison.
            self.aim(self.aim_at(cx), cx);
        } else {
            self.aim(resting(self.wiring.rails), cx);
        }
        if self.driven != Some(self.out) {
            self.driven = Some(self.out);
            cx.drive(self.wiring.out, if self.out { Drive::High } else { Drive::Low });
        }
        Ok(self.pending.map(|Pending { kernel, edge }| kernel.cycle_of(edge, cx)))
    }

    /// Pass the comparison on to PVDO, once it has held for as long as the
    /// filter wants.
    fn filter(&mut self, cx: &mut BusCx) {
        let due = self
            .pending
            .is_some_and(|Pending { kernel, edge }| kernel.now(cx).is_some_and(|now| now >= edge));
        if !self.filters() || due {
            self.hold_back(None, cx);
            self.out = !self.above;
        } else if self.out != self.above {
            self.hold_back(None, cx);
        } else if self.pending.is_none() {
            // The crossing knows when, between two cycles.
            let crossed = cx.nets.reading_stretch_at(self.wiring.crossing, cx.time()).0;
            let kernel = Pvd::kernel(cx);
            let seen = kernel.at_or_after(crossed.max(self.since).min(cx.time()), cx);
            let clocks = FILTER[((self.cr2 & FLT_TIME) >> 9) as usize];
            self.hold_back(Some(Pending { kernel, edge: seen + clocks }), cx);
        }
    }

    /// Have the filter hold a change back, or none. RCC leaves PCLK's divider
    /// alone while the filter counts PCLK.
    fn hold_back(&mut self, pending: Option<Pending>, cx: &mut BusCx) {
        let counts_pclk = |pending: Option<Pending>| {
            matches!(pending, Some(Pending { kernel: Kernel::Pclk { .. }, .. }))
        };
        let (before, after) = (counts_pclk(self.pending), counts_pclk(pending));
        if before != after {
            cx.shared_mut::<Shared>().clocks.pclk_hold(after);
        }
        self.pending = pending;
    }
}

/// Where the crossing of a detector that is off is aimed: at what never
/// changes.
fn resting(rails: Rails) -> Aim {
    (rails.gnd, Voltage::from_volts(1))
}

#[cfg(test)]
mod tests;
