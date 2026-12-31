//! The monitors of the supplies: the programmable voltage detector of VDD,
//! RM0456 rev 7 section 10.6.2, and the monitors of VDDUSB, VDDIO2 and VDDA,
//! section 10.6.3.
//!
//! A monitor that is on compares its supply with a threshold of the
//! datasheet's, one as the supply rises and another as it falls. Its output is
//! a signal that EXTI has a line on: that of the PVD, which is PVDO, is high
//! while VDD is below the threshold, and that of another, which is its ready
//! flag, while its supply is above. Both are low while the monitor is off.
//! PVDLS at 111 compares the pin PVD_IN with VREFINT.
//!
//! The PVD's output is a system break of the timers while SYSCFG_CFGR2's PVDL
//! is set (table 543), which locks PVDE and PVDLS too.
//!
//! The monitors work in Stop 0 to Stop 2, and not in Stop 3. A reset switches
//! them off.
// TODO: measure on hardware how long a monitor takes to start and to notice a
// change, and whether switching one on or off is an edge for EXTI. DS14216 rev 5
// has no times, and the model takes none. Its outputs do change then.
//!
//! Not modelled, and a fault: a supply without a known voltage, one between the
//! two thresholds as its monitor is switched on, and one that has crossed a
//! threshold when the chip leaves Stop 3.

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, InputId, Level, NetId};
use microsim_core::units::Voltage;

use super::{AVM1EN, AVM2EN, IO2VMEN, PVD, PVDE, PVDO, UVMEN, refused};
use crate::timer::internal_break_of;
use crate::{Context, Description, Shared, gpio};

/// The outputs of the PVD and of the monitors, high as PVDO and the ready flags
/// are set. EXTI's lines 16 and 19 to 22.
pub const PVD_OUT: &str = "PWR_PVDO";
pub const VDDUSB_READY: &str = "PWR_VDDUSBRDY";
pub const VDDIO2_READY: &str = "PWR_VDDIO2RDY";
pub const VDDA1_READY: &str = "PWR_VDDA1RDY";
pub const VDDA2_READY: &str = "PWR_VDDA2RDY";

/// The signal that is high while SYSCFG_CFGR2's PVDL is set.
pub const PVD_LOCK: &str = "SYSCFG_PVDL";

/// The timers with a break input.
pub const BREAK_TIMERS: [&str; 5] = ["TIM1", "TIM8", "TIM15", "TIM16", "TIM17"];

/// PWR's waits for the supplies, one for each monitor, and for the lock.
const FIRST_WAIT: u64 = 32;

/// PVDLS for PVD_IN.
const PIN_LEVEL: usize = 7;

/// Two voltages: what a monitor compares with as its supply rises, and as it
/// falls.
#[derive(Clone, Copy)]
struct Thresholds {
    rising: Voltage,
    falling: Voltage,
}

/// What a monitor compares: a net against ground, and with what.
#[derive(Clone, Copy)]
struct Input {
    net: NetId,
    thresholds: Thresholds,
}

/// What tells the monitors apart.
#[derive(Clone, Copy)]
struct Kind {
    /// Its enable bit in PWR_SVMCR.
    enable: u32,
    /// Its flag in PWR_SVMSR.
    flag: u32,
    /// The signal that it drives.
    output: &'static str,
    /// What it refuses with no known voltage, and with one between the
    /// thresholds.
    unknown: &'static str,
    unsure: &'static str,
}

/// The PVD, and the monitors of VDDUSB, VDDA and VDDIO2.
const KINDS: [Kind; 5] = [
    Kind {
        enable: PVDE,
        flag: PVDO,
        output: PVD_OUT,
        unknown: "the PVD with no voltage known for what it compares",
        unsure: "the PVD switched on with VDD between its two thresholds",
    },
    Kind {
        enable: UVMEN,
        flag: UVMEN,
        output: VDDUSB_READY,
        unknown: "the monitor of VDDUSB with no voltage known for it",
        unsure: "the monitor of VDDUSB switched on with VDDUSB at its threshold",
    },
    Kind {
        enable: AVM1EN,
        flag: AVM1EN,
        output: VDDA1_READY,
        unknown: "monitor 1 of VDDA with no voltage known for it",
        unsure: "monitor 1 of VDDA switched on with VDDA between its two thresholds",
    },
    Kind {
        enable: AVM2EN,
        flag: AVM2EN,
        output: VDDA2_READY,
        unknown: "monitor 2 of VDDA with no voltage known for it",
        unsure: "monitor 2 of VDDA switched on with VDDA between its two thresholds",
    },
    Kind {
        enable: IO2VMEN,
        flag: IO2VMEN,
        output: VDDIO2_READY,
        unknown: "the monitor of VDDIO2 with no voltage known for it",
        unsure: "the monitor of VDDIO2 switched on with VDDIO2 at its threshold",
    },
];

/// One of the monitors.
struct Monitor {
    kind: Kind,
    /// The inputs that it selects among: one, or for the PVD one for each value
    /// of PVDLS. None without rails.
    inputs: Vec<Input>,
    gnd: NetId,
    crossing: InputId,
    /// What the crossing compares.
    aimed: Option<(NetId, Voltage)>,
    /// Whether the input is above the threshold, while the monitor is on.
    above: Option<bool>,
    output: DriverId,
    /// What the output was last driven to.
    driven: Option<bool>,
}

impl Monitor {
    /// The flag, which is the output.
    fn is_high(&self) -> bool {
        match self.above {
            Some(above) => above != (self.kind.enable == PVDE),
            None => false,
        }
    }

    /// Whether `input` is above its threshold now, by where it was.
    fn compare(&self, input: Input, cx: &BusCx) -> Result<bool, PeripheralFault> {
        let is_above = |volts| match cx.nets.crossing(input.net, self.gnd, volts) {
            Level::High => Ok(true),
            Level::Low => Ok(false),
            _ => refused(self.kind.unknown),
        };
        let Thresholds { rising, falling } = input.thresholds;
        match self.above {
            Some(true) => is_above(falling),
            None if is_above(falling)? && !is_above(rising)? => {
                Err(PeripheralFault::Undefined { what: self.kind.unsure })
            }
            Some(false) | None => is_above(rising),
        }
    }

    /// Have the crossing compare `net` with `volts`, so that it wakes PWR.
    fn aim(&mut self, net: NetId, volts: Voltage, cx: &mut BusCx) {
        if self.aimed != Some((net, volts)) {
            self.aimed = Some((net, volts));
            cx.crossing_aim(self.crossing, net, self.gnd, volts);
        }
    }

    /// Have the output follow the flag.
    fn drive(&mut self, cx: &mut BusCx) {
        let is_high = self.is_high();
        if self.driven.replace(is_high) != Some(is_high) {
            cx.drive(self.output, if is_high { Drive::High } else { Drive::Low });
        }
    }
}

/// The PVD, and the monitors of VDDUSB, VDDA and VDDIO2.
pub struct Monitors {
    all: Vec<Monitor>,
    /// The pin PVD_IN, if the package has it.
    pvd_in: Option<(char, usize)>,
    lock: NetId,
    /// The drivers of the timers' breaks, and whether they are high.
    breaks: Vec<DriverId>,
    breaking: Option<bool>,
}

impl Monitors {
    pub fn new(chip: &Description, cx: &mut Context) -> Monitors {
        let volts = |symbol: &str| {
            let volts = cx.voltages.get(symbol);
            *volts.unwrap_or_else(|| panic!("the chip has no {symbol}"))
        };
        let pair = |symbol: &str| Thresholds {
            rising: volts(&format!("{symbol}(rising)")),
            falling: volts(&format!("{symbol}(falling)")),
        };
        let single = |symbol: &str| Thresholds { rising: volts(symbol), falling: volts(symbol) };
        let levels = (0..PIN_LEVEL).map(|level| pair(&format!("VPVD{level}")));
        let levels: Vec<_> = levels.chain([single("VREFINT")]).collect();
        let (usb, io2) = (single("VUVM"), single("VIO2VM"));
        let (vdda1, vdda2) = (pair("VAVM1"), pair("VAVM2"));

        let rails = cx.sim.rails(cx.sim.component());
        // Without rails, no monitor can be switched on.
        let gnd = rails.map_or_else(|| cx.signal(PVD_OUT), |rails| rails.gnd);
        let vdd = rails.map(|rails| rails.vcc);
        let vdda = cx.vdda.or(vdd);
        let mut monitor = |kind: &Kind, net: Option<NetId>, levels: &[Thresholds]| {
            let output = cx.signal(kind.output);
            let inputs = net
                .into_iter()
                .flat_map(|net| levels.iter().map(move |&thresholds| Input { net, thresholds }));
            Monitor {
                kind: *kind,
                inputs: inputs.collect(),
                gnd,
                crossing: cx.sim.nets_mut().crossing_add_movable(gnd, gnd, 1.0, Time::ZERO),
                aimed: None,
                above: None,
                output: cx.sim.driver_add(output, Electrical::PLACEHOLDER),
                driven: None,
            }
        };
        let [pvd, uvm, avm1, avm2, io2vm] = &KINDS;
        let all = vec![
            monitor(pvd, vdd, &levels),
            monitor(uvm, vdd, &[usb]),
            monitor(avm1, vdda, &[vdda1]),
            monitor(avm2, vdda, &[vdda2]),
            monitor(io2vm, vdd, &[io2]),
        ];
        let breaks = BREAK_TIMERS.map(|timer| {
            let net = cx.signal(&internal_break_of(timer));
            cx.sim.driver_add(net, Electrical::PLACEHOLDER)
        });
        Monitors {
            all,
            pvd_in: chip.pad_of("PVD_IN").map(|pad| gpio(pad).expect("a GPIO")),
            lock: cx.signal(PVD_LOCK),
            breaks: breaks.to_vec(),
            breaking: None,
        }
    }

    /// What `value` written to PWR_SVMCR, which holds `svmcr`, gives it: PVDL
    /// has PVDE and PVDLS "read only" (section 15.3.6).
    pub fn locked(&self, svmcr: u32, value: u32, cx: &BusCx) -> u32 {
        if self.is_locked(cx) { value & !PVD | svmcr & PVD } else { value }
    }

    fn is_locked(&self, cx: &BusCx) -> bool {
        cx.nets.level(self.lock) == Level::High
    }

    /// The input that the monitor with the index `index` compares, with
    /// PWR_SVMCR at `svmcr`.
    fn input(&self, index: usize, svmcr: u32, cx: &BusCx) -> Result<Input, PeripheralFault> {
        let monitor = &self.all[index];
        let level = if index == 0 { ((svmcr & PVD) >> 5) as usize } else { 0 };
        let Some(&input) = monitor.inputs.get(level) else { return refused(monitor.kind.unknown) };
        if index != 0 || level != PIN_LEVEL {
            return Ok(input);
        }
        let Some((port, pin)) = self.pvd_in else {
            return refused("PVD_IN on a package without its pin (PWR_SVMCR PVDLS)");
        };
        let port = &cx.shared::<Shared>().inputs[&port];
        if port.analog >> pin & 1 == 0 {
            return Err(PeripheralFault::Undefined {
                what: "the PVD on PVD_IN, whose pin PB7 is not in analog mode",
            });
        }
        Ok(Input { net: port.pads[pin].net, ..input })
    }

    /// Compare the supplies of the monitors that PWR_SVMCR at `svmcr` has on,
    /// and drive the outputs.
    pub fn follow(&mut self, svmcr: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        for index in 0..self.all.len() {
            if svmcr & self.all[index].kind.enable == 0 {
                self.all[index].above = None;
                self.all[index].drive(cx);
                continue;
            }
            let input = self.input(index, svmcr, cx)?;
            let monitor = &mut self.all[index];
            let above = monitor.compare(input, cx)?;
            monitor.above = Some(above);
            let Thresholds { rising, falling } = input.thresholds;
            monitor.aim(input.net, if above { falling } else { rising }, cx);
            monitor.drive(cx);
        }
        let breaks = self.all[0].is_high() && self.is_locked(cx);
        if self.breaking.replace(breaks) != Some(breaks) {
            // The clock security system drives the same nets, and either is a
            // break.
            let drive = if breaks { Drive::High } else { Drive::PullDown };
            self.breaks.iter().for_each(|&driver| cx.drive(driver, drive));
        }
        Ok(())
    }

    /// Refuse a supply that crossed a threshold in Stop 3, in which the
    /// monitors do not work.
    pub fn stop_3_check(&self, svmcr: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        for (index, monitor) in self.all.iter().enumerate() {
            if svmcr & monitor.kind.enable != 0
                && Some(monitor.compare(self.input(index, svmcr, cx)?, cx)?) != monitor.above
            {
                return refused(
                    "a supply that crossed the threshold of its monitor in Stop 3 mode, after \
                     which RM0456 does not say what EXTI sees",
                );
            }
        }
        Ok(())
    }

    /// The flags of PWR_SVMSR.
    pub fn flags(&self) -> u32 {
        let set = self.all.iter().filter(|monitor| monitor.is_high());
        set.fold(0, |flags, monitor| flags | monitor.kind.flag)
    }

    /// Have the chip poll PWR when a supply crosses a threshold or the lock is
    /// set.
    pub fn watch(&self, waker: &Waker, cx: &mut BusCx) {
        let inputs = self.all.iter().filter(|monitor| monitor.above.is_some());
        let nets = inputs.filter_map(|monitor| monitor.aimed).map(|(net, _)| net);
        for (wait, net) in (FIRST_WAIT..).zip(nets.chain([self.lock])) {
            cx.wait(WaitRequest::Cancel(wait, WaitFor::Net(net)));
            cx.wait(WaitRequest::Wait(wait, WaitFor::Net(net), waker.clone()));
        }
    }
}

#[cfg(test)]
mod tests;
