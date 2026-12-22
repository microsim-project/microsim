//! Which supply powers a DS3231, by Power Control and table 1.

use microsim_core::ComponentFault;
use microsim_core::sim::net::{Drive, DriverId, Electrical, InputId, Level, NetId, Nets, Rails};
use microsim_core::sim::{Builder, Signal, State, TaskCx, first};
use microsim_core::units::Voltage;

use super::Registers;

/// What the switch connects a supply through. It is inside the chip, and the
/// datasheet gives no resistance for it.
const SWITCH: Electrical = Electrical::PLACEHOLDER;

/// The nets of the chip's supply pins.
#[derive(Clone, Copy, Debug)]
pub struct Supplies {
    pub vcc: NetId,
    pub vbat: NetId,
    pub gnd: NetId,
}

/// VPF, at its lowest and its highest (Electrical Characteristics).
const POWER_FAIL: [Voltage; 2] = [Voltage::from_mv(2_450), Voltage::from_mv(2_700)];

/// What the chip is supplied by.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Condition {
    /// Whether VCC is below VPF.
    pub power_fail: bool,
    /// Whether VBAT is the active supply (table 1).
    pub battery: bool,
}

/// The switch between the supplies, whose output is the positive rail of the
/// chip's pins: the levels of its inputs are of the active supply (Electrical
/// Characteristics).
#[derive(Clone, Copy)]
pub(super) struct Switch {
    supplies: Supplies,
    /// Comparators of VCC with each of [`POWER_FAIL`].
    power_fail: [InputId; 2],
    /// A comparator of VCC with VBAT.
    above_battery: InputId,
    /// What connects the output to VCC and to VBAT.
    from: [DriverId; 2],
}

impl Switch {
    /// Put the component on the output of a switch between `supplies`.
    pub fn new(sim: &mut Builder, supplies: Supplies) -> Switch {
        let Supplies { vcc, vbat, gnd } = supplies;
        let (component, now) = (sim.component(), sim.now());
        let active = sim.add_net("DS3231 active supply");
        let nets = sim.nets_mut();
        nets.set_rails(component, Rails { vcc: active, gnd });
        let from = [vcc, vbat]
            .map(|vcc| nets.add_driver_on(active, component, Rails { vcc, gnd }, SWITCH));
        let power_fail = POWER_FAIL.map(|volts| nets.add_crossing(vcc, gnd, volts.as_volts(), now));
        let above_battery = nets.add_crossing(vcc, vbat, 0.0, now);
        let switch = Switch { supplies, power_fail, above_battery, from };
        for (driver, drive) in switch.drives(switch.condition(nets)) {
            nets.drive(driver, drive, now);
        }
        switch
    }

    /// Table 1. A chip whose VCC nobody knows runs on it.
    fn condition(&self, nets: &Nets) -> Condition {
        let is_low = |input| nets.reading(input) == Level::Low;
        let power_fail = is_low(self.power_fail[0]);
        Condition { power_fail, battery: power_fail && is_low(self.above_battery) }
    }

    /// How each of the switch's drivers connects its output.
    fn drives(&self, condition: Condition) -> [(DriverId, Drive); 2] {
        let [vcc, vbat] = self.from;
        match condition.battery {
            true => [(vcc, Drive::HighZ), (vbat, Drive::High)],
            false => [(vcc, Drive::High), (vbat, Drive::HighZ)],
        }
    }

    /// Follow the supplies while the chip has power, tell `registers` which it
    /// is, and raise `wake`.
    pub async fn follow(self, cx: TaskCx, mut registers: State<Registers>, wake: Signal) {
        loop {
            let changes = [self.supplies.vcc, self.supplies.vbat].map(|net| cx.changed(net));
            let condition = cx.nets(|nets| self.condition(nets));
            if cx.nets(|nets| self.power_fail.map(|input| nets.reading(input)))
                == [Level::High, Level::Low]
            {
                let what = "a DS3231 whose VCC is between the lowest and the highest VPF";
                cx.fault(ComponentFault::Undefined { what });
            }
            for (driver, drive) in self.drives(condition) {
                cx.drive(driver, drive);
            }
            registers.with(|registers| registers.supply(condition, cx.now()));
            wake.raise();
            first(changes).await;
        }
    }
}
