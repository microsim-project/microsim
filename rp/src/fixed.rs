//! The pins that have to stay at the level of their pull: TESTEN, SWCLK and
//! SWD.
//!
//! What another level does has no model, so it is a fault. TESTEN high is the
//! "Factory test mode" (RP2040 datasheet section 1.4.2), which the datasheet
//! does not describe: "Tie to GND". It has a pull-down (table 640).
//!
//! SWCLK and SWD are the Serial Wire Debug bus (section 2.3.4). They have
//! pull-ups (table 639), so nothing happens on them while no debugger drives
//! them. The debug ports behind them have no model, so a low level is a
//! fault. The registers of their pads, SWCLK and SWD in PADS_BANK0, have no
//! model either, so firmware cannot change the pulls.

use microsim_arm::mcu::Layout;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId, Rails};
use microsim_core::{Finding, PeripheralFault};

/// The electrical characteristics of the pulls.
// TODO: the values from the datasheet.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

/// A pin that has to stay at the level of its pull.
#[derive(Clone, Copy)]
pub(crate) struct Fixed {
    pub name: &'static str,
    pull: Drive,
    level: Level,
    /// What the other level does, which has no model.
    what: &'static str,
    /// The same, of a pin on the rail of that level.
    on_rail: &'static str,
}

/// The pins of this kind.
pub(crate) const FIXED: [Fixed; 3] = [
    Fixed {
        name: "TESTEN",
        pull: Drive::PullDown,
        level: Level::Low,
        what: "the factory test mode, which a high level enables",
        on_rail: "enables the factory test mode",
    },
    debug("SWCLK"),
    debug("SWD"),
];

/// The pin `name` of the debug bus.
const fn debug(name: &'static str) -> Fixed {
    Fixed {
        name,
        pull: Drive::PullUp,
        level: Level::High,
        what: "the debug port, which a low level reaches",
        on_rail: "reaches the debug port",
    }
}

/// Refuse `pin`, pulled to one of the chip's `rails` as `pull` says, on the
/// other one, where it `does` something with no model.
///
/// The level of a rail's net is what drives it says, which there is only the
/// pin's own pull: the pin would read as if it were open.
pub(crate) fn refuse_other_rail(
    pin: &str,
    net: NetId,
    rails: Rails,
    pull: Drive,
    does: &str,
) -> Result<(), String> {
    let (other, on) = match pull {
        Drive::PullUp => (rails.gnd, "GND"),
        _ => (rails.vcc, "the supply"),
    };
    match net == other {
        true => Err(format!("its pin {pin} is on {on}, which {does}: that is not modelled")),
        false => Ok(()),
    }
}

impl Fixed {
    /// Refuse the pin on `net` if that is the rail of the level that has no
    /// model.
    pub(crate) fn check(&self, net: NetId, rails: Rails) -> Result<(), String> {
        refuse_other_rail(self.name, net, rails, self.pull, self.on_rail)
    }
}

/// Add the pin `fixed` to the chip being built, on `net`, which it pulls
/// from the moment the chip is built.
pub(crate) fn add(sim: &mut sim::Builder, builder: &mut Layout, fixed: Fixed, net: NetId) {
    let driver = sim.add_driver(net, ELECTRICAL);
    let now = sim.now();
    sim.nets_mut().drive(driver, fixed.pull, now);
    builder.unmapped(fixed.name, Async::new(Pin { fixed, net }, watch));
}

/// A pin of this kind, on its net.
#[derive(Clone)]
struct Pin {
    fixed: Fixed,
    net: NetId,
}

impl MemoryMapped for Pin {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the pin has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the pin has no registers")
    }
}

/// The pin has no registers, so the chip never maps an address to it.
impl Registers for Pin {}

/// Fault if the pin has another level than its pull's.
async fn watch(cx: Cx<Pin>) {
    let Pin { fixed, net } = cx.regs(|pin| pin.clone());
    loop {
        let changed = cx.changed(net);
        // A pulse that came and went since the last look counts too.
        let (at, level) = cx.nets(|nets, clock| {
            let since = clock.time_of_edge(cx.now().saturating_sub(1));
            let history = nets.history(net);
            let recent = history.iter().rev().take_while(|&&(time, _)| time > since);
            let last = history.last().expect("a net's history is never empty");
            *recent.into_iter().find(|&&(_, level)| level != fixed.level).unwrap_or(last)
        });
        if let Some(finding) = Finding::unclear_input(level, net, at, fixed.name) {
            cx.report(finding);
        } else if level != fixed.level {
            cx.access(|_, bus| bus.fault(PeripheralFault::Unmodelled { what: fixed.what }));
        }
        changed.await;
    }
}

#[cfg(test)]
mod tests {
    use microsim_arm::mcu::{Mcu, Standalone};
    use microsim_core::sim::net::DriverId;
    use microsim_core::sim::{Sim, Time};
    use microsim_core::{ComponentFault, Fault};

    use super::*;
    use crate::rp2040::{Config, RUN, USB};
    use crate::tests::{in_u1, rom, rom_with};

    /// An RP2040 that loops for ever, with the pins that `wire` puts on nets.
    fn board(wire: impl Fn(&mut Sim, Rails) -> Vec<(&'static str, NetId)>) -> Standalone {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let pins = wire(&mut sim, rails);
        // nop, and a branch back to it.
        let mut chip = Mcu::builder("U1", Config::new(&rom_with(&[0xC0, 0x46, 0xFD, 0xE7])));
        for (pin, net) in pins {
            chip = chip.connect(pin, net);
        }
        let id = chip.rails(rails).build(&mut sim).unwrap();
        Standalone { sim, id, rails }
    }

    /// A test bench's driver on the pin `name`, which does nothing yet.
    fn bench(chip: &mut Standalone, name: &str) -> DriverId {
        let (net, rails) = (chip.pin(name).unwrap(), chip.rails);
        let mut bench = chip.sim.build_component("bench", None).on(rails);
        bench.add_driver(net, Electrical::PLACEHOLDER)
    }

    fn unmodelled(pin: &str, what: &'static str) -> Fault {
        let fault = PeripheralFault::Unmodelled { what };
        in_u1(ComponentFault::Peripheral { peripheral: pin.into(), fault })
    }

    /// The pins may be open: TESTEN is pulled down, and SWCLK and SWD up.
    /// Tables 639 and 640. The USB pins are not driven, as the pull-ups and
    /// pull-downs of the USB PHY are off after reset (table 436).
    #[test]
    fn the_open_pins_have_their_pulls() {
        let mut chip = board(|_, _| Vec::new());
        chip.run_to(Time::from_us(10)).unwrap();
        let level = |pin| chip.sim.nets().level(chip.pin(pin).unwrap());
        assert_eq!(level("TESTEN"), Level::Low);
        assert_eq!(level("SWCLK"), Level::High);
        assert_eq!(level("SWD"), Level::High);
        assert_eq!(USB.map(level), [Level::Floating; 2]);
    }

    /// A board ties TESTEN to GND, may tie RUN to IOVDD, and has the debug and
    /// the USB pins on connectors. Section 1.4.2: "Factory test mode pin. Tie
    /// to GND", and RUN "can be tied directly to IOVDD".
    #[test]
    fn the_pins_are_wired_as_the_datasheet_says() {
        let mut chip = board(|sim, rails| {
            let mut pins = vec![("TESTEN", rails.gnd), (RUN, rails.vcc)];
            pins.extend(["SWCLK", "SWD", "USB_DP", "USB_DM"].map(|pin| (pin, sim.add_net(pin))));
            pins
        });
        chip.run_to(Time::from_us(10)).unwrap();
        assert!(!chip.chip.held_in_reset());
    }

    /// TESTEN high is a fault, as the test mode has no model. Table 640: "Test
    /// enable (connect to Gnd)".
    #[test]
    fn a_high_testen_is_not_modelled() {
        let fault = unmodelled("TESTEN", "the factory test mode, which a high level enables");
        let mut chip = board(|_, _| Vec::new());
        let bench = bench(&mut chip, "TESTEN");
        chip.schedule_drive(bench, Drive::High, Time::from_us(5));
        chip.run_to(Time::from_us(4)).unwrap();
        assert_eq!(chip.run_to(Time::from_us(10)).err(), Some(fault));
    }

    /// A chip with one of the pins on the rail of the other level is not
    /// built: the pull cannot be told from a short there, and the level has
    /// no model. RUN on GND would hold the chip in reset for ever (section
    /// 2.12.5).
    #[test]
    fn a_pin_on_the_wrong_rail_is_refused() {
        for (pin, on_vcc) in [("TESTEN", true), ("SWCLK", false), ("SWD", false), (RUN, false)] {
            let mut sim = Sim::new();
            let rails = sim.add_rails("VCC", "GND");
            let rail = if on_vcc { rails.vcc } else { rails.gnd };
            let chip = Mcu::builder("U1", Config::new(&rom())).connect(pin, rail).rails(rails);
            let error = chip.build(&mut sim).err().map(|error| error.to_string());
            let (on, does) = match pin {
                "TESTEN" => ("the supply", "enables the factory test mode"),
                RUN => ("GND", "holds it in reset for ever"),
                _ => ("GND", "reaches the debug port"),
            };
            let why = format!("its pin {pin} is on {on}, which {does}: that is not modelled");
            assert_eq!(error, Some(format!("cannot build the RP2040: {why}")));
        }
    }

    /// A debugger that drives SWCLK or SWD low meets a debug port without a
    /// model, however short the pulse. Section 2.3.4: "The 2-wire Serial Wire
    /// Debug (SWD) port provides access to hardware and software debug
    /// features".
    #[test]
    fn a_debugger_on_the_debug_pins_is_not_modelled() {
        for pin in ["SWCLK", "SWD"] {
            let mut chip = board(|_, _| Vec::new());
            let bench = bench(&mut chip, pin);
            // A cycle of the ring oscillator is 154 ns.
            let start = Time::from_us(5) + Time::from_ns(10);
            chip.schedule_drive(bench, Drive::High, Time::from_us(1));
            chip.schedule_drive(bench, Drive::Low, start);
            chip.schedule_drive(bench, Drive::High, start + Time::from_ns(20));
            chip.run_to(Time::from_us(4)).unwrap();
            let fault = unmodelled(pin, "the debug port, which a low level reaches");
            assert_eq!(chip.run_to(Time::from_us(10)).err(), Some(fault), "{pin}");
        }
    }
}
