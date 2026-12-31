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

use microsim_core::chip::layout::Layout;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, InputId, Level, NetId};
use microsim_core::{Finding, PeripheralFault, sim};

use crate::pad::{Characteristics, input_add, input_add_switched};

/// A pin that has to stay at the level of its pull.
#[derive(Clone, Copy)]
pub(crate) struct Fixed {
    pub name: &'static str,
    pull: Drive,
    level: Level,
    /// What the other level does, which has no model.
    what: &'static str,
    /// VOLTAGE_SELECT of PADS_BANK0 selects its thresholds.
    pub switched: bool,
}

/// The pins of this kind.
pub(crate) const FIXED: [Fixed; 3] = [
    Fixed {
        name: "TESTEN",
        pull: Drive::PullDown,
        level: Level::Low,
        what: "the factory test mode, which a high level enables",
        switched: false,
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
        switched: true,
    }
}

/// Add the pin `fixed` to the chip being built, on `net`, which it reads
/// and pulls by the pins' `characteristics` from the moment the chip is
/// built. Returns what it reads the net as.
pub(crate) fn add(
    sim: &mut sim::Builder,
    builder: &mut Layout,
    fixed: Fixed,
    net: NetId,
    characteristics: &Characteristics,
) -> InputId {
    let driver = sim.driver_add(net, characteristics.pad_drivers.of(fixed.name));
    let now = sim.now();
    sim.nets_mut().drive(driver, fixed.pull, now);
    let reads = match fixed.switched {
        true => input_add_switched(sim, net, characteristics),
        false => input_add(sim, net, &characteristics.thresholds),
    };
    builder.unmapped(fixed.name, Async::new(Pin { fixed, net, reads }, watch));
    reads
}

/// A pin of this kind, on its net, and what it reads the net as.
#[derive(Clone)]
struct Pin {
    fixed: Fixed,
    net: NetId,
    reads: InputId,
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
    let Pin { fixed, net, reads } = cx.regs(|pin| pin.clone());
    loop {
        let changed = cx.changed(net);
        // A pulse that came and went since the last look counts too.
        let (at, level) = cx.nets(|nets, clock| {
            let now = clock.time_of_edge(cx.now());
            let since = clock.time_of_edge(cx.now().saturating_sub(1));
            let mut recent =
                nets.reading_stretches(reads, now).take_while(|&(time, _)| time > since);
            let other = recent.find(|&(_, level)| level != fixed.level);
            other.unwrap_or_else(|| nets.reading_stretch_at(reads, now))
        });
        if let Some(finding) = Finding::unclear_input(level, net, at, fixed.name) {
            cx.report(finding);
        } else if level != fixed.level {
            cx.access(|_, bus| bus.fault(PeripheralFault::Unmodelled { what: fixed.what }));
        }
        changed.await;
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::{Mcu, Standalone};
    use microsim_core::sim::net::{DriverId, Electrical, Rails};
    use microsim_core::sim::{Sim, Time};
    use microsim_core::{ComponentFault, Fault};

    use super::*;
    use crate::rp2040::{RUN, USB};
    use crate::tests::{config, in_u1, rom_with};

    /// An RP2040 that loops for ever, with the pins that `wire` puts on nets.
    fn board(wire: impl Fn(&mut Sim, Rails) -> Vec<(&'static str, NetId)>) -> Standalone {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let pins = wire(&mut sim, rails);
        // nop, and a branch back to it.
        let mut chip = Mcu::builder("U1", config(&rom_with(&[0xC0, 0x46, 0xFD, 0xE7])));
        for (pin, net) in pins {
            chip = chip.pad(pin, net);
        }
        let id = chip.rails(rails).build(&mut sim).unwrap();
        Standalone { sim, id, rails }
    }

    /// A test bench's driver on the pin `name`, which does nothing yet.
    fn bench(chip: &mut Standalone, name: &str) -> DriverId {
        let (net, rails) = (chip.pad(name).unwrap(), chip.rails);
        let mut bench = chip.sim.component_build("bench", None).on(rails);
        bench.driver_add(net, Electrical::PLACEHOLDER)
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
        chip.advance_to(Time::from_us(10)).unwrap();
        let level = |pin| chip.sim.nets().level(chip.pad(pin).unwrap());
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
            pins.extend(["SWCLK", "SWD", "USB_DP", "USB_DM"].map(|pin| (pin, sim.net_add(pin))));
            pins
        });
        chip.advance_to(Time::from_us(10)).unwrap();
        assert!(!chip.chip.held_in_reset());
    }

    /// TESTEN high is a fault, as the test mode has no model. Table 640: "Test
    /// enable (connect to Gnd)".
    #[test]
    fn a_high_testen_is_not_modelled() {
        let fault = unmodelled("TESTEN", "the factory test mode, which a high level enables");
        let mut chip = board(|_, _| Vec::new());
        let bench = bench(&mut chip, "TESTEN");
        chip.driver_schedule(bench, Drive::High, Time::from_us(5));
        chip.advance_to(Time::from_us(4)).unwrap();
        assert_eq!(chip.advance_to(Time::from_us(10)).err(), Some(fault));
    }

    /// A pin tied to the rail of the other level is a fault as well, and a
    /// chip whose RUN is on GND stays in reset (section 2.12.5).
    #[test]
    fn a_pin_tied_to_the_other_rail_has_its_level() {
        let testen = "the factory test mode, which a high level enables";
        let debug = "the debug port, which a low level reaches";
        for (pin, on_vcc, what) in
            [("TESTEN", true, testen), ("SWCLK", false, debug), ("SWD", false, debug)]
        {
            let mut chip =
                board(|_, rails| vec![(pin, if on_vcc { rails.vcc } else { rails.gnd })]);
            let fault = chip.advance_to(Time::from_us(10)).err();
            assert_eq!(fault, Some(unmodelled(pin, what)), "{pin}");
        }
        let mut chip = board(|_, rails| vec![(RUN, rails.gnd)]);
        chip.advance_to(Time::from_us(10)).unwrap();
        assert!(chip.chip.held_in_reset());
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
            chip.driver_schedule(bench, Drive::High, Time::from_us(1));
            chip.driver_schedule(bench, Drive::Low, start);
            chip.driver_schedule(bench, Drive::High, start + Time::from_ns(20));
            chip.advance_to(Time::from_us(4)).unwrap();
            let fault = unmodelled(pin, "the debug port, which a low level reaches");
            assert_eq!(chip.advance_to(Time::from_us(10)).err(), Some(fault), "{pin}");
        }
    }
}
