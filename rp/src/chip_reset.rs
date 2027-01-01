//! The voltage regulator and the chip-level reset subsystem, which share a
//! block of registers: RP2040 datasheet sections 2.10 and 2.12.
//!
//! CHIP_RESET says what reset the chip last: the supply, as the chip
//! starts from power-on, or the RUN pin.
//!
//! After a reset the regulator holds VREG_VOUT at 1.10 V, which on most
//! boards supplies the core through DVDD. Firmware can let go of the output,
//! or shut the regulator down, where the board has another supply for DVDD.
//! Where it has not, that is a fault, and so is another voltage anywhere. The
//! regulator starts at once.
//!
//! BOD is the brown-out detector's: see [`crate::brown_out`]. This block polls
//! it, and resets the chip for it.

use std::collections::BTreeMap;
use std::task::Waker;

use microsim_core::chip::SupplyPin;
use microsim_core::peripheral::{BusCx, Reset, WaitFor, WaitRequest};
use microsim_core::sim;
use microsim_core::sim::net::{Drive, DriverId, NetId};

use crate::Shared;
use crate::brown_out::{self, Detector};
use crate::bus::{Block, Modelled, Refused};
use crate::regulator::{output_add, supply_net};

const VREG: u32 = 0x000;
const BOD: u32 = 0x004;
const CHIP_RESET: u32 = 0x008;

/// ROK: "regulation status", "1=in regulation" (table 190).
const ROK: u32 = 1 << 12;

/// VSEL, HIZ and EN, the writable bits of VREG (table 190).
const VSEL: u32 = 0xF << 4;
const HIZ: u32 = 1 << 1;
const EN: u32 = 1 << 0;
const VREG_WRITABLE: u32 = VSEL | HIZ | EN;

/// VREG after reset: a VSEL of 1011, "1.10V (default)", and EN (table
/// 190).
const VREG_RESET: u32 = 0xB1;

/// HAD_POR: "Last reset was from the power-on reset or brown-out detection
/// blocks" (table 192).
const HAD_POR: u32 = 1 << 8;

/// HAD_RUN: "Last reset was from the RUN pin" (table 192).
const HAD_RUN: u32 = 1 << 16;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "VREG", offset: VREG, reset: Some(VREG_RESET) },
    Modelled { name: "BOD", offset: BOD, reset: Some(brown_out::RESET) },
    Modelled { name: "CHIP_RESET", offset: CHIP_RESET, reset: Some(HAD_POR) },
];

/// The regulator's output on the board.
#[derive(Clone, Copy)]
pub(crate) struct Output {
    /// The driver of VREG_VOUT, if the pin is on a net.
    driver: Option<DriverId>,
    /// Whether the board supplies DVDD from VREG_VOUT.
    supplies_core: bool,
}

impl Output {
    /// The output of a chip with the supply pins `supplies`, of which `wired`
    /// are on nets of the board. It holds its voltage from the moment the
    /// chip is built.
    pub(crate) fn new(
        sim: &mut sim::Builder,
        supplies: &[SupplyPin],
        wired: &BTreeMap<String, NetId>,
    ) -> Self {
        let Some(vout) = supply_net(supplies, wired, "VREG_VOUT") else {
            return Output { driver: None, supplies_core: false };
        };
        let driver = output_add(sim, vout);
        Output {
            driver: Some(driver),
            supplies_core: supply_net(supplies, wired, "DVDD") == Some(vout),
        }
    }
}

pub(crate) struct ChipReset {
    /// What reset the chip last.
    last: Reset,
    /// The writable bits of VREG.
    vreg: u32,
    output: Output,
    detector: Detector,
    waker: Option<Waker>,
    /// What it waits for, by [`LOOK_WAIT`] and the like.
    waits: [Option<WaitFor>; 3],
}

/// The numbers of the block's waits.
const LOOK_WAIT: u64 = 0;
const CLOCK_WAIT: u64 = 1;
const DVDD_WAIT: u64 = 2;

impl ChipReset {
    /// As after power-on.
    pub(crate) fn new(output: Output, detector: Detector) -> Self {
        let (last, vreg) = (Reset::PowerOn, VREG_RESET);
        ChipReset { last, vreg, output, detector, waker: None, waits: [None; 3] }
    }

    /// Set the regulator to its mode by table 188, with `vreg` as the writable
    /// bits of VREG.
    fn set(&mut self, vreg: u32, cx: &mut BusCx) {
        self.vreg = vreg;
        let drive = match (vreg & EN != 0, vreg & HIZ != 0) {
            (true, false) => Drive::High,
            (true, true) => Drive::HighZ,
            // Shutdown: VREG_VOUT "is pulled to 0V" (section 2.10.2.3).
            (false, _) => Drive::Low,
        };
        if let Some(driver) = self.output.driver {
            cx.drive(driver, drive);
        }
    }

    /// Whether the regulator is in its normal mode, and so in regulation.
    fn regulates(&self) -> bool {
        self.vreg & (EN | HIZ) == EN
    }
}

impl Block for ChipReset {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            // "At power on, ROK remains low until the regulator has
            // started up" (section 2.10.4), which is before the core
            // runs. In the other modes the output is not regulated.
            VREG => Ok(self.vreg | if self.regulates() { ROK } else { 0 }),
            BOD => Ok(self.detector.read()),
            CHIP_RESET => match self.last {
                Reset::PowerOn => Ok(HAD_POR),
                Reset::External => Ok(HAD_RUN),
                Reset::Software => Err(Refused::Unmodelled("CHIP_RESET after a software reset")),
                Reset::WindowWatchdog => {
                    Err(Refused::Unmodelled("CHIP_RESET after a window watchdog reset"))
                }
                Reset::OptionBytes => {
                    Err(Refused::Unmodelled("CHIP_RESET after a reset to load option bytes"))
                }
                Reset::Standby | Reset::Shutdown => {
                    Err(Refused::Unmodelled("CHIP_RESET after a Standby or Shutdown mode"))
                }
                _ => Err(Refused::Unmodelled("CHIP_RESET after a reset the RP2040 cannot have")),
            },
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            VREG => {
                let vreg = value & VREG_WRITABLE;
                if vreg == self.vreg {
                    return Ok(());
                }
                // How long the output takes to a higher voltage, with ROK
                // low, the datasheet does not say.
                if vreg & VSEL != self.vreg & VSEL {
                    return Err(Refused::Unmodelled("another output voltage of the regulator"));
                }
                if self.output.supplies_core {
                    return Err(Refused::Unmodelled("turning off the regulator that DVDD is on"));
                }
                if !self.regulates() && vreg & (EN | HIZ) == EN {
                    return Err(Refused::Unmodelled("the start of the regulator once turned off"));
                }
                self.set(vreg, cx);
                Ok(())
            }
            BOD => {
                self.detector.write(value, cx.time());
                Ok(())
            }
            // The one bit a write can change is PSM_RESTART_FLAG, which a
            // 1 clears. Only the debugger sets it, so it is clear already.
            CHIP_RESET => Ok(()),
            _ => Err(Refused::NoModel),
        }
    }

    /// RESETS has no reset for the block.
    fn reset(&mut self) {}

    /// The regulator "will be in normal mode at initial power-on or following
    /// a reset event" (table 188).
    fn chip_reset(&mut self, cause: Reset, cx: &mut BusCx) {
        // CHIP_RESET "is not affected by reset coming from the power-on state
        // machine" (section 2.13.2), which is how the watchdog resets the chip.
        if cause != Reset::Watchdog {
            self.last = cause;
        }
        self.set(VREG_RESET, cx);
        self.detector.reset(cause, cx.time());
        // The chip has forgotten the waits.
        self.waits = [None; 3];
    }

    /// Have the detector look at DVDD, and again when it changes.
    fn poll(&mut self, cx: &mut BusCx) {
        let seen = self.detector.look(cx);
        if cx.shared::<Shared>().brown_out != seen.watch {
            cx.shared_mut::<Shared>().brown_out = seen.watch;
        }
        if seen.resets {
            cx.hold_in_reset_again(Reset::PowerOn);
        }
        let Some(waker) = &self.waker else { return };
        let edge = seen.look_at.map(|at| WaitFor::Cycle(cx.clock.edge_at_or_after(at)));
        let on = [(LOOK_WAIT, edge), (CLOCK_WAIT, edge.map(|_| WaitFor::Clock))];
        let dvdd = (DVDD_WAIT, Some(WaitFor::Net(self.detector.power_on.dvdd)));
        for ((number, on), before) in on.into_iter().chain([dvdd]).zip(&mut self.waits) {
            if let Some(before) = before.take() {
                cx.wait(WaitRequest::Cancel(number, before));
            }
            if let Some(on) = on {
                cx.wait(WaitRequest::Wait(number, on, waker.clone()));
            }
            *before = on;
        }
    }

    /// The detector goes by DVDD, BOD and the time.
    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::{Mcu, Standalone};
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::sim::net::{Level, NetId};
    use microsim_core::sim::{Sim, Time};
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use crate::tests::{config, in_u1, rom_with};

    const VREG: u32 = 0x4006_4000;
    const CHIP_RESET: u32 = 0x4006_4008;

    /// The voltage regulator is enabled and in regulation at 1.10 V.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 190: EN, bit 0 of VREG at
    /// offset 0x000, resets to 1, HIZ, bit 1, to 0 and VSEL, bits 7 to 4, to
    /// 1011, which is 1.10 V. ROK is bit 12. Section 2.10.4: "At power on, ROK
    /// remains low until the regulator has started up and the output
    /// voltage reaches the ROK assertion threshold". The regulator supplies the
    /// core that reads the register.
    #[test]
    fn the_regulator_is_enabled_and_in_regulation_at_1_10_volts() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(VREG, Size::Word), Ok(0x10B1));
    }

    /// Writing the regulator's setting after reset back to VREG changes
    /// nothing.
    ///
    /// Table 190: ROK is read-only.
    #[test]
    fn writing_the_regulators_setting_after_reset_changes_nothing() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.write(VREG, Size::Word, 0x10B1), Ok(()));
        assert_eq!(chip.read(VREG, Size::Word), Ok(0x10B1));
    }

    fn unmodelled(what: &'static str) -> Fault {
        let fault = PeripheralFault::Unmodelled { what };
        in_u1(ComponentFault::Peripheral { peripheral: "VREG_AND_CHIP_RESET".into(), fault })
    }

    /// A chip on 3.3 V that loops for ever, with VREG_VOUT, pin 45, on a net,
    /// and that net. DVDD, pins 23 and 50, is on the net too if
    /// `supplies_core`, or else on an external supply of 1.1 V. Table 642 has
    /// the pins.
    fn board(supplies_core: bool) -> (Standalone, NetId) {
        let mut sim = Sim::new();
        let rails = sim.supply_add("3V3", "GND", 3.3);
        let vout = sim.net_add("VOUT");
        let dvdd = if supplies_core {
            vout
        } else {
            let external = sim.net_add("1V1");
            sim.source_add(external, rails.gnd, 1.1);
            external
        };
        // nop, and a branch back to it.
        let chip = Mcu::builder("U1", config(&rom_with(&[0xC0, 0x46, 0xFD, 0xE7])));
        let chip = chip.supply("45", vout).supply("23", dvdd).supply("50", dvdd);
        let id = chip.rails(rails).build(&mut sim).unwrap();
        (Standalone { sim, id, rails }, vout)
    }

    /// The voltage of `net` above the ground of `chip`, to the millivolt.
    fn millivolts(chip: &Standalone, net: NetId) -> Option<f64> {
        chip.sim.voltage(net, chip.rails.gnd).map(|volts| (volts * 1000.0).round())
    }

    /// The regulator supplies the core of a chip on a single supply, with
    /// nothing else on VREG_VOUT and DVDD.
    ///
    /// Section 2.9.7.1: "the 1.1 V digital core supply (DVDD) will be regulated
    /// from the 3.3 V supply by the on-chip voltage regulator".
    #[test]
    fn the_regulator_supplies_the_core_with_1_1_volts() {
        let (mut chip, vout) = board(true);
        chip.advance_to(Time::from_us(10)).unwrap();
        assert_eq!(millivolts(&chip, vout), Some(1100.0));
    }

    /// Figure 16, a chip powered from a single 3.3 V supply, has DVDD on
    /// VREG_VOUT. Table 642: DVDD is on pins 23 and 50, VREG_VOUT on 45.
    #[test]
    fn a_chip_on_rails_alone_has_its_core_on_its_regulator() {
        let mut chip = crate::tests::chip();
        let [dvdd, other, vout] = ["23", "50", "45"].map(|pin| chip.supply(pin).unwrap());
        assert_eq!((dvdd, other), (vout, vout));
        chip.advance_to(Time::from_us(10)).unwrap();
        assert_eq!(millivolts(&chip, dvdd), Some(1100.0));
    }

    /// Section 2.10.2.2: in the high impedance mode VREG_VOUT "is set to a high
    /// impedance state", and section 2.10.4: "ROK will also go low".
    #[test]
    fn in_the_high_impedance_mode_the_regulator_lets_go_of_its_output() {
        let (mut chip, vout) = board(false);
        assert_eq!(millivolts(&chip, vout), Some(1100.0));
        assert_eq!(chip.write(VREG, Size::Word, 0xB3), Ok(()));
        assert_eq!(chip.sim.nets().level(vout), Level::Floating);
        assert_eq!(chip.read(VREG, Size::Word), Ok(0xB3));
    }

    /// Section 2.10.2.3: in the shutdown mode VREG_VOUT "is pulled to 0V".
    /// Table 188: HIZ does not matter then. Section 2.10.4: ROK is low below
    /// 87% of the voltage.
    #[test]
    fn in_the_shutdown_mode_the_regulators_output_is_at_ground() {
        for value in [0xB0, 0xB2] {
            let (mut chip, vout) = board(false);
            assert_eq!(chip.write(VREG, Size::Word, value), Ok(()));
            assert_eq!(millivolts(&chip, vout), Some(0.0));
            assert_eq!(chip.read(VREG, Size::Word), Ok(value));
        }
    }

    /// Table 188: "the voltage regulator will be in normal mode at initial
    /// power-on or following a reset event".
    #[test]
    fn after_a_reset_the_regulator_is_in_normal_mode() {
        let (mut chip, vout) = board(false);
        chip.write(VREG, Size::Word, 0xB0).unwrap();
        assert_eq!(chip.reset(Reset::External), Ok(()));
        assert_eq!(millivolts(&chip, vout), Some(1100.0));
        assert_eq!(chip.read(VREG, Size::Word), Ok(0x10B1));
    }

    /// A chip without its core supply resets or stops, by section 2.10.2.3,
    /// which has no model.
    #[test]
    fn turning_off_the_regulator_that_supplies_the_core_is_not_modelled() {
        for value in [0xB3, 0xB0] {
            let (mut chip, _) = board(true);
            let fault = unmodelled("turning off the regulator that DVDD is on");
            assert_eq!(chip.write(VREG, Size::Word, value), Err(fault));
        }
    }

    /// Section 2.10.4: "adjusting the output voltage to a higher voltage will
    /// cause ROK to go low until the assertion threshold for the higher voltage
    /// is reached", without saying how long that takes. Table 190: 1100 is
    /// 1.15 V.
    #[test]
    fn another_voltage_of_the_regulator_is_not_modelled() {
        let fault = unmodelled("another output voltage of the regulator");
        assert_eq!(crate::tests::chip().write(VREG, Size::Word, 0xC1), Err(fault));
    }

    /// Table 193 gives the time to power up with VREG_VIN, but not that to
    /// start again by EN or HIZ.
    #[test]
    fn turning_the_regulator_on_again_is_not_modelled() {
        for off in [0xB3, 0xB0] {
            let (mut chip, _) = board(false);
            assert_eq!(chip.write(VREG, Size::Word, off), Ok(()));
            let fault = unmodelled("the start of the regulator once turned off");
            assert_eq!(chip.write(VREG, Size::Word, 0xB1), Err(fault));
        }
    }

    /// After power-on, CHIP_RESET says that the last reset was a power-on
    /// reset.
    ///
    /// Section 2.12.7: "A one in the HAD_POR field indicates a power supply
    /// related reset", and "There should never be more than one field set to
    /// one". Table 192: HAD_POR is bit 8, and PSM_RESTART_FLAG, bit 24, "is set
    /// by psm_restart from the debugger".
    #[test]
    fn the_last_reset_was_a_power_on_reset() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 8));
    }

    /// After a reset by the RUN pin, CHIP_RESET says that the last reset was
    /// from the RUN pin.
    ///
    /// Section 2.12.7: "a one in the HAD_RUN field indicates the chip was last
    /// reset by the RUN pin". Table 192: HAD_RUN is bit 16.
    #[test]
    fn after_a_reset_by_the_run_pin_the_last_reset_was_from_the_run_pin() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.reset(Reset::External), Ok(()));
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 16));
        assert_eq!(chip.reset(Reset::PowerOn), Ok(()));
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 8));
    }

    /// A write to CHIP_RESET changes nothing while PSM_RESTART_FLAG is clear.
    ///
    /// Table 192: PSM_RESTART_FLAG is write-to-clear, and the other fields are
    /// read-only.
    #[test]
    fn a_write_changes_nothing_while_the_restart_flag_is_clear() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.write(CHIP_RESET, Size::Word, 0xFFFF_FFFF), Ok(()));
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 8));
    }
}
