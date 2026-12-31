//! VOLTAGE_SELECT, which selects the input thresholds of a bank's pads:
//! RP2040 datasheet sections 2.19.4, 2.19.6.3 and 2.19.6.4.
//!
//! "Pad input threshold are adjusted on a per bank basis, with separate
//! VOLTAGE_SELECT registers for the pads associated with the User IO bank (IO
//! Bank 0) and the QSPI IO bank." The registers of SWCLK's and SWD's pads are
//! in PADS_BANK0, so those two follow the user bank. RUN and TESTEN are in
//! neither bank and keep the default thresholds.
//!
//! The default thresholds "are valid for an IOVDD voltage between 2.5 V and
//! 3.3 V". Below that they are "a safe operating mode", but the datasheet gives
//! no values. Only a pin at a rail reads as that rail then, and any other
//! voltage is a finding: so a board at 1.8 V gets as far as its firmware, which
//! can set the registers.
//!
//! The setting for 1.8 V on a higher IOVDD "may result in damage to the chip",
//! which is a finding.
// TODO: check on hardware which thresholds RUN and TESTEN have at 1.8 V, and
// where the default ones are there.
use microsim_core::chip::layout::Layout;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{InputId, Level, NetId};
use microsim_core::units::Voltage;
use microsim_core::{Finding, FindingKind, PeripheralFault, sim};

use crate::Shared;
use crate::bus::Modelled;

/// VOLTAGE_SELECT in each bank's registers (tables 344 and 349).
pub(crate) const VOLTAGE_SELECT: u32 = 0x000;

/// The register, as the models of the banks have it.
pub(crate) const REGISTER: Modelled =
    Modelled { name: "VOLTAGE_SELECT", offset: VOLTAGE_SELECT, reset: Some(0) };

/// The highest IOVDD that the setting for 1.8 V is for. The datasheet has only
/// "a nominal 1.8 V". Its minimum of 1.62 V (table 655) is 10 % below that,
/// and this is 10 % above it.
const MAXIMUM: Voltage = Voltage::from_mv(1980);

/// What a finding of a higher IOVDD names.
const BY: &str = "IOVDD with VOLTAGE_SELECT set for 1.8 V";

/// Only the RP2040's models use the registers.
const MODELLED: &str = "the RP2040 has its VOLTAGE_SELECTs";

/// A bank of pads with a VOLTAGE_SELECT of its own.
#[derive(Clone, Copy)]
pub(crate) enum Bank {
    Bank0,
    Qspi,
}

/// The settings of both banks, and IOVDD.
#[derive(Clone, Copy)]
pub(crate) struct Settings {
    /// Bit 0 of each VOLTAGE_SELECT, "Set voltage to 1.8V".
    pub bank0: bool,
    pub qspi: bool,
    /// What SWCLK and SWD read their pins as.
    debug: [InputId; 2],
    iovdd: NetId,
    /// High while IOVDD is above [`MAXIMUM`].
    over: InputId,
}

impl Settings {
    /// Both banks at their reset value, 0, in the chip being built, whose
    /// SWCLK and SWD read their pins as `debug`.
    pub(crate) fn new(sim: &mut sim::Builder, debug: [InputId; 2]) -> Settings {
        let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
        let now = sim.now();
        let above = Voltage::from_uv(MAXIMUM.as_uv() + 1);
        let over = sim.nets_mut().crossing_add(rails.vcc, rails.gnd, above, now);
        Settings { bank0: false, qspi: false, debug, iovdd: rails.vcc, over }
    }
}

/// Whether the chip has a model of its VOLTAGE_SELECTs.
pub(crate) fn is_modelled(cx: &BusCx) -> bool {
    cx.shared::<Shared>().voltage_select.is_some()
}

/// Read a bank's VOLTAGE_SELECT.
pub(crate) fn read(bank: Bank, cx: &BusCx) -> u32 {
    let settings = cx.shared::<Shared>().voltage_select.as_ref().expect(MODELLED);
    match bank {
        Bank::Bank0 => settings.bank0.into(),
        Bank::Qspi => settings.qspi.into(),
    }
}

/// Write a bank's VOLTAGE_SELECT, whose pads read by the new thresholds at
/// once.
pub(crate) fn write(bank: Bank, value: u32, cx: &mut BusCx) {
    let settings = cx.shared_mut::<Shared>().voltage_select.as_mut().expect(MODELLED);
    let low = value & 1 != 0;
    match bank {
        Bank::Bank0 => settings.bank0 = low,
        Bank::Qspi => settings.qspi = low,
    }
    settle(cx);
    check(cx);
}

/// Have every pad read by the thresholds that its bank's setting selects, if
/// the chip has a model of it.
pub(crate) fn settle(cx: &mut BusCx) {
    let Shared { bank0, qspi, voltage_select: Some(settings), .. } = cx.shared::<Shared>() else {
        return;
    };
    let bank0 = bank0.iter().map(|pad| pad.reads).chain(settings.debug);
    let bank0 = bank0.map(|input| (input, settings.bank0));
    let qspi = qspi.iter().map(|pad| (pad.reads, settings.qspi));
    let inputs: Vec<_> = bank0.chain(qspi).collect();
    for (input, low) in inputs {
        if cx.nets.input_position(input) != usize::from(low) {
            cx.input_switch(input, low.into());
        }
    }
}

/// Report an IOVDD that is too high for a bank's setting.
fn check(cx: &mut BusCx) {
    let settings = cx.shared::<Shared>().voltage_select.expect(MODELLED);
    if (settings.bank0 || settings.qspi) && cx.nets.reading(settings.over) == Level::High {
        let (net, time) = (Some(settings.iovdd), cx.time());
        cx.report(Finding { kind: FindingKind::SupplyRange, net, time, by: BY, component: () });
    }
}

/// Add what watches IOVDD to the chip being built, and selects the default
/// thresholds as the chip resets.
pub(crate) fn add(sim: &sim::Builder, builder: &mut Layout) {
    let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
    builder.unmapped("VOLTAGE_SELECT", Async::new(Watch(rails.vcc), watch));
}

/// The net of IOVDD.
#[derive(Clone)]
struct Watch(NetId);

impl MemoryMapped for Watch {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the registers are the banks'")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the registers are the banks'")
    }
}

/// It has no registers of its own, so the chip never maps an address to it.
impl Registers for Watch {}

/// Select the default thresholds, as a reset of the chip clears both
/// registers, and report each IOVDD that is too high for what is set later.
async fn watch(cx: Cx<Watch>) {
    let iovdd = cx.regs(|watch| watch.0);
    cx.access(|_, bus| settle(bus));
    loop {
        cx.changed(iovdd).await;
        cx.access(|_, bus| check(bus));
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::{Mcu, Standalone};
    use microsim_core::peripheral::Reset;
    use microsim_core::sim::net::SourceId;
    use microsim_core::sim::{Sim, Time};
    use microsim_core::{ComponentFault, Fault};

    use super::*;
    use crate::pad::tests::{assert_unknown, held};
    use crate::tests::{config, release, rom_with};

    const BANK0: u32 = 0x4001_C000;
    const QSPI: u32 = 0x4002_0000;
    const GPIO_IN: u32 = 0xD000_0004;
    const GPIO_HI_IN: u32 = 0xD000_0008;

    /// [`held`] with both banks of pads out of reset.
    fn board(supply: f64, pin: &str, volts: f64) -> (Standalone, SourceId) {
        let (mut chip, source) = held(supply, pin, volts);
        release(&mut chip, "PADS_BANK0");
        release(&mut chip, "PADS_QSPI");
        (chip, source)
    }

    /// Assert that `result` is the finding of an IOVDD that is too high.
    #[track_caller]
    fn assert_too_high(result: Result<(), Fault>) {
        let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, .. }, .. }) =
            result
        else {
            panic!("no finding: {result:?}")
        };
        assert_eq!((kind, net.as_deref(), by), (FindingKind::SupplyRange, Some("VCC"), BY));
    }

    /// With VOLTAGE_SELECT, the pads of its bank read by the thresholds for 1.8
    /// V, and those of the other bank do not.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 646 at an IOVDD of 1.8 V: VIL
    /// is 0.35 and VIH 0.65 of IOVDD. Section 2.19.4: "Pad input threshold are
    /// adjusted on a per bank basis".
    #[test]
    fn a_bank_reads_by_the_thresholds_for_1v8_once_they_are_selected() {
        for (pin, data, bit, bank, other) in
            [("GPIO0", GPIO_IN, 1, BANK0, QSPI), ("QSPI_SS", GPIO_HI_IN, 2, QSPI, BANK0)]
        {
            for supply in [1.62, 1.8] {
                for (share, level) in [(0.0, 0), (0.35, 0), (0.65, bit), (1.0, bit)] {
                    let (mut chip, _) = board(supply, pin, share * supply);
                    chip.write(bank, Size::Word, 1).unwrap();
                    assert_eq!(chip.read(data, Size::Word), Ok(level), "{pin} at {share}");
                }
                for share in [0.36, 0.64] {
                    let (mut chip, _) = board(supply, pin, share * supply);
                    chip.write(bank, Size::Word, 1).unwrap();
                    assert_unknown(chip.read(data, Size::Word), pin);
                }
            }
            let (mut chip, _) = board(1.8, pin, 1.17);
            chip.write(other, Size::Word, 1).unwrap();
            assert_unknown(chip.read(data, Size::Word), "the other bank's");
        }
    }

    /// SWCLK and SWD follow the user bank, and TESTEN and RUN neither bank.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 344: PADS_BANK0 has the
    /// registers of SWCLK's and SWD's pads. Which thresholds TESTEN and RUN
    /// have it does not say.
    #[test]
    fn the_debug_pins_follow_the_user_bank() {
        let run = |pin, from, to, banks: &[u32]| {
            let (mut chip, source) = board(1.8, pin, from);
            for &bank in banks {
                chip.write(bank, Size::Word, 1).unwrap();
            }
            chip.sim.source_set(source, to);
            let until = chip.now() + Time::from_us(1);
            chip.advance_to(until).map(|_| ())
        };
        for pin in ["SWCLK", "SWD"] {
            assert_eq!(run(pin, 1.8, 1.17, &[BANK0]), Ok(()), "{pin}");
            assert_unknown(run(pin, 1.8, 1.17, &[QSPI]), pin);
        }
        assert_unknown(run("TESTEN", 0.0, 0.63, &[BANK0, QSPI]), "TESTEN");
        assert_unknown(run("RUN", 1.8, 1.17, &[BANK0, QSPI]), "RUN");
    }

    /// Each register holds bit 0, and a reset of its pads or of the chip clears
    /// it and brings the default thresholds back.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f tables 345 and 350: bits 31 to 1 are
    /// reserved, and bit 0 resets to 0.
    #[test]
    fn a_reset_selects_the_default_thresholds_again() {
        for (pin, data, bank, name) in
            [("GPIO0", GPIO_IN, BANK0, "PADS_BANK0"), ("QSPI_SS", GPIO_HI_IN, QSPI, "PADS_QSPI")]
        {
            let selected = || {
                let (mut chip, _) = board(1.8, pin, 0.63);
                assert_eq!(chip.read(bank, Size::Word), Ok(0));
                chip.write(bank, Size::Word, !0).unwrap();
                assert_eq!(chip.read(bank, Size::Word), Ok(1));
                assert_eq!(chip.read(data, Size::Word), Ok(0), "{pin}");
                chip
            };
            let mut chip = selected();
            let bit = crate::resets::RP2040.bit(name).unwrap();
            chip.write(0x4000_C000 + 0x2000, Size::Word, bit).unwrap();
            release(&mut chip, name);
            assert_eq!(chip.read(bank, Size::Word), Ok(0));
            assert_unknown(chip.read(data, Size::Word), pin);

            let mut chip = selected();
            chip.reset(Reset::External).unwrap();
            let until = chip.now() + Time::from_us(1);
            chip.advance_to(until).unwrap();
            assert_unknown(chip.read(data, Size::Word), pin);

            // The reset of one bank leaves the other's setting.
            let mut chip = selected();
            let other = if bank == BANK0 { "PADS_QSPI" } else { "PADS_BANK0" };
            let bit = crate::resets::RP2040.bit(other).unwrap();
            chip.write(0x4000_C000 + 0x2000, Size::Word, bit).unwrap();
            assert_eq!(chip.read(data, Size::Word), Ok(0), "{pin}");
        }
    }

    /// Selecting the thresholds for 1.8 V on a higher IOVDD is a finding, in
    /// either bank. Back at the default, there is none.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 2.19.4: "Using IOVDD
    /// voltages greater than 1.8 V, with the input thresholds set for 1.8 V may
    /// result in damage to the chip." The limit of 1.98 V is the model's.
    #[test]
    fn the_thresholds_for_1v8_on_a_higher_iovdd_are_a_finding() {
        for bank in [BANK0, QSPI] {
            let select = |supply| {
                let (mut chip, _) = board(supply, "GPIO0", 0.0);
                chip.write(bank, Size::Word, 0).unwrap();
                chip.write(bank, Size::Word, 1)
            };
            assert_eq!(select(1.8), Ok(()));
            assert_eq!(select(1.98), Ok(()));
            for supply in [1.99, 2.5, 3.3] {
                assert_too_high(select(supply));
            }
        }
    }

    /// So is an IOVDD that rises after the thresholds were selected.
    #[test]
    fn an_iovdd_that_rises_above_1v8_is_a_finding_while_its_thresholds_are_selected() {
        for select in [true, false] {
            let mut sim = Sim::new();
            let rails = sim.rails_add("VCC", "GND");
            let iovdd = sim.source_add(rails.vcc, rails.gnd, 1.8);
            let usb = sim.net_add("USB_VDD");
            sim.source_add(usb, rails.gnd, 3.3);
            // nop, and a branch back to it.
            let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
            let chip = Mcu::builder("U1", config(&rom)).supply("48", usb).rails(rails);
            let id = chip.build(&mut sim).unwrap();
            let mut chip = Standalone { sim, id, rails };
            release(&mut chip, "PADS_QSPI");
            chip.write(QSPI, Size::Word, select.into()).unwrap();
            chip.sim.source_set(iovdd, 3.3);
            let until = chip.now() + Time::from_us(1);
            let result = chip.advance_to(until).map(|_| ());
            match select {
                true => assert_too_high(result),
                false => assert_eq!(result, Ok(())),
            }
        }
    }
}
