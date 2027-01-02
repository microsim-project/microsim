//! The RUN pin, the chip's external reset: RP2040 datasheet section 2.12.5, and
//! RP2350 datasheet section 7.3.3. Sections are the RP2040's.
//!
//! "Taking RUN low will hold the chip in reset", and "the chip will come out
//! of reset as soon as RUN is taken high, if all other reset sources have
//! been released". The pin has a pull-up (table 640), so a chip whose RUN is
//! open runs.
//!
//! "RUN can be used to extend the initial power-on reset": a RUN that is low
//! since power-on does that, and the chip's last reset is then the power-on
//! reset.
//!
//! The model lets the chip go at the first edge of its clock after RUN rises,
//! and a cycle after the reset began at the earliest. The power-on state
//! machine, which takes its time on the chip, takes none here (section 2.13).
//! The datasheet gives no shortest pulse on RUN, so any low level resets the
//! chip.
//!
//! A reset starts the model again, as it does every `async` peripheral. So
//! the model keeps nothing of its own: it works out from the time of power-on
//! and the pin's history what is left to do. This also catches a pulse that
//! came and went between two of its polls.
//!
//! The power-on reset block holds the chip in reset too while DVDD is too low,
//! and the RP2350's brown-out detector: see [`crate::brown_out`].
// TODO: measure how long the chip takes from RUN's rise to its first
// instruction. The datasheet does not say.

use microsim_core::chip::layout::Layout;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, InputId, Level, NetId};
use microsim_core::sim::{self, Clock, Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::brown_out::Hold;
use crate::pad::{Characteristics, RUN, input_add};

/// What a finding of the RUN pin names as having noticed it.
const BY: &str = "the RUN pin";

/// The reset logic, with the net of the RUN pin and what the pin reads it
/// as.
#[derive(Clone)]
struct Logic {
    run: NetId,
    reads: InputId,
    /// What holds the chip in reset while DVDD is too low.
    holds: Vec<Hold>,
}

/// Add the reset logic to the chip being built, with its RUN pin on `run`,
/// which it reads and pulls up by the pins' `characteristics` from the moment
/// the chip is built. `holds` hold it in reset while DVDD is too low.
pub(crate) fn add(
    sim: &mut sim::Builder,
    builder: &mut Layout,
    run: NetId,
    characteristics: &Characteristics,
    holds: Vec<Hold>,
) {
    let driver = sim.driver_add(run, characteristics.pad_drivers.of(RUN));
    let now = sim.now();
    sim.nets_mut().drive(driver, Drive::PullUp, now);
    let reads = input_add(sim, run, &characteristics.thresholds);
    builder.unmapped("RUN", Async::new(Logic { run, reads, holds }, behaviour));
}

impl MemoryMapped for Logic {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the reset logic has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the reset logic has no registers")
    }
}

/// The reset logic has no registers, so the chip never maps an address to
/// it.
impl Registers for Logic {}

/// What is to be done.
#[derive(Debug, PartialEq, Eq)]
enum State {
    /// RUN is low: hold the chip in reset after `cause`.
    Low(Reset),
    /// RUN has risen: hold the chip in reset until cycle `release`, after
    /// `cause`.
    Starting { cause: Reset, release: u64 },
    /// RUN does not hold the chip in reset.
    Running,
    /// RUN has a level that nobody knows, since this time.
    Unclear(Level, Time),
}

/// What is to be done at cycle `now` of `clock`, with `stretches` what RUN has
/// read as, newest first.
fn state(
    mut stretches: impl Iterator<Item = (Time, Level)>,
    clock: &Clock,
    powered: Time,
    now: u64,
) -> State {
    let cause = |fell: Time| if fell <= powered { Reset::PowerOn } else { Reset::External };
    let (at, level) = stretches.next().expect("an input is always in a stretch");
    match level {
        Level::Low => State::Low(cause(at)),
        Level::High => {
            let Some((fell, Level::Low)) = stretches.next().filter(|_| at > powered) else {
                return State::Running;
            };
            let release = clock.edge_at_or_after(at).max(clock.edge_at_or_after(fell) + 1);
            match release > now {
                true => State::Starting { cause: cause(fell), release },
                false => State::Running,
            }
        }
        Level::Floating | Level::Unknown | Level::Conflict => State::Unclear(level, at),
    }
}

/// Hold the chip in reset until `block` lets it go.
async fn supply_wait(cx: &Cx<Logic>, block: Hold) {
    loop {
        let changed = cx.changed(block.dvdd);
        let (now, ends) = cx.access(|_, bus| {
            let ends = block.ends(bus);
            (bus.cycle, ends.map(|at| bus.clock.edge_at_or_after(at)))
        });
        if ends.is_some_and(|ends| ends <= now) {
            return;
        }
        // Resets the chip, and this with it, unless it is held already.
        cx.access(|_, bus| bus.hold_in_reset(block.cause));
        let ends = ends.map(|ends| cx.until(ends));
        first([changed].into_iter().chain(ends)).await;
    }
}

async fn behaviour(cx: Cx<Logic>) {
    let Logic { run, reads, holds } = cx.regs(|logic| logic.clone());
    let last = cx.last_reset().map(|(cause, _)| cause);
    if let Some(block) = holds.into_iter().find(|hold| hold.is_of(last)) {
        supply_wait(&cx, block).await;
    }
    let powered = cx.powered_at();
    // The power manager of the RP2350 holds the chip, and lets it go.
    let is_off = matches!(cx.last_reset(), Some((Reset::Standby | Reset::Shutdown, _)));
    loop {
        let changed = cx.changed(run);
        let now = cx.now();
        match cx.nets(|nets, clock| {
            state(nets.reading_stretches(reads, clock.time_of_edge(now)), clock, powered, now)
        }) {
            State::Low(cause) => {
                cx.access(|_, bus| bus.hold_in_reset(cause));
                changed.await;
            }
            State::Starting { cause, release } => {
                // Resets the chip if a pulse came and went unseen.
                cx.access(|_, bus| bus.hold_in_reset(cause));
                if first([cx.until(release), changed]).await.0 == 0 {
                    cx.access(|_, bus| bus.reset_release());
                }
            }
            State::Running => {
                if !is_off {
                    cx.access(|_, bus| bus.reset_release());
                }
                changed.await;
            }
            State::Unclear(level, at) => {
                if let Some(finding) = Finding::unclear_input(level, run, at, BY) {
                    cx.report(finding);
                }
                changed.await;
            }
        }
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::{Mcu, Standalone};
    use microsim_core::sim::net::{DriverId, Electrical};
    use microsim_core::sim::{Sim, Stop};
    use microsim_core::{ComponentFault, Fault, FindingKind};

    use super::*;
    use crate::tests::{config, release, rom_with};

    const CHIP_RESET: u32 = 0x4006_4008;
    const SCRATCH0: u32 = 0x4005_800C;

    /// Drives GPIO25 high and spins. Checked with arm-none-eabi-as.
    const GPIO25_ON: [u16; 22] = [
        0x4805, // ldr r0, =0x4000F000: RESETS, clearing
        0x4906, // ldr r1, =0x120: IO_BANK0 and PADS_BANK0
        0x6001, // str r1, [r0]
        0x4806, // ldr r0, =0x400140CC: GPIO25_CTRL
        0x2105, // movs r1, #5: the SIO
        0x6001, // str r1, [r0]
        0x4805, // ldr r0, =0xD0000000: the SIO
        0x4906, // ldr r1, =0x02000000: GPIO25
        0x6241, // str r1, [r0, #0x24]: GPIO_OE_SET
        0x6141, // str r1, [r0, #0x14]: GPIO_OUT_SET
        0xE7FE, // b to itself
        0x0000, // padding to the literal pool
        0xF000, 0x4000, 0x0120, 0x0000, 0x40CC, 0x4001, 0x0000, 0xD000, 0x0000, 0x0200,
    ];

    /// An RP2040 that drives GPIO25 high, with the net of its RUN pin and a
    /// test bench's driver there that drives `run` from power-on.
    fn board(run: Drive) -> (Standalone, NetId, DriverId) {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let net = sim.net_add("RUN");
        let bench =
            sim.component_build("bench", None).on(rails).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(bench, run);
        let program: Vec<u8> = GPIO25_ON.iter().flat_map(|word| word.to_le_bytes()).collect();
        let id = Mcu::builder("U1", config(&rom_with(&program)))
            .pad("RUN", net)
            .rails(rails)
            .build(&mut sim)
            .unwrap();
        (Standalone { sim, id, rails }, net, bench)
    }

    fn gpio25(chip: &Standalone) -> Level {
        chip.sim.nets().level(chip.pad("GPIO25").unwrap())
    }

    /// A chip whose RUN is open runs, as the pin has a pull-up. Table 640.
    #[test]
    fn a_chip_with_run_open_runs() {
        let (mut chip, run, _) = board(Drive::HighZ);
        assert_eq!(chip.run_until(Time::from_us(100)), Ok(Stop::Halted));
        assert_eq!(chip.sim.nets().level(run), Level::High);
        assert_eq!(gpio25(&chip), Level::High);
    }

    /// The chip starts again when its supply returns, with HAD_POR set. DVDD,
    /// which the chip's own regulator makes, goes and comes with the others,
    /// and is no finding.
    ///
    /// Section 2.12.7: HAD_POR, bit 8 of CHIP_RESET, indicates a power-on
    /// reset.
    #[test]
    fn a_chip_whose_supply_returns_starts_as_at_power_on() {
        const SRAM: u32 = 0x2000_0100;
        let (mut chip, run, _) = board(Drive::HighZ);
        chip.sim.allow(FindingKind::Unpowered);
        chip.advance_to(Time::from_us(100)).unwrap();
        chip.write(SRAM, Size::Word, 5).unwrap();
        assert_eq!(gpio25(&chip), Level::High);
        chip.volts_set(0.0);
        chip.advance_to(Time::from_us(200)).unwrap();
        assert_eq!([chip.sim.nets().level(run), gpio25(&chip)], [Level::Floating; 2]);
        assert!(!chip.sim.findings().is_empty());
        for finding in chip.sim.findings() {
            assert_eq!(finding.kind, FindingKind::Unpowered);
            assert_eq!(chip.sim.nets().name(finding.net.unwrap()), "VCC", "{finding:?}");
        }
        let before = chip.sim.findings().len();
        chip.volts_set(3.3);
        chip.advance_to(Time::from_us(201)).unwrap();
        assert_eq!(gpio25(&chip), Level::Low, "it has a pull-down in reset");
        let drove = chip
            .sim
            .nets()
            .changes_in(chip.pad("GPIO25").unwrap(), Time::from_us(200)..Time::from_us(201));
        assert!(drove.into_iter().all(|change| change.to != Level::High));
        chip.advance_to(Time::from_us(300)).unwrap();
        assert_eq!([chip.sim.nets().level(run), gpio25(&chip)], [Level::High; 2]);
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 8));
        assert_ne!(chip.mem.peek(SRAM, Size::Word), Some(5));
        assert_eq!(chip.sim.findings().len(), before);
    }

    /// RUN low resets the chip and holds it there, with its pins as in
    /// reset, and the chip starts again from its boot ROM when RUN rises.
    ///
    /// Section 2.12.5: "Taking RUN low will hold the chip in reset", and "The
    /// chip will come out of reset as soon as RUN is taken high". Table 636:
    /// GPIO25 is pulled down in reset. Section 2.12.7: HAD_RUN, bit 16 of
    /// CHIP_RESET, "indicates the chip was last reset by the RUN pin".
    #[test]
    fn a_low_run_holds_the_chip_in_reset_until_it_rises() {
        let (mut chip, _, bench) = board(Drive::High);
        chip.driver_schedule(bench, Drive::Low, Time::from_us(100));
        chip.driver_schedule(bench, Drive::High, Time::from_us(300));

        chip.advance_to(Time::from_us(99)).unwrap();
        assert_eq!(gpio25(&chip), Level::High);
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 8));
        chip.advance_to(Time::from_us(101)).unwrap();
        assert!(chip.chip.held_in_reset());
        assert_eq!(gpio25(&chip), Level::Low);
        chip.advance_to(Time::from_us(299)).unwrap();
        assert!(chip.chip.held_in_reset());
        assert_eq!(gpio25(&chip), Level::Low);
        chip.advance_to(Time::from_us(400)).unwrap();
        assert!(!chip.chip.held_in_reset());
        assert_eq!(gpio25(&chip), Level::High);
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 16));
    }

    /// RUN low since power-on extends the power-on reset, which then is the
    /// chip's last reset.
    ///
    /// Section 2.12.5: "RUN can be used to extend the initial power-on reset".
    /// Section 2.12.7: HAD_POR, bit 8 of CHIP_RESET, indicates "a power-on"
    /// reset.
    #[test]
    fn a_run_low_from_power_on_extends_the_power_on_reset() {
        let (mut chip, _, bench) = board(Drive::Low);
        chip.driver_schedule(bench, Drive::High, Time::from_us(200));
        chip.advance_to(Time::from_us(199)).unwrap();
        assert!(chip.chip.held_in_reset());
        assert_eq!(gpio25(&chip), Level::Low);
        chip.advance_to(Time::from_us(300)).unwrap();
        assert_eq!(gpio25(&chip), Level::High);
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 8));
    }

    /// A low pulse on RUN that is shorter than a cycle of the chip resets it
    /// too, as RUN is the "Global asynchronous reset pin" (section 1.4.2).
    #[test]
    fn a_pulse_on_run_shorter_than_a_cycle_resets_the_chip() {
        let (mut chip, _, bench) = board(Drive::High);
        // A cycle of the ring oscillator is 154 ns.
        let fell = Time::from_us(100) + Time::from_ns(10);
        chip.driver_schedule(bench, Drive::Low, fell);
        chip.driver_schedule(bench, Drive::High, fell + Time::from_ns(20));
        chip.advance_to(Time::from_us(200)).unwrap();
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 16));
        assert_eq!(gpio25(&chip), Level::High);
    }

    /// RUN rising exactly at an edge of the chip's clock lets the chip go.
    #[test]
    fn a_run_that_rises_at_a_clock_edge_lets_the_chip_go() {
        let (mut chip, _, bench) = board(Drive::Low);
        let edge = chip.time_of_cycle(1000);
        chip.driver_schedule(bench, Drive::High, edge);
        chip.advance_to(edge + Time::from_us(100)).unwrap();
        assert!(!chip.chip.held_in_reset());
        assert_eq!(gpio25(&chip), Level::High);
    }

    /// A reset by RUN stops `clk_peri`, which had been running from a source
    /// other than the system clock, and a UART without it is a finding.
    ///
    /// Table 227: CLK_PERI_CTRL's ENABLE is 0 after reset.
    #[test]
    fn a_reset_by_run_stops_clk_peri() {
        const CLK_PERI_CTRL: u32 = 0x4000_8048;
        const UARTCR: u32 = 0x4003_4030;
        let (mut chip, _, bench) = board(Drive::High);
        chip.sim.allow(FindingKind::ClockStopped);
        // AUXSRC 3, the ring oscillator.
        chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11 | 3 << 5).unwrap();
        chip.driver_schedule(bench, Drive::Low, Time::from_us(100));
        chip.driver_schedule(bench, Drive::High, Time::from_us(101));
        chip.advance_to(Time::from_us(200)).unwrap();
        assert_eq!(chip.read(CLK_PERI_CTRL, Size::Word), Ok(0));
        release(&mut chip, "UART0");
        // UARTIBRD, UARTLCR_H and then UARTCR.
        chip.write(0x4003_4024, Size::Word, 4).unwrap();
        chip.write(0x4003_402C, Size::Word, 0x70).unwrap();
        chip.write(UARTCR, Size::Word, 0x301).unwrap();
        assert_eq!(chip.sim.findings().last().unwrap().kind, FindingKind::ClockStopped);
    }

    /// A reset by RUN clears the watchdog's scratch registers.
    ///
    /// Section 4.7.4: "A rst_n_run event triggered by toggling the RUN pin ...
    /// will reset the scratch registers".
    #[test]
    fn a_reset_by_run_clears_the_watchdogs_scratch_registers() {
        let (mut chip, _, bench) = board(Drive::High);
        chip.write(SCRATCH0, Size::Word, 0xB007_C0D3).unwrap();
        chip.driver_schedule(bench, Drive::Low, Time::from_us(100));
        chip.driver_schedule(bench, Drive::High, Time::from_us(101));
        chip.advance_to(Time::from_us(99)).unwrap();
        assert_eq!(chip.read(SCRATCH0, Size::Word), Ok(0xB007_C0D3));
        chip.advance_to(Time::from_us(200)).unwrap();
        assert_eq!(chip.read(SCRATCH0, Size::Word), Ok(0));
    }

    /// A RUN between levels is a finding: the chip may be in reset or not.
    #[test]
    fn a_run_whose_level_nobody_knows_is_a_finding() {
        let (mut chip, _, bench) = board(Drive::High);
        chip.driver_schedule(bench, Drive::Unknown, Time::from_us(100));
        let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, .. }, .. }) =
            chip.advance_to(Time::from_us(200))
        else {
            panic!("the run goes on")
        };
        assert_eq!((kind, net.as_deref(), by), (FindingKind::UnknownInput, Some("RUN"), BY));
    }
}
