//! Tests cite Puya's P25Q16H datasheet, version 2.1, by section.

use std::collections::BTreeSet;

use microsim_core::param::{Param, Parameters};
use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Sim, Stop, Task, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_proto::spi;
use microsim_proto::spi::testing::{Controller, HALF};

use super::super::serial_nor::testing::Wide;
use super::described::{PARAMETERS, pinout};
use super::{Flash, P25Q16H, Pins, SIZE, Timing, add};
use crate::description::testing::Bench;

mod reads;
mod registers;
mod writes;

/// WIP and WEL of the status register, and QE and CMP of its second byte:
/// section 10.5.
const WIP: u8 = 1 << 0;
const WEL: u8 = 1 << 1;
const QE: u8 = 1 << 1;
const CMP: u8 = 1 << 6;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// The byte at each address of the image the benches use.
fn image_byte(address: usize) -> u8 {
    (address * 7 + 3) as u8
}

/// The bytes of the image from `address` on, as a controller reads them.
fn image(address: usize, count: usize) -> Vec<Option<u8>> {
    (address..address + count).map(|address| Some(image_byte(address))).collect()
}

/// What the memory holds with the image of 1024 bytes and `change` to it.
fn changed(change: impl FnOnce(&mut [u8])) -> Vec<u8> {
    let mut memory: Vec<u8> = (0..1024).map(image_byte).collect();
    memory.resize(SIZE, 0xFF);
    change(&mut memory);
    memory
}

/// A P25Q16H with an image of 1024 bytes, and a controller that does `act`.
fn begun<T, F>(act: impl FnOnce(Wide) -> F) -> (Sim, Flash, Task<T>)
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let [cs, sclk, si, so, wp, hold] =
        ["CS", "SCLK", "SI", "SO", "WP", "HOLD"].map(|name| sim.net_add(name));
    let image: Vec<u8> = (0..1024).map(image_byte).collect();
    let u1 = sim.component_add("U1", Some("P25Q16H"));
    sim.rails_set(u1, rails);
    let pins = Pins { cs, sclk, si, so, wp, hold };
    let flash = add(&mut sim.build(u1), pins, Timing::MAX, &image);
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let bus = spi::Pins { cs, clk: sclk, di: si, r#do: so };
    let act = act(Wide::on(&mut sim, bench, bus, [wp, hold]));
    let task = sim.build(bench).spawn(move |_| act);
    (sim, flash, task)
}

/// The result of `act`, and what the memory holds then.
fn acted<T, F>(act: impl FnOnce(Wide) -> F) -> (T, Vec<u8>)
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let (mut sim, flash, task) = begun(act);
    assert_eq!(sim.run_until(Time::from_ms(1_000)), Ok(Stop::Deadline));
    (sim.result_take(&task).expect("the bench is done"), flash.memory(&mut sim))
}

/// What the run stops with, as `act` uses the bus.
fn faulted<F>(act: impl FnOnce(Wide) -> F) -> ComponentFault
where
    F: Future<Output = ()> + Send + 'static,
{
    let (mut sim, ..) = begun(act);
    match sim.run_until(Time::from_ms(1_000)) {
        Err(Fault::Component { component, fault }) if component.reference == "U1" => fault,
        other => panic!("not a fault of U1: {other:?}"),
    }
}

/// One instruction after the other.
type Instructions = &'static [&'static [u8]];

/// The fault that `instructions` stop the run with.
fn faulted_by(instructions: Instructions) -> ComponentFault {
    faulted(move |wide| async move {
        for instruction in instructions {
            wide.tell(instruction).await;
        }
    })
}

impl Wide {
    /// Set QE, which is 0 from the factory.
    async fn quad_enable(self) {
        self.written(&[0x01, 0, QE]).await;
    }

    /// The end of an instruction whose data was on more lines, with SO free
    /// again.
    async fn freed(self) {
        self.controller.cx.drive(self.io[1], Drive::HighZ);
        self.released().await;
    }
}

/// CS# is on pin 1, SO on 2, WP# on 3, SI on 5, SCLK on 6 and HOLD# on 7, with
/// GND on 4 and VCC on 8: section 3.
#[test]
fn the_pinout_follows_the_datasheet() {
    use crate::testing::{package_nets, pin_number, pinout_check};

    let wiring = package_nets(&P25Q16H);
    let wiring = P25Q16H.wiring(wiring);
    let Pins { cs, sclk, si, so, wp, hold } = pinout(&|pin| wiring.pads[pin]);
    let pins = [cs, so, wp, si, sclk, hold];
    assert_eq!(pins.map(pin_number), [1, 2, 3, 5, 6, 7]);
    pinout_check(&P25Q16H, pins);
}

/// Table 5-3: tCLQV is at most 7 ns with 30 pF and tSHQZ at most 6 ns. READ
/// takes 55 MHz, and its clock is taken as high and low for 45% of that.
#[test]
fn a_part_has_the_timing_of_the_datasheet() {
    let mut sim = Sim::new();
    let u1 = sim.component_add("U1", None);
    let parameters = Parameters::new(PARAMETERS).params(Param::Maximum);
    let timing = Timing::MAX.with(&parameters, &sim.build(u1));
    assert_eq!(timing, Timing::MAX);
    assert_eq!((timing.clock_to_output, timing.disable), (ns(7), ns(6)));
    let shortest = Time::from_ps(450_000_u64.div_ceil(55));
    assert_eq!(timing.requirements.read_clock_pulse, shortest);
}

/// What the run reports as `act` uses the bus of a part at 3.3 V.
fn found<F>(half: Time, act: impl FnOnce(Controller) -> F) -> BTreeSet<&'static str>
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut bench = Bench::at(&P25Q16H, 3.3, None);
    bench.sim.allow(FindingKind::PulseDuration);
    bench.sim.allow(FindingKind::SetupTime);
    let [cs, clk, di, r#do] = ["CS", "SCLK", "SI", "SO"].map(|name| bench.pin(name));
    bench.set(&["WP", "HOLD"], true);
    let pins = spi::Pins { cs, clk, di, r#do };
    let controller = Controller::on(&mut bench.sim.build(bench.component), pins);
    let act = act(Controller { half, ..controller });
    bench.sim.build(bench.component).spawn(move |_| act);
    bench.run(Time::from_us(100));
    bench.findings().into_iter().map(|(_, by)| by).collect()
}

/// Table 5-3: tCH and tCL are at least 4.5 ns, and fR is 55 MHz for READ alone.
#[test]
fn a_clock_too_fast_is_a_finding() {
    let clocked = |ps, bytes: &'static [u8]| {
        found(Time::from_ps(ps), move |controller| async move {
            controller.ask(bytes, 1).await;
        })
    };
    assert_eq!(clocked(4_500, &[0x0B, 0, 0, 0, 0]), BTreeSet::new());
    assert_eq!(clocked(4_499, &[0x0B, 0, 0, 0, 0]), BTreeSet::from(["SCLK high", "SCLK low"]));
    assert_eq!(clocked(8_182, &[0x03, 0, 0, 0]), BTreeSet::new());
    let read = BTreeSet::from(["SCLK high, READ", "SCLK low, READ"]);
    assert_eq!(clocked(8_181, &[0x03, 0, 0, 0]), read);
}

/// Table 5-3: tDVCH is at least 2 ns.
#[test]
fn si_that_changes_too_late_is_a_finding() {
    let set_up = |before| {
        found(HALF, move |controller| async move {
            let Controller { cx, di, clk, .. } = controller;
            controller.select().await;
            cx.drive(di, Drive::Low);
            cx.delay(HALF).await;
            cx.drive(di, Drive::High);
            cx.delay(before).await;
            cx.drive(clk, Drive::High);
            cx.delay(HALF).await;
        })
    };
    assert_eq!(set_up(ns(2)), BTreeSet::new());
    assert_eq!(set_up(ns(1)), BTreeSet::from(["SI before SCLK↑"]));
}

/// Table 5-3: tSHSL is 20 ns after a read and 30 ns after a write, tDP 3 µs,
/// tRES1 and tRES2 8 µs and tReady 30 µs.
#[test]
fn cs_that_falls_too_soon_is_a_finding() {
    let deselected = |before: Instructions, bytes: &'static [u8], high: Time| {
        found(HALF, move |controller| async move {
            for bytes in before {
                controller.ask(bytes, 0).await;
                controller.cx.delay(Time::from_us(10)).await;
            }
            controller.select().await;
            controller.send(bytes).await;
            controller.cx.drive(controller.cs, Drive::High);
            controller.cx.delay(high).await;
            controller.cx.drive(controller.cs, Drive::Low);
            controller.cx.delay(HALF).await;
        })
    };
    let cases: [(Instructions, &[u8], u64, &str); 7] = [
        (&[], &[0x05], 20, "CS# high"),
        (&[&[0x06]], &[0x02, 0, 0, 0, 0], 30, "CS# high after a write"),
        (&[&[0x50]], &[0x01, 0], 30, "CS# high after a write"),
        (&[], &[0xB9], 3_000, "CS# high after Deep Power-down"),
        (&[&[0xB9]], &[0xAB], 8_000, "CS# high after the release from deep power-down"),
        (&[&[0xB9]], &[0xAB, 0, 0, 0, 0], 8_000, "CS# high after the release from deep power-down"),
        (&[&[0x66]], &[0x99], 30_000, "CS# high after a reset"),
    ];
    for (before, bytes, least, by) in cases {
        assert_eq!(deselected(before, bytes, ns(least)), BTreeSet::new(), "{bytes:x?}");
        assert_eq!(deselected(before, bytes, ns(least - 1)), BTreeSet::from([by]), "{bytes:x?}");
    }
}

/// Section 10.5: "When the QE bit is set to 0 (Default) the WP# pin and HOLD#
/// pin are enable." What a low HOLD# does has no model.
#[test]
fn a_low_hold_is_not_modelled_until_quad_enable_is_set() {
    let run = |is_quad: bool| {
        let (mut sim, _, task) = begun(move |wide| async move {
            if is_quad {
                wide.quad_enable().await;
            }
            wide.controller.cx.drive(wide.io[3], Drive::Low);
            wide.byte(&[0x9F]).await
        });
        sim.run_until(Time::from_ms(20)).map(|_| sim.result_take(&task))
    };
    assert_eq!(run(true), Ok(Some(Some(0x85))));
    let what = "the P25Q16H's HOLD#";
    assert!(matches!(
        run(false),
        Err(Fault::Component { fault: ComponentFault::Unmodelled { what: found }, .. })
            if found == what
    ));
}

/// Section 8: "When incorrect command is inputted to this LSI, this LSI becomes
/// standby mode and keeps the standby mode until next CS# falling edge. In
/// standby mode, SO pin of this LSI should be High-Z."
#[test]
fn a_code_that_is_not_an_instruction_is_ignored() {
    let codes = [
        0x0B, 0x03, 0x3B, 0xBB, 0x6B, 0xEB, 0x81, 0x20, 0x52, 0xD8, 0x60, 0xC7, 0x02, 0xA2, 0x32,
        0x75, 0xB0, 0x7A, 0x30, 0x06, 0x04, 0x50, 0x44, 0x42, 0x48, 0x05, 0x35, 0x15, 0x25, 0x01,
        0x31, 0x66, 0x99, 0x9F, 0x90, 0x92, 0x94, 0xB9, 0xAB, 0x77, 0x5A, 0xFF, 0x4B, 0x00,
    ];
    let ((), memory) = acted(move |wide| async move {
        for code in (0..=0xFF).filter(|code| !codes.contains(code)) {
            wide.controller.select().await;
            wide.controller.send(&[code]).await;
            assert_eq!(wide.controller.clock(true).await, Level::Floating, "{code:#04x}");
            wide.controller.deselect().await;
            assert_eq!(wide.byte(&[0x9F]).await, Some(0x85), "{code:#04x}");
        }
    });
    assert!(memory == changed(|_| {}));
}

/// Section 10.7 has the status on SO without a clock, which has no model.
#[test]
fn the_active_status_interrupt_has_no_model() {
    let what = "the P25Q16H's Active Status Interrupt (25h)";
    assert_eq!(faulted_by(&[&[0x25]]), ComponentFault::Unmodelled { what });
}
