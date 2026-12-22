//! Tests cite Atmel's AT28C16 datasheet, 0540B, by page, as it has no section
//! numbers.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails, SourceId};
use microsim_core::sim::{Sim, Stop, TaskCx, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};
use microsim_logic::testing::contenders;
use std::future::Future;

use super::{BYTES, Eeprom, Pins, Timing, add};
use crate::description::Description;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// When the bench starts to write: once writes are allowed after power-up. Page
/// 3: "once VCC has reached 3.8V the device will automatically time out 5 ms
/// (typical) before allowing a byte write".
const START: Time = Time::from_ms(5);

/// The drivers a bench holds on a chip's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    address: [DriverId; 11],
    data: [DriverId; 8],
    ce: DriverId,
    oe: DriverId,
    we: DriverId,
}

/// What the chip holds on the bench: each byte its address's low byte, plus 1.
fn contents() -> Vec<u8> {
    (0..BYTES).map(|address| (address as u8).wrapping_add(1)).collect()
}

/// An AT28C16 with `timing`, holding [`contents`], its inputs driven from a
/// bench: A0 to A10 low, I/O0 to I/O7 not driven, and CE, OE and WE high.
fn bench(sim: &mut Sim, timing: Timing, rails: Rails) -> (Controls, Pins, Eeprom) {
    let pins = Pins {
        address: std::array::from_fn(|bit| sim.add_net(format!("A{bit}"))),
        data: std::array::from_fn(|bit| sim.add_net(format!("I/O{bit}"))),
        ce: sim.add_net("CE"),
        oe: sim.add_net("OE"),
        we: sim.add_net("WE"),
    };
    let u1 = sim.add_component("U1", Some("AT28C16"));
    sim.set_rails(u1, rails);
    sim.build(u1).power_from(rails.vcc, rails.gnd);
    let eeprom = add(&mut sim.build(u1), pins, timing, contents());
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let mut driver = |net, drive| {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        driver
    };
    let controls = Controls {
        bench,
        address: pins.address.map(|net| driver(net, Drive::Low)),
        data: pins.data.map(|net| driver(net, Drive::HighZ)),
        ce: driver(pins.ce, Drive::High),
        oe: driver(pins.oe, Drive::High),
        we: driver(pins.we, Drive::High),
    };
    (controls, pins, eeprom)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Drive A0 to A10 to `address`.
fn set_address(cx: TaskCx, controls: Controls, address: usize) {
    for (bit, driver) in controls.address.into_iter().enumerate() {
        cx.drive(driver, level(address >> bit & 1 != 0));
    }
}

/// Drive I/O0 to I/O7 to `byte`, or stop driving them.
fn set_data(cx: TaskCx, controls: Controls, byte: Option<u8>) {
    for (bit, driver) in controls.data.into_iter().enumerate() {
        cx.drive(driver, byte.map_or(Drive::HighZ, |byte| level(byte >> bit & 1 != 0)));
    }
}

/// A byte write controlled by WE, with CE low and OE high, well within every
/// limit on page 6: the address and data 100 ns before WE falls, a 200 ns
/// pulse, and the data released 100 ns after WE rises. WE falls 100 ns after
/// the call.
async fn write(cx: TaskCx, controls: Controls, address: usize, byte: u8) {
    set_address(cx, controls, address);
    set_data(cx, controls, Some(byte));
    cx.drive(controls.ce, Drive::Low);
    cx.delay(ns(100)).await;
    cx.drive(controls.we, Drive::Low);
    cx.delay(ns(200)).await;
    cx.drive(controls.we, Drive::High);
    cx.delay(ns(100)).await;
    set_data(cx, controls, None);
    cx.drive(controls.ce, Drive::High);
}

/// What I/O0 to I/O7 show at `at`, or `None` while any is not a plain 0 or 1.
fn byte(sim: &Sim, pins: Pins, at: Time) -> Option<u8> {
    pins.data.iter().enumerate().try_fold(0, |byte, (bit, &net)| {
        Some(byte | u8::from(sim.nets().level_at(net, at).bit()?) << bit)
    })
}

/// What I/O0 to I/O7 show at `at`, each.
fn levels(sim: &Sim, pins: Pins, at: Time) -> [Level; 8] {
    pins.data.map(|net| sim.nets().level_at(net, at))
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("AT28C16".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

/// A [`Busy`](FindingKind::Busy) finding, which names no net.
fn busy(time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind: FindingKind::Busy, net: None, time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

// ---- reads: pages 3 to 5 ----

/// With CE and OE low and WE high, the outputs show the byte at the address,
/// tACC after the address changed. Until then they are at levels nobody knows,
/// from the moment it changed.
///
/// Page 3: "When CE and OE are low and WE is high, the data stored at the
/// memory location determined by the address pins is asserted on the outputs."
/// Page 5: tACC, address to output delay, 150 ns at most. tOH, output hold from
/// the address, 0 ns at least.
#[test]
fn a_read_shows_the_byte_tacc_after_the_address() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins, _) = bench(&mut sim, Timing::AT28C16_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.drive(controls.ce, Drive::Low);
        cx.drive(controls.oe, Drive::Low);
        cx.delay(ns(1000)).await;
        set_address(cx, controls, 0x5a3);
    });
    assert_eq!(sim.run_until(Time::from_us(2)), OK);
    assert_eq!(byte(&sim, pins, ns(999)), Some(1));
    assert_eq!(levels(&sim, pins, ns(1000)), [Level::Unknown; 8]);
    assert_eq!(levels(&sim, pins, ns(1149)), [Level::Unknown; 8]);
    assert_eq!(byte(&sim, pins, ns(1150)), Some(0xa4));
}

/// The outputs show the byte only once tCE has passed since CE fell and tOE
/// since OE fell, as well as tACC since the address changed.
///
/// Page 5: tACC 150 ns, tCE 150 ns and tOE 70 ns at most. The read waveforms
/// measure each from its own input.
#[test]
fn a_read_waits_for_the_slowest_of_tacc_tce_and_toe() {
    // When CE and OE fall, after the address changes at 1000 ns, and when the
    // byte shows.
    let cases = [(1000, 1000, 1150), (1050, 1000, 1200), (1000, 1100, 1170), (1100, 1200, 1270)];
    for (ce, oe, shows) in cases {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins, _) = bench(&mut sim, Timing::AT28C16_15, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            let mut events =
                [(ns(1000), None), (ns(ce), Some(controls.ce)), (ns(oe), Some(controls.oe))];
            events.sort_by_key(|&(at, _)| at);
            for (at, driver) in events {
                cx.delay(at - cx.now()).await;
                match driver {
                    Some(driver) => cx.drive(driver, Drive::Low),
                    None => set_address(cx, controls, 7),
                }
            }
        });
        assert_eq!(sim.run_until(Time::from_us(2)), OK);
        assert_eq!(levels(&sim, pins, ns(shows - 1)), [Level::Unknown; 8], "{ce} {oe}");
        assert_eq!(byte(&sim, pins, ns(shows)), Some(8), "{ce} {oe}");
    }
}

/// While CE or OE is high, the outputs float. When either rises, they are at
/// levels nobody knows until tDF has passed.
///
/// Page 3: "The outputs are put in a high impedance state whenever CE or OE is
/// high." Page 5: tDF, CE or OE high to output float, 0 to 50 ns. tOH, output
/// hold from OE or CE, 0 ns.
#[test]
fn the_outputs_float_tdf_after_ce_or_oe_rises() {
    for rises in ["CE", "OE"] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins, _) = bench(&mut sim, Timing::AT28C16_15, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            cx.drive(controls.ce, Drive::Low);
            cx.drive(controls.oe, Drive::Low);
            cx.delay(ns(1000)).await;
            cx.drive(if rises == "CE" { controls.ce } else { controls.oe }, Drive::High);
        });
        assert_eq!(sim.run_until(Time::from_us(2)), OK);
        assert_eq!(levels(&sim, pins, ns(0)), [Level::Unknown; 8], "{rises}");
        assert_eq!(byte(&sim, pins, ns(999)), Some(1), "{rises}");
        assert_eq!(levels(&sim, pins, ns(1000)), [Level::Unknown; 8], "{rises}");
        assert_eq!(levels(&sim, pins, ns(1049)), [Level::Unknown; 8], "{rises}");
        assert_eq!(levels(&sim, pins, ns(1050)), [Level::Floating; 8], "{rises}");
    }
}

/// With CE, OE and WE high from power-up, the outputs float from the start.
///
/// Page 4, operating modes: standby, CE at VIH, I/O at high Z.
#[test]
fn a_deselected_chip_floats_its_outputs() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (_, pins, _) = bench(&mut sim, Timing::AT28C16_15, rails);
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    for at in [ns(0), Time::from_us(1)] {
        assert_eq!(levels(&sim, pins, at), [Level::Floating; 8]);
    }
}

/// With CE and OE tied low and WE tied high, the chip is a plain ROM: the
/// outputs follow the address after tACC.
///
/// Page 3: "The AT28C16 is accessed like a Static RAM." Page 5: tACC 150 ns.
#[test]
fn a_chip_always_selected_reads_like_a_rom() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins, _) = bench(&mut sim, Timing::AT28C16_15, rails);
    sim.drive(controls.ce, Drive::Low);
    sim.drive(controls.oe, Drive::Low);
    sim.build(controls.bench).spawn(move |cx| async move {
        for address in 0..4 {
            set_address(cx, controls, address);
            cx.delay(ns(200)).await;
        }
    });
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    for address in 0..4u64 {
        assert_eq!(levels(&sim, pins, ns(200 * address + 149)), [Level::Unknown; 8]);
        assert_eq!(byte(&sim, pins, ns(200 * address + 150)), Some(address as u8 + 1));
    }
}

/// While an address input floats or is at a level nobody knows, so is the byte
/// the outputs show.
///
/// The datasheet gives an input a level only below 0.8 V or above 2 V (page 4).
#[test]
fn an_unclear_address_reads_as_levels_nobody_knows() {
    for drive in [Drive::HighZ, Drive::Unknown] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins, _) = bench(&mut sim, Timing::AT28C16_15, rails);
        sim.drive(controls.ce, Drive::Low);
        sim.drive(controls.oe, Drive::Low);
        sim.drive(controls.address[4], drive);
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        assert_eq!(levels(&sim, pins, Time::from_us(1)), [Level::Unknown; 8]);
    }
}

/// With CE, OE and WE all low, or with CE, OE or WE at a level nobody knows,
/// the outputs are driven to levels nobody knows.
///
/// Page 4, operating modes: a read needs WE at VIH. With OE at VIL, writes are
/// inhibited, and the table does not say what the I/O pins do.
#[test]
fn the_outputs_are_unclear_where_the_datasheet_does_not_say() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins, _) = bench(&mut sim, Timing::AT28C16_15, rails);
    sim.drive(controls.ce, Drive::Low);
    sim.drive(controls.oe, Drive::Low);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(ns(1000)).await;
        cx.drive(controls.we, Drive::Low);
        cx.delay(ns(1000)).await;
        cx.drive(controls.we, Drive::High);
        cx.delay(ns(1000)).await;
        cx.drive(controls.oe, Drive::Unknown);
    });
    assert_eq!(sim.run_until(Time::from_us(4)), OK);
    assert_eq!(byte(&sim, pins, ns(999)), Some(1));
    assert_eq!(levels(&sim, pins, ns(1000)), [Level::Unknown; 8]);
    assert_eq!(byte(&sim, pins, ns(2999)), Some(1));
    assert_eq!(levels(&sim, pins, ns(3000)), [Level::Unknown; 8]);
}

/// Another driver on an output while the chip reads is a contention, as the
/// outputs drive both levels.
///
/// Page 4: VOL 0.4 V at most and VOH 2.4 V at least, driven.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip = |sim: &mut Builder, inputs: [NetId; 14], data: [NetId; 8]| {
        let [address @ .., ce, oe, we] = inputs;
        add(sim, Pins { address, data, ce, oe, we }, Timing::AT28C16_15, contents());
    };
    let mut drives = [Drive::Low; 14];
    drives[13] = Drive::High;
    let contenders = contenders(chip, drives);
    let expected = (0..8).map(|bit| format!("I/O{bit}")).collect::<Vec<_>>();
    assert_eq!(contenders.to_vec(), expected);
}

// ---- writes: pages 3, 6 and 7 ----

/// A byte write controlled by WE stores the byte tWC after WE falls, at most: 1
/// ms for the AT28C16 and 200 µs for the AT28C16E.
///
/// Page 3: "A low pulse on the WE or CE input with OE high and CE or WE low
/// (respectively) initiates a byte write. The address location is latched on
/// the last falling edge of WE (or CE); the new data is latched on the first
/// rising edge." Page 6: tWC 1.0 ms at most for the AT28C16, 200 µs for the
/// AT28C16E, from the falling edge of WE.
#[test]
fn a_byte_write_stores_the_byte_after_twc() {
    for (timing, cycle) in
        [(Timing::AT28C16_15, Time::from_ms(1)), (Timing::AT28C16E_15, Time::from_us(200))]
    {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, _, eeprom) = bench(&mut sim, timing, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            cx.delay(START).await;
            write(cx, controls, 0x234, 0x99).await;
        });
        // WE falls at START + 100 ns.
        let falls = START + ns(100);
        assert_eq!(sim.run_until(falls + cycle - Time::from_ps(1)), OK);
        assert_eq!(eeprom.memory(&mut sim)[0x234], 0x35);
        assert_eq!(sim.run_until(falls + cycle), OK);
        let mut expected = contents();
        expected[0x234] = 0x99;
        assert_eq!(eeprom.memory(&mut sim), expected);
    }
}

/// A byte write controlled by CE, with WE low first, stores the byte too.
///
/// Page 3, as above. Page 6, the waveforms of a write controlled by CE.
#[test]
fn a_write_controlled_by_ce_stores_the_byte() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, eeprom) = bench(&mut sim, Timing::AT28C16_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        set_address(cx, controls, 0x7ff);
        set_data(cx, controls, Some(0x42));
        cx.drive(controls.we, Drive::Low);
        cx.delay(ns(100)).await;
        cx.drive(controls.ce, Drive::Low);
        cx.delay(ns(200)).await;
        cx.drive(controls.ce, Drive::High);
        cx.delay(ns(100)).await;
        cx.drive(controls.we, Drive::High);
        set_data(cx, controls, None);
    });
    assert_eq!(sim.run_until(START + Time::from_ms(2)), OK);
    assert_eq!(eeprom.memory(&mut sim)[0x7ff], 0x42);
}

/// A read while the chip writes is a DATA polling: I/O7 shows the complement of
/// the bit written to it, and the other outputs are not known. Once the write
/// is done, the outputs show the byte.
///
/// Page 3: "During a write cycle, an attempted read of the data being written
/// results in the complement of that data for I/O7 (the other outputs are
/// indeterminate). When the write cycle is finished, true data appears on all
/// outputs." Page 7, DATA polling waveforms.
#[test]
fn a_read_during_a_write_is_a_data_polling() {
    for byte_written in [0x99u8, 0x12] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins, _) = bench(&mut sim, Timing::AT28C16_15, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            cx.delay(START).await;
            write(cx, controls, 0x100, byte_written).await;
            cx.drive(controls.ce, Drive::Low);
            cx.drive(controls.oe, Drive::Low);
        });
        let done = START + ns(100) + Time::from_ms(1);
        assert_eq!(sim.run_until(done + Time::from_us(1)), OK);
        let polled = levels(&sim, pins, START + Time::from_us(1));
        let complement = if byte_written & 0x80 == 0 { Level::High } else { Level::Low };
        assert_eq!(polled[..7], [Level::Unknown; 7]);
        assert_eq!(polled[7], complement);
        assert_eq!(levels(&sim, pins, done - Time::from_ps(1))[7], complement);
        assert_eq!(byte(&sim, pins, done), Some(byte_written));
    }
}

/// A write started before the last has been written is a finding.
///
/// Page 3: "Once the end of a write cycle has been detected, a new access for a
/// read or a write can begin." Page 6: tWC 1.0 ms at most.
#[test]
fn a_write_during_a_write_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C16_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        write(cx, controls, 1, 2).await;
        cx.delay(Time::from_us(500)).await;
        write(cx, controls, 3, 4).await;
    });
    // The second write's pulse starts 400 ns after the first's ends, at START +
    // 300 ns.
    let at = START + ns(500) + Time::from_us(500);
    let result = sim.run_until(START + Time::from_ms(3));
    assert_eq!(result, busy(at, "write cycle"));
}

/// A write in the first 5 ms after power-up is a finding: the chip may ignore
/// it.
///
/// Page 3: "once VCC has reached 3.8V the device will automatically time out 5
/// ms (typical) before allowing a byte write". The datasheet gives no maximum.
#[test]
fn a_write_soon_after_power_up_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C16_15, rails);
    sim.build(controls.bench).spawn(move |cx| write(cx, controls, 1, 2));
    let result = sim.run_until(Time::from_ms(10));
    assert_eq!(result, busy(ns(100), "power-on delay"));
}

/// Data that floats when a write latches it is a finding.
///
/// Page 4 gives an input a level only below 0.8 V or above 2 V.
#[test]
fn floating_data_at_a_write_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C16_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        set_data(cx, controls, Some(2));
        cx.drive(controls.data[3], Drive::HighZ);
        cx.drive(controls.ce, Drive::Low);
        cx.delay(ns(100)).await;
        cx.drive(controls.we, Drive::Low);
        cx.delay(ns(200)).await;
        cx.drive(controls.we, Drive::High);
    });
    // WE rises, latching the data, at START + 300 ns.
    let result = sim.run_until(START + Time::from_ms(2));
    let at = START + ns(300);
    assert_eq!(result, found(FindingKind::FloatingInput, "I/O3", at, "I/O3"));
}

/// A WE that floats while CE is low and OE high is a finding, as nobody knows
/// whether it writes.
///
/// Page 4, operating modes: a write is CE at VIL, OE at VIH and WE at VIL.
#[test]
fn a_floating_we_that_could_write_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C16_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(ns(100)).await;
        cx.drive(controls.we, Drive::HighZ);
        cx.delay(ns(100)).await;
        cx.drive(controls.ce, Drive::Low);
    });
    let result = sim.run_until(Time::from_us(1));
    assert_eq!(result, found(FindingKind::FloatingInput, "WE", ns(200), "WE"));
}

// ---- write timing requirements: page 6 ----

/// The inputs a write's timing tests drive.
#[derive(Clone, Copy)]
enum Pin {
    A(usize),
    Data(usize),
    Ce,
    Oe,
    We,
}

/// When the write pulse of the timing tests starts, with WE falling, and ends,
/// with WE rising.
const FALL: Time = Time::from_ns(5_000_300);
const RISE: Time = Time::from_ns(5_000_500);

/// A write controlled by WE, from FALL to RISE, with OE high, CE low from 5 ns
/// before FALL, A0 to A10 low and I/O0 to I/O7 low and driven from 5 ms, and
/// the inputs driven at the times given as well. While CE is high, OE may be
/// low without the outputs driving the data.
fn write_with(events: Vec<(Time, Pin, Drive)>) -> Result<Stop, Fault> {
    run_bench(move |cx, controls| async move {
        let mut events = events;
        events.extend([
            (FALL - ns(5), Pin::Ce, Drive::Low),
            (START, Pin::Data(0), Drive::Low),
            (FALL, Pin::We, Drive::Low),
            (RISE, Pin::We, Drive::High),
        ]);
        for bit in 1..8 {
            events.push((START, Pin::Data(bit), Drive::Low));
        }
        events.sort_by_key(|&(at, _, _)| at);
        for (at, pin, drive) in events {
            cx.delay(at - cx.now()).await;
            let driver = match pin {
                Pin::A(bit) => controls.address[bit],
                Pin::Data(bit) => controls.data[bit],
                Pin::Ce => controls.ce,
                Pin::Oe => controls.oe,
                Pin::We => controls.we,
            };
            cx.drive(driver, drive);
        }
    })
}

/// Run a script against a bench until 7 ms.
fn run_bench<F>(script: impl FnOnce(TaskCx, Controls) -> F + Send + 'static) -> Result<Stop, Fault>
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C16_15, rails);
    sim.build(controls.bench).spawn(move |cx| script(cx, controls));
    sim.run_until(Time::from_ms(7))
}

/// The address must be steady 10 ns before the write pulse starts and 50 ns
/// after.
///
/// Page 6: tAS 10 ns, tAH 50 ns, both at least, measured from the falling edge
/// of WE.
#[test]
fn the_address_must_be_steady_around_the_start_of_a_write() {
    let (setup, hold) = (FindingKind::SetupTime, FindingKind::HoldTime);
    let change = |at| write_with(vec![(at, Pin::A(5), Drive::High)]);
    assert_eq!(change(FALL - ns(10)), OK);
    let by = "tAS, address before the write pulse starts";
    assert_eq!(change(FALL - ns(9)), found(setup, "A5", FALL, by));
    let by = "tAH, address after the write pulse starts";
    assert_eq!(change(FALL + ns(49)), found(hold, "A5", FALL + ns(49), by));
    assert_eq!(change(FALL + ns(50)), OK);
}

/// OE must be high 10 ns before the write pulse starts, and 10 ns after it
/// ends.
///
/// Page 6: tOES 10 ns and tOEH 10 ns, at least.
#[test]
fn oe_must_be_high_around_a_write() {
    let (setup, hold) = (FindingKind::SetupTime, FindingKind::HoldTime);
    let rises = |at| write_with(vec![(START, Pin::Oe, Drive::Low), (at, Pin::Oe, Drive::High)]);
    assert_eq!(rises(FALL - ns(10)), OK);
    let by = "tOES, OE high before the write pulse starts";
    assert_eq!(rises(FALL - ns(9)), found(setup, "OE", FALL, by));
    // CE rises first, so that the outputs stay off.
    let falls =
        |at| write_with(vec![(RISE + ns(5), Pin::Ce, Drive::High), (at, Pin::Oe, Drive::Low)]);
    let by = "tOEH, OE high after the write pulse ends";
    assert_eq!(falls(RISE + ns(9)), found(hold, "OE", RISE + ns(9), by));
    assert_eq!(falls(RISE + ns(10)), OK);
}

/// The data must be steady 50 ns before the write pulse ends and 10 ns after.
///
/// Page 6: tDS 50 ns, tDH 10 ns, both at least, measured from the rising edge
/// of WE.
#[test]
fn the_data_must_be_steady_around_the_end_of_a_write() {
    let (setup, hold) = (FindingKind::SetupTime, FindingKind::HoldTime);
    let change = |at| write_with(vec![(at, Pin::Data(6), Drive::High)]);
    assert_eq!(change(RISE - ns(50)), OK);
    let by = "tDS, data before the write pulse ends";
    assert_eq!(change(RISE - ns(49)), found(setup, "I/O6", RISE, by));
    let by = "tDH, data after the write pulse ends";
    assert_eq!(change(RISE + ns(9)), found(hold, "I/O6", RISE + ns(9), by));
    assert_eq!(change(RISE + ns(10)), OK);
}

/// A write pulse must last from 100 ns to 1000 ns.
///
/// Page 6: tWP, write pulse width (WE or CE), 100 ns at least and 1000 ns at
/// most.
#[test]
fn a_write_pulse_must_last_100_to_1000_ns() {
    let kind = FindingKind::PulseDuration;
    let by = "tWP, write pulse";
    // CE rises to end the pulse at `at`, before WE does.
    let ends = |at| write_with(vec![(at, Pin::Ce, Drive::High)]);
    assert_eq!(ends(FALL + ns(100)), OK);
    assert_eq!(ends(FALL + ns(99)), found(kind, "CE", FALL + ns(99), by));
    let long = run_bench(|cx, controls| async move {
        cx.delay(START).await;
        set_data(cx, controls, Some(0));
        cx.drive(controls.ce, Drive::Low);
        cx.delay(ns(100)).await;
        cx.drive(controls.we, Drive::Low);
        cx.delay(ns(1001)).await;
        cx.drive(controls.we, Drive::High);
    });
    assert_eq!(long, found(kind, "WE", START + ns(1101), by));
}

/// A write within every limit is no finding.
///
/// Page 6, AC write characteristics.
#[test]
fn a_write_within_every_limit_is_no_finding() {
    assert_eq!(write_with(vec![]), OK);
}

/// The contents given must be the chip's 2048 bytes.
///
/// Page 1: "The AT28C16 is a 16K memory organized as 2,048 words by 8 bits."
#[test]
#[should_panic(expected = "an AT28C16 holds 2048 bytes")]
fn the_contents_must_be_2048_bytes() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let pins = Pins {
        address: std::array::from_fn(|bit| sim.add_net(format!("A{bit}"))),
        data: std::array::from_fn(|bit| sim.add_net(format!("I/O{bit}"))),
        ce: sim.add_net("CE"),
        oe: sim.add_net("OE"),
        we: sim.add_net("WE"),
    };
    let u1 = sim.add_component("U1", Some("AT28C16"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, Timing::AT28C16_15, vec![0; 1024]);
}

/// The AT28C16's PDIP and SOIC packages put A7 to A0 on pins 1 to 8, I/O0 to
/// I/O2 on 9 to 11, I/O3 to I/O7 on 13 to 17, CE on 18, A10 on 19, OE on 20, WE
/// on 21, and A9 and A8 on 22 and 23, with GND on 12 and VCC on 24.
///
/// 0540B page 1, the PDIP and SOIC pin configuration.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{AT28C16_15, pinout};

    let package = AT28C16_15.package();
    let wiring = AT28C16_15.wiring(package_nets(package.pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.address.map(pin_number), [8, 7, 6, 5, 4, 3, 2, 1, 23, 22, 19]);
    assert_eq!(pins.data.map(pin_number), [9, 10, 11, 13, 14, 15, 16, 17]);
    assert_eq!([pins.ce, pins.oe, pins.we].map(pin_number), [18, 20, 21]);
    check_pinout(
        package,
        pins.address.into_iter().chain(pins.data).chain([pins.ce, pins.oe, pins.we]),
    );
}

/// Pages 5 and 6: the longest times, which are those of the timings, and the
/// shortest tOE and tDF. tWC is typically half of its maximum, 500 µs and 100
/// µs.
#[test]
fn each_time_has_a_parameter() {
    use microsim_core::param::{Param, Parameters};

    use super::{AT28C16_15, AT28C16E_15};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |part: &Description, param| {
        Timing::of(&Parameters::new(part.columns[0].parameters).params(param), &sim)
    };
    assert_eq!(of(&AT28C16_15, Param::Maximum), Timing::AT28C16_15);
    assert_eq!(of(&AT28C16E_15, Param::Maximum), Timing::AT28C16E_15);
    let shortest = of(&AT28C16_15, Param::Minimum);
    assert_eq!((shortest.oe_to_output, shortest.output_float), (ns(10), ns(0)));
    let cycles = [&AT28C16_15, &AT28C16E_15].map(|part| of(part, Param::Typical).write_cycle);
    assert_eq!(cycles, [Time::from_us(500), Time::from_us(100)]);
}

// ---- power ----

/// A bench whose chip has a supply of its own, which can be switched, with
/// what drives its inputs on another.
fn switched(sim: &mut Sim) -> (Controls, Pins, Eeprom, SourceId) {
    let rails = sim.add_rails("VCC", "GND");
    let supply = sim.add_source(rails.vcc, rails.gnd, 5.0);
    let (controls, pins, eeprom) = bench(sim, Timing::AT28C16_15, rails);
    let on = sim.add_supply("+5V", "0V", 5.0);
    sim.set_rails(controls.bench, on);
    (controls, pins, eeprom, supply)
}

/// The memory keeps what was written to it without power. When the power
/// returns, the outputs show it as after a change of every input.
///
/// Page 1: "Data Retention: 10 Years". Page 5: tACC and tCE, 150 ns at most.
#[test]
fn the_memory_keeps_what_was_written_without_power() {
    let mut sim = Sim::new();
    let (controls, pins, eeprom, supply) = switched(&mut sim);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        write(cx, controls, 0x100, 0x99).await;
        cx.drive(controls.ce, Drive::Low);
        cx.drive(controls.oe, Drive::Low);
    });
    let (off, on) = (Time::from_ms(20), Time::from_ms(21));
    assert_eq!(sim.run_until(off), OK);
    assert_eq!(byte(&sim, pins, off), Some(0x99));
    sim.set_source(supply, 0.0);
    assert_eq!(sim.run_until(on), OK);
    assert_eq!(levels(&sim, pins, on - ns(1)), [Level::Floating; 8]);
    sim.set_source(supply, 5.0);
    assert_eq!(sim.run_until(on + ns(200)), OK);
    assert_eq!(levels(&sim, pins, on + ns(149)), [Level::Unknown; 8]);
    assert_eq!(byte(&sim, pins, on + ns(150)), Some(0x99));
    assert_eq!(eeprom.memory(&mut sim)[0x100], 0x99);
}

/// A write that a loss of power cuts short stops the run when the power
/// returns, as the datasheet does not say what the byte is then.
#[test]
fn a_write_cut_short_stops_the_run() {
    let mut sim = Sim::new();
    let (controls, _, _, supply) = switched(&mut sim);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        write(cx, controls, 0x100, 0x99).await;
    });
    assert_eq!(sim.run_until(START + Time::from_us(300)), OK);
    sim.set_source(supply, 0.0);
    assert_eq!(sim.run_until(Time::from_ms(20)), OK);
    sim.set_source(supply, 5.0);
    let what = "a write that a loss of power cut short";
    let fault = ComponentFault::Unmodelled { what };
    let stopped = sim.run_until(Time::from_ms(21));
    assert_eq!(stopped, Err(Fault::Component { component: u1(), fault }));
}

/// The chip waits for 5 ms before it takes a write each time the power comes.
///
/// Page 3: "once VCC has reached 3.8V the device will automatically time out 5
/// ms (typical) before allowing a byte write".
#[test]
fn a_write_soon_after_the_power_returns_is_a_finding() {
    let mut sim = Sim::new();
    let (controls, _, _, supply) = switched(&mut sim);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(Time::from_ms(15)).await;
        write(cx, controls, 1, 2).await;
    });
    assert_eq!(sim.run_until(Time::from_ms(10)), OK);
    sim.set_source(supply, 0.0);
    assert_eq!(sim.run_until(Time::from_ms(11)), OK);
    sim.set_source(supply, 5.0);
    let result = sim.run_until(Time::from_ms(20));
    assert_eq!(result, busy(Time::from_ms(15) + ns(100), "power-on delay"));
}
