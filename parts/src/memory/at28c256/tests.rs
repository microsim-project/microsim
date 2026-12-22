//! Tests cite Microchip's AT28C256 datasheet, DS20006386B, by section.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails, SourceId};
use microsim_core::sim::{Sim, Stop, TaskCx, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};
use microsim_logic::testing::contenders;

use super::{BYTES, Eeprom, Pins, Timing, add};
use crate::description::Description;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// When the bench starts to write: once writes are allowed after power-up.
/// Section 6: "once VCC has reached 3.8V, the device will automatically time
/// out 5 ms (typical) before allowing a write".
const START: Time = Time::from_ms(5);

/// tBLC and tWC of the AT28C256, table 6-4: when a write ends, from the start
/// of the pulse of its last byte.
const WRITTEN: Time = Time::from_us(150 + 10_000);

/// The drivers a bench holds on a chip's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    address: [DriverId; 15],
    data: [DriverId; 8],
    ce: DriverId,
    oe: DriverId,
    we: DriverId,
}

/// What the chip holds on the bench: each byte its address's low byte, plus 1.
fn contents() -> Vec<u8> {
    (0..BYTES).map(|address| (address as u8).wrapping_add(1)).collect()
}

/// An AT28C256 with `timing`, holding [`contents`], its inputs driven from a
/// bench: A0 to A14 low, I/O0 to I/O7 not driven, and CE, OE and WE high.
fn bench(sim: &mut Sim, timing: Timing, rails: Rails) -> (Controls, Pins, Eeprom) {
    let pins = Pins {
        address: std::array::from_fn(|bit| sim.add_net(format!("A{bit}"))),
        data: std::array::from_fn(|bit| sim.add_net(format!("I/O{bit}"))),
        ce: sim.add_net("CE"),
        oe: sim.add_net("OE"),
        we: sim.add_net("WE"),
    };
    let u1 = sim.add_component("U1", Some("AT28C256"));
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

/// Drive A0 to A14 to `address`.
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

/// A byte loaded by WE, with CE low and OE high, well within every limit of
/// tables 6-3 and 6-4: the address and data 100 ns before WE falls, a 200 ns
/// pulse, and the data released 100 ns after WE rises. WE falls 100 ns after
/// the call, and it takes 400 ns.
async fn load(cx: TaskCx, controls: Controls, address: usize, byte: u8) {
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

/// A read of `address`, with OE low for 300 ns and then high for 300 ns. The
/// byte is valid from 150 ns after the call, tACC, until 300 ns after it. It
/// takes 600 ns.
async fn read(cx: TaskCx, controls: Controls, address: usize) {
    set_address(cx, controls, address);
    cx.drive(controls.ce, Drive::Low);
    cx.drive(controls.oe, Drive::Low);
    cx.delay(ns(300)).await;
    cx.drive(controls.oe, Drive::High);
    cx.drive(controls.ce, Drive::High);
    cx.delay(ns(300)).await;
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

/// What a polling read shows: I/O6 and I/O7 as given, the others at levels
/// nobody knows.
fn polled(io6: Level, io7: Level) -> [Level; 8] {
    let mut levels = [Level::Unknown; 8];
    levels[6] = io6;
    levels[7] = io7;
    levels
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("AT28C256".into()) }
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

// ---- reads: sections 6, 6.1 and 6.2 ----

/// With CE and OE low and WE high, the outputs show the byte at the address,
/// tACC after the address changed. Until then they are at levels nobody knows,
/// from the moment it changed.
///
/// Section 6: "When CE and OE are low and WE is high, the data stored at the
/// memory location determined by the address pins is asserted on the outputs."
/// Table 6-2: tACC at most 150 ns, tOH at least 0.
#[test]
fn a_read_shows_the_byte_tacc_after_the_address() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.drive(controls.ce, Drive::Low);
        cx.drive(controls.oe, Drive::Low);
        cx.delay(ns(1000)).await;
        set_address(cx, controls, 0x45a3);
    });
    assert_eq!(sim.run_until(us(2)), OK);
    assert_eq!(byte(&sim, pins, ns(999)), Some(1));
    assert_eq!(levels(&sim, pins, ns(1000)), [Level::Unknown; 8]);
    assert_eq!(levels(&sim, pins, ns(1149)), [Level::Unknown; 8]);
    assert_eq!(byte(&sim, pins, ns(1150)), Some(0xa4));
}

/// The outputs show the byte only once tCE has passed since CE fell and tOE
/// since OE fell, as well as tACC since the address changed.
///
/// Table 6-2: tACC 150 ns, tCE 150 ns and tOE 70 ns at most. Section 6.3
/// measures each from its own input.
#[test]
fn a_read_waits_for_the_slowest_of_tacc_tce_and_toe() {
    // When CE and OE fall, after the address changes at 1000 ns, and when the
    // byte shows.
    let cases = [(1000, 1000, 1150), (1050, 1000, 1200), (1000, 1100, 1170)];
    for (ce, oe, shows) in cases {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins, _) = bench(&mut sim, Timing::AT28C256_15, rails);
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
        assert_eq!(sim.run_until(us(2)), OK);
        assert_eq!(levels(&sim, pins, ns(shows - 1)), [Level::Unknown; 8], "{ce} {oe}");
        assert_eq!(byte(&sim, pins, ns(shows)), Some(8), "{ce} {oe}");
    }
}

/// While CE or OE is high, the outputs float. When either rises, they are at
/// levels nobody knows until tDF has passed.
///
/// Section 6: "The outputs are put in the high-impedance state when either CE
/// or OE is high." Table 6-2: tDF, CE or OE to output float, 0 to 50 ns.
#[test]
fn the_outputs_float_tdf_after_ce_or_oe_rises() {
    for rises in ["CE", "OE"] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins, _) = bench(&mut sim, Timing::AT28C256_15, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            cx.drive(controls.ce, Drive::Low);
            cx.drive(controls.oe, Drive::Low);
            cx.delay(ns(1000)).await;
            cx.drive(if rises == "CE" { controls.ce } else { controls.oe }, Drive::High);
        });
        assert_eq!(sim.run_until(us(2)), OK);
        assert_eq!(byte(&sim, pins, ns(999)), Some(1), "{rises}");
        assert_eq!(levels(&sim, pins, ns(1049)), [Level::Unknown; 8], "{rises}");
        assert_eq!(levels(&sim, pins, ns(1050)), [Level::Floating; 8], "{rises}");
    }
}

/// While an address input floats, so does the byte the outputs show. With CE,
/// OE and WE all low, the outputs are at levels nobody knows.
///
/// Table 6-1 has no mode with CE, OE and WE all at VIL, and table 4-2 gives an
/// input a level only below 0.8 V or above 2 V.
#[test]
fn the_outputs_are_unclear_where_the_datasheet_does_not_say() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.drive(controls.ce, Drive::Low);
    sim.drive(controls.oe, Drive::Low);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(ns(1000)).await;
        cx.drive(controls.we, Drive::Low);
        cx.delay(ns(1000)).await;
        cx.drive(controls.we, Drive::High);
        cx.drive(controls.address[14], Drive::HighZ);
    });
    assert_eq!(sim.run_until(us(3)), OK);
    assert_eq!(byte(&sim, pins, ns(999)), Some(1));
    assert_eq!(levels(&sim, pins, ns(1000)), [Level::Unknown; 8]);
    assert_eq!(levels(&sim, pins, us(3)), [Level::Unknown; 8]);
}

/// Another driver on an output while the chip reads is a contention, as the
/// outputs drive both levels.
///
/// Table 4-2: VOL 0.45 V at most and VOH 2.4 V at least, driven.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip = |sim: &mut Builder, inputs: [NetId; 18], data: [NetId; 8]| {
        let [address @ .., ce, oe, we] = inputs;
        add(sim, Pins { address, data, ce, oe, we }, Timing::AT28C256_15, contents());
    };
    let mut drives = [Drive::Low; 18];
    drives[17] = Drive::High;
    let expected = (0..8).map(|bit| format!("I/O{bit}")).collect::<Vec<_>>();
    assert_eq!(contenders(chip, drives).to_vec(), expected);
}

// ---- writes: sections 6, 6.6 to 6.9 ----

/// A byte write stores the byte once tBLC has passed with no other byte, and
/// tWC after that: 10 ms for the AT28C256 and 3 ms for the AT28C256F.
///
/// Section 6: "The address is latched on the falling edge of CE or WE,
/// whichever occurs last. The data is latched by the first rising edge of CE or
/// WE." "If the tBLC limit is exceeded, the AT28C256 will cease accepting data
/// and commence the internal programming operation." Table 6-4: tWC at most 10
/// ms and 3 ms, tBLC at most 150 µs.
#[test]
fn a_byte_write_stores_the_byte_after_tblc_and_twc() {
    for (timing, cycle) in
        [(Timing::AT28C256_15, Time::from_ms(10)), (Timing::AT28C256F_15, Time::from_ms(3))]
    {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, _, eeprom) = bench(&mut sim, timing, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            cx.delay(START).await;
            load(cx, controls, 0x4234, 0x99).await;
        });
        let written = START + ns(100) + us(150) + cycle;
        assert_eq!(sim.run_until(written - Time::from_ps(1)), OK);
        assert_eq!(eeprom.memory(&mut sim)[0x4234], 0x35);
        assert_eq!(sim.run_until(written), OK);
        let mut expected = contents();
        expected[0x4234] = 0x99;
        assert_eq!(eeprom.memory(&mut sim), expected);
    }
}

/// A byte write controlled by CE, with WE low first, stores the byte too.
///
/// Section 6: "A low pulse on the WE or CE input with CE or WE low
/// (respectively) and OE high initiates a write cycle." Section 6.7.2, CE
/// controlled.
#[test]
fn a_write_controlled_by_ce_stores_the_byte() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, eeprom) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        set_address(cx, controls, 0x0012);
        set_data(cx, controls, Some(0x5a));
        cx.drive(controls.we, Drive::Low);
        cx.delay(ns(100)).await;
        cx.drive(controls.ce, Drive::Low);
        cx.delay(ns(200)).await;
        cx.drive(controls.ce, Drive::High);
        cx.delay(ns(100)).await;
        cx.drive(controls.we, Drive::High);
        set_data(cx, controls, None);
    });
    assert_eq!(sim.run_until(START + ns(100) + WRITTEN), OK);
    assert_eq!(eeprom.memory(&mut sim)[0x0012], 0x5a);
}

/// The bytes of a page write, each within tBLC of the one before, are written
/// together, in any order, and a byte loaded twice is written as loaded last.
///
/// Section 6: "Each successive byte must be written within 150 µs (tBLC) of the
/// previous byte." "The bytes may be loaded in any order and may be altered
/// within the same load period. Only bytes that are specified for writing will
/// be written."
#[test]
fn a_page_write_writes_its_bytes_together() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, eeprom) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        for (address, byte) in [(0x1c7, 0xa1), (0x1c0, 0xa2), (0x1ff, 0xa3), (0x1c7, 0xa4)] {
            load(cx, controls, address, byte).await;
            cx.delay(us(100)).await;
        }
    });
    // The last byte's pulse starts 3 × 100.4 µs after the first.
    let last = START + ns(100) + ns(3 * 100_400);
    assert_eq!(sim.run_until(last + WRITTEN - Time::from_ps(1)), OK);
    assert_eq!(eeprom.memory(&mut sim), contents());
    assert_eq!(sim.run_until(last + WRITTEN), OK);
    let mut expected = contents();
    expected[0x1c0] = 0xa2;
    expected[0x1c7] = 0xa4;
    expected[0x1ff] = 0xa3;
    assert_eq!(eeprom.memory(&mut sim), expected);
}

/// A byte loaded after tBLC has passed, while the chip writes, is a finding,
/// and is not written.
///
/// Section 6: "If the tBLC limit is exceeded, the AT28C256 will cease accepting
/// data". "Once the end of a write cycle has been detected, a new access for a
/// read or write can begin."
#[test]
fn a_byte_loaded_after_tblc_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        load(cx, controls, 0x100, 1).await;
        cx.delay(us(150)).await;
        load(cx, controls, 0x101, 2).await;
    });
    let falls = START + ns(100) + ns(400) + us(150);
    assert_eq!(sim.run_until(START + us(200)), busy(falls, "write cycle"));
}

/// A byte of a page write in another page is a finding.
///
/// Section 6: "All bytes during a page write operation must reside on the same
/// page as defined by the state of the A6‑A14 inputs. For each WE high‑to‑low
/// transition during the page write operation, A6‑A14 must be the same."
#[test]
fn a_page_write_across_pages_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        load(cx, controls, 0x13f, 1).await;
        load(cx, controls, 0x140, 2).await;
    });
    // The second byte's pulse ends 300 ns after its load starts.
    let by = "A6 to A14, the page of a page write";
    let ends = START + ns(400 + 300);
    assert_eq!(sim.run_until(START + us(2)), found(FindingKind::HoldTime, "A6", ends, by));
}

/// A write pulse shorter than tWP is a finding.
///
/// Table 6-3: tWP, write pulse width (WE or CE), at least 100 ns.
#[test]
fn a_write_pulse_shorter_than_twp_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        set_data(cx, controls, Some(1));
        cx.drive(controls.ce, Drive::Low);
        cx.delay(ns(100)).await;
        cx.drive(controls.we, Drive::Low);
        cx.delay(ns(99)).await;
        cx.drive(controls.we, Drive::High);
    });
    let by = "tWP, write pulse";
    let rises = START + ns(199);
    assert_eq!(sim.run_until(START + us(1)), found(FindingKind::PulseDuration, "WE", rises, by));
}

/// Write pulses of a page write closer than tWPH are a finding.
///
/// Table 6-4: tWPH, write pulse width high, at least 50 ns.
#[test]
fn write_pulses_closer_than_twph_are_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        set_data(cx, controls, Some(1));
        cx.drive(controls.ce, Drive::Low);
        for _ in 0..2 {
            cx.delay(ns(49)).await;
            cx.drive(controls.we, Drive::Low);
            cx.delay(ns(100)).await;
            cx.drive(controls.we, Drive::High);
        }
    });
    let by = "tWPH, write pulse high";
    let falls = START + ns(49 + 100 + 49);
    assert_eq!(sim.run_until(START + us(1)), found(FindingKind::PulseDuration, "WE", falls, by));
}

/// An address that changes less than tAH after the write pulse starts is a
/// finding.
///
/// Table 6-3: tAH, address hold time, at least 50 ns. Section 6: the address is
/// latched on the falling edge.
#[test]
fn an_address_held_for_less_than_tah_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        set_data(cx, controls, Some(1));
        cx.drive(controls.ce, Drive::Low);
        cx.delay(ns(100)).await;
        cx.drive(controls.we, Drive::Low);
        cx.delay(ns(49)).await;
        cx.drive(controls.address[3], Drive::High);
    });
    let by = "tAH, address after the write pulse starts";
    let at = START + ns(149);
    assert_eq!(sim.run_until(START + us(1)), found(FindingKind::HoldTime, "A3", at, by));
}

/// Data that changes less than tDS before the write pulse ends is a finding.
///
/// Table 6-3: tDS, data setup time, at least 50 ns. Section 6: the data is
/// latched by the first rising edge.
#[test]
fn data_set_up_for_less_than_tds_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        set_data(cx, controls, Some(0));
        cx.drive(controls.ce, Drive::Low);
        cx.delay(ns(100)).await;
        cx.drive(controls.we, Drive::Low);
        cx.delay(ns(151)).await;
        cx.drive(controls.data[5], Drive::High);
        cx.delay(ns(49)).await;
        cx.drive(controls.we, Drive::High);
    });
    let by = "tDS, data before the write pulse ends";
    let rises = START + ns(300);
    assert_eq!(sim.run_until(START + us(1)), found(FindingKind::SetupTime, "I/O5", rises, by));
}

/// Data that floats when the write pulse ends is a finding.
///
/// Table 4-2 gives an input a level only below 0.8 V or above 2 V.
#[test]
fn floating_data_at_the_end_of_a_write_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        cx.drive(controls.ce, Drive::Low);
        cx.delay(ns(100)).await;
        cx.drive(controls.we, Drive::Low);
        cx.delay(ns(200)).await;
        cx.drive(controls.we, Drive::High);
    });
    let rises = START + ns(300);
    let end = sim.run_until(START + us(1));
    assert_eq!(end, found(FindingKind::FloatingInput, "I/O0", rises, "I/O0"));
}

/// A write in the first 5 ms after power-up is a finding, and is ignored.
///
/// Section 6: "once VCC has reached 3.8V, the device will automatically time
/// out 5 ms (typical) before allowing a write".
#[test]
fn a_write_soon_after_power_up_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        load(cx, controls, 0, 0).await;
    });
    assert_eq!(sim.run_until(us(1)), busy(ns(100), "power-on delay"));
}

// ---- polling: sections 6, 6.14 to 6.17 ----

/// While the chip writes, a read of the last byte loaded shows the complement
/// of its bit 7 on I/O7, and I/O6 toggles with each read. The other outputs are
/// at levels nobody knows, as is I/O7 at another address. Once the write ends,
/// a read shows the byte.
///
/// Section 6: "During a byte or page write cycle, an attempted read of the last
/// byte written will result in the complement of the written data to be
/// presented on I/O7." "During the write operation, successive attempts to read
/// data from the device will result in I/O6 toggling between one and zero."
/// Section 6.17, note 2: "Beginning and ending state of I/O6 will vary." The
/// model takes the first read to show it low.
#[test]
fn a_read_while_the_chip_writes_polls() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        load(cx, controls, 0x0800, 0x4f).await;
        load(cx, controls, 0x0812, 0xc3).await;
        for address in [0x0812, 0x0812, 0x0800] {
            read(cx, controls, address).await;
        }
        cx.delay(START + ns(400 + 100) + WRITTEN - cx.now()).await;
        read(cx, controls, 0x0812).await;
    });
    assert_eq!(sim.run_until(START + Time::from_ms(11)), OK);
    // The reads start 800 ns after the first byte, and show what they read from
    // 150 ns later.
    let reads = START + ns(800 + 299);
    let shown = [0, 1, 2].map(|index| levels(&sim, pins, reads + ns(600 * index)));
    assert_eq!(shown[0], polled(Level::Low, Level::Low));
    assert_eq!(shown[1], polled(Level::High, Level::Low));
    assert_eq!(shown[2], polled(Level::Low, Level::Unknown));
    let after = START + ns(400 + 100) + WRITTEN + ns(299);
    assert_eq!(byte(&sim, pins, after), Some(0xc3));
}

/// A read of the toggle bit whose OE was high for less than tOEHP before it
/// shows I/O6 at a level nobody knows, and so do the reads after it until the
/// write ends.
///
/// Table 6-6: tOEHP, OE high pulse, at least 150 ns.
#[test]
fn a_toggle_bit_read_after_a_short_oe_high_is_unclear() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        load(cx, controls, 0x0812, 0xc3).await;
        set_address(cx, controls, 0x0812);
        cx.drive(controls.ce, Drive::Low);
        for high in [ns(1000), ns(149), ns(1000)] {
            cx.delay(high).await;
            cx.drive(controls.oe, Drive::Low);
            cx.delay(ns(300)).await;
            cx.drive(controls.oe, Drive::High);
        }
    });
    assert_eq!(sim.run_until(START + us(5)), OK);
    let first = START + ns(400 + 1000 + 299);
    assert_eq!(levels(&sim, pins, first), polled(Level::Low, Level::Low));
    let second = first + ns(149 + 300);
    assert_eq!(levels(&sim, pins, second), polled(Level::Unknown, Level::Low));
    let third = second + ns(1000 + 300);
    assert_eq!(levels(&sim, pins, third), polled(Level::Unknown, Level::Low));
}

/// A read of the toggle bit whose OE falls less than tOEH after a byte is
/// loaded shows I/O6 at a level nobody knows.
///
/// Table 6-6: tOEH, OE hold time, at least 10 ns.
#[test]
fn a_toggle_bit_read_too_soon_after_a_write_is_unclear() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins, _) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        set_address(cx, controls, 0x0812);
        set_data(cx, controls, Some(0xc3));
        cx.drive(controls.ce, Drive::Low);
        cx.delay(ns(100)).await;
        cx.drive(controls.we, Drive::Low);
        cx.delay(ns(200)).await;
        cx.drive(controls.we, Drive::High);
        cx.delay(ns(5)).await;
        set_data(cx, controls, None);
        cx.delay(ns(4)).await;
        cx.drive(controls.oe, Drive::Low);
    });
    assert_eq!(sim.run_until(START + us(1)), OK);
    assert_eq!(levels(&sim, pins, START + us(1)), polled(Level::Unknown, Level::Low));
}

// ---- software data protection: sections 6, 6.11 to 6.13 ----

/// Load the command that turns software data protection on.
async fn sdp_on(cx: TaskCx, controls: Controls) {
    for (address, byte) in super::SDP_ON {
        load(cx, controls, address, byte).await;
    }
}

/// Load the command that turns software data protection off.
async fn sdp_off(cx: TaskCx, controls: Controls) {
    for (address, byte) in super::SDP_OFF {
        load(cx, controls, address, byte).await;
    }
}

/// The command AA, 55, A0 turns software data protection on once the write
/// ends. The bytes that follow it are written, and its own bytes are not.
///
/// Section 6: "SDP is enabled by the host system issuing a series of three
/// write commands". "The data in the enable and disable command sequences is
/// not written to the device". Section 6.11 and its note 2: "Write-Protect
/// state will be activated at end of write even if no other data is loaded."
#[test]
fn the_enable_command_turns_protection_on_and_writes_what_follows() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, eeprom) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        sdp_on(cx, controls).await;
        load(cx, controls, 0x0040, 0x77).await;
    });
    let last = START + ns(3 * 400 + 100);
    assert_eq!(sim.run_until(last + WRITTEN - Time::from_ps(1)), OK);
    assert!(!eeprom.protected(&mut sim));
    assert_eq!(sim.run_until(last + WRITTEN), OK);
    assert!(eeprom.protected(&mut sim));
    let mut expected = contents();
    expected[0x0040] = 0x77;
    assert_eq!(eeprom.memory(&mut sim), expected);
}

/// While protection is on, a write without the command writes nothing, but the
/// chip polls for tWC as for a write.
///
/// Section 6: "After setting SDP, any attempt to write to the device without
/// the 3‑byte command sequence will start the internal write timers. No data
/// will be written to the device. However, for the duration of tWC, read
/// operations will effectively be polling operations."
#[test]
fn a_protected_chip_writes_nothing_without_the_command() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins, eeprom) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        sdp_on(cx, controls).await;
        cx.delay(START + ns(800 + 100) + WRITTEN - cx.now()).await;
        load(cx, controls, 0x0040, 0x77).await;
        read(cx, controls, 0x0040).await;
    });
    let second = START + ns(800 + 100) + WRITTEN;
    assert_eq!(sim.run_until(second + WRITTEN + us(1)), OK);
    assert_eq!(eeprom.memory(&mut sim), contents());
    assert!(eeprom.protected(&mut sim));
    assert_eq!(levels(&sim, pins, second + ns(400 + 299)), polled(Level::Low, Level::High));
}

/// While protection is on, the bytes after the enable command are written.
///
/// Section 6: "Note that, once protected, the host may still perform a byte or
/// page write to the AT28C256. This is done by preceding the data to be written
/// by the same 3‑byte command sequence used to enable SDP."
#[test]
fn a_protected_chip_writes_the_bytes_after_the_command() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, eeprom) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        sdp_on(cx, controls).await;
        cx.delay(START + ns(800 + 100) + WRITTEN - cx.now()).await;
        sdp_on(cx, controls).await;
        load(cx, controls, 0x7fff, 0x12).await;
    });
    let last = START + ns(800 + 100) + WRITTEN + ns(1200 + 100);
    assert_eq!(sim.run_until(last + WRITTEN), OK);
    assert_eq!(eeprom.memory(&mut sim)[0x7fff], 0x12);
}

/// The command AA, 55, 80, AA, 55, 20 turns software data protection off once
/// the write ends, and the bytes after it are written.
///
/// Section 6.12 and its note 2: "Write-Protect state will be deactivated at end
/// of write period even if no other data is loaded."
#[test]
fn the_disable_command_turns_protection_off_and_writes_what_follows() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, eeprom) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        sdp_on(cx, controls).await;
        cx.delay(START + ns(800 + 100) + WRITTEN - cx.now()).await;
        sdp_off(cx, controls).await;
        load(cx, controls, 0x2aaa, 0x34).await;
    });
    let last = START + ns(800 + 100) + WRITTEN + ns(6 * 400 + 100);
    assert_eq!(sim.run_until(last + WRITTEN - Time::from_ps(1)), OK);
    assert!(eeprom.protected(&mut sim));
    assert_eq!(sim.run_until(last + WRITTEN), OK);
    assert!(!eeprom.protected(&mut sim));
    let mut expected = contents();
    expected[0x2aaa] = 0x34;
    assert_eq!(eeprom.memory(&mut sim), expected);
}

/// A plain byte at an address of a command, such as AA at 5555, is written
/// while protection is off.
///
/// Section 6: "the memory addresses used in the sequence may be written with
/// data in either a byte or page write operation."
#[test]
fn a_byte_like_the_start_of_a_command_is_written() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _, eeprom) = bench(&mut sim, Timing::AT28C256_15, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        load(cx, controls, 0x5555, 0xaa).await;
    });
    assert_eq!(sim.run_until(START + ns(100) + WRITTEN), OK);
    assert_eq!(eeprom.memory(&mut sim)[0x5555], 0xaa);
    assert!(!eeprom.protected(&mut sim));
}

// ---- contents and package ----

/// The contents given must be the chip's 32,768 bytes.
///
/// Section 3: "Its 256‑Kb memory is organized as 32,768 words by 8 bits."
#[test]
#[should_panic(expected = "an AT28C256 holds 32768 bytes")]
fn the_contents_must_be_32768_bytes() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let pins = Pins {
        address: std::array::from_fn(|bit| sim.add_net(format!("A{bit}"))),
        data: std::array::from_fn(|bit| sim.add_net(format!("I/O{bit}"))),
        ce: sim.add_net("CE"),
        oe: sim.add_net("OE"),
        we: sim.add_net("WE"),
    };
    let u1 = sim.add_component("U1", Some("AT28C256"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, Timing::AT28C256_15, vec![0; 2048]);
}

/// The 28-lead PDIP and SOIC put A14 on pin 1, A12 on 2, A7 to A0 on 3 to 10,
/// I/O0 to I/O2 on 11 to 13, I/O3 to I/O7 on 15 to 19, CE on 20, A10 on 21, OE
/// on 22, A11 on 23, A9 on 24, A8 on 25, A13 on 26 and WE on 27, with GND on 14
/// and VCC on 28.
///
/// Section 1, the 28-lead PDIP/SOIC, and table 2-1.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{AT28C256_15, pinout};

    let package = AT28C256_15.package();
    let wiring = AT28C256_15.wiring(package_nets(package.pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.address.map(pin_number), [10, 9, 8, 7, 6, 5, 4, 3, 25, 24, 21, 23, 2, 26, 1]);
    assert_eq!(pins.data.map(pin_number), [11, 12, 13, 15, 16, 17, 18, 19]);
    assert_eq!([pins.ce, pins.oe, pins.we].map(pin_number), [20, 22, 27]);
    assert_eq!((package.vcc, package.gnd), (Some(28), Some(14)));
    check_pinout(
        package,
        pins.address.into_iter().chain(pins.data).chain([pins.ce, pins.oe, pins.we]),
    );
}

/// Tables 6-2 and 6-4: the longest times, which are those of the timings, and
/// the shortest tOE and tDF. The tables give no typical times.
#[test]
fn each_time_has_a_parameter() {
    use microsim_core::param::{Param, Parameters};

    use super::{AT28C256_15, AT28C256F_15};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |part: &Description, param| {
        Timing::of(&Parameters::new(part.columns[0].parameters).params(param), &sim)
    };
    assert_eq!(of(&AT28C256_15, Param::Maximum), Timing::AT28C256_15);
    assert_eq!(of(&AT28C256F_15, Param::Maximum), Timing::AT28C256F_15);
    let shortest = of(&AT28C256_15, Param::Minimum);
    assert_eq!((shortest.oe_to_output, shortest.output_float), (ns(0), ns(0)));
}

// ---- power ----

/// A bench whose chip has a supply of its own, which can be switched, with
/// what drives its inputs on another.
fn switched(sim: &mut Sim) -> (Controls, Pins, Eeprom, SourceId) {
    let rails = sim.add_rails("VCC", "GND");
    let supply = sim.add_source(rails.vcc, rails.gnd, 5.0);
    let (controls, pins, eeprom) = bench(sim, Timing::AT28C256_15, rails);
    let on = sim.add_supply("+5V", "0V", 5.0);
    sim.set_rails(controls.bench, on);
    (controls, pins, eeprom, supply)
}

/// The memory keeps what was written to it without power. When the power
/// returns, the outputs show it as after a change of every input.
///
/// Section 1: "Data Retention: 10 years". Table 6-2: tACC and tCE, 150 ns at
/// most.
#[test]
fn the_memory_keeps_what_was_written_without_power() {
    let mut sim = Sim::new();
    let (controls, pins, eeprom, supply) = switched(&mut sim);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(START).await;
        load(cx, controls, 0x100, 0x99).await;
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
        load(cx, controls, 0x100, 0x99).await;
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
/// Section 6: "once VCC has reached 3.8V, the device will automatically time
/// out 5 ms (typical) before allowing a write".
#[test]
fn a_write_soon_after_the_power_returns_is_a_finding() {
    let mut sim = Sim::new();
    let (controls, _, _, supply) = switched(&mut sim);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(Time::from_ms(15)).await;
        load(cx, controls, 1, 2).await;
    });
    assert_eq!(sim.run_until(Time::from_ms(10)), OK);
    sim.set_source(supply, 0.0);
    assert_eq!(sim.run_until(Time::from_ms(11)), OK);
    sim.set_source(supply, 5.0);
    let result = sim.run_until(Time::from_ms(20));
    assert_eq!(result, busy(Time::from_ms(15) + ns(100), "power-on delay"));
}
