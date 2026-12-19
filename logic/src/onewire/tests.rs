//! Tests of the 1-Wire target.
//!
//! They cite Maxim's DS18B20 data sheet, 19-7487 rev 6, and application
//! notes 27 and 187 by their dates, 2001-03-29 and 2002-03-28.

use microsim_core::sim::net::{Level, NetId, Rails, Resistances};
use microsim_core::sim::{Sim, State, Stop, Task, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};

use super::testing::{Controller, SLOTS, search};
use super::{Labels, Target, Timing, crc, rom};

const LABELS: Labels = Labels {
    dq: "target DQ",
    reset_high: "target tRSTH",
    slot: "target tSLOT",
    recovery: "target tREC",
    low_min: "target tLOW1",
    write_low: "target tLOW0 and tLOW1",
    reset_low: "target tRSTL",
};

const READ_ROM: u8 = 0x33;
const MATCH_ROM: u8 = 0x55;
const SKIP_ROM: u8 = 0xCC;
const SEARCH_ROM: u8 = 0xF0;
const ALARM_SEARCH: u8 = 0xEC;

/// The function command of the test part: it answers with FFh.
const ECHO: u8 = 0xBE;

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// A target with ROM code `rom` whose part takes one function command, in
/// a component of its own, `reference`.
///
/// It answers [`ECHO`] with FFh and then waits for a reset. Returns the
/// commands it took.
fn target(
    sim: &mut Sim,
    reference: &str,
    dq: NetId,
    rom: [u8; 8],
    alarm: bool,
    rails: Rails,
) -> State<Vec<u8>> {
    let component = sim.add_component(reference, None);
    sim.set_rails(component, rails);
    let mut sim = sim.build(component);
    let commands = sim.state(Vec::new());
    let mut bus =
        Target::new(&mut sim, dq, rom, Timing::STANDARD_SPEED, &LABELS, Resistances::PLACEHOLDER);
    let mut taken = commands.clone();
    sim.spawn(move |_| async move {
        loop {
            bus.select(|| alarm).await;
            let Ok(command) = bus.receive().await else { continue };
            taken.with(|commands| commands.push(command));
            if command == ECHO && bus.send(0xFF).await.is_err() {
                continue;
            }
            bus.idle().await;
        }
    });
    commands
}

/// A bus with a controller on it, and the bench the controller is in.
fn bus(sim: &mut Sim, rails: Rails) -> (NetId, Controller, ComponentId) {
    let dq = sim.add_net("DQ");
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    (dq, Controller::on(&mut sim.build(bench), dq), bench)
}

const ROM_A: [u8; 8] = [0x28, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00];
const ROM_B: [u8; 8] = [0x28, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00];
const ROM_C: [u8; 8] = [0x28, 0x03, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00];

fn with_crc(code: [u8; 8]) -> [u8; 8] {
    rom(code[0], code[1..7].try_into().expect("six bytes"))
}

fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>) -> T {
    assert_eq!(sim.run_until(Time::from_ms(100)), Ok(Stop::Deadline));
    sim.take_result(task).expect("the bench is done")
}

fn changes(sim: &Sim, net: NetId, from: Time) -> Vec<(Time, Level)> {
    let history = sim.nets().history(net).iter().copied();
    history.filter(|&(time, _)| time >= from).collect()
}

/// The CRC of application note 27's example is A2h.
///
/// Application note 27, example 2: the CRC of the family code 02h and the
/// serial number 00000001B81Ch is A2h, and with the CRC shifted in as well
/// it is 00h.
#[test]
fn the_crc_of_application_note_27s_example_is_a2h() {
    let bytes = [0x02, 0x1C, 0xB8, 0x01, 0x00, 0x00, 0x00];
    assert_eq!(crc(&bytes), 0xA2);
    assert_eq!(rom(0x02, [0x1C, 0xB8, 0x01, 0x00, 0x00, 0x00])[7], 0xA2);
    assert_eq!(crc(&[0x02, 0x1C, 0xB8, 0x01, 0x00, 0x00, 0x00, 0xA2]), 0x00);
}

/// A reset is answered by a presence pulse that is surely low from 60 µs to
/// 75 µs.
///
/// Initialization Procedure and figure 15: the target waits tPDHIGH, 15 µs
/// to 60 µs, after the reset and pulls DQ low for tPDLOW, 60 µs to 240 µs.
#[test]
fn a_reset_is_answered_by_a_presence_pulse_surely_low_from_60_to_75_us() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (dq, controller, bench) = bus(&mut sim, rails);
    target(&mut sim, "U1", dq, with_crc(ROM_A), false, rails);
    let task = sim.build(bench).spawn(move |_| controller.reset());
    assert_eq!(finish(&mut sim, &task), Level::Low);
    let released = SLOTS.reset_low;
    let expected = [
        (released, Level::High),
        (released + us(15), Level::Unknown),
        (released + us(60), Level::Low),
        (released + us(75), Level::Unknown),
        (released + us(300), Level::High),
    ];
    assert_eq!(changes(&sim, dq, released), expected);
}

/// Without a target, nothing answers a reset.
#[test]
fn a_reset_with_no_target_finds_no_presence() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (_, controller, bench) = bus(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| controller.reset());
    assert_eq!(finish(&mut sim, &task), Level::High);
}

/// Read ROM sends the ROM code, least significant bit first.
///
/// Read ROM [33h], figure 13 and 1-Wire Bus System: the target sends its
/// family code, serial number and CRC.
#[test]
fn read_rom_sends_the_rom_code_least_significant_bit_first() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (dq, controller, bench) = bus(&mut sim, rails);
    target(&mut sim, "U1", dq, with_crc(ROM_C), false, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.reset().await;
        controller.write(READ_ROM).await;
        let mut code = [0; 8];
        for byte in &mut code {
            *byte = controller.read().await;
        }
        code
    });
    assert_eq!(finish(&mut sim, &task), with_crc(ROM_C));
}

/// A 0 sent is surely low only for tRDV.
///
/// Read Time Slots: the target sends a 1 by leaving DQ high and a 0 by pulling
/// it low. Output data "is valid for 15µs after the falling edge", and the
/// target lets go "by the end of the time slot".
#[test]
fn a_0_sent_is_surely_low_only_for_trdv() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (dq, controller, bench) = bus(&mut sim, rails);
    // The family code's least significant bit is 0.
    target(&mut sim, "U1", dq, with_crc(ROM_A), false, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        controller.reset().await;
        controller.write(READ_ROM).await;
        let fell = cx.now();
        controller.read_bit().await;
        fell
    });
    let fell = finish(&mut sim, &task);
    let expected =
        [(fell, Level::Low), (fell + us(15), Level::Unknown), (fell + us(60), Level::High)];
    assert_eq!(changes(&sim, dq, fell), expected);
}

/// Match ROM selects only the target with that code.
///
/// Match Rom [55h]: "Only the slave that exactly matches the 64-bit ROM
/// code sequence will respond to the function command".
#[test]
fn match_rom_selects_only_the_target_with_that_code() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (dq, controller, bench) = bus(&mut sim, rails);
    let a = target(&mut sim, "U1", dq, with_crc(ROM_A), false, rails);
    let b = target(&mut sim, "U2", dq, with_crc(ROM_B), false, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.reset().await;
        controller.write(MATCH_ROM).await;
        for byte in with_crc(ROM_B) {
            controller.write(byte).await;
        }
        controller.write(0x44).await;
    });
    finish(&mut sim, &task);
    assert_eq!(sim.with_state(&a, |commands| commands.clone()), []);
    assert_eq!(sim.with_state(&b, |commands| commands.clone()), [0x44]);
}

/// Skip ROM selects every target.
///
/// Skip Rom [CCh]: the controller addresses "all devices on the bus
/// simultaneously".
#[test]
fn skip_rom_selects_every_target() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (dq, controller, bench) = bus(&mut sim, rails);
    let targets = [("U1", ROM_A), ("U2", ROM_B)]
        .map(|(reference, code)| target(&mut sim, reference, dq, with_crc(code), false, rails));
    let task = sim.build(bench).spawn(move |_| async move {
        controller.reset().await;
        controller.write(SKIP_ROM).await;
        controller.write(0x44).await;
    });
    finish(&mut sim, &task);
    for commands in targets {
        assert_eq!(sim.with_state(&commands, |commands| commands.clone()), [0x44]);
    }
}

/// A reset ends a function, and a ROM command follows it.
///
/// Note 2 of table 3: "The master can interrupt the transmission of data at
/// any time by issuing a reset."
#[test]
fn a_reset_ends_a_function_and_a_rom_command_follows() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (dq, controller, bench) = bus(&mut sim, rails);
    let commands = target(&mut sim, "U1", dq, with_crc(ROM_A), false, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.reset().await;
        controller.write(SKIP_ROM).await;
        controller.write_bit(true).await;
        let presence = controller.reset().await;
        controller.write(SKIP_ROM).await;
        controller.write(ECHO).await;
        (presence, controller.read().await)
    });
    assert_eq!(finish(&mut sim, &task), (Level::Low, 0xFF));
    assert_eq!(sim.with_state(&commands, |commands| commands.clone()), [ECHO]);
}

/// Search ROM finds every target on the bus.
///
/// Search Rom [F0h] and application note 187, tables 1 and 2: the targets send
/// each bit of their codes and then its complement, all at once, which DQ ANDs.
/// Those whose bit differs from the controller's choice leave the search.
#[test]
fn search_rom_finds_every_target_on_the_bus() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (dq, controller, bench) = bus(&mut sim, rails);
    for (reference, code) in [("U1", ROM_C), ("U2", ROM_A), ("U3", ROM_B)] {
        target(&mut sim, reference, dq, with_crc(code), false, rails);
    }
    let task = sim.build(bench).spawn(move |_| search(controller, SEARCH_ROM));
    let mut found = finish(&mut sim, &task);
    found.sort_unstable();
    assert_eq!(found, [ROM_A, ROM_B, ROM_C].map(with_crc));
}

/// Alarm Search finds only the targets with an alarm.
///
/// Alarm Search [ECh]: "only slaves with a set alarm flag will respond".
#[test]
fn alarm_search_finds_only_the_targets_with_an_alarm() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (dq, controller, bench) = bus(&mut sim, rails);
    for (reference, code, alarm) in [("U1", ROM_A, true), ("U2", ROM_B, false), ("U3", ROM_C, true)]
    {
        target(&mut sim, reference, dq, with_crc(code), alarm, rails);
    }
    let task = sim.build(bench).spawn(move |_| search(controller, ALARM_SEARCH));
    let mut found = finish(&mut sim, &task);
    found.sort_unstable();
    assert_eq!(found, [ROM_A, ROM_C].map(with_crc));
}

/// A slot after a search without a reset is undefined.
///
/// Search Rom [F0h]: "After every Search ROM cycle, the bus master must
/// return to Step 1 (Initialization)". Figure 13 has the function command
/// follow instead. Which the DS18B20 does, the data sheet leaves open.
#[test]
fn a_slot_after_a_search_without_a_reset_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (dq, controller, bench) = bus(&mut sim, rails);
    target(&mut sim, "U1", dq, with_crc(ROM_A), false, rails);
    sim.build(bench).spawn(move |_| async move {
        search(controller, SEARCH_ROM).await;
        controller.write(0x44).await;
    });
    let what = "a 1-Wire slot after Search ROM without a reset, which the DS18B20 data sheet \
                forbids and its figure 13 allows";
    assert_eq!(sim.run_until(Time::from_ms(100)), Err(in_u1(ComponentFault::Undefined { what })));
}

/// An unknown ROM command is undefined.
///
/// ROM Commands: there are five, and the targets know no others.
#[test]
fn an_unknown_rom_command_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (dq, controller, bench) = bus(&mut sim, rails);
    target(&mut sim, "U1", dq, with_crc(ROM_A), false, rails);
    sim.build(bench).spawn(move |_| async move {
        controller.reset().await;
        controller.write(0x3C).await;
    });
    let what = "a 1-Wire ROM command the target does not have";
    assert_eq!(sim.run_until(Time::from_ms(10)), Err(in_u1(ComponentFault::Undefined { what })));
}

/// `fault`, as the target in U1 stops the run with it.
fn in_u1(fault: ComponentFault) -> Fault {
    Fault::Component { component: Component { reference: "U1".into(), value: None }, fault }
}

/// The findings of a run, by what reported them.
fn findings(sim: &Sim) -> Vec<&'static str> {
    sim.findings().iter().map(|finding| finding.by).collect()
}

/// A write whose low ends in the sampling window is a finding and
/// undefined.
///
/// Write Time Slots: a target samples "during a window that lasts from 15µs
/// to 60µs after the master initiates the write time slot". A low that ends
/// inside it misses tLOW1 and tLOW0 both.
#[test]
fn a_write_whose_low_ends_in_the_sampling_window_is_a_finding_and_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::PulseDuration);
    let (dq, controller, bench) = bus(&mut sim, rails);
    target(&mut sim, "U1", dq, with_crc(ROM_A), false, rails);
    let short =
        Controller { slots: super::testing::Slots { low_0: us(30), ..SLOTS }, ..controller };
    sim.build(bench).spawn(move |_| async move {
        short.reset().await;
        short.write(0x00).await;
    });
    let what = "a 1-Wire bit the target could take either way";
    assert_eq!(sim.run_until(Time::from_ms(10)), Err(in_u1(ComponentFault::Undefined { what })));
    assert_eq!(findings(&sim), ["target tLOW0 and tLOW1"]);
}

/// A slot less than tRSTH after a reset is a finding.
///
/// AC Electrical Characteristics: tRSTH, from the end of the reset to the
/// first slot, is 480 µs at least.
#[test]
fn a_slot_less_than_trsth_after_a_reset_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::PulseDuration);
    let (dq, controller, bench) = bus(&mut sim, rails);
    target(&mut sim, "U1", dq, with_crc(ROM_A), false, rails);
    let hasty =
        Controller { slots: super::testing::Slots { reset_high: us(400), ..SLOTS }, ..controller };
    let task = sim.build(bench).spawn(move |_| async move {
        hasty.reset().await;
        hasty.write(SKIP_ROM).await;
    });
    finish(&mut sim, &task);
    assert_eq!(findings(&sim), ["target tRSTH"]);
}

/// Slots closer than tSLOT and tREC are a finding.
///
/// AC Electrical Characteristics: tSLOT is 60 µs at least, with tREC of 1
/// µs between slots. The target answers ECHO with 1s, so the slots are the
/// controller's alone.
#[test]
fn slots_closer_than_tslot_and_trec_are_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::PulseDuration);
    let (dq, controller, bench) = bus(&mut sim, rails);
    target(&mut sim, "U1", dq, with_crc(ROM_A), false, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.reset().await;
        controller.write(SKIP_ROM).await;
        controller.write(ECHO).await;
        let fast =
            Controller { slots: super::testing::Slots { slot: us(50), ..SLOTS }, ..controller };
        fast.read().await
    });
    assert_eq!(finish(&mut sim, &task), 0xFF);
    assert_eq!(findings(&sim), ["target tSLOT"; 7]);
}

/// A low too long for a slot and too short for a reset is a finding.
///
/// AC Electrical Characteristics: tLOW0 is 120 µs at most, and tRSTL 480 µs
/// at least.
#[test]
fn a_low_too_long_for_a_slot_and_too_short_for_a_reset_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::PulseDuration);
    let (dq, controller, bench) = bus(&mut sim, rails);
    target(&mut sim, "U1", dq, with_crc(ROM_A), false, rails);
    let slow = Controller {
        slots: super::testing::Slots { low_0: us(200), slot: us(210), ..SLOTS },
        ..controller
    };
    sim.build(bench).spawn(move |_| async move {
        slow.reset().await;
        slow.write_bit(false).await;
    });
    let what = "a 1-Wire low too long for a slot and too short for a reset";
    assert_eq!(sim.run_until(Time::from_ms(10)), Err(in_u1(ComponentFault::Undefined { what })));
    assert_eq!(findings(&sim), ["target tRSTL"]);
}

/// A slot whose low is shorter than tLOW1 is a finding.
///
/// AC Electrical Characteristics: tLOW1, the low that starts a slot, is 1
/// µs at least.
#[test]
fn a_slot_whose_low_is_shorter_than_tlow1_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::PulseDuration);
    let (dq, controller, bench) = bus(&mut sim, rails);
    target(&mut sim, "U1", dq, with_crc(ROM_A), false, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.reset().await;
        let brief = Controller {
            slots: super::testing::Slots { low_1: Time::from_ns(500), ..SLOTS },
            ..controller
        };
        brief.write_bit(true).await;
    });
    finish(&mut sim, &task);
    assert_eq!(findings(&sim), ["target tLOW1"]);
}
