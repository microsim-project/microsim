//! Tests cite Winbond's W25Q16JV datasheet, revision H, by page: its
//! sections are numbered unreliably.

use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_core::sim::{Sim, Stop, Task, TaskCx, Time};
use microsim_core::{Fault, FindingKind};

use super::{Part, Pins, SIZE, Timing, UNMODELLED, add};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// How long the bench holds each level of the clock, unless a test says
/// otherwise: 5 MHz, well under every limit on page 61.
const HALF: Time = ns(100);

/// A bench that stands in for a microcontroller: the SPI master.
#[derive(Clone, Copy)]
struct Master {
    cx: TaskCx,
    pins: Pins,
    cs: DriverId,
    clk: DriverId,
    di: DriverId,
    hold: DriverId,
    half: Time,
    /// SPI mode 3, where the clock idles high, rather than mode 0.
    mode_3: bool,
}

/// The byte at each address of the image the benches use.
fn image_byte(address: usize) -> u8 {
    (address * 7 + 3) as u8
}

/// One W25Q16JV with a 1024-byte image, and a master in SPI mode 0 that
/// holds /CS, /WP and /HOLD high and the clock low.
fn bench(sim: &mut Sim, part: Part) -> Master {
    let mut net = |name: &str| sim.add_net(name);
    let pins = Pins {
        cs: net("CS"),
        clk: net("CLK"),
        di: net("DI"),
        r#do: net("DO"),
        wp: net("WP"),
        hold: net("HOLD"),
    };
    let image: Vec<u8> = (0..1024).map(image_byte).collect();
    add(sim, pins, part, Timing::MAX_3V0, &image);
    let master = Master {
        cx: sim.cx(),
        pins,
        cs: sim.add_driver(pins.cs),
        clk: sim.add_driver(pins.clk),
        di: sim.add_driver(pins.di),
        hold: sim.add_driver(pins.hold),
        half: HALF,
        mode_3: false,
    };
    let wp = sim.add_driver(pins.wp);
    for driver in [master.cs, master.hold, wp] {
        sim.drive(driver, Drive::High);
    }
    sim.drive(master.clk, Drive::Low);
    sim.drive(master.di, Drive::Low);
    master
}

impl Master {
    /// The same master in SPI mode 3. Call it before the run starts.
    fn in_mode_3(self, sim: &mut Sim) -> Master {
        sim.drive(self.clk, Drive::High);
        Master { mode_3: true, ..self }
    }

    async fn select(self) {
        self.cx.delay(HALF).await;
        self.cx.drive(self.cs, Drive::Low);
    }

    async fn deselect(self) {
        self.cx.delay(self.half).await;
        self.cx.drive(self.cs, Drive::High);
        self.cx.delay(HALF).await;
    }

    /// One clock cycle with `bit` on DI. Returns what DO shows at the
    /// rising edge.
    async fn clock(self, bit: bool) -> Level {
        if self.mode_3 {
            self.cx.drive(self.clk, Drive::Low);
        }
        self.cx.drive(self.di, if bit { Drive::High } else { Drive::Low });
        self.cx.delay(self.half).await;
        self.cx.drive(self.clk, Drive::High);
        let level = self.cx.level(self.pins.r#do);
        self.cx.delay(self.half).await;
        if !self.mode_3 {
            self.cx.drive(self.clk, Drive::Low);
        }
        level
    }

    async fn send(self, bytes: &[u8]) {
        for byte in bytes {
            for bit in (0..8).rev() {
                self.clock(byte >> bit & 1 != 0).await;
            }
        }
    }

    /// The next byte on DO, or `None` if DO is not a plain 0 or 1 at one
    /// of its bits.
    async fn receive(self) -> Option<u8> {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.clock(false).await.bit()?);
        }
        Some(byte)
    }

    /// One whole instruction: what the chip answers to `bytes` with, for
    /// `count` bytes.
    async fn ask(self, bytes: &[u8], count: usize) -> Vec<Option<u8>> {
        self.select().await;
        self.send(bytes).await;
        let mut answer = Vec::new();
        for _ in 0..count {
            answer.push(self.receive().await);
        }
        self.deselect().await;
        answer
    }
}

/// Run the simulation to the end of a task and return its result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>) -> T {
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    sim.take_result(task).expect("the bench is done")
}

/// Run a bench that sends `bytes` as one instruction and clocks one more
/// byte, and return what stops the run.
fn fault_of(part: Part, bytes: &'static [u8]) -> Fault {
    let mut sim = Sim::new();
    let master = bench(&mut sim, part);
    sim.spawn(move |_| async move {
        master.ask(bytes, 1).await;
    });
    sim.run_until(Time::from_ms(1)).expect_err("the run stops with a fault")
}

/// Page 26, "Read Data (03h)": after the code and a 24-bit address, "the
/// data byte of the addressed memory location will be shifted out", and
/// "the address is automatically incremented to the next higher address
/// after each byte".
#[test]
fn read_data_shifts_out_the_addressed_byte_and_then_the_ones_after_it() {
    let mut sim = Sim::new();
    let master = bench(&mut sim, Part::Iq);
    let task = sim.spawn(move |_| async move { master.ask(&[0x03, 0x00, 0x01, 0xFE], 4).await });
    let expected: Vec<_> = (0x1FE..0x202).map(|address| Some(image_byte(address))).collect();
    assert_eq!(finish(&mut sim, &task), expected);
}

/// Page 8, "Standard SPI Instructions": "SPI bus operation Mode 0 (0,0)
/// and 3 (1,1) are supported". In mode 3 "the CLK signal is normally high
/// on the falling and rising edges of /CS".
#[test]
fn mode_3_reads_as_mode_0_does() {
    let mut sim = Sim::new();
    let master = bench(&mut sim, Part::Iq).in_mode_3(&mut sim);
    let task = sim.spawn(move |_| async move { master.ask(&[0x03, 0x00, 0x00, 0x10], 2).await });
    assert_eq!(finish(&mut sim, &task), [Some(image_byte(0x10)), Some(image_byte(0x11))]);
}

/// Page 7, "Chip Select (/CS)": "When /CS is high the device is deselected
/// and the Serial Data Output" pins "are at high impedance". Figure 14,
/// page 26: DO is at high impedance until the data. Page 61: tCLQV, clock
/// low to output valid, is 6 ns at most, and tSHQZ, the output disable
/// time, 7 ns.
#[test]
fn the_output_follows_the_falling_clock_and_is_released_after_deselect() {
    let mut sim = Sim::new();
    let master = bench(&mut sim, Part::Iq);
    // The byte at address 0x53 is 0x48: 0100_1000.
    assert_eq!(image_byte(0x53), 0b0100_1000);
    let task = sim.spawn(move |cx| async move {
        master.select().await;
        master.send(&[0x03, 0x00, 0x00, 0x53]).await;
        let data = cx.now();
        master.receive().await;
        cx.delay(HALF).await;
        cx.drive(master.cs, Drive::High);
        (data, cx.now())
    });
    let (data, deselected) = finish(&mut sim, &task);
    let cycle = HALF * 2;
    assert_eq!(
        sim.nets().history(master.pins.r#do),
        [
            (Time::ZERO, Level::Floating),
            (data + ns(6), Level::Low),
            (data + cycle + ns(6), Level::High),
            (data + cycle + cycle + ns(6), Level::Low),
            (data + cycle + cycle + cycle + cycle + ns(6), Level::High),
            (data + cycle + cycle + cycle + cycle + cycle + ns(6), Level::Low),
            (deselected + ns(7), Level::Floating),
        ]
    );
}

/// Page 23, "Read Status Register-1 (05h), Status Register-2 (35h)": "The
/// Status Register can be read continuously". Pages 11 to 14: the factory
/// defaults of the writable bits are 0, except QE, S9, which is "a 1
/// (factory fixed default for part numbers with ordering options “IQ”
/// &”JQ”)" and 0 for "IM" and "JM". BUSY and WEL are 0 after power-up.
#[test]
fn the_status_registers_read_their_factory_defaults_again_and_again() {
    for (part, code, status) in [
        (Part::Iq, 0x05, 0x00),
        (Part::Iq, 0x35, 0x02),
        (Part::Im, 0x05, 0x00),
        (Part::Im, 0x35, 0x00),
    ] {
        let mut sim = Sim::new();
        let master = bench(&mut sim, part);
        let task = sim.spawn(move |_| async move { master.ask(&[code], 3).await });
        assert_eq!(finish(&mut sim, &task), [Some(status); 3], "{part:?} {code:#x}");
    }
}

/// Page 47, "Read JEDEC ID (9Fh)": the "Manufacturer ID byte for Winbond
/// (EFh) and two Device ID bytes, Memory Type (ID15-ID8) and Capacity
/// (ID7-ID0) are then shifted out". Page 19: 4015h for the IQ and JQ
/// parts, 7015h for IM and JM.
#[test]
fn the_jedec_id_names_winbond_and_the_part() {
    for (part, id) in [(Part::Iq, [0xEF, 0x40, 0x15]), (Part::Im, [0xEF, 0x70, 0x15])] {
        let mut sim = Sim::new();
        let master = bench(&mut sim, part);
        let task = sim.spawn(move |_| async move { master.ask(&[0x9F], 3).await });
        assert_eq!(finish(&mut sim, &task), id.map(Some), "{part:?}");
    }
}

/// The datasheet does not say what follows the three bytes of the JEDEC
/// ID: note 2 on page 21, about answers that repeat, is not on this
/// instruction.
#[test]
fn nobody_knows_what_follows_the_jedec_id() {
    let mut sim = Sim::new();
    let master = bench(&mut sim, Part::Iq);
    let task = sim.spawn(move |_| async move {
        master.select().await;
        master.send(&[0x9F]).await;
        for _ in 0..3 {
            master.receive().await;
        }
        master.clock(false).await
    });
    assert_eq!(finish(&mut sim, &task), Level::Unknown);
}

/// Page 19, "Instructions": "Instructions are completed with the rising
/// edge of edge /CS", and "All read instructions can be completed after
/// any clocked bit".
#[test]
fn an_instruction_can_end_after_any_bit_and_the_next_starts_afresh() {
    let mut sim = Sim::new();
    let master = bench(&mut sim, Part::Iq);
    let task = sim.spawn(move |_| async move {
        master.select().await;
        master.send(&[0x03, 0x00, 0x00, 0x00]).await;
        for _ in 0..3 {
            master.clock(false).await;
        }
        master.deselect().await;
        master.ask(&[0x9F], 1).await
    });
    assert_eq!(finish(&mut sim, &task), [Some(0xEF)]);
}

/// Page 7, "Chip Select (/CS)": "After power-up, /CS must transition from
/// high to low before a new instruction will be accepted."
#[test]
fn nothing_is_accepted_until_cs_has_fallen_once() {
    let mut sim = Sim::new();
    let master = bench(&mut sim, Part::Iq);
    sim.drive(master.cs, Drive::Low);
    let task = sim.spawn(move |_| async move {
        master.send(&[0x9F]).await;
        let ignored = master.receive().await;
        master.deselect().await;
        (ignored, master.ask(&[0x9F], 1).await)
    });
    assert_eq!(finish(&mut sim, &task), (None, vec![Some(0xEF)]));
}

/// The memory is 16 Mbit, page 4. Page 33: memory that was never
/// programmed is in "the erased state of all 1s (FFh)". The datasheet has
/// no address beyond the last and does not say that addresses wrap, so
/// nobody knows what is read there.
#[test]
fn the_memory_after_the_image_is_erased_and_ends_at_2_mbyte() {
    let mut sim = Sim::new();
    let master = bench(&mut sim, Part::Iq);
    let task = sim.spawn(move |_| async move {
        let after_image = master.ask(&[0x03, 0x00, 0x04, 0x00], 1).await;
        let last = master.ask(&[0x03, 0x1F, 0xFF, 0xFF], 1).await;
        (after_image, last)
    });
    assert_eq!(finish(&mut sim, &task), (vec![Some(0xFF)], vec![Some(0xFF)]));
    assert_eq!(SIZE, 16 * 1024 * 1024 / 8);

    for bytes in [[0x03, 0x1F, 0xFF, 0xFF, 0x00], [0x03, 0x20, 0x00, 0x00, 0x00]] {
        let mut sim = Sim::new();
        let master = bench(&mut sim, Part::Iq);
        let task = sim.spawn(move |_| async move {
            master.select().await;
            master.send(&bytes).await;
            master.clock(false).await
        });
        assert_eq!(finish(&mut sim, &task), Level::Unknown, "{bytes:x?}");
    }
}

/// Pages 20 and 21 list the instruction set. What is in it and has no
/// model stops the run and is named.
#[test]
fn an_instruction_without_a_model_stops_the_run_and_is_named() {
    assert_eq!(
        fault_of(Part::Iq, &[0xEB]),
        Fault::Unmodelled { what: "the W25Q16JV's Fast Read Quad I/O (EBh)" }
    );
    for &(code, what) in UNMODELLED {
        assert!(![0x03, 0x05, 0x35, 0x9F, 0xFF].contains(&code), "{code:#x} has a model");
        assert!(what.contains(&format!("({code:02X}h)")), "{what} is not {code:#x}");
        let bytes: &'static [u8] = vec![code].leak();
        assert_eq!(fault_of(Part::Iq, bytes), Fault::Unmodelled { what });
    }
    // The tables have 43 codes, and four of them have a model.
    assert_eq!(UNMODELLED.len(), 43 - 4);
}

/// A code that pages 20 and 21 do not list is not an instruction, and the
/// datasheet does not say what the chip does with it.
#[test]
fn a_code_that_is_not_an_instruction_is_undefined() {
    assert_eq!(
        fault_of(Part::Iq, &[0x00]),
        Fault::Undefined { what: "what a W25Q16JV does with a code that is not an instruction" }
    );
}

/// FFh is not in the tables on pages 20 and 21. The RP2040's boot ROM
/// sends it before it reads, and boards with this chip boot: hardware
/// ignores it.
#[test]
fn ffh_is_ignored_until_deselect() {
    let mut sim = Sim::new();
    let master = bench(&mut sim, Part::Iq);
    let task = sim.spawn(move |_| async move {
        let ignored = master.ask(&[0xFF, 0xFF, 0x9F], 1).await;
        (ignored, master.ask(&[0x9F], 1).await)
    });
    assert_eq!(finish(&mut sim, &task), (vec![None], vec![Some(0xEF)]));
}

/// Page 7, "HOLD (/HOLD)": "When /HOLD is brought low, while /CS is low,
/// the DO pin will be at high impedance and signals on the DI and CLK
/// pins will be ignored". That has no model. "When the QE bit of Status
/// Register-2 is set for Quad I/O, the /HOLD pin function is not
/// available".
#[test]
fn a_low_hold_is_not_modelled_and_does_nothing_with_quad_enable_set() {
    let run = |part: Part| {
        let mut sim = Sim::new();
        let master = bench(&mut sim, part);
        sim.drive(master.hold, Drive::Low);
        let task = sim.spawn(move |_| async move { master.ask(&[0x9F], 1).await });
        sim.run_until(Time::from_ms(1)).map(|_| sim.take_result(&task))
    };
    assert_eq!(run(Part::Iq), Ok(Some(vec![Some(0xEF)])));
    assert_eq!(run(Part::Im), Err(Fault::Unmodelled { what: "the W25Q16JV's /HOLD" }));
}

/// What stops a run in which the master does `actions`, if it is a
/// finding: its kind, net and what noticed it.
fn finding_of<F: Future<Output = ()> + Send + 'static>(
    part: Part,
    half: Time,
    actions: impl FnOnce(Master) -> F,
) -> Option<(FindingKind, String, &'static str)> {
    let mut sim = Sim::new();
    let master = Master { half, ..bench(&mut sim, part) };
    let actions = actions(master);
    sim.spawn(move |_| actions);
    match sim.run_until(Time::from_ms(1)) {
        Err(Fault::Finding { kind, net: Some(net), by, .. }) => Some((kind, net, by)),
        Ok(Stop::Deadline) => None,
        other => panic!("unexpected {other:?}"),
    }
}

/// With Quad Enable 0, /HOLD is an input that matters.
#[test]
fn a_floating_hold_is_a_finding_while_quad_enable_is_0() {
    let floating = |part: Part| {
        finding_of(part, HALF, |master| async move {
            master.cx.drive(master.hold, Drive::HighZ);
            master.ask(&[0x9F], 1).await;
        })
    };
    assert_eq!(floating(Part::Iq), None);
    assert_eq!(
        floating(Part::Im),
        Some((FindingKind::FloatingInput, "HOLD".into(), "W25Q16JV /HOLD"))
    );
}

/// A /CS or CLK that stops being driven during an instruction is a
/// finding.
#[test]
fn a_floating_cs_or_clk_during_an_instruction_is_a_finding() {
    let released = |pick: fn(Master) -> DriverId| {
        finding_of(Part::Iq, HALF, move |master| async move {
            master.select().await;
            master.send(&[0x9F]).await;
            master.cx.drive(pick(master), Drive::HighZ);
            master.cx.delay(HALF).await;
        })
    };
    assert_eq!(
        released(|master| master.cs),
        Some((FindingKind::FloatingInput, "CS".into(), "W25Q16JV /CS"))
    );
    assert_eq!(
        released(|master| master.clk),
        Some((FindingKind::FloatingInput, "CLK".into(), "W25Q16JV CLK"))
    );
}

/// Page 61: the clock's high and low times are at least 45% of the period
/// of the highest clock frequency, 133 MHz at 3.0 V to 3.6 V: 3.384 ns.
#[test]
fn a_clock_level_shorter_than_45_percent_of_the_fastest_period_is_a_finding() {
    let clocked = |half: Time| {
        finding_of(Part::Iq, half, |master| async move {
            master.ask(&[0x05], 1).await;
        })
    };
    assert_eq!(clocked(Time::from_ps(3384)), None);
    assert_eq!(
        clocked(Time::from_ps(3383)),
        Some((FindingKind::PulseDuration, "CLK".into(), "W25Q16JV CLK high"))
    );
}

/// Page 61: the "Clock frequency for Read Data instruction (03h)" is 50
/// MHz at most, and its clock high and low times 45% of that period: 9 ns.
#[test]
fn read_data_needs_a_slower_clock_than_the_other_instructions() {
    let read = |half: Time| {
        finding_of(Part::Iq, half, |master| async move {
            master.ask(&[0x03, 0x00, 0x00, 0x00], 1).await;
        })
    };
    assert_eq!(read(ns(9)), None);
    assert_eq!(
        read(ns(8)),
        Some((FindingKind::PulseDuration, "CLK".into(), "W25Q16JV CLK high, Read Data"))
    );
}

/// Page 61: tDVCH, the data in set-up time, is 1 ns.
#[test]
fn di_that_changes_less_than_1_ns_before_the_rising_clock_is_a_finding() {
    let changed = |before: Time| {
        finding_of(Part::Iq, HALF, move |master| async move {
            master.select().await;
            master.cx.delay(HALF - before).await;
            master.cx.drive(master.di, Drive::High);
            master.cx.delay(before).await;
            master.cx.drive(master.clk, Drive::High);
            master.cx.delay(HALF).await;
        })
    };
    assert_eq!(changed(ns(1)), None);
    assert_eq!(
        changed(Time::from_ps(999)),
        Some((FindingKind::SetupTime, "DI".into(), "W25Q16JV DI before CLK↑"))
    );
}

/// Page 61: tSHSL1, the /CS deselect time, is 10 ns.
#[test]
fn cs_high_for_less_than_10_ns_between_instructions_is_a_finding() {
    let deselected = |high: Time| {
        finding_of(Part::Iq, HALF, move |master| async move {
            master.select().await;
            master.send(&[0x05]).await;
            master.cx.drive(master.cs, Drive::High);
            master.cx.delay(high).await;
            master.cx.drive(master.cs, Drive::Low);
            master.cx.delay(HALF).await;
        })
    };
    assert_eq!(deselected(ns(10)), None);
    assert_eq!(
        deselected(ns(9)),
        Some((FindingKind::PulseDuration, "CS".into(), "W25Q16JV /CS high"))
    );
}
