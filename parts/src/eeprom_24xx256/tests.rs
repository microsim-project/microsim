//! Tests cite Microchip's 24AA256/24LC256/24FC256 data sheet,
//! DS20001203W.

use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::sim::{Sim, Stop, Task, TaskCx, Time};
use microsim_core::{Fault, FindingKind};

use super::{Eeprom, PAGE, Pins, SIZE, Timing, add};

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// A quarter of the period of SCL, unless a test says otherwise: 100 kHz,
/// well within every limit of table 1-2.
const QUARTER: Time = Time::from_ps(2_500_000);

/// The byte at each address of the memory the benches start with.
fn image_byte(address: usize) -> u8 {
    (address * 7 + 3) as u8
}

/// A bench that stands in for a microcontroller: the controller of the
/// bus, with open-drain outputs on SCL and SDA.
#[derive(Clone, Copy)]
struct Controller {
    cx: TaskCx,
    scl: DriverId,
    sda: DriverId,
    sda_net: NetId,
    wp: DriverId,
    quarter: Time,
}

/// The nets of a bench.
struct Bench {
    controller: Controller,
    eeprom: Eeprom,
    pins: Pins,
    a0: DriverId,
}

/// One 24LC256 with pull-ups on SCL and SDA, A2 to A0 and WP low, and a
/// controller that leaves the bus idle.
fn bench(sim: &mut Sim) -> Bench {
    let mut net = |name: &str| sim.add_net(name);
    let pins = Pins {
        a0: net("A0"),
        a1: net("A1"),
        a2: net("A2"),
        scl: net("SCL"),
        sda: net("SDA"),
        wp: net("WP"),
    };
    let memory = (0..SIZE).map(image_byte).collect();
    let eeprom = add(sim, pins, Timing::VCC_2V5, memory);
    for net in [pins.scl, pins.sda] {
        let pull_up = sim.add_driver(net);
        sim.drive(pull_up, Drive::PullUp);
    }
    let mut low = |net| {
        let driver = sim.add_driver(net);
        sim.drive(driver, Drive::Low);
        driver
    };
    let (a0, wp) = (low(pins.a0), low(pins.wp));
    low(pins.a1);
    low(pins.a2);
    let controller = Controller {
        cx: sim.cx(),
        scl: sim.add_driver(pins.scl),
        sda: sim.add_driver(pins.sda),
        sda_net: pins.sda,
        wp,
        quarter: QUARTER,
    };
    Bench { controller, eeprom, pins, a0 }
}

/// Drive an open-drain output: low, or let the pull-up have it.
fn open_drain(high: bool) -> Drive {
    if high { Drive::HighZ } else { Drive::Low }
}

impl Controller {
    async fn wait(self) {
        self.cx.delay(self.quarter).await;
    }

    fn scl(self, high: bool) {
        self.cx.drive(self.scl, open_drain(high));
    }

    fn sda(self, high: bool) {
        self.cx.drive(self.sda, open_drain(high));
    }

    /// A START, or a repeated START from the end of a byte.
    async fn start(self) {
        self.sda(true);
        self.wait().await;
        self.scl(true);
        self.wait().await;
        self.sda(false);
        self.wait().await;
        self.scl(false);
        self.wait().await;
    }

    async fn stop(self) {
        self.sda(false);
        self.wait().await;
        self.scl(true);
        self.wait().await;
        self.sda(true);
        self.wait().await;
    }

    /// One clock with `bit` on SDA. Returns the level of SDA in the middle
    /// of the clock's high time.
    async fn clock(self, bit: bool) -> Level {
        self.sda(bit);
        self.wait().await;
        self.scl(true);
        self.wait().await;
        let level = self.cx.level(self.sda_net);
        self.wait().await;
        self.scl(false);
        self.wait().await;
        level
    }

    /// Send a byte. Returns whether the target acknowledged it.
    async fn send(self, byte: u8) -> bool {
        for bit in (0..8).rev() {
            self.clock(byte >> bit & 1 != 0).await;
        }
        self.clock(true).await == Level::Low
    }

    /// Take a byte, and acknowledge it or not.
    async fn receive(self, acknowledge: bool) -> u8 {
        let mut byte = 0;
        for _ in 0..8 {
            let bit = self.clock(true).await.bit().expect("SDA is 0 or 1");
            byte = byte << 1 | u8::from(bit);
        }
        self.clock(!acknowledge).await;
        byte
    }

    /// Take `count` bytes, acknowledging all but the last, then STOP.
    async fn receive_all(self, count: usize) -> Vec<u8> {
        let mut bytes = Vec::new();
        for left in (0..count).rev() {
            bytes.push(self.receive(left > 0).await);
        }
        self.stop().await;
        bytes
    }

    /// A write of `data` from `address`, to its STOP. Returns whether the
    /// target acknowledged every byte.
    async fn write(self, address: u16, data: &[u8]) -> bool {
        self.start().await;
        let [high, low] = address.to_be_bytes();
        let mut acknowledged = true;
        for byte in [0xA0, high, low].iter().chain(data) {
            acknowledged &= self.send(*byte).await;
        }
        self.stop().await;
        acknowledged
    }

    /// A random read of `count` bytes from `address`: section 8.2, and
    /// section 8.3 for more than one byte.
    async fn read(self, address: u16, count: usize) -> Vec<u8> {
        self.start().await;
        let [high, low] = address.to_be_bytes();
        for byte in [0xA0, high, low] {
            assert!(self.send(byte).await, "the target acknowledges {byte:#04x}");
        }
        self.start().await;
        assert!(self.send(0xA1).await, "the target acknowledges the read");
        self.receive_all(count).await
    }

    /// A current address read of `count` bytes (section 8.1).
    async fn read_current(self, count: usize) -> Vec<u8> {
        self.start().await;
        assert!(self.send(0xA1).await, "the target acknowledges the read");
        self.receive_all(count).await
    }

    /// A control byte for a write on its own, then STOP: whether the
    /// target acknowledges it (section 7.0).
    async fn poll(self) -> bool {
        self.start().await;
        let acknowledged = self.send(0xA0).await;
        self.stop().await;
        acknowledged
    }
}

/// Run the simulation until the bench is done and return its result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>) -> T {
    assert_eq!(sim.run_until(Time::from_ms(50)), Ok(Stop::Deadline));
    sim.take_result(task).expect("the bench is done")
}

/// The run of a bench that stops with a fault.
fn fault_of<F: Future<Output = ()> + Send + 'static>(
    bench_task: impl FnOnce(Controller) -> F,
) -> Fault {
    let mut sim = Sim::new();
    let controller = bench(&mut sim).controller;
    sim.spawn(move |_| bench_task(controller));
    sim.run_until(Time::from_ms(50)).expect_err("the run stops with a fault")
}

/// What the findings of a run were, by kind and what noticed them.
fn findings(sim: &Sim) -> Vec<(FindingKind, &'static str)> {
    sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect()
}

/// Section 8.2: after a write of the word address, a START and the control
/// byte with R/W set, the chip "will then issue an Acknowledge and
/// transmit the 8-bit data word".
#[test]
fn a_random_read_sends_the_addressed_byte() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim).controller;
    let task = sim.spawn(move |_| controller.read(0x1234, 1));
    assert_eq!(finish(&mut sim, &task), [image_byte(0x1234)]);
    assert_eq!(findings(&sim), []);
}

/// Section 8.3: an acknowledge "directs the 24XX256 to transmit the next
/// sequentially addressed 8-bit word".
#[test]
fn a_sequential_read_sends_the_bytes_that_follow() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim).controller;
    let task = sim.spawn(move |_| controller.read(0x0100, 4));
    let expected: Vec<_> = (0x100..0x104).map(image_byte).collect();
    assert_eq!(finish(&mut sim, &task), expected);
}

/// Section 8.3: "The internal Address Pointer will automatically roll over
/// from address 7FFF to address 0000".
#[test]
fn a_sequential_read_rolls_over_from_the_last_address_to_the_first() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim).controller;
    let task = sim.spawn(move |_| controller.read(0x7FFE, 3));
    assert_eq!(finish(&mut sim, &task), [image_byte(0x7FFE), image_byte(0x7FFF), image_byte(0)]);
}

/// Section 8.1: "if the previous read access was to address n", the
/// "next current address read operation would access data from address
/// n + 1".
#[test]
fn a_current_address_read_follows_the_last_byte_read() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim).controller;
    let task = sim.spawn(move |_| async move {
        controller.read(0x0040, 2).await;
        controller.read_current(2).await
    });
    assert_eq!(finish(&mut sim, &task), [image_byte(0x42), image_byte(0x43)]);
}

/// Section 5.0: "Because only A14…A0 are used, the upper address bits are
/// a 'don't care'".
#[test]
fn the_top_bit_of_the_address_is_ignored() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim).controller;
    let task = sim.spawn(move |_| controller.read(0x8000 | 0x0123, 1));
    assert_eq!(finish(&mut sim, &task), [image_byte(0x0123)]);
}

/// Section 5.0: "The Chip Select bits in the control byte must correspond
/// to the logic levels on the corresponding A2, A1 and A0 pins for the
/// device to respond."
#[test]
fn the_chip_answers_only_to_the_levels_of_its_address_pins() {
    let mut sim = Sim::new();
    let Bench { controller, a0, .. } = bench(&mut sim);
    sim.drive(a0, Drive::High);
    let task = sim.spawn(move |_| async move {
        let mut answers = Vec::new();
        for control in [0xA0, 0xA2, 0xA4, 0xB2] {
            controller.start().await;
            answers.push(controller.send(control).await);
            controller.stop().await;
        }
        answers
    });
    assert_eq!(finish(&mut sim, &task), [false, true, false, false]);
}

/// Section 2.1: the address pins "must be connected to either VCC or
/// VSS". One left open is a finding when the chip compares a control byte
/// with it.
#[test]
fn an_open_address_pin_is_a_finding() {
    let mut sim = Sim::new();
    sim.allow(FindingKind::FloatingInput);
    let Bench { controller, a0, .. } = bench(&mut sim);
    sim.drive(a0, Drive::HighZ);
    sim.spawn(move |_| async move {
        controller.poll().await;
    });
    sim.run_until(us(200)).unwrap();
    assert_eq!(findings(&sim), [(FindingKind::FloatingInput, "24XX256 A0")]);
}

/// Section 6.1: a byte write is the control byte, the address high and low
/// bytes and the data, after which the "Stop condition. This initiates the
/// internal write cycle".
#[test]
fn a_byte_write_stores_the_byte() {
    let mut sim = Sim::new();
    let Bench { controller, eeprom, .. } = bench(&mut sim);
    let task = sim.spawn(move |_| async move {
        let acknowledged = controller.write(0x0200, &[0x5A]).await;
        controller.cx.delay(Time::from_ms(5)).await;
        (acknowledged, controller.read(0x01FF, 3).await)
    });
    let (acknowledged, read) = finish(&mut sim, &task);
    assert!(acknowledged);
    assert_eq!(read, [image_byte(0x1FF), 0x5A, image_byte(0x201)]);
    assert_eq!(eeprom.memory(&mut sim)[0x200], 0x5A);
}

/// Section 6.1: "After a byte write command, the internal address counter
/// will point to the address location following the one that was just
/// written."
#[test]
fn after_a_byte_write_a_current_address_read_sends_the_next_byte() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim).controller;
    let task = sim.spawn(move |_| async move {
        controller.write(0x0200, &[0x5A]).await;
        controller.cx.delay(Time::from_ms(5)).await;
        controller.read_current(1).await
    });
    assert_eq!(finish(&mut sim, &task), [image_byte(0x201)]);
}

/// Section 6.2: the "six lower Address Pointer bits" increment, and a page
/// write that "attempts to write across a physical page boundary" wraps
/// "to the beginning of the current page".
#[test]
fn a_page_write_wraps_to_the_start_of_its_page() {
    let mut sim = Sim::new();
    let Bench { controller, eeprom, .. } = bench(&mut sim);
    sim.spawn(move |_| async move {
        controller.write(0x007E, &[1, 2, 3, 4]).await;
    });
    sim.run_until(Time::from_ms(10)).unwrap();
    let memory = eeprom.memory(&mut sim);
    assert_eq!(memory[0x7E..0x80], [1, 2]);
    assert_eq!(memory[0x40..0x42], [3, 4]);
    assert_eq!(memory[0x80], image_byte(0x80));
}

/// Section 6.2: if the controller sends "more than 64 bytes prior to
/// generating the Stop condition, the address counter will roll over and
/// the previously received data will be overwritten".
#[test]
fn a_page_write_of_more_than_a_page_keeps_the_last_bytes() {
    let mut sim = Sim::new();
    let Bench { controller, eeprom, .. } = bench(&mut sim);
    let data: Vec<u8> = (0..PAGE as u8 + 2).collect();
    sim.spawn(move |_| async move {
        controller.write(0x0100, &data).await;
    });
    sim.run_until(Time::from_ms(10)).unwrap();
    let memory = eeprom.memory(&mut sim);
    let mut expected: Vec<u8> = (0..PAGE as u8).collect();
    expected[..2].copy_from_slice(&[PAGE as u8, PAGE as u8 + 1]);
    assert_eq!(memory[0x100..0x140], expected);
}

/// Section 7.0: "Since the device will not acknowledge during a write
/// cycle, this can be used to determine when the cycle is complete".
/// Table 1-2, parameter 17: TWC is 5 ms at most, which the model takes.
#[test]
fn the_chip_does_not_acknowledge_until_the_write_cycle_is_over() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim).controller;
    let task = sim.spawn(move |cx| async move {
        controller.write(0x0000, &[0xAA]).await;
        let stop = cx.now() - QUARTER;
        let mut polls = 0;
        while !controller.poll().await {
            polls += 1;
        }
        (polls, cx.now() - stop)
    });
    let (polls, waited) = finish(&mut sim, &task);
    assert!(polls > 1);
    assert!(waited >= Time::from_ms(5));
    // A poll takes 22 quarters of SCL: its last is the first after the
    // cycle.
    assert!(waited < Time::from_ms(5) + QUARTER * 22 * 2);
}

/// Section 6.3: with WP high, the chip "will acknowledge the command but
/// no write cycle will occur, no data will be written, and the device will
/// immediately accept a new command".
#[test]
fn a_write_while_write_protected_writes_nothing_and_leaves_the_chip_ready() {
    let mut sim = Sim::new();
    let Bench { controller, eeprom, .. } = bench(&mut sim);
    sim.drive(controller.wp, Drive::High);
    let task = sim.spawn(move |_| async move {
        let acknowledged = controller.write(0x0300, &[0x11, 0x22]).await;
        (acknowledged, controller.poll().await)
    });
    assert_eq!(finish(&mut sim, &task), (true, true));
    assert_eq!(eeprom.memory(&mut sim)[0x300], image_byte(0x300));
}

/// Section 6.3: "The WP pin is sampled at the Stop bit for every write
/// command". Table 1-2, parameter 11: TSU:WP is 600 ns at VCC of 2.5 V and
/// above.
#[test]
fn write_protect_is_sampled_at_the_stop_and_must_be_set_up_before_it() {
    let mut sim = Sim::new();
    sim.allow(FindingKind::SetupTime);
    let Bench { controller, eeprom, pins, .. } = bench(&mut sim);
    sim.spawn(move |cx| async move {
        controller.start().await;
        for byte in [0xA0, 0x03, 0x00, 0x77] {
            controller.send(byte).await;
        }
        controller.sda(false);
        controller.wait().await;
        controller.scl(true);
        controller.wait().await;
        cx.drive(controller.wp, Drive::High);
        cx.delay(Time::from_ns(599)).await;
        controller.sda(true);
    });
    sim.run_until(Time::from_ms(10)).unwrap();
    assert_eq!(eeprom.memory(&mut sim)[0x300], image_byte(0x300));
    let found: Vec<_> = sim.findings().iter().map(|finding| (finding.kind, finding.net)).collect();
    assert_eq!(found, [(FindingKind::SetupTime, pins.wp)]);
}

/// Table 1-2, parameter 13: TAA, output valid from clock, is 900 ns at
/// most at VCC of 2.5 V and above. The chip's acknowledge follows the
/// falling edge of SCL by that.
#[test]
fn the_chip_drives_sda_after_the_output_delay() {
    let mut sim = Sim::new();
    let Bench { controller, pins, .. } = bench(&mut sim);
    let task = sim.spawn(move |cx| async move {
        controller.start().await;
        for bit in (1..8).rev() {
            controller.clock(0xA0 >> bit & 1 != 0).await;
        }
        // The eighth bit, R/W, is 0. The controller lets go of SDA as SCL
        // falls at its end.
        controller.sda(false);
        controller.wait().await;
        controller.scl(true);
        controller.wait().await;
        controller.wait().await;
        controller.scl(false);
        controller.sda(true);
        cx.now()
    });
    let fell = finish(&mut sim, &task);
    let history = sim.nets().history(pins.sda).to_vec();
    assert!(
        history
            .windows(2)
            .any(|pair| pair == [(fell, Level::High), (fell + Time::from_ns(900), Level::Low)]),
        "{history:?}"
    );
}

/// Table 1-2, parameters 1 to 3: at VCC of 2.5 V and above, SCL runs at
/// 400 kHz at most, and is high for 600 ns and low for 1300 ns at least.
#[test]
fn a_clock_too_fast_for_the_chip_is_a_finding() {
    let mut sim = Sim::new();
    sim.allow(FindingKind::PulseDuration);
    sim.allow(FindingKind::SetupTime);
    let controller = Controller { quarter: Time::from_ns(500), ..bench(&mut sim).controller };
    sim.spawn(move |_| async move {
        controller.poll().await;
    });
    sim.run_until(us(100)).unwrap();
    let found = findings(&sim);
    for by in ["24XX256 FCLK, SCL period", "24XX256 TLOW, SCL low"] {
        assert!(found.contains(&(FindingKind::PulseDuration, by)), "{by} in {found:?}");
    }
    assert!(!found.contains(&(FindingKind::PulseDuration, "24XX256 THIGH, SCL high")));
}

/// Table 1-2, parameter 9: TSU:DAT, from SDA to SCL rising, is 100 ns at
/// least at VCC of 2.5 V and above.
#[test]
fn data_that_changes_too_close_to_the_clock_is_a_finding() {
    let mut sim = Sim::new();
    sim.allow(FindingKind::SetupTime);
    let controller = bench(&mut sim).controller;
    sim.spawn(move |cx| async move {
        controller.start().await;
        controller.wait().await;
        controller.sda(true);
        cx.delay(Time::from_ns(99)).await;
        controller.scl(true);
    });
    sim.run_until(us(100)).unwrap();
    assert_eq!(findings(&sim), [(FindingKind::SetupTime, "24XX256 TSU:DAT, SDA to SCL rising")]);
}

/// Table 1-2, parameter 6: THD:STA, from a START to SCL falling, is
/// 600 ns at least at VCC of 2.5 V and above.
#[test]
fn a_start_held_too_briefly_is_a_finding() {
    let mut sim = Sim::new();
    sim.allow(FindingKind::SetupTime);
    let controller = bench(&mut sim).controller;
    sim.spawn(move |cx| async move {
        controller.wait().await;
        controller.sda(false);
        cx.delay(Time::from_ns(599)).await;
        controller.scl(false);
    });
    sim.run_until(us(100)).unwrap();
    let by = "24XX256 THD:STA, START to SCL falling";
    assert_eq!(findings(&sim), [(FindingKind::SetupTime, by)]);
}

/// Table 1-2, parameter 14: TBUF, the time the bus must be free before a
/// new transmission, is 1300 ns at least at VCC of 2.5 V and above.
#[test]
fn a_start_too_soon_after_a_stop_is_a_finding() {
    let mut sim = Sim::new();
    sim.allow(FindingKind::SetupTime);
    let controller = bench(&mut sim).controller;
    sim.spawn(move |cx| async move {
        controller.start().await;
        controller.sda(false);
        controller.wait().await;
        controller.scl(true);
        controller.wait().await;
        controller.sda(true);
        cx.delay(Time::from_ns(1299)).await;
        controller.sda(false);
    });
    sim.run_until(us(100)).unwrap();
    assert_eq!(findings(&sim), [(FindingKind::SetupTime, "24XX256 TBUF, STOP to START")]);
}

/// Section 8.1 gives the address counter as that of the last word
/// accessed, and no value before any.
#[test]
fn a_read_before_the_address_counter_is_set_is_undefined() {
    let fault = fault_of(|controller| async move {
        controller.read_current(1).await;
    });
    assert!(matches!(fault, Fault::Undefined { what } if what.contains("address counter")));
}

/// Section 6.0 starts a write cycle with a STOP after the data, and
/// section 8.2 ends a write with a START only after the address.
#[test]
fn data_followed_by_a_start_is_undefined() {
    let fault = fault_of(|controller| async move {
        controller.start().await;
        for byte in [0xA0, 0x00, 0x10, 0x99] {
            controller.send(byte).await;
        }
        controller.start().await;
    });
    assert!(matches!(fault, Fault::Undefined { what } if what.contains("ended by a START")));
}

/// Section 7.0: the controller polls with "a Start condition, followed by
/// the control byte for a write command", and sends "the Start bit and
/// control byte" again until the chip acknowledges, ending each with a
/// STOP as figure 7-1 does.
#[test]
fn a_poll_with_a_stop_after_the_control_byte_writes_nothing() {
    let mut sim = Sim::new();
    let Bench { controller, eeprom, .. } = bench(&mut sim);
    let task = sim.spawn(move |_| controller.poll());
    assert!(finish(&mut sim, &task));
    let memory = eeprom.memory(&mut sim);
    assert!(memory.iter().enumerate().all(|(address, &byte)| byte == image_byte(address)));
}
