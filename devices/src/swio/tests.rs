//! Tests of the probe against the QingKeV2 Debug Manual V1.0 ("DM"). The chip
//! is a task that holds the wire, or nothing. `microsim-ch32` tests the probe
//! and the terminal with a CH32V003.

use microsim_core::sim::{Sim, Stop};

use super::*;

/// A probe on a wire with nothing else.
fn wired() -> (Sim, Probe, NetId) {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let swio = sim.net_add("SWIO");
    let probe = Probe::new(&mut sim.component_build("probe", None).on(rails), swio);
    (sim, probe, swio)
}

/// Run `script` to its end.
#[track_caller]
fn run<T: Send + 'static>(sim: &mut Sim, script: impl Future<Output = T> + Send + 'static) -> T {
    let task = sim.component_build("bench", None).spawn(|_| script);
    assert_eq!(sim.run_until(Time::from_ms(2)), Ok(Stop::Deadline));
    sim.result_take(&task).expect("the script has finished")
}

/// A chip that lets a header of 9 bits go by, and then holds the wire low for
/// `held` in each bit that is 0 in `value`.
fn chip_add(sim: &mut Sim, swio: NetId, value: u32, held: Time) {
    let rails = sim.rails_add("VCC", "GND");
    let mut chip = sim.component_build("chip", None).on(rails);
    let driver = chip.driver_add(swio, Electrical::PLACEHOLDER);
    chip.spawn(move |cx| async move {
        for bit in 0..41 {
            while cx.level(swio) != Level::Low {
                cx.changed(swio).await;
            }
            if bit >= 9 && value << (bit - 9) >> 31 == 0 {
                cx.drive(driver, Drive::Low);
                cx.delay(held).await;
                cx.drive(driver, Drive::HighZ);
            }
            while cx.level(swio) == Level::Low {
                cx.changed(swio).await;
            }
        }
    });
}

/// DM sections 2.1 and 2.2, with an interface at 8 MHz: a start bit of 1, the
/// address 0x04, a 1 for a write and the data, each with its high bit first. A
/// 1 is low for 1 to 4 periods of 125 ns and a 0 for 6 to 64, both are high for
/// 1 to 16, and a stop bit for 18 at least.
#[test]
fn a_write_is_a_new_packet_of_41_bits() {
    let (mut sim, probe, swio) = wired();
    run(&mut sim, async move {
        probe.stop_send().await;
        probe.write(0x04, 0x8000_1234).await;
        probe.write(0x04, 0).await;
    });
    let history = sim.nets().history(swio);
    let start = history.iter().position(|&(time, _)| time == STOP).unwrap();
    let edges = &history[start..];
    let periods = |from: usize| (edges[from + 1].0 - edges[from].0).as_ps() / 125_000;
    let mut packet = 0_u64;
    for bit in 0..41 {
        assert_eq!(edges[2 * bit].1, Level::Low);
        let is_one = match periods(2 * bit) {
            1..4 => true,
            6..64 => false,
            other => panic!("bit {bit} is low for {other} periods"),
        };
        packet = packet << 1 | u64::from(is_one);
        let high = periods(2 * bit + 1);
        let range = if bit == 40 { 18..100 } else { 1..16 };
        assert!(range.contains(&high), "bit {bit} is high for {high} periods");
    }
    assert_eq!(packet, 0b1_0000_1001 << 32 | 0x8000_1234);
}

/// The chip holds the wire for a 0, for 6 to 64 periods by DM section 2.2.
#[test]
fn a_read_takes_what_the_chip_holds_low_as_zeroes() {
    for held in [Time::from_ns(750), Time::from_ns(7_900)] {
        let (mut sim, probe, swio) = wired();
        chip_add(&mut sim, swio, 0x8123_4567, held);
        let value = run(&mut sim, async move { probe.read(0x04).await });
        assert_eq!(value, Some(0x8123_4567), "{held}");
    }
}

#[test]
fn without_a_chip_a_read_is_all_ones_and_nothing_attaches() {
    let (mut sim, probe, _) = wired();
    let found = run(&mut sim, async move { (probe.read(0x04).await, probe.attach().await) });
    assert_eq!(found, (Some(u32::MAX), false));
}

#[test]
fn without_a_chip_the_core_does_not_answer() {
    let (mut sim, probe, _) = wired();
    let found =
        run(
            &mut sim,
            async move { [probe.halt().await, probe.resume().await, probe.reset().await] },
        );
    assert_eq!(found, [Err(Error::NoAnswer); 3]);
}

/// DM table 3-5: with both halted bits at 0 it goes on.
#[test]
fn a_core_that_does_not_halt_is_an_error_after_100_ms() {
    let (mut sim, probe, swio) = wired();
    let rails = sim.rails_add("VCC", "GND");
    let mut chip = sim.component_build("chip", None).on(rails);
    let driver = chip.driver_add(swio, Electrical::PLACEHOLDER);
    // After the request to halt, every packet is a read, and has only zeroes.
    chip.spawn(move |cx| async move {
        let mut bit = 0;
        loop {
            while cx.level(swio) != Level::Low {
                cx.changed(swio).await;
            }
            if bit >= 41 && bit % 41 >= 9 {
                cx.drive(driver, Drive::Low);
                cx.delay(Time::from_us(1)).await;
                cx.drive(driver, Drive::HighZ);
            }
            while cx.level(swio) == Level::Low {
                cx.changed(swio).await;
            }
            bit += 1;
        }
    });
    let task = sim.component_build("bench", None).spawn(|_| async move { probe.halt().await });
    assert_eq!(sim.run_until(Time::from_ms(99)), Ok(Stop::Deadline));
    assert!(!sim.is_finished(&task));
    assert_eq!(sim.run_until(Time::from_ms(101)), Ok(Stop::Deadline));
    assert_eq!(sim.result_take(&task), Some(Err(Error::TimedOut)));
}

/// No 0 is low for 1 ms.
#[test]
fn a_wire_that_stays_low_gives_no_value() {
    let (mut sim, probe, swio) = wired();
    chip_add(&mut sim, swio, 0, Time::from_ms(1));
    assert_eq!(run(&mut sim, async move { probe.read(0x04).await }), None);
}
