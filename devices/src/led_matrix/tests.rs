//! Tests of the monitor of an LED matrix, on nets that a script drives.

use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Frequency;

use super::{LedMatrix, Light, Undecided};

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// Two anodes and two cathodes, with a driver on each, which starts out
/// lighting nothing.
struct Bench {
    sim: Sim,
    nets: [NetId; 4],
    drivers: [DriverId; 4],
}

const A0: usize = 0;
const A1: usize = 1;
const K0: usize = 2;
const K1: usize = 3;

impl Bench {
    fn new() -> Bench {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 5.0);
        let nets = ["A0", "A1", "K0", "K1"].map(|name| sim.net_add(name));
        let mut bench = sim.component_build("bench", None).on(rails);
        let drivers = nets.map(|net| bench.driver_add(net, Electrical::PLACEHOLDER));
        let mut bench = Bench { sim, nets, drivers };
        for (pin, drive) in [(A0, Drive::Low), (A1, Drive::Low)] {
            bench.drive(pin, drive);
        }
        bench
    }

    fn drive(&mut self, pin: usize, drive: Drive) {
        self.sim.drive(self.drivers[pin], drive);
    }

    fn run(&mut self, span: Time) {
        self.sim.run_until(self.sim.now() + span).unwrap();
    }

    fn matrix(&self) -> LedMatrix {
        let [a0, a1, k0, k1] = self.nets;
        LedMatrix::new([a0, a1], [k0, k1])
    }

    /// Light the row `anode` for 10 us, with the first cathode low for the
    /// first `k0` us and the second for `k1` us.
    fn row(&mut self, anode: usize, k0: u64, k1: u64) {
        self.drive(anode, Drive::High);
        for now in 0..10 {
            for (pin, low) in [(K0, k0), (K1, k1)] {
                self.drive(pin, if now < low { Drive::Low } else { Drive::HighZ });
            }
            self.run(us(1));
        }
        self.drive(anode, Drive::Low);
    }
}

#[test]
fn an_led_is_lit_while_its_anode_is_high_and_its_cathode_low() {
    let mut bench = Bench::new();
    bench.row(A0, 3, 5);
    bench.row(A1, 0, 10);
    let light = bench.matrix().light(&bench.sim, Time::ZERO..us(20)).unwrap();
    let lit = [(0, 0), (0, 1), (1, 0), (1, 1)].map(|(anode, cathode)| light.lit(anode, cathode));
    assert_eq!(lit, [us(3), us(5), us(0), us(10)]);
    assert!((light.duty(0, 0) - 0.15).abs() < 1e-12);
    assert_eq!(light.window(), Time::ZERO..us(20));
}

#[test]
fn only_what_is_in_the_window_counts() {
    let mut bench = Bench::new();
    bench.row(A0, 6, 10);
    let light = bench.matrix().light(&bench.sim, us(4)..us(8)).unwrap();
    assert_eq!((light.lit(0, 0), light.lit(0, 1)), (us(2), us(4)));
    assert_eq!(light.duty(0, 1), 1.0);
    let light = bench.matrix().light(&bench.sim, us(4)..us(4)).unwrap();
    assert_eq!((light.lit(0, 1), light.duty(0, 1)), (us(0), 0.0));
}

#[test]
fn a_frame_lasts_from_one_turn_of_a_row_to_its_next() {
    let mut bench = Bench::new();
    // In the middle of the first turn the window begins, and the last picture
    // is not whole.
    for k0 in [9, 1, 2, 3] {
        bench.row(A0, k0, 0);
        bench.row(A1, 0, k0);
    }
    let window = us(5)..bench.sim.now();
    let frames = bench.matrix().frames(&bench.sim, bench.nets[A0], window).unwrap();
    let lit: Vec<_> =
        frames.iter().map(|frame| (frame.window(), frame.lit(0, 0), frame.lit(1, 1))).collect();
    assert_eq!(lit, [(us(20)..us(40), us(1), us(1)), (us(40)..us(60), us(2), us(2))]);
}

#[test]
fn a_turn_that_starts_with_the_window_starts_a_frame() {
    let mut bench = Bench::new();
    for _ in 0..3 {
        bench.row(A0, 1, 0);
        bench.row(A1, 1, 0);
    }
    let frames = bench.matrix().frames(&bench.sim, bench.nets[A0], us(20)..us(60)).unwrap();
    assert_eq!(frames.iter().map(Light::window).collect::<Vec<_>>(), [us(20)..us(40)]);
}

/// The rows may be the cathodes.
#[test]
fn a_row_that_is_a_cathode_has_its_turn_while_it_is_low() {
    let mut bench = Bench::new();
    bench.drive(A1, Drive::High);
    for _ in 0..2 {
        bench.drive(K0, Drive::High);
        bench.run(us(2));
        bench.drive(K0, Drive::Low);
        bench.run(us(3));
    }
    let window = Time::ZERO..us(10);
    let frames = bench.matrix().frames(&bench.sim, bench.nets[K0], window).unwrap();
    assert_eq!(frames.len(), 1);
    assert_eq!((frames[0].window(), frames[0].lit(1, 0)), (us(2)..us(7), us(3)));
}

#[test]
fn a_level_nobody_knows_is_an_error_only_where_it_decides() {
    let mut bench = Bench::new();
    // Its row is off, so no LED is lit whatever the cathode is at.
    bench.drive(K0, Drive::Unknown);
    bench.run(us(2));
    let matrix = bench.matrix();
    assert!(matrix.light(&bench.sim, Time::ZERO..us(2)).is_ok());
    bench.drive(A1, Drive::High);
    bench.run(us(2));
    let error = matrix.light(&bench.sim, Time::ZERO..us(4)).unwrap_err();
    assert_eq!(error, Undecided { net: "K0".into(), time: us(2) });
    assert_eq!(
        error.to_string(),
        "nobody knows the level of K0 at 2 µs, which decides if an LED is lit"
    );
    bench.drive(K0, Drive::Low);
    bench.drive(A1, Drive::Unknown);
    bench.run(us(2));
    let error = matrix.light(&bench.sim, us(4)..us(6)).unwrap_err();
    assert_eq!(error, Undecided { net: "A1".into(), time: us(4) });
    let error = matrix.frames(&bench.sim, bench.nets[A1], Time::ZERO..us(6)).unwrap_err();
    assert_eq!(error, Undecided { net: "A1".into(), time: us(4) });
}

/// PWM from a timer may be a clock on its net.
#[test]
fn a_clock_on_a_cathode_lights_an_led_for_half_the_time() {
    use microsim_core::sim::net::Square;
    let mut bench = Bench::new();
    bench.drive(A0, Drive::High);
    bench.drive(K0, Drive::Clock(Square::new(Frequency::from_khz(500), Time::ZERO)));
    bench.run(us(20));
    let light = bench.matrix().light(&bench.sim, Time::ZERO..us(20)).unwrap();
    assert_eq!(light.lit(0, 0), us(10));
}

#[test]
#[should_panic(expected = "a window ends at 2 µs, but the simulation is at 1 µs")]
fn a_window_in_the_future_is_refused() {
    let mut bench = Bench::new();
    bench.run(us(1));
    let _ = bench.matrix().light(&bench.sim, Time::ZERO..us(2));
}

#[test]
#[should_panic(expected = "VCC is not a net of the matrix")]
fn a_row_that_the_matrix_does_not_have_is_refused() {
    let mut bench = Bench::new();
    bench.run(us(1));
    let vcc = bench.sim.supply_add("VCC", "GND", 5.0).vcc;
    let _ = bench.matrix().frames(&bench.sim, vcc, Time::ZERO..us(1));
}
