//! A board in a simulation, with no chip on it: an oscillator, a counter and an
//! LED.
//!
//! The oscillator and the counter are tasks: `async` code that waits for a
//! time or for a net to change. The LED is a device: the simulation polls it
//! whenever the net it watches changes. After a run, the nets have kept every
//! level they had, which is written out as VCD. Then a probe shorts the clock,
//! and the run stops with a fault.
//!
//! Run it with `cargo run -p microsim-core --example sim`.

#![expect(clippy::print_stdout, reason = "an example is a frontend, which prints what it shows")]

use microsim_core::sim::net::Resistances;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Device, DeviceCx, Sim, TaskCx, Time};
use microsim_core::vcd;

/// The LED: it notes each time it lights up.
struct Led {
    net: NetId,
    lit: bool,
    lit_at: Vec<Time>,
}

impl Device for Led {
    /// Polled when its net changes, and maybe for no reason, which must be
    /// harmless.
    fn poll(&mut self, cx: &mut DeviceCx) {
        let lit = cx.nets.level(self.net) == Level::High;
        if lit && !self.lit {
            self.lit_at.push(cx.time);
        }
        self.lit = lit;
    }
}

/// Wait for a rising edge of `net`.
async fn rising(cx: &TaskCx, net: NetId) {
    loop {
        cx.changed(net).await;
        if cx.level(net) == Level::High {
            return;
        }
    }
}

fn main() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let clk = sim.add_net("CLK");
    let q = [sim.add_net("Q0"), sim.add_net("Q1")];

    // U1: a 1 kHz oscillator on CLK.
    let mut u1 = sim.build_component("U1", Some("oscillator")).on(rails);
    let out = u1.add_driver(clk, Resistances::PLACEHOLDER);
    u1.spawn(move |cx| async move {
        loop {
            cx.drive(out, Drive::Low);
            cx.delay(Time::from_us(500)).await;
            cx.drive(out, Drive::High);
            cx.delay(Time::from_us(500)).await;
        }
    });

    // U2: a two-bit counter of the rising edges of CLK, on Q0 and Q1.
    let mut u2 = sim.build_component("U2", Some("counter")).on(rails);
    let outs = q.map(|net| u2.add_driver(net, Resistances::PLACEHOLDER));
    u2.spawn(move |cx| async move {
        let mut count = 0;
        loop {
            for (bit, &out) in outs.iter().enumerate() {
                let high = count >> bit & 1 == 1;
                cx.drive(out, if high { Drive::High } else { Drive::Low });
            }
            rising(&cx, clk).await;
            count = (count + 1) % 4;
        }
    });

    // D1: an LED on Q1.
    let led = Led { net: q[1], lit: false, lit_at: Vec::new() };
    let d1 = sim.build_component("D1", Some("LED")).on(rails).add(led);
    sim.watch(q[1], d1.device());

    let stop = sim.run_until(Time::from_ms(6)).expect("the board has no fault");
    println!("the run stopped: {stop:?}");
    for time in &sim.get(d1).lit_at {
        println!("{time}: D1 lights up");
    }
    let mut waves = String::new();
    vcd::write_all(&mut waves, sim.nets(), sim.now()).expect("a string takes it");
    println!("\n{waves}");

    // TP1: a probe that pulls CLK low at 12 ms, with the oscillator, which
    // drives it high against the probe at 12.5 ms.
    let probe = sim
        .build_component("TP1", Some("probe"))
        .on(rails)
        .add_driver(clk, Resistances::PLACEHOLDER);
    sim.schedule_drive(probe, Drive::Low, Time::from_ms(12));
    let fault = sim.run_until(Time::from_ms(20)).expect_err("the probe shorts CLK");
    println!("the run stopped with a fault: {fault}");
}
