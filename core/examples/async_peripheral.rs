//! A peripheral written as `async` code: a timer that toggles a pin.
//!
//! An async peripheral is two things. Its registers are a plain struct that
//! implements `MemoryMapped` and `Registers`, for what an access does. One
//! `async` function does what happens over time: it waits for cycles of the
//! chip's clock and for register writes, and drives the pin. `Async` puts the
//! two together as a `Peripheral`.
//!
//! Here the chip's script starts the timer, reads how often it has run out,
//! stops it, and reads that again.
//!
//! Run it with `cargo run -p microsim-core --example async_peripheral`.

#![expect(clippy::print_stdout, reason = "an example is a frontend, which prints what it shows")]

#[path = "support/script.rs"]
mod script;

use microsim_core::chip::Standalone;
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{AddressMap, BusCx, MemoryMapped, Peripherals, Size};
use microsim_core::sim::net::Resistances;
use microsim_core::sim::net::{Drive, DriverId};
use microsim_core::sim::{Builder, Time, first};
use script::{Config, Op, Pins, Script};

/// Where the timer is on the bus.
const TIMER: u32 = 0x4000_1000;
/// Bit 0 starts the timer, and clearing it stops it.
const CTRL: u32 = 0x0;
/// The number of cycles after which the timer runs out and toggles its pin.
const LOAD: u32 = 0x4;
/// How often the timer has run out. Read only.
const COUNT: u32 = 0x8;

/// The timer's registers.
#[derive(Clone)]
struct Timer {
    /// Its driver on its pin.
    out: DriverId,
    enabled: bool,
    load: u32,
    count: u32,
}

impl MemoryMapped for Timer {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        match addr - TIMER {
            CTRL => Ok(u32::from(self.enabled)),
            LOAD => Ok(self.load),
            COUNT => Ok(self.count),
            offset => Err(PeripheralFault::NoModel { register: None, offset }),
        }
    }

    /// A write only changes the registers. The function wakes for it.
    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match addr - TIMER {
            CTRL => self.enabled = value & 1 == 1,
            LOAD => self.load = value,
            offset => return Err(PeripheralFault::NoModel { register: None, offset }),
        }
        Ok(())
    }
}

impl Registers for Timer {}

/// What the timer does over time. A write to any register starts the period
/// again.
async fn run(cx: Cx<Timer>) {
    let out = cx.regs(|timer| timer.out);
    let mut high = false;
    loop {
        let (enabled, load) = cx.regs(|timer| (timer.enabled, timer.load));
        if !enabled || load == 0 {
            cx.written().await;
            continue;
        }
        // Whichever comes first: the end of the period, or a write.
        let (which, ()) = first([cx.clocks(u64::from(load)), cx.written()]).await;
        if which == 0 {
            high = !high;
            cx.drive(out, if high { Drive::High } else { Drive::Low });
            cx.regs(|timer| timer.count += 1);
        }
    }
}

fn main() {
    let ops = vec![
        Op::Write(TIMER + LOAD, 100),
        Op::Write(TIMER + CTRL, 1),
        Op::Wait(450),
        Op::Read(TIMER + COUNT),
        Op::Write(TIMER + CTRL, 0),
        Op::Wait(300),
        Op::Read(TIMER + COUNT),
    ];
    let peripherals = Box::new(|b: &mut Builder| {
        let net = b.add_net("OUT");
        let out = b.add_driver(net, Resistances::PLACEHOLDER);
        let mut peripherals = Peripherals::new();
        let timer = Timer { out, enabled: false, load: 0, count: 0 };
        let timer = peripherals.push("TIMER", Async::new(timer, run));
        let mut map = AddressMap::new();
        map.claim(TIMER, TIMER + 0xff, timer);
        (peripherals, map, Pins::from([("OUT".to_owned(), net)]))
    });
    let config = Config { hz: 1_000_000, ops, peripherals };
    let mut chip = Standalone::<Script>::new(config).expect("the chip builds");

    let stop = chip.run_until(Time::from_ms(1)).expect("the run has no fault");
    println!("the run stopped: {stop:?}");
    for (cycle, count) in &chip.cpu.reads {
        println!("cycle {cycle}: the timer has run out {count} times");
    }
    let out = chip.pin("OUT").expect("the chip has the pin");
    for &(time, level) in chip.nets().history(out) {
        println!("{time}: OUT is {level:?}");
    }
}
