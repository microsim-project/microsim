//! A peripheral written as a state machine: a port of four output pins.
//!
//! A peripheral with nothing to do over time is its registers alone. It
//! implements `MemoryMapped` for what an access does and `Peripheral` for the
//! rest. Here the chip's script writes the port, reads it back, and then
//! touches an offset the port has no register at, which faults.
//!
//! Run it with `cargo run -p microsim-core --example peripheral`.

#![expect(clippy::print_stdout, reason = "an example is a frontend, which prints what it shows")]

#[path = "support/script.rs"]
mod script;

use microsim_core::chip::Standalone;
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::{
    AddressMap, BusCx, MemoryMapped, Peripheral, Peripherals, Reset, Size,
};
use microsim_core::sim::net::Resistances;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::sim::{Builder, Time};
use script::{Config, Op, Pins, Script};

/// Where the port is on the bus.
const PORT: u32 = 0x4000_0000;
/// Writing it drives the pins, one bit each.
const OUT: u32 = 0x0;
/// Reading it reads the pins' levels.
const IN: u32 = 0x4;

/// The port.
struct Port {
    /// The pins' nets, to read them.
    pins: [NetId; 4],
    /// The port's drivers on them.
    drivers: [DriverId; 4],
    /// What was last written to [`OUT`].
    out: u32,
}

impl Port {
    /// Drive each pin as its bit of [`OUT`] says.
    fn drive(&self, cx: &mut BusCx) {
        for (bit, &driver) in self.drivers.iter().enumerate() {
            let high = self.out >> bit & 1 == 1;
            cx.drive(driver, if high { Drive::High } else { Drive::Low });
        }
    }
}

impl MemoryMapped for Port {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match addr - PORT {
            OUT => Ok(self.out),
            IN => Ok(self.pins.iter().enumerate().fold(0, |value, (bit, &net)| {
                value | u32::from(cx.nets.level(net) == Level::High) << bit
            })),
            offset => Err(PeripheralFault::NoModel { register: None, offset }),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match addr - PORT {
            OUT => {
                self.out = value & 0xf;
                self.drive(cx);
                Ok(())
            }
            offset => Err(PeripheralFault::NoModel { register: None, offset }),
        }
    }
}

impl Peripheral for Port {
    /// Nothing happens over time.
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.out = 0;
        self.drive(cx);
        Ok(())
    }
}

fn main() {
    let ops = vec![
        Op::Write(PORT + OUT, 0b0101),
        Op::Read(PORT + IN),
        Op::Wait(10),
        Op::Write(PORT + OUT, 0b1010),
        Op::Read(PORT + IN),
        Op::Write(PORT + 0x8, 1),
    ];
    let peripherals = Box::new(|b: &mut Builder| {
        let mut pins = Pins::new();
        let nets = ["P0", "P1", "P2", "P3"].map(|name| {
            let net = b.add_net(name);
            pins.insert(name.to_owned(), net);
            net
        });
        let drivers = nets.map(|net| b.add_driver(net, Resistances::PLACEHOLDER));
        let mut peripherals = Peripherals::new();
        let port = peripherals.push("PORT", Port { pins: nets, drivers, out: 0 });
        let mut map = AddressMap::new();
        map.claim(PORT, PORT + 0xff, port);
        (peripherals, map, pins)
    });
    let config = Config { hz: 1_000_000, ops, peripherals };
    let mut chip = Standalone::<Script>::new(config).expect("the chip builds");

    let stop = chip.run_until(Time::from_ms(1));
    for (cycle, value) in &chip.cpu.reads {
        println!("cycle {cycle}: read {value:#06b} from the pins");
    }
    match stop {
        Ok(stop) => println!("the run stopped: {stop:?}"),
        Err(fault) => println!("the run stopped with a fault: {fault}"),
    }
}
