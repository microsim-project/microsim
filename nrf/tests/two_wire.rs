//! What the tests of the two-wire interfaces have in common.

use microsim_core::sim::Sim;
use microsim_core::sim::net::{Drive, Electrical};
use microsim_nrf::nrf52840::Standalone;
use microsim_parts::memory::eeprom_24xx::{self, Eeprom, Pins, Size, Timing};

use crate::chip::{Bus, idle, skip, until};

pub const TWIM0: u32 = 0x4000_3000;
pub const TWIM1: u32 = 0x4000_4000;

pub const STARTRX: u32 = 0x000;
pub const STARTTX: u32 = 0x008;
pub const STOP: u32 = 0x014;
pub const SUSPEND: u32 = 0x01C;
pub const RESUME: u32 = 0x020;
pub const STOPPED: u32 = 0x104;
pub const ERROR: u32 = 0x124;
pub const SUSPENDED: u32 = 0x148;
pub const SHORTS: u32 = 0x200;
pub const ERRORSRC: u32 = 0x4C4;
pub const ENABLE: u32 = 0x500;
pub const PSEL_SCL: u32 = 0x508;
pub const PSEL_SDA: u32 = 0x50C;
pub const FREQUENCY: u32 = 0x524;
pub const ADDRESS: u32 = 0x588;

/// FREQUENCY.
pub const K100: u32 = 0x0198_0000;
pub const K250: u32 = 0x0400_0000;

/// ERRORSRC.
pub const ANACK: u32 = 1 << 1;
pub const DNACK: u32 = 1 << 2;

pub const SCL: &str = "P0.27";
pub const SDA: &str = "P0.26";

/// PIN_CNF of SCL.
pub const HIGH: u32 = 0x5000_0700 + 4 * 27;

/// The address of the EEPROM.
pub const EEPROM: u32 = 0x50;

/// A chip whose interface at `base` is enabled as `enable` says, at
/// `frequency`. Its pins are configured as table 52 of 4413_417 v1.11 has them,
/// and the bus has pull-ups.
pub fn enabled(base: u32, enable: u32, frequency: u32) -> Standalone {
    let mut mcu = idle();
    for (pin, pad) in [(26, SDA), (27, SCL)] {
        mcu.set(0x5000_0700 + 4 * pin, 6 << 8);
        pull_up_place(&mut mcu, pad);
    }
    for (register, value) in
        [(PSEL_SCL, 27), (PSEL_SDA, 26), (FREQUENCY, frequency), (ENABLE, enable)]
    {
        mcu.set(base + register, value);
    }
    until(&mut mcu, 1000);
    mcu
}

/// Put a pull-up on the net of `pad`.
pub fn pull_up_place(mcu: &mut Standalone, pad: &str) {
    let (net, rails) = (mcu.pad(pad).unwrap(), mcu.rails);
    let mut board = mcu.sim.component_build("R1", None).on(rails);
    let driver = board.driver_add(net, Electrical::PLACEHOLDER);
    mcu.sim.drive(driver, Drive::PullUp);
}

/// Put a 24LC256 on the bus of `scl` and `sda`, whose bytes are the sums of the
/// two halves of their addresses.
pub fn eeprom_place(mcu: &mut Standalone, [scl, sda]: [&str; 2]) -> Eeprom {
    let [scl, sda] = [scl, sda].map(|pad| mcu.pad(pad).unwrap());
    let rails = mcu.rails;
    let sim: &mut Sim = &mut mcu.sim;
    let [a0, a1, a2, wp] = ["A0", "A1", "A2", "WP"].map(|name| sim.net_add(name));
    let mut board = sim.component_build("U2", Some("24LC256")).on(rails);
    let low = [a0, a1, a2, wp].map(|net| board.driver_add(net, Electrical::PLACEHOLDER));
    let pins = Pins { a0, a1, a2, scl, sda, wp };
    let memory = (0..32 * 1024_u32).map(|address| (address + (address >> 8)) as u8).collect();
    let eeprom = eeprom_24xx::add(&mut board, pins, Size::Kbit256, Timing::VCC_2V5, memory);
    for driver in low {
        mcu.sim.drive(driver, Drive::Low);
    }
    eeprom
}

/// The cycle at which the event at `event` comes, of the next 100000.
pub fn event_cycle(mcu: &mut Standalone, event: u32) -> u64 {
    for _ in 0..100_000 {
        if mcu.get(event) == 1 {
            return mcu.cycles();
        }
        skip(mcu, 1);
    }
    panic!("the event at {event:#x} does not come");
}
