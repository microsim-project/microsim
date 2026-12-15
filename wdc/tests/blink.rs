//! Firmware that blinks a pin from a timer interrupt, `firmware/blink.s`,
//! on the board of `sbc.toml`, watched at the pin.

use microsim_core::chip::Standalone;
use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_loader::parse_ihex;
use microsim_wdc::{Config, Processor, sbc};

/// The board's clock in this test: 1 MHz, a cycle of 1 µs.
const HZ: u64 = 1_000_000;
const CYCLE_PS: u64 = 1_000_000;

/// T1 times out every 50,000 cycles.
const PERIOD: u64 = 50_000;

fn blink() -> Standalone<Processor> {
    let mut mcu = Standalone::new(Config::new(sbc::sbc().unwrap(), HZ)).unwrap();
    let hex = include_str!("firmware/blink.hex");
    mcu.load(&parse_ihex(hex).unwrap()).unwrap();
    mcu
}

/// PB0 is an output from the DDRB write, and toggles every 50,000 cycles.
///
/// The STA to DDRB writes in cycle 19, and the one to T1C-H in cycle 43:
/// reset takes cycles 0 to 6, and an STA to an absolute address writes in
/// its fourth cycle. T1 first sets its flag in cycle 43 + 49,998 + 2
/// (W65C22 datasheet of 2010-09-13, figure 2-4), and IRQB wakes the core
/// from WAI in that cycle. The interrupt's entry takes 7 cycles, BIT, LDA,
/// EOR and STA to RAM 12, and the STA to ORB writes in its fourth: the pin
/// changes 22 cycles after the flag.
#[test]
fn pb0_toggles_every_50000_cycles() {
    let mut mcu = blink();
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Deadline));

    let history = mcu.nets().history(mcu.pin("VIA.PB0").unwrap());
    assert_eq!(history[0], (Time::ZERO, Level::Floating));
    assert_eq!(history[1], (Time::from_ps(19 * CYCLE_PS), Level::Low));
    let toggles: Vec<_> = history[2..].iter().map(|&(time, _)| time.as_ps() / CYCLE_PS).collect();
    let expected: Vec<_> = (0..19).map(|toggle| 50_065 + toggle * PERIOD).collect();
    assert_eq!(toggles, expected);
    for (toggle, &(_, level)) in history[2..].iter().enumerate() {
        let high = toggle % 2 == 0;
        assert_eq!(level, if high { Level::High } else { Level::Low }, "toggle {toggle}");
    }
}

/// Between interrupts the core sleeps in WAI.
///
/// W65C02S datasheet of 2022-04-08, section 3.4: WAI may be used "to reduce
/// power and synchronize with, as an example timer interrupt requests".
#[test]
fn the_core_sleeps_between_interrupts() {
    let mut mcu = blink();
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Deadline));
    assert!(mcu.cpu.cpu.is_asleep());
}
