//! What the tests of the peripherals have in common.

use microsim_core::Fault;
use microsim_core::chip::oscillator::{Pins, crystal_add};
use microsim_core::peripheral::Size;
use microsim_core::pin::{In, Out};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Crystal, Drive, DriverId, Electrical, Level};
use microsim_core::units::{Capacitance, Frequency};
use microsim_loader::{EM_ARM, Segment, elf_parse};
use microsim_nrf::nrf52840::{Config, Standalone, Stop, device};
use microsim_parts::buffer::{Timing, buffer};

pub fn chip() -> Standalone {
    Standalone::new(Config::new(device()).part("nRF52840-QIAA-F")).unwrap()
}

/// A chip whose firmware only sleeps, so that a test uses the registers through
/// the debug port, at the cycle it wants.
pub fn idle() -> Standalone {
    idle_of(Config::new(device()).part("nRF52840-QIAA-F"))
}

/// A chip of `config` whose firmware only sleeps.
pub fn idle_of(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    // WFI, and a branch back to it.
    let words = [0x2004_0000_u32, 9, 0xE7FD_BF30];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0, data }]).unwrap();
    mcu.run(16).unwrap();
    mcu
}

/// The chip after it ran `program` for 20 µs.
pub fn run(program: &[u8]) -> (Standalone, Result<Stop, Fault>) {
    let mut mcu = chip();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    let stop = mcu.advance_to(Time::from_us(20));
    (mcu, stop)
}

/// The word at `addr` in the memories.
pub fn word(mcu: &Standalone, addr: u32) -> u32 {
    mcu.mem.peek(addr, Size::Word).unwrap()
}

/// Registers, as a debugger reads and writes them.
pub trait Bus {
    fn try_get(&mut self, addr: u32) -> Result<u32, Fault>;
    fn try_set(&mut self, addr: u32, value: u32) -> Result<(), Fault>;

    #[track_caller]
    fn get(&mut self, addr: u32) -> u32 {
        self.try_get(addr).unwrap()
    }

    #[track_caller]
    fn set(&mut self, addr: u32, value: u32) {
        self.try_set(addr, value).unwrap();
    }

    /// Whether a peripheral requests interrupt `irq` now. Runs for a few
    /// cycles.
    fn requested(&mut self, irq: u32) -> bool;
}

impl Bus for Standalone {
    fn try_get(&mut self, addr: u32) -> Result<u32, Fault> {
        self.read(addr, Size::Word)
    }

    fn try_set(&mut self, addr: u32, value: u32) -> Result<(), Fault> {
        self.write(addr, Size::Word, value)
    }

    fn requested(&mut self, irq: u32) -> bool {
        // The NVIC remembers a request that has gone, so that is cleared first.
        self.run(3).unwrap();
        let exception = 16 + irq;
        self.cpu.scs.nvic.activate(exception);
        self.cpu.scs.nvic.deactivate(exception);
        self.run(3).unwrap();
        self.cpu.scs.nvic.is_pending(exception)
    }
}

/// Put a crystal of `hz` that starts in `start_up` between `pads`, with load
/// capacitors of 12 pF.
pub fn crystal_place(mcu: &mut Standalone, pads: [&str; 2], hz: u64, start_up: Option<Time>) {
    let [input, output] = pads.map(|pad| mcu.pad(pad).unwrap());
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let crystal = Crystal { start_up, ..Crystal::new(Frequency::from_hz(hz)) };
    let mut board = mcu.sim.component_build("Y1", None);
    crystal_add(&mut board, pins, crystal, Capacitance::from_pf(12));
}

/// Run until `cycle`.
pub fn until(mcu: &mut Standalone, cycle: u64) {
    mcu.advance_to(mcu.time_of_cycle(cycle)).unwrap();
    assert_eq!(mcu.cycles(), cycle);
}

/// Let `cycles` pass, also if the chip has nothing to do.
pub fn skip(mcu: &mut Standalone, cycles: u64) {
    let end = mcu.time_of_cycle(mcu.cycles() + cycles);
    mcu.advance_to(end).unwrap();
}

/// Let `time` pass, also if the chip has nothing to do.
pub fn wait(mcu: &mut Standalone, time: Time) {
    let end = mcu.now() + time;
    mcu.advance_to(end).unwrap();
}

/// A test bench's driver on `pad`, which leaves it alone at first.
pub fn bench(mcu: &mut Standalone, pad: &str) -> DriverId {
    let (net, rails) = (mcu.pad(pad).unwrap(), mcu.rails);
    let driver =
        mcu.sim.component_build("bench", None).on(rails).driver_add(net, Electrical::PLACEHOLDER);
    mcu.sim.drive(driver, Drive::HighZ);
    driver
}

/// The level of `pad`.
pub fn level(mcu: &Standalone, pad: &str) -> Level {
    mcu.sim.nets().level(mcu.pad(pad).unwrap())
}

/// The levels of `pads` in each of the next `cycles`, a character for each:
/// `1`, `0`, or `?` for one that is not clear.
pub fn trace<const N: usize>(mcu: &mut Standalone, pads: [&str; N], cycles: u64) -> [String; N] {
    let start = mcu.cycles();
    let mut levels = [(); N].map(|()| String::new());
    for cycle in start..start + cycles {
        until(mcu, cycle);
        for (pad, levels) in pads.iter().zip(&mut levels) {
            levels.push(match level(mcu, pad) {
                Level::High => '1',
                Level::Low => '0',
                _ => '?',
            });
        }
    }
    levels
}

/// Put a buffer on the board that drives `to` with the level of `from`.
pub fn wire(mcu: &mut Standalone, from: &str, to: &str) {
    let [from, to] = [from, to].map(|pad| mcu.pad(pad).unwrap());
    let rails = mcu.rails;
    let mut board = mcu.sim.component_build("wire", None).on(rails);
    let from = In::new(&board, from);
    let output = Out::delayed(&mut board, to, Time::ZERO, Electrical::PLACEHOLDER);
    let timing = Timing::same(Time::ZERO, Time::ZERO, Time::ZERO);
    buffer(&mut board, from, [], |_| Some(true), output, timing);
}

/// Load the word `value` into the memory at `addr`, as a programmer does.
pub fn program(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.load(&[Segment { addr, data: value.to_le_bytes().to_vec() }]).unwrap();
}
