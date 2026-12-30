//! What the tests of the peripherals have in common.

use microsim_core::Fault;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, Segment, elf_parse};
use microsim_nrf::nrf52840::{Config, Standalone, Stop, device};

pub fn chip() -> Standalone {
    Standalone::new(Config::new(device()).part("nRF52840-QIAA-F")).unwrap()
}

/// A chip whose firmware only sleeps, so that a test uses the registers through
/// the debug port, at the cycle it wants.
pub fn idle() -> Standalone {
    let mut mcu = chip();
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
