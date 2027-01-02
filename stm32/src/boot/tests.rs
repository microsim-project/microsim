//! Tests of the boot pins against the chips' reference manuals and datasheets.

use microsim_core::param::Param;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::Segment;

use super::*;
use crate::Config;
use crate::v7m::Standalone;

const FLASH: u32 = 0x0800_0000;
const SRAM: u32 = 0x2000_0000;

/// A vector table at `base`, with an initial SP that tells the memories apart,
/// and a loop behind it.
fn spin(base: u32, sp: u32) -> Segment {
    let words = [sp, base + 9, 0xE7FE_E7FE];
    Segment { addr: base, data: words.iter().flat_map(|word| word.to_le_bytes()).collect() }
}

const FLASH_SP: u32 = 0x2000_1000;
const SRAM_SP: u32 = 0x2000_0C00;

/// A chip with a loop in its flash and another in its SRAM, and a driver on
/// each of `pins`.
struct Bench {
    mcu: Standalone,
    drivers: Vec<DriverId>,
}

impl Bench {
    fn new(config: Config, pins: &[&str]) -> Bench {
        let mut mcu = Standalone::new(config).unwrap();
        mcu.load(&[spin(FLASH, FLASH_SP), spin(SRAM, SRAM_SP)]).unwrap();
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let drivers = pins.iter().map(|pin| {
            let net = mcu.pad(pin).unwrap();
            mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
        });
        let drivers = drivers.collect();
        Bench { mcu, drivers }
    }

    /// Drive the pins to `levels`, from now on.
    fn drive(&mut self, levels: &[Drive]) {
        for (&driver, &level) in self.drivers.iter().zip(levels) {
            self.mcu.drive(driver, level);
        }
    }

    /// Run for 10 ms, past any reset's temporization.
    fn run(&mut self) -> Result<(), Fault> {
        let until = self.mcu.now() + Time::from_ms(10);
        self.mcu.advance_to(until).map(|_| ())
    }

    /// The memory that the core runs from, which address 0 shows too.
    #[track_caller]
    fn booted(&mut self) -> BootMemory {
        assert!(!self.mcu.chip.held_in_reset());
        let sp = self.mcu.cpu.sp();
        assert_eq!(self.mcu.read(0, Size::Word), Ok(sp), "address 0 shows the same memory");
        match (self.mcu.cpu.pc, sp) {
            (0x0800_0008, FLASH_SP) => BootMemory::Flash,
            (0x2000_0008, SRAM_SP) => BootMemory::Sram,
            at => panic!("the core is at {at:x?}"),
        }
    }

    /// What the findings are about.
    fn findings(&self) -> Vec<(FindingKind, &'static str)> {
        self.mcu.sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect()
    }
}

/// The fault of the boot pins, whatever the chip.
#[track_caller]
fn refusal(result: Result<(), Fault>) -> &'static str {
    match result {
        Err(Fault::Component {
            fault:
                ComponentFault::Peripheral { peripheral, fault: PeripheralFault::Unmodelled { what } },
            ..
        }) if peripheral == "BOOT0" => what,
        other => panic!("not a fault of the boot pins: {other:?}"),
    }
}

const SYSTEM_MEMORY: &str =
    "booting from the system memory, as BOOT0 is high at reset and BOOT1 is not,";

#[cfg(feature = "stm32f3")]
mod f3;
#[cfg(feature = "stm32f4")]
mod f4;
