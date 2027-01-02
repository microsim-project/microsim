//! The boot pins of the STM32F3 and the STM32F4, which select the memory that
//! the chip boots from.
//!
//! With BOOT0 low, that is the main flash. With BOOT0 high, BOOT1 selects the
//! SRAM or the system memory: PB2 on the STM32F411 (RM0383 rev 4 table 2), and
//! the inverse of the option nBOOT1 on the STM32F303 (RM0316 rev 10 table 6).
//! Address 0 shows the selected memory, from which the core reads its reset
//! vector.
//!
//! Neither datasheet gives BOOT0 a pull, so one that the board leaves open
//! floats. That is a finding at each reset, and the chip then boots from the
//! main flash. So it is with BOOT1, which is read only while BOOT0 is high.
//!
//! The chip "latches" the pins "on the 4th rising edge of SYSCLK after a
//! reset", and samples them again as it leaves Standby mode. The model takes
//! their levels as it comes out of reset, and has the core start at once.
// TODO: measure on hardware when the pins are sampled, and what an open BOOT0
// reads.
//!
//! Not modelled, and a fault: booting from the system memory, which has ST's
//! boot loader, and booting from the SRAM with the read protection on.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_core::{Finding, PeripheralFault};

use crate::{BootMemory, Context, Description, Pin, Shared};

/// What gives BOOT1.
#[derive(Clone, Copy)]
pub(crate) enum Boot1 {
    /// A GPIO's pad, by its port's letter and its number.
    Pad(char, usize),
    /// The option nBOOT1, which is its inverse.
    Inverse(bool),
}

/// The boot pins.
#[derive(Clone)]
struct Boot {
    boot0: Pin,
    boot1: Boot1,
    /// Where the main flash and the SRAM are.
    flash: u32,
    sram: u32,
}

/// Add the boot pins of `chip`, for its SYSCFG, whose MEM_MODE starts as they
/// say.
pub(crate) fn add(boot1: Boot1, chip: &Description, cx: &mut Context) {
    let Some(pad) = &chip.boot0 else { return };
    let net = cx.pin_of_part(pad);
    let boot0 = cx.input(net, &chip.inputs.boot0);
    let boot = Boot { boot0, boot1, flash: chip.flash.0, sram: chip.ram.0 };
    cx.builder.unmapped("BOOT0", Async::new(boot, behaviour));
}

/// The boot pins have no registers, so the chip never maps an address to them.
impl MemoryMapped for Boot {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the boot pins have no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the boot pins have no registers")
    }
}

impl Registers for Boot {}

/// What the chip read at the boot pins as it came out of reset.
struct Sampled {
    boot0: Level,
    /// The level of BOOT1, and its pin if it has one.
    boot1: (Level, Option<Pin>),
    at: Time,
}

impl Sampled {
    fn new(cx: &Cx<Boot>) -> Sampled {
        let boot = cx.regs(|boot| boot.clone());
        let since = cx.running_since().expect("a reset starts the function again");
        let boot1 = cx.access(|_, bus| {
            let shared = bus.shared::<Shared>();
            match boot.boot1 {
                Boot1::Pad(port, pin) => Err(shared.inputs[&port].pads[pin]),
                Boot1::Inverse(nboot1) => Ok(if nboot1 { Level::Low } else { Level::High }),
            }
        });
        cx.nets(|nets, clock| {
            let at = clock.time_of_edge(since);
            let read = |pin: Pin| nets.reading_at(pin.input, at);
            let boot1 = match boot1 {
                Ok(level) => (level, None),
                Err(pin) => (read(pin), Some(pin)),
            };
            Sampled { boot0: read(boot.boot0), boot1, at }
        })
    }

    fn is_from_sram(&self) -> bool {
        self.boot0 == Level::High && self.boot1.0 == Level::High
    }
}

async fn behaviour(cx: Cx<Boot>) {
    let (boot0, flash, sram) = cx.regs(|boot| (boot.boot0, boot.flash, boot.sram));
    // The reset logic takes hold of the chip in the first cycle after
    // power-on, which starts this function again. So a cycle on, the chip has
    // been let go for good.
    cx.running().await;
    let mapped = Sampled::new(&cx).is_from_sram();
    cx.access(|_, bus| {
        let (memory, addr) =
            if mapped { (BootMemory::Sram, sram) } else { (BootMemory::Flash, flash) };
        let shared = bus.shared_mut::<Shared>();
        (shared.booted_from, shared.at_zero) = (memory, memory);
        bus.memory(MemoryRequest::Show { at: 0, addr });
    });
    cx.clocks(1).await;
    let sampled = Sampled::new(&cx);
    let Sampled { boot0: level, boot1: (boot1, boot1_pin), at } = sampled;
    if let Some(finding) = Finding::unclear_input(level, boot0.net, at, "the BOOT0 pin") {
        cx.report(finding);
    }
    if level == Level::High
        && let Some(pin) = boot1_pin
        && let Some(finding) = Finding::unclear_input(boot1, pin.net, at, "the BOOT1 pin")
    {
        cx.report(finding);
    }
    let from_sram = sampled.is_from_sram();
    let read_protected = cx.access(|_, bus| bus.shared::<Shared>().loaded.read_protected);
    if level == Level::High && !from_sram {
        cx.fault(PeripheralFault::Unmodelled {
            what: "booting from the system memory, as BOOT0 is high at reset and BOOT1 is not,",
        });
    } else if from_sram && read_protected {
        cx.fault(PeripheralFault::Unmodelled {
            what: "booting from the SRAM, as BOOT0 and BOOT1 are high at reset, with the read \
                   protection on",
        });
    } else if from_sram != mapped || mapped && cx.last_reset().is_none() {
        // The core has begun from the other memory. That is so in a chip that
        // skips its start-up, whose core has its reset vector from when the
        // chip is built, before the board drives the pins.
        let cause = cx.last_reset().map_or(Reset::PowerOn, |(cause, _)| cause);
        cx.access(|_, bus| bus.hold_in_reset(cause));
    }
}

#[cfg(all(test, any(feature = "stm32f3", feature = "stm32f4")))]
mod tests;
