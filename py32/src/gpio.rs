//! General-purpose I/O ports: the STM32's model, and the boot pin on port F.
//!
//! PY32F030 Reference Manual V1.6 chapter 9 describes the ports as ST does
//! the STM32G0's, so the model is [`microsim_stm32::gpio`]. The locking of the
//! configuration (LCKR) is a fault there.
//!
//! PF4 is BOOT0. With a low level on it, the chip boots from main flash, and
//! with a high level from the system memory, or from the SRAM if the option
//! nBOOT1 is 0 (section 3.5). The memory that it boots from shows at address 0,
//! until SYSCFG selects another (see [`crate::syscfg`]). The port pulls the pin
//! down from reset (section 9.3.1), so a board may leave it open.
//!
//! The SRAM holds what it did before the reset, or as the test loaded it. A
//! fault: booting from the system memory, whose image has no model, and booting
//! from the SRAM with the read protection on, which then keeps all code from
//! the main flash (section 4.6.2).
//!
//! The PY32F040 has the boot pin on PF8 (PY32F040 Reference Manual V0.2 section
//! 9.3.1), and port F has ten pins. The PY32F031 has it on PF7 (PY32F031
//! Reference Manual V0.6 section 9.3.1), and port F has twelve.
// TODO: the boot loader in the system memory, with an image from the user.
// TODO: check on hardware when the chip samples BOOT0. The model takes its
// level as the chip leaves reset, after any reset. PY32F040 Reference Manual
// V0.2 section 3.5 has it latched "on the 4th SYSCLK after a reset".

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_core::sim::net::Level;
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::lacking::{self, Lack};
use microsim_stm32::{BootMemory, Context, Description, PeripheralDescription, Pin, Shared, gpio};

use crate::f002b::lacks_of_port;

/// The letter of the port and the number of the pin that BOOT0 is on.
///
/// Reference manual V1.6 section 9.3.1: "PF4-Boot".
const BOOT0: (char, usize) = ('F', 4);

/// The PY32F040's: PY32F040 Reference Manual V0.2 section 9.3.1, "PF8-Boot".
const F040_BOOT0: (char, usize) = ('F', 8);

/// The PY32F031's: PY32F031 Reference Manual V0.6 section 9.3.1, "PF7-Boot".
const F031_BOOT0: (char, usize) = ('F', 7);

/// Add a port to the chip being built, and with port F the boot pin.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(BOOT0, description, chip, cx);
}

/// Add a port of the PY32F040.
///
/// PY32F040 Reference Manual V0.2 section 9.1: port F has pins 0 to 9. Section
/// 9.4 describes the registers for sixteen, and the bits of those that are not
/// there are a fault to set.
pub fn f040_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F040_BOOT0, description, chip, cx);
    if description.name == "GPIOF" {
        const TEN: [(u32, Lack); 9] = lacks_of_port(10, 0xF);
        lacking::add(description, &TEN, cx);
    }
}

/// Add a port of the PY32F031.
///
/// PY32F031 Reference Manual V0.6 section 9.1: port F has pins 0 to 11.
pub fn f031_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F031_BOOT0, description, chip, cx);
    if description.name == "GPIOF" {
        const TWELVE: [(u32, Lack); 9] = lacks_of_port(12, 0xF);
        lacking::add(description, &TWELVE, cx);
    }
}

fn add_with(
    (port, pin): (char, usize),
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    gpio::add(description, chip, cx);
    if description.name.ends_with(port) {
        let pin = cx.shared.inputs[&port].pads[pin];
        let boot = Boot { pin, flash: chip.flash.0, ram: chip.ram.0 };
        cx.builder.unmapped("BOOT0", Async::new(boot, behaviour));
    }
}

/// The boot pin.
#[derive(Clone)]
struct Boot {
    pin: Pin,
    /// Where the main flash and the SRAM are.
    flash: u32,
    ram: u32,
}

/// The boot pin has no registers, so the chip never maps an address to it.
impl MemoryMapped for Boot {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the boot pin has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the boot pin has no registers")
    }
}

impl Registers for Boot {}

async fn behaviour(cx: Cx<Boot>) {
    let Boot { pin: Pin { net, input }, flash, ram } = cx.regs(|boot| boot.clone());
    // The level as the chip came out of reset, and when that was.
    let sampled = || {
        let since = cx.running_since().expect("a reset starts the function again");
        cx.nets(|nets, clock| {
            let at = clock.time_of_edge(since);
            (nets.reading_at(input, at), at)
        })
    };
    // The reset logic takes hold of the chip in the first cycle after
    // power-on, which starts this function again. So a cycle on, the chip has
    // been let go for good.
    cx.running().await;
    let loaded = cx.access(|_, bus| bus.shared::<Shared>().loaded);
    let from_ram = |level| level == Level::High && !loaded.nboot1;
    let mapped = from_ram(sampled().0);
    cx.access(|_, bus| {
        let (memory, addr) =
            if mapped { (BootMemory::Sram, ram) } else { (BootMemory::Flash, flash) };
        let shared = bus.shared_mut::<Shared>();
        (shared.booted_from, shared.at_zero) = (memory, memory);
        bus.memory(MemoryRequest::Show { at: 0, addr });
    });
    cx.clocks(1).await;
    let (level, at) = sampled();
    if level == Level::High && loaded.nboot1 {
        cx.fault(PeripheralFault::Unmodelled {
            what: "booting from the system memory, as BOOT0 is high at reset,",
        });
    } else if from_ram(level) && loaded.read_protected {
        cx.fault(PeripheralFault::Unmodelled {
            what: "booting from the SRAM, as BOOT0 is high at reset, with the read protection on",
        });
    } else if from_ram(level) != mapped || mapped && cx.last_reset().is_none() {
        // The core has begun from the other memory. That is so in a chip that
        // skips its start-up, whose core has its reset vector from when the
        // chip is built, before the board drives the pin.
        let cause = cx.last_reset().map_or(Reset::PowerOn, |(cause, _)| cause);
        cx.access(|_, bus| bus.hold_in_reset(cause));
    } else if let Some(finding) = Finding::unclear_input(level, net, at, "the BOOT0 pin") {
        cx.report(finding);
    }
}

#[cfg(test)]
mod tests;
