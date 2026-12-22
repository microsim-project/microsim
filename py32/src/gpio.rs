//! General-purpose I/O ports: the STM32's model, and the boot pin on port F.
//!
//! PY32F030 Reference Manual V1.6 chapter 9 describes the ports as ST does
//! the STM32G0's, so the model is [`microsim_stm32::gpio`]. The locking of the
//! configuration (LCKR) is a fault there.
//!
//! PF4 is BOOT0. With a low level on it, the chip boots from main flash, and
//! with a high level from the system memory, or from the SRAM if the option
//! nBOOT1 is 0 (section 3.5). Only main flash is modelled, so a high level is
//! a fault. The port pulls the pin down from reset (section 9.3.1), so a board
//! may leave it open.
// TODO: the other boot modes (system memory, SRAM).
// TODO: check on hardware when the chip samples BOOT0. The model takes its
// level as the chip leaves reset, after any reset.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::Level;
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::{Context, Description, PeripheralDescription, Pin, gpio};

/// The letter of the port and the number of the pin that BOOT0 is on.
///
/// Reference manual V1.6 section 9.3.1: "PF4-Boot".
const BOOT0: (char, usize) = ('F', 4);

/// Add a port to the chip being built, and with port F the boot pin.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    gpio::add(description, chip, cx);
    let (port, pin) = BOOT0;
    if description.name.ends_with(port) {
        let pin = cx.shared.inputs[&port].pads[pin];
        cx.builder.unmapped("BOOT0", Async::new(Boot { pin }, behaviour));
    }
}

/// The boot pin.
#[derive(Clone)]
struct Boot {
    pin: Pin,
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
    let Pin { net, input } = cx.regs(|boot| boot.pin);
    // The reset logic takes hold of the chip in the first cycle after
    // power-on, which starts this function again. So a cycle on, the chip has
    // been let go for good.
    cx.running().await;
    cx.clocks(1).await;
    let since = cx.running_since().expect("a reset starts the function again");
    let (level, at) = cx.nets(|nets, clock| {
        let at = clock.time_of_edge(since);
        (nets.reading_at(input, at), at)
    });
    if level == Level::High {
        cx.fault(PeripheralFault::Unmodelled {
            what: "booting from the system memory or the SRAM, as BOOT0 is high at reset,",
        });
    } else if let Some(finding) = Finding::unclear_input(level, net, at, "the BOOT0 pin") {
        cx.report(finding);
    }
}

#[cfg(test)]
mod tests;
