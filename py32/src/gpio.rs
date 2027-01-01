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
//!
//! The PY32F032 has it on PF4, nine pins on port B and five on port F
//! (PY32F032 Reference Manual, Chinese V0.3, sections 3.5, 9.3.1 and 9.4). The
//! option BOOT_LOCK, or the read protection at level 2, has it boot from main
//! flash whatever the pin is (sections 4.5.1 and 4.5.3.3). SWD_MODE picks the
//! pins of the debug port, which come out of reset with their pulls.
//!
//! The PY32L090 has it on PD8, and fourteen pins on port D (PY32L090 Reference
//! Manual, Chinese V0.2, sections 3.5 and 7.2.1, and Datasheet V1.4 table 3-2).
//! BOOT_LOCK and SWD_MODE do what they do on the PY32F032.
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

/// The PY32L090's: PY32L090 Reference Manual (Chinese) V0.2 section 7.2.1.
const L090_BOOT0: (char, usize) = ('D', 8);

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

/// What the PY32F021 lacks of AFRL and AFRH, by port: the functions of I2C2 in
/// tables 3-3 to 3-5 of PY32F021 Datasheet (Chinese) V0.5. Its table 1-1 has
/// one I2C, and PY32F021 Reference Manual (Chinese) V0.5 chapter 8 no clock for
/// another.
// TODO: check on hardware whether I2C2 is there.
const F021_LACKS: [(char, &[(u32, Lack)]); 3] = [
    (
        'A',
        &[
            (0x20, no_i2c2(&[function(2, 11), function(3, 11), function(7, 11)])),
            (
                0x24,
                no_i2c2(&[
                    function(8, 11),
                    function(9, 11),
                    function(10, 11),
                    function(11, 11),
                    function(12, 11),
                ]),
            ),
        ],
    ),
    (
        'B',
        &[
            (0x20, no_i2c2(&[function(6, 11), function(7, 11)])),
            (0x24, no_i2c2(&[function(8, 5), function(8, 14), function(10, 11), function(11, 11)])),
        ],
    ),
    (
        'F',
        &[(
            0x20,
            no_i2c2(&[
                function(0, 11),
                function(1, 11),
                function(5, 11),
                function(5, 12),
                function(6, 11),
                function(6, 12),
            ]),
        )],
    ),
];

const fn no_i2c2(functions: &'static [(u32, u32)]) -> Lack {
    Lack::Values(functions, "a pin function of I2C2 (GPIO AFRL or AFRH), which the PY32F021 lacks")
}

/// The field of `pin` in AFRL or AFRH, and its value for `function`.
const fn function(pin: u32, function: u32) -> (u32, u32) {
    let shift = 4 * (pin % 8);
    (0xF << shift, function << shift)
}

/// Add a port of the PY32F021, which are the PY32F031's: PY32F021 Reference
/// Manual (Chinese) V0.5 section 9.1.
pub fn f021_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    f031_add(description, chip, cx);
    let lacks = F021_LACKS.iter().find(|(letter, _)| description.name.ends_with(*letter));
    lacking::add(description, lacks.expect("the chip has ports A, B and F").1, cx);
}

/// The PY32F032's registers that reset to something else than with SWD_MODE at
/// 00, by port and by SWD_MODE at 01, 10 and 11: PY32F032 Reference Manual
/// (Chinese) V0.3 sections 9.4.1, 9.4.3 and 9.4.4.
const F032_WITH_SWD: [(char, &str, [u32; 3]); 6] = [
    ('A', "MODER", [0xC3FF_FFFF, 0xE3FF_FFFF, 0xCBFF_FFFF]),
    ('A', "OSPEEDR", [0, 0, 0x0C00_0000]),
    ('A', "PUPDR", [0, 0x2000_0000, 0x0400_0000]),
    ('F', "MODER", [0xFA, 0xFB, 0xFE]),
    ('F', "OSPEEDR", [0xC, 0xC, 0]),
    ('F', "PUPDR", [0x206, 0x204, 0x202]),
];

/// Add a port of the PY32F032.
///
/// PY32F032 Datasheet V0.11 table 3-2: port B has pins 0 to 8, and port F pins
/// 0 to 4.
pub fn f032_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let letter = letter_of(description);
    let &[_, boot] = cx.options.as_slice() else { panic!("the options are two words") };
    let port = with_swd(&F032_WITH_SWD, boot >> 9 & 0b11, description);
    add_with(BOOT0, &port, chip, cx);
    const NINE: [(u32, Lack); 9] = lacks_of_port(9, 0xF);
    const FIVE: [(u32, Lack); 9] = lacks_of_port(5, 0xF);
    match letter {
        'B' => lacking::add(description, &NINE, cx),
        'F' => lacking::add(description, &FIVE, cx),
        _ => {}
    }
}

/// The same for the PY32L090: PY32T090 Reference Manual V0.3 sections 7.4.1 and
/// 7.4.4, which have the mode and the pull that SWD_MODE gives each pin.
///
/// PY32L090 Reference Manual (Chinese) V0.2 section 7.3.1 has the values of
/// port B's MODER at 10 and 11 the other way round, and section 7.3.4 has
/// 0x0000_0200 for port A's PUPDR at 11 and 0x0000_1800 for port B's at 10,
/// which do not fit its own table of SWD_MODE in section 7.2.1. Its section
/// 7.3.3 has the same OSPEEDR for each.
// TODO: check on hardware OSPEEDR, for which the PY32T090's manual has others.
const L090_WITH_SWD: [(char, &str, [u32; 3]); 4] = [
    ('A', "MODER", [0xFFFF_FFFF, 0xFFFF_FBFF, 0xFFFF_FEFF]),
    ('A', "PUPDR", [0, 0x0000_0800, 0x0000_0100]),
    ('B', "MODER", [0xFFFF_EBFF, 0xFFFF_EFFF, 0xFFFF_FBFF]),
    ('B', "PUPDR", [0x0000_1800, 0x0000_1000, 0x0000_0800]),
];

/// Add a port of the PY32L090.
pub fn l090_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[_, boot] = cx.options.as_slice() else { panic!("the options are two words") };
    let port = with_swd(&L090_WITH_SWD, boot >> 5 & 0b11, description);
    add_with(L090_BOOT0, &port, chip, cx);
    if letter_of(description) == 'D' {
        const FOURTEEN: [(u32, Lack); 9] = lacks_of_port(14, 0xF);
        lacking::add(description, &FOURTEEN, cx);
    }
}

fn letter_of(description: &PeripheralDescription) -> char {
    description.name.chars().last().expect("a port's name ends in its letter")
}

/// The port `description` with the reset values that `others` has for SWD_MODE
/// at `mode`.
fn with_swd(
    others: &[(char, &str, [u32; 3])],
    mode: u32,
    description: &PeripheralDescription,
) -> PeripheralDescription {
    let mut port = description.clone();
    if let Some(mode) = mode.checked_sub(1) {
        let letter = letter_of(description);
        for (_, name, values) in others.iter().filter(|&&(of, ..)| of == letter) {
            let register = port.registers.iter_mut().find(|register| register.name == *name);
            let register = register.expect("a port has the register");
            register.reset.value = values[mode as usize];
        }
    }
    port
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
    let is_high = |level| level == Level::High && !loaded.boot_is_locked;
    let from_ram = |level| is_high(level) && !loaded.nboot1;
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
    if is_high(level) && loaded.nboot1 {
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
    } else if loaded.boot_is_locked {
        // Nothing reads the pin.
    } else if let Some(finding) = Finding::unclear_input(level, net, at, "the BOOT0 pin") {
        cx.report(finding);
    }
}

#[cfg(test)]
mod tests;
