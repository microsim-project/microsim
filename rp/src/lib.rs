//! Raspberry Pi's microcontrollers for Microsim.
//!
//! So far this is the RP2040, in [`rp2040`].

mod bus;
mod chip_reset;
mod clocks;
mod io_qspi;
mod pad;
mod pads_bank0;
mod pads_qspi;
mod resets;
pub mod rp2040;
mod sio;
mod syscfg;
mod tbman;
mod watchdog;

use microsim_core::sim::Sim;
use microsim_core::sim::net::NetId;

/// The address space each peripheral's registers have (RP2040 datasheet
/// section 2.1.2): "Each peripheral register block is allocated 4 kB of
/// address space".
const BLOCK: u32 = 0x1000;

/// What the RP2040's peripherals share, owned by the chip.
#[derive(Clone)]
struct Shared {
    /// The peripherals that RESETS holds in reset, by their bits in its
    /// RESET register.
    held: u32,
    /// The pads of the QSPI bank, in the order of [`pad::QSPI`].
    qspi: [pad::Pad; 6],
}

impl Shared {
    /// The state after reset, with the QSPI bank's pads on `nets`, pulling
    /// as after reset.
    fn new(sim: &mut Sim, nets: [NetId; 6]) -> Shared {
        let mut pads = nets.iter().zip(pad::QSPI_RESET).map(|(&net, control)| {
            let driver = sim.add_driver(net);
            let pad = pad::Pad { net, driver, control, io: pad::IO_RESET, out: false, oe: false };
            let now = sim.now();
            sim.nets_mut().drive(pad.driver, pad.drive(), now);
            pad
        });
        Shared { held: resets::ALL, qspi: std::array::from_fn(|_| pads.next().expect("six")) }
    }

    /// Have RESETS hold the peripherals `held` in reset, and no others.
    /// Pads have their registers in PADS_QSPI and IO_QSPI as after reset
    /// while those are held in reset.
    fn hold(&mut self, held: u32) {
        let holds = |name| held & resets::bit(name).expect("RESETS has the pads") != 0;
        self.held = held;
        for (pad, control) in self.qspi.iter_mut().zip(pad::QSPI_RESET) {
            if holds("PADS_QSPI") {
                pad.control = control;
            }
            if holds("IO_QSPI") {
                pad.io = pad::IO_RESET;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::Size;

    /// An RP2040 with [`rom`] as its boot ROM.
    pub(crate) fn chip() -> Standalone {
        crate::rp2040::standalone(crate::rp2040::Config::new(&rom())).unwrap()
    }

    /// Deassert the reset of the peripheral called `name`.
    pub(crate) fn release(chip: &mut Standalone, name: &str) {
        let bit = crate::resets::bit(name).expect("the reset controller has the peripheral");
        chip.write(0x4000_C000 + 0x3000, Size::Word, bit).unwrap();
    }

    /// A boot ROM image with a vector table and nothing else: the stack at
    /// the top of the SRAM and the reset vector at 0x100.
    pub(crate) fn rom() -> Vec<u8> {
        let mut rom = vec![0; 0x4000];
        rom[..4].copy_from_slice(&0x2004_2000u32.to_le_bytes());
        rom[4..8].copy_from_slice(&0x0000_0101u32.to_le_bytes());
        rom
    }
}
