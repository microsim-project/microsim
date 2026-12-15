//! Raspberry Pi's microcontrollers for Microsim.
//!
//! So far this is the RP2040, in [`rp2040`].

mod bus;
mod chip_reset;
mod clocks;
mod pads_bank0;
mod resets;
pub mod rp2040;
mod sio;
mod syscfg;
mod tbman;
mod watchdog;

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
}

#[cfg(test)]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::Size;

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
