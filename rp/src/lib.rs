//! Raspberry Pi's microcontrollers for Microsim.
//!
//! So far this is the RP2040, in [`rp2040`].

mod bus;
mod clocks;
pub mod rp2040;
mod sio;
mod syscfg;

/// The address space each peripheral's registers have (RP2040 datasheet
/// section 2.1.2): "Each peripheral register block is allocated 4 kB of
/// address space".
const BLOCK: u32 = 0x1000;

#[cfg(test)]
mod tests {
    /// A boot ROM image with a vector table and nothing else: the stack at
    /// the top of the SRAM and the reset vector at 0x100.
    pub(crate) fn rom() -> Vec<u8> {
        let mut rom = vec![0; 0x4000];
        rom[..4].copy_from_slice(&0x2004_2000u32.to_le_bytes());
        rom[4..8].copy_from_slice(&0x0000_0101u32.to_le_bytes());
        rom
    }
}
