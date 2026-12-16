//! Where a device puts a model's registers.
//!
//! A model knows its registers by their data-space addresses on the
//! ATmega328P, the chip it was written from, as named constants such as
//! `TCNT0`. Another device can place the same registers elsewhere. Its
//! description says where, and a [`Layout`] translates from there to the
//! addresses the model knows.

/// A register that a model implements, which a device's description has to
/// give with the same name and size.
#[derive(Clone, Copy, Debug)]
pub struct ModelledRegister {
    /// The register's name in the description, such as `"TCNT0"`, with
    /// `{n}` for the peripheral's number where it has one, as in
    /// `"UCSR{n}A"`.
    pub name: &'static str,
    /// The addresses the model knows its bytes by, low byte first.
    pub bytes: &'static [u16],
    /// Its value after reset, which has to agree with the bits the
    /// description defines. `None` where the model takes it from elsewhere,
    /// such as SP from the end of SRAM, or has none, as EEAR before it is
    /// written.
    pub reset: Option<u32>,
}

/// The addresses of a model's registers on one device.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Layout {
    /// Pairs of the address on the device and the address the model knows
    /// the register by, for every register. Empty if each register is
    /// where the model has it, as on the ATmega328P.
    pairs: Vec<(u16, u16)>,
}

impl Layout {
    /// The registers at the addresses the model knows them by.
    pub fn as_on_the_atmega328p() -> Layout {
        Layout::default()
    }

    /// The registers at the given pairs of the address on the device and
    /// the address the model knows the register by.
    pub fn new(pairs: impl IntoIterator<Item = (u16, u16)>) -> Layout {
        let pairs: Vec<_> = pairs.into_iter().collect();
        if pairs.iter().all(|(device, model)| device == model) {
            return Layout::default();
        }
        Layout { pairs }
    }

    /// The address the model knows the register at `addr` by.
    ///
    /// `addr` must be one of the model's registers on the device: the chip
    /// sends a peripheral only accesses to the addresses it claimed.
    pub fn model(&self, addr: u16) -> u16 {
        if self.pairs.is_empty() {
            return addr;
        }
        match self.pairs.iter().find(|&&(device, _)| device == addr) {
            Some(&(_, model)) => model,
            None => panic!("{addr:#x} is not one of the model's registers"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registers_where_the_model_has_them_need_no_translation() {
        let layout = Layout::new([(0x44, 0x44), (0x45, 0x45)]);
        assert_eq!(layout, Layout::as_on_the_atmega328p());
        assert_eq!(layout.model(0x45), 0x45);
    }

    #[test]
    fn moved_registers_are_translated() {
        let layout = Layout::new([(0x84, 0x44), (0x85, 0x45), (0x46, 0x46)]);
        assert_eq!((layout.model(0x84), layout.model(0x85)), (0x44, 0x45));
        assert_eq!(layout.model(0x46), 0x46, "a register that stayed where it was");
    }
}
