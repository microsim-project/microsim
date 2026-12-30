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
    /// Pairs of the mask of a flag on the device and the one the model knows it
    /// by, for every flag of a timer. Empty if each is where the model has it.
    flags: Vec<(u8, u8)>,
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
        Layout { pairs, flags: Vec::new() }
    }

    /// The registers of a timer whose flags are at the given pairs of the mask
    /// on the device and the mask the model knows the flag by, in TIFRn, with
    /// its enable bit at the same place in TIMSKn.
    ///
    /// The device's other bits of the two are of another timer or reserved: the
    /// model reads them as 0 and ignores what is written to them.
    #[must_use]
    pub fn with_flags(mut self, flags: impl IntoIterator<Item = (u8, u8)>) -> Layout {
        self.flags = flags.into_iter().collect();
        if self.flags.iter().all(|(device, model)| device == model) {
            self.flags.clear();
        }
        self
    }

    /// The model's flags `flags` as the device's TIFRn and TIMSKn have them.
    pub fn flags_read(&self, flags: u8) -> u8 {
        if self.flags.is_empty() {
            return flags;
        }
        let set = self.flags.iter().filter(|&&(_, model)| flags & model != 0);
        set.fold(0, |value, (device, _)| value | device)
    }

    /// The flags that `value`, written to the device's TIFRn or TIMSKn, sets,
    /// as the model has them.
    pub fn flags_written(&self, value: u8) -> u8 {
        if self.flags.is_empty() {
            return value;
        }
        let set = self.flags.iter().filter(|&&(device, _)| value & device != 0);
        set.fold(0, |flags, (_, model)| flags | model)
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

    #[test]
    fn flags_where_the_model_has_them_need_no_translation() {
        let layout = Layout::default().with_flags([(1, 1), (2, 2)]);
        assert_eq!(layout, Layout::default());
        assert_eq!((layout.flags_read(3), layout.flags_written(0xFF)), (3, 0xFF));
    }

    #[test]
    fn moved_flags_are_translated_and_the_bits_of_others_left_out() {
        let layout = Layout::default().with_flags([(1 << 1, 1 << 0), (1 << 4, 1 << 1)]);
        assert_eq!([0b00, 0b01, 0b10, 0b11].map(|flags| layout.flags_read(flags)), [0, 2, 16, 18]);
        assert_eq!([0x02, 0x10, 0xFF, 0xED].map(|value| layout.flags_written(value)), [1, 2, 3, 0]);
    }
}
