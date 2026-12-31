//! A peripheral of a chip that lacks bits or registers which the peripheral's
//! model has.
//!
//! Chips of a series often have the same peripherals, the smaller ones with
//! parts left out, such as the DMA enable bits on a chip without a DMA. One
//! model then does for all of them. [`add`] puts a guard in front of it that
//! refuses what the chip lacks.

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Signal, Size};

use crate::apb::Word;
use crate::{Context, Names, PeripheralDescription};

/// What a chip lacks of a register that a model has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lack {
    /// The register: any access to it is a fault.
    Register,
    /// These bits: a write that sets one is a fault.
    Bits(u32),
    /// These flags, which the model may set: they read as 0. Firmware may write
    /// 1 to them, as it does to the flags that it does not clear.
    Flags(u32),
    /// These values of a field, each with the field's mask: a write of one is
    /// the fault that the text names. A field lies within a byte.
    Values(&'static [(u32, u32)], &'static str),
}

/// Refuse what `lacks` lists of the peripheral `description`, whose model has
/// been added: by the offset of a register, what the chip lacks of it.
pub fn add(description: &PeripheralDescription, lacks: &'static [(u32, Lack)], cx: &mut Context) {
    let id = cx.builder.find(&description.name).expect("the peripheral was added");
    let (base, names) = (description.base, Names::new(description));
    cx.builder.wrap(id, |inner| Lacking { inner, base, names, lacks });
}

/// The guard in front of a model.
struct Lacking {
    inner: Box<dyn Peripheral>,
    base: u32,
    names: Names,
    lacks: &'static [(u32, Lack)],
}

impl Lacking {
    /// What the chip lacks of the word at `addr`, unless it is all of it.
    fn lacked(&self, addr: u32) -> Result<Lack, PeripheralFault> {
        let found = self.lacks.iter().find(|&&(offset, _)| self.base + offset == addr & !3);
        match found {
            Some((_, Lack::Register)) => Err(self.names.no_model(addr - self.base)),
            Some(&(_, lack)) => Ok(lack),
            None => Ok(Lack::Bits(0)),
        }
    }
}

impl MemoryMapped for Lacking {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let lacked = self.lacked(addr)?;
        let value = self.inner.read(addr, size, cx)?;
        Ok(match lacked {
            Lack::Flags(flags) => value & !Word::of(addr, size).read(flags),
            _ => value,
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let word = Word::of(addr, size);
        let written = word.written(value) & word.covered;
        let what = match self.lacked(addr)? {
            Lack::Bits(bits) if written & bits != 0 => {
                Some("setting a bit that this chip lacks, but others of its series have")
            }
            Lack::Values(values, what) => {
                let is_lacked =
                    |&(field, value)| word.covered & field != 0 && written & field == value;
                values.iter().any(is_lacked).then_some(what)
            }
            _ => None,
        };
        if let Some(what) = what {
            return Err(PeripheralFault::Unmodelled { what });
        }
        self.inner.write(addr, size, value, cx)
    }
}

/// Everything but the accesses goes to the model. The lint has every method be
/// here, as a default would answer for the model.
#[deny(clippy::missing_trait_methods)]
impl Peripheral for Lacking {
    fn poll(&mut self, cx: &mut BusCx) {
        self.inner.poll(cx);
    }

    fn polled_when_shared_changes(&self) -> bool {
        self.inner.polled_when_shared_changes()
    }

    fn runs_between_edges(&self) -> bool {
        self.inner.runs_between_edges()
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        self.inner.interrupts(cycle)
    }

    fn interrupt_sources(&self, line: u32, cycle: u64) -> u32 {
        self.inner.interrupt_sources(line, cycle)
    }

    fn reads_interrupt_sources(&self) -> bool {
        self.inner.reads_interrupt_sources()
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) {
        self.inner.acknowledge(vector, cx);
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.inner.sleep(mode, cx)
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.inner.signal(signal, cx)
    }

    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        self.inner.reset_requested(cx)
    }

    fn waker_set(&mut self, waker: Waker) {
        self.inner.waker_set(waker);
    }

    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.inner.reset(cause, cx)
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.inner.reset_alone(cx)
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::{Clock, Sim};

    use super::*;

    /// Two words of memory.
    struct Memory([u32; 2]);

    impl MemoryMapped for Memory {
        fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(Word::of(addr, size).read(self.0[(addr >> 2 & 1) as usize]))
        }

        fn write(
            &mut self,
            addr: u32,
            size: Size,
            value: u32,
            _: &mut BusCx,
        ) -> Result<(), PeripheralFault> {
            let (word, held) = (Word::of(addr, size), &mut self.0[(addr >> 2 & 1) as usize]);
            *held = *held & !word.covered | word.written(value) & word.covered;
            Ok(())
        }
    }

    impl Peripheral for Memory {
        fn poll(&mut self, _: &mut BusCx) {}

        fn polled_when_shared_changes(&self) -> bool {
            false
        }
    }

    #[test]
    fn a_model_that_ignores_what_the_peripherals_share_still_does() {
        let names = Names { registers: vec![] };
        let guard = Lacking { inner: Box::new(Memory([0; 2])), base: 0x4000, names, lacks: &[] };
        assert!(!guard.polled_when_shared_changes());
    }

    /// A write is refused if it gives a field a lacked value, whatever its
    /// width. One of another value goes to the model, and so does one that does
    /// not cover the field.
    #[test]
    fn writing_a_lacked_value_of_a_field_is_refused_by_its_name() {
        const LACKS: &[(u32, Lack)] = &[(0, Lack::Values(&[(0xF0, 0xB0), (0xF00, 0)], "AF11"))];
        let names = Names { registers: vec![(0, 4, "CR".into())] };
        let inner = Box::new(Memory([0; 2]));
        let mut guard = Lacking { inner, base: 0x4000, names, lacks: LACKS };
        let (sim, clock, mut effects) = (Sim::new(), Clock::new(8_000_000), vec![]);
        let mut cx = BusCx::new(1, sim.nets(), &clock, &mut effects);
        for (addr, size, value) in
            [(0x4000, Size::Word, 0x1B0), (0x4000, Size::Byte, 0xB5), (0x4001, Size::Byte, 0xF0)]
        {
            let refused = Err(PeripheralFault::Unmodelled { what: "AF11" });
            assert_eq!(guard.write(addr, size, value, &mut cx), refused, "{addr:#x} {size:?}");
        }
        for (addr, size, value) in
            [(0x4000, Size::Word, 0xB1A0), (0x4000, Size::Byte, 0xAB), (0x4001, Size::Byte, 0x0B)]
        {
            assert_eq!(guard.write(addr, size, value, &mut cx), Ok(()), "{addr:#x} {size:?}");
        }
    }

    /// A write is refused if it sets a lacked bit, whatever its width. One that
    /// leaves them clear goes to the model, and so does a read.
    #[test]
    fn setting_a_lacked_bit_is_refused_and_the_rest_reaches_the_model() {
        let names = Names { registers: vec![(0, 4, "CR".into())] };
        let inner = Box::new(Memory([0; 2]));
        let mut guard = Lacking { inner, base: 0x4000, names, lacks: &[(0, Lack::Bits(0x0100))] };
        let (sim, clock, mut effects) = (Sim::new(), Clock::new(8_000_000), vec![]);
        let mut cx = BusCx::new(1, sim.nets(), &clock, &mut effects);
        for (addr, size, value) in
            [(0x4000, Size::Word, 0x0180), (0x4000, Size::Half, 0x0100), (0x4001, Size::Byte, 1)]
        {
            assert!(guard.write(addr, size, value, &mut cx).is_err(), "{addr:#x} {size:?}");
        }
        guard.write(0x4000, Size::Word, 0xFFFF_FEFF, &mut cx).unwrap();
        // The copies of a byte in the other lanes set nothing.
        guard.write(0x4000, Size::Byte, 0x55, &mut cx).unwrap();
        assert_eq!(guard.read(0x4000, Size::Word, &mut cx), Ok(0xFFFF_FE55));
    }

    /// A flag that is lacked reads as 0 in any width, and a write of 1 to it
    /// goes to the model.
    #[test]
    fn a_lacked_flag_reads_as_0_and_may_be_written() {
        let names = Names { registers: vec![] };
        let inner = Box::new(Memory([0x0301, 0]));
        let mut guard = Lacking { inner, base: 0x4000, names, lacks: &[(0, Lack::Flags(0x0200))] };
        let (sim, clock, mut effects) = (Sim::new(), Clock::new(8_000_000), vec![]);
        let mut cx = BusCx::new(1, sim.nets(), &clock, &mut effects);
        assert_eq!(guard.read(0x4000, Size::Word, &mut cx), Ok(0x0101));
        assert_eq!(guard.read(0x4001, Size::Byte, &mut cx), Ok(0x01));
        guard.write(0x4000, Size::Word, 0x0200, &mut cx).unwrap();
        assert_eq!(guard.read(0x4000, Size::Word, &mut cx), Ok(0));
    }

    /// A register that is lacked is refused altogether.
    #[test]
    fn a_lacked_register_is_neither_read_nor_written() {
        let names = Names { registers: vec![] };
        let inner = Box::new(Memory([0; 2]));
        let mut guard = Lacking { inner, base: 0x4000, names, lacks: &[(4, Lack::Register)] };
        let (sim, clock, mut effects) = (Sim::new(), Clock::new(8_000_000), vec![]);
        let mut cx = BusCx::new(1, sim.nets(), &clock, &mut effects);
        let fault = PeripheralFault::NoModel { register: None, offset: 4 };
        assert_eq!(guard.read(0x4004, Size::Word, &mut cx), Err(fault.clone()));
        assert_eq!(guard.write(0x4004, Size::Word, 0, &mut cx), Err(fault));
    }
}
