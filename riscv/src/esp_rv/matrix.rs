//! The interrupt matrix of an ESP32-C3, which maps the peripherals' interrupt
//! sources to the CPU's interrupts 1 to 31, and the interrupt controller behind
//! it, which chooses the one that the CPU takes.
//!
//! ESP32-C3 TRM 1.4, chapter 8 for the matrix and section 1.5 for the
//! controller. Their registers are in one block.
//!
//! An interrupt that a write to a register lets through reaches the CPU 4
//! cycles later: "the Interrupt Controller has a fixed latency of 4 cycles"
//! (section 1.5.3.1). One that a source requests takes 6. That is measured on
//! an ESP32-C3 of revision 0.4 with SYSTEM_CPU_INTR_FROM_CPU_0_REG, from the
//! end of the store to it. The manual gives the latency for a request that is
//! made. One that goes away is gone at once here.

use microsim_core::ComponentFault;

use crate::Size;

/// The offsets of the registers. Section 8.4.
pub mod reg {
    /// INTERRUPT_CORE0_SOURCE_X_MAP_REG of source 0. The others follow.
    pub const MAP: u32 = 0x000;
    pub const INTR_STATUS_0: u32 = 0x0F8;
    pub const INTR_STATUS_1: u32 = 0x0FC;
    pub const CLOCK_GATE: u32 = 0x100;
    pub const CPU_INT_ENABLE: u32 = 0x104;
    pub const CPU_INT_TYPE: u32 = 0x108;
    pub const CPU_INT_CLEAR: u32 = 0x10C;
    pub const CPU_INT_EIP_STATUS: u32 = 0x110;
    /// CPU_INT_PRI_n of interrupt 1. Those of 2 to 31 follow.
    pub const CPU_INT_PRI_1: u32 = 0x118;
    pub const CPU_INT_PRI_31: u32 = 0x190;
    pub const CPU_INT_THRESH: u32 = 0x194;
    pub const INTERRUPT_DATE: u32 = 0x7FC;
}

/// The peripherals' interrupt sources. Section 8.1.
const SOURCES: usize = 62;

/// The CPU's interrupts, 1 to 31. Section 8.3.2.
const INTERRUPTS: u32 = !1;

/// The cycles from a request to the CPU. Section 1.5.3.1.
const LATENCY: u64 = 4;
/// The cycles from a source to the controller. See the module.
const MATRIX_LATENCY: u64 = 2;

const NO_REGISTER: ComponentFault =
    ComponentFault::Unmodelled { what: "an address of the interrupt matrix that has no register" };
const READ_ONLY: ComponentFault =
    ComponentFault::Unmodelled { what: "a write to a read-only register of the interrupt matrix" };
const NOT_A_WORD: ComponentFault =
    ComponentFault::Unmodelled { what: "an access to the interrupt matrix of less than a word" };

/// The matrix and the controller.
#[derive(Clone, Debug)]
pub struct Matrix {
    /// The interrupt that each source is mapped to, or 0.
    map: [u8; SOURCES],
    /// The sources that request an interrupt.
    sources: u64,
    /// The interrupts that a source requests, by bit.
    levels: u32,
    enabled: u32,
    /// The interrupts of the edge type.
    edge: u32,
    clear: u32,
    /// The interrupts that had a rising edge, until that is cleared.
    latched: u32,
    /// Of those, the ones that the CPU took.
    claimed: u32,
    priority: [u8; 32],
    threshold: u8,
    clock_gate: u32,
    date: u32,
    /// The interrupt that is to be taken, or 0, and the cycle from which the
    /// CPU sees it.
    chosen: u32,
    from: u64,
}

impl Default for Matrix {
    fn default() -> Matrix {
        Matrix::new()
    }
}

impl Matrix {
    /// The matrix after a reset.
    pub fn new() -> Matrix {
        Matrix {
            map: [0; SOURCES],
            sources: 0,
            levels: 0,
            enabled: 0,
            edge: 0,
            clear: 0,
            latched: 0,
            claimed: 0,
            priority: [0; 32],
            threshold: 0,
            clock_gate: 1,
            date: 0x0200_7210,
            chosen: 0,
            from: 0,
        }
    }

    /// The peripherals' sources are at the levels `sources` at cycle `now`.
    #[inline]
    pub fn sources_set(&mut self, sources: u64, now: u64) {
        if sources != self.sources {
            self.sources = sources;
            self.settle(now + MATRIX_LATENCY);
        }
    }

    /// The interrupts that the CPU sees at cycle `now`, by bit: one at most.
    #[inline]
    pub fn lines(&self, now: u64) -> u32 {
        if self.chosen != 0 && now >= self.from { 1 << self.chosen } else { 0 }
    }

    /// The cycle from which the CPU sees an interrupt that is to be taken, if
    /// there is one.
    pub fn next_event(&self) -> Option<u64> {
        (self.chosen != 0).then_some(self.from)
    }

    /// The CPU has taken the interrupt that it saw.
    pub fn claim(&mut self) {
        self.claimed |= 1 << self.chosen & self.latched;
    }

    /// The interrupts that are pending, which are those that the controller
    /// lets through: enabled, and with a priority that is not zero and not
    /// below the threshold. Section 1.5.2.
    fn pending(&self) -> u32 {
        let requested = self.levels & !self.edge | self.latched & self.edge;
        let passes = |id: u32| {
            let priority = self.priority[id as usize];
            priority != 0 && priority >= self.threshold
        };
        bits(requested & self.enabled).filter(|&id| passes(id)).fold(0, |set, id| set | 1 << id)
    }

    /// Work out what the controller requests, after a change at cycle `now`.
    fn settle(&mut self, now: u64) {
        let mut levels = 0;
        let mut sources = self.sources;
        while sources != 0 {
            levels |= 1 << self.map[sources.trailing_zeros() as usize];
            sources &= sources - 1;
        }
        levels &= INTERRUPTS;
        // "Determines if an interrupt is enabled to be captured".
        self.latched |= levels & !self.levels & self.edge & self.enabled;
        self.levels = levels;
        // "Interrupts with same priority are statically prioritized by their
        // IDs, lowest ID having highest priority."
        let highest = |id: &u32| (self.priority[*id as usize], 31 - id);
        let chosen = bits(self.pending()).max_by_key(highest).unwrap_or(0);
        if chosen != self.chosen {
            self.chosen = chosen;
            self.from = now + LATENCY;
        }
    }

    /// Read the register at `offset`.
    pub fn read(&self, offset: u32, size: Size) -> Result<u32, ComponentFault> {
        if size != Size::Word {
            return Err(NOT_A_WORD);
        }
        Ok(match offset {
            reg::INTR_STATUS_0 => self.sources as u32,
            reg::INTR_STATUS_1 => (self.sources >> 32) as u32,
            reg::CLOCK_GATE => self.clock_gate,
            reg::CPU_INT_ENABLE => self.enabled,
            reg::CPU_INT_TYPE => self.edge,
            reg::CPU_INT_CLEAR => self.clear,
            reg::CPU_INT_EIP_STATUS => self.pending(),
            reg::CPU_INT_PRI_1..=reg::CPU_INT_PRI_31 => self.priority[id_of(offset)].into(),
            reg::CPU_INT_THRESH => self.threshold.into(),
            reg::INTERRUPT_DATE => self.date,
            _ => (*self.map.get(source_of(offset)).ok_or(NO_REGISTER)?).into(),
        })
    }

    /// Write `value` to the register at `offset`, at cycle `now`.
    pub fn write(
        &mut self,
        offset: u32,
        size: Size,
        value: u32,
        now: u64,
    ) -> Result<(), ComponentFault> {
        if size != Size::Word {
            return Err(NOT_A_WORD);
        }
        match offset {
            reg::INTR_STATUS_0 | reg::INTR_STATUS_1 | reg::CPU_INT_EIP_STATUS => {
                return Err(READ_ONLY);
            }
            reg::CLOCK_GATE => self.clock_gate = value & 1,
            // There is no interrupt 0.
            // TODO: check on hardware whether its bits can be written.
            reg::CPU_INT_ENABLE => self.enabled = value & INTERRUPTS,
            reg::CPU_INT_TYPE => self.edge = value & INTERRUPTS,
            reg::CPU_INT_CLEAR => {
                // "Toggling this will clear the pending state of claimed
                // edge-type interrupts only." One that is not claimed "can be
                // flushed [...] by first clearing the corresponding bit in
                // INTERRUPT_CORE0_CPU_INT_ENABLE_REG".
                // TODO: check on hardware that it is the rise of the bit that
                // clears, and what an edge does while the bit is set.
                let cleared = value & !self.clear & (self.claimed | !self.enabled);
                self.latched &= !cleared;
                self.claimed &= !cleared;
                self.clear = value & INTERRUPTS;
            }
            reg::CPU_INT_PRI_1..=reg::CPU_INT_PRI_31 => {
                self.priority[id_of(offset)] = value as u8 & 0xF;
            }
            reg::CPU_INT_THRESH => self.threshold = value as u8 & 0xF,
            reg::INTERRUPT_DATE => self.date = value & 0x0FFF_FFFF,
            _ => *self.map.get_mut(source_of(offset)).ok_or(NO_REGISTER)? = value as u8 & 0x1F,
        }
        self.settle(now);
        Ok(())
    }
}

/// The interrupt whose priority is at `offset`.
fn id_of(offset: u32) -> usize {
    1 + (offset - reg::CPU_INT_PRI_1) as usize / 4
}

/// The source whose map register is at `offset`, if one is.
fn source_of(offset: u32) -> usize {
    (offset - reg::MAP) as usize / 4
}

/// The bits that are set in `set`, from the lowest.
fn bits(set: u32) -> impl Iterator<Item = u32> {
    (0..32).filter(move |bit| set >> bit & 1 != 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    const ENABLE: u32 = reg::CPU_INT_ENABLE;
    const TYPE: u32 = reg::CPU_INT_TYPE;
    const CLEAR: u32 = reg::CPU_INT_CLEAR;
    const THRESH: u32 = reg::CPU_INT_THRESH;

    /// The priority register of interrupt `id`.
    const fn pri(id: u32) -> u32 {
        reg::CPU_INT_PRI_1 + 4 * (id - 1)
    }

    /// The map register of source `source`.
    const fn map(source: u32) -> u32 {
        reg::MAP + 4 * source
    }

    /// Long after any change.
    const LATER: u64 = 1_000_000;

    /// A matrix with these registers written at cycle 0.
    fn matrix(registers: &[(u32, u32)]) -> Matrix {
        let mut matrix = Matrix::new();
        for &(offset, value) in registers {
            matrix.write(offset, Size::Word, value, 0).unwrap();
        }
        matrix
    }

    fn read(matrix: &Matrix, offset: u32) -> u32 {
        matrix.read(offset, Size::Word).unwrap()
    }

    /// TRM sections 8.3.3.1 and 8.3.3.3: a source is allocated to an interrupt,
    /// or to none with its register cleared.
    #[test]
    fn a_source_requests_the_interrupt_it_is_mapped_to() {
        let mut matrix = matrix(&[(map(16), 5), (ENABLE, 1 << 5), (pri(5), 1)]);
        matrix.sources_set(1 << 16, 0);
        assert_eq!(matrix.lines(LATER), 1 << 5);
        matrix.write(map(16), Size::Word, 0, 0).unwrap();
        assert_eq!(matrix.lines(LATER), 0);
    }

    /// TRM section 8.3.3.2: "Any of these sources can trigger CPU Interrupt_P".
    #[test]
    fn several_sources_share_an_interrupt() {
        let mut matrix = matrix(&[(map(0), 31), (map(61), 31), (ENABLE, 1 << 31), (pri(31), 1)]);
        for source in [0, 61] {
            matrix.sources_set(1 << source, 0);
            assert_eq!(matrix.lines(LATER), 1 << 31, "{source}");
        }
    }

    /// TRM section 8.3.4, whether the source is mapped or not.
    #[test]
    fn the_status_has_the_sources_that_request_an_interrupt() {
        let mut matrix = Matrix::new();
        matrix.sources_set(1 << 61 | 1 << 32 | 1 << 16, 0);
        assert_eq!(read(&matrix, reg::INTR_STATUS_0), 1 << 16);
        assert_eq!(read(&matrix, reg::INTR_STATUS_1), 1 << 29 | 1);
    }

    /// TRM section 1.5.2, priority: "Enabled interrupts with priorities zero or
    /// less than the threshold value [...] are masked."
    #[test]
    fn an_interrupt_needs_its_enable_bit_and_a_priority_of_the_threshold() {
        let cases = [
            (1 << 3, 4, 4, true),
            (1 << 3, 15, 4, true),
            (1 << 3, 3, 4, false),
            (1 << 3, 0, 0, false),
            (1 << 3, 1, 0, true),
            (0, 15, 0, false),
        ];
        for (enable, priority, threshold, passes) in cases {
            let mut matrix =
                matrix(&[(map(0), 3), (ENABLE, enable), (pri(3), priority), (THRESH, threshold)]);
            matrix.sources_set(1, 0);
            let expected = if passes { 1 << 3 } else { 0 };
            let case = format!("{enable:#x}, {priority}, {threshold}");
            assert_eq!(matrix.lines(LATER), expected, "{case}");
            assert_eq!(read(&matrix, reg::CPU_INT_EIP_STATUS), expected, "{case}");
        }
    }

    /// TRM section 1.5.2, priority: the highest first, and among equal ones the
    /// lowest ID.
    #[test]
    fn the_highest_priority_and_then_the_lowest_id_is_chosen() {
        let mut matrix = matrix(&[
            (map(0), 3),
            (map(1), 7),
            (map(2), 9),
            (ENABLE, u32::MAX),
            (pri(3), 1),
            (pri(7), 2),
            (pri(9), 2),
        ]);
        matrix.sources_set(0b111, 0);
        assert_eq!(matrix.lines(LATER), 1 << 7);
        assert_eq!(read(&matrix, reg::CPU_INT_EIP_STATUS), 1 << 3 | 1 << 7 | 1 << 9);
    }

    /// TRM section 1.5.3.1: "any interrupt that is asserted to the controller
    /// will take exactly 4 cycles before the CPU starts processing the
    /// interrupt". A source reaches the controller 2 cycles after it requests
    /// one, measured on an ESP32-C3 of revision 0.4.
    #[test]
    fn an_interrupt_reaches_the_cpu_after_6_cycles() {
        let mut matrix = matrix(&[(map(0), 1), (ENABLE, 2), (pri(1), 1)]);
        matrix.sources_set(1, 100);
        assert_eq!((matrix.lines(105), matrix.lines(106)), (0, 2));
        assert_eq!(matrix.next_event(), Some(106));
        matrix.sources_set(0, 110);
        assert_eq!((matrix.lines(110), matrix.next_event()), (0, None));
    }

    /// TRM section 1.5.2, type and clear state.
    #[test]
    fn an_edge_stays_pending_until_it_is_claimed_and_cleared() {
        let mut matrix = matrix(&[(map(0), 1), (ENABLE, 2), (pri(1), 1), (TYPE, 2)]);
        matrix.sources_set(1, 0);
        matrix.sources_set(0, 0);
        assert_eq!(matrix.lines(LATER), 2);
        // Not claimed yet.
        matrix.write(CLEAR, Size::Word, 2, 0).unwrap();
        matrix.write(CLEAR, Size::Word, 0, 0).unwrap();
        assert_eq!(matrix.lines(LATER), 2);
        matrix.claim();
        matrix.write(CLEAR, Size::Word, 2, 0).unwrap();
        matrix.write(CLEAR, Size::Word, 0, 0).unwrap();
        assert_eq!(matrix.lines(LATER), 0);
        // The next edge.
        matrix.sources_set(1, 0);
        assert_eq!(matrix.lines(LATER), 2);
    }

    /// TRM section 1.5.2, clear state: one that is not claimed is flushed with
    /// its enable bit clear.
    #[test]
    fn a_disabled_edge_is_flushed() {
        let mut matrix = matrix(&[(map(0), 1), (ENABLE, 2), (pri(1), 1), (TYPE, 2)]);
        matrix.sources_set(1, 0);
        for (offset, value) in [(ENABLE, 0), (CLEAR, 2), (CLEAR, 0), (ENABLE, 2)] {
            matrix.write(offset, Size::Word, value, 0).unwrap();
        }
        assert_eq!(matrix.lines(LATER), 0);
    }

    /// TRM section 1.5.2, clear state: "Pending state of a level type interrupt
    /// is unaffected by this and must be cleared from source."
    #[test]
    fn a_level_is_cleared_at_its_source() {
        let mut matrix = matrix(&[(map(0), 1), (ENABLE, 2), (pri(1), 1)]);
        matrix.sources_set(1, 0);
        matrix.claim();
        matrix.write(CLEAR, Size::Word, 2, 0).unwrap();
        assert_eq!(matrix.lines(LATER), 2);
    }

    /// TRM section 8.5: the fields of the registers, and what they read after a
    /// reset.
    #[test]
    fn the_registers_have_the_bits_of_their_fields() {
        let mut matrix = Matrix::new();
        let registers = [
            (map(0), 0, 0x1F),
            (map(61), 0, 0x1F),
            (reg::CLOCK_GATE, 1, 1),
            (pri(1), 0, 0xF),
            (pri(31), 0, 0xF),
            (THRESH, 0, 0xF),
            (reg::INTERRUPT_DATE, 0x0200_7210, 0x0FFF_FFFF),
        ];
        for (offset, reset, written) in registers {
            assert_eq!(read(&matrix, offset), reset, "{offset:#x}");
            matrix.write(offset, Size::Word, u32::MAX, 0).unwrap();
            assert_eq!(read(&matrix, offset), written, "{offset:#x}");
        }
    }

    #[test]
    fn what_has_no_register_faults() {
        let mut matrix = Matrix::new();
        assert_eq!(matrix.read(0x114, Size::Word), Err(NO_REGISTER));
        assert_eq!(matrix.read(0x198, Size::Word), Err(NO_REGISTER));
        assert_eq!(matrix.write(reg::INTR_STATUS_0, Size::Word, 0, 0), Err(READ_ONLY));
        assert_eq!(matrix.read(map(0), Size::Byte), Err(NOT_A_WORD));
    }
}
