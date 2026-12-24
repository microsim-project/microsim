//! IT blocks: up to four instructions under a condition.

use super::Thumb2;

/// ITSTATE: the condition and the length of the IT block being run, 0
/// outside one (DDI 0403E.e A7.3.3).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct ItState(pub(crate) u8);

impl ItState {
    /// The state that the IT instruction `op` starts, or `None` where its
    /// condition is UNPREDICTABLE (A7.7.38).
    pub(crate) fn start(op: u32) -> Option<ItState> {
        let (firstcond, mask) = (op >> 4 & 0xF, op & 0xF);
        if firstcond == 0xF || (firstcond == 0xE && mask.count_ones() != 1) {
            return None;
        }
        Some(ItState((op & 0xFF) as u8))
    }

    /// EPSR's IT bits, as xPSR has them (B1.4.2 table B1-2).
    pub(crate) fn epsr(self) -> u32 {
        let it = u32::from(self.0);
        (it & 3) << 25 | (it >> 2) << 10
    }

    /// Whether the instruction being run is in an IT block (InITBlock()).
    pub(crate) fn in_block(self) -> bool {
        self.0 & 0xF != 0
    }

    /// Whether the instruction being run is the last of an IT block
    /// (LastInITBlock()).
    pub(crate) fn last(self) -> bool {
        self.0 & 0xF == 0b1000
    }

    /// The condition of the instruction being run.
    pub(crate) fn condition(self) -> u32 {
        u32::from(self.0 >> 4)
    }

    /// Move on to the next instruction of the IT block (ITAdvance()).
    pub(crate) fn advance(&mut self) {
        if self.0 & 7 == 0 {
            self.0 = 0;
        } else {
            self.0 = self.0 & 0xE0 | (self.0 << 1) & 0x1F;
        }
    }
}

/// Whether the 16-bit instruction `op` sets the flags outside an IT block
/// but not in one: data processing other than CMP, CMN and TST (DDI 0403E.e
/// A7.7.38, `setflags = !InITBlock()`).
pub(crate) fn sets_flags_outside_it_blocks(op: u16) -> bool {
    match op >> 11 {
        // Shifts by an immediate, ADDS and SUBS, MOVS and ADDS and SUBS with
        // an 8-bit immediate, but not CMP.
        0b00000..=0b00011 | 0b00100 | 0b00110 | 0b00111 => true,
        // AND to MVN, but not TST, CMP and CMN.
        0b01000 => op >> 10 & 1 == 0 && !matches!(op >> 6 & 0xF, 0x8 | 0xA | 0xB),
        _ => false,
    }
}

/// Check the rules for an instruction in an IT block: some are not
/// allowed there, and a branch only as its last instruction. Breaking
/// them is UNPREDICTABLE, whether the condition passes or not.
pub(crate) fn check<C: Thumb2>(
    core: &C,
    it: ItState,
    op: u16,
    op2: Option<u16>,
) -> Result<(), C::Trap> {
    let not_allowed = match op2 {
        None => {
            op >> 6 == 0 // MOVS Rd, Rm
                || op >> 8 == 0xBF && op & 0xF != 0 // IT
                || op & 0xF500 == 0xB100 // CBZ, CBNZ
                || op & 0xFFEC == 0xB660 // CPS
                || op >> 12 == 0xD && op >> 9 & 7 != 7 // B<c>
        }
        // B<c>.W
        Some(op2) => op >> 11 == 0b11110 && op2 & 0xD000 == 0x8000 && op >> 7 & 7 != 7,
    };
    if not_allowed {
        return Err(core.unpredictable("an instruction not allowed in an IT block"));
    }
    let dn = (op >> 4 & 8) | (op & 7);
    let branches = match op2 {
        None => {
            op >> 11 == 0b11100 // B
                || op >> 8 == 0x47 // BX, BLX
                || (op >> 8 == 0x44 || op >> 8 == 0x46) && dn == 15 // ADD PC, MOV PC
                || op >> 8 == 0xBD // POP with PC
        }
        Some(op2) => {
            op >> 11 == 0b11110 && op2 & 0x9000 == 0x9000 // B.W, BL
                || op & 0xFF70 == 0xF850 && op2 >> 12 == 15 // LDR into PC
                || op & 0xFE50 == 0xE810 && matches!(op >> 7 & 3, 1 | 2) && op2 >> 15 != 0 // LDM with PC
                || op & 0xFFF0 == 0xE8D0 && op2 & 0xE0 == 0 // TBB, TBH
        }
    };
    if branches && !it.last() {
        return Err(core.unpredictable("a branch in an IT block, not as its last instruction"));
    }
    Ok(())
}
