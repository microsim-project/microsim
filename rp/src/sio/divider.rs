//! The integer divider of a processor: RP2040 datasheet section 2.3.1.5.
//!
//! A write to an operand starts a calculation, signed or unsigned by the
//! register written, and drops the one under way. The results are there on
//! the 9th cycle after it. A write to a result stops the calculation, so
//! that an interrupt handler can save the divider's state and restore it.
//!
//! The results are "undefined while CSR_READY is low" (tables 45 and 46). A
//! read of one then is a finding.
//!
//! It does not say what a division by zero gives, nor the signed division of
//! 0x8000_0000 by -1, whose quotient has no 32 bits. The model has what an
//! RP2040 B1 gives.
//!
//! Not modelled, and a fault once the result is read: what a calculation leaves
//! in one result when a write to the other stops it. An RP2040 B1 leaves there
//! how far it had come.

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;

use crate::bus::Refused;

const UDIVIDEND: u32 = 0x060;
const UDIVISOR: u32 = 0x064;
const SDIVIDEND: u32 = 0x068;
const SDIVISOR: u32 = 0x06C;
const QUOTIENT: u32 = 0x070;
const REMAINDER: u32 = 0x074;
const CSR: u32 = 0x078;

/// The divider's first and last register.
pub(super) const FIRST: u32 = UDIVIDEND;
pub(super) const LAST: u32 = CSR;

// DIV_CSR, table 47.
const READY: u32 = 1 << 0;
const DIRTY: u32 = 1 << 1;

/// "The divider calculates the quotient / and remainder % of this division
/// over the next 8 cycles, and on the 9th cycle the results can be read"
/// (section 2.3.1.5).
///
/// The first of the 8 begins at the edge at which the write takes effect.
const CYCLES: u64 = 8;

const STOPPED: &str = "a result of a calculation that a write to the other result stopped";

/// A result, or why the datasheet does not give it.
type Value = Result<u32, &'static str>;

pub(super) struct Divider {
    dividend: u32,
    divisor: u32,
    quotient: Value,
    remainder: Value,
    /// The cycle from which the results can be read.
    ready: u64,
    dirty: bool,
}

/// The registers reset to 0 (tables 41 to 46), and DIV_CSR to READY.
impl Default for Divider {
    fn default() -> Self {
        Divider {
            dividend: 0,
            divisor: 0,
            quotient: Ok(0),
            remainder: Ok(0),
            ready: 0,
            dirty: false,
        }
    }
}

/// The quotient and the remainder of a division.
///
/// One by zero has all ones as its quotient, or 1 if the dividend is negative,
/// and the dividend as its remainder.
fn divide(dividend: u32, divisor: u32, signed: bool) -> (u32, u32) {
    if divisor == 0 {
        let negative = signed && dividend.cast_signed() < 0;
        return (if negative { 1 } else { u32::MAX }, dividend);
    }
    if !signed {
        return (dividend / divisor, dividend % divisor);
    }
    // "QUOTIENT is negative when the signs of DIVIDEND and DIVISOR differ", and
    // "REMAINDER is negative only when DIVIDEND is negative" (tables 45 and
    // 46), as in C.
    let (dividend, divisor) = (dividend.cast_signed(), divisor.cast_signed());
    let (quotient, remainder) = (dividend.wrapping_div(divisor), dividend.wrapping_rem(divisor));
    (quotient.cast_unsigned(), remainder.cast_unsigned())
}

impl Divider {
    fn is_ready(&self, cx: &BusCx) -> bool {
        cx.cycle >= self.ready
    }

    fn result(&self, value: Value, by: &'static str, cx: &mut BusCx) -> Result<u32, Refused> {
        if !self.is_ready(cx) {
            cx.report(Finding::undefined_register(cx.time(), by));
            return Ok(0);
        }
        value.map_err(Refused::Unmodelled)
    }

    pub(super) fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            // "aliases of the same internal register" (table 41).
            UDIVIDEND | SDIVIDEND => Ok(self.dividend),
            UDIVISOR | SDIVISOR => Ok(self.divisor),
            QUOTIENT => {
                let quotient = self.result(self.quotient, "the SIO's DIV_QUOTIENT", cx)?;
                self.dirty = false;
                Ok(quotient)
            }
            REMAINDER => self.result(self.remainder, "the SIO's DIV_REMAINDER", cx),
            CSR => {
                let ready = if self.is_ready(cx) { READY } else { 0 };
                Ok(ready | if self.dirty { DIRTY } else { 0 })
            }
            _ => Err(Refused::NoModel),
        }
    }

    pub(super) fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            UDIVIDEND | SDIVIDEND => self.dividend = value,
            UDIVISOR | SDIVISOR => self.divisor = value,
            QUOTIENT | REMAINDER => {
                // "This halts any in-progress calculation and sets the
                // CSR_READY and CSR_DIRTY flags" (tables 45 and 46).
                if !self.is_ready(cx) {
                    (self.quotient, self.remainder) = (Err(STOPPED), Err(STOPPED));
                    self.ready = cx.cycle;
                }
                let result =
                    if offset == QUOTIENT { &mut self.quotient } else { &mut self.remainder };
                *result = Ok(value);
                self.dirty = true;
                return Ok(());
            }
            // Read-only in table 47, which does not say what a write does.
            CSR => return Err(Refused::Unmodelled("a write to the read-only DIV_CSR")),
            _ => return Err(Refused::NoModel),
        }
        // "A new calculation begins immediately with every write to an
        // operand register", and its signedness "is determined by whether
        // SDIVIDEND or UDIVIDEND is written" (section 2.3.1.5).
        let signed = matches!(offset, SDIVIDEND | SDIVISOR);
        let (quotient, remainder) = divide(self.dividend, self.divisor, signed);
        (self.quotient, self.remainder) = (Ok(quotient), Ok(remainder));
        self.ready = cx.cycle + CYCLES;
        self.dirty = true;
        Ok(())
    }
}

/// Against the RP2040 datasheet, build 4c5ccacb2c2f.
#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_asm::thumb_asm;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

    use super::*;
    use crate::tests::{chip_running, code, in_u1};

    const SIO: u32 = 0xD000_0000;
    const SRAM: u32 = 0x2000_0000;

    /// A chip whose core sleeps, so that time passes one cycle at a time.
    fn chip() -> Standalone {
        chip_running(&code(thumb_asm!("wfi")))
    }

    fn write(chip: &mut Standalone, register: u32, value: u32) {
        chip.write(SIO + register, Size::Word, value).unwrap();
    }

    #[track_caller]
    fn read(chip: &mut Standalone, register: u32) -> u32 {
        chip.read(SIO + register, Size::Word).unwrap()
    }

    fn wait(chip: &mut Standalone, cycles: u64) {
        let cycle = chip.cycles() + cycles;
        chip.advance_to(chip.time_of_cycle(cycle)).unwrap();
    }

    /// The quotient and the remainder of a division by the registers
    /// `operands`, for the dividend and the divisor.
    #[track_caller]
    fn divided(operands: [u32; 2], dividend: u32, divisor: u32) -> (u32, u32) {
        let mut chip = chip();
        write(&mut chip, operands[0], dividend);
        write(&mut chip, operands[1], divisor);
        wait(&mut chip, 20);
        let remainder = read(&mut chip, REMAINDER);
        (read(&mut chip, QUOTIENT), remainder)
    }

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "SIO".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// Section 2.3.1.5: "The divider calculates the quotient / and remainder
    /// %".
    #[test]
    fn an_unsigned_division_gives_the_quotient_and_the_remainder() {
        let unsigned = |dividend, divisor| divided([UDIVIDEND, UDIVISOR], dividend, divisor);
        assert_eq!(unsigned(100, 7), (14, 2));
        assert_eq!(unsigned(0xFFFF_FFFE, 2), (0x7FFF_FFFF, 0));
        assert_eq!(unsigned(5, 0xFFFF_FFFE), (0, 5));
        assert_eq!(unsigned(0x8000_0000, 0xFFFF_FFFF), (0, 0x8000_0000));
    }

    /// Table 45: "QUOTIENT is negative when the signs of DIVIDEND and DIVISOR
    /// differ". Table 46: "REMAINDER is negative only when DIVIDEND is
    /// negative".
    #[test]
    fn a_signed_division_has_the_remainder_take_the_sign_of_the_dividend() {
        let signed = |dividend: i32, divisor: i32| {
            let operands = [SDIVIDEND, SDIVISOR];
            let (quotient, remainder) =
                divided(operands, dividend.cast_unsigned(), divisor.cast_unsigned());
            (quotient.cast_signed(), remainder.cast_signed())
        };
        assert_eq!(signed(100, 7), (14, 2));
        assert_eq!(signed(-100, 7), (-14, -2));
        assert_eq!(signed(100, -7), (-14, 2));
        assert_eq!(signed(-100, -7), (14, -2));
        assert_eq!(signed(i32::MIN, 1), (i32::MIN, 0));
    }

    /// Section 2.3.1.5: "on the 9th cycle the results can be read". Table 47:
    /// READY "Reads as 0 when a calculation is in progress, 1 otherwise".
    #[test]
    fn the_results_are_ready_on_the_9th_cycle() {
        let mut chip = chip();
        assert_eq!(read(&mut chip, CSR), READY);
        write(&mut chip, UDIVIDEND, 100);
        write(&mut chip, UDIVISOR, 7);
        assert_eq!(read(&mut chip, CSR), DIRTY);
        wait(&mut chip, 7);
        assert_eq!(read(&mut chip, CSR), DIRTY);
        wait(&mut chip, 1);
        assert_eq!(read(&mut chip, CSR), DIRTY | READY);
        assert_eq!(read(&mut chip, REMAINDER), 2);
        assert_eq!(read(&mut chip, QUOTIENT), 14);
    }

    /// Tables 45 and 46: "Contents undefined while CSR_READY is low".
    #[test]
    fn a_result_read_too_soon_is_a_finding() {
        for (register, name) in
            [(QUOTIENT, "the SIO's DIV_QUOTIENT"), (REMAINDER, "the SIO's DIV_REMAINDER")]
        {
            let mut chip = chip();
            write(&mut chip, UDIVISOR, 7);
            wait(&mut chip, 7);
            let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
                chip.read(SIO + register, Size::Word)
            else {
                panic!("no finding for {name}");
            };
            assert_eq!((kind, by), (FindingKind::UndefinedRegister, name));
        }
    }

    /// Section 2.3.1.5: "a new operand write immediately squashes any
    /// calculation currently in progress".
    #[test]
    fn a_write_to_an_operand_starts_the_calculation_again() {
        let mut chip = chip();
        write(&mut chip, UDIVIDEND, 100);
        write(&mut chip, UDIVISOR, 7);
        wait(&mut chip, 5);
        write(&mut chip, UDIVIDEND, 50);
        wait(&mut chip, 7);
        assert_eq!(read(&mut chip, CSR) & READY, 0);
        wait(&mut chip, 1);
        assert_eq!((read(&mut chip, REMAINDER), read(&mut chip, QUOTIENT)), (1, 7));
    }

    /// Section 2.3.1.5: "when dividing many numbers by the same divisor, only
    /// xDIVISOR needs to be written, and the signedness of each calculation is
    /// determined by whether SDIVIDEND or UDIVIDEND is written". The first of
    /// these says DIVISOR and can only mean DIVIDEND.
    #[test]
    fn the_operand_written_last_has_the_division_signed_or_not() {
        let mut chip = chip();
        write(&mut chip, UDIVISOR, 16);
        write(&mut chip, SDIVIDEND, 0xFFFF_FF00);
        wait(&mut chip, 9);
        assert_eq!(read(&mut chip, QUOTIENT), 0xFFFF_FFF0);
        write(&mut chip, UDIVIDEND, 0xFFFF_FF00);
        wait(&mut chip, 9);
        assert_eq!(read(&mut chip, QUOTIENT), 0x0FFF_FFF0);
        write(&mut chip, SDIVISOR, 16);
        wait(&mut chip, 9);
        assert_eq!(read(&mut chip, QUOTIENT), 0xFFFF_FFF0);
    }

    /// Table 41: "UDIVIDEND/SDIVIDEND are aliases of the same internal
    /// register", and table 42 likewise.
    #[test]
    fn the_signed_and_unsigned_operands_are_the_same_registers() {
        let mut chip = chip();
        write(&mut chip, UDIVIDEND, 100);
        write(&mut chip, SDIVISOR, 7);
        assert_eq!((read(&mut chip, UDIVIDEND), read(&mut chip, SDIVIDEND)), (100, 100));
        assert_eq!((read(&mut chip, UDIVISOR), read(&mut chip, SDIVISOR)), (7, 7));
    }

    /// Table 47: DIRTY "Changes to 1 when any register is written, and back to
    /// 0 when QUOTIENT is read".
    #[test]
    fn the_divider_is_dirty_from_a_write_to_a_read_of_the_quotient() {
        for register in [UDIVIDEND, UDIVISOR, SDIVIDEND, SDIVISOR, QUOTIENT, REMAINDER] {
            let mut chip = chip();
            write(&mut chip, UDIVISOR, 1);
            wait(&mut chip, 9);
            read(&mut chip, QUOTIENT);
            assert_eq!(read(&mut chip, CSR), READY);
            write(&mut chip, register, 1);
            wait(&mut chip, 9);
            assert_eq!(read(&mut chip, CSR), READY | DIRTY, "{register:#x}");
            read(&mut chip, REMAINDER);
            assert_eq!(read(&mut chip, CSR), READY | DIRTY, "{register:#x}");
            read(&mut chip, QUOTIENT);
            assert_eq!(read(&mut chip, CSR), READY, "{register:#x}");
        }
    }

    /// Tables 45 and 46: a result "can be written to directly, for context
    /// save/restore purposes. This halts any in-progress calculation and sets
    /// the CSR_READY and CSR_DIRTY flags".
    #[test]
    fn the_results_can_be_restored_over_a_calculation() {
        let mut chip = chip();
        write(&mut chip, UDIVIDEND, 100);
        write(&mut chip, UDIVISOR, 7);
        write(&mut chip, REMAINDER, 0x1234);
        assert_eq!(read(&mut chip, CSR), READY | DIRTY);
        write(&mut chip, QUOTIENT, 0x5678);
        wait(&mut chip, 20);
        assert_eq!(read(&mut chip, REMAINDER), 0x1234);
        assert_eq!(read(&mut chip, QUOTIENT), 0x5678);
    }

    /// Tables 45 and 46 do not say what the calculation leaves in the result
    /// that is not written. One that had finished stays.
    #[test]
    fn the_other_result_of_a_stopped_calculation_is_not_modelled() {
        let mut chip = chip();
        write(&mut chip, UDIVISOR, 7);
        write(&mut chip, REMAINDER, 1);
        assert_eq!(chip.read(SIO + QUOTIENT, Size::Word), Err(unmodelled(STOPPED)));

        let mut chip = self::chip();
        write(&mut chip, UDIVISOR, 7);
        write(&mut chip, UDIVIDEND, 100);
        wait(&mut chip, 9);
        write(&mut chip, REMAINDER, 1);
        assert_eq!(read(&mut chip, QUOTIENT), 14);
    }

    /// Section 2.3.1.5 does not say what a division by zero gives. These are
    /// the results of an RP2040 B1.
    #[test]
    fn a_division_by_zero_leaves_the_dividend_as_the_remainder() {
        let dividends = [0, 1, 7, 0x7FFF_FFFF, 0x8000_0000, 0xFFFF_FFF9, 0xFFFF_FFFF, 0x1234_5678];
        for dividend in dividends {
            let unsigned = divided([UDIVIDEND, UDIVISOR], dividend, 0);
            assert_eq!(unsigned, (0xFFFF_FFFF, dividend), "{dividend:#x}");
            let quotient = if dividend >= 0x8000_0000 { 1 } else { 0xFFFF_FFFF };
            let signed = divided([SDIVIDEND, SDIVISOR], dividend, 0);
            assert_eq!(signed, (quotient, dividend), "{dividend:#x}");
        }
    }

    /// Nor does it say what the one gives whose quotient has no 32 bits. This
    /// is the result of an RP2040 B1.
    #[test]
    fn the_most_negative_number_divided_by_minus_1_is_itself() {
        let results = divided([SDIVIDEND, SDIVISOR], 0x8000_0000, 0xFFFF_FFFF);
        assert_eq!(results, (0x8000_0000, 0));
    }

    /// Table 47 has DIV_CSR as read-only and does not say what a write does.
    #[test]
    fn a_write_to_the_status_is_not_modelled() {
        assert_eq!(
            chip().write(SIO + CSR, Size::Word, 0),
            Err(unmodelled("a write to the read-only DIV_CSR"))
        );
    }

    /// Tables 41 to 47: the registers reset to 0, and READY to 1.
    #[test]
    fn a_reset_of_the_chip_resets_the_divider() {
        let mut chip = chip();
        write(&mut chip, UDIVIDEND, 100);
        write(&mut chip, UDIVISOR, 7);
        chip.reset(Reset::External).unwrap();
        assert_eq!(read(&mut chip, CSR), READY);
        for register in [UDIVIDEND, UDIVISOR, SDIVIDEND, SDIVISOR, REMAINDER, QUOTIENT] {
            assert_eq!(read(&mut chip, register), 0, "{register:#x}");
        }
    }

    /// Firmware divides by writing the operands, waiting 8 cycles and reading
    /// the remainder and then the quotient, as section 2.3.1.5 has it:
    /// "software can insert a fixed 8-cycle delay".
    #[test]
    fn firmware_divides_with_a_fixed_delay_of_8_cycles() {
        let mut chip = chip_running(&code(thumb_asm!(
            "
                ldr r3, 2f
                ldr r4, 3f
                ldr r0, 4f
                movs r1, #7
                str r0, [r3, #0x68]
                str r1, [r3, #0x6C]
                b 1f
            1:  b 1f
            1:  b 1f
            1:  b 1f
            1:  ldr r1, [r3, #0x74]
                ldr r0, [r3, #0x70]
                str r0, [r4]
                str r1, [r4, #4]
                b .
                .p2align 2
            2:  .word 0xD0000000
            3:  .word 0x20000000
            4:  .word -100
            "
        )));
        wait(&mut chip, 100);
        let results = [0, 4].map(|offset| chip.read(SRAM + offset, Size::Word).unwrap());
        assert_eq!(results.map(u32::cast_signed), [-14, -2]);
        assert_eq!(chip.sim.findings(), []);
    }
}
