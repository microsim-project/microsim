//! An interpolator of a processor: RP2040 datasheet sections 2.3.1.6 to
//! 2.3.1.9, and section 3.1.10 of the RP2350's.
//!
//! Each of its two lanes shifts, masks and sign-extends an accumulator and adds
//! a base to it. Reading a result at PEEK leaves the accumulators, and at POP
//! writes the lanes' results to them. INTERP0 can blend, and INTERP1 can clamp.
//!
//! "The results are ready on the next cycle" (section 2.3.1.6) after a write,
//! which is the soonest a processor can read one. So they are worked out as
//! they are read.
//!
//! The RP2350's rotates where the RP2040's shifts, "so that left shifts can be
//! synthesised" (erratum RP2350-E1). Bits that it rotates to above the mask set
//! OVERF0 and OVERF1 as any other do, which the erratum is about.
//!
//! Not modelled, and faults:
//!
//! - MASK_MSB below MASK_LSB, which "may cause chip to turn inside-out"
//! - BLEND or CLAMP in a register that does not have it
//! - clamping between bounds the wrong way around, for a value outside both
//!
//! Tables 61 and 62 have ACCUMx_ADD hold bits 23 to 0, but an RP2040 B1 adds
//! all 32 bits of what is written there.

use crate::bus::Refused;

/// The registers of an interpolator, from its first.
const ACCUM0: u32 = 0x00;
const ACCUM1: u32 = 0x04;
const BASE0: u32 = 0x08;
const BASE2: u32 = 0x10;
const POP_LANE0: u32 = 0x14;
const POP_FULL: u32 = 0x1C;
const PEEK_LANE0: u32 = 0x20;
const PEEK_FULL: u32 = 0x28;
const CTRL_LANE0: u32 = 0x2C;
const CTRL_LANE1: u32 = 0x30;
const ACCUM0_ADD: u32 = 0x34;
const ACCUM1_ADD: u32 = 0x38;
const BASE_1AND0: u32 = 0x3C;

/// INTERP0_ACCUM0 and INTERP1_BASE_1AND0, the first and the last register of
/// the two.
pub(super) const FIRST: u32 = 0x080;
pub(super) const LAST: u32 = 0x0FC;
/// How far INTERP1's registers are from INTERP0's.
pub(super) const SIZE: u32 = 0x40;

// CTRL_LANE0 and CTRL_LANE1, tables 59, 60, 75 and 76.
const OVERF: u32 = 1 << 25;
const OVERF1: u32 = 1 << 24;
const OVERF0: u32 = 1 << 23;
const CLAMP: u32 = 1 << 22;
const BLEND: u32 = 1 << 21;
const FORCE_MSB: u32 = 3 << 19;
const ADD_RAW: u32 = 1 << 18;
const CROSS_RESULT: u32 = 1 << 17;
const CROSS_INPUT: u32 = 1 << 16;
const SIGNED: u32 = 1 << 15;
/// The fields that both lanes have.
const LANE: u32 = (1 << 21) - 1;

/// What the lanes give at one time.
struct Results {
    /// The results of the lanes, and the full one.
    lanes: [u32; 2],
    full: u32,
}

pub(super) struct Interpolator {
    /// SHIFT is a "Right-rotate applied to accumulator before masking" (RP2350
    /// table 52).
    rotates: bool,
    accum: [u32; 2],
    base: [u32; 3],
    /// The fields of CTRL_LANE0 and CTRL_LANE1 that can be written.
    ctrl: [u32; 2],
}

impl Interpolator {
    /// One after reset, which rotates an accumulator or else shifts it.
    pub(super) fn new(rotates: bool) -> Interpolator {
        Interpolator { rotates, accum: [0; 2], base: [0; 3], ctrl: [0; 2] }
    }

    /// The accumulator that `lane` works on.
    fn input(&self, lane: usize) -> u32 {
        self.accum[if self.ctrl[lane] & CROSS_INPUT != 0 { 1 - lane } else { lane }]
    }

    /// The accumulator of `lane` shifted, then the mask up to MASK_MSB and the
    /// one from MASK_LSB.
    fn shifted(&self, lane: usize) -> (u32, u32, u32) {
        let ctrl = self.ctrl[lane];
        let (shift, lsb, msb) = (ctrl & 0x1F, ctrl >> 5 & 0x1F, ctrl >> 10 & 0x1F);
        let input = self.input(lane);
        let shifted = if self.rotates { input.rotate_right(shift) } else { input >> shift };
        (shifted, u32::MAX >> (31 - msb), u32::MAX << lsb)
    }

    /// The accumulator of `lane` shifted, masked and, with SIGNED,
    /// sign-extended "from the top of the mask" (section 2.3.1.7).
    fn raw(&self, lane: usize) -> u32 {
        let (shifted, below, above) = self.shifted(lane);
        let value = shifted & below & above;
        let negative = value & !(below >> 1) != 0;
        if self.signed(lane) && negative { value | !below } else { value }
    }

    fn signed(&self, lane: usize) -> bool {
        self.ctrl[lane] & SIGNED != 0
    }

    fn results(&self) -> Result<Results, Refused> {
        let raw = [0, 1].map(|lane| self.raw(lane));
        // "If 1, mask + shift is bypassed for LANE0 result. This does not
        // affect FULL result" (table 59).
        let mut lanes = [0, 1].map(|lane| {
            let bypassed = self.ctrl[lane] & ADD_RAW != 0;
            let value = if bypassed { self.input(lane) } else { raw[lane] };
            value.wrapping_add(self.base[lane])
        });
        let mut full = self.base[2].wrapping_add(raw[0]);
        if self.ctrl[0] & BLEND != 0 {
            let alpha = raw[1] & 0xFF;
            lanes = [alpha, self.blend(alpha)];
        } else {
            full = full.wrapping_add(raw[1]);
        }
        if self.ctrl[0] & CLAMP != 0 {
            lanes[0] = self.clamp(raw[0])?;
        }
        Ok(Results { lanes, full })
    }

    /// BASE0 to BASE1 at `alpha` 256ths of the way. "CTRL_LANE1_SIGNED controls
    /// whether BASE0 and BASE1 are sign-extended" (section 2.3.1.8).
    ///
    /// The datasheet does not say how it rounds. The outputs it gives for its
    /// examples are rounded down.
    fn blend(&self, alpha: u32) -> u32 {
        let [from, to] = [self.base[0], self.base[1]].map(|base| match self.signed(1) {
            true => i64::from(base.cast_signed()),
            false => i64::from(base),
        });
        (from + ((i64::from(alpha) * (to - from)) >> 8)) as u32
    }

    /// `value` between BASE0 and BASE1. "The signedness of these comparisons is
    /// controlled by the CTRL_LANE0_SIGNED flag" (section 2.3.1.9).
    fn clamp(&self, value: u32) -> Result<u32, Refused> {
        // Flipping the sign bit has signed values compare as unsigned ones.
        let order = |value: u32| if self.signed(0) { value ^ 1 << 31 } else { value };
        let [low, high] = [self.base[0], self.base[1]];
        match (order(value) < order(low), order(value) > order(high)) {
            (true, true) => Err(Refused::Unmodelled("a clamp to a BASE0 greater than BASE1")),
            (true, false) => Ok(low),
            (false, true) => Ok(high),
            (false, false) => Ok(value),
        }
    }

    /// The result `index`, of lane 0, of lane 1 or the full one, as the
    /// processor reads it: FORCE_MSB is "ORed into bits 29:28 of the lane
    /// result presented to the processor on the bus" (table 59).
    fn presented(&self, results: &Results, index: usize) -> u32 {
        match index {
            2 => results.full,
            lane => results.lanes[lane] | (self.ctrl[lane] & FORCE_MSB) << 9,
        }
    }

    /// Write the lanes' results to the accumulators: with CROSS_RESULT, "feed
    /// the opposite lane's result into this lane's accumulator on POP".
    fn pop(&mut self, results: &Results) {
        self.accum = [0, 1].map(|lane| {
            let crossed = self.ctrl[lane] & CROSS_RESULT != 0;
            results.lanes[if crossed { 1 - lane } else { lane }]
        });
    }

    /// "Indicates if any masked-off MSBs in ACCUMx are set" (table 59), in the
    /// place of OVERF0 and OVERF1, and OVERF for either.
    fn overflow(&self) -> u32 {
        let over = |lane| {
            let (shifted, below, _) = self.shifted(lane);
            shifted & !below != 0
        };
        match (over(0), over(1)) {
            (false, false) => 0,
            (true, false) => OVERF | OVERF0,
            (false, true) => OVERF | OVERF1,
            (true, true) => OVERF | OVERF0 | OVERF1,
        }
    }

    pub(super) fn read(&mut self, register: u32) -> Result<u32, Refused> {
        let index = |first: u32| (register - first) as usize / 4;
        Ok(match register {
            ACCUM0 | ACCUM1 => self.accum[index(ACCUM0)],
            BASE0..=BASE2 => self.base[index(BASE0)],
            POP_LANE0..=POP_FULL => {
                let results = self.results()?;
                self.pop(&results);
                self.presented(&results, index(POP_LANE0))
            }
            PEEK_LANE0..=PEEK_FULL => self.presented(&self.results()?, index(PEEK_LANE0)),
            CTRL_LANE0 => self.ctrl[0] | self.overflow(),
            CTRL_LANE1 => self.ctrl[1],
            // Tables 61 and 62 have bits 23 to 0 only. But section 2.3.1.7
            // reads all 32 here, in an example with its output.
            ACCUM0_ADD | ACCUM1_ADD => self.raw(index(ACCUM0_ADD)),
            // Write-only in table 63, which does not say what a read returns.
            _ => return Err(Refused::Unmodelled("a read of the write-only BASE_1AND0")),
        })
    }

    /// Write `value` to the register `register` of INTERP`number`.
    pub(super) fn write(
        &mut self,
        number: usize,
        register: u32,
        value: u32,
    ) -> Result<(), Refused> {
        let index = |first: u32| (register - first) as usize / 4;
        match register {
            ACCUM0 | ACCUM1 => self.accum[index(ACCUM0)] = value,
            BASE0..=BASE2 => self.base[index(BASE0)] = value,
            CTRL_LANE0 | CTRL_LANE1 => {
                let lane = index(CTRL_LANE0);
                let mode = if lane == 1 { 0 } else { [BLEND, CLAMP][number] };
                if value & (BLEND | CLAMP) & !mode != 0 {
                    return Err(Refused::Unmodelled(
                        "BLEND or CLAMP in an interpolator's CTRL that does not have it",
                    ));
                }
                if value >> 10 & 0x1F < value >> 5 & 0x1F {
                    return Err(Refused::Unmodelled(
                        "an interpolator's MASK_MSB below its MASK_LSB",
                    ));
                }
                self.ctrl[lane] = value & (LANE | mode);
            }
            ACCUM0_ADD | ACCUM1_ADD => {
                let accum = &mut self.accum[index(ACCUM0_ADD)];
                *accum = accum.wrapping_add(value);
            }
            BASE_1AND0 => {
                // "Each half is sign-extended to 32 bits if that lane's SIGNED
                // flag is set" (table 63), and in blend mode both by lane 1's
                // (section 2.3.1.8).
                let blend = self.ctrl[0] & BLEND != 0;
                for (lane, half) in [value as u16, (value >> 16) as u16].into_iter().enumerate() {
                    let signed = self.signed(if blend { 1 } else { lane });
                    self.base[lane] = match signed {
                        true => i32::from(half.cast_signed()).cast_unsigned(),
                        false => half.into(),
                    };
                }
            }
            // Read-only in tables 53 to 58, which do not say what a write does.
            _ => {
                return Err(Refused::Unmodelled(
                    "a write to a read-only result of an interpolator",
                ));
            }
        }
        Ok(())
    }
}

/// Against the RP2040 datasheet, build 4c5ccacb2c2f. The examples are those of
/// its listings, with the outputs it says they print.
#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use super::*;
    use crate::tests::{chip, in_u1};

    const BASE1: u32 = 0x0C;
    const POP_LANE1: u32 = 0x18;
    const PEEK_LANE1: u32 = 0x24;
    const SRAM: u32 = 0x2000_0000;

    /// The two interpolators, at 0x080 and 0x0C0 of the SIO (table 17).
    const INTERP0: u32 = 0xD000_0080;
    const INTERP1: u32 = 0xD000_00C0;

    /// CTRL with a mask from `lsb` to `msb`, both "inclusive".
    const fn mask(lsb: u32, msb: u32) -> u32 {
        lsb << 5 | msb << 10
    }

    /// The Pico SDK's `interp_default_config`, which passes all 32 bits.
    const DEFAULT: u32 = mask(0, 31);

    /// An interpolator of a chip.
    struct Interp {
        chip: Standalone,
        at: u32,
    }

    impl Interp {
        fn new(at: u32) -> Interp {
            Interp { chip: chip(), at }
        }

        /// One with `ctrl` in CTRL_LANE0 and CTRL_LANE1.
        fn with(at: u32, ctrl: [u32; 2]) -> Interp {
            let mut interp = Interp::new(at);
            interp.write(CTRL_LANE0, ctrl[0]);
            interp.write(CTRL_LANE1, ctrl[1]);
            interp
        }

        #[track_caller]
        fn read(&mut self, register: u32) -> u32 {
            self.chip.read(self.at + register, Size::Word).unwrap()
        }

        #[track_caller]
        fn signed(&mut self, register: u32) -> i32 {
            self.read(register).cast_signed()
        }

        #[track_caller]
        fn write(&mut self, register: u32, value: u32) {
            self.chip.write(self.at + register, Size::Word, value).unwrap();
        }
    }

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "SIO".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// Section 2.3.1.6, `times_table`: "popping a lane result to produce simple
    /// iterative feedback".
    #[test]
    fn popping_a_lane_adds_its_base_each_time() {
        for at in [INTERP0, INTERP1] {
            let mut interp = Interp::with(at, [DEFAULT, 0]);
            interp.write(BASE0, 9);
            for i in 1..=10 {
                assert_eq!(interp.read(POP_LANE0), 9 * i);
            }
        }
    }

    /// Section 2.3.1.7, `moving_mask`.
    #[test]
    fn a_lane_masks_and_sign_extends_its_accumulator() {
        let plain = [
            0x0000_000D,
            0x0000_00C0,
            0x0000_0B00,
            0x0000_A000,
            0x0004_0000,
            0x0030_0000,
            0x0200_0000,
            0x1000_0000,
        ];
        let extended = [
            0xFFFF_FFFD,
            0xFFFF_FFC0,
            0xFFFF_FB00,
            0xFFFF_A000,
            0x0004_0000,
            0x0030_0000,
            0x0200_0000,
            0x1000_0000,
        ];
        let mut interp = Interp::new(INTERP0);
        for lane in 0..2 {
            interp.write(ACCUM0 + 4 * lane, 0x1234_ABCD);
            for (signed, expected) in [(0, plain), (SIGNED, extended)] {
                for (nibble, value) in (0..).step_by(4).zip(expected) {
                    interp.write(CTRL_LANE0 + 4 * lane, mask(nibble, nibble + 3) | signed);
                    assert_eq!(interp.read(ACCUM0_ADD + 4 * lane), value, "{lane} {nibble}");
                }
            }
        }
    }

    /// Section 2.3.1.7: 0xDEADBEEF shifted right by 8, masked to bits 7 to 4
    /// and sign-extended gives 0xFFFFFFB0. The base comes on top, in the lane's
    /// result and in the full one (figure 8).
    #[test]
    fn a_lane_shifts_then_masks_then_extends_then_adds() {
        let mut interp = Interp::with(INTERP0, [8 | mask(4, 7) | SIGNED, 4 | mask(0, 7)]);
        interp.write(ACCUM0, 0xDEAD_BEEF);
        interp.write(ACCUM1, 0x0000_0123);
        for (base, value) in [(BASE0, 0x100), (BASE1, 0x200), (BASE2, 0x1000)] {
            interp.write(base, value);
        }
        assert_eq!(interp.read(ACCUM0_ADD), 0xFFFF_FFB0);
        assert_eq!(interp.read(PEEK_LANE0), 0xB0);
        assert_eq!(interp.read(PEEK_LANE1), 0x212);
        assert_eq!(interp.read(PEEK_FULL), 0x1000 - 0x50 + 0x12);
    }

    /// Section 2.3.1.7, `cross_lanes`: with CROSS_RESULT, a POP feeds each
    /// lane's result to the other's accumulator.
    #[test]
    fn crossed_results_feed_the_other_lanes_accumulator() {
        let mut interp = Interp::with(INTERP0, [DEFAULT | CROSS_RESULT; 2]);
        interp.write(ACCUM0, 123);
        interp.write(ACCUM1, 456);
        interp.write(BASE0, 1);
        let printed: Vec<_> =
            (0..10).map(|_| (interp.read(PEEK_LANE0), interp.read(POP_LANE1))).collect();
        let expected = [
            (124, 456),
            (457, 124),
            (125, 457),
            (458, 125),
            (126, 458),
            (459, 126),
            (127, 459),
            (460, 127),
            (128, 460),
            (461, 128),
        ];
        assert_eq!(printed, expected);
    }

    /// Table 59: CROSS_INPUT feeds "the opposite lane's accumulator into this
    /// lane's shift + mask hardware", and "Takes effect even if ADD_RAW is
    /// set". ADD_RAW bypasses the shift and the mask for the lane's result and
    /// "does not affect FULL result".
    #[test]
    fn a_lane_takes_the_other_accumulator_and_can_pass_it_unmasked() {
        let mut interp = Interp::with(INTERP1, [4 | mask(0, 3) | CROSS_INPUT, DEFAULT]);
        interp.write(ACCUM0, 0x1111);
        interp.write(ACCUM1, 0x2345);
        assert_eq!(interp.read(PEEK_LANE0), 4);
        interp.write(CTRL_LANE0, 4 | mask(0, 3) | CROSS_INPUT | ADD_RAW);
        assert_eq!(interp.read(PEEK_LANE0), 0x2345);
        assert_eq!(interp.read(PEEK_FULL), 0x2345 + 4);
        assert_eq!(interp.read(ACCUM0_ADD), 4);
    }

    /// Tables 53 to 58: PEEK reads a result "without altering any internal
    /// state", and each POP reads one "and simultaneously write lane results to
    /// both accumulators".
    #[test]
    fn a_peek_leaves_both_accumulators_and_any_pop_writes_both() {
        for index in 0..3 {
            let mut interp = Interp::with(INTERP0, [DEFAULT; 2]);
            for (register, value) in [(ACCUM0, 1), (ACCUM1, 2), (BASE0, 10), (BASE1, 20)] {
                interp.write(register, value);
            }
            let result = [11, 22, 3][index as usize];
            assert_eq!(interp.read(PEEK_LANE0 + 4 * index), result);
            assert_eq!((interp.read(ACCUM0), interp.read(ACCUM1)), (1, 2));
            assert_eq!(interp.read(POP_LANE0 + 4 * index), result);
            assert_eq!((interp.read(ACCUM0), interp.read(ACCUM1)), (11, 22));
        }
    }

    /// Table 59: FORCE_MSB is "ORed into bits 29:28 of the lane result
    /// presented to the processor on the bus. No effect on the internal 32-bit
    /// datapath."
    #[test]
    fn force_msb_shows_in_a_lanes_result_and_not_in_the_accumulator() {
        let mut interp = Interp::with(INTERP0, [DEFAULT | 2 << 19, DEFAULT | 1 << 19]);
        interp.write(BASE0, 0x40);
        interp.write(BASE1, 0x80);
        assert_eq!(interp.read(PEEK_FULL), 0);
        assert_eq!(interp.read(PEEK_LANE1), 0x1000_0080);
        assert_eq!(interp.read(POP_LANE0), 0x2000_0040);
        assert_eq!((interp.read(ACCUM0), interp.read(ACCUM1)), (0x40, 0x80));
    }

    /// Table 59: OVERF0 "Indicates if any masked-off MSBs in ACCUM0 are set",
    /// OVERF1 likewise, and OVERF is "Set if either OVERF0 or OVERF1 is set".
    /// They are read-only, in CTRL_LANE0 alone.
    #[test]
    fn overf_tells_of_bits_above_the_mask() {
        let ctrl = 4 | mask(2, 7);
        let mut interp = Interp::with(INTERP0, [ctrl; 2]);
        for (accum0, accum1, flags) in [
            // The bits below the mask and those shifted out do not count.
            (0xFFF, 0xFFF, 0),
            (0x1000, 0, OVERF | OVERF0),
            (0, 0x1000, OVERF | OVERF1),
            (0x8000_0000, 0x1000, OVERF | OVERF0 | OVERF1),
        ] {
            interp.write(ACCUM0, accum0);
            interp.write(ACCUM1, accum1);
            assert_eq!(interp.read(CTRL_LANE0), ctrl | flags);
            assert_eq!(interp.read(CTRL_LANE1), ctrl);
        }
        interp.write(ACCUM0, 0);
        interp.write(ACCUM1, 0);
        interp.write(CTRL_LANE0, ctrl | OVERF | OVERF0 | OVERF1);
        assert_eq!(interp.read(CTRL_LANE0), ctrl);
    }

    /// Tables 61 and 62: "Values written here are atomically added to ACCUM0",
    /// and to ACCUM1. Sums wrap at 32 bits. They have the value in bits 23 to
    /// 0, but an RP2040 B1 adds the others too.
    #[test]
    fn a_write_to_accum_add_adds_to_the_accumulator() {
        let mut interp = Interp::new(INTERP1);
        interp.write(ACCUM0, 0xFFFF_FFFF);
        interp.write(ACCUM1, 5);
        interp.write(ACCUM0_ADD, 3);
        interp.write(ACCUM1_ADD, 0xFF_FFFF);
        assert_eq!((interp.read(ACCUM0), interp.read(ACCUM1)), (2, 0x100_0004));
        for (value, sum) in [(0x0100_0000, 0x0100_0100), (0xFF12_3456, 0xFF12_3556)] {
            interp.write(ACCUM0, 0x100);
            interp.write(ACCUM0_ADD, value);
            assert_eq!(interp.read(ACCUM0), sum);
        }
    }

    /// Table 63: "the lower 16 bits go to BASE0, upper bits to BASE1", and
    /// "Each half is sign-extended to 32 bits if that lane's SIGNED flag is
    /// set".
    #[test]
    fn base_1and0_sets_two_bases_each_extended_by_its_lane() {
        for (ctrl, bases) in [
            ([0, 0], (0xF000, 0xE000)),
            ([SIGNED, 0], (0xFFFF_F000, 0xE000)),
            ([0, SIGNED], (0xF000, 0xFFFF_E000)),
        ] {
            let mut interp = Interp::with(INTERP0, ctrl);
            interp.write(BASE_1AND0, 0xE000_F000);
            assert_eq!((interp.read(BASE0), interp.read(BASE1)), bases);
        }
    }

    /// Section 2.3.1.8, `simple_blend1`: "note the 255/256 resulting in 998 not
    /// 1000".
    #[test]
    fn a_blend_goes_from_base0_to_base1() {
        let mut interp = Interp::with(INTERP0, [DEFAULT | BLEND, DEFAULT]);
        interp.write(BASE0, 500);
        interp.write(BASE1, 1000);
        for (i, value) in (0..).zip([500, 582, 666, 748, 832, 914, 998]) {
            interp.write(ACCUM1, 255 * i / 6);
            assert_eq!(interp.read(PEEK_LANE1), value);
        }
    }

    /// Section 2.3.1.8, `simple_blend2`: "CTRL_LANE1_SIGNED controls whether
    /// BASE0 and BASE1 are sign-extended for this interpolation".
    #[test]
    fn a_blend_takes_its_bases_as_signed_with_lane_1_signed() {
        let mut interp = Interp::with(INTERP0, [DEFAULT | BLEND, DEFAULT | SIGNED]);
        interp.write(BASE0, (-1000i32).cast_unsigned());
        interp.write(BASE1, 1000);
        for (i, value) in (0..).zip([-1000, -672, -336, -8, 328, 656, 992]) {
            interp.write(ACCUM1, 255 * i / 6);
            assert_eq!(interp.signed(PEEK_LANE1), value);
        }
        interp.write(CTRL_LANE1, DEFAULT);
        let unsigned = [
            0xFFFF_FC18,
            0xD5FF_FD60,
            0xAAFF_FEB0,
            0x80FF_FFF8,
            0x5600_0148,
            0x2C00_0290,
            0x0100_03E0,
        ];
        for (i, value) in (0..).zip(unsigned) {
            interp.write(ACCUM1, 255 * i / 6);
            assert_eq!(interp.read(PEEK_LANE1), value);
        }
    }

    /// Section 2.3.1.8, `simple_blend3`: in blend mode, LANE1's SIGNED extends
    /// both halves of BASE_1AND0.
    #[test]
    fn in_blend_mode_lane_1_signed_extends_both_halves_of_base_1and0() {
        let mut interp = Interp::with(INTERP0, [DEFAULT | BLEND, DEFAULT]);
        interp.write(ACCUM1, 128);
        interp.write(BASE_1AND0, 0x3000_5000);
        assert_eq!(interp.read(PEEK_LANE1), 0x4000);
        interp.write(BASE_1AND0, 0xE000_F000);
        assert_eq!(interp.read(PEEK_LANE1), 0xE800);
        interp.write(CTRL_LANE1, DEFAULT | SIGNED);
        interp.write(BASE_1AND0, 0xE000_F000);
        assert_eq!(interp.read(PEEK_LANE1), 0xFFFF_E800);
    }

    /// Section 2.3.1.8: in blend mode PEEK0 returns "the 8 LSBs of the lane 1
    /// shift and mask value", and PEEK2 is "BASE2 + lane 0 shift and mask
    /// value".
    #[test]
    fn in_blend_mode_lane_0_gives_the_fraction_and_the_full_result_lacks_lane_1() {
        let mut interp = Interp::with(INTERP0, [4 | mask(0, 31) | BLEND, DEFAULT]);
        for (register, value) in
            [(ACCUM0, 0x120), (ACCUM1, 0x3FF), (BASE0, 0x1000), (BASE2, 0x2000)]
        {
            interp.write(register, value);
        }
        assert_eq!(interp.read(PEEK_LANE0), 0xFF);
        assert_eq!(interp.read(PEEK_FULL), 0x2012);
    }

    /// Section 2.3.1.9, `clamp`.
    #[test]
    fn a_clamp_keeps_lane_0_between_the_bases() {
        let ctrl = 2 | mask(0, 29) | SIGNED | CLAMP;
        let mut interp = Interp::with(INTERP1, [ctrl, 0]);
        interp.write(BASE1, 255);
        let expected = [0, 0, 0, 0, 0, 64, 128, 192, 255];
        for (i, value) in (-1024i32..=1024).step_by(256).zip(expected) {
            interp.write(ACCUM0, i.cast_unsigned());
            assert_eq!(interp.signed(PEEK_LANE0), value, "{i}");
        }
        // "The signedness of these comparisons is controlled by the
        // CTRL_LANE0_SIGNED flag."
        interp.write(CTRL_LANE0, DEFAULT | CLAMP);
        interp.write(ACCUM0, 0xFFFF_FFFF);
        assert_eq!(interp.read(PEEK_LANE0), 255);
    }

    /// Section 2.3.1.10, `linear_interpolation`, with its samples in SRAM.
    #[test]
    fn the_datasheets_linear_interpolation_gives_its_output() {
        let fraction = 12;
        let mut interp = Interp::with(
            INTERP0,
            [
                (fraction - 1) | mask(1, 32 - fraction) | BLEND,
                (fraction - 8) | DEFAULT | SIGNED | CROSS_INPUT,
            ],
        );
        for (at, sample) in (SRAM..).step_by(2).zip([0i16, 10, -20, -1000, 500]) {
            interp.chip.write(at, Size::Half, sample.cast_unsigned().into()).unwrap();
        }
        interp.write(BASE2, SRAM);
        let output = [0, 2, 5, 7, 10, 2, -5, -13, -20, -265, -510, -755, -1000, -625, -250, 125];
        for value in output {
            let pair = interp.read(PEEK_FULL);
            for (base, at) in [(BASE0, pair), (BASE1, pair + 2)] {
                let sample = interp.chip.read(at, Size::Half).unwrap() as u16;
                interp.write(base, i32::from(sample.cast_signed()).cast_unsigned());
            }
            assert_eq!(interp.signed(PEEK_LANE1), value);
            interp.write(ACCUM0_ADD, (1 << fraction) / 4);
        }
    }

    /// Section 2.3.1.11, `texture_mapping_setup` and `texture_mapped_span`:
    /// each POP of the full result is the address of a texel, worked out here
    /// as the listing's comment has it.
    #[test]
    fn the_datasheets_texture_mapping_gives_the_texels_addresses() {
        let (width, height, fraction) = (4, 3, 16);
        let mut interp = Interp::with(
            INTERP0,
            [
                fraction | mask(0, width - 1) | ADD_RAW,
                (fraction - width) | mask(width, width + height - 1) | ADD_RAW,
            ],
        );
        let (mut u, mut v, du, dv) = (0x000F_8000u32, 0x0002_4000u32, 0x0000_9000, 0x0001_3000);
        for (register, value) in [(BASE2, SRAM), (ACCUM0, u), (BASE0, du), (ACCUM1, v), (BASE1, dv)]
        {
            interp.write(register, value);
        }
        for _ in 0..16 {
            let (x, y) = (u >> fraction & 0xF, v >> fraction & 0x7);
            assert_eq!(interp.read(POP_FULL), SRAM + x + (y << width));
            (u, v) = (u + du, v + dv);
        }
    }

    /// Table 17 has INTERP0 and INTERP1 as two sets of registers, and tables 48
    /// to 79 have them reset to 0.
    #[test]
    fn the_interpolators_are_apart_and_a_reset_of_the_chip_clears_them() {
        let mut interp = Interp::new(INTERP0);
        for register in [ACCUM0, ACCUM1, BASE0, BASE1, BASE2, CTRL_LANE0, CTRL_LANE1] {
            interp.write(register, 7);
        }
        interp.at = INTERP1;
        assert_eq!((interp.read(ACCUM0), interp.read(CTRL_LANE0)), (0, 0));
        interp.at = INTERP0;
        interp.chip.reset(Reset::External).unwrap();
        for register in (ACCUM0..BASE_1AND0).step_by(4) {
            assert_eq!(interp.read(register), 0, "{register:#x}");
        }
    }

    /// Table 59 warns of MASK_MSB below MASK_LSB and has BLEND "Only present on
    /// INTERP0", table 75 has CLAMP "Only present on INTERP1", tables 53 to 58
    /// are read-only and table 63 is write-only.
    #[test]
    fn what_the_datasheet_does_not_define_is_not_modelled() {
        let mode = "BLEND or CLAMP in an interpolator's CTRL that does not have it";
        let result = "a write to a read-only result of an interpolator";
        let inside_out = "an interpolator's MASK_MSB below its MASK_LSB";
        for (at, value, what) in [
            (INTERP0 + CTRL_LANE0, CLAMP, mode),
            (INTERP0 + CTRL_LANE1, BLEND, mode),
            (INTERP1 + CTRL_LANE0, BLEND, mode),
            (INTERP1 + CTRL_LANE1, CLAMP, mode),
            (INTERP0 + CTRL_LANE0, mask(5, 4), inside_out),
            (INTERP0 + POP_LANE0, 0, result),
            (INTERP1 + PEEK_FULL, 0, result),
        ] {
            assert_eq!(chip().write(at, Size::Word, value), Err(unmodelled(what)), "{at:#x}");
        }
        let write_only = "a read of the write-only BASE_1AND0";
        assert_eq!(chip().read(INTERP0 + BASE_1AND0, Size::Word), Err(unmodelled(write_only)));
        // BASE0 of 10 and BASE1 of 0, with 5 beyond both.
        let mut interp = Interp::with(INTERP1, [DEFAULT | CLAMP, 0]);
        interp.write(BASE0, 10);
        interp.write(ACCUM0, 5);
        let clamp = "a clamp to a BASE0 greater than BASE1";
        assert_eq!(interp.chip.read(INTERP1 + PEEK_LANE0, Size::Word), Err(unmodelled(clamp)));
    }
}
