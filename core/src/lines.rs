//! The chip's interrupt lines, as a core takes them.

use std::fmt;
use std::ops::{BitOr, BitOrAssign};

/// A set of interrupt lines, by number, from 0 to 255.
///
/// 256 holds the 240 external interrupts of an ARMv7-M NVIC (DDI0403 E.e
/// section B3.4.1) and the vectors of every other core. A peripheral requests
/// lines as a `u64` from its own first line, which the chip places among these:
/// see [`Peripherals::lines_place`](crate::peripheral::Peripherals::lines_place).
#[derive(Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct Lines([u64; 4]);

impl Lines {
    /// No line.
    pub const NONE: Lines = Lines([0; 4]);

    /// How many lines a set can hold.
    pub const COUNT: u32 = 256;

    /// The line `line` alone.
    ///
    /// # Panics
    ///
    /// If `line` is [`Lines::COUNT`] or more.
    pub const fn line(line: u32) -> Lines {
        assert!(line < Lines::COUNT, "an interrupt line is below 256");
        let mut words = [0; 4];
        words[line as usize / 64] = 1 << (line % 64);
        Lines(words)
    }

    /// Lines `first` to `first + 63`, bit n of `bits` for line `first + n`.
    ///
    /// # Panics
    ///
    /// If a line it would hold is [`Lines::COUNT`] or more.
    pub const fn from_word(bits: u64, first: u32) -> Lines {
        let (word, shift) = (first as usize / 64, first % 64);
        let wide = (bits as u128) << shift;
        let (low, high) = (wide as u64, (wide >> 64) as u64);
        let mut words = [0; 4];
        if word < 4 {
            words[word] = low;
        }
        if word + 1 < 4 {
            words[word + 1] = high;
        }
        let lost = (word >= 4 && low != 0) || (word + 1 >= 4 && high != 0);
        assert!(!lost, "an interrupt line is below 256");
        Lines(words)
    }

    /// The lines as words, bit n of word i for line 64i + n.
    pub const fn words(&self) -> &[u64; 4] {
        &self.0
    }

    /// Lines 0 to 63, bit n for line n, for a core that has no more.
    ///
    /// # Panics
    ///
    /// If a line of 64 or more is in the set. A chip whose peripherals request
    /// one is built wrong.
    pub const fn low(&self) -> u64 {
        let [low, a, b, c] = self.0;
        assert!(a | b | c == 0, "a line of 64 or more for a core whose lines end at 63");
        low
    }

    /// Whether no line is in the set.
    pub const fn is_empty(&self) -> bool {
        let [a, b, c, d] = self.0;
        a | b | c | d == 0
    }

    /// Whether `line` is in the set.
    pub const fn contains(&self, line: u32) -> bool {
        line < Lines::COUNT && self.0[line as usize / 64] >> (line % 64) & 1 != 0
    }

    /// The lines in the set, from the lowest.
    pub fn iter(&self) -> impl Iterator<Item = u32> + use<> {
        self.0.into_iter().zip(0..).flat_map(|(mut word, i)| {
            std::iter::from_fn(move || {
                let bit = (word != 0).then(|| word.trailing_zeros())?;
                word &= word - 1;
                Some(i * 64 + bit)
            })
        })
    }
}

impl BitOr for Lines {
    type Output = Lines;

    fn bitor(self, other: Lines) -> Lines {
        let [a, b, c, d] = self.0;
        let [e, f, g, h] = other.0;
        Lines([a | e, b | f, c | g, d | h])
    }
}

impl Lines {
    /// These lines without those of `others`.
    pub const fn without(self, others: Lines) -> Lines {
        let [a, b, c, d] = self.0;
        let [e, f, g, h] = others.0;
        Lines([a & !e, b & !f, c & !g, d & !h])
    }
}

impl BitOrAssign for Lines {
    fn bitor_assign(&mut self, other: Lines) {
        *self = *self | other;
    }
}

impl FromIterator<u32> for Lines {
    fn from_iter<I: IntoIterator<Item = u32>>(lines: I) -> Lines {
        lines.into_iter().fold(Lines::NONE, |set, line| set | Lines::line(line))
    }
}

impl fmt::Debug for Lines {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_set().entries(self.iter()).finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines_without_others_keep_the_rest() {
        let set: Lines = [1, 70, 130, 255].into_iter().collect();
        let others = [2, 70, 255].into_iter().collect();
        assert_eq!(set.without(others), [1, 130].into_iter().collect());
    }

    #[test]
    fn a_line_is_in_the_word_of_its_number() {
        assert_eq!(Lines::line(5).words(), &[1 << 5, 0, 0, 0]);
        assert_eq!(Lines::line(84).words(), &[0, 1 << 20, 0, 0]);
        assert_eq!(Lines::line(255).words(), &[0, 0, 0, 1 << 63]);
    }

    #[test]
    #[should_panic(expected = "below 256")]
    fn there_is_no_line_256() {
        let _ = Lines::line(256);
    }

    #[test]
    fn a_word_of_lines_lands_from_its_first_line() {
        assert_eq!(Lines::from_word(0b101, 0), [0, 2].into_iter().collect());
        assert_eq!(Lines::from_word(1 | 1 << 63, 6), [6, 69].into_iter().collect());
        assert_eq!(Lines::from_word(1 << 20, 64), Lines::line(84));
        assert_eq!(Lines::from_word(1 << 63, 192), Lines::line(255));
    }

    #[test]
    #[should_panic(expected = "below 256")]
    fn a_word_of_lines_ends_at_line_255() {
        let _ = Lines::from_word(0b111, 254);
    }

    #[test]
    fn a_set_holds_the_lines_it_was_made_of() {
        let lines: Lines = [3, 64, 200].into_iter().collect();
        assert!(lines.contains(64) && !lines.contains(65) && !lines.contains(300));
        assert_eq!(lines.iter().collect::<Vec<_>>(), [3, 64, 200]);
        assert_eq!(format!("{lines:?}"), "{3, 64, 200}");
        assert!(Lines::NONE.is_empty() && !lines.is_empty());
    }

    #[test]
    fn the_low_lines_are_the_first_word() {
        assert_eq!(Lines::from_word(0b101, 0).low(), 0b101);
    }

    #[test]
    #[should_panic(expected = "lines end at 63")]
    fn a_core_with_64_lines_takes_none_above() {
        let _ = Lines::line(64).low();
    }
}
