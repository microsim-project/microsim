//! Tests of the pins during a command, and of when they change.

use super::*;
use crate::rcc::u5::pll_tests::to_160_mhz;

/// CLK's changes for `bits` cycles of `period` kernel cycles, whose first rise
/// is at `first`, with it `high` for part of each.
fn clock(first: u64, period: u64, high: u64, bits: u64) -> Vec<(u64, Level)> {
    let cycle = |n| [(first + n * period, Level::High), (first + n * period + high, Level::Low)];
    (0..bits).flat_map(cycle).collect()
}

/// In clock mode 0, NCS falls a cycle of CLK before the first rising edge, and
/// rises one after the last.
///
/// RM0456 rev 7 section 28.4.20: "NCS falls one CLK cycle before an operation
/// first rising CLK edge, and NCS rises one CLK cycle after the operation final
/// rising CLK edge". Section 28.7.3: FCLK is FKERNEL / (PRESCALER + 1), and for
/// odd division factors "the clock signal remains low one cycle longer than it
/// stays high".
#[test]
fn ncs_falls_and_rises_a_clock_cycle_from_the_clocks_edges() {
    for (prescaler, high) in [(1, 1), (2, 1), (3, 2), (4, 2), (9, 5)] {
        let mut b = bench();
        b.set(reg::DCR2, prescaler).format(ccr(1, 0, 0), 0);
        let from = b.now();
        b.set(reg::IR, 0x06).complete().pass(Time::from_us(50));
        let ncs = b.edges(b.ncs, from);
        let (start, period) = (ncs[0].0, u64::from(prescaler) + 1);
        assert_eq!(b.edges(b.clk, from), clock(start + period, period, high, 8), "{prescaler}");
        assert_eq!(ncs, [(start, Level::Low), (start + 9 * period, Level::High)]);
        b.clean();
    }
}

/// In clock mode 3, CLK is high between commands: it falls first, and stays
/// high after its last rise.
///
/// RM0456 rev 7 section 28.4.20 and figure 160.
#[test]
fn clock_mode_3_has_the_clock_high_between_commands() {
    let mut b = bench();
    b.set(reg::DCR1, SIZED | CKMODE).set(reg::DCR2, 3).pass(Time::from_us(1));
    assert_eq!(b.mcu.nets().level(b.clk), Level::High);
    let from = b.now();
    b.format(ccr(1, 0, 0), 0).set(reg::IR, 0x06).complete();
    let ncs = b.edges(b.ncs, from);
    let start = ncs[0].0;
    let falls = (0..8).flat_map(|n| {
        let fall = start + 2 + 4 * n;
        [(fall, Level::Low), (fall + 2, Level::High)]
    });
    assert_eq!(b.edges(b.clk, from), falls.collect::<Vec<_>>());
    assert_eq!(ncs, [(start, Level::Low), (start + 36, Level::High)]);
    // The memory has taken Write Enable.
    b.mode(INDIRECT_READ).format(ccr(1, 0, 1), 0).set(reg::DLR, 0).set(reg::IR, 0x05);
    assert_eq!(b.data_take(1), [0b10]);
    b.clean();
}

/// NCS stays high for CSHT + 1 cycles of CLK between commands.
///
/// RM0456 rev 7 section 28.7.2.
#[test]
fn ncs_stays_high_between_commands_for_the_time_of_csht() {
    for csht in [0, 1, 5, 63] {
        let mut b = bench();
        b.set(reg::DCR1, SIZED | csht << 8).format(ccr(1, 0, 0), 0);
        let from = b.now();
        b.set(reg::IR, 0x06).complete().set(reg::IR, 0x04).complete();
        let ncs: Vec<_> = b.edges(b.ncs, from).into_iter().map(|edge| edge.0).collect();
        let high = ncs[2] - ncs[1];
        // The test takes a few cycles to write OCTOSPI_IR.
        let least = 2 * (u64::from(csht) + 1);
        assert!(high >= least && (high == least || csht < 5), "{csht}: {high}");
    }
}

/// In a phase on a single line, IO0 has the bits, IO1 is an input, IO2 low and
/// IO3 high.
///
/// RM0456 rev 7 section 28.4.5: "IO1 (SI) is in input mode (high impedance)",
/// "IO2 is in output mode and forced to 0" and "IO3 is in output mode and
/// forced to 1".
#[test]
fn a_single_line_phase_holds_io2_low_and_io3_high() {
    let mut b = bench();
    let from = b.now();
    b.format(ccr(1, 0, 0), 0).set(reg::IR, 0xAB).complete();
    let sampled = b.sampled(from);
    assert_eq!(bits(sampled.iter().map(|io| io[0])), 0xAB);
    for io in &sampled {
        assert_eq!(io[1..], [Level::Floating, Level::Low, Level::High]);
    }
    b.clean();
}

/// An instruction, an address and alternate bytes of one to four bytes go out
/// with the highest bit first, and on two or four lines with the highest bit of
/// each group on the highest line.
///
/// RM0456 rev 7 section 28.4.4 and figure 147, which has the instruction ECh
/// 13h and the address from A[31:24] on. No document has the order of several
/// alternate bytes.
#[test]
fn the_phases_go_out_in_order_with_the_highest_byte_first() {
    let (instruction, address, alternate) = (0x89AB_CDEF_u32, 0x0012_3456_u32, 0xFEDC_BA98_u32);
    for size in 0..4 {
        for mode in 1..4 {
            let mut b = bench();
            // The memory is not to listen.
            b.or(GPIOA, 0b11 << 4).set(reg::ABR, alternate);
            let sizes = size << 4 | size << 12 | size << 20;
            b.format(mode | mode << 8 | mode << 16 | sizes, 0).set(reg::IR, instruction);
            let from = b.now();
            b.set(reg::AR, address).complete();
            let lines = [1, 2, 4][mode as usize - 1];
            let sent =
                b.sampled(from).into_iter().flat_map(|io| (0..lines).rev().map(move |i| io[i]));
            let bits = bits(sent.take(24 * (size as usize + 1)));
            let count = 8 * (size + 1);
            let low = |value: u32| u64::from(value) & (u64::MAX >> (64 - count));
            // Four bytes of each are 96 bits, of which the first 32 are gone.
            let expected = low(address) << count | low(alternate);
            let expected =
                if size < 3 { low(instruction) << (2 * count) | expected } else { expected };
            assert_eq!(bits, expected, "{size} {mode}");
        }
    }
}

/// The data lines are inputs during the dummy cycles and the data of a read on
/// two or four lines, and outputs in a write.
///
/// RM0456 rev 7 section 28.4.5: "IO0 to IO3 are in a high-impedance state
/// during read transactions, and are forced to either high or low levels during
/// write transactions."
#[test]
fn the_data_lines_are_inputs_in_a_read_on_several_lines() {
    for (mode, inputs) in [(2, 2), (3, 4)] {
        let mut b = bench();
        b.or(GPIOA, 0b11 << 4);
        // Nothing drives the lines, so the data are findings.
        b.mode(INDIRECT_READ).format(ccr(1, 0, mode), 5).set(reg::DLR, 0);
        let from = b.now();
        b.set(reg::IR, 0x9F);
        let (kind, _) = finding(b.stops(Time::from_us(20)));
        assert_eq!(kind, FindingKind::FloatingInput);
        let dummy = &b.sampled(from)[8..13];
        for io in dummy {
            for (line, &level) in io.iter().enumerate() {
                let expected = [Level::Floating, Level::Floating, Level::Low, Level::High][line];
                let expected = if line < inputs { Level::Floating } else { expected };
                assert_eq!(level, expected, "{mode} IO{line}");
            }
        }
        let mut b = bench();
        b.or(GPIOA, 0b11 << 4).format(ccr(1, 0, mode), 5).set(reg::IR, 0x9F).set(reg::DLR, 0);
        let from = b.now();
        b.data_send(&[0xA5]).complete();
        let sampled = b.sampled(from);
        assert!(sampled[8..13].iter().all(|io| io[..inputs] == [Level::Unknown; 4][..inputs]));
        assert_eq!(sampled.len(), 13 + 8 / inputs);
    }
}

/// The interface samples a line at the rising edge of CLK, half a cycle after
/// the memory drives it, and with SSHIFT half a cycle later.
///
/// RM0456 rev 7 section 28.4.5: "By default (when SSHIFT = 0 in OCTOSPI_TCR),
/// the signals are sampled using the following (rising) edge of CLK."
#[test]
fn sshift_samples_half_a_cycle_later() {
    for (shift, before, after, expected) in [
        (0, Drive::High, Drive::Low, 0xFF),
        (0, Drive::Low, Drive::High, 0x00),
        (SSHIFT, Drive::High, Drive::Low, 0x00),
        (SSHIFT, Drive::Low, Drive::High, 0xFF),
    ] {
        let mut b = bench();
        b.or(GPIOA, 0b11 << 4).set(reg::DCR2, 3).mode(INDIRECT_READ).format(ccr(1, 0, 1), shift);
        let io1 = b.io[1];
        let driver = b.mcu.sim.build(b.bench).driver_add(io1, INTERNAL);
        b.set(reg::DLR, 0);
        let start = b.now();
        b.set(reg::IR, 0x00).pass(Time::from_us(4));
        let first = b.edges(b.clk, start)[0].0;
        // The bits are the ninth to sixteenth cycles. IO1 changes a cycle of
        // the kernel clock before each rising edge and one after it.
        for bit in 8..16 {
            let rise = start + Time::from_ns(250 * (first + 4 * bit));
            b.mcu.driver_schedule(driver, before, rise - Time::from_ns(250));
            b.mcu.driver_schedule(driver, after, rise + Time::from_ns(250));
        }
        assert_eq!(b.data_take(1), [expected], "{shift:#x} {before:?}");
        b.clean();
    }
}

/// CLK runs at up to 100 MHz in voltage range 1, and 93 MHz with a lower VDD.
///
/// DS14216 rev 5 table 128, which has 25 MHz in range 4, and DS13086 rev 10
/// table 142, which has 24 MHz.
#[test]
fn a_clock_that_is_too_fast_is_a_finding() {
    use command::{U545, U585, fastest};
    for (limits, slow) in [(&U545, 25_000_000), (&U585, 24_000_000)] {
        assert_eq!(fastest(limits, 1, Some(3_300_000)), 100_000_000);
        assert_eq!(fastest(limits, 1, Some(2_700_000)), 100_000_000);
        assert_eq!(fastest(limits, 1, Some(1_800_000)), 93_000_000);
        assert_eq!(fastest(limits, 4, Some(3_300_000)), slow);
    }
    // SYSCLK at 160 MHz: 80 MHz is allowed.
    let mut b = board(to_160_mhz(chip(READER)));
    b.set(reg::DCR1, SIZED | 9 << 8).set(reg::DCR2, 1).set(reg::CR, EN);
    b.instruct(0x06).clean();
}
