//! What the CCL of an ATtiny1627 does that that of the tinyAVR 1-series does
//! not. The test bench writes its registers, as the program would, and drives
//! the pins. Section numbers are DS40002234B's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::finding::FindingKind;
use microsim_core::sim::net::Drive::{High, Low};
use microsim_core::sim::net::Level;

use crate::xt::testing::{Bench, SLEEPER, assert_fault};

const CTRLA: u32 = 0x1C0;
const SEQCTRL0: u32 = 0x1C1;
const SEQCTRL1: u32 = 0x1C2;
const INTCTRL0: u32 = 0x1C5;
const INTFLAGS: u32 = 0x1C7;
const LUT0CTRLA: u32 = 0x1C8;
/// From a register of a LUT to that of the next.
const NEXT: u32 = 4;
const LUT0CTRLB: u32 = 0x1C9;
const LUT0CTRLC: u32 = 0x1CA;
const TRUTH0: u32 = 0x1CB;

const CCLROUTEA: u32 = 0x5E1;
const CHANNEL0: u32 = 0x190;
const LUT0A: u32 = 0x1A0;
const USART0: u32 = 0x800;
const USART1: u32 = 0x820;
const SPI0: u32 = 0x8C0;
const TCA0: u32 = 0xA00;
const TCB0: u32 = 0xA80;
const TCB1: u32 = 0xA90;

const ENABLE: u8 = 1 << 0;
const RUNSTDBY: u8 = 1 << 6;
/// Of LUTnCTRLA.
const OUTEN: u8 = 1 << 6;
const SYNCH: u8 = 1 << 4;
const IN2: u8 = 1 << 1;
const EDGEDET: u8 = 1 << 7;

const FEEDBACK: u8 = 1;
const LINK: u8 = 2;
const EVENTA: u8 = 3;
const EVENTB: u8 = 4;
const IO: u8 = 5;

/// The tables of a LUT whose output is one of its inputs, or the inverse of
/// the first.
const INPUTS: [u8; 3] = [0b1010_1010, 0b1100_1100, 0b1111_0000];
const NOT_IN0: u8 = 0b0101_0101;
const ONE: u8 = 0xFF;

/// The pins of the LUTs by table 3-1: the three inputs and the output. PA0 is
/// the UPDI pin.
const PINS: [([&str; 3], &str); 4] = [
    (["PA0", "PA1", "PA2"], "PA4"),
    (["PC3", "PC4", "PC5"], "PA7"),
    (["PB0", "PB1", "PB2"], "PB3"),
    (["PC0", "PC1", "PC2"], "PC4"),
];

fn bench(writes: &[(u32, u8)]) -> Bench {
    let mut mcu = Bench::two(SLEEPER);
    mcu.run_for(10);
    mcu.set(writes);
    mcu
}

/// LUT `lut` with its output on and the input `input` as its output.
fn follower(lut: u32, input: usize, insel: u8) -> [(u32, u8); 4] {
    let at = lut * NEXT;
    let [first, second, third] = [0, 1, 2].map(|other| if other == input { insel } else { 0 });
    [
        (LUT0CTRLB + at, first | second << 4),
        (LUT0CTRLC + at, third),
        (TRUTH0 + at, INPUTS[input]),
        (LUT0CTRLA + at, OUTEN | ENABLE),
    ]
}

/// A LUT that is always 1.
fn one(lut: u32) -> [(u32, u8); 2] {
    [(TRUTH0 + lut * NEXT, ONE), (LUT0CTRLA + lut * NEXT, ENABLE)]
}

/// Sections 28.4 and 28.5: the registers and their bits.
#[test]
fn the_registers_keep_their_bits() {
    let mut mcu = bench(&[]);
    for (addr, kept) in [
        (INTCTRL0, 0xFF),
        // IN2 as the clock.
        (LUT0CTRLA + 2 * NEXT, EDGEDET | OUTEN | SYNCH | IN2),
        (TRUTH0 + 3 * NEXT, 0x5A),
        (CTRLA, RUNSTDBY | ENABLE),
    ] {
        assert_eq!(mcu.get(addr), 0, "{addr:#x}");
        mcu.put(addr, kept).unwrap();
        assert_eq!(mcu.get(addr), kept, "{addr:#x}");
    }
}

/// Section 28.2.2 and table 3-1: each LUT has three pins as inputs and one as
/// its output.
#[test]
fn each_lut_has_its_own_pins() {
    for (lut, (inputs, output)) in PINS.into_iter().enumerate() {
        for (input, pin) in inputs.into_iter().enumerate().filter(|(_, pin)| *pin != "PA0") {
            let mut mcu = Bench::two(SLEEPER);
            mcu.pin(pin, Low);
            mcu.run_for(10);
            mcu.set(&follower(lut as u32, input, IO));
            mcu.put(CTRLA, ENABLE).unwrap();
            for drive in [Low, High, Low] {
                mcu.pin(pin, drive);
                mcu.run_for(2);
                assert_eq!(mcu.level(output).bit(), Some(drive == High), "LUT{lut} {pin}");
            }
        }
    }
}

/// Section 16.3.2: each output has an alternative pin.
#[test]
fn each_output_has_another_pin() {
    for (lut, pin) in [(0, "PB4"), (1, "PC1"), (2, "PB6"), (3, "PA5")] {
        let mut mcu = bench(&[(CCLROUTEA, 1 << lut)]);
        mcu.set(&one(lut));
        mcu.set(&[(LUT0CTRLA + lut * NEXT, 0), (LUT0CTRLA + lut * NEXT, OUTEN | ENABLE)]);
        mcu.put(CTRLA, ENABLE).unwrap();
        mcu.run_for(2);
        assert_eq!(mcu.level(pin), Level::High, "LUT{lut}");
        assert_eq!(mcu.level(PINS[lut as usize].1), Level::Floating, "LUT{lut}");
    }
}

/// Section 28.3.2.3: LINK is the output of the next LUT, and "LUT0 is linked to
/// the input of the last LUT". It needs no OUTEN, whose erratum the chip does
/// not have.
#[test]
fn a_linked_lut_has_the_next_one() {
    for lut in 0..4 {
        let other = (lut + 1) % 4;
        for is_on in [true, false] {
            let mut mcu = bench(&follower(lut, 0, LINK));
            if is_on {
                mcu.set(&one(other));
            }
            mcu.put(CTRLA, ENABLE).unwrap();
            mcu.run_for(2);
            assert_eq!(mcu.level(PINS[lut as usize].1).bit(), Some(is_on), "LUT{lut}");
        }
    }
}

/// Section 28.5.7: the two events of a LUT. Table 15.5.3 has the users of them
/// in the order of the LUTs.
#[test]
fn each_lut_has_two_events() {
    for lut in 0..4 {
        for (second, insel) in [(0, EVENTA), (1, EVENTB)] {
            let mut mcu = Bench::two(SLEEPER);
            mcu.pin("PB7", Low);
            mcu.set(&follower(lut, 1, insel));
            // PB7 on channel 4.
            mcu.set(&[(CHANNEL0 + 4, 0x47), (LUT0A + 2 * lut + second, 5), (CTRLA, ENABLE)]);
            for drive in [Low, High, Low] {
                mcu.pin("PB7", drive);
                mcu.run_for(2);
                let level = mcu.level(PINS[lut as usize].1).bit();
                assert_eq!(level, Some(drive == High), "LUT{lut} {insel}");
            }
        }
    }
}

/// Table 28-2: the timers' waveforms, by the input that has them. With each of
/// them LUT2, whose output is PB3, changes at twice the frequency.
#[test]
fn the_waveforms_of_the_timers_are_inputs() {
    let tca = [(TCA0 + 0x26, 9), (TCA0 + 0x27, 0), (TCA0 + 1, 0x03), (TCA0, 1)];
    let compares = [(TCA0 + 0x28, 2), (TCA0 + 0x29, 0), (TCA0 + 0x2A, 4), (TCA0 + 0x2B, 0)];
    let last = [(TCA0 + 0x2C, 6), (TCA0 + 0x2D, 0)];
    let tcb = |base| [(base + 0xC, 9), (base + 0xD, 3), (base + 1, 7), (base, 1)];
    for (input, insel, high) in [(0, 0xA, 2), (1, 0xA, 4), (2, 0xA, 6), (0, 0xC, 3), (1, 0xC, 3)] {
        let mut mcu = bench(&follower(2, input, insel));
        mcu.put(CTRLA, ENABLE).unwrap();
        mcu.set(&compares);
        mcu.set(&last);
        match (insel, input) {
            (0xA, _) => mcu.set(&tca),
            (_, 0) => mcu.set(&tcb(TCB0)),
            _ => mcu.set(&tcb(TCB1)),
        }
        mcu.run_for(50);
        let edges = mcu.edges("PB3");
        let gaps: Vec<_> = edges.windows(2).skip(1).map(|pair| pair[1] - pair[0]).collect();
        let (short, long) = (gaps[0].min(gaps[1]), gaps[0].max(gaps[1]));
        assert_eq!((short + long, gaps.contains(&high)), (10, true), "{input} {insel:#x}");
    }
}

/// Table 28-2: what the USARTs and the SPI send. The third input has SCK of the
/// SPI, the others have its MOSI.
#[test]
fn the_serial_interfaces_are_inputs() {
    // XCK, BAUD, TXEN and a byte. The bench has TXD on, as it is an input else.
    let usart = |base: u32| [(base + 8, 0x40), (base + 9, 1), (base + 6, 0x40), (base + 2, 0x55)];
    let spi = [(SPI0 + 1, 0x04), (SPI0, 0x21), (SPI0 + 4, 0x55), (SPI0 + 4, 0x55)];
    for (input, insel, edges) in
        [(0, 0x8, 10), (1, 0x8, 10), (0, 0x9, 8), (1, 0x9, 8), (2, 0x9, 16)]
    {
        let mut mcu = Bench::two(SLEEPER);
        mcu.pin("PA2", Low);
        mcu.set(&[(0x400, 1 << 1 | 1 << 3), (0x404, 1 << 1), (0x420, 1 << 2), (0x424, 1 << 2)]);
        match (insel, input) {
            (0x9, _) => mcu.set(&spi[..2]),
            (_, 0) => mcu.set(&usart(USART0)[..3]),
            _ => mcu.set(&usart(USART1)[..3]),
        }
        mcu.set(&follower(2, input, insel));
        mcu.put(CTRLA, ENABLE).unwrap();
        mcu.run_for(10);
        let start = mcu.cycles();
        match (insel, input) {
            (0x9, _) => mcu.set(&spi[2..3]),
            (_, 0) => mcu.set(&usart(USART0)[3..]),
            _ => mcu.set(&usart(USART1)[3..]),
        }
        mcu.run_for(2000);
        let found = mcu.edges_after("PB3", start).len();
        assert!(found.abs_diff(edges) <= 1, "{input} {insel:#x}: {found}");
    }
}

/// Table 28-2: AC0 is an input, and the other values are reserved.
#[test]
fn the_other_inputs_are_reserved() {
    for input in 0..3 {
        for insel in 6..=0xF {
            let is_there = match insel {
                0x6 | 0x9 | 0xA => true,
                0x8 | 0xC => input < 2,
                _ => false,
            };
            let value = if input == 1 { insel << 4 } else { insel };
            let register = if input == 2 { LUT0CTRLC } else { LUT0CTRLB };
            let result = bench(&[]).put(register, value);
            if is_there {
                assert_eq!(result, Ok(()), "{input} {insel:#x}");
            } else {
                assert_fault(&result.unwrap_err(), "CCL", "a reserved input");
            }
        }
    }
}

/// Section 28.3.2.6: the second pair of LUTs has a sequencer of its own. Table
/// 28-3: its D flip-flop takes what LUT2 has while LUT3 is high. The latch
/// works, which an erratum of the 1-series has it not do.
#[test]
fn the_second_pair_has_sequential_logic() {
    const DFF: u8 = 1;
    const JK: u8 = 2;
    const LATCH: u8 = 3;
    const RS: u8 = 4;
    // The pins are D and G, J and K, or S and R.
    for (seqsel, steps) in [
        (DFF, [(0, 1, 0), (1, 1, 1), (0, 0, 1), (0, 1, 0)]),
        (JK, [(0, 0, 0), (1, 0, 1), (0, 0, 1), (0, 1, 0)]),
        (LATCH, [(0, 1, 0), (1, 1, 1), (0, 0, 1), (0, 1, 0)]),
        (RS, [(0, 1, 0), (1, 0, 1), (0, 0, 1), (0, 1, 0)]),
    ] {
        let mut mcu = Bench::two(SLEEPER);
        mcu.pin("PB0", Low);
        mcu.pin("PC0", Low);
        mcu.set(&follower(2, 0, IO));
        mcu.set(&[(LUT0CTRLB + 3 * NEXT, IO), (TRUTH0 + 3 * NEXT, INPUTS[0])]);
        mcu.set(&[(LUT0CTRLA + 3 * NEXT, ENABLE)]);
        // SEQCTRL1 is held while LUT2 is on: section 28.3.1.
        mcu.put(SEQCTRL1, seqsel).unwrap();
        assert_eq!(mcu.get(SEQCTRL1), 0);
        mcu.set(&[(LUT0CTRLA + 2 * NEXT, 0), (SEQCTRL1, seqsel)]);
        mcu.set(&[(LUT0CTRLA + 2 * NEXT, OUTEN | ENABLE), (CTRLA, ENABLE)]);
        assert_eq!((mcu.get(SEQCTRL0), mcu.get(SEQCTRL1)), (0, seqsel));
        for (first, second, output) in steps {
            mcu.pin("PB0", if first != 0 { High } else { Low });
            mcu.pin("PC0", if second != 0 { High } else { Low });
            mcu.run_for(4);
            assert_eq!(mcu.level("PB3").bit(), Some(output != 0), "{seqsel} {first} {second}");
        }
    }
}

/// Section 28.3.2.3: FEEDBACK is the output of the sequencer "for the two LUTs
/// it is connected to". A D flip-flop with the inverse of itself halves the
/// clock. Without a sequencer no document says what it is.
#[test]
fn feedback_is_the_output_of_the_sequencer_of_the_pair() {
    let inverse = [(LUT0CTRLB + 2 * NEXT, FEEDBACK), (TRUTH0 + 2 * NEXT, NOT_IN0)];
    let mut mcu = bench(&inverse);
    mcu.set(&one(3));
    mcu.set(&[(SEQCTRL1, 1), (LUT0CTRLA + 2 * NEXT, OUTEN | ENABLE), (CTRLA, ENABLE)]);
    let start = mcu.cycles();
    mcu.run_for(6);
    assert_eq!(mcu.edges_after("PB3", start), [1, 2, 3, 4, 5, 6]);

    let mut mcu = bench(&inverse);
    mcu.set(&[(LUT0CTRLA + 2 * NEXT, OUTEN | ENABLE), (CTRLA, ENABLE)]);
    assert_fault(&mcu.fault(), "CCL", "FEEDBACK without the sequential logic");
}

/// Sections 28.5.4 and 28.5.5: INTMODE selects the edges of each LUT's output
/// that set its flag, and a one clears it.
#[test]
fn an_edge_of_an_output_sets_a_flag() {
    for lut in 0..4 {
        for (mode, expected) in [(0, [0, 0]), (1, [1, 0]), (2, [0, 1]), (3, [1, 1])] {
            let mut mcu = Bench::two(avr_asm!(mcu = "attiny1627", "rjmp .-2"));
            mcu.put(INTCTRL0, mode << (2 * lut)).unwrap();
            mcu.set(&one(lut));
            let found = [ENABLE, 0].map(|ctrla| {
                mcu.put(CTRLA, ctrla).unwrap();
                mcu.run_for(3);
                let flags = mcu.get(INTFLAGS);
                mcu.put(INTFLAGS, flags).unwrap();
                assert_eq!(mcu.get(INTFLAGS), 0);
                flags
            });
            assert_eq!(found, expected.map(|flag| flag << lut), "LUT{lut} {mode}");
        }
    }
}

/// Table 8-3: the CCL has vector 5. Table 28-4: each flag requests it.
#[test]
fn a_flag_requests_the_interrupt() {
    let program = avr_asm!(
        mcu = "attiny1627",
        "rjmp start\n .org 0x14\n inc r20\n ldi r16, 15\n sts 0x1c7, r16\n reti
        start: clr r20\n sei\n rjmp .-2"
    );
    for lut in 0..4 {
        let mut mcu = Bench::two(program);
        mcu.run_for(20);
        mcu.put(INTCTRL0, 1 << (2 * lut)).unwrap();
        mcu.set(&one(lut));
        mcu.put(CTRLA, ENABLE).unwrap();
        mcu.run_for(40);
        assert_eq!(mcu.r(20), 1, "LUT{lut}");
    }
}

/// Table 12-3: the interrupt wakes the chip up from standby and power-down mode
/// if the path through the LUT is asynchronous. Section 28.3.5: a LUT with
/// clocked parts is off without RUNSTDBY.
#[test]
fn an_asynchronous_lut_wakes_the_chip_up() {
    let program = |mode| match mode {
        3 => avr_asm!(
            mcu = "attiny1627",
            "rjmp 1f\n .org 0x14\n inc r20\n rjmp .-2\n 1: clr r20\n ldi r16, 3\n sts 0x50, r16\n sei\n sleep\n rjmp .-2"
        ),
        _ => avr_asm!(
            mcu = "attiny1627",
            "rjmp 1f\n .org 0x14\n inc r20\n rjmp .-2\n 1: clr r20\n ldi r16, 5\n sts 0x50, r16\n sei\n sleep\n rjmp .-2"
        ),
    };
    for (mode, filter, runstdby, wakes) in [
        (3, 0, 0, true),
        (5, 0, 0, true),
        (3, SYNCH, 0, false),
        (3, SYNCH, RUNSTDBY, true),
        (5, SYNCH, RUNSTDBY, false),
    ] {
        let mut mcu = Bench::two(program(mode));
        mcu.pin("PA1", Low);
        mcu.set(&follower(0, 1, IO)[..3]);
        mcu.set(&[(INTCTRL0, 1), (LUT0CTRLA, filter | ENABLE), (CTRLA, runstdby | ENABLE)]);
        mcu.run_for(500);
        assert!(mcu.sleeps());
        mcu.pin("PA1", High);
        mcu.run_for(500);
        assert_eq!(mcu.r(20) == 1, wakes, "{mode} {filter:#x} {runstdby:#x}");
    }
}

/// Section 28.5.6: CLKSRC has IN\[2\] as the clock with 1. The oscillators have
/// no model as one, and the rest is reserved.
#[test]
fn clksrc_selects_the_clock_of_a_lut() {
    let mut mcu = Bench::two(SLEEPER);
    for pin in ["PC4", "PC5"] {
        mcu.pin(pin, Low);
    }
    mcu.run_for(10);
    // LUT1 has IN1 synchronised by IN2.
    mcu.set(&[(LUT0CTRLB + NEXT, IO << 4), (LUT0CTRLC + NEXT, IO), (TRUTH0 + NEXT, 0b1100)]);
    mcu.set(&[(LUT0CTRLA + NEXT, OUTEN | SYNCH | IN2 | ENABLE), (CTRLA, ENABLE)]);
    mcu.pin("PC4", High);
    for expected in [Level::Low, Level::High] {
        mcu.run_for(10);
        assert_eq!(mcu.level("PA7"), Level::Low);
        mcu.pin("PC5", High);
        mcu.run_for(10);
        assert_eq!(mcu.level("PA7"), expected);
        mcu.pin("PC5", Low);
    }
    for clksrc in 2..=7 {
        let text = if (4..=6).contains(&clksrc) {
            "an oscillator as its clock"
        } else {
            "a reserved clock"
        };
        assert_fault(&bench(&[]).put(LUT0CTRLA, clksrc << 1).unwrap_err(), "CCL", text);
    }
}

/// DS80000902F section 2.4.1: the CCL has to be disabled to change a LUT. The
/// change is a finding and does nothing.
#[test]
fn a_change_of_a_lut_while_the_ccl_is_enabled_is_a_finding() {
    let mut mcu = bench(&[(CTRLA, ENABLE)]);
    let fault = mcu.put(TRUTH0 + 3 * NEXT, 1).unwrap_err();
    let ComponentFault::Finding { kind, .. } = fault else { panic!("{fault}") };
    assert_eq!(kind, FindingKind::Erratum);
    assert_eq!(mcu.get(TRUTH0 + 3 * NEXT), 0);
}
