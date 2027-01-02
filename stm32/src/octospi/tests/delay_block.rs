//! The free-running clock of OCTOSPI1, and its delay block: RM0456 rev 7
//! chapter 32, with DS14216 rev 5 table 133.

use super::psram::kernel_set;
use super::*;
use crate::rcc::u5::pll_tests::to_160_mhz;

const CR: u32 = DLYBOS1 + dlyb::reg::CR;
const CFGR: u32 = DLYBOS1 + dlyb::reg::CFGR;

/// OCTOSPI1 with CLK at 100 MHz divided by `divider`, on a chip whose delays
/// are by `param`, with no memory.
fn free(param: Param, divider: u32) -> Bench {
    let config = Config::new(device()).params(param).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(READER, EM_ARM).unwrap()).unwrap();
    let mut b = bare(to_160_mhz(mcu));
    kernel_set(&mut b);
    b.set(reg::DCR1, SIZED).set(reg::DCR2, divider - 1).set(reg::CR, EN);
    b
}

/// Section 28.7.2: "Once the bit has been set to 1, the BSY bit is set, the NCS
/// signal remains set to 1 and the clock is sent. The only way to stop the
/// clock is to perform an abort (which clears the BSY bit). Then, the FRCK bit
/// must be cleared".
#[test]
fn frck_has_clk_run_until_an_abort() {
    let mut b = free(Param::Typical, 2);
    let from = b.now();
    b.set(reg::DCR1, SIZED | FRCK).pass(Time::from_us(1));
    assert_eq!(b.get(reg::SR) & BUSY, BUSY);
    assert_eq!(b.edges(b.ncs, from), []);
    let times = changes(&b, from);
    assert!((99..=101).contains(&times.len()), "{}", times.len());
    assert!(times.windows(2).all(|pair| pair[1] - pair[0] == Time::from_ns(10)));

    b.set(reg::CR, EN | ABORT).complete();
    assert_eq!(b.get(reg::SR) & BUSY, 0);
    let from = b.now();
    b.pass(Time::from_us(1));
    assert_eq!((b.edges(b.clk, from), b.mcu.nets().level(b.clk)), (vec![], Level::Low));
    b.mode(INDIRECT_READ).format(ccr(1, 0, 1), 0);
    let what = "a command of an OCTOSPI or HSPI with FRCK set (DCR1)";
    assert_eq!(b.refused(reg::IR, 0x9F), what);
    b.set(reg::DCR1, SIZED).set(reg::IR, 0x9F);
}

/// ST's HAL sets FRCK "after OSPI enable". The manual says nothing of the
/// others.
#[test]
fn frck_needs_the_interface_on_and_idle() {
    let free = |b: &mut Bench| b.refused(reg::DCR1, SIZED | FRCK);
    let mut b = free_of(|b| b.set(reg::CR, 0));
    assert_eq!(free(&mut b), "an OCTOSPI's or HSPI's free-running clock (DCR1 FRCK) without EN");
    let mut b = free_of(|b| b.set(reg::CR, EN | MEMORY_MAPPED << 28));
    assert!(free(&mut b).ends_with("in memory-mapped mode"));
    let mut b = free_of(|b| b.set(reg::DCR2, 0));
    assert!(free(&mut b).contains("PRESCALER at 0"));
}

fn free_of(set: impl Fn(&mut Bench) -> &mut Bench) -> Bench {
    let mut b = free(Param::Typical, 2);
    set(&mut b);
    b
}

/// When CLK changed after `from`.
fn changes(b: &Bench, from: Time) -> Vec<Time> {
    let history = b.mcu.nets().history(b.clk).iter().map(|edge| edge.0);
    history.filter(|&time| time > from).collect()
}

/// Section 32.4.4: the length is right with the first UNIT for which twelve
/// units, 12 × (tinit + UNIT × t∆), are longer than a period, of which ten or
/// more are in it. Table 133 has 350, 750 and 1550 ps for tinit and 34, 41 and
/// 51 ps for t∆.
#[test]
fn the_length_of_the_line_is_found_as_the_manual_has_it() {
    for (param, initial, step) in
        [(Param::Minimum, 350, 34), (Param::Typical, 750, 41), (Param::Maximum, 1550, 51)]
    {
        for divider in [2, 4] {
            let mut b = free(param, divider);
            let from = b.now();
            b.set(reg::DCR1, SIZED | FRCK).pass(Time::from_us(1));
            let times = changes(&b, from);
            // The oscillators are those of `param` too.
            let period = (times[2] - times[0]).as_ps();
            let unit = (0..).find(|unit| 12 * (initial + unit * step) > period).unwrap();
            assert_eq!(line_measure(&mut b.mcu, DLYBOS1), (unit as u32, 10), "{param:?} {divider}");
        }
    }
}

/// Section 32.5.2: LNG has "the 12 unit delay values sampled at the rising edge
/// of the input clock", and LNGF is clear until they are valid "after
/// UNIT\[6:0] bits changed". Section 32.4.4: a clock "must be present".
#[test]
fn the_length_sampler_needs_sen_and_a_clock() {
    let sampled = |b: &mut Bench| {
        b.pass(Time::from_ns(200));
        b.peek(CFGR)
    };
    let mut b = free(Param::Typical, 2);
    b.poke(CR, SEN | DEN).poke(CFGR, 23 << 8 | 12);
    assert_eq!(sampled(&mut b), 23 << 8 | 12, "no clock");
    b.set(reg::DCR1, SIZED | FRCK);
    // Units of 1.693 ns: a delay of 10 to 20 ns is of the high phase.
    let length = LNGF | 0b0111_1110_0000 << 16;
    assert_eq!(sampled(&mut b), length | 23 << 8 | 12);
    b.poke(CFGR, 24 << 8 | 12);
    assert_eq!(b.peek(CFGR), 24 << 8 | 12, "not yet");
    assert_eq!(sampled(&mut b) & LNGF, LNGF);
    b.poke(CR, DEN);
    assert_eq!(sampled(&mut b), 24 << 8 | 12, "without SEN");
    b.poke(CR, SEN);
    assert_eq!(b.peek(CFGR), 24 << 8 | 12, "SEN starts it anew");
    assert_eq!(sampled(&mut b) & LNGF, LNGF, "table 299 has it whatever DEN is");
    b.set(reg::CR, EN | ABORT).complete();
    assert_eq!(sampled(&mut b), 24 << 8 | 12, "the clock is over");
}

/// Section 32.5: the registers take words, half-words and bytes, UNIT and SEL
/// "can only be written when SEN = 1", and SEL goes to 12 (figure 220).
#[test]
fn the_registers_of_a_delay_block() {
    let mut b = free(Param::Typical, 2);
    assert_eq!([b.peek(CR), b.peek(CFGR)], [0; 2]);
    b.poke(CFGR, 0x7F0C);
    assert_eq!(b.peek(CFGR), 0, "without SEN");
    b.mcu.write(CR, Size::Byte, SEN).unwrap();
    b.poke(CFGR, LNGF | LNG | 0x7F0C);
    assert_eq!(b.peek(CFGR), 0x7F0C);
    b.mcu.write(CFGR + 1, Size::Byte, 0x12).unwrap();
    assert_eq!(b.mcu.read(CFGR, Size::Half), Ok(0x120C));
    assert_eq!(b.mcu.read(CFGR + 1, Size::Byte), Ok(0x12));
    let mut refused = |addr, value| what(b.mcu.write(addr, Size::Word, value).unwrap_err());
    assert_eq!(refused(CR, 1 << 2), "setting a reserved bit of DLYB_CR");
    assert_eq!(refused(CFGR, 1 << 4), "setting a reserved bit of DLYB_CFGR");
    let phase = "a phase above 12 (DLYB_CFGR SEL), which a delay block does not have";
    assert_eq!(refused(CFGR, 13), phase);
    b.poke(AHB2ENR2, 0);
    let clock = "a delay block with its peripheral's clock disabled in RCC";
    assert_eq!(what(b.mcu.read(CR, Size::Word).unwrap_err()), clock);
}

/// Table 299: the output clock is "Disabled" with SEN set, so nothing takes the
/// data of a read, but with DLYBYP.
#[test]
fn a_read_needs_the_output_of_the_delay_block() {
    for (dcr1, is_refused) in [(SIZED, true), (SIZED | DLYBYP, false)] {
        let mut b = bench();
        b.poke(CR, DEN | SEN).set(reg::DCR1, dcr1);
        b.mode(INDIRECT_READ).set(reg::DLR, 2).format(ccr(1, 0, 1), 0).set(reg::IR, 0x9F);
        if is_refused {
            let off = "an OCTOSPI's read with the output of its delay block off (DLYB_CR SEN)";
            assert_eq!(what(b.stops(Time::from_us(20))), off);
        } else {
            assert_eq!(b.data_take(1), [0xEF]);
        }
    }
}

/// The delay block is taken to share OCTOSPI1's reset in RCC_AHB2RSTR2 (section
/// 11.8.24), as it shares its clock. Its output is on after it.
#[test]
fn a_reset_in_rcc_puts_the_delay_block_back() {
    let mut b = bench();
    b.poke(CR, DEN | SEN).poke(CFGR, 0x120C);
    b.poke(0x4602_0C68, OCTOSPI1EN).poke(0x4602_0C68, 0);
    assert_eq!([b.peek(CR), b.peek(CFGR)], [0; 2]);
    b.set(reg::DCR1, SIZED).set(reg::DCR2, 1).set(reg::CR, EN);
    b.mode(INDIRECT_READ).set(reg::DLR, 2).format(ccr(1, 0, 1), 0).set(reg::IR, 0x9F);
    assert_eq!(b.data_take(1), [0xEF]);
}
