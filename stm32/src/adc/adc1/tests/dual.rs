//! Tests of ADC2 and of the dual modes, on an STM32U595: RM0456 rev 7 sections
//! 33.4.31 and 33.7 and ES0553 rev 6 section 2.8.

use super::super::dual::{DAMDF, DELAY, DUAL};
use super::*;
use crate::dma::u5::{DINC, EN as CHANNEL, reg as channel};
use crate::stm32u595;

const ADC2: u32 = ADC + 0x100;
const GPDMA1: u32 = 0x4002_0000;
const SRAM1: u32 = 0x2000_0000;

/// The modes of DUAL: section 33.7.2.
const BOTH_SIMULTANEOUS: u32 = 0b00001;
const SIMULTANEOUS_AND_ALTERNATE: u32 = 0b00010;
const INTERLEAVED_AND_SIMULTANEOUS: u32 = 0b00011;
const INJECTED_SIMULTANEOUS: u32 = 0b00101;
const SIMULTANEOUS: u32 = 0b00110;
const INTERLEAVED: u32 = 0b00111;
const ALTERNATE: u32 = 0b01001;
/// DAMDF for two half-words, and for two bytes.
const HALVES: u32 = 0b10 << 14;
const BYTES: u32 = 0b11 << 14;

/// A cycle, and the flags that an ADC, 0 or 1, has set in it.
type Event = (u64, usize, u32);

fn config() -> Config {
    Config::new(stm32u595::device()).params(crate::Param::Typical).skip_start_up()
}

/// The package has a pin for VREF+.
fn bench() -> Bench {
    let mut b = bench_of(asleep(config()));
    b.vref(VDDA);
    b
}

/// The bench with both ADCs calibrated and enabled, `ccr` in ADC12_CCR, and PC0
/// to PC3 at their voltages.
fn dual(ccr: u32) -> Bench {
    let mut b = bench();
    b.on().on_2();
    // DUAL is written with the ADCs disabled.
    b.command(ADDIS).put(ADC2 + reg::CR, ADVREGEN | ADDIS).set(reg::CCR, ccr);
    b.command(ADEN).command_2(ADEN).us(5).set(reg::ISR, FLAGS).put(ADC2 + reg::ISR, FLAGS);
    b.four();
    b
}

impl Bench {
    #[track_caller]
    fn command_2(&mut self, bit: u32) -> &mut Self {
        self.put(ADC2 + reg::CR, ADVREGEN | bit)
    }

    /// Calibrate and enable ADC2.
    #[track_caller]
    fn on_2(&mut self) -> &mut Self {
        self.put(ADC2 + reg::CR, 0).command_2(0).us(18).command_2(ADCAL).us(60);
        self.command_2(ADEN).us(5).put(ADC2 + reg::ISR, ADRDY)
    }

    #[track_caller]
    fn get_2(&mut self, register: u32) -> u32 {
        self.mcu.read(ADC2 + register, Size::Word).unwrap()
    }

    /// Have the regular group of ADC2 convert `channels`, up to four.
    #[track_caller]
    fn regular_2(&mut self, channels: &[u32]) -> &mut Self {
        let places = channels.iter().enumerate();
        let sqr: u32 = places.map(|(place, channel)| channel << (6 + 6 * place)).sum();
        self.put(ADC2 + reg::PCSEL, 0x3E).put(ADC2 + reg::SQR[0], sqr | (channels.len() as u32 - 1))
    }

    /// Have the injected group of ADC2 convert `channels`.
    #[track_caller]
    fn injected_2(&mut self, channels: &[u32]) -> &mut Self {
        self.put(ADC2 + reg::PCSEL, 0x3E).put(ADC2 + reg::JSQR, jsqr(channels))
    }

    /// What `flags` the ADCs set within `cycles`, by ADC12_CSR. Each is
    /// cleared, with a read of ADC_DR for EOC.
    #[track_caller]
    fn events(&mut self, flags: u32, cycles: u64) -> Vec<Event> {
        let mut events = Vec::new();
        for cycle in 1..=cycles {
            self.cycles(1);
            let csr = self.get(reg::CSR);
            for (index, status) in [csr & 0xFFFF, csr >> 16].into_iter().enumerate() {
                if status & flags == 0 {
                    continue;
                }
                events.push((cycle, index, status & flags));
                let base = ADC + 0x100 * index as u32;
                self.put(base + reg::ISR, status & flags & !EOC);
                if status & EOC != 0 {
                    self.mcu.read(base + reg::DR, Size::Word).unwrap();
                }
            }
        }
        events
    }

    /// The same for the injected groups, from the first trigger of TIM6 on.
    #[track_caller]
    fn events_from_trigger(&mut self, flags: u32, cycles: u64) -> Vec<Event> {
        self.run();
        while self.rises("TIM6_TRGO").is_empty() {
            self.cycles(1);
        }
        self.events(flags, cycles)
    }

    /// The injected results of both ADCs.
    fn injected_data(&mut self, count: usize) -> [Vec<u32>; 2] {
        [ADC, ADC2].map(|base| {
            let data = reg::JDR[..count].iter();
            data.map(|register| self.mcu.read(base + register, Size::Word).unwrap()).collect()
        })
    }
}

// ---- ADC2 by itself ----

/// Table 301 and DS13633 rev 3 table 26: ADC2 has the channels of ADC1, its own
/// results, the interrupt of ADC1 and, by table 137, request 123.
#[test]
fn adc2_converts_without_adc1() {
    let mut b = bench();
    b.on_2().four().regular_2(&[4, 3, 2, 1]).put(ADC2 + reg::IER, EOS);
    serve(&mut b, 123, ADC2 + reg::DR, 0b01, 4);
    b.put(ADC2 + reg::CFGR1, CFGR1_RESET | DMA_CIRCULAR).command_2(ADSTART);
    assert_eq!(b.get_2(reg::CR), ADVREGEN | ADEN | ADSTART);
    b.cycles(LATENCY + 4 * CONVERSION);
    assert_eq!(b.get_2(reg::ISR) & (EOSMP | EOS | OVR), EOSMP | EOS);
    b.cycles(10);
    assert!(b.interrupts());
    assert_eq!(words(&mut b, 2), [0x0C00_1000, 0x0400_0800]);
    assert_eq!(b.rises("ADC2_DMA").len(), 4);
    assert!(b.rises("ADC1_DMA").is_empty());
    assert_eq!((b.get(reg::CR), b.get(reg::ISR)), (DEEPPWD, 0));
}

/// Section 33.7.1: the flags of ADC1, and those of ADC2 16 bits above.
#[test]
fn csr_has_the_flags_of_both() {
    let mut b = dual(0);
    b.regular(&[1]).regular_2(&[2]).command_2(ADSTART).us(3);
    let flags = EOSMP | EOC | EOS;
    assert_eq!(b.get(reg::CSR), (flags | LDORDY) << 16 | LDORDY);
    b.get_2(reg::DR);
    b.put(ADC2 + reg::ISR, FLAGS).command(ADSTART).us(3);
    assert_eq!(b.get(reg::CSR), LDORDY << 16 | flags | LDORDY);
    // Read-only.
    assert_eq!(b.set(reg::CSR, 0).get(reg::CSR), LDORDY << 16 | flags | LDORDY);
}

/// Each ADC keeps the clock that they share.
#[test]
fn either_adc_keeps_the_clock_on() {
    for (is_second, what_of) in [
        (false, "stopping the clock of ADC1 while it is enabled or calibrates"),
        (true, "stopping the clock of ADC2 while it is enabled or calibrates"),
    ] {
        let mut b = bench();
        if is_second {
            b.on_2()
        } else {
            b.on()
        };
        let enr = b.mcu.read(AHB2ENR1, Size::Word).unwrap();
        let fault = b.mcu.write(AHB2ENR1, Size::Word, enr & !ADC12EN).unwrap_err();
        assert_eq!(what(fault), what_of);
    }
}

/// Section 11.8.7: ADC12RST resets both.
#[test]
fn a_reset_in_rcc_is_of_both_adcs() {
    let mut b = dual(SIMULTANEOUS);
    b.put(AHB2RSTR1, ADC12EN).put(AHB2RSTR1, 0).us(1);
    assert_eq!([b.get(reg::CR), b.get_2(reg::CR), b.get(reg::CCR)], [DEEPPWD, DEEPPWD, 0]);
    assert_eq!(b.get(reg::CSR), 0);
}

// ---- simultaneous ----

/// Figure 261: "Regular simultaneous mode", with the software start and the
/// trigger of ADC1. "Once the user sets bit ADSTART … of the master ADC, the
/// corresponding bit of the slave ADC is also automatically set".
#[test]
fn regular_groups_run_simultaneously() {
    for is_triggered in [false, true] {
        let mut b = dual(SIMULTANEOUS);
        b.regular(&[1, 2, 3]).regular_2(&[4, 3, 1]).tim6(200);
        // "The bits EXTEN … of the slave ADC are don't care."
        b.put(ADC2 + reg::CFGR1, CFGR1_RESET | RISING);
        let trigger = if is_triggered { BY_TIM6 } else { 0 };
        b.set(reg::CFGR1, CFGR1_RESET | trigger).command(ADSTART);
        assert_eq!(b.get_2(reg::CR) & ADSTART, ADSTART);
        let events =
            if is_triggered { b.events_from_trigger(EOC, 100) } else { b.events(EOC, 100) };
        let at = |place| LATENCY + CONVERSION * place;
        let expected: Vec<Event> =
            (1..=3).flat_map(|place| [(at(place), 0, EOC), (at(place), 1, EOC)]).collect();
        assert_eq!(events, expected);
        // A hardware trigger leaves both started.
        let started = if is_triggered { ADSTART } else { 0 };
        assert_eq!([b.get(reg::CR), b.get_2(reg::CR)].map(|cr| cr & ADSTART), [started; 2]);
    }
}

/// "An injection request (either on master or on the slave) aborts the current
/// simultaneous conversions, which are restarted once the injected conversion
/// is completed."
#[test]
fn an_injection_on_either_adc_stops_both() {
    for index in [0, 1] {
        let mut b = dual(SIMULTANEOUS);
        b.regular(&[1, 2]).regular_2(&[3, 4]).injected(&[4], 0).injected_2(&[2]);
        b.command(ADSTART).cycles(LATENCY + CONVERSION + 10);
        b.get(reg::DR);
        b.get_2(reg::DR);
        let _ = if index == 0 { b.command(JADSTART) } else { b.command_2(JADSTART) };
        let over = 4 + CONVERSION;
        let resumed = over + CONVERSION;
        let expected = [(over, index, JEOC), (resumed, 0, EOC), (resumed, 1, EOC)];
        assert_eq!(b.events(EOC | JEOC, 100), expected);
        assert_eq!([b.get(reg::DR), b.get_2(reg::DR)], [0x800, 0x1000]);
    }
}

/// Figure 260: "Injected simultaneous mode". "Regular conversions can be
/// performed on one or all ADCs. In that case, they are independent of each
/// other".
#[test]
fn injected_groups_run_simultaneously() {
    let mut b = dual(INJECTED_SIMULTANEOUS);
    b.injected(&[1, 2, 3, 4], J_BY_TIM6).injected_2(&[4, 3, 2, 1]).regular(&[2]).tim6(600);
    b.set(reg::CFGR1, CFGR1_RESET | CONT).command(JADSTART);
    assert_eq!(b.get_2(reg::CR) & JADSTART, JADSTART);
    assert_eq!(b.get_2(reg::CR) & ADSTART, 0);
    let events = b.events_from_trigger(JEOC | JEOS, 290);
    let at = |place| LATENCY + CONVERSION * place;
    let flags = |place| if place == 4 { JEOC | JEOS } else { JEOC };
    let expected: Vec<Event> = (1..=4)
        .flat_map(|place| [(at(place), 0, flags(place)), (at(place), 1, flags(place))])
        .collect();
    assert_eq!(events, expected);
    let ascending = vec![0x400, 0x800, 0xC00, 0x1000];
    let descending = ascending.iter().rev().copied().collect();
    assert_eq!(b.injected_data(4), [ascending, descending]);
    // ADC1's regular group goes on by itself.
    b.command(ADSTART | JADSTART);
    assert_eq!(b.get_2(reg::CR) & ADSTART, 0);
    b.events(EOC, 30);
    assert_eq!(b.get(reg::DR), 0x800);
}

/// "If JDISCEN = 1, each simultaneous conversion of the injected sequence
/// requires an injected trigger event to occur."
#[test]
fn a_discontinuous_injected_pair_has_a_trigger_for_each_conversion() {
    let mut b = dual(INJECTED_SIMULTANEOUS);
    b.injected(&[1, 2], J_BY_TIM6).injected_2(&[3, 4]).tim6(100);
    b.set(reg::CFGR1, CFGR1_RESET | JDISCEN).command(JADSTART);
    let first = LATENCY + CONVERSION;
    let both = JEOC | JEOS;
    let expected = [(first, 0, JEOC), (first, 1, JEOC), (first + 100, 0, both)];
    let events = b.events_from_trigger(both, 190);
    assert_eq!(events[..3], expected);
    assert_eq!(events[3..], [(first + 100, 1, both)]);
}

/// DUAL at 00001: "It is possible to interrupt the simultaneous conversion of a
/// regular group to start the simultaneous conversion of an injected group."
#[test]
fn a_simultaneous_injection_interrupts_simultaneous_conversions() {
    let mut b = dual(BOTH_SIMULTANEOUS);
    b.regular(&[1]).regular_2(&[2]).injected(&[3], 0).injected_2(&[4]);
    b.command(ADSTART).cycles(10).command(JADSTART);
    let over = 4 + CONVERSION;
    let resumed = over + CONVERSION;
    let expected = [(over, 0, JEOC), (over, 1, JEOC), (resumed, 0, EOC), (resumed, 1, EOC)];
    assert_eq!(b.events(EOC | JEOC, 100), expected);
    assert_eq!(b.injected_data(1), [vec![0xC00], vec![0x1000]]);
}

/// The sequences must have "the same length", and the "N-th conversion in
/// master and slave … the same sampling time", and "Do not convert the same
/// channel on the two ADCs".
#[test]
fn simultaneous_groups_have_to_match() {
    let differs = "groups of ADC1 and ADC2 that run together with other lengths, sampling times, \
                   resolutions or oversampling";
    let starts = |b: &mut Bench| b.refused(reg::CR, ADVREGEN | ADSTART);
    let mut b = dual(SIMULTANEOUS);
    assert_eq!(starts(b.regular(&[1, 2]).regular_2(&[3])), differs);
    let mut b = dual(SIMULTANEOUS);
    b.regular(&[1]).regular_2(&[3]).set(reg::SMPR[0], 2 << 3);
    assert_eq!(starts(&mut b), differs);
    let mut b = dual(SIMULTANEOUS);
    b.regular(&[1]).regular_2(&[3]).put(ADC2 + reg::CFGR1, CFGR1_RESET | 1 << 2);
    assert_eq!(starts(&mut b), differs);
    let mut b = dual(SIMULTANEOUS);
    let same = "the same channel converted by ADC1 and ADC2 at the same time";
    assert_eq!(starts(b.regular(&[1, 2]).regular_2(&[3, 2])), same);
    let mut b = dual(INJECTED_SIMULTANEOUS);
    b.injected(&[1], 0).injected_2(&[1]);
    assert_eq!(b.refused(reg::CR, ADVREGEN | JADSTART), same);
}

// ---- interleaved ----

/// Table 320: DELAY has 1 to 16 cycles, and at most 15 with 10 bits and 13 with
/// 8 bits, which are "Delay between the end of the master ADC sampling phase
/// and the beginning of the slave ADC sampling phase" (section 33.7.2).
#[test]
fn delay_is_between_the_samplings() {
    for (res, sar, most) in [(0, 17, 16), (1, 15, 16), (2, 13, 15), (3, 11, 13)] {
        for field in 0..16 {
            let mut b = dual(INTERLEAVED | field << 8);
            b.set(reg::CFGR1, CFGR1_RESET | res << 2);
            b.put(ADC2 + reg::CFGR1, CFGR1_RESET | res << 2);
            b.regular(&[1]).regular_2(&[1]).command(ADSTART);
            let done = LATENCY + 5 + sar;
            let later = 5 + u64::from(field + 1).min(most);
            let expected = [(done, 0, EOC), (done + later, 1, EOC)];
            assert_eq!(b.events(EOC, 60), expected, "RES {res}, DELAY {field}");
        }
    }
}

/// Figure 262: "Interleaved mode on one channel in continuous conversion mode",
/// with 6 cycles, and figure 264: an injection on one of them aborts both, and
/// "the sequence is restarted from the master".
#[test]
fn interleaved_conversions_go_on_and_resume_with_adc1() {
    for index in [0, 1] {
        let mut b = dual(INTERLEAVED | 5 << 8);
        b.regular(&[1]).regular_2(&[1]).injected(&[2], 0).injected_2(&[2]);
        b.set(reg::CFGR1, CFGR1_RESET | CONT).command(ADSTART);
        let first = LATENCY + CONVERSION;
        let expected =
            [(first, 0, EOC), (first + 11, 1, EOC), (first + 22, 0, EOC), (first + 33, 1, EOC)];
        assert_eq!(b.events(EOC, first + 35), expected);
        let _ = if index == 0 {
            b.command(ADSTART | JADSTART)
        } else {
            b.command_2(ADSTART | JADSTART)
        };
        let over = 4 + CONVERSION;
        let resumed = over + CONVERSION;
        let expected = [
            (over, index, JEOC),
            (resumed, 0, EOC),
            (resumed + 11, 1, EOC),
            (resumed + 22, 0, EOC),
        ];
        assert_eq!(b.events(EOC | JEOC, resumed + 23), expected);
    }
}

/// Figure 269, with DUAL at 00011: "the interleaved conversion is interrupted
/// immediately and the simultaneous injected conversion starts".
#[test]
fn a_simultaneous_injection_interrupts_interleaved_conversions() {
    let mut b = dual(INTERLEAVED_AND_SIMULTANEOUS | 5 << 8);
    b.regular(&[1]).regular_2(&[1]).injected(&[2, 3], 0).injected_2(&[3, 2]);
    b.set(reg::CFGR1, CFGR1_RESET | CONT).command(ADSTART).cycles(20);
    b.command(ADSTART | JADSTART);
    let first = 4 + CONVERSION;
    let over = first + CONVERSION;
    let expected = [
        (first, 0, JEOC),
        (first, 1, JEOC),
        (over, 0, JEOC),
        (over, 1, JEOC),
        (over + CONVERSION, 0, EOC),
        (over + CONVERSION + 11, 1, EOC),
    ];
    assert_eq!(b.events(EOC | JEOC, over + CONVERSION + 12), expected);
}

/// "An ADC cannot start a conversion if the complementary ADC is still sampling
/// its input".
#[test]
fn interleaved_samplings_may_not_overlap() {
    // 5 cycles of sampling and 12 or 13 of DELAY, of the 17 of a conversion.
    for (field, is_refused) in [(11, false), (12, true)] {
        let mut b = dual(INTERLEAVED | field << 8);
        b.regular(&[1]).regular_2(&[1]).set(reg::CFGR1, CFGR1_RESET | CONT);
        if is_refused {
            let what = "ADC1 and ADC2 interleaved so that one begins while the other samples \
                        (DELAY, SMPx)";
            assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
        } else {
            b.command(ADSTART);
            assert_eq!(b.events(EOC, 200).len(), 16);
        }
    }
}

// ---- alternate ----

/// Figure 265: the first trigger converts "all injected master ADC channels in
/// the group", the second those of the slave, "And so on".
#[test]
fn injected_triggers_alternate_between_the_adcs() {
    let mut b = dual(ALTERNATE);
    b.injected(&[1, 2], J_BY_TIM6).injected_2(&[3]).tim6(100).command(JADSTART);
    assert_eq!(b.get_2(reg::CR) & JADSTART, JADSTART);
    let first = LATENCY + CONVERSION;
    let (second, both) = (first + CONVERSION, JEOC | JEOS);
    let expected = [
        (first, 0, JEOC),
        (second, 0, both),
        (100 + first, 1, both),
        (200 + first, 0, JEOC),
        (200 + second, 0, both),
        (300 + first, 1, both),
    ];
    assert_eq!(b.events_from_trigger(both, 390), expected);
    let what_of = "the alternate trigger mode with JEXTEN of ADC1_JSQR at 0";
    let mut b = dual(ALTERNATE);
    b.injected(&[1], 0).injected_2(&[3]);
    assert_eq!(b.refused(reg::CR, ADVREGEN | JADSTART), what_of);
}

/// Figure 266: with JDISCEN each trigger converts one channel, of the ADCs in
/// turn.
#[test]
fn discontinuous_triggers_alternate_channel_by_channel() {
    let mut b = dual(ALTERNATE);
    b.injected(&[1, 2], J_BY_TIM6).injected_2(&[3, 4]).tim6(100);
    b.set(reg::CFGR1, CFGR1_RESET | JDISCEN).command(JADSTART);
    let (first, both) = (LATENCY + CONVERSION, JEOC | JEOS);
    let expected = [
        (first, 0, JEOC),
        (100 + first, 1, JEOC),
        (200 + first, 0, both),
        (300 + first, 1, both),
        (400 + first, 0, JEOC),
    ];
    assert_eq!(b.events_from_trigger(both, 490), expected);
}

/// Figure 267: "in order to ensure synchronization after the injected
/// conversion, the regular conversion of all (master/slave) ADCs is stopped and
/// resumed synchronously".
#[test]
fn alternate_injections_keep_the_regular_conversions_together() {
    let mut b = dual(SIMULTANEOUS_AND_ALTERNATE);
    b.regular(&[1, 2]).regular_2(&[2, 1]).injected(&[3], J_BY_TIM6).injected_2(&[4]).tim6(150);
    b.set(reg::CFGR1, CFGR1_RESET | CONT).command(ADSTART).command(ADSTART | JADSTART);
    let events = b.events_from_trigger(EOC | JEOC, 440);
    let injected: Vec<_> = events.iter().filter(|event| event.2 == JEOC).collect();
    let over = 4 + CONVERSION;
    assert_eq!(injected, [&(over, 0, JEOC), &(150 + over, 1, JEOC), &(300 + over, 0, JEOC)]);
    let regular = |index| {
        let of = events.iter().filter(move |event| event.1 == index && event.2 == EOC);
        of.map(|event| event.0).collect::<Vec<_>>()
    };
    assert_eq!(regular(0), regular(1));
    // No conversion is under way between an injection and its end.
    assert!(regular(0).contains(&(over + CONVERSION)), "{events:?}");
}

/// Figure 268: a trigger during the injected conversion of the other ADC "is
/// served", and one during the ADC's own "is ignored because the associated
/// alternate conversion is not complete".
#[test]
fn a_trigger_during_the_adcs_own_injected_conversion_is_ignored() {
    let mut b = dual(ALTERNATE);
    b.injected(&[1], J_BY_TIM6).injected_2(&[3]).tim6(12).command(JADSTART);
    // The triggers at 0, 12, 36 and 48 convert, and those at 24 and 60 do not.
    let done = LATENCY + CONVERSION;
    let expected =
        [(done, 0, JEOC), (12 + done, 1, JEOC), (36 + done, 0, JEOC), (48 + done, 1, JEOC)];
    assert_eq!(b.events_from_trigger(JEOC, 80), expected);
}

// ---- the data ----

/// Have channel 0 of the GPDMA read `register` `items` times for `request`, in
/// units of `width` of CxTR1.
fn serve(b: &mut Bench, request: u32, register: u32, width: u32, items: u32) {
    b.or(AHB1ENR, 1).us(1);
    for word in 0..4 {
        b.put(SRAM1 + 4 * word, 0);
    }
    b.put(GPDMA1 + channel::TR1, DINC | width | width << 16).put(GPDMA1 + channel::TR2, request);
    b.put(GPDMA1 + channel::BR1, items << width).put(GPDMA1 + channel::SAR, register);
    b.put(GPDMA1 + channel::DAR, SRAM1).put(GPDMA1 + channel::CR, CHANNEL);
}

fn words(b: &mut Bench, count: u32) -> Vec<u32> {
    (0..count).map(|index| b.mcu.read(SRAM1 + 4 * index, Size::Word).unwrap()).collect()
}

/// Section 33.7.3: RDATA_SLV is above RDATA_MST. With DAMDF at 10 they are
/// half-words, and with 11 bytes. "Both EOC flags are cleared when the DMA
/// reads the ADC12_CDR register."
#[test]
fn cdr_has_the_results_of_both() {
    for (damdf, res, expected) in [(HALVES, 0, 0x0C00_0400), (BYTES, 3, 0x3010)] {
        let mut b = dual(SIMULTANEOUS | damdf);
        let cfgr1 = CFGR1_RESET | res << 2;
        b.set(reg::CFGR1, cfgr1).put(ADC2 + reg::CFGR1, cfgr1).regular(&[1]).regular_2(&[3]);
        b.command(ADSTART).us(3);
        assert_eq!(b.get(reg::CSR) & (EOC << 16 | EOC), EOC << 16 | EOC);
        assert_eq!(b.get(reg::CDR), expected);
        assert_eq!(b.get(reg::CSR) & (EOC << 16 | EOC), 0);
    }
    let mut b = dual(SIMULTANEOUS);
    b.regular(&[1]).regular_2(&[3]).command(ADSTART).us(3);
    let fault = b.mcu.read(ADC + reg::CDR, Size::Word).unwrap_err();
    assert_eq!(what(fault), "a read of ADC12_CDR without DAMDF and a regular dual mode");
}

/// "A single DMA request is generated each time both master and slave EOC
/// events have occurred", on the request of ADC1, in the simultaneous and in
/// the interleaved mode.
#[test]
fn one_dma_channel_takes_the_results_of_both() {
    for mode in [SIMULTANEOUS, INTERLEAVED] {
        let mut b = dual(mode | HALVES | 5 << 8);
        serve(&mut b, 0, ADC + reg::CDR, 0b10, 3);
        // OVRMOD, for the erratum of section 2.8.3.
        b.put(ADC2 + reg::CFGR1, CFGR1_RESET | OVRMOD);
        b.regular(&[1, 2, 3]).regular_2(&[3, 1, 2]);
        b.set(reg::CFGR1, CFGR1_RESET | OVRMOD | DMA_CIRCULAR).command(ADSTART).us(10);
        assert_eq!(words(&mut b, 3), [0x0C00_0400, 0x0400_0800, 0x0800_0C00]);
        assert_eq!(b.rises("ADC1_DMA").len(), 3);
        assert!(b.rises("ADC2_DMA").is_empty());
        assert_eq!(b.get(reg::CSR) & (OVR << 16 | OVR), 0);
    }
}

/// With DMNGT at 01 the DMA's last item ends the conversions of both ADCs.
#[test]
fn the_dmas_last_item_ends_the_conversions_of_both() {
    let mut b = dual(SIMULTANEOUS | HALVES);
    serve(&mut b, 0, ADC + reg::CDR, 0b10, 2);
    b.regular(&[1]).regular_2(&[3]).put(ADC2 + reg::CFGR1, CFGR1_RESET | OVRMOD);
    b.set(reg::CFGR1, CFGR1_RESET | OVRMOD | CONT | DMA_ONE_SHOT).command(ADSTART).us(20);
    assert_eq!(words(&mut b, 3), [0x0C00_0400, 0x0C00_0400, 0]);
    assert_eq!(b.get(reg::CSR) & (OVR << 16 | EOC << 16 | OVR | EOC), 0);
    assert_eq!(b.events(EOSMP, 100).len(), 2, "the flags from before");
    assert_eq!(b.events(EOSMP, 100), []);
}

/// "If an overrun is detected on one of the ADCs … the DMA requests are no
/// longer issued".
#[test]
fn an_overrun_of_one_stops_the_requests_of_both() {
    let mut b = dual(SIMULTANEOUS);
    serve(&mut b, 0, ADC + reg::DR, 0b01, 100);
    b.regular(&[1]).regular_2(&[3]);
    b.set(reg::CFGR1, CFGR1_RESET | CONT | DMA_CIRCULAR).command(ADSTART).us(40);
    assert_eq!(b.get(reg::CSR) & (OVR << 16), OVR << 16);
    // ADC2 has 8 results in its FIFO as its ninth comes.
    assert!((8..=9).contains(&b.rises("ADC1_DMA").len()));
}

// ---- the registers ----

/// "The bits CONT, AUTDLY, DISCEN, DISCNUM[2:0], JDISCEN, JAUTO of the ADC_CFGR
/// register are shared between the master and slave ADC".
#[test]
fn adc2_has_the_shared_bits_of_adc1() {
    let mut b = dual(SIMULTANEOUS);
    b.set(reg::CFGR1, CFGR1_RESET | DISCEN | 0b101 << 17 | JDISCEN | OVRMOD);
    let shared = DISCEN | 0b101 << 17 | JDISCEN;
    assert_eq!(b.get_2(reg::CFGR1), CFGR1_RESET | shared);
    b.put(ADC2 + reg::CFGR1, CFGR1_RESET | CONT | 1 << 2);
    assert_eq!(b.get_2(reg::CFGR1), CFGR1_RESET | shared | 1 << 2);
    let mut b = dual(0);
    b.set(reg::CFGR1, CFGR1_RESET | CONT);
    assert_eq!(b.get_2(reg::CFGR1), CFGR1_RESET);
}

/// ADSTP of ADC1 stops both, and "the other ADSTP control bit of the slave ADC
/// has no effect in dual ADC mode" (section 33.6.3).
#[test]
fn adstp_of_adc1_stops_both() {
    let mut b = dual(SIMULTANEOUS);
    b.regular(&[1]).regular_2(&[3]).set(reg::CFGR1, CFGR1_RESET | CONT | OVRMOD);
    b.command(ADSTART).us(3).command_2(ADSTP);
    assert_eq!([b.get(reg::CR), b.get_2(reg::CR)].map(|cr| cr & ADSTART), [ADSTART; 2]);
    b.command(ADSTP);
    assert_eq!([b.get(reg::CR), b.get_2(reg::CR)].map(|cr| cr & ADSTART), [0; 2]);
    b.events(EOC | EOSMP, 1);
    assert_eq!(b.events(EOC | EOSMP, 100), []);
}

/// Section 33.7.2: "The software is allowed to write these bits only when the
/// ADCs are disabled". 10 is reserved in DUAL, and 01 in DAMDF.
#[test]
fn ccr_is_written_with_both_adcs_disabled() {
    let mut b = dual(0);
    b.command(ADDIS);
    let what = "a change of DEEPPWD, ADVREGEN, ADCALLIN, ADC2_DIFSEL or ADC12_CCR while ADC2 is \
                not disabled";
    assert_eq!(b.refused(reg::CCR, SIMULTANEOUS), what);
    b.command_2(ADDIS).set(reg::CCR, INTERLEAVED | 3 << 8 | HALVES);
    assert_eq!(b.get(reg::CCR), INTERLEAVED | 3 << 8 | HALVES);
    for value in [0b00100, 0b01000, 0b01010, 0b10000, 0b01 << 14] {
        assert_eq!(b.refused(reg::CCR, value), RESERVED[0], "{value:#x}");
    }
    assert_eq!(DUAL | DELAY | DAMDF, 0xCF1F);
}

/// The same value changes nothing: Embassy writes one for ADC2 while ADC1 is
/// enabled.
#[test]
fn ccr_takes_the_value_that_it_has_at_any_time() {
    let mut b = dual(SIMULTANEOUS);
    b.set(reg::CCR, SIMULTANEOUS);
    assert_eq!(b.get(reg::CCR), SIMULTANEOUS);
    b.regular(&[1]).regular_2(&[3]).command(ADSTART).set(reg::CCR, SIMULTANEOUS);
}

/// What the manual leaves open, or forbids, is refused.
#[test]
fn what_a_dual_mode_does_not_do_faults() {
    let started = |ccr: u32, set: &dyn Fn(&mut Bench)| {
        let mut b = dual(ccr);
        b.regular(&[1]).regular_2(&[3]);
        set(&mut b);
        b.refused(reg::CR, ADVREGEN | ADSTART)
    };
    let cfgr1 = |bits| {
        move |b: &mut Bench| {
            b.set(reg::CFGR1, CFGR1_RESET | bits);
        }
    };
    let delayed = "AUTDLY or JAUTO in ADC1_CFGR1 in a dual mode";
    assert_eq!(started(SIMULTANEOUS, &cfgr1(AUTDLY)), delayed);
    assert_eq!(started(INTERLEAVED, &cfgr1(MDF)), "the MDF with ADC1 and ADC2 interleaved");
    // "Individual DMA requests on each ADC cannot be used and it is mandatory
    // to use the DAMDF mode".
    assert_eq!(
        started(INTERLEAVED, &cfgr1(DMA_CIRCULAR)),
        "the DMA with ADC1 and ADC2 interleaved without DAMDF"
    );
    let oversampled = started(INTERLEAVED, &|b| {
        b.set(reg::CFGR2, ROVSE | 1 << 16).put(ADC2 + reg::CFGR2, ROVSE | 1 << 16);
    });
    assert_eq!(oversampled, "the oversampler of ADC1 and ADC2 in an interleaved mode");
    let mut b = dual(SIMULTANEOUS);
    b.regular(&[1]).regular_2(&[3]);
    let error = b.mcu.write(ADC2 + reg::CR, Size::Word, ADVREGEN | ADSTART).unwrap_err();
    assert_eq!(what(error), "ADSTART or JADSTART in ADC2_CR for a group that ADC1 starts");
    let error = b.mcu.read(ADC + reg::CDR2, Size::Word).unwrap_err();
    assert_eq!(what(error), "ADC12_CDR2, whose data alternate between ADC1 and ADC2");
}

// ---- the errata ----

/// ES0553 section 2.8.1: "an unexpected regular conversion may start at the end
/// of the second injected conversion …, if the second injected conversion
/// starts exactly at the same time than the end of the first".
#[test]
fn injections_back_to_back_in_an_interleaved_mode_are_an_erratum() {
    for (mode, later, findings) in
        [(INTERLEAVED, 0, 1), (INTERLEAVED_AND_SIMULTANEOUS, 0, 1), (INTERLEAVED, 1, 0), (0, 0, 0)]
    {
        let mut b = dual(mode);
        b.allow(FindingKind::Erratum).injected(&[1], 0).injected_2(&[2]).command(JADSTART);
        b.until(JEOC);
        b.cycles(later).command(JADSTART).us(5);
        assert_eq!(b.kinds(), vec![FindingKind::Erratum; findings], "{mode}, {later}");
    }
}

/// ES0553 section 2.8.3: "ADC slave data may be shifted" with "one DMA channel"
/// and "OVRMOD = 0", unless one sets "OVRMOD = 1" or uses "two DMA channels".
#[test]
fn one_dma_channel_without_ovrmod_is_an_erratum() {
    for (damdf, ovrmod, findings) in [(HALVES, 0, 1), (HALVES, OVRMOD, 0), (0, 0, 0)] {
        let mut b = dual(SIMULTANEOUS | damdf);
        b.allow(FindingKind::Erratum).regular(&[1]).regular_2(&[3]);
        b.put(ADC2 + reg::CFGR1, CFGR1_RESET | ovrmod | DMA_CIRCULAR);
        b.set(reg::CFGR1, CFGR1_RESET | ovrmod | DMA_CIRCULAR).command(ADSTART);
        assert_eq!(b.kinds(), vec![FindingKind::Erratum; findings]);
    }
}

// ---- other peripherals ----

/// Table 367: the results of ADC2 are on ADCITF2, which a filter has by its
/// DATSRC of 11.
#[test]
fn the_mdf_takes_the_results_of_adc2() {
    const FILTER_1: u32 = 0x4002_5000 + mdf::reg::FILTER;
    let mut b = dual(0);
    b.or(AHB1ENR, 1 << 3).put(0x4002_5000 + mdf::reg::CKGCR, mdf::CKGDEN).us(1);
    b.put(FILTER_1 + mdf::reg::DFLTCICR, 3 << 8 | 1 << 4 | 0b11);
    b.put(FILTER_1 + mdf::reg::DFLTRSFR, 0x81).put(FILTER_1 + mdf::reg::DFLTCR, 1).us(1);
    // ADC1's go to ADCITF1, and not to the filter.
    b.regular(&[4]).set(reg::CFGR1, CFGR1_RESET | MDF).command(ADSTART).us(3);
    b.regular_2(&[1, 2, 3, 4]).put(ADC2 + reg::CFGR1, CFGR1_RESET | MDF).command_2(ADSTART);
    b.cycles(LATENCY + 4 * CONVERSION).us(1);
    let sample = b.mcu.read(FILTER_1 + mdf::reg::DFLTDR, Size::Word).unwrap();
    assert_eq!(sample >> 8, 0x400 + 0x800 + 0xC00 + 0x1000);
}

/// Section 33.4.29: the watchdogs of ADC2 have the signals adc2_awd1 to
/// adc2_awd3, apart from those of ADC1. Table 565 has the first as ETR source
/// 11 of TIM4, which counts it here.
#[test]
fn the_watchdogs_of_adc2_have_their_own_signals() {
    const TIM4: u32 = 0x4000_0800;
    let mut b = dual(0);
    // TIM4_AF1, and ECE of TIM4_SMCR.
    b.or(APB1ENR1, 1 << 2).us(1).put(TIM4 + 0x60, 11 << 14).put(TIM4 + 8, 1 << 14).put(TIM4, 1);
    b.regular_2(&[1]).put(ADC2 + reg::HTR[0], 0x800).put(ADC2 + reg::CFGR1, CFGR1_RESET | AWD1EN);
    for volts in [0.1, 3.0, 0.1, 3.0] {
        b.volts("PC0", volts).command_2(ADSTART).us(3);
        b.get_2(reg::DR);
    }
    assert_eq!(b.rises(AWD_ADC2[0]).len(), 2);
    assert!(b.rises(AWD[0]).is_empty());
    assert_eq!(b.mcu.read(TIM4 + 0x24, Size::Word).unwrap(), 2);
}
