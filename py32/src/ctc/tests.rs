//! Tests of the CTC against the PY32F07X Reference Manual V0.2 ("RM"), on
//! [`crate::testing`]'s bench.
//!
//! SYSCLK is the HSI at 24 MHz, from which the PLL makes 48 MHz: two of the
//! counter's clocks in a cycle.

use microsim_core::sim::net::Square;
use microsim_core::units::Frequency;
use microsim_loader::Segment;

use super::*;
use crate::Param;
use crate::py32f072::{Config, device};
use crate::testing::{Bench, RCC_APBENR1, RCC_CFGR, add_crystal};

const CTC: u32 = 0x4000_6C00;
const RCC_CR: u32 = 0x4002_1000;
const RCC_ICSCR: u32 = 0x4002_1004;
const RCC_PLLCFGR: u32 = 0x4002_100C;
const RCC_APBRSTR1: u32 = 0x4002_102C;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_BDCR: u32 = 0x4002_105C;
const FLASH_ACR: u32 = 0x4002_2000;
const GPIOA: u32 = 0x5000_0000;
/// CTCEN in RCC_APBENR1, and CTCRST in RCC_APBRSTR1.
const CTCEN: u32 = 1 << 27;
const PWREN: u32 = 1 << 28;
const HSION: u32 = 1 << 8;
const PLLON: u32 = 1 << 24;
/// RCC_ICSCR as after a reset, but with the HSI at 24 MHz by its factory's
/// trim.
const ICSCR: u32 = 0x00FF_9080;
/// RM section 13.1.3.
const IRQ: u32 = 4;
/// CTC_CTL0 after a reset, with TRIMVALUE at 64.
const TRIMMED: u32 = 64 << 8;
/// CTC_CTL1 for SYNC: a pulse in 1000 clocks, with CKLIM at 2.
const CTL1: u32 = 2 << 16 | 999;
/// The same for 1 kHz, with CKLIM by section 9.3.5: 48000 × 0.12 % / 2.
const KHZ: u32 = 28 << 16 | 47_999;

fn bench() -> Bench {
    bench_with(Param::Typical)
}

/// The bench with the chip's fHSI at `hsi`, and the PLL on.
fn bench_with(hsi: Param) -> Bench {
    let config = Config::new(device()).param("fHSI", hsi).unwrap();
    let mut b = Bench::with(config, CTC).enable(RCC_APBENR1, CTCEN);
    b.or(FLASH_ACR, 1);
    write(&mut b, RCC_ICSCR, ICSCR);
    write(&mut b, RCC_PLLCFGR, 0b10);
    write(&mut b, RCC_CR, HSION | PLLON);
    wait(&mut b, 24_000);
    b
}

fn write(b: &mut Bench, address: u32, value: u32) {
    b.mcu.write(address, Size::Word, value).unwrap();
}

fn wait(b: &mut Bench, cycles: u64) {
    let now = b.mcu.cycles();
    b.at(now + cycles);
}

/// SYSCLK's frequency, the HSI's.
fn hsi(b: &Bench) -> u64 {
    b.mcu.chip.clock().hz()
}

fn trim(b: &mut Bench) -> u32 {
    (b.read(reg::CTL0) & TRIMVALUE) >> 8
}

/// Start the counter with CTC_CTL1 at `ctl1` and `bits` in CTC_CTL0.
fn start(b: &mut Bench, ctl1: u32, bits: u32) {
    let ctl0 = b.read(reg::CTL0);
    b.set(reg::CTL1, ctl1).set(reg::CTL0, ctl0 | bits | CNTEN);
}

/// A pulse by software.
fn pulse(b: &mut Bench) {
    let ctl0 = b.read(reg::CTL0);
    b.set(reg::CTL0, ctl0 | SWREFPUL);
}

/// Two pulses, `cycles` apart, with the counter as [`CTL1`] has it and `bits`
/// in CTC_CTL0, and CTC_SR after them.
fn judged(b: &mut Bench, cycles: u64, bits: u32) -> u32 {
    start(b, CTL1, bits);
    pulse(b);
    wait(b, cycles);
    pulse(b);
    b.read(reg::SR)
}

/// PA8 as SYNC, with what drives it: PY32F072 Datasheet V1.3 table 3-3.
fn sync(b: &mut Bench) -> DriverId {
    b.or(RCC_IOPENR, 1);
    let moder = b.mcu.read(GPIOA, Size::Word).unwrap();
    write(b, GPIOA, moder & !(0b11 << 16) | 0b10 << 16);
    write(b, GPIOA + 0x24, 4);
    let (rails, net) = (b.mcu.rails, b.mcu.pad("PA8").unwrap());
    let mut u2 = b.mcu.sim.build_component("U2", None).on(rails);
    let driver = u2.add_driver(net, Electrical::PLACEHOLDER);
    b.mcu.sim.drive(driver, Drive::Low);
    driver
}

/// A clock of `hz` on SYNC.
fn sync_clock(b: &mut Bench, hz: u64) {
    let driver = sync(b);
    let from = b.mcu.now() + Time::from_us(5);
    b.mcu.sim.drive(driver, Drive::Clock(Square::new(Frequency::from_hz(hz), from)));
}

#[test]
fn registers_have_their_reset_values() {
    let mut b = bench();
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// RM section 9.3.3: "the counter starts counting down from the RLVALUE value
/// when the first REF sync pulse signal is detected".
#[test]
fn the_first_pulse_starts_the_counter() {
    let mut b = bench();
    start(&mut b, CTL1, 0);
    wait(&mut b, 2000);
    assert_eq!(b.read(reg::SR), REFDIR);
    pulse(&mut b);
    assert_eq!(b.read(reg::SR), REFDIR);
    wait(&mut b, 499);
    assert_eq!(b.read(reg::SR), REFDIR);
    wait(&mut b, 1);
    assert_eq!(b.read(reg::SR), REFDIR | EREFIF);
}

/// RM section 9.3.4 and figure 9-2, with CKLIM at 2. A pulse 1000 clocks after
/// the last comes at 0, as section 9.3.5 has RLVALUE.
#[test]
fn a_pulse_is_judged_by_the_count_and_its_direction() {
    for (cycles, count, falls, flags, step) in [
        (500, 0, true, CKOKIF | EREFIF, 0),
        (499, 2, true, CKOKIF, 1),
        (501, 2, false, CKOKIF | EREFIF, -1),
        (498, 4, true, CKOKIF, 1),
        (497, 6, true, CKWARNIF, 2),
        (503, 6, false, CKWARNIF | EREFIF, -2),
        (373, 254, true, CKWARNIF, 2),
        (627, 254, false, CKWARNIF | EREFIF, -2),
        (372, 256, true, CKERR | ERRIF, 0),
        (10, 980, true, CKERR | ERRIF, 0),
        (628, 256, false, REFMISS | ERRIF | EREFIF, 0),
        (5000, 256, false, REFMISS | ERRIF | EREFIF, 0),
    ] {
        let direction = if falls { REFDIR } else { 0 };
        for automatic in [true, false] {
            let mut b = bench();
            let sr = judged(&mut b, cycles, if automatic { AUTOTRIM } else { 0 });
            assert_eq!(sr, count << 16 | direction | flags, "{cycles} cycles: {sr:#X}");
            let step = if automatic { step } else { 0 };
            assert_eq!(trim(&mut b), 64_u32.strict_add_signed(step), "{cycles} cycles");
        }
    }
}

/// RM section 9.3.3: "each time a REF synchronization pulse signal is detected,
/// the counter reloads the RLVALUE value".
#[test]
fn a_pulse_starts_the_counter_again() {
    let mut b = bench();
    judged(&mut b, 400, 0);
    b.set(reg::INTC, ENABLES);
    wait(&mut b, 498);
    pulse(&mut b);
    assert_eq!(b.read(reg::SR), 4 << 16 | REFDIR | CKOKIF);
}

/// RM section 9.4.1: with a step up of TRIMVALUE, "the frequency of PLL48M
/// increases by about 48KHz". Section 9.3.5: a write of it "will directly
/// affect the frequency of the HSI clock".
#[test]
fn a_step_of_trimvalue_changes_the_hsi_by_a_thousandth() {
    let mut b = bench();
    for (trim, hz) in [(64, 24_000_000), (65, 24_024_000), (62, 23_952_000), (64, 24_000_000)] {
        b.set(reg::CTL0, trim << 8);
        wait(&mut b, 1);
        assert_eq!(hsi(&b), hz, "{trim}");
    }
    // It adds to HSI_TRIM.
    b.set(reg::CTL0, 65 << 8);
    write(&mut b, RCC_ICSCR, ICSCR + 1);
    assert_eq!(hsi(&b), 24_072_000);
    // Either reset gives the middle back, and that of the chip HSI_TRIM too.
    write(&mut b, RCC_APBRSTR1, CTCEN);
    write(&mut b, RCC_APBRSTR1, 0);
    wait(&mut b, 1);
    assert_eq!((hsi(&b), b.read(reg::CTL0)), (24_048_000, TRIMMED));
}

/// RM section 9.4.1: TRIMVALUE is 64 after a reset.
#[test]
fn a_system_reset_puts_the_hsi_back() {
    let mut b = bench();
    b.set(reg::CTL0, 70 << 8);
    wait(&mut b, 1);
    assert_eq!(hsi(&b), 24_144_000);
    b.system_reset();
    assert_eq!(hsi(&b), 8_000_000);
}

/// RM section 9.3.4: "when an overflow event occurs, TRIMVALUE value is 127;
/// when a underflow event occurs, TRIMVALUE value is 0".
#[test]
fn a_trim_beyond_its_range_stays_at_its_end() {
    for (hsi_trim, from, cycles, to) in
        [(ICSCR - 15, 126, 497, 127), (ICSCR - 15, 127, 499, 127), (ICSCR + 15, 1, 503, 0)]
    {
        let mut b = bench();
        write(&mut b, RCC_ICSCR, hsi_trim);
        b.set(reg::CTL0, from << 8);
        let sr = judged(&mut b, cycles, AUTOTRIM);
        assert_eq!(sr & (TRIMERR | ERRIF), TRIMERR | ERRIF);
        assert_eq!(trim(&mut b), to);
        b.set(reg::INTC, ERRIF);
        assert_eq!(b.read(reg::SR) & (TRIMERR | ERRIF), 0);
    }
}

/// RM section 9.4.1: with AUTOTRIM "this bit is read-only".
#[test]
fn trimvalue_is_read_only_with_autotrim() {
    let mut b = bench();
    b.set(reg::CTL0, TRIMMED | AUTOTRIM).set(reg::CTL0, 70 << 8 | AUTOTRIM);
    assert_eq!(b.read(reg::CTL0), TRIMMED | AUTOTRIM);
    b.set(reg::CTL0, TRIMMED).set(reg::CTL0, 70 << 8);
    assert_eq!(b.read(reg::CTL0), 70 << 8);
}

/// RM section 9.3.5: 1 kHz has RLVALUE at 47999. The HSI is up to 5 % off over
/// the temperature, by PY32F072 Datasheet V1.3 table 5-15.
#[test]
fn autotrim_brings_the_hsi_to_its_frequency() {
    for (param, before) in
        [(Param::Minimum, 22_809_600), (Param::Typical, 24_000_000), (Param::Maximum, 25_209_600)]
    {
        let mut b = bench_with(param);
        assert_eq!(hsi(&b), before);
        sync_clock(&mut b, 1000);
        start(&mut b, KHZ, AUTOTRIM);
        let end = b.mcu.now() + Time::from_ms(60);
        b.mcu.advance_to(end).unwrap();
        assert!(hsi(&b).abs_diff(24_000_000) <= 24_000, "{}", hsi(&b));
        b.set(reg::INTC, ENABLES);
        let end = b.mcu.now() + Time::from_ms(5);
        b.mcu.advance_to(end).unwrap();
        assert_eq!(b.read(reg::SR) & (CKOKIF | CKWARNIF | ERRIF), CKOKIF);
        assert_eq!(b.mcu.sim.findings().len(), 0);
    }
}

/// RM section 9.3.2: REFSEL selects the LSE. Puya's example `CTC_Autotrim` has
/// RLVALUE at 1464 and CKLIM at 1 for it.
#[test]
fn the_lse_can_be_the_reference() {
    let mut b = bench_with(Param::Maximum);
    let ends = ["PC14", "PC15"].map(|pad| b.mcu.pad(pad).unwrap());
    add_crystal(&mut b.mcu.sim, ends, b.mcu.rails.gnd, 32_768, Some(Time::from_ms(1)));
    b.or(RCC_APBENR1, PWREN).or(0x4000_7000, 1 << 8);
    b.or(RCC_BDCR, 1);
    start(&mut b, 0b01 << 28 | 1 << 16 | 1464, AUTOTRIM);
    let end = b.mcu.now() + Time::from_ms(10);
    b.mcu.advance_to(end).unwrap();
    assert!(hsi(&b).abs_diff(24_000_000) <= 48_000, "{}", hsi(&b));
}

/// RM section 9.4.2: REFPOL selects the falling edge, and REFPSC divides the
/// reference by 1 to 128.
#[test]
fn refpol_selects_the_edge_and_refpsc_divides_the_reference() {
    for (refpol, refpsc, pulses) in [(0, 0, 8), (REFPOL, 0, 8), (0, 1, 4), (REFPOL, 3, 1)] {
        let mut b = bench();
        let driver = sync(&mut b);
        start(&mut b, KHZ | refpol | refpsc << 24, 0);
        let mut found = vec![];
        for edge in 0..16 {
            let now = b.mcu.now();
            let level = if edge % 2 == 0 { Drive::High } else { Drive::Low };
            b.mcu.sim.drive(driver, level);
            b.mcu.advance_to(now + Time::from_us(25)).unwrap();
            // A judged pulse sets CKERR. The first only starts the counter.
            if b.read(reg::SR) & CKERR != 0 {
                b.set(reg::INTC, ERRIF);
                found.push(edge);
            }
        }
        assert_eq!(found.len(), pulses - 1, "{refpol:#X} {refpsc}: {found:?}");
        assert!(found.iter().all(|edge| edge % 2 == u32::from(refpol != 0)), "{found:?}");
    }
}

/// RM section 9.3.2: "no greater than 48KHz".
#[test]
fn a_reference_above_48_khz_is_a_finding() {
    for (hz, refpsc, found) in [(48_000, 0, false), (50_000, 0, true), (50_000, 1, false)] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        sync_clock(&mut b, hz);
        start(&mut b, KHZ | refpsc << 24, 0);
        wait(&mut b, 24_000);
        assert_eq!(!b.mcu.sim.findings().is_empty(), found, "{hz} Hz");
    }
}

/// RM section 9.4.3: each flag requests the interrupt with its enable, and
/// CTC_INTC clears it.
#[test]
fn each_flag_requests_the_interrupt_with_its_enable() {
    for (flag, cycles) in [(EREFIF, 500), (ERRIF, 372), (CKWARNIF, 497), (CKOKIF, 499)] {
        for enable in [EREFIF, ERRIF, CKWARNIF, CKOKIF] {
            let mut b = bench();
            let sr = judged(&mut b, cycles, enable);
            assert_ne!(sr & flag, 0);
            wait(&mut b, 1);
            assert_eq!(b.requests(IRQ), sr & enable != 0, "{flag} {enable}");
            b.set(reg::INTC, enable);
            wait(&mut b, 1);
            assert_eq!(b.read(reg::SR) & ENABLES, sr & ENABLES & !enable);
            assert!(!b.requests(IRQ));
        }
    }
}

/// The counter wakes the chip for its own flags, without an access.
#[test]
fn the_counter_requests_the_interrupt_as_it_gets_to_0_and_stops() {
    for (enable, cycles) in [(EREFIF, 500), (ERRIF, 628)] {
        let mut b = bench();
        start(&mut b, CTL1, enable);
        pulse(&mut b);
        wait(&mut b, cycles);
        assert!(!b.requests(IRQ));
        wait(&mut b, 1);
        assert!(b.requests(IRQ));
    }
}

/// RM section 9.4.3, the note on REFMISS: clear CNTEN first, "to prevent the
/// REFMISS from setting again after clearing".
#[test]
fn refmiss_comes_back_until_cnten_is_clear() {
    let mut b = bench();
    start(&mut b, CTL1, 0);
    pulse(&mut b);
    wait(&mut b, 1000);
    b.set(reg::INTC, ERRIF);
    assert_eq!(b.read(reg::SR), REFDIR | REFMISS | ERRIF | EREFIF);
    b.set(reg::CTL0, TRIMMED).set(reg::INTC, ENABLES);
    assert_eq!(b.read(reg::SR), REFDIR);
}

/// RM section 9.4.1: SWREFPUL "is automatically cleared by hardware, returning
/// 0 when read".
#[test]
fn swrefpul_reads_0() {
    let mut b = bench();
    start(&mut b, CTL1, 0);
    pulse(&mut b);
    assert_eq!(b.read(reg::CTL0), TRIMMED | CNTEN);
}

/// RM section 9.4.2: "When CNTEN is 1, the value of this register cannot be
/// modified."
#[test]
fn ctl1_cannot_change_while_the_ctc_counts() {
    let mut b = bench();
    start(&mut b, CTL1, 0);
    b.set(reg::CTL1, CTL1);
    let fault = b.refused(reg::CTL1, CTL1 + 1);
    assert!(fault.contains("a change of CTC_CTL1 while CNTEN is set"), "{fault}");
}

#[test]
fn what_the_ctc_does_not_do_is_refused() {
    for (ctl1, ctl0, what) in [
        (CTL1_RESET, CNTEN, "the USB device's SOF"),
        (CTL1 | REFSEL, CNTEN, "a reserved REFSEL"),
        (999, CNTEN, "with CKLIM or RLVALUE at 0"),
        (2 << 16, CNTEN, "with CKLIM or RLVALUE at 0"),
        (CTL1, CNTEN | SWREFPUL, "SWREFPUL in the write"),
        (CTL1, 1 << 4, "a reserved bit of a CTC register"),
    ] {
        let mut b = bench();
        b.set(reg::CTL1, ctl1);
        let fault = b.refused(reg::CTL0, TRIMMED | ctl0);
        assert!(fault.contains(what), "{fault}");
    }
}

/// RM section 9.3.3: the counter "is clocked by the PLL48M".
#[test]
fn a_pulse_without_the_pll_is_refused() {
    let mut b = bench();
    write(&mut b, RCC_CR, HSION);
    wait(&mut b, 1);
    start(&mut b, CTL1, 0);
    let fault = b.refused(reg::CTL0, TRIMMED | CNTEN | SWREFPUL);
    assert!(fault.contains("while the PLL does not run"), "{fault}");
}

/// The counter goes on at the PLL's new rate from a trim on: here from a write
/// of HSI_TRIM half-way.
#[test]
fn a_change_of_the_plls_rate_changes_the_count_from_then_on() {
    let mut b = bench();
    start(&mut b, KHZ, 0);
    let from = b.mcu.now();
    pulse(&mut b);
    b.mcu.advance_to(from + Time::from_us(500)).unwrap();
    write(&mut b, RCC_ICSCR, ICSCR + 5);
    b.mcu.advance_to(from + Time::from_us(1000)).unwrap();
    pulse(&mut b);
    // 24000 clocks, and 24240.
    let count = b.read(reg::SR) >> 16;
    assert!(count.abs_diff(240) <= 2, "{count}");
    assert_eq!(b.read(reg::SR) & REFDIR, 0);
}

/// RM section 8.5.3: SYSCLK may be the PLL that the CTC trims.
#[test]
fn sysclk_from_the_pll_follows_the_trim() {
    let mut b = bench();
    write(&mut b, RCC_CFGR, 2);
    wait(&mut b, 10);
    assert_eq!(hsi(&b), 48_000_000);
    b.set(reg::CTL0, 65 << 8);
    wait(&mut b, 1);
    assert_eq!(hsi(&b), 48_048_000);
}

/// No document says what becomes of the counter in Stop mode, which stops the
/// PLL.
#[test]
fn stop_mode_while_the_ctc_counts_is_refused() {
    for on in [true, false] {
        let mut b = bench();
        // Sets SLEEPDEEP in the SCR and sleeps: `ldr r0, =0xE000ED10`,
        // `movs r1, #4`, `str r1, [r0]`, `wfi`, `b .`.
        let words =
            [0x2000_1000_u32, 0x0800_0009, 0x2104_4802, 0xBF30_6001, 0xBF00_E7FE, 0xE000_ED10];
        let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        b.mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
        write(&mut b, RCC_APBENR1, CTCEN);
        if on {
            start(&mut b, CTL1, 0);
        }
        let end = b.mcu.now() + Time::from_us(50);
        let result = b.mcu.advance_to(end).map_err(|fault| fault.to_string());
        assert_eq!(result.is_err_and(|fault| fault.contains("with the CTC's CNTEN set")), on);
    }
}
