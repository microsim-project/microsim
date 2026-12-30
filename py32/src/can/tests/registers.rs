//! The registers, the clock and the reset.

use super::*;

/// RM section 33.4.
#[test]
fn registers_have_their_reset_values() {
    let mut bus = Bus::untouched();
    for register in REGISTERS {
        if let Some(reset) = register.reset {
            assert_eq!(bus.get(register.offset), reset, "{}", register.name);
        }
    }
}

/// RM sections 33.4.14 and 33.4.15: the reset value is "0xXXXXXXXX".
#[test]
fn a_filter_cannot_be_read_before_it_is_written() {
    let mut bus = Bus::untouched();
    assert!(bus.b.unreadable(reg::ACFC).contains("not written"));
    bus.set(reg::ACFM + llc::TYPE, 5);
    assert_eq!(bus.get(reg::ACFM + llc::TYPE), 5);
}

/// RM section 33.4.1: VERSION is read-only.
#[test]
fn the_version_cannot_be_written() {
    let mut bus = Bus::untouched();
    bus.set(reg::TSNCR, CES);
    assert_eq!(bus.get(reg::TSNCR), 0x0201_0801);
}

/// RM section 33.3.3: "The CAN_ACBTR register can only be set when
/// CAN_MCR.RESET=1", and table 33-5 of the prescaler and the filters.
#[test]
fn the_bit_timing_and_the_filters_can_only_be_written_in_reset() {
    let mut bus = Bus::started(0);
    for (offset, value) in [
        (reg::ACBTR, TIMING + 1),
        (reg::RLSSP, RLSSP_RESET),
        (reg::ACFCR, 0),
        (reg::ACFC, 0),
        (reg::ACFM + llc::TYPE, 0),
    ] {
        assert!(bus.b.refused(offset, value).contains("RESET clear"), "{offset:#x}");
    }
    // RETLIM and REALIM "can be updated at any time" (section 33.4.3).
    bus.set(reg::RLSSP, 1 << RETLIM | 2 << REALIM | PRESCALER);
    assert_eq!(bus.get(reg::RLSSP), 0x1200_0005);
}

/// RM table 33-1: "SEG_1 ≥ SEG_2 + 1".
#[test]
fn a_first_segment_that_is_too_short_is_a_fault() {
    let mut bus = Bus::new();
    bus.set(reg::ACBTR, 3 << 16 | 3);
    assert!(bus.b.refused(reg::MCR, 0).contains("AC_SEG_1"));
    bus.set(reg::ACBTR, 3 << 16 | 4).set(reg::MCR, 0);
}

/// RM section 33.4.13: a value of ACFADR above 11 "is automatically treated as
/// the value ACF_NUMBER-1".
#[test]
fn acfadr_ends_at_the_last_filter() {
    let mut bus = Bus::untouched();
    bus.set(reg::ACFCR, 11).set(reg::ACFC, 0x1234);
    bus.set(reg::ACFCR, 1 << 16).set(reg::ACFC, 0x5678);
    bus.set(reg::ACFCR, 15);
    assert_eq!(bus.get(reg::ACFC), 0x1234);
}

/// RM table 33-5.
#[test]
fn a_software_reset_resets_what_the_table_says() {
    let mut bus = Bus::started(LBME | SACK | ROM | TSMODE | TBSEL);
    bus.set(reg::WECR, 3 << AFWL | 5);
    bus.set(reg::IER, RIF);
    bus.fill(&standard(1, &[]), 0);
    bus.sends(standard(2, &[1]));
    assert_eq!(bus.mcr(3 << RSTAT | 3 << TSSTAT), 1 << RSTAT | 1 << TSSTAT);
    bus.or(RESET);
    assert_eq!(bus.get(reg::MCR), ROM | TSMODE | TTTBM | MCR_RESERVED_ONE | RESET);
    assert_eq!(bus.get(reg::IFR), 0);
    assert_eq!(bus.get(reg::WECR), 3 << AFWL | EWL_RESET);
    assert_eq!(bus.get(reg::IER), RIF | IER_RESET & !IER_BITS);
    assert_eq!(bus.get(reg::ACBTR), TIMING);
    assert_eq!(bus.get(reg::ACFM), u32::MAX);
}

/// RM section 33.3.17: those that RESET resets stay so while it is set.
#[test]
fn bits_that_reset_holds_cannot_be_set() {
    for bit in [SACK, RBALL, TBSEL, LBME, LBMI, TPE, TSALL, TSNEXT, RREL] {
        let mut bus = Bus::new();
        assert!(bus.b.refused(reg::MCR, RESET | bit).contains("holds at 0"), "{bit:#x}");
    }
}

/// RM section 33.4.7: "it takes 11 CAN bit times for the node to participate in
/// communication".
#[test]
fn a_controller_takes_part_after_11_bits() {
    for (bits, acknowledged) in [(9, false), (12, true)] {
        let mut bus = Bus::new();
        bus.set(reg::MCR, 0);
        bus.bits(bits);
        bus.queue(standard(1, &[]));
        // To the end of the frame, or of the error's flag.
        bus.bits(48);
        assert_eq!(bus.get(reg::IFR) & RIF != 0, acknowledged, "{bits} bits");
    }
}

/// RM section 33.4: not modelled.
#[test]
fn what_is_not_modelled_is_a_fault() {
    for (offset, value, what) in [
        (reg::SCMS, 2, "FSTIM"),
        (reg::REFMSG, 1 << 29, "reserved"),
        (reg::TTCR, 1 << 11, "reserved"),
        (reg::IER, 1, "reserved"),
        (reg::MCR, 2, "reserved"),
        (0x40, 0, "0x40"),
    ] {
        let mut bus = Bus::untouched();
        let fault = bus.b.refused(offset, value);
        assert!(fault.contains(what), "{offset:#x}: {fault}");
    }
}

/// RM section 33.4.12: ACFA "can be reset by writing 1 to it". The memory has
/// no error that would set it.
#[test]
fn the_memory_has_no_errors() {
    let mut bus = Bus::untouched();
    bus.set(reg::SCMS, 1 << 24);
    assert_eq!(bus.get(reg::SCMS), 0);
}

/// RM section 33.3.3: the clock "needs to be set" before.
#[test]
fn an_access_without_the_clock_that_cansel_selects_is_a_fault() {
    let mut bus = Bus::untouched();
    bus.b.or(RCC_CCIPR, CANSEL);
    assert!(bus.b.unreadable(reg::MCR).contains("CANSEL"));
}

/// RM section 8.5.17: CANSEL "1: HSE". With PRESC at 2, the HSE of 24 MHz gives
/// the 16 quanta of 125 ns.
#[test]
fn the_controller_runs_on_the_hse() {
    let mut bus = Bus::new();
    let ends = HSE_PADS.map(|pad| bus.b.mcu.pad(pad).unwrap());
    let ground = bus.b.mcu.rails.gnd;
    crystal_add(&mut bus.b.mcu.sim, ends, ground, 24_000_000, Some(Time::from_us(100)));
    bus.b.or(RCC_CCIPR, CANSEL);
    bus.b.or(RCC_CR, HSEON);
    assert!(bus.b.unreadable(reg::MCR).contains("CANSEL"), "the HSE starts up");
    bus.wait(Time::from_ms(5));
    bus.set(reg::RLSSP, RLSSP_RESET | 2);
    bus.start(0);
    bus.sends(standard(0x123, &[1, 2]));
    assert_eq!(bus.unload(), standard(0x123, &[1, 2]));
    let cr = bus.b.mcu.read(RCC_CR, Size::Word).unwrap();
    bus.b.mcu.write(RCC_CR, Size::Word, cr & !HSEON).unwrap();
    assert!(bus.try_wait(BIT).unwrap_err().contains("clock"));
}

/// The model's rule: the clock stays as it is while the controller takes part.
#[test]
fn rcc_keeps_the_clock_of_a_controller_that_takes_part() {
    let mut bus = Bus::started(0);
    let ccipr = bus.b.mcu.write(RCC_CCIPR, Size::Word, CANSEL).unwrap_err().to_string();
    assert!(ccipr.contains("CANSEL"), "{ccipr}");
    let gate = bus.b.mcu.write(RCC_APBENR1, Size::Word, 0).unwrap_err().to_string();
    assert!(gate.contains("CAN controller"), "{gate}");
    bus.or(RESET);
    bus.b.mcu.write(RCC_CCIPR, Size::Word, CANSEL).unwrap();
    bus.b.mcu.write(RCC_APBENR1, Size::Word, 0).unwrap();
    assert!(bus.b.unreadable(reg::MCR).contains("RCC_APBENR1"));
}

/// RM section 8.5.11: CANRST.
#[test]
fn canrst_resets_the_controller() {
    let mut bus = Bus::started(LOM);
    bus.b.or(RCC_APBRSTR1, CANEN);
    bus.b.mcu.write(RCC_APBRSTR1, Size::Word, 0).unwrap();
    bus.wait(Time::from_us(1));
    assert_eq!(bus.get(reg::MCR), MCR_RESET);
    assert_eq!(bus.get(reg::ACBTR), ACBTR_RESET);
}

/// AN1033E V1.7 section 4: "The system clock must not be lower than 0.75 times
/// the clock of the CAN module." HCLK is 48 MHz over 1, and then 2.
#[test]
fn an_hclk_that_is_too_slow_is_an_erratum() {
    for (hpre, count) in [(0, 0), (0b1000, 1)] {
        let mut bus = Bus::new();
        bus.b.mcu.sim.allow(FindingKind::Erratum);
        bus.b.or(RCC_CFGR, hpre << 8);
        bus.set(reg::MCR, 0);
        let errata = bus.b.mcu.sim.findings().iter().filter(|f| f.kind == FindingKind::Erratum);
        assert_eq!(errata.count(), count, "HPRE {hpre:#b}");
    }
}

/// AN1033E V1.7 is about the PY32F072 alone, and the PY32F07X-E Reference
/// Manual V0.2 has no such limit. No hardware test has settled it.
#[test]
fn a_slow_hclk_is_no_erratum_of_the_py32f072_e() {
    let mut bus = Bus::on(crate::py32f072_e::device(), Some(500_000)).set_up();
    bus.b.or(RCC_CFGR, 0b1000 << 8);
    bus.set(reg::MCR, 0);
    assert!(bus.b.mcu.sim.findings().iter().all(|f| f.kind != FindingKind::Erratum));
}

/// RM section 8.5.17 has CANSEL, but the PY32F071 has no CAN controller.
#[test]
fn only_the_py32f072_has_cansel() {
    let config = Config::new(crate::py32f071::device());
    let mut mcu = Bench::with(config, RCC_CCIPR).mcu;
    assert!(mcu.write(RCC_CCIPR, Size::Word, CANSEL).is_err());
}

/// RM table 33-5 of TACTIVE: "Sending stops immediately".
#[test]
fn a_software_reset_lets_go_of_the_bus() {
    let mut bus = Bus::started(0);
    let tx = bus.b.mcu.pad("PB9").unwrap();
    bus.load_primary(&standard(0, &[]), 0);
    bus.or(TPE);
    bus.bits(4);
    assert_eq!(bus.b.mcu.sim.nets().level(tx), Level::Low);
    bus.or(RESET);
    bus.wait(Time::from_ns(100));
    assert_eq!(bus.b.mcu.sim.nets().level(tx), Level::High);
}
