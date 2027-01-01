//! The descriptions of the chips of the tinyAVR 0- and 1-series against
//! Microchip's ATDFs of them, the witnesses. Every difference is a mistake in
//! one of the two, or a choice of what to describe, and is listed here with the
//! section of the datasheet that decides which: DS40002204A unless it says
//! otherwise.

use microsim_desc::Chip;

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
};

/// Each chip with the last two bytes of its signature, which is the device ID
/// of section 6.10.2.1, and of table 6-4 in DS40002205A, DS40002312A and
/// DS40002318A.
const CHIPS: [(&str, [u8; 2]); 25] = [
    ("ATtiny202", [0x91, 0x23]),
    ("ATtiny204", [0x91, 0x22]),
    ("ATtiny402", [0x92, 0x27]),
    ("ATtiny404", [0x92, 0x26]),
    ("ATtiny406", [0x92, 0x25]),
    ("ATtiny804", [0x93, 0x25]),
    ("ATtiny806", [0x93, 0x24]),
    ("ATtiny807", [0x93, 0x23]),
    ("ATtiny1604", [0x94, 0x25]),
    ("ATtiny1606", [0x94, 0x24]),
    ("ATtiny1607", [0x94, 0x23]),
    ("ATtiny212", [0x91, 0x21]),
    ("ATtiny214", [0x91, 0x20]),
    ("ATtiny412", [0x92, 0x23]),
    ("ATtiny414", [0x92, 0x22]),
    ("ATtiny416", [0x92, 0x21]),
    ("ATtiny417", [0x92, 0x20]),
    ("ATtiny814", [0x93, 0x22]),
    ("ATtiny816", [0x93, 0x21]),
    ("ATtiny817", [0x93, 0x20]),
    ("ATtiny1614", [0x94, 0x22]),
    ("ATtiny1616", [0x94, 0x21]),
    ("ATtiny1617", [0x94, 0x20]),
    ("ATtiny3216", [0x95, 0x21]),
    ("ATtiny3217", [0x95, 0x22]),
];

fn chip() -> Chip {
    description("ATtiny1614")
}

/// Whether the ATDF names `difference` in a way of its own, for all pins alike:
/// each pin of a port as an input and an output of the event system, and as a
/// signal of its port, and those of the peripheral touch controller, which the
/// description leaves out. The bytes of the user row are registers there.
fn is_systematic(difference: &str) -> bool {
    ["the ATDF's EVSYS.EV", ".PIN", "the ATDF's PTC.", "ATDF has USERROW."]
        .iter()
        .any(|part| difference.contains(part))
}

/// What the ATtiny1614 differs in from its ATDF.
const DIFFERENCES: [&str; 73] = [
    // Section 30.5.17: CALIB resets to 0x01.
    "ADC0.CALIB: reset Reset { value: 1, defined: 255 }, ATDF 0x0",
    "ADC1.CALIB: reset Reset { value: 1, defined: 255 }, ATDF 0x0",
    // Sections 17.5.1, 17.5.2 and 19.5.1: loaded from fuses.
    "BOD.CTRLA: reset Reset { value: 0, defined: 0 }, ATDF 0x5",
    "BOD.CTRLB: reset Reset { value: 0, defined: 0 }, ATDF 0x0",
    // Section 10.5.2: the prescaler divides by 6 after a reset.
    "CLKCTRL.MCLKCTRLB: reset Reset { value: 17, defined: 255 }, ATDF 0x0",
    // Sections 10.5.6 and 10.5.7: the calibration of each chip.
    "CLKCTRL.OSC20MCALIBA: reset Reset { value: 0, defined: 0 }, ATDF 0x0",
    "CLKCTRL.OSC20MCALIBB: reset Reset { value: 0, defined: 0 }, ATDF 0x0",
    // Section 8.7.2: one register of 16 bits.
    "CPU.SP: the ATDF's SPL",
    "CPU.SP: 16 bits, ATDF 8",
    // Section 27.5.3: OK is set after a reset.
    "CRCSCAN.STATUS: reset Reset { value: 2, defined: 255 }, ATDF 0x0",
    // Section 12.5.1: it depends on what reset the chip.
    "RSTCTRL.RSTFR: reset Reset { value: 0, defined: 0 }, ATDF 0x0",
    // Section 24.5.5: DREIF is set after a reset.
    "USART0.STATUS: reset Reset { value: 32, defined: 255 }, ATDF 0x0",
    "WDT.CTRLA: reset Reset { value: 0, defined: 0 }, ATDF 0x0",
    "ATDF has CPU.SPH at 0x3E",
    // The description has the fuses and the lock byte as those.
    "ATDF has FUSE.WDTCFG at 0x1280",
    "ATDF has FUSE.BODCFG at 0x1281",
    "ATDF has FUSE.OSCCFG at 0x1282",
    "ATDF has FUSE.TCD0CFG at 0x1284",
    "ATDF has FUSE.SYSCFG0 at 0x1285",
    "ATDF has FUSE.SYSCFG1 at 0x1286",
    "ATDF has FUSE.APPEND at 0x1287",
    "ATDF has FUSE.BOOTEND at 0x1288",
    "ATDF has LOCKBIT.LOCKBIT at 0x128A",
    // Section 7.3: SYSCFG has REVID alone.
    "ATDF has SYSCFG.EXTBRK at 0xF02",
    // Section 20.6: the registers of split mode. In section 20.4 the same
    // addresses are the high bytes of others.
    "ATDF has TCA0.HCNT at 0xA21",
    "ATDF has TCA0.HPER at 0xA27",
    "ATDF has TCA0.HCMP0 at 0xA29",
    "ATDF has TCA0.HCMP1 at 0xA2B",
    "ATDF has TCA0.HCMP2 at 0xA2D",
    // Table 5-1: the chip has no port C.
    "ATDF has VPORTC.DIR at 0x8",
    "ATDF has VPORTC.OUT at 0x9",
    "ATDF has VPORTC.IN at 0xA",
    "ATDF has VPORTC.INTFLAGS at 0xB",
    // Table 7-2: the interrupts of split mode have the same vectors.
    "LUNF: TCA0's OVF",
    "LCMP0: TCA0's CMP0",
    "LCMP1: TCA0's CMP1",
    "LCMP2: TCA0's CMP2",
    // Section 6.10.3: the lock byte follows the fuses.
    "memory fuses: not in the ATDF",
    // Table 5-1 names these. The ATDF has them as RSTCTRL's and SYSCFG's.
    "PA0: RESET, not in the ATDF",
    "PA0: UPDI, not in the ATDF",
    // Table 5-1: EXTCLK, and the outputs without a number.
    "PA3: CLKCTRL.EXTCLK, not in the ATDF",
    "PA3: TCB1.WO, not in the ATDF",
    "PA4: CCL.LUT0_OUT, not in the ATDF",
    // Table 5-1: VREFA is on PA5, and which pins each comparator has.
    "PA5: ADC0.VREFA, not in the ATDF",
    "PA5: AC0.OUT, not in the ATDF",
    "PA5: TCB0.WO, not in the ATDF",
    "PA6: AC1.P1, not in the ATDF",
    "PA6: AC2.P0, not in the ATDF",
    "PA6: DAC0.OUT, not in the ATDF",
    "PA7: AC0.P0, not in the ATDF",
    "PA7: AC1.P0, not in the ATDF",
    "PA7: CCL.LUT1_OUT, not in the ATDF",
    "PB0: AC1.P2, not in the ATDF",
    "PB0: AC2.P1, not in the ATDF",
    "PB1: AC0.P2, not in the ATDF",
    "PB2: AC2.OUT, not in the ATDF",
    "PB3: AC1.OUT, not in the ATDF",
    "PA5: the ATDF's AC0.OUT0, not ours",
    "PB3: the ATDF's AC1.OUT0, not ours",
    "PB2: the ATDF's AC2.OUT0, not ours",
    "PA4: the ATDF's CCL.LUT0_OUT0, not ours",
    "PA7: the ATDF's CCL.LUT1_OUT0, not ours",
    "PA3: the ATDF's CLKCTRL.CLKI, not ours",
    // The datasheet has no BREAK.
    "PA1: the ATDF's CPU.BREAK, not ours",
    "PA6: the ATDF's DAC0.OUT0, not ours",
    "PA0: the ATDF's RSTCTRL.RESET, not ours",
    "PA0: the ATDF's SYSCFG.UPDI, not ours",
    "PA5: the ATDF's TCB0.WO0, not ours",
    "PA3: the ATDF's TCB1.WO0, not ours",
    // Section 38.1: the codes with an R are the same parts on tape and
    // reel.
    "ATDF has part ATtiny1614-SSFR",
    "ATDF has part ATtiny1614-SSNR",
    "part ATtiny1614-SSF: not in the ATDF",
    "part ATtiny1614-SSN: not in the ATDF",
];

#[test]
fn the_chip_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    let mut found = differences(&chip(), &atdf("ATtiny1614"));
    found.retain(|difference| !is_systematic(difference));
    assert_eq!(found, DIFFERENCES);
}

/// The other chips differ in what the ATtiny1614 does, but for what they have
/// more or less of.
#[test]
fn the_other_chips_differ_from_their_atdfs_like_the_attiny1614() {
    // Table 5-1: which pins each comparator has, CLKOUT, and the outputs
    // without a number.
    let with_port_c = [
        "PB4: CCL.LUT0_OUT, not in the ATDF",
        "PB4: AC1.P3, not in the ATDF",
        "PB5: CLKCTRL.CLKOUT, not in the ATDF",
        "PB5: AC0.P1, not in the ATDF",
        "PB5: AC2.P2, not in the ATDF",
        "PC0: TCB0.WO, not in the ATDF",
        "PC1: CCL.LUT1_OUT, not in the ATDF",
        "PB4: the ATDF's CCL.LUT0_OUT0, not ours",
        "PC1: the ATDF's CCL.LUT1_OUT0, not ours",
        "PB5: the ATDF's CLKCTRL.CLKO, not ours",
        "PC0: the ATDF's TCB0.WO0, not ours",
    ];
    // The datasheet has no BREAK.
    let with_24_pins = [
        "PB6: AC0.P3, not in the ATDF",
        "PB7: AC2.P3, not in the ATDF",
        "PC4: TCB1.WO, not in the ATDF",
        "PC4: the ATDF's CPU.BREAK, not ours",
        "PC4: the ATDF's TCB1.WO0, not ours",
    ];
    // DS40002287A table 5-2: LUT0-OUT is on PA6, and there is no port B.
    let with_8_pins = [
        "ATDF has VPORTB.DIR at 0x4",
        "ATDF has VPORTB.OUT at 0x5",
        "ATDF has VPORTB.IN at 0x6",
        "ATDF has VPORTB.INTFLAGS at 0x7",
        "PA6: CCL.LUT0_OUT, not in the ATDF",
        "PA6: the ATDF's CCL.LUT0_OUT0, not ours",
    ];
    // DS40002205A section 24.5.11: the chips with 32 KB of flash have CTRLD.
    let with_32_kb = "USART0.CTRLD: not in the ATDF";
    // DS40002288A table 5-1: what the chips with up to 8 KB do not have.
    let only_with_more = ["ADC1.", "AC1.", "AC2.", "TCB1.", "ADC0.VREFA", "AC0.P2", "AC0.P3"];
    // Section 38.1, and 37.1 of DS40002287A: the codes with an R are the same
    // parts on tape and reel. It does not have those with an ES.
    for (name, own, parts) in [
        ("ATtiny212", &with_8_pins[..], &["SSF", "SSN"][..]),
        ("ATtiny214", &[], &["SSF", "SSN"]),
        ("ATtiny412", &with_8_pins, &["SSF", "SSN"]),
        ("ATtiny414", &[], &["SSF", "SSN"]),
        ("ATtiny416", &[], &["MF", "MN", "SF", "SN"]),
        ("ATtiny417", &with_24_pins, &["MF", "MN"]),
        ("ATtiny814", &[], &["SSF", "SSN", "SSNES"]),
        ("ATtiny816", &[], &["MF", "MN", "MNES", "SF", "SN"]),
        ("ATtiny817", &with_24_pins, &["MF", "MN", "MNES"]),
        ("ATtiny1616", &[], &["MF", "MN", "SF", "SN"]),
        ("ATtiny1617", &with_24_pins, &["MF", "MN"]),
        ("ATtiny3216", &[], &["SF", "SN"]),
        ("ATtiny3217", &with_24_pins, &["MF", "MN"]),
    ] {
        let has_32_kb = name.starts_with("ATtiny32");
        let is_small = name.len() == "ATtiny817".len();
        let has_8_pins = is_small && name.ends_with('2');
        let has_port_c = !has_8_pins && !(is_small && name.ends_with('4'));
        let on_other_pins = ["PA4:", "PA5:", "PB"];
        // The ATDFs of those have the reset value of CRCSCAN.STATUS as it is.
        let is_shared = |other: &&str| {
            !(has_port_c && other.starts_with("ATDF has VPORTC."))
                && !other.contains("part ")
                && !(is_small && only_with_more.iter().any(|what| other.contains(what)))
                && !(has_8_pins && on_other_pins.iter().any(|pin| other.starts_with(pin)))
                && !(has_32_kb && other.starts_with("CRCSCAN.STATUS"))
        };
        let port_c = with_port_c.iter().filter(|_| has_port_c);
        let all = DIFFERENCES.iter().chain(port_c).chain(own).filter(|other| is_shared(other));
        let mut expected: Vec<_> = all.map(|&other| other.to_owned()).collect();
        expected.extend(has_32_kb.then(|| with_32_kb.to_owned()));
        for part in parts {
            let (code, sample) = part.split_at(part.find("ES").unwrap_or(part.len()));
            expected.push(format!("ATDF has part {name}-{code}R{sample}"));
            if sample.is_empty() {
                expected.push(format!("part {name}-{part}: not in the ATDF"));
            }
        }
        let mut found = differences(&description(name), &atdf(name));
        found.retain(|difference| !is_systematic(difference));
        found.sort();
        expected.sort();
        assert_eq!(found, expected, "{name}");
    }
}

/// DS40002318A table 5-2: LUT0-OUT is on PA6, and there is no port B.
const ZERO_WITH_8_PINS: [&str; 6] = [
    "ATDF has VPORTB.DIR at 0x4",
    "ATDF has VPORTB.OUT at 0x5",
    "ATDF has VPORTB.IN at 0x6",
    "ATDF has VPORTB.INTFLAGS at 0x7",
    "PA6: CCL.LUT0_OUT, not in the ATDF",
    "PA6: the ATDF's CCL.LUT0_OUT0, not ours",
];

/// Table 5-1: the chips with 14 pins have no port C.
const ZERO_WITHOUT_PORT_C: [&str; 11] = [
    "ATDF has PORTC.DIR at 0x440",
    "ATDF has PORTC.DIRSET at 0x441",
    "ATDF has PORTC.DIRCLR at 0x442",
    "ATDF has PORTC.DIRTGL at 0x443",
    "ATDF has PORTC.OUT at 0x444",
    "ATDF has PORTC.OUTSET at 0x445",
    "ATDF has PORTC.OUTCLR at 0x446",
    "ATDF has PORTC.OUTTGL at 0x447",
    "ATDF has PORTC.IN at 0x448",
    "ATDF has PORTC.INTFLAGS at 0x449",
    "PORT: no peripheral's",
];

/// Table 5-1: CLKOUT, and the outputs without a number.
const ZERO_WITH_PORT_C: [&str; 9] = [
    "PB4: CCL.LUT0_OUT, not in the ATDF",
    "PB5: CLKCTRL.CLKOUT, not in the ATDF",
    "PB5: AC0.P1, not in the ATDF",
    "PC0: TCB0.WO, not in the ATDF",
    "PC1: CCL.LUT1_OUT, not in the ATDF",
    "PB4: the ATDF's CCL.LUT0_OUT0, not ours",
    "PC1: the ATDF's CCL.LUT1_OUT0, not ours",
    "PB5: the ATDF's CLKCTRL.CLKO, not ours",
    "PC0: the ATDF's TCB0.WO0, not ours",
];

/// The chips of the 0-series differ in what the ATtiny1614 does, but for what
/// they do not have. Sections are those of DS40002312A, and of DS40002318A for
/// the chips with 2 and 4 KB of flash.
#[test]
fn the_chips_of_the_0_series_differ_from_their_atdfs_like_the_attiny1614() {
    // Figure 2-1 has no TCD, DAC or second of any peripheral. Table 5-1 has no
    // VREFA and only the positive inputs PA7 and PB5.
    let absent = ["ADC1.", "AC1.", "AC2.", "TCB1.", "DAC0.", "TCD0", "ADC0.VREFA", "AC0.P2"];
    let with_8_kb = [
        // Section 23.5.11.
        "USART0.CTRLD: not in the ATDF",
        // Section 14.5.5: the users are ASYNCUSER0 to ASYNCUSER10.
        "ATDF has EVSYS.ASYNCUSER11 at 0x19D",
        "ATDF has EVSYS.ASYNCUSER12 at 0x19E",
    ];
    // Section 10.4: there is no crystal oscillator.
    let with_port_b =
        ["PB3: the ATDF's CLKCTRL.TOSC1, not ours", "PB2: the ATDF's CLKCTRL.TOSC2, not ours"];
    // Sections 14.5.4 and 14.5.6: the channel is SYNCCH0 alone, and the users
    // are SYNCUSER0 and SYNCUSER1. The ATDFs of the ATtiny204 and ATtiny404
    // have that.
    let synchronous = ["EVSYS.SYNCUSER1: not in the ATDF", "ATDF has EVSYS.SYNCCH1 at 0x18B"];
    // The datasheet has no BREAK.
    let with_24_pins = ["PC4: the ATDF's CPU.BREAK, not ours"];
    // Section 35.1: the codes with an R are the same parts on tape and reel,
    // which it has as MFR.
    for (name, codes, in_atdf) in [
        ("ATtiny202", &["SSF", "SSN"][..], &["SSFR", "SSNR"][..]),
        ("ATtiny204", &["SSF", "SSN"], &["SSFR", "SSNR"]),
        ("ATtiny402", &["SSF", "SSN"], &["SSFR", "SSNR"]),
        ("ATtiny404", &["SSF", "SSN"], &["SSFR", "SSNR"]),
        ("ATtiny406", &["MF", "MN", "SF", "SN"], &["MFR", "MNR", "SFR", "SNR"]),
        ("ATtiny804", &["SSF", "SSN"], &["SSFR", "SSNR"]),
        ("ATtiny806", &["MF", "MN", "SF", "SN"], &["MFR", "MNR", "SFR", "SNR"]),
        ("ATtiny807", &["MF", "MN"], &["MRF", "MNR"]),
        ("ATtiny1604", &["SSF", "SSN"], &["SSFR", "SSNR"]),
        ("ATtiny1606", &["MF", "MN", "SF", "SN"], &["MFR", "MNR", "SFR", "SNR"]),
        ("ATtiny1607", &["MF", "MN"], &["MRF", "MNR"]),
    ] {
        let has_8_kb = !["ATtiny20", "ATtiny40"].iter().any(|start| name.starts_with(start));
        let has_8_pins = name.ends_with('2');
        let has_24_pins = name.ends_with('7');
        let has_port_c = !has_8_pins && !name.ends_with('4');
        let on_other_pins = ["PA4:", "PA5:", "PB"];
        // The larger chips' ATDFs have the reset value of CRCSCAN.STATUS as it
        // is, and the others a fuse of the TCD that the chips do not have.
        let is_shared = |other: &&&str| {
            !other.contains("part ")
                && !(has_8_kb && other.starts_with("CRCSCAN.STATUS"))
                && !(has_port_c && other.starts_with("ATDF has VPORTC."))
                && !(has_8_pins && on_other_pins.iter().any(|pin| other.starts_with(pin)))
                && (!absent.iter().any(|what| other.contains(what))
                    || !has_8_kb && other.contains("TCD0CFG"))
        };
        let mut expected: Vec<_> =
            DIFFERENCES.iter().filter(is_shared).map(|&other| other.to_owned()).collect();
        for (own, applies) in [
            (&with_8_kb[..], has_8_kb),
            (&with_port_b, !has_8_pins),
            (&synchronous, !has_8_kb && !name.ends_with('4')),
            (&ZERO_WITH_8_PINS, has_8_pins),
            (&ZERO_WITHOUT_PORT_C, has_8_kb && !has_port_c),
            (&ZERO_WITH_PORT_C, has_port_c),
            (&with_24_pins, has_24_pins),
        ] {
            expected.extend(own.iter().filter(|_| applies).map(|&other| other.to_owned()));
        }
        expected.extend(codes.iter().map(|code| format!("part {name}-{code}: not in the ATDF")));
        expected.extend(in_atdf.iter().map(|code| format!("ATDF has part {name}-{code}")));
        let mut found = differences(&description(name), &atdf(name));
        found.retain(|difference| !is_systematic(difference));
        found.sort();
        expected.sort();
        assert_eq!(found, expected, "{name}");
    }
}

/// Sections 6.10.4.3 to 6.10.4.6 of DS40002204A give the fuses' default values
/// with the reserved bits at 0. The ATDF has those at 1. Section 3.1.1 of
/// DS80000887C, section 6.10.4.5 of DS40002287A and DS40002288A, and section
/// 6.10.4.4 of DS40002312A and DS40002318A have the values of SYSCFG0 as
/// shipped like the ATDF.
#[test]
fn the_fuses_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    // Section 6.10.3: at offset 0x0A, after the fuses.
    let lock = ["lock LOCKBIT: at 10, ATDF at 0"];
    for (name, _) in CHIPS {
        let syscfg0 = match name {
            "ATtiny1614" | "ATtiny1616" | "ATtiny1617" => {
                Some("fuse SYSCFG0: shipped 0xC4, ATDF Some(246)")
            }
            // DS40002205A section 6.10.4.5.
            "ATtiny3216" | "ATtiny3217" => Some("fuse SYSCFG0: TOUTDIS, not in the ATDF"),
            _ => None,
        };
        let others = [
            "fuse SYSCFG1: shipped 0x7, ATDF Some(255)",
            // Sections 6.10.4.7 and 6.10.4.8 name the bits like the bytes.
            "fuse APPEND: APPEND, not in the ATDF",
            "fuse BOOTEND: BOOTEND, not in the ATDF",
        ];
        let first = ["fuse OSCCFG: shipped 0x2, ATDF Some(126)"];
        // DS40002318A section 6.10.3: 0x04 is reserved.
        let tcd = ["ATtiny202", "ATtiny204", "ATtiny402", "ATtiny404", "ATtiny406"]
            .contains(&name)
            .then_some("ATDF has fuse TCD0CFG");
        let expected: Vec<_> = first.into_iter().chain(syscfg0).chain(others).chain(tcd).collect();
        assert_eq!(fuse_differences(&description(name), &atdf(name)), expected, "{name}");
        assert_eq!(lock_differences(&description(name), &atdf(name)), lock, "{name}");
    }
}

#[test]
fn the_signature_is_the_device_id() {
    for (name, [family, last]) in CHIPS {
        let signature = avr_core(&description(name)).signature.clone();
        assert_eq!(signature, [0x1E, family, last], "{name}");
        assert_eq!(signature, atdf_signature(&atdf(name)), "{name}");
    }
}

/// Table 7-2: the vectors, two words each on a chip with 16 KB of flash.
#[test]
fn the_interrupts_are_the_vectors_of_table_7_2() {
    let chip = chip();
    assert_eq!(avr_core(&chip).vector_words, 2);
    let interrupts = |name: &str| -> Vec<_> {
        let interrupts = &chip.peripheral(name).unwrap().interrupts;
        interrupts.iter().map(|interrupt| (interrupt.number, &interrupt.name[..])).collect()
    };
    assert_eq!(interrupts("CRCSCAN"), [(1, "NMI")]);
    assert_eq!(interrupts("BOD"), [(2, "VLM")]);
    assert_eq!(interrupts("PORTA"), [(3, "PORT")]);
    assert_eq!(interrupts("PORTB"), [(4, "PORT")]);
    assert_eq!(interrupts("RTC"), [(6, "CNT"), (7, "PIT")]);
    for name in ["ATtiny1616", "ATtiny1617", "ATtiny3216", "ATtiny3217"] {
        let chip = description(name);
        let interrupts = &chip.peripheral("PORTC").unwrap().interrupts;
        assert_eq!((interrupts[0].number, &interrupts[0].name[..]), (5, "PORT"));
    }
}

/// DS40002312A table 7-2: the numbers, which leave out those of the peripherals
/// that only the ATtiny1617 has.
///
/// For the chips with 8 KB of flash, the table gives AC0 the program address
/// 0x10 and those after it the next ones, which are not the numbers. The ATDFs,
/// Microchip's headers and its simulator have the numbers.
#[test]
fn the_chips_of_the_0_series_have_the_vectors_of_the_attiny1617() {
    for (name, words) in [
        ("ATtiny804", 1),
        ("ATtiny806", 1),
        ("ATtiny807", 1),
        ("ATtiny1604", 2),
        ("ATtiny1606", 2),
        ("ATtiny1607", 2),
    ] {
        let chip = description(name);
        assert_eq!(avr_core(&chip).vector_words, words, "{name}");
        let largest = description("ATtiny1617");
        for peripheral in &chip.peripherals {
            let interrupts = &largest.peripheral(&peripheral.name).unwrap().interrupts;
            assert_eq!(&peripheral.interrupts, interrupts, "{name} {}", peripheral.name);
        }
        let number = |name: &str| chip.peripheral(name).unwrap().interrupts[0].number;
        assert_eq!(
            ["TCB0", "AC0", "ADC0", "TWI0", "SPI0", "USART0", "NVMCTRL"].map(number),
            [13, 17, 20, 24, 26, 27, 30],
            "{name}"
        );
    }
}

/// DS40002318A table 7-2: the program addresses, which are those of the
/// ATtiny817's vectors, one word each.
///
/// The table's vector numbers from AC0 on are others, those of the ATtiny807.
/// The ATDFs, Microchip's headers and its simulator go by the addresses.
#[test]
fn the_smallest_chips_of_the_0_series_have_the_vectors_of_the_attiny817() {
    for name in ["ATtiny202", "ATtiny204", "ATtiny402", "ATtiny404", "ATtiny406"] {
        let chip = description(name);
        assert_eq!(avr_core(&chip).vector_words, 1, "{name}");
        let other = description("ATtiny817");
        for peripheral in &chip.peripherals {
            let interrupts = &other.peripheral(&peripheral.name).unwrap().interrupts;
            assert_eq!(&peripheral.interrupts, interrupts, "{name} {}", peripheral.name);
        }
        let number = |name: &str| chip.peripheral(name).unwrap().interrupts[0].number;
        assert_eq!(
            ["TCB0", "AC0", "ADC0", "TWI0", "SPI0", "USART0", "NVMCTRL"].map(number),
            [13, 16, 17, 19, 21, 22, 25],
            "{name}"
        );
    }
}

/// Table 11-1: what wakes the chip from power-down mode.
#[test]
fn few_interrupts_wake_the_chip_from_power_down_mode() {
    let chip = chip();
    let interrupts = chip.peripherals.iter().flat_map(|p| p.interrupts.iter().map(move |i| (p, i)));
    let waking = interrupts.filter(|(_, i)| i.wakeup.iter().any(|mode| mode == "power_down"));
    let mut waking: Vec<_> =
        waking.map(|(p, i)| (i.number, format!("{}.{}", p.name, i.name))).collect();
    waking.sort();
    let waking: Vec<_> = waking.iter().map(|(number, name)| (*number, &name[..])).collect();
    let expected =
        [(2, "BOD.VLM"), (3, "PORTA.PORT"), (4, "PORTB.PORT"), (7, "RTC.PIT"), (24, "TWI0.TWIS")];
    assert_eq!(waking, expected);
}

/// Each whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    for (name, _) in CHIPS {
        assert_eq!(description(name).unchecked(), [""; 0]);
    }
}
