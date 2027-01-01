//! The descriptions of the chips of the tinyAVR 2-series against Microchip's
//! ATDFs of them, the witnesses. Every difference is a mistake in one of the
//! two, or a choice of what to describe, and is listed here with the section of
//! the datasheet that decides which: DS40002234B, DS40002311B and DS40002345B,
//! which have the same sections.

use microsim_desc::Chip;

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
};

/// Each chip with the last two bytes of its signature, which is the device ID
/// of table 7-6.
const CHIPS: [(&str, [u8; 2]); 12] = [
    ("ATtiny424", [0x92, 0x2C]),
    ("ATtiny426", [0x92, 0x2B]),
    ("ATtiny427", [0x92, 0x2A]),
    ("ATtiny824", [0x93, 0x29]),
    ("ATtiny826", [0x93, 0x28]),
    ("ATtiny827", [0x93, 0x27]),
    ("ATtiny1624", [0x94, 0x2A]),
    ("ATtiny1626", [0x94, 0x29]),
    ("ATtiny1627", [0x94, 0x28]),
    ("ATtiny3224", [0x95, 0x28]),
    ("ATtiny3226", [0x95, 0x27]),
    ("ATtiny3227", [0x95, 0x26]),
];

fn chip() -> Chip {
    description("ATtiny1627")
}

/// Whether the ATDF names `difference` in a way of its own, for all pins alike:
/// each pin of a port as an input of the event system and as a signal of its
/// port, and the outputs of the event system by number. The bytes of the user
/// row are registers there.
fn is_systematic(difference: &str) -> bool {
    [": EVSYS.EVOUT", "the ATDF's EVSYS.EV", ": the ATDF's PORT", "ATDF has USERROW."]
        .iter()
        .any(|part| difference.contains(part))
}

/// What every chip differs in from its ATDF.
const DIFFERENCES: [&str; 47] = [
    // Section 30.5.12: ADCPGASAMPDUR resets to 2.
    "ADC0.PGACTRL: reset Reset { value: 4, defined: 255 }, ATDF 0x0",
    // Section 30.4: RESULT0 to RESULT3, which the ATDF has as one register.
    "ADC0.RESULT0: the ATDF's RESULT",
    "ADC0.RESULT0: 8 bits, ATDF 32",
    "ADC0.RESULT1: not in the ATDF",
    "ADC0.RESULT2: not in the ATDF",
    "ADC0.RESULT3: not in the ATDF",
    // Sections 18.5.1, 18.5.2 and 20.5.1: loaded from fuses.
    "BOD.CTRLA: reset Reset { value: 0, defined: 0 }, ATDF 0x5",
    "BOD.CTRLB: reset Reset { value: 0, defined: 0 }, ATDF 0x0",
    "WDT.CTRLA: reset Reset { value: 0, defined: 0 }, ATDF 0x0",
    // Sections 11.5.6 and 11.5.7: the calibration of each chip.
    "CLKCTRL.OSC20MCALIBA: reset Reset { value: 0, defined: 0 }, ATDF 0x0",
    "CLKCTRL.OSC20MCALIBB: reset Reset { value: 0, defined: 0 }, ATDF 0x0",
    // Section 13.5.1: it depends on what reset the chip.
    "RSTCTRL.RSTFR: reset Reset { value: 0, defined: 0 }, ATDF 0x0",
    // The description has the fuses and the lock byte as those.
    "ATDF has FUSE.WDTCFG at 0x1280",
    "ATDF has FUSE.BODCFG at 0x1281",
    "ATDF has FUSE.OSCCFG at 0x1282",
    "ATDF has FUSE.SYSCFG0 at 0x1285",
    "ATDF has FUSE.SYSCFG1 at 0x1286",
    "ATDF has FUSE.APPEND at 0x1287",
    "ATDF has FUSE.BOOTEND at 0x1288",
    "ATDF has LOCKBIT.LOCKBIT at 0x128A",
    // Section 21.6: the registers of split mode. In section 21.4 the same
    // addresses are the high bytes of others.
    "ATDF has TCA0.HCNT at 0xA21",
    "ATDF has TCA0.HPER at 0xA27",
    "ATDF has TCA0.HCMP0 at 0xA29",
    "ATDF has TCA0.HCMP1 at 0xA2B",
    "ATDF has TCA0.HCMP2 at 0xA2D",
    // Table 8-3: the interrupts of split mode have the same vectors.
    "LUNF: TCA0's OVF",
    "LCMP0: TCA0's CMP0",
    "LCMP1: TCA0's CMP1",
    "LCMP2: TCA0's CMP2",
    // Section 7.7: the lock byte follows the fuses.
    "memory fuses: not in the ATDF",
    // Table 3-1 names these. The ATDF has them as RSTCTRL's and SYSCFG's.
    "PA0: RESET, not in the ATDF",
    "PA0: UPDI, not in the ATDF",
    "PA0: the ATDF's RSTCTRL.RESET, not ours",
    "PA0: the ATDF's SYSCFG.UPDI, not ours",
    // Table 3-1: EXTCLK, VREFA, and which pins the comparator has.
    "PA3: CLKCTRL.EXTCLK, not in the ATDF",
    "PA3: the ATDF's CLKCTRL.CLKI, not ours",
    "PA5: ADC0.VREFA, not in the ATDF",
    "PA5: AC0.OUT, not in the ATDF",
    "PA5: the ATDF's AC0.OUT0, not ours",
    "PA7: AC0.P0, not in the ATDF",
    "PB1: AC0.P2, not in the ATDF",
    // The datasheet has no BREAK.
    "PA1: the ATDF's CPU.BREAK, not ours",
    // Table 3-1, of the chips with a port C.
    "PB4: RESET, not in the ATDF",
    "PB4: the ATDF's RSTCTRL.RESET_ALT, not ours",
    "PB5: CLKCTRL.CLKOUT, not in the ATDF",
    "PB5: AC0.P1, not in the ATDF",
    "PB5: the ATDF's CLKCTRL.CLKO, not ours",
];

/// Table 3-1: the chip with 14 pins has no port C, whose output of events
/// section 15.5.3 has nevertheless.
const WITHOUT_PORT_C: [&str; 17] = [
    "EVSYS.USEREVSYSEVOUTC: not in the ATDF",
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
    "ATDF has PORTC.PORTCTRL at 0x44A",
    "ATDF has VPORTC.DIR at 0x8",
    "ATDF has VPORTC.OUT at 0x9",
    "ATDF has VPORTC.IN at 0xA",
    "ATDF has VPORTC.INTFLAGS at 0xB",
    "PORT: no peripheral's",
];

/// The last digit of a chip's name, the packages of its ATDF's parts by their
/// pins, what the ATDF alone has and what ours alone has.
type Parts = (char, [&'static str; 2], &'static [&'static str], &'static [&'static str]);

/// Table 35-1 has the codes of the parts and their packages. The ATDF has parts
/// that are named by the packages, and some packages by their pins alone.
const PARTS: [Parts; 3] = [
    (
        '4',
        ["SOIC/TSSOP", ""],
        &["ATDF has package DIP14"],
        &["SSF", "SSU", "XF", "XU", "SOIC14", "TSSOP14"],
    ),
    (
        '6',
        ["SOIC/SSOP", "VQFN"],
        &["ATDF has package DIP20", "ATDF has package QFP20"],
        &["MF", "MU", "SF", "SU", "XF", "XU", "SOIC20", "SSOP20", "VQFN20"],
    ),
    ('7', ["VQFN", ""], &["ATDF has package QFP24"], &["MF", "MU", "VQFN24"]),
];

#[test]
fn the_chips_differ_from_their_atdfs_only_where_the_datasheet_says_so() {
    // Table 3-1. The datasheet has no BREAK.
    let with_24_pins = ["PB6: AC0.P3, not in the ATDF", "PC4: the ATDF's CPU.BREAK_ALT, not ours"];
    for (name, _) in CHIPS {
        let of = |&(digit, ..): &Parts| name.ends_with(digit);
        let (digit, parts, in_atdf, ours) = PARTS.into_iter().find(of).unwrap();
        let (has_port_c, has_24_pins) = (digit != '4', digit == '7');
        let is_shared =
            |other: &&&str| has_port_c || !["PB4", "PB5"].iter().any(|pin| other.starts_with(pin));
        let mut expected: Vec<_> = DIFFERENCES.iter().filter(is_shared).copied().collect();
        expected.extend(WITHOUT_PORT_C.iter().filter(|_| !has_port_c));
        expected.extend(with_24_pins.iter().filter(|_| has_24_pins));
        expected.extend(in_atdf);
        let mut expected: Vec<_> = expected.into_iter().map(str::to_owned).collect();
        expected.extend((0..8).filter(|_| !has_port_c).map(|pin| {
            format!("ATDF has PORTC.PIN{pin}CTRL at {:#X}", 0x450 + pin).replace("0X", "0x")
        }));
        expected.extend(
            parts
                .into_iter()
                .filter(|part| !part.is_empty())
                .map(|part| format!("ATDF has part {name}-{part}"))
                .map(|part| match name {
                    // A slip of their ATDFs.
                    "ATtiny426" | "ATtiny427" | "ATtiny826" => part.replace("VQFN", "VFQN"),
                    _ => part,
                }),
        );
        expected.extend(ours.iter().map(|ours| {
            let is_package = ours.ends_with(|last: char| last.is_ascii_digit());
            match is_package {
                true => format!("package {ours}: not in the ATDF"),
                false => format!("part {name}-{ours}: not in the ATDF"),
            }
        }));
        let mut found = differences(&description(name), &atdf(name));
        found.retain(|difference| !is_systematic(difference));
        found.sort();
        expected.sort();
        assert_eq!(found, expected, "{name}");
    }
}

/// Sections 7.7 and 7.8.
#[test]
fn the_fuses_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    for (name, _) in CHIPS {
        // Sections 7.8.2.6 and 7.8.2.7 name the bits like the bytes.
        let expected =
            ["fuse APPEND: APPEND, not in the ATDF", "fuse BOOTEND: BOOTEND, not in the ATDF"];
        assert_eq!(fuse_differences(&description(name), &atdf(name)), expected, "{name}");
        // Table 7-1: at offset 0x0A, after the fuses. Section 7.7.1.1 names the
        // bits.
        let expected = [
            "lock LOCKBIT: at 10, ATDF at 0",
            "lock LOCKBIT: LOCKBIT, not in the ATDF",
            "lock LOCKBIT: the ATDF's LB, not ours",
        ];
        assert_eq!(lock_differences(&description(name), &atdf(name)), expected, "{name}");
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

/// Table 8-3: the vectors, two words each, or one on the chips with up to 8 KB
/// of flash.
#[test]
fn the_interrupts_are_the_vectors_of_table_8_3() {
    const VECTORS: [(u32, &str); 29] = [
        (1, "CRCSCAN.NMI"),
        (2, "BOD.VLM"),
        (3, "RTC.CNT"),
        (4, "RTC.PIT"),
        (5, "CCL.CCL"),
        (6, "PORTA.PORT"),
        (7, "PORTB.PORT"),
        (8, "TCA0.OVF"),
        (9, "TCA0.HUNF"),
        (10, "TCA0.CMP0"),
        (11, "TCA0.CMP1"),
        (12, "TCA0.CMP2"),
        (13, "TCB0.INT"),
        (14, "TWI0.TWIS"),
        (15, "TWI0.TWIM"),
        (16, "SPI0.INT"),
        (17, "USART0.RXC"),
        (18, "USART0.DRE"),
        (19, "USART0.TXC"),
        (20, "AC0.AC"),
        (21, "ADC0.ERROR"),
        (22, "ADC0.RESRDY"),
        (23, "ADC0.SAMPRDY"),
        (24, "PORTC.PORT"),
        (25, "TCB1.INT"),
        (26, "USART1.RXC"),
        (27, "USART1.DRE"),
        (28, "USART1.TXC"),
        (29, "NVMCTRL.EE"),
    ];
    for (name, _) in CHIPS {
        let chip = description(name);
        let is_small = name.starts_with("ATtiny4") || name.starts_with("ATtiny8");
        assert_eq!(avr_core(&chip).vector_words, if is_small { 1 } else { 2 }, "{name}");
        let has_port_c = !name.ends_with('4');
        let expected: Vec<_> = VECTORS
            .iter()
            .filter(|(number, _)| has_port_c || *number != 24)
            .map(|&(number, name)| (number, name.to_owned()))
            .collect();
        assert_eq!(interrupts(&chip, |_| true), expected, "{name}");
    }
}

/// The interrupts of `chip` that wake it in the modes that `filter` takes.
fn interrupts(chip: &Chip, filter: impl Fn(&[String]) -> bool) -> Vec<(u32, String)> {
    let all = chip.peripherals.iter().flat_map(|p| p.interrupts.iter().map(move |i| (p, i)));
    let mut found: Vec<_> = all
        .filter(|(_, interrupt)| filter(&interrupt.wakeup))
        .map(|(p, interrupt)| (interrupt.number, format!("{}.{}", p.name, interrupt.name)))
        .collect();
    found.sort();
    found
}

/// Table 12-3: what wakes the chip from power-down mode, the CCL with notes.
#[test]
fn few_interrupts_wake_the_chip_from_power_down_mode() {
    let waking = interrupts(&chip(), |modes| modes.iter().any(|mode| mode == "power_down"));
    let waking: Vec<_> = waking.iter().map(|(number, name)| (*number, &name[..])).collect();
    let expected = [
        (2, "BOD.VLM"),
        (4, "RTC.PIT"),
        (5, "CCL.CCL"),
        (6, "PORTA.PORT"),
        (7, "PORTB.PORT"),
        (14, "TWI0.TWIS"),
        (24, "PORTC.PORT"),
    ];
    assert_eq!(waking, expected);
}

/// Each whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    for (name, _) in CHIPS {
        assert_eq!(description(name).unchecked(), [""; 0]);
    }
}
