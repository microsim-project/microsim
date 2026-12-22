//! The MSP430FR2433's description against the tables of SLASE59F and
//! SLAU445I that it cites.

use microsim_desc::{Chip, Core, Msp430Core};

use super::msp430fr2433;

fn chip() -> Chip {
    msp430fr2433().unwrap()
}

/// The address of a register, by its name.
fn address(chip: &Chip, name: &str) -> u32 {
    let registers = chip.peripherals.iter().flat_map(|p| &p.registers);
    let mut found = registers.filter(|r| r.name == name);
    let register = found.next().unwrap_or_else(|| panic!("no register {name}"));
    assert!(found.next().is_none(), "two registers {name}");
    register.address
}

/// The number of a peripheral's interrupt.
fn interrupt(chip: &Chip, peripheral: &str, name: &str) -> u32 {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.interrupts.iter().find(|i| i.name == name).unwrap().number
}

/// The description loads, and every entry in it is checked.
#[test]
fn the_msp430fr2433_loads_and_is_checked() {
    let chip = chip();
    assert_eq!(chip.name, "MSP430FR2433");
    assert_eq!(chip.core, Core::Msp430x(Msp430Core { checked: true }));
    assert_eq!(chip.unchecked(), Vec::<String>::new());
}

/// 15 KB of FRAM from 0C400h, 512 bytes of information FRAM from 1800h and
/// 4 KB of RAM from 2000h. SLASE59F table 6-23.
#[test]
fn the_memories_are_those_of_table_6_23() {
    let chip = chip();
    let memory = |name: &str| {
        let memory = chip.memories.iter().find(|m| m.name == name).unwrap();
        (memory.start, memory.size)
    };
    assert_eq!(memory("fram"), (0xC400, Some(0x3C00)));
    assert_eq!(memory("info"), (0x1800, Some(0x200)));
    assert_eq!(memory("ram"), (0x2000, Some(0x1000)));
    assert_eq!(chip.memories.len(), 3);
}

/// Each peripheral's base in SLASE59F table 6-24, and the offsets of its
/// registers in tables 6-25 to 6-44, but for the timers', the MPY32's and the
/// eUSCIs', which tests of their own check.
const TABLES: &[(u32, &[(&str, u32)])] = &[
    (0x0100, &[("SFRIE1", 0x00), ("SFRIFG1", 0x02), ("SFRRPCR", 0x04)]),
    (
        0x0120,
        &[
            ("PMMCTL0", 0x00),
            ("PMMCTL1", 0x02),
            ("PMMCTL2", 0x04),
            ("PMMIFG", 0x0A),
            ("PM5CTL0", 0x10),
        ],
    ),
    (
        0x0140,
        &[
            ("SYSCTL", 0x00),
            ("SYSBSLC", 0x02),
            ("SYSJMBC", 0x06),
            ("SYSJMBI0", 0x08),
            ("SYSJMBI1", 0x0A),
            ("SYSJMBO0", 0x0C),
            ("SYSJMBO1", 0x0E),
            ("SYSUNIV", 0x1A),
            ("SYSSNIV", 0x1C),
            ("SYSRSTIV", 0x1E),
            ("SYSCFG0", 0x20),
            ("SYSCFG1", 0x22),
            ("SYSCFG2", 0x24),
        ],
    ),
    (
        0x0180,
        &[
            ("CSCTL0", 0x00),
            ("CSCTL1", 0x02),
            ("CSCTL2", 0x04),
            ("CSCTL3", 0x06),
            ("CSCTL4", 0x08),
            ("CSCTL5", 0x0A),
            ("CSCTL6", 0x0C),
            ("CSCTL7", 0x0E),
            ("CSCTL8", 0x10),
        ],
    ),
    (0x01A0, &[("FRCTL0", 0x00), ("GCCTL0", 0x04), ("GCCTL1", 0x06)]),
    (0x01C0, &[("CRCDI", 0x00), ("CRCDIRB", 0x02), ("CRCINIRES", 0x04), ("CRCRESR", 0x06)]),
    (0x01CC, &[("WDTCTL", 0x00)]),
    (
        0x0200,
        &[
            ("P1IN", 0x00),
            ("P1OUT", 0x02),
            ("P1DIR", 0x04),
            ("P1REN", 0x06),
            ("P1SEL0", 0x0A),
            ("P1SEL1", 0x0C),
            ("P1IV", 0x0E),
            ("P1SELC", 0x16),
            ("P1IES", 0x18),
            ("P1IE", 0x1A),
            ("P1IFG", 0x1C),
            ("P2IN", 0x01),
            ("P2OUT", 0x03),
            ("P2DIR", 0x05),
            ("P2REN", 0x07),
            ("P2SEL0", 0x0B),
            ("P2SEL1", 0x0D),
            ("P2IV", 0x1E),
            ("P2SELC", 0x17),
            ("P2IES", 0x19),
            ("P2IE", 0x1B),
            ("P2IFG", 0x1D),
        ],
    ),
    (
        0x0220,
        &[
            ("P3IN", 0x00),
            ("P3OUT", 0x02),
            ("P3DIR", 0x04),
            ("P3REN", 0x06),
            ("P3SEL0", 0x0A),
            ("P3SEL1", 0x0C),
            ("P3SELC", 0x16),
        ],
    ),
    (0x0300, &[("RTCCTL", 0x00), ("RTCIV", 0x04), ("RTCMOD", 0x08), ("RTCCNT", 0x0C)]),
    (0x0660, &[("BAKMEM0", 0x00), ("BAKMEM1", 0x02), ("BAKMEM14", 0x1C), ("BAKMEM15", 0x1E)]),
    (
        0x0700,
        &[
            ("ADCCTL0", 0x00),
            ("ADCCTL1", 0x02),
            ("ADCCTL2", 0x04),
            ("ADCLO", 0x06),
            ("ADCHI", 0x08),
            ("ADCMCTL0", 0x0A),
            ("ADCMEM0", 0x12),
            ("ADCIE", 0x1A),
            ("ADCIFG", 0x1C),
            ("ADCIV", 0x1E),
        ],
    ),
];

/// The registers where SLASE59F tables 6-25 to 6-44 put them, as each
/// peripheral's base in table 6-24 and the register's offset.
///
/// Where the tables name a word register by its bytes, as UCA0BR0 and
/// UCA0BR1, the word is checked at the address of its low byte, by the name
/// SLAU445I gives it. CRC16DI is SLAU445I's CRCDI. P3SEL1 is at 0Ch, as
/// SLAU445I table 8-4 has it: table 6-33 gives 0.
#[test]
fn the_registers_are_where_tables_6_24_to_6_44_put_them() {
    let chip = chip();
    for &(base, registers) in TABLES {
        for &(name, offset) in registers {
            assert_eq!(address(&chip, name), base + offset, "{name}");
        }
    }
}

/// The MPY32's registers, one word each from 04C0h to 04ECh, in the order of
/// SLASE59F table 6-39.
#[test]
fn the_mpy32_s_registers_are_those_of_table_6_39() {
    let chip = chip();
    let names = [
        "MPY",
        "MPYS",
        "MAC",
        "MACS",
        "OP2",
        "RESLO",
        "RESHI",
        "SUMEXT",
        "MPY32L",
        "MPY32H",
        "MPYS32L",
        "MPYS32H",
        "MAC32L",
        "MAC32H",
        "MACS32L",
        "MACS32H",
        "OP2L",
        "OP2H",
        "RES0",
        "RES1",
        "RES2",
        "RES3",
        "MPY32CTL0",
    ];
    for (n, name) in (0..).zip(names) {
        assert_eq!(address(&chip, name), 0x04C0 + 2 * n, "{name}");
    }
    assert_eq!(chip.peripheral("MPY32").unwrap().registers.len(), names.len());
}

/// The timers' registers: three capture/compare registers in Timer0_A3 and
/// Timer1_A3, two in Timer2_A2 and Timer3_A2. SLASE59F tables 6-35 to 6-38.
#[test]
fn the_timers_registers_are_those_of_tables_6_35_to_6_38() {
    let chip = chip();
    for (n, base, ccrs) in [(0, 0x0380, 3), (1, 0x03C0, 3), (2, 0x0400, 2), (3, 0x0440, 2)] {
        assert_eq!(address(&chip, &format!("TA{n}CTL")), base);
        for k in 0..ccrs {
            assert_eq!(address(&chip, &format!("TA{n}CCTL{k}")), base + 0x02 + 2 * k);
            assert_eq!(address(&chip, &format!("TA{n}CCR{k}")), base + 0x12 + 2 * k);
        }
        assert_eq!(address(&chip, &format!("TA{n}R")), base + 0x10);
        assert_eq!(address(&chip, &format!("TA{n}EX0")), base + 0x20);
        assert_eq!(address(&chip, &format!("TA{n}IV")), base + 0x2E);
        let registers = chip.peripheral(&format!("TA{n}")).unwrap().registers.len();
        assert_eq!(registers, 4 + 2 * ccrs as usize, "TA{n}");
    }
}

/// The eUSCIs' registers. SLASE59F tables 6-40 to 6-42.
#[test]
fn the_eusci_registers_are_those_of_tables_6_40_to_6_42() {
    let chip = chip();
    for (n, base) in [(0, 0x0500), (1, 0x0520)] {
        let registers = [
            ("CTLW0", 0x00),
            ("CTLW1", 0x02),
            ("BRW", 0x06),
            ("MCTLW", 0x08),
            ("STATW", 0x0A),
            ("RXBUF", 0x0C),
            ("TXBUF", 0x0E),
            ("ABCTL", 0x10),
            ("IRCTL", 0x12),
            ("IE", 0x1A),
            ("IFG", 0x1C),
            ("IV", 0x1E),
        ];
        for (name, offset) in registers {
            assert_eq!(address(&chip, &format!("UCA{n}{name}")), base + offset, "UCA{n}{name}");
        }
    }
    let registers = [
        ("CTLW0", 0x00),
        ("CTLW1", 0x02),
        ("BRW", 0x06),
        ("STATW", 0x08),
        ("TBCNT", 0x0A),
        ("RXBUF", 0x0C),
        ("TXBUF", 0x0E),
        ("I2COA0", 0x14),
        ("I2COA1", 0x16),
        ("I2COA2", 0x18),
        ("I2COA3", 0x1A),
        ("ADDRX", 0x1C),
        ("ADDMASK", 0x1E),
        ("I2CSA", 0x20),
        ("IE", 0x2A),
        ("IFG", 0x2C),
        ("IV", 0x2E),
    ];
    for (name, offset) in registers {
        assert_eq!(address(&chip, &format!("UCB0{name}")), 0x0540 + offset, "UCB0{name}");
    }
}

/// The interrupts by the priority of their vectors, 0FF80h + 2n for
/// priority n. SLASE59F table 6-2.
#[test]
fn the_interrupts_are_those_of_table_6_2() {
    let chip = chip();
    let vectors = [
        ("SYS", "system_nmi", 62),
        ("FRCTL", "bit_error", 62),
        ("SYS", "user_nmi", 61),
        ("CS", "oscillator_fault", 61),
        ("TA0", "ccr0", 60),
        ("TA0", "taiv", 59),
        ("TA1", "ccr0", 58),
        ("TA1", "taiv", 57),
        ("TA2", "ccr0", 56),
        ("TA2", "taiv", 55),
        ("TA3", "ccr0", 54),
        ("TA3", "taiv", 53),
        ("RTC", "global", 52),
        ("WDT", "interval", 51),
        ("eUSCI_A0", "global", 50),
        ("eUSCI_A1", "global", 49),
        ("eUSCI_B0", "global", 48),
        ("ADC", "global", 47),
        ("P1", "global", 46),
        ("P2", "global", 45),
    ];
    for (peripheral, name, number) in vectors {
        assert_eq!(interrupt(&chip, peripheral, name), number, "{peripheral} {name}");
    }
    let all = chip.peripherals.iter().map(|p| p.interrupts.len()).sum::<usize>();
    assert_eq!(all, vectors.len(), "every interrupt is in table 6-2");
}

/// The ports' pins in both packages, as SLASE59F table 4-2 lists them,
/// where the description is from table 4-1. P2.4 and P3.1 are not bonded in
/// the YQW package.
#[test]
fn the_ports_pins_are_those_of_table_4_2() {
    let chip = chip();
    let pins = [
        ("P1.0", "7", "B1"),
        ("P1.1", "8", "A1"),
        ("P1.2", "9", "B2"),
        ("P1.3", "10", "A2"),
        ("P1.4", "3", "D1"),
        ("P1.5", "4", "C2"),
        ("P1.6", "5", "C3"),
        ("P1.7", "6", "B3"),
        ("P2.0", "21", "E4"),
        ("P2.1", "22", "E3"),
        ("P2.2", "11", "A3"),
        ("P2.3", "13", "A5"),
        ("P2.4", "15", ""),
        ("P2.5", "16", "B4"),
        ("P2.6", "17", "B5"),
        ("P2.7", "19", "E5"),
        ("P3.0", "12", "A4"),
        ("P3.1", "14", ""),
        ("P3.2", "20", "D4"),
        ("RST", "1", "E1"),
        ("TEST", "2", "D2"),
    ];
    let package = |name: &str| chip.packages.iter().find(|p| p.name == name).unwrap();
    let (rge, yqw) = (package("RGE"), package("YQW"));
    for (pad, at_rge, at_yqw) in pins {
        assert_eq!(rge.pin(at_rge), Some(&[pad.to_owned()][..]), "{pad} in RGE");
        if !at_yqw.is_empty() {
            assert_eq!(yqw.pin(at_yqw), Some(&[pad.to_owned()][..]), "{pad} in YQW");
        }
    }
    let bonded = |package: &microsim_desc::Package| {
        let mut pads: Vec<&str> =
            package.pins.iter().flat_map(|(_, pads)| pads).map(String::as_str).collect();
        pads.retain(|pad| pad.starts_with('P'));
        pads.len()
    };
    // SLASE59F table 3-1: 19 GPIOs in RGE and 17 in YQW.
    assert_eq!((bonded(rge), bonded(yqw)), (19, 17));
}
