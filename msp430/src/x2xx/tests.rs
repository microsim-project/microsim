//! The MSP430G2553's description against the tables of SLAS735J and
//! SLAU144K that it cites.

use microsim_core::units::{Frequency, Voltage};
use microsim_desc::{Chip, Core, Direction, Msp430Core};

use super::msp430g2553;

fn chip() -> Chip {
    msp430g2553().unwrap()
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
fn the_msp430g2553_loads_and_is_checked() {
    let chip = chip();
    assert_eq!(chip.name, "MSP430G2553");
    assert_eq!(chip.core, Core::Msp430(Msp430Core { checked: true }));
    assert_eq!(chip.unchecked(), Vec::<String>::new());
}

/// 16 KB of flash from 0C000h, 256 bytes of information memory from 01000h
/// and 512 bytes of RAM from 0200h. SLAS735J table 8.
#[test]
fn the_memories_are_those_of_table_8() {
    let chip = chip();
    let memory = |name: &str| {
        let memory = chip.memories.iter().find(|m| m.name == name).unwrap();
        (memory.start, memory.size)
    };
    assert_eq!(memory("flash"), (0xC000, Some(0x4000)));
    assert_eq!(memory("info"), (0x1000, Some(0x100)));
    assert_eq!(memory("ram"), (0x0200, Some(0x200)));
    assert_eq!(chip.memories.len(), 3);
}

/// The interrupts by the priority of their vectors. SLAS735J table 5.
#[test]
fn the_interrupts_are_those_of_table_5() {
    let chip = chip();
    let vectors = [
        ("WDT", "nmi", 30),
        ("BCS", "oscillator_fault", 30),
        ("FLASH", "access_violation", 30),
        ("TA1", "ccr0", 29),
        ("TA1", "taiv", 28),
        ("COMP_A", "global", 27),
        ("WDT", "interval", 26),
        ("TA0", "ccr0", 25),
        ("TA0", "taiv", 24),
        ("USCI_A0", "rx", 23),
        ("USCI_B0", "rx", 23),
        ("USCI_A0", "tx", 22),
        ("USCI_B0", "tx", 22),
        ("ADC10", "global", 21),
        ("P2", "global", 19),
        ("P1", "global", 18),
    ];
    for (peripheral, name, number) in vectors {
        assert_eq!(interrupt(&chip, peripheral, name), number, "{peripheral} {name}");
    }
    let all = chip.peripherals.iter().map(|p| p.interrupts.len()).sum::<usize>();
    assert_eq!(all, vectors.len(), "every interrupt is in table 5");
}

/// IE1, IE2, IFG1 and IFG2 at 0h to 3h, with the flags set after power-on.
/// SLAS735J tables 6, 7 and 15.
#[test]
fn the_sfrs_are_those_of_tables_6_and_7() {
    let chip = chip();
    let sfr = chip.peripheral("SFR").unwrap();
    let registers: Vec<_> =
        sfr.registers.iter().map(|r| (r.name.as_str(), r.address, r.reset.value)).collect();
    assert_eq!(
        registers,
        [("IE1", 0x00, 0x00), ("IE2", 0x01, 0x00), ("IFG1", 0x02, 0x06), ("IFG2", 0x03, 0x0A)]
    );
}

/// Every register of the peripherals with word access at its address, 16
/// bits wide and taking only word accesses. SLAS735J table 14.
#[test]
fn the_word_registers_are_those_of_table_14() {
    let table = [
        ("ADC10SA", 0x1BC),
        ("ADC10MEM", 0x1B4),
        ("ADC10CTL1", 0x1B2),
        ("ADC10CTL0", 0x1B0),
        ("TA1CCR2", 0x196),
        ("TA1CCR1", 0x194),
        ("TA1CCR0", 0x192),
        ("TA1R", 0x190),
        ("TA1CCTL2", 0x186),
        ("TA1CCTL1", 0x184),
        ("TA1CCTL0", 0x182),
        ("TA1CTL", 0x180),
        ("TA1IV", 0x11E),
        ("TA0CCR2", 0x176),
        ("TA0CCR1", 0x174),
        ("TA0CCR0", 0x172),
        ("TA0R", 0x170),
        ("TA0CCTL2", 0x166),
        ("TA0CCTL1", 0x164),
        ("TA0CCTL0", 0x162),
        ("TA0CTL", 0x160),
        ("TA0IV", 0x12E),
        ("FCTL3", 0x12C),
        ("FCTL2", 0x12A),
        ("FCTL1", 0x128),
        ("WDTCTL", 0x120),
    ];
    let chip = chip();
    for (name, addr) in table {
        assert_eq!(address(&chip, name), addr, "{name}");
    }
    let words: Vec<_> =
        chip.peripherals.iter().flat_map(|p| &p.registers).filter(|r| r.address >= 0x100).collect();
    for register in &words {
        assert_eq!((register.size, &register.widths[..]), (16, &[16][..]), "{}", register.name);
    }
    // And UCB0I2COA and UCB0I2CSA, which table 15 lists among the bytes.
    assert_eq!(words.len(), table.len() + 2);
}

/// Every register of the peripherals with byte access at its address, 8
/// bits wide and taking only byte accesses. SLAS735J table 15, where
/// UCB0I2CIE is UCB0CIE.
///
/// Table 15 also lists UCB0SA at 011Ah and UCB0OA at 0118h, but SLAU144K
/// sections 17.4.8 and 17.4.9 give them 16 bits, and they are among the
/// 16-bit peripherals, section 1.4.3: the description follows SLAU144K.
#[test]
fn the_byte_registers_are_those_of_table_15() {
    let table = [
        ("UCB0TXBUF", 0x6F),
        ("UCB0RXBUF", 0x6E),
        ("UCB0STAT", 0x6D),
        ("UCB0I2CIE", 0x6C),
        ("UCB0BR1", 0x6B),
        ("UCB0BR0", 0x6A),
        ("UCB0CTL1", 0x69),
        ("UCB0CTL0", 0x68),
        ("UCA0TXBUF", 0x67),
        ("UCA0RXBUF", 0x66),
        ("UCA0STAT", 0x65),
        ("UCA0MCTL", 0x64),
        ("UCA0BR1", 0x63),
        ("UCA0BR0", 0x62),
        ("UCA0CTL1", 0x61),
        ("UCA0CTL0", 0x60),
        ("UCA0IRRCTL", 0x5F),
        ("UCA0IRTCTL", 0x5E),
        ("UCA0ABCTL", 0x5D),
        ("ADC10AE0", 0x4A),
        ("ADC10AE1", 0x4B),
        ("ADC10DTC1", 0x49),
        ("ADC10DTC0", 0x48),
        ("CAPD", 0x5B),
        ("CACTL2", 0x5A),
        ("CACTL1", 0x59),
        ("BCSCTL3", 0x53),
        ("BCSCTL2", 0x58),
        ("BCSCTL1", 0x57),
        ("DCOCTL", 0x56),
        ("P3SEL2", 0x43),
        ("P3REN", 0x10),
        ("P3SEL", 0x1B),
        ("P3DIR", 0x1A),
        ("P3OUT", 0x19),
        ("P3IN", 0x18),
        ("P2SEL2", 0x42),
        ("P2REN", 0x2F),
        ("P2SEL", 0x2E),
        ("P2IE", 0x2D),
        ("P2IES", 0x2C),
        ("P2IFG", 0x2B),
        ("P2DIR", 0x2A),
        ("P2OUT", 0x29),
        ("P2IN", 0x28),
        ("P1SEL2", 0x41),
        ("P1REN", 0x27),
        ("P1SEL", 0x26),
        ("P1IE", 0x25),
        ("P1IES", 0x24),
        ("P1IFG", 0x23),
        ("P1DIR", 0x22),
        ("P1OUT", 0x21),
        ("P1IN", 0x20),
        ("IFG2", 0x03),
        ("IFG1", 0x02),
        ("IE2", 0x01),
        ("IE1", 0x00),
    ];
    let chip = chip();
    for (name, addr) in table {
        assert_eq!(address(&chip, name), addr, "{name}");
    }
    let bytes: Vec<_> =
        chip.peripherals.iter().flat_map(|p| &p.registers).filter(|r| r.address < 0x100).collect();
    for register in &bytes {
        assert_eq!((register.size, &register.widths[..]), (8, &[8][..]), "{}", register.name);
    }
    assert_eq!(bytes.len(), table.len());
}

/// The reset values of SLAU144K's register tables that are not 0, and
/// those that a reset leaves undefined. Tables 5-1, 7-4, 8-2, 10-1, 15-6,
/// 17-2 and 22-3.
#[test]
fn the_reset_values_are_those_of_slau144k() {
    let chip = chip();
    let reset = |name: &str| {
        let registers = chip.peripherals.iter().flat_map(|p| &p.registers);
        let register = registers.into_iter().find(|r| r.name == name).unwrap();
        (register.reset.value, register.reset.defined)
    };
    assert_eq!(reset("DCOCTL"), (0x60, 0xFF));
    assert_eq!(reset("BCSCTL1"), (0x87, 0xFF));
    assert_eq!(reset("BCSCTL3"), (0x05, 0xFF));
    assert_eq!(reset("FCTL1"), (0x9600, 0xFFFF));
    assert_eq!(reset("FCTL2"), (0x9642, 0xFFFF));
    assert_eq!(reset("FCTL3"), (0x9658, 0xFFFF));
    assert_eq!(reset("WDTCTL"), (0x6900, 0xFFFF));
    assert_eq!(reset("P2SEL"), (0xC0, 0xFF));
    assert_eq!(reset("UCA0CTL1"), (0x01, 0xFF));
    assert_eq!(reset("UCB0CTL0"), (0x01, 0xFF));
    assert_eq!(reset("UCB0CTL1"), (0x01, 0xFF));
    for undefined in ["P1IN", "P1OUT", "P1IES", "P2IN", "P2OUT", "P2IES", "P3IN", "P3OUT"] {
        assert_eq!(reset(undefined).1, 0x00, "{undefined}");
    }
    // ADC10SA is "200h with POR" by SLAU144K table 22-3, and resets to 0h by
    // table 22-11: no defined value.
    for undefined in ["ADC10MEM", "ADC10SA"] {
        assert_eq!(reset(undefined).1, 0x0000, "{undefined}");
    }
}

/// Each package's pins carry the pads of SLAS735J table 2: 16 of the 24 I/O
/// pads in the 20-pin packages, all of them in the others, and RST and
/// TEST.
#[test]
fn the_packages_are_those_of_table_2() {
    let chip = chip();
    let pin = |package: &str, pad: &str| {
        let package = chip.packages.iter().find(|p| p.name == package).unwrap();
        package.pins.iter().find(|(_, pads)| pads == &[pad]).map(|(pin, _)| &pin[..])
    };
    for package in ["N20", "PW20"] {
        assert_eq!(pin(package, "P1.0"), Some("2"));
        assert_eq!(pin(package, "P1.6"), Some("14"));
        assert_eq!(pin(package, "P2.6"), Some("19"));
        assert_eq!(pin(package, "RST"), Some("16"));
        assert_eq!(pin(package, "P3.0"), None);
    }
    assert_eq!(pin("PW28", "P3.1"), Some("8"));
    assert_eq!(pin("PW28", "P3.7"), Some("21"));
    assert_eq!(pin("PW28", "TEST"), Some("25"));
    assert_eq!(pin("RHB32", "P1.0"), Some("31"));
    assert_eq!(pin("RHB32", "P1.1"), Some("1"));
    assert_eq!(pin("RHB32", "P2.7"), Some("25"));
    let pins = |package: &str| chip.packages.iter().find(|p| p.name == package).unwrap().pins.len();
    assert_eq!((pins("N20"), pins("PW20"), pins("PW28"), pins("RHB32")), (18, 18, 26, 26));
}

/// SLAS735J, recommended operating conditions: VCC during program execution.
#[test]
fn the_supplies_are_in_the_range_of_the_recommended_operating_conditions() {
    let chip = chip();
    let ranges: Vec<_> = chip
        .supplies
        .iter()
        .filter_map(|supply| {
            let mv = |volts: Option<Voltage>| volts.map(|volts| volts.as_uv() / 1000);
            let range = supply.range?;
            Some((&supply.name[..], mv(range.minimum), mv(range.typical), mv(range.maximum)))
        })
        .collect();
    let given = [("AVCC", Some(1800), None, Some(3600)), ("DVCC", Some(1800), None, Some(3600))];
    assert_eq!(ranges, given);
}

/// SLAS735J, recommended operating conditions: fSYSTEM, and figure 1.
#[test]
fn the_speed_is_that_of_the_recommended_operating_conditions() {
    let speed = |supply: &str| {
        let chip = chip();
        let supply = chip.supplies.iter().find(|described| described.name == supply).unwrap();
        supply.speed.clone()
    };
    let point = |mv, mhz| (Voltage::from_mv(mv), Frequency::from_mhz(mhz));
    let given = [point(1800, 6), point(2700, 12), point(3300, 16)];
    assert_eq!(speed("DVCC").unwrap().points(), given);
    assert_eq!(speed("AVCC"), None);
}

/// SLAS735J table 2: DVCC is on pin 1 and DVSS on the last pin of the 20-
/// and 28-pin packages. The RHB32 has AVCC on pin 29, DVCC on 30, grounds
/// on 27 and 28, and pins 8 and 32 not connected. Its pinout names pin 27
/// AVSS, where the table has DVSS.
#[test]
fn the_supply_pins_are_those_of_table_2() {
    let chip = chip();
    let package = |name: &str| chip.packages.iter().find(|p| p.name == name).unwrap();
    let supplies = |name: &str| -> Vec<(String, String)> {
        let pins = package(name).supplies.iter();
        pins.map(|(pin, names)| (pin.clone(), names.join("/"))).collect()
    };
    let pair = |pin: &str, name: &str| (pin.to_owned(), name.to_owned());
    for (name, last) in [("N20", "20"), ("PW20", "20"), ("PW28", "28")] {
        assert_eq!(supplies(name), [pair("1", "DVCC"), pair(last, "DVSS")], "{name}");
        assert!(package(name).unconnected.is_empty());
    }
    let rhb32 = [pair("27", "AVSS"), pair("28", "DVSS"), pair("29", "AVCC"), pair("30", "DVCC")];
    assert_eq!(supplies("RHB32"), rhb32);
    assert_eq!(package("RHB32").unconnected, ["8", "32"]);
    let counts: Vec<_> = chip.packages.iter().map(|package| package.count).collect();
    assert_eq!(counts, [20, 20, 28, 32]);
    assert!(chip.supplies.iter().all(|supply| supply.checked));
}

/// P1.1 carries USCI_A0's RXD and P1.2 its TXD, the UART of the LaunchPad's
/// back channel. SLAS735J table 2.
#[test]
fn the_uart_is_on_p1_1_and_p1_2() {
    let chip = chip();
    let carries = |pad: &str, function: &str| {
        let pad = chip.pad(pad).unwrap();
        pad.functions
            .iter()
            .any(|f| format!("{}.{}", f.peripheral.as_deref().unwrap_or(""), f.signal) == function)
    };
    assert!(carries("P1.1", "USCI_A0.RXD"));
    assert!(carries("P1.2", "USCI_A0.TXD"));
}

/// PxSEL alone gives P1.2 Timer0_A3's CCI1A as an input and its TA1 as an
/// output, and PxSEL2 with PxSEL gives it USCI_A0's TXD. SLAS735J table 16.
#[test]
fn p1_2_has_timer0_a3_at_pxsel_and_usci_a0_at_pxsel2() {
    let chip = chip();
    let pad = chip.pad("P1.2").unwrap();
    let at = |af: u8| {
        let functions = pad.functions.iter().filter(|f| f.af == Some(af));
        functions.map(|f| (f.peripheral.as_deref().unwrap(), &f.signal[..], f.direction)).collect()
    };
    let (input, output) = (Some(Direction::In), Some(Direction::Out));
    let timer: Vec<_> = at(1);
    assert_eq!(timer, [("TA0", "CCI1A", input), ("TA0", "OUT1", output)]);
    assert!(
        at(3).iter().any(|&(peripheral, signal, _)| (peripheral, signal) == ("USCI_A0", "TXD"))
    );
    assert!(at(2).is_empty());
}

/// P2.6 and P2.7 are XIN and XOUT at PxSEL, and P2.6 Timer0_A3's TA1 as an
/// output. SLAS735J tables 21 and 22.
#[test]
fn p2_6_has_xin_and_timer0_a3_out1_at_pxsel() {
    let chip = chip();
    let signals = |pad: &str| -> Vec<String> {
        let pad = chip.pad(pad).unwrap();
        let functions = pad.functions.iter().filter(|f| f.af == Some(1));
        functions.map(|f| format!("{}.{}", f.peripheral.as_deref().unwrap(), f.signal)).collect()
    };
    assert_eq!(signals("P2.6"), ["BCS.XIN", "TA0.OUT1"]);
    assert_eq!(signals("P2.7"), ["BCS.XOUT"]);
}
