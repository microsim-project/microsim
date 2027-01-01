//! The descriptions of the STM32U575 and STM32U585 against ST's SVDs of them,
//! the witnesses, and against each other. Every difference is a mistake in one
//! of the two, and is listed here, or with those of the STM32U545, with the
//! section that decides which. RM0456 rev 7, DS13737 rev 10 for the STM32U575
//! and DS13086 rev 10 for the STM32U585.

use std::collections::BTreeSet;

use microsim_desc::{Chip, Peripheral};

use crate::u545_description::{DIFFERENCES as U545, differences, svd, unchecked};

/// The peripherals of the STM32U585 that DS13737 rev 10 table 2 does not have.
const CRYPTO: [&str; 5] = ["AES", "OTFDEC1", "OTFDEC2", "PKA", "SAES"];

fn u585() -> Chip {
    microsim_stm32::u5::stm32u585().unwrap_or_else(|error| panic!("{error}"))
}

fn u575() -> Chip {
    microsim_stm32::u5::stm32u575().unwrap_or_else(|error| panic!("{error}"))
}

pub fn is_crypto(name: &str) -> bool {
    CRYPTO.contains(&name)
}

/// What is different on the STM32U545, as its SVD or the chip is.
pub const ONLY_U545: &[&str] = &[
    // The SVD of the STM32U585 has ADC12 with its offset and with its name.
    "ADC12: size Some(100), SVD Some(14)",
    "DBGMCU.IDCODE: reset 0x10036455/0xFFFFFFFF, SVD 0x10026455/0xFFFFFFFF",
    // That of the STM32U585 gives it a vector: see below.
    "FDCAN1: interrupts [39, 40], SVD []",
    // The STM32U585 has all pins of ports G and H.
    "GPIOG.MODER: reset 0xFFFFFFF0/0xFFFFFFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    "GPIOG.SECCFGR: reset 0x0000FFFC/0xFFFFFFFF, SVD 0x0000FFFF/0xFFFFFFFF",
    "GPIOH.MODER: reset 0x000000CF/0xFFFFFFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    "GPIOH.SECCFGR: reset 0x0000000B/0xFFFFFFFF, SVD 0x0000FFFF/0xFFFFFFFF",
    "LPDMA1.RCFGLOCKR: not in the SVD",
    // The STM32U585 has all six filters.
    "MDF1: interrupts [102, 103], SVD [102, 103, 104, 105, 121, 122]",
    "OTFDEC1.R3NONCER0: not in the SVD",
];

/// The differences besides the STM32U545's. The sections and tables are RM0456
/// rev 7's.
pub const DIFFERENCES: &[&str] = &[
    // Section 33.7: the common registers start at 0x300. The SVD has only
    // ADC12_CCR, and without the others' names.
    "ADC12: size Some(100), SVD Some(C)",
    "ADC12.CSR: not in the SVD",
    "ADC12.CDR: not in the SVD",
    "ADC12.CDR2: not in the SVD",
    // Table 6 has these at 1 Kbyte, and the PKA at 8 Kbytes, OTG_FS at 512. The
    // SVD's blocks end with the last register.
    "AES: size Some(400), SVD Some(30C)",
    "HASH: size Some(400), SVD Some(330)",
    "OCTOSPIM: size Some(400), SVD Some(C)",
    "OTFDEC1: size Some(400), SVD Some(30C)",
    "OTFDEC2: size Some(400), SVD Some(30C)",
    "OTG_FS: size Some(80000), SVD Some(E04)",
    "PKA: size Some(2000), SVD Some(C)",
    "RNG: size Some(400), SVD Some(14)",
    "SAES: size Some(400), SVD Some(30C)",
    // Sections 19.5.24 and 19.5.25: the memories of the two CLUTs, which are no
    // registers.
    "DMA2D: SVD has FGCLUT at 0x400",
    "DMA2D: SVD has BGCLUT at 0x800",
    // Table 186: vector 71 is the OCTOSPI's or a timer's.
    "FDCAN1: interrupts [39, 40], SVD [71]",
    // Port I has pins 0 to 7.
    "GPIOI.MODER: reset 0x0000FFFF/0xFFFFFFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    "GPIOI.SECCFGR: reset 0x000000FF/0xFFFFFFFF, SVD 0x0000FFFF/0xFFFFFFFF",
    // Section 5.6: for HSPI1, which the chip does not have.
    "GTZC1_TZSC.MPCWM6ACFGR: not in the SVD",
    "GTZC1_TZSC.MPCWM6AR: not in the SVD",
    "GTZC1_TZSC.MPCWM6BCFGR: not in the SVD",
    "GTZC1_TZSC.MPCWM6BR: not in the SVD",
    // Table 186: vector 27 is the IWDG's.
    "IWDG: interrupts [27], SVD []",
    // Section 52.6. The SVD has R4ENDADDR, which is at 0xB8, where R3NONCER0
    // is, and that as an alternate of it.
    "OTFDEC1.R3NONCER0: reset 0x00000000/0xFFFFFFFF, SVD 0x00000FFF/0xFFFFFFFF",
    "OTFDEC1.R4ENDADDR: not in the SVD",
    "OTFDEC2.R3NONCER0: reset 0x00000000/0xFFFFFFFF, SVD 0x00000FFF/0xFFFFFFFF",
    "OTFDEC2.R4ENDADDR: not in the SVD",
    // Sections 10.10.39 to 10.10.41.
    "PWR.PUCRJ: not in the SVD",
    "PWR.PDCRJ: not in the SVD",
    "PWR.CR4: not in the SVD",
    // Section 66.8.10: "0x0XX0 00C0".
    "USART2.ISR: reset 0x000000C0/0xF00FFFFF, SVD 0x028000C0/0xFFFFFFFF",
];

/// The differences that `chip` may have: those of the STM32U545 that it shares,
/// and its own.
fn expected(has_crypto: bool) -> BTreeSet<String> {
    let shared = U545.iter().filter(|line| !ONLY_U545.contains(line));
    let of_chip = |line: &&&str| has_crypto || !is_crypto(line.split(['.', ':']).next().unwrap());
    shared.chain(DIFFERENCES).filter(of_chip).map(|&line| line.to_owned()).collect()
}

#[test]
fn the_u585_differs_from_its_svd_only_where_the_manual_says_so() {
    let found: BTreeSet<_> = differences(&u585(), &svd("STM32U585.svd")).into_iter().collect();
    assert_eq!(found, expected(true));
}

/// ST's SVD of the STM32U575 has the PKA and the OTFDECs, which DS13737 rev 10
/// table 2 does not.
#[test]
fn the_u575_differs_from_its_svd_only_where_the_manual_says_so() {
    let found: BTreeSet<_> = differences(&u575(), &svd("STM32U575.svd")).into_iter().collect();
    let mut expected = expected(false);
    // This SVD has these as table 6 has them.
    for name in ["HASH", "OCTOSPIM", "RNG"] {
        expected.retain(|line| !line.starts_with(&format!("{name}: size")));
    }
    expected.extend(["OTFDEC1", "OTFDEC2", "PKA"].map(|name| format!("{name}: only in the SVD")));
    assert_eq!(found, expected);
}

#[test]
fn only_registers_of_other_kinds_are_unchecked() {
    assert_eq!(unchecked(&u585()), [""; 0]);
    assert_eq!(unchecked(&u575()), [""; 0]);
}

/// The STM32U575 has the peripherals, the pads and the electrical
/// characteristics of the STM32U585, but for the crypto peripherals and the
/// oscillator of the SAES, the SHSI.
#[test]
fn the_u575_is_the_u585_without_its_crypto_peripherals() {
    let (ours, theirs) = (u575(), u585());
    let both = theirs.peripherals.iter().filter(|peripheral| !is_crypto(&peripheral.name));
    assert_eq!(ours.peripherals.iter().collect::<Vec<_>>(), both.collect::<Vec<&Peripheral>>());
    let parameters =
        theirs.parameters.iter().filter(|parameter| !parameter.symbol.contains("SHSI"));
    assert_eq!(ours.parameters.iter().collect::<Vec<_>>(), parameters.collect::<Vec<_>>());
    assert_eq!(ours.fuses, theirs.fuses);
    let rest = |chip: Chip| Chip {
        name: String::new(),
        documents: Vec::new(),
        parts: Vec::new(),
        peripherals: Vec::new(),
        parameters: Vec::new(),
        ..chip
    };
    assert_eq!(rest(ours), rest(theirs));
}

/// RM0456 rev 7 table 186 has 126 vectors for the STM32U585. Section 3.20.1 of
/// both datasheets has "125 maskable interrupt channels", also for the
/// STM32U575, which lacks five peripherals with one each.
#[test]
fn the_interrupts_are_those_of_the_peripherals() {
    let vectors = |chip: Chip| -> BTreeSet<_> {
        chip.peripherals.iter().flat_map(|p| &p.interrupts).map(|i| i.number).collect()
    };
    let (ours, theirs) = (vectors(u575()), vectors(u585()));
    assert_eq!(theirs.len(), 126);
    assert_eq!(theirs.difference(&ours).copied().collect::<Vec<_>>(), [28, 93, 97, 108, 109]);
}

/// DS13086 rev 10 tables 27 to 29: 16 pads on each of ports A to H, and eight
/// on port I. NRST is a pad of its own, and so are the inverting inputs of the
/// OPAMPs on some packages.
#[test]
fn the_chip_has_the_pads_of_the_tables() {
    let chip = u585();
    let mut pads: BTreeSet<_> = "ABCDEFGH"
        .chars()
        .flat_map(|port| (0..16).map(move |bit| format!("P{port}{bit}")))
        .collect();
    pads.extend((0..8).map(|bit| format!("PI{bit}")));
    pads.extend(["NRST", "OPAMP1_VINM", "OPAMP2_VINM"].map(str::to_owned));
    assert_eq!(chip.pads.iter().map(|pad| pad.name.clone()).collect::<BTreeSet<_>>(), pads);
}
