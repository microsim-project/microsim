//! The descriptions of the STM32U595 and STM32U5A5 against ST's SVDs of them,
//! the witnesses, and against each other. Every difference is a mistake in one
//! of the two, and is listed here, or with those of the STM32U545, with the
//! section that decides which. RM0456 rev 7, DS13633 rev 3 for the STM32U595
//! and DS13543 rev 3 for the STM32U5A5.

use std::collections::BTreeSet;

use microsim_desc::{Chip, Peripheral};

use crate::u545_description::{DIFFERENCES as U545, differences, svd, unchecked};
use crate::u585_description::is_crypto;

fn u595() -> Chip {
    microsim_stm32::u5::stm32u595().unwrap_or_else(|error| panic!("{error}"))
}

fn u5a5() -> Chip {
    microsim_stm32::u5::stm32u5a5().unwrap_or_else(|error| panic!("{error}"))
}

/// What is different on the STM32U545 alone.
const ONLY_U545: &[&str] = &[
    "DBGMCU.IDCODE: reset 0x10036455/0xFFFFFFFF, SVD 0x10026455/0xFFFFFFFF",
    "GPIOG.MODER: reset 0xFFFFFFF0/0xFFFFFFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    "GPIOG.SECCFGR: reset 0x0000FFFC/0xFFFFFFFF, SVD 0x0000FFFF/0xFFFFFFFF",
    "GPIOH.MODER: reset 0x000000CF/0xFFFFFFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    "GPIOH.SECCFGR: reset 0x0000000B/0xFFFFFFFF, SVD 0x0000FFFF/0xFFFFFFFF",
    // The STM32U595 has all six filters.
    "MDF1: interrupts [102, 103], SVD [102, 103, 104, 105, 121, 122]",
    // These reset values are the STM32U595's.
    "RCC.AHB1ENR: reset 0xD0000100/0xFFFFFFFF, SVD 0xD0200100/0xFFFFFFFF",
    "RCC.AHB2ENR1: reset 0x40000000/0xFFFFFFFF, SVD 0xC0000000/0xFFFFFFFF",
    "RCC.AHB2ENR2: reset 0x00000000/0xFFFFFFFF, SVD 0x80000000/0xFFFFFFFF",
    "RCC.CFGR2: reset 0x00000000/0xFFFFFFFF, SVD 0x00006000/0xFFFFFFFF",
    "SYSCFG.CCCR: reset 0x00007878/0xFFFFFFFF, SVD 0x00787878/0xFFFFFFFF",
    "SYSCFG.CCCSR: reset 0x0000000A/0xFFFFFFFF, SVD 0x0000002A/0xFFFFFFFF",
    "SYSCFG.CFGR1: reset 0x00000000/0xFFFFFFFF, SVD 0x10000000/0xFFFFFFFF",
];

/// The differences of both besides the STM32U545's. The sections and tables are
/// RM0456 rev 7's.
const DIFFERENCES: &[&str] = &[
    // Section 73.14.19.
    "OTG_HS.CID: reset 0x00005000/0xFFFFFFFF, SVD 0x00003100/0xFFFFFFFF",
    // Section 73.14.21.
    "OTG_HS.HPTXFSIZ: reset 0x04000800/0xFFFFFFFF, SVD 0x02000800/0xFFFFFFFF",
    // Sections 73.14.47 to 73.14.52: there are nine endpoints.
    "OTG_HS.DIEPCTL6: not in the SVD",
    "OTG_HS.DIEPCTL7: not in the SVD",
    "OTG_HS.DIEPCTL8: not in the SVD",
    "OTG_HS.DTXFSTS6: not in the SVD",
    "OTG_HS.DTXFSTS7: not in the SVD",
    "OTG_HS.DTXFSTS8: not in the SVD",
    "OTG_HS.DIEPDMA0: not in the SVD",
    // Section 73.14.62.
    "OTG_HS.PCGCCTL1: not in the SVD",
    // The map of section 73.14.63 has none of these.
    "OTG_HS: SVD has DVBUSDIS at 0x828",
    "OTG_HS: SVD has DVBUSPULSE at 0x82C",
    "OTG_HS: SVD has HS_DOEPEACHMSK1 at 0x884",
    // Section 75.12.4 has 0x3001 for revision X and 0x3003 for W.
    "DBGMCU.IDCODE: reset 0x30036481/0xFFFFFFFF, SVD 0x30026481/0xFFFFFFFF",
    // Table 6 and section 33.7: ADC2 is from 0x100 to 0x1FF of ADC12. Table 186
    // has it on vector 37, of ADC1.
    "ADC2: size Some(100), SVD Some(CC)",
    "ADC2: interrupts [37], SVD []",
    // Sections 19.5.24 and 19.5.25: the memories of the two CLUTs, which are no
    // registers.
    "DMA2D: SVD has FGCLUT at 0x400",
    "DMA2D: SVD has BGCLUT at 0x800",
    // Port J has pins 0 to 11.
    "GPIOJ.MODER: reset 0x00FFFFFF/0xFFFFFFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    "GPIOJ.SECCFGR: reset 0x00000FFF/0xFFFFFFFF, SVD 0x0000FFFF/0xFFFFFFFF",
    // Section 66.8.10: "0x0XX0 00C0".
    "USART2.ISR: reset 0x000000C0/0xF00FFFFF, SVD 0x028000C0/0xFFFFFFFF",
    "USART6.ISR: reset 0x000000C0/0xF00FFFFF, SVD 0x028000C0/0xFFFFFFFF",
];

/// Those of the STM32U5A5 alone.
const ONLY_U5A5: &[&str] = &[
    // Section 17.8: the SVD of the STM32U595 has them.
    "GPDMA1.C4TR1: not in the SVD",
    "GPDMA1.C5TR1: not in the SVD",
    "GPDMA1.C6TR1: not in the SVD",
    "GPDMA1.C7TR1: not in the SVD",
    "GPDMA1.C8TR1: not in the SVD",
    "GPDMA1.C9TR1: not in the SVD",
    "GPDMA1.C10TR1: not in the SVD",
    "GPDMA1.C11TR1: not in the SVD",
    "GPDMA1.C12TR1: not in the SVD",
    "GPDMA1.C13TR1: not in the SVD",
    "GPDMA1.C14TR1: not in the SVD",
    "GPDMA1.C15TR1: not in the SVD",
    "GPDMA1.RCFGLOCKR: not in the SVD",
    // Section 52.6.
    "OTFDEC2.R3NONCER0: not in the SVD",
];

pub fn expected(is_u5a5: bool) -> BTreeSet<String> {
    let shared = U545.iter().filter(|line| !ONLY_U545.contains(line));
    let of_chip = |line: &&&str| is_u5a5 || !is_crypto(line.split(['.', ':']).next().unwrap());
    let own = if is_u5a5 { ONLY_U5A5 } else { &[] };
    let lines = shared.chain(DIFFERENCES).filter(of_chip).chain(own);
    lines.map(|&line| line.to_owned()).collect()
}

#[test]
fn the_u5a5_differs_from_its_svd_only_where_the_manual_says_so() {
    let found: BTreeSet<_> = differences(&u5a5(), &svd("STM32U5A5.svd")).into_iter().collect();
    let mut expected = expected(true);
    // This SVD has both.
    expected.remove("FLASH: interrupts [6, 7], SVD [6]");
    assert_eq!(found, expected);
}

#[test]
fn the_u595_differs_from_its_svd_only_where_the_manual_says_so() {
    let found: BTreeSet<_> = differences(&u595(), &svd("STM32U595.svd")).into_iter().collect();
    assert_eq!(found, expected(false));
}

#[test]
fn only_registers_of_other_kinds_are_unchecked() {
    assert_eq!(unchecked(&u595()), unchecked(&u5a5()));
    assert_eq!(unchecked(&u5a5()), [""; 0]);
}

/// The STM32U595 has the peripherals, the pads and the electrical
/// characteristics of the STM32U5A5, but for the crypto peripherals and the
/// oscillator of the SAES, the SHSI.
#[test]
fn the_u595_is_the_u5a5_without_its_crypto_peripherals() {
    let (ours, theirs) = (u595(), u5a5());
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

/// DS13633 rev 3 table 26 and DS13543 rev 3 table 27: 16 pads on each of ports
/// A to I, and twelve on port J.
#[test]
fn the_chip_has_the_pads_of_the_tables() {
    let mut pads: BTreeSet<_> = "ABCDEFGHI"
        .chars()
        .flat_map(|port| (0..16).map(move |bit| format!("P{port}{bit}")))
        .collect();
    pads.extend((0..12).map(|bit| format!("PJ{bit}")));
    pads.extend(["NRST", "OPAMP1_VINM", "OPAMP2_VINM"].map(str::to_owned));
    let chip = u5a5();
    assert_eq!(chip.pads.iter().map(|pad| pad.name.clone()).collect::<BTreeSet<_>>(), pads);
}
