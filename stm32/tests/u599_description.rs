//! The descriptions of the STM32U599 and STM32U5A9 against ST's SVDs of them,
//! the witnesses, and against those of the STM32U595 and STM32U5A5. Every
//! difference is a mistake in one of the two, and is listed here, or with those
//! of the STM32U595, with the section that decides which. RM0456 rev 7, DS13633
//! rev 3 for the STM32U599 and DS13543 rev 3 for the STM32U5A9.

use std::collections::BTreeSet;

use microsim_desc::{Chip, Function, Parameter, Peripheral};
use microsim_stm32::u5::{stm32u5a5, stm32u5a9, stm32u595, stm32u599};

use crate::u545_description::{differences, svd, unchecked};
use crate::u595_description::expected;

/// What the chips have and the STM32U595 and STM32U5A5 do not.
const GRAPHICS: [&str; 6] = ["DCACHE2", "DSI", "GFXMMU", "GPU2D", "HSPI1", "LTDC"];

/// The differences of both besides the STM32U595's.
const DIFFERENCES: &[&str] = &[
    // Table 6 and chapter 45, which has no registers.
    "GPU2D: not in the SVD",
];

fn found(chip: &Chip, file: &str) -> BTreeSet<String> {
    // Section 21.6.8: the look-up table of the GFXMMU, which the description
    // leaves out.
    let is_table = |line: &String| line.starts_with("GFXMMU: SVD has GFXMMU_LUT");
    let (table, rest): (Vec<_>, Vec<_>) =
        differences(chip, &svd(file)).into_iter().partition(is_table);
    assert_eq!(table.len(), 2 * 1024);
    rest.into_iter().collect()
}

fn lines(lines: &[&str]) -> BTreeSet<String> {
    lines.iter().map(|&line| line.to_owned()).collect()
}

#[test]
fn the_u5a9_differs_from_its_svd_only_where_the_manual_says_so() {
    let mut expected = expected(true);
    expected.remove("FLASH: interrupts [6, 7], SVD [6]");
    expected.append(&mut lines(DIFFERENCES));
    assert_eq!(found(&stm32u5a9().unwrap(), "STM32U5A9.svd"), expected);
}

#[test]
fn the_u599_differs_from_its_svd_only_where_the_manual_says_so() {
    // This SVD is as that of the STM32U5A5 in these.
    let mut all = expected(false);
    all.remove("FLASH: interrupts [6, 7], SVD [6]");
    all.extend(expected(true).into_iter().filter(|line| line.starts_with("GPDMA1.")));
    all.append(&mut lines(DIFFERENCES));
    assert_eq!(found(&stm32u599().unwrap(), "STM32U599.svd"), all);
}

#[test]
fn only_registers_of_other_kinds_are_unchecked() {
    for chip in [stm32u599(), stm32u5a9()] {
        assert_eq!(unchecked(&chip.unwrap()), [""; 0]);
    }
}

/// Each is the smaller chip with the peripherals for graphics, the time of the
/// HSPI's outputs, the DSI's pins, the signals of both on the other pads, and
/// packages of its own.
#[test]
fn each_chip_is_the_smaller_one_with_graphics() {
    for (ours, theirs) in [(stm32u599(), stm32u595()), (stm32u5a9(), stm32u5a5())] {
        let (ours, theirs) = (ours.unwrap(), theirs.unwrap());
        let (more, both): (Vec<&Peripheral>, Vec<_>) =
            ours.peripherals.iter().partition(|p| GRAPHICS.contains(&p.name.as_str()));
        assert_eq!(more.len(), GRAPHICS.len());
        assert_eq!(both, theirs.peripherals.iter().collect::<Vec<_>>());
        let of_hspi = |parameter: &&Parameter| parameter.symbol == "tv(OUT)";
        assert_eq!(ours.parameters.iter().filter(of_hspi).count(), 1);
        let others = ours.parameters.iter().filter(|parameter| !of_hspi(parameter));
        assert!(others.eq(&theirs.parameters));
        assert_eq!(ours.fuses, theirs.fuses);
        assert_eq!(ours.memories, theirs.memories);
        for package in ["LQFP100", "LQFP100_SMPS", "LQFP144_SMPS"] {
            let find = |chip: &Chip| chip.packages.iter().find(|p| p.name == package).cloned();
            assert_eq!(find(&ours), find(&theirs), "{package}");
        }
        let dsi = ours.pads.iter().filter(|pad| pad.name.starts_with("DSI_"));
        assert_eq!(dsi.count(), 6);
        assert_eq!(ours.pads.len(), theirs.pads.len() + 6);
        for theirs in &theirs.pads {
            let mut pad = ours.pads.iter().find(|pad| pad.name == theirs.name).unwrap().clone();
            let is_shared = |function: &Function| match &function.peripheral {
                Some(peripheral) => !GRAPHICS.contains(&peripheral.as_str()),
                None => true,
            };
            pad.functions.retain(is_shared);
            assert_eq!(&pad, theirs);
        }
    }
}

/// DS13633 rev 3 table 27 and DS13543 rev 3 table 28: the signals of the HSPI
/// on AF8, those of the LTDC on AF7 and AF8, and DSI_TE on AF11.
#[test]
fn the_pads_have_the_signals_for_graphics() {
    let chip = stm32u5a9().unwrap();
    let pads_of = |name: &str, signal: &str| -> Vec<(&str, u8)> {
        let af = |pad: &microsim_desc::Pad| {
            let is_it = |f: &&Function| f.peripheral.as_deref() == Some(name) && f.signal == signal;
            pad.functions.iter().find(is_it).and_then(|f| f.af)
        };
        chip.pads.iter().filter_map(|pad| Some((pad.name.as_str(), af(pad)?))).collect()
    };
    assert_eq!(pads_of("HSPI1", "CLK"), [("PI3", 8)]);
    assert_eq!(pads_of("HSPI1", "DQS1"), [("PI8", 8)]);
    assert_eq!(pads_of("HSPI1", "IO15"), [("PJ0", 8)]);
    assert_eq!(pads_of("LTDC", "B1"), [("PB2", 8), ("PB8", 7), ("PF13", 8)]);
    assert_eq!(pads_of("LTDC", "R0"), [("PC6", 7), ("PE2", 8), ("PG13", 8)]);
    assert_eq!(pads_of("DSI", "TE"), [("PF10", 11), ("PF11", 11), ("PG5", 11)]);
    for (name, signals) in [("HSPI1", 5 + 16), ("LTDC", 4 + 3 * 8), ("DSI", 1)] {
        let functions = chip.pads.iter().flat_map(|pad| &pad.functions);
        let of_it = functions.filter(|f| f.peripheral.as_deref() == Some(name));
        let found: BTreeSet<_> = of_it.map(|f| f.signal.as_str()).collect();
        assert_eq!(found.len(), signals, "{name}: {found:?}");
    }
}
