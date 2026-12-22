//! The PY32F030's description against Puya's SVD of it, the witness, and
//! against the tables of its datasheet.
//!
//! Every difference from the SVD is a mistake in one of the two, and is
//! listed here with what decides it: "manual" is the PY32F030 Reference Manual
//! V1.6 and "datasheet" the PY32F030 Datasheet V1.8.

use std::path::Path;

use microsim_desc::{Chip, Reset};

/// The PY32F030's description, as the crate's files give it.
fn description() -> Chip {
    microsim_py32::f0::py32f030().unwrap_or_else(|error| panic!("{error}"))
}

/// Puya's SVD of the PY32F030, from the pack Puya.PY32F0xx_DFP.1.2.8, which
/// `PY32F030_SVD` names. It has no licence that lets it be kept here.
fn svd() -> microsim_svd::Device {
    let path = std::env::var_os("PY32F030_SVD")
        .expect("PY32F030_SVD names PY32F030xx.svd from Puya's pack Puya.PY32F0xx_DFP.1.2.8");
    let path = Path::new(&path);
    let xml = std::fs::read_to_string(path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    microsim_svd::parse(&xml).unwrap()
}

/// The manual's name for a peripheral, where the SVD's differs.
fn svd_name(name: &str) -> &str {
    match name {
        "DBGMCU" => "DBG",
        name => name,
    }
}

fn show(reset: Reset) -> String {
    format!("{:#010X}/{:#010X}", reset.value, reset.defined)
}

/// Every way the description and the SVD differ, one line each.
fn differences(chip: &Chip, svd: &microsim_svd::Device) -> Vec<String> {
    let mut differences = Vec::new();
    for theirs in &svd.peripherals {
        if !chip.peripherals.iter().any(|ours| ours.name == svd_name(&theirs.name)) {
            differences.push(format!("{}: only in the SVD", theirs.name));
        }
    }
    for ours in &chip.peripherals {
        let Some(theirs) = svd.peripherals.iter().find(|p| svd_name(&p.name) == ours.name) else {
            differences.push(format!("{}: not in the SVD", ours.name));
            continue;
        };
        let name = &ours.name;
        if ours.base != Some(theirs.base_address) {
            differences
                .push(format!("{name}: base {:X?}, SVD {:#X}", ours.base, theirs.base_address));
        }
        let size = theirs.address_blocks.iter().map(|b| b.offset + b.size).max();
        if ours.size != size {
            differences.push(format!("{name}: size {:X?}, SVD {size:X?}", ours.size));
        }
        let mut our_interrupts: Vec<_> = ours.interrupts.iter().map(|i| i.number).collect();
        let mut their_interrupts: Vec<_> = theirs.interrupts.iter().map(|i| i.value).collect();
        our_interrupts.sort();
        their_interrupts.sort();
        if our_interrupts != their_interrupts {
            differences
                .push(format!("{name}: interrupts {our_interrupts:?}, SVD {their_interrupts:?}"));
        }
        let their_registers: Vec<_> =
            theirs.registers.iter().filter(|r| r.alternate_register.is_none()).collect();
        for register in &ours.registers {
            let offset = register.address - theirs.base_address;
            let Some(their) = their_registers.iter().find(|r| r.offset == offset) else {
                differences.push(format!("{name}.{}: not in the SVD", register.name));
                continue;
            };
            let their_reset =
                Reset { value: their.reset_value & their.reset_mask, defined: their.reset_mask };
            let our_reset =
                Reset { value: register.reset.value & register.reset.defined, ..register.reset };
            if our_reset != their_reset {
                differences.push(format!(
                    "{name}.{}: reset {}, SVD {}",
                    register.name,
                    show(our_reset),
                    show(their_reset)
                ));
            }
            if register.size != their.size {
                differences.push(format!(
                    "{name}.{}: {} bits, SVD {}",
                    register.name, register.size, their.size
                ));
            }
        }
        for their in &their_registers {
            if !ours.registers.iter().any(|r| r.address - theirs.base_address == their.offset) {
                differences.push(format!("{name}: SVD has {} at {:#X}", their.name, their.offset));
            }
        }
    }
    differences
}

/// Where the description and the SVD differ, and why the description is
/// right.
const DIFFERENCES: &[&str] = &[
    // Manual section 14.10.8.
    "ADC.CHSELR: reset 0x00000000/0xFFFFFFFF, SVD 0x0FFF0000/0xFFFFFFFF",
    // The manual describes no such registers: section 14.10.
    "ADC: SVD has CALRR1 at 0x48",
    "ADC: SVD has CALRR2 at 0x4C",
    "ADC: SVD has CALFIR1 at 0x50",
    "ADC: SVD has CALFIR2 at 0x54",
    // Manual section 28.9.1 gives every bit as "TBD".
    "DBG.IDCODE: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 12.1.3: interrupt 12 is the ADC's and the comparators',
    // which come through EXTI lines 17 and 18.
    "EXTI: interrupts [1, 5, 6, 7, 12], SVD [1, 5, 6, 7]",
    // Manual section 12.3.4: "undefined".
    "EXTI.PR: reset 0x00000000/0xFFF80000, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 12.3.8.
    "EXTI.IMR: reset 0x20080000/0xFFFFFFFF, SVD 0xFFF80000/0xFFFFFFFF",
    // Manual section 4.8.1.
    "FLASH.ACR: reset 0x00000000/0xFFFFFFFF, SVD 0x00000600/0xFFFFFFFF",
    // Manual sections 4.8.6 to 4.8.8: loaded from the option bytes.
    "FLASH.OPTR: reset 0x00000000/0xFFFF0000, SVD 0x4F55B0AA/0xFFFFFFFF",
    "FLASH.SDKR: reset 0x00000000/0xFFFFE0E0, SVD 0xFFE0001F/0xFFFFFFFF",
    "FLASH.WRPR: reset 0x00000000/0xFFFF0000, SVD 0x0000FFFF/0xFFFFFFFF",
    // Manual sections 4.8.10 to 4.8.18: the low halves are unknown.
    "FLASH.TS0: reset 0x00000000/0xFFFF0000, SVD 0x000000B4/0xFFFFFFFF",
    "FLASH.TS1: reset 0x00000000/0xFFFF0000, SVD 0x000001B0/0xFFFFFFFF",
    "FLASH.TS2P: reset 0x00000000/0xFFFF0000, SVD 0x000000B4/0xFFFFFFFF",
    "FLASH.TPS3: reset 0x00000000/0xFFFF0000, SVD 0x000006C0/0xFFFFFFFF",
    "FLASH.TS3: reset 0x00000000/0xFFFF0000, SVD 0x000000B4/0xFFFFFFFF",
    "FLASH.PERTPE: reset 0x00010000/0xFFFF0000, SVD 0x0000EA60/0xFFFFFFFF",
    "FLASH.SMERTPE: reset 0x00010000/0xFFFF0000, SVD 0x0000FD20/0xFFFFFFFF",
    "FLASH.PRGTPE: reset 0x00000000/0xFFFF0000, SVD 0x00008CA0/0xFFFFFFFF",
    "FLASH.PRETPE: reset 0x00000000/0xFFFF0000, SVD 0x000012C0/0xFFFFFFFF",
    // Manual section 9.4.5: the levels at the pins.
    "GPIOA.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOB.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 9.4.1 and 9.4.4: PF4-BOOT0 is an input with its pull-down
    // on.
    "GPIOF.MODER: reset 0xFFFFFCFF/0xFFFFFFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    "GPIOF.PUPDR: reset 0x00000200/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 9.4.5: the levels at the pins.
    "GPIOF.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 25.5.8.
    "I2C.TRISE: reset 0x00000000/0xFFFFFFFF, SVD 0x00000002/0xFFFFFFFF",
    // The manual describes no window: section 22.4.
    "IWDG: SVD has WINR at 0x10",
    // Manual section 12.1.3.
    "LPTIM: interrupts [17], SVD []",
    // Manual sections 8.6.2 and 8.6.5. Neither value is checked: see
    // `what_is_unchecked_is_known`.
    "RCC.ICSCR: reset 0x00FF10FF/0xFFFFFFFF, SVD 0x10000000/0xFFFFFFFF",
    "RCC.ECSCR: reset 0x00010000/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 8.6.14: FLASHEN and SRAMEN are set.
    "RCC.AHBENR: reset 0x00000300/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 3.2, the table of peripheral addresses.
    "SYSCFG: size Some(200), SVD Some(30)",
    // Manual section 10.1.1: MEM_MODE follows the boot mode.
    "SYSCFG.CFGR1: reset 0x00000000/0xFFFFFFFC, SVD 0x00000000/0xFFFFFFFF",
    // Manual sections 17.4.12, 18.4.12, 19.4.9 and 20.3.10.
    "TIM1.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM14.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM16.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM17.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM3.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Manual section 26.5.2: "undefined".
    "USART1.DR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFFFF",
    "USART2.DR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFFFF",
];

#[test]
#[ignore = "needs Puya's SVD, named by PY32F030_SVD"]
fn the_description_differs_from_the_svd_only_where_the_documents_say_so() {
    assert_eq!(differences(&description(), &svd()), DIFFERENCES);
}

/// What is unchecked, and why: no document settles it.
#[test]
fn what_is_unchecked_is_known() {
    assert_eq!(
        description().unchecked(),
        [
            // No document gives the core's revision or says whether it has
            // VTOR.
            "core",
            // Manual section 28.9.1 gives every bit as "TBD".
            "register DBG.IDCODE",
            // Manual section 8.6.2 gives 0x00FF_10FF, but the start-up code
            // loads the factory's trimming, and the SVD has 0x1000_0000.
            "register RCC.ICSCR",
            // Manual section 8.6.5 contradicts its own table of bits.
            "register RCC.ECSCR",
            // Manual section 8.6.19 gives 0, without the flag of the reset
            // that a program starts from.
            "register RCC.CSR",
        ]
    );
}
