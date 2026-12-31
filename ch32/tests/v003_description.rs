//! The CH32V003's description against WCH's SVD of it, the witness.
//!
//! "RM" is the CH32V003 Reference Manual V1.9.

use std::path::Path;

use microsim_desc::{Chip, Reset};

/// The CH32V003's description, as the crate's files give it.
fn description() -> Chip {
    microsim_ch32::CHIPS[0]().unwrap()
}

/// WCH's SVD, which `CH32V003_SVD` names. It comes without a licence that lets
/// it be kept here.
fn svd() -> microsim_svd::Device {
    let path = std::env::var_os("CH32V003_SVD")
        .expect("CH32V003_SVD names CH32V003xx.svd, which comes with WCH's SDK");
    let path = Path::new(&path);
    let xml = std::fs::read_to_string(path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    microsim_svd::parse(&xml).unwrap()
}

/// The manual's name for a peripheral, where the SVD's differs.
fn svd_name(name: &str) -> &str {
    match name {
        "EXTEND" => "EXTEN",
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
            // Bits outside the SVD's mask are reserved, and it says nothing of
            // them.
            let same = our_reset.value & their_reset.defined == their_reset.value
                && our_reset.defined & their_reset.defined == their_reset.defined;
            if !same {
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
    // They have no registers that the manual describes, or are the core's.
    "DBG: only in the SVD",
    "ESIG: only in the SVD",
    "PFIC: only in the SVD",
    // RM sections 9.3.2 and 9.3.7.
    "ADC1.CTLR1: reset 0x02000000/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "ADC1.WDHTR: reset 0x000003FF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // QingKeV2_Processor_Manual V1.3 table 6-6.
    "DM: not in the SVD",
    // RM table 17-1, which has no EXTEN_KR.
    "EXTEN.CTR: reset 0x00000400/0xFFFFFFFF, SVD 0x00000040/0xFFFFFFFF",
    "EXTEN: SVD has EXTEND_KR at 0x4",
    // RM table 6-2: lines 8 and 9 of EXTI are what PWR's vectors are for.
    "EXTI: interrupts [17, 20, 21], SVD [20]",
    // RM section 6.5.1.6: undefined.
    "EXTI.INTFR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    // RM section 16.3: undefined, or loaded from the option bytes.
    "FLASH.KEYR: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    "FLASH.OBKEYR: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    "FLASH.ADDR: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    "FLASH.OBR: reset 0x00000000/0xF0000000, SVD 0x03FFFFFE/0xFFFFFFFF",
    "FLASH.WPR: reset 0x00000000/0x00000000, SVD 0xFFFFFFFF/0xFFFFFFFF",
    "FLASH.MODEKEYR: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    "FLASH.BOOT_MODEKEYR: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    // RM section 7.3.1.2: the levels at the pins.
    "GPIOA.INDR: reset 0x00000000/0xFFFFFF00, SVD 0x00000000/0xFFFFFFFF",
    "GPIOC.INDR: reset 0x00000000/0xFFFFFF00, SVD 0x00000000/0xFFFFFFFF",
    "GPIOD.INDR: reset 0x00000000/0xFFFFFF00, SVD 0x00000000/0xFFFFFFFF",
    "PWR: interrupts [], SVD [17, 21]",
    // RM section 3.4.1: HSICAL differs from chip to chip.
    "RCC.CTLR: reset 0x00000083/0xFFFF00FF, SVD 0x00000083/0xFFFFFFFF",
    // RM section 3.4.2.
    "RCC.CFGR0: reset 0x00000020/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // RM sections 10.4.12 and 11.4.12.
    "TIM1.ATRLR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM2.ATRLR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // RM section 12.10.2: undefined.
    "USART1.DATAR: reset 0x00000000/0xFFFFFF00, SVD 0x00000000/0xFFFFFFFF",
];

#[test]
#[ignore = "needs WCH's SVD, named by CH32V003_SVD"]
fn the_description_differs_from_the_svd_only_where_the_manual_says_so() {
    assert_eq!(differences(&description(), &svd()), DIFFERENCES);
}

/// What is unchecked, and why: no document settles it.
#[test]
fn what_is_unchecked_is_known() {
    let unchecked: [&str; 0] = [];
    assert_eq!(description().unchecked(), unchecked);
}
