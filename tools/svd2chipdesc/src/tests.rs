//! Drafting, on its parts and on ST's SVDs for the STM32C0 from the
//! `resources` submodule.

use std::path::Path;

use super::*;

/// One of ST's C0 SVDs, such as `"STM32C031"`. Panics, saying how to fetch
/// it, if the submodule is missing: a test that skips would pass without
/// checking anything.
fn st(name: &str) -> Device {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../resources/stm/stm32c0/svd")
        .join(format!("{name}.svd"));
    let xml = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
            path.display()
        )
    });
    microsim_svd::parse(&xml).unwrap()
}

/// The draft of the C031, loaded as Microsim would load it.
fn c031() -> (Draft, microsim_desc::Chip) {
    let draft = draft(&st("STM32C031"), "ST's STM32C031.svd").unwrap();
    let file = |name: &str| &draft.files.iter().find(|(n, _)| n == name).unwrap().1[..];
    let kinds: Vec<(&str, &str)> = draft
        .files
        .iter()
        .filter(|(name, _)| name != "family.toml" && name != "stm32c031.toml")
        .map(|(name, text)| (name.strip_suffix(".toml").unwrap(), &text[..]))
        .collect();
    let chip = microsim_desc::load(file("family.toml"), &kinds, file("stm32c031.toml")).unwrap();
    (draft, chip)
}

#[test]
fn the_draft_of_the_c031_loads() {
    let (_, chip) = c031();
    assert_eq!(chip.name, "STM32C031");
    assert_eq!(chip.peripherals.len(), 27);
}

#[test]
fn nothing_in_a_draft_is_checked() {
    let (_, chip) = c031();
    let unchecked = chip.unchecked();
    assert_eq!(unchecked[0], "core");
    for peripheral in &chip.peripherals {
        assert!(unchecked.contains(&format!("peripheral {}", peripheral.name)));
    }
}

#[test]
fn peripherals_of_a_group_with_one_layout_share_a_kind() {
    let (_, chip) = c031();
    let usart2 = chip.peripheral("USART2").unwrap();
    assert_eq!(usart2.kind, "usart");
    assert_eq!(usart2.base, Some(0x4000_4400));
    assert_eq!(usart2.interrupts[0].number, 28);
    let ports: Vec<_> =
        chip.peripherals.iter().filter(|p| p.kind == "gpio").map(|p| &p.name[..]).collect();
    assert_eq!(ports, ["GPIOA", "GPIOB", "GPIOC", "GPIOD", "GPIOF"]);
}

#[test]
fn a_group_with_several_layouts_becomes_a_kind_for_each_and_says_so() {
    let (draft, chip) = c031();
    let timers: Vec<_> = ["TIM1", "TIM3", "TIM14", "TIM16", "TIM17"]
        .map(|name| chip.peripheral(name).unwrap().kind.clone())
        .to_vec();
    assert_eq!(timers, ["tim1", "tim3", "tim14", "tim16", "tim16"]);
    assert!(
        draft
            .notes
            .iter()
            .any(|note| note.starts_with("group TIM") && note.contains("tim16 (TIM16, TIM17)")),
        "{:?}",
        draft.notes
    );
}

#[test]
fn alternate_views_become_one_register_and_say_so() {
    let (draft, chip) = c031();
    let usart = chip.peripheral("USART1").unwrap();
    let at_zero: Vec<_> =
        usart.registers.iter().filter(|r| r.address == 0x4001_3800).map(|r| &r.name[..]).collect();
    assert_eq!(at_zero, ["CR1"]);
    assert!(
        draft
            .notes
            .contains(&"USART1's CR1 stands for the alternate views USART_CR1_disabled".to_owned())
    );
}

#[test]
fn every_svd_of_the_c0_pack_drafts() {
    for name in ["STM32C011", "STM32C031", "STM32C051", "STM32C071", "STM32C091", "STM32C092"] {
        draft(&st(name), name).unwrap_or_else(|error| panic!("{name}: {error}"));
    }
}

#[test]
fn register_names_lose_the_peripherals_or_the_groups_name() {
    assert_eq!(strip_prefix("GPIOA_MODER", "GPIOA", "GPIO"), "MODER");
    assert_eq!(strip_prefix("USART_CR1", "USART2", "USART"), "CR1");
    assert_eq!(strip_prefix("CR1", "USART2", "USART"), "CR1");
    assert_eq!(strip_prefix("USART_", "USART2", "USART"), "USART_");
}

#[test]
fn alternate_views_go_by_their_common_name() {
    let names = |names: &[&str]| names.iter().map(ToString::to_string).collect::<Vec<_>>();
    assert_eq!(common_name(&names(&["CR1_enabled", "CR1_disabled"])), "CR1");
    assert_eq!(common_name(&names(&["CNT", "CNT_alternate"])), "CNT");
    assert_eq!(common_name(&names(&["CCMR1_input", "CCMR1_output"])), "CCMR1");
    assert_eq!(common_name(&names(&["CHSELR_MOD0", "CHSELR_MOD1"])), "CHSELR");
    assert_eq!(common_name(&names(&["SR", "ISR"])), "SR");
}

#[test]
fn a_reset_value_claims_only_what_the_mask_covers() {
    assert_eq!(reset(0x0080_00C0, 0xF0FF_FFFF, 32), "\"0x0X80_00C0\"");
    assert_eq!(
        reset(0x0000_1234, 0xFFC0_FFC0, 32),
        "\"0b0000_0000_00XX_XXXX_0001_0010_00XX_XXXX\""
    );
    assert_eq!(reset(0xEBFF_FFFF, 0xFFFF_FFFF, 32), "0xEBFF_FFFF");
    assert_eq!(reset(0x20, 0xFF, 8), "0x20");
    assert_eq!(reset(0, 0, 16), "\"0xXXXX\"");
}

#[test]
fn numbers_are_written_in_groups_of_four_digits() {
    assert_eq!(hex(0x4000_4400, 8), "0x4000_4400");
    assert_eq!(hex(0x1C, 2), "0x1C");
    assert_eq!(hex(0x400, 1), "0x400");
    assert_eq!(hex(0x1_0000, 1), "0x1_0000");
}

#[test]
fn keys_are_quoted_only_where_toml_needs_it() {
    assert_eq!(key("CR1"), "CR1");
    assert_eq!(key("EXTI0_1"), "EXTI0_1");
    assert_eq!(key("UCSR{n}A"), "\"UCSR{n}A\"");
}

#[test]
fn the_most_common_value_wins_and_the_first_on_a_tie() {
    assert_eq!(most_common([32, 16, 16].into_iter()), Some(16));
    assert_eq!(most_common([32, 16].into_iter()), Some(32));
    assert_eq!(most_common(std::iter::empty()), None);
}

/// ST's C091 SVD lists no interrupt for USART4. The draft cannot make one up.
#[test]
fn a_peripheral_without_its_kinds_interrupts_is_noted() {
    let draft = draft(&st("STM32C091"), "STM32C091").unwrap();
    assert!(
        draft.notes.contains(
            &"USART4 lists no interrupt \"global\", which others of its kind have: \
              the draft does not load until it is numbered from the manual"
                .to_owned()
        ),
        "{:?}",
        draft.notes
    );
}

/// An SVD whose UART0 and UARTE0 share a base address, as Nordic's do, and
/// whose TIM1 has two interrupts, as ST's do.
const SHARED: &str = r#"<device>
  <name>SHARED</name>
  <addressUnitBits>8</addressUnitBits>
  <width>32</width>
  <peripherals>
    <peripheral><name>UART0</name><baseAddress>0x40002000</baseAddress>
      <interrupt><name>UART0_UARTE0</name><value>2</value></interrupt></peripheral>
    <peripheral><name>UARTE0</name><baseAddress>0x40002000</baseAddress>
      <interrupt><name>UART0_UARTE0</name><value>2</value></interrupt></peripheral>
    <peripheral><name>TIM1</name><baseAddress>0x40003000</baseAddress>
      <interrupt><name>TIM1_BRK</name><value>3</value></interrupt>
      <interrupt><name>TIM1_UARTE0</name><value>4</value></interrupt></peripheral>
  </peripherals>
</device>"#;

#[test]
fn an_interrupt_named_after_all_that_share_it_is_the_global_one() {
    let device = microsim_svd::parse(SHARED).unwrap();
    let names = |peripheral: &str| -> Vec<String> {
        let svd = device.peripheral(peripheral).unwrap();
        svd.interrupts.iter().map(|i| interrupt_name(&i.name, svd, &device)).collect()
    };
    assert_eq!(names("UART0"), ["global"]);
    assert_eq!(names("UARTE0"), ["global"]);
    assert_eq!(names("TIM1"), ["BRK", "UARTE0"]);
}
