//! What the parser makes of ST's SVDs for the STM32C0, from ST's pack
//! STMicroelectronics.stm32c0xx_dfp 1.2.0 in the `resources` submodule.
//!
//! These check the parser against real files, not the files against the
//! hardware: where ST's description is wrong, the patches of the crates that
//! use it correct it.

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
    parse(&xml).unwrap_or_else(|error| panic!("{}: {error}", path.display()))
}

#[test]
fn every_svd_of_the_c0_pack_is_read() {
    for name in ["STM32C011", "STM32C031", "STM32C051", "STM32C071", "STM32C091", "STM32C092"] {
        let device = st(name);
        assert_eq!(device.name, name);
        assert!(device.cpu.is_some(), "{name}");
        assert!(device.peripherals.iter().all(|p| !p.registers.is_empty()), "{name}");
    }
}

#[test]
fn the_c031s_usart2_has_usart1s_registers_and_its_own_interrupt() {
    let device = st("STM32C031");
    let usart1 = device.peripheral("USART1").unwrap();
    let usart2 = device.peripheral("USART2").unwrap();
    assert_eq!(usart2.derived_from.as_deref(), Some("USART1"));
    assert_eq!(usart2.base_address, 0x4000_4400);
    assert_eq!(usart2.registers, usart1.registers);
    assert_eq!(usart2.interrupts, [Interrupt { name: "USART2".into(), value: 28 }]);
}

#[test]
fn the_c031s_registers_have_their_offsets_and_reset_values() {
    let device = st("STM32C031");
    let gpio = device.peripheral("GPIOA").unwrap();
    assert_eq!(gpio.base_address, 0x5000_0000);
    let moder = gpio.register("GPIOA_MODER").unwrap();
    assert_eq!((moder.offset, moder.size, moder.reset_value), (0, 32, 0xEBFF_FFFF));
    let odr = gpio.register("GPIOA_ODR").unwrap();
    assert_eq!((odr.offset, odr.reset_mask), (0x14, 0xFFFF_FFFF));
}

#[test]
fn the_c031s_alternate_views_of_a_register_share_its_offset() {
    let device = st("STM32C031");
    let usart = device.peripheral("USART1").unwrap();
    let disabled = usart
        .registers
        .iter()
        .find(|register| register.alternate_register.as_deref() == Some("USART_CR1_enabled"))
        .unwrap();
    assert_eq!(disabled.offset, usart.register("USART_CR1_enabled").unwrap().offset);
}

/// ST's C091 SVD gives no reset value for ADC_CCR, so the device's applies.
#[test]
fn the_c091s_registers_without_a_reset_value_take_the_devices() {
    let device = st("STM32C091");
    let ccr = device.peripheral("ADC").unwrap().register("ADC_CCR").unwrap();
    assert_eq!((ccr.reset_value, ccr.reset_mask), (0, 0xFFFF_FFFF));
}

/// ST's C091 SVD derives USART4 from USART1 and lists no interrupt for it.
/// Inheriting would give it USART1's.
#[test]
fn the_c091s_usart4_does_not_take_usart1s_interrupt() {
    let device = st("STM32C091");
    let usart4 = device.peripheral("USART4").unwrap();
    assert_eq!(usart4.derived_from.as_deref(), Some("USART1"));
    assert_eq!(usart4.interrupts, []);
}
