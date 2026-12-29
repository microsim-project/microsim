//! Alternate function remapping: the rules, and the pins of an STM8S103F3
//! and an STM8S105 with AFR bits set in OPT2, as a programmer writes them.

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, PeripheralFault};
use microsim_loader::ihex_parse;

use super::Remap;
use crate::chip::{Config, Standalone};
use crate::halt::tests::{in_chip, in_u1, named};
use crate::{Description, stm8s103, stm8s105, stm8s207};

/// OPT2 and NOPT2. DS6120 rev 15 table 11.
const OPT2: u32 = 0x4803;
const NOPT2: u32 = 0x4804;

/// What the pad `name` of `device` carries with the AFR bits `afr`.
fn carried(device: &Description, name: &str, afr: u8) -> Vec<String> {
    let remap = Remap::new(&device.pads);
    let pad = device.pads.iter().find(|pad| pad.name == name).unwrap();
    let functions = remap.functions(pad).filter(|&(_, when)| when.holds(afr));
    functions.map(|(function, _)| function.to_owned()).collect()
}

/// DS6120 rev 15 table 14: on the STM8S103F3, AFR1 makes PA3's alternate
/// function SPI_NSS and PD2's TIM2_CH3, which is PA3's by default (table 6).
/// Section 5.3: "When the remapping option is active, the default alternate
/// function is no longer available", and table 6, note 3: "if the same
/// alternate function is shown twice, it indicates an exclusive choice not a
/// duplication of the function". The external interrupts stay, as
/// "Alternate function remapping does not effect GPIO capabilities".
#[test]
fn an_afr_bit_moves_a_function_to_its_remapped_pad() {
    let device = stm8s103::device();
    assert_eq!(carried(device, "PA3", 0), ["TIM2.CH3", "EXTI.PA"]);
    assert_eq!(carried(device, "PD2", 0), ["ADC1.AIN3", "EXTI.PD"]);
    assert_eq!(carried(device, "PA3", 1 << 1), ["EXTI.PA", "SPI.NSS"]);
    assert_eq!(carried(device, "PD2", 1 << 1), ["EXTI.PD", "TIM2.CH3"]);
    assert_eq!(carried(device, "PC5", 1 << 1), ["SPI.SCK", "EXTI.PC"], "AFR1 leaves PC5 be");
}

/// DS5839 rev 13 table 6: on the STM8S207 in LQFP80, TIM1_ETR is PH4's, and
/// PB3's with AFR5 (table 13). As the same function is shown twice, AFR5
/// moves it from PH4 to PB3, so that one pin carries it at a time.
// TODO: check on hardware whether PH4 keeps TIM1_ETR with AFR5 set, which
// the datasheet does not say.
#[test]
fn afr5_moves_the_stm8s207s_tim1_etr_from_ph4_to_pb3() {
    let device = stm8s207::part("STM8S207MBT").unwrap();
    let etr = |name, afr| carried(&device, name, afr).contains(&"TIM1.ETR".to_owned());
    assert_eq!((etr("PH4", 0), etr("PB3", 0)), (true, false));
    assert_eq!((etr("PH4", 1 << 5), etr("PB3", 1 << 5)), (false, true));
}

/// DS6120 rev 15 table 14 reserves AFR2, AFR5 and AFR6 on the STM8S103F3,
/// and AFR3 remaps TLI, which is not modelled.
#[test]
fn a_reserved_afr_bit_or_one_for_tli_faults() {
    let remap = Remap::new(&stm8s103::device().pads);
    let reserved =
        Err(PeripheralFault::Undefined { what: "an AFR bit of OPT2 that the datasheet reserves" });
    for bit in [2, 5, 6] {
        assert_eq!(remap.check(1 << bit), reserved, "AFR{bit}");
    }
    let tli = Err(PeripheralFault::Unmodelled { what: "remapping TLI with an AFR bit of OPT2" });
    assert_eq!(remap.check(1 << 3), tli);
    assert_eq!(remap.check(1 << 7 | 1 << 4), Ok(()), "PC3 and PC4, and PB4 and PB5");
}

/// DS5855 rev 16 table 13, note 1: "Do not use more than one remapping
/// option in the same port." AFR5 and AFR6 both remap pads of port B, AFR0
/// and AFR1 of port D. AFR4 remaps PD7 and AFR5 port B, which may go
/// together.
#[test]
fn two_afr_bits_that_remap_one_port_fault() {
    let remap = Remap::new(&stm8s105::device().pads);
    let one_port = Err(PeripheralFault::Undefined {
        what: "two AFR bits of OPT2 that remap pads of one port, which the datasheets forbid",
    });
    assert_eq!(remap.check(1 << 5 | 1 << 6), one_port);
    assert_eq!(remap.check(1 << 0 | 1 << 1), one_port);
    assert_eq!(remap.check(1 << 4 | 1 << 5), Ok(()));
}

/// A chip of `device` running `hex`, with OPT2 `afr` and NOPT2 its
/// complement, as a programmer writes them.
fn chip_with_afr(device: &'static Description, hex: &str, afr: u8) -> Standalone {
    let config = Config::new(device).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    mcu.write(OPT2, Size::Byte, afr.into()).unwrap();
    mcu.write(NOPT2, Size::Byte, (!afr).into()).unwrap();
    mcu
}

fn level(mcu: &Standalone, pin: &str) -> Level {
    mcu.nets().level(mcu.pad(pin).unwrap())
}

/// Forces TIM2's channel 3 inactive, low: OC3M = 100 in TIM2_CCMR3, with
/// CC3E set in TIM2_CCER2.
///
/// RM0016 rev 14 sections 18.6.10 and 18.6.12, with the OCxM modes in section
/// 17.7.9, to which section 18.6.10 refers. DS6120 rev 15 table 8 has the
/// addresses.
const CH3_LOW: &str = stm8_asm!(
    "
        mov 0x5309, #0x40   ; TIM2_CCMR3: forced inactive
        mov 0x530B, #0x01   ; TIM2_CCER2: CC3E
        jra .
    "
);

/// DS6120 rev 15 table 6: TIM2_CH3 is on PA3 as shipped, and table 14: AFR1
/// moves it to PD2.
#[test]
fn afr1_moves_tim2s_channel_3_from_pa3_to_pd2() {
    let mut shipped = chip_with_afr(stm8s103::device(), CH3_LOW, 0);
    shipped.advance_to(Time::from_us(100)).unwrap();
    assert_eq!((level(&shipped, "PA3"), level(&shipped, "PD2")), (Level::Low, Level::Floating));
    let mut remapped = chip_with_afr(stm8s103::device(), CH3_LOW, 1 << 1);
    remapped.advance_to(Time::from_us(100)).unwrap();
    assert_eq!((level(&remapped, "PA3"), level(&remapped, "PD2")), (Level::Floating, Level::Low));
}

/// DS6120 rev 15 table 14: AFR0 makes PC5 to PC7 TIM2_CH1, TIM1_CH1 and
/// TIM1_CH2, which leaves the SPI's SCK, MOSI and MISO on no pin, and AFR4
/// makes PB4 and PB5 ADC_ETR and TIM1_BKIN, which leaves the I2C's SCL and
/// SDA on none. Section 5.3: "the default alternate function is no longer
/// available". Enabling either is not modelled.
#[test]
fn enabling_a_peripheral_that_afr_bits_leave_on_no_pin_faults() {
    let spi = stm8_asm!("mov 0x5200, #0x40\n jra .");
    let mut mcu = chip_with_afr(stm8s103::device(), spi, 1 << 0);
    let what = "the SPI enabled with SPI_SCK, SPI_MOSI or SPI_MISO on no pin, as the AFR bits \
                of OPT2 have it";
    let fault = PeripheralFault::Unmodelled { what };
    let fault = ComponentFault::Peripheral { peripheral: "SPI".into(), fault };
    assert_eq!(mcu.advance_to(Time::from_us(100)), Err(in_u1(fault)));
    let i2c = stm8_asm!("mov 0x5212, #2\n mov 0x5210, #0x01\n jra .");
    let mut mcu = chip_with_afr(stm8s103::device(), i2c, 1 << 4);
    let what = "the I2C enabled with I2C_SCL or I2C_SDA on no pin, as the AFR bits of OPT2 have it";
    let fault = PeripheralFault::Unmodelled { what };
    let fault = ComponentFault::Peripheral { peripheral: "I2C".into(), fault };
    assert_eq!(mcu.advance_to(Time::from_us(100)), Err(in_u1(fault)));
}

/// Sets up the I2C in standard mode at 2 MHz, sets PE, and sends a START.
/// RM0016 rev 14 section 21.4.2.
const START: &str = stm8_asm!(
    "
        mov 0x5212, #2      ; I2C_FREQR
        mov 0x521B, #10     ; I2C_CCRL
        mov 0x521D, #3      ; I2C_TRISER
        mov 0x5210, #0x01   ; I2C_CR1: PE
        mov 0x5211, #0x01   ; I2C_CR2: START
        jra .
    "
);

/// DS5855 rev 16 table 13: AFR6 makes PB5 I2C_SDA and PB4 I2C_SCL, which
/// are PE2's and PE1's as shipped (table 5). A START pulls SDA low on PB5,
/// and leaves PE2 alone.
#[test]
fn afr6_moves_the_stm8s105s_i2c_to_pb4_and_pb5() {
    let mut mcu = chip_with_afr(stm8s105::device(), START, 1 << 6);
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    for pin in ["PB4", "PB5", "PE1", "PE2"] {
        let net = mcu.pad(pin).unwrap();
        let driver = mcu.sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
        mcu.sim.drive(driver, Drive::PullUp);
    }
    mcu.advance_to(Time::from_us(100)).unwrap();
    assert_eq!(level(&mcu, "PB5"), Level::Low, "START");
    assert_eq!(level(&mcu, "PE2"), Level::High);
}

/// The STM8S105 and STM8S207 in 32-pin packages, which have PB4 and PB5 but
/// neither PE1 nor PE2. DS5855 rev 16 table 5 and DS5839 rev 13 table 6.
fn parts_in_32_pins() -> [&'static Description; 4] {
    [
        stm8s105::part("STM8S105K4T"),
        stm8s105::part("STM8S105K6U"),
        stm8s105::part("STM8S105K6B"),
        stm8s207::part("STM8S207K8T"),
    ]
    .map(|part| &*Box::leak(Box::new(part.unwrap())))
}

/// DS5855 rev 16 table 13 and DS5839 rev 13 table 13: AFR6 makes PB5
/// I2C_SDA and PB4 I2C_SCL, the only pins that carry them in 32-pin
/// packages.
#[test]
fn afr6_gives_the_i2c_pins_in_a_32_pin_package() {
    for device in parts_in_32_pins() {
        let mut mcu = chip_with_afr(device, START, 1 << 6);
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        for pin in ["PB4", "PB5"] {
            let net = mcu.pad(pin).unwrap();
            let driver = mcu.sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
            mcu.sim.drive(driver, Drive::PullUp);
        }
        mcu.advance_to(Time::from_us(100)).unwrap();
        assert_eq!(level(&mcu, "PB5"), Level::Low, "START");
    }
}

/// Without AFR6, the I2C of a 32-pin package is on no pin (DS5855 rev 16
/// table 5). Enabling it is not modelled.
#[test]
fn enabling_the_i2c_of_a_32_pin_package_without_afr6_faults() {
    for device in parts_in_32_pins() {
        let mut mcu = chip_with_afr(device, START, 0);
        let what =
            "the I2C enabled with I2C_SCL or I2C_SDA on no pin, as the AFR bits of OPT2 have it";
        let fault = in_chip(&device.name, named("I2C", PeripheralFault::Unmodelled { what }));
        assert_eq!(mcu.advance_to(Time::from_us(100)), Err(fault));
    }
}

/// Without AFR6, PB4 and PB5 are not the I2C's, so that a low level there
/// is no transfer: BUSY in I2C_SR3 stays clear. RM0016 rev 14 section 21.7.9
/// has it set by "SDA or SCL low".
#[test]
fn port_b_does_not_make_the_i2c_busy_without_afr6() {
    for device in parts_in_32_pins() {
        for (afr, busy) in [(0, 0), (1 << 6, 1 << 1)] {
            let mut mcu = chip_with_afr(device, stm8_asm!("jra ."), afr);
            let net = mcu.pad("PB5").unwrap();
            let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
            let driver = bench.driver_add(net, Electrical::PLACEHOLDER);
            mcu.sim.drive(driver, Drive::Low);
            mcu.advance_to(Time::from_us(100)).unwrap();
            assert_eq!(mcu.read(0x5219, Size::Byte).unwrap(), busy, "AFR bits {afr:#04x}");
        }
    }
}

/// OPT2 and NOPT2 have to be complementary, as every option byte and its
/// complement (DS6120 rev 15 section 8), or RM0016 rev 14 section 8.3.6 has
/// an EMC reset. DS6120 rev 15 table 14, note 2: "It is forbidden to enable
/// both AFR1 and AFR0."
#[test]
fn afr_bits_that_cannot_be_loaded_fault_at_reset() {
    let program = stm8_asm!("jra .");
    let mut mcu = chip_with_afr(stm8s103::device(), program, 1 << 1 | 1 << 0);
    let forbidden = "option bits that the datasheet forbids setting together";
    assert_eq!(
        mcu.advance_to(Time::from_us(100)),
        Err(in_u1(named("FLASH", PeripheralFault::Undefined { what: forbidden })))
    );
    let mut mcu = chip_with_afr(stm8s103::device(), program, 1 << 1);
    mcu.write(NOPT2, Size::Byte, 0xFF).unwrap();
    let what = "an option byte and its complement not complementary, which RM0016 rev 14 section \
                8.3.6 says causes an EMC reset";
    let fault = PeripheralFault::Unmodelled { what };
    let fault = ComponentFault::Peripheral { peripheral: "FLASH".into(), fault };
    assert_eq!(mcu.advance_to(Time::from_us(100)), Err(in_u1(fault)));
}

/// DS6120 rev 15 table 14: AFR4 makes PB5 TIM1_BKIN, which the STM8S103F3
/// has on no pin as shipped (table 6). Enabling the break with BKE then
/// takes PB5, here pulled up, which is no break with BKP clear (RM0016 rev
/// 14 section 17.7.30).
#[test]
fn afr4_gives_tim1s_break_input_pb5() {
    let program = stm8_asm!("mov 0x526D, #0x10\n jra .");
    let mut shipped = chip_with_afr(stm8s103::device(), program, 0);
    let what = "TIM1's break input without a pin";
    assert_eq!(
        shipped.advance_to(Time::from_us(100)),
        Err(in_u1(named("TIM1", PeripheralFault::Unmodelled { what })))
    );
    let mut remapped = chip_with_afr(stm8s103::device(), program, 1 << 4);
    let net = remapped.pad("PB5").unwrap();
    let driver = remapped
        .sim
        .component_build("bench", None)
        .on(remapped.rails)
        .driver_add(net, Electrical::PLACEHOLDER);
    remapped.sim.drive(driver, Drive::PullUp);
    assert_eq!(remapped.advance_to(Time::from_us(100)), Ok(Stop::Deadline));
}
