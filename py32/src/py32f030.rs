//! The PY32F030, built from its description in `chips/f0`.

use std::sync::OnceLock;

pub use crate::{Config, Mcu, Param, Standalone, Stop};
use crate::{Description, Error, f0};

/// The part that [`device`] is: the PY32F030 with 64 KiB of flash and 8 KiB
/// of RAM in an LQFP32, whose pins carry every pad.
pub const PART: &str = "PY32F030K28T6";

/// A part of the PY32F030, such as `"PY32F030F18P6"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(f0::FAMILY, &f0::py32f030()?, name)
}

/// The PY32F030 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests {
    use microsim_core::peripheral::Size;
    use microsim_core::sim::Time;
    use microsim_core::units::Frequency;
    use microsim_desc::Limits;

    use super::*;

    /// Every part in the description builds into a chip.
    #[test]
    fn every_part_can_be_built() {
        for listed in f0::py32f030().unwrap().parts {
            let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
            let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
            assert!(built.is_ok(), "{}", listed.name);
        }
    }

    /// Datasheet V1.8 table 1-1: 64, 48, 32 and 16 Kbytes of flash with 8, 6,
    /// 4 and 2 Kbytes of SRAM. Table 1-2: K46U6-E has 32 and 8. Table 4-1:
    /// flash is at 0x0800_0000 and SRAM at 0x2000_0000.
    #[test]
    fn a_part_has_the_flash_and_the_sram_of_its_size() {
        for (name, flash, ram) in [
            ("PY32F030K28T6", 64, 8),
            ("PY32F030K27T6", 48, 6),
            ("PY32F030K26T6", 32, 4),
            ("PY32F030K24T6", 16, 2),
            ("PY32F030K46U6-E", 32, 8),
        ] {
            let part = part(name).unwrap();
            let expected = ((0x0800_0000, flash << 10), (0x2000_0000, ram << 10));
            assert_eq!((part.flash, part.ram), expected, "{name}");
        }
    }

    /// Datasheet V1.8 table 3-4: on the TSSOP20, pinout 1 has PA11 and no PA0,
    /// and pinout 2 PA0 and no PA11.
    #[test]
    fn a_part_has_only_the_pins_of_its_pinout() {
        let (first, second) = (part("PY32F030F18P6").unwrap(), part("PY32F030F28P6").unwrap());
        let has = |part: &Description, pad: &str| part.pins.iter().any(|pin| pin == pad);
        assert!(has(&first, "PA11") && !has(&first, "PA0"));
        assert!(!has(&second, "PA11") && has(&second, "PA0"));
    }

    /// Datasheet V1.8 table 3-4 and figure 3-15: pinout 4 of the TSSOP20 has
    /// PA5 and PB4 on pin 13, and PA0 and PF3 on pin 17.
    #[test]
    fn pads_that_share_a_pin_are_on_one_net() {
        let part: &'static Description = Box::leak(Box::new(part("PY32F030F46P6").unwrap()));
        assert_eq!(part.bonds, [["PA5", "PB4"], ["PF3", "PA0"]]);
    }

    /// Datasheet V1.8 table 5-4: 1.7 V to 5.5 V for the x6 version, and 2.0 V
    /// to 5.5 V for the x7.
    #[test]
    fn the_parts_for_105_degrees_need_2_v() {
        let vcc = |name: &str| {
            let supplies = part(name).unwrap().supplies;
            format!("{:?}", supplies.iter().find_map(|pin| pin.range).expect("VCC has a range"))
        };
        assert_ne!(vcc("PY32F030K28T6"), vcc("PY32F030K28T7"));
    }

    /// Datasheet V1.8 table 3-2: pin PF2-NRST. Reference manual V1.6 section
    /// 4.4.1: the production value of the user options is 0x0155_BEAA, whose
    /// lower half has NRST_MODE, bit 14, at 0, and IWDG_SW, bit 12, at 1.
    #[test]
    fn pf2_is_the_reset_pin_as_shipped_and_the_watchdog_is_software_started() {
        assert_eq!(device().nrst.as_deref(), Some("PF2"));
        let config = Config::new(device());
        assert_eq!(config.option_value("NRST_MODE"), 0);
        assert_eq!(config.option_value("IWDG_SW"), 1);
        assert_eq!(config.option_value("RDP"), 0xAA);
    }

    /// Datasheet V1.8 table 3-2: OSC_IN and OSC_OUT are on PF0 and PF1, the
    /// LSE's on PA10 and PA9.
    #[test]
    fn the_crystals_are_on_their_pins() {
        let pads = |pads: &Option<[String; 2]>| pads.clone().unwrap();
        assert_eq!(pads(&device().hse_pins), ["PF0", "PF1"]);
        assert_eq!(pads(&device().lse_pins), ["PA10", "PA9"]);
    }

    /// Datasheet V1.8 table 5-6: the reset time tRSTTEMPO is 4.0 ms typical
    /// and 7.5 ms at most.
    #[test]
    fn the_reset_time_is_4_ms_typical_and_7_5_ms_at_most() {
        let (typical, maximum) = (Some(Time::from_us(4000)), Some(Time::from_us(7500)));
        let expected = Limits { minimum: None, typical, maximum };
        assert_eq!(device().temporization, expected);
    }

    /// Datasheet V1.8 table 5-16: fLSI is within 3% of 32.768 kHz at 25 °C, and
    /// drifts by up to 20% over temperature. tStab(LSI) is 150 µs typical.
    #[test]
    fn the_lsi_is_as_table_5_16_has_it() {
        let hz = |hz| Some(Frequency::from_hz(hz));
        let expected = Limits { minimum: hz(25_428), typical: hz(32_768), maximum: hz(40_501) };
        assert_eq!(device().lsi_frequency, expected);
        let typical = Some(Time::from_us(150));
        assert_eq!(device().lsi_start_up, Limits { minimum: None, typical, maximum: None });
    }

    /// Datasheet V1.8 section 2.4: "After the CPU starts, the default system
    /// clock frequency is HSI 8 MHz".
    #[test]
    fn the_core_starts_at_8_mhz() {
        assert_eq!(device().reset_hz, 8_000_000);
    }

    /// Reference Manual V1.6 section 4.3, and the same section of the
    /// PY32F003's V1.5 and the PY32F002A's V1.4: 16 bytes, which "can also be
    /// read in different ways such as single byte/half word/word".
    #[test]
    fn the_unique_id_is_as_the_test_chose_it() {
        let id: Vec<u8> = (1..=16).collect();
        for device in [device(), crate::py32f003::device(), crate::py32f002a::device()] {
            let config = Config::new(device).unique_id(&id).unwrap();
            let mut mcu = Standalone::new(config).unwrap();
            let words = [0, 4, 8, 12].map(|at| mcu.read(0x1FFF_0E00 + at, Size::Word).unwrap());
            assert_eq!(words, [0x0403_0201, 0x0807_0605, 0x0C0B_0A09, 0x100F_0E0D]);
            assert_eq!(mcu.read(0x1FFF_0E06, Size::Half), Ok(0x0807));
            assert_eq!(mcu.read(0x1FFF_0E0F, Size::Byte), Ok(16));
            // Section 4.1 gives it 128 bytes, but no document says what the
            // others hold.
            assert!(mcu.read(0x1FFF_0E10, Size::Word).is_err());
        }
        let why = Config::new(device()).unique_id(&[0; 12]).unwrap_err();
        assert_eq!(why.to_string(), "the unique ID of the PY32F030K28T6 has 16 bytes, not 12");
    }

    /// Reference Manual V1.6 section 4.3: the lot's number in ASCII in bytes 0
    /// to 3 and 5 to 7, and 0x78 in byte 12.
    #[test]
    fn without_a_choice_the_unique_id_has_the_form_that_the_manual_gives() {
        let mut mcu = Standalone::new(device()).unwrap();
        let mut byte = |at: u32| mcu.read(0x1FFF_0E00 + at, Size::Byte).unwrap() as u8;
        let lot = [0, 1, 2, 3, 5, 6, 7].map(&mut byte);
        assert!(lot.iter().all(u8::is_ascii_alphanumeric), "{lot:?}");
        assert_eq!(byte(12), 0x78);
    }
}
