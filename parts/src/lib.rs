//! Models of real parts that sit on a board around a chip, written from
//! their datasheets.
//!
//! A part is held to its datasheet. What firmware does that the datasheet
//! forbids, such as missing a setup time, is a
//! [`Finding`](microsim_core::Finding). What the model does not cover stops
//! the run with a [`Fault`](microsim_core::Fault) that names it. The
//! documentation and tests of each part cite the document they follow.
//!
//! Parts are written as `async` tasks on pins, with
//! [`microsim_core`]'s [`In`](microsim_core::pin::In) and
//! [`Out`](microsim_core::pin::Out). They are grouped by what they are for,
//! each group behind a feature of its name:
//!
//! | Group        | Parts                                                                   |
//! |--------------|-------------------------------------------------------------------------|
//! | [`audio`]    | [`audio::mp34dt05a`]: PDM microphone. [`audio::pcm5102a`]: I²S DAC       |
//! | [`clock`]    | [`clock::oscillator`]: a clock from outside                             |
//! | [`discrete`] | [`discrete::ssm3j372r`]: P-channel MOSFET                               |
//! | [`display`]  | [`display::nhd_480272ef`]: TFT panel of 480 × 272 with an RGB bus        |
//! | [`logic`]    | 74-series and 4000-series logic chips, such as [`logic::hc595`]         |
//! | [`memory`]   | [`memory::p25q16h`], [`memory::w25q16jv`]: serial flash                 |
//! |              | [`memory::eeprom_24xx`]: I²C EEPROMs                                    |
//! |              | [`memory::at28c16`], [`memory::at28c256`]: parallel EEPROMs             |
//! |              | [`memory::f189`]: 16 × 4 RAM                                            |
//! |              | [`memory::aps6408l`]: 64 Mbit pseudo-static RAM on eight lines          |
//! |              | [`memory::aps512xxn`]: 512 Mbit one on eight or 16 lines                |
//! |              | [`memory::as6c62256`]: 32K × 8 static RAM                               |
//! |              | [`memory::at27c1024`], [`memory::m27c322`]: EPROMs                      |
//! |              | [`memory::mt45w4mw16bcgb`]: 64 Mbit pseudo-static RAM, with bursts      |
//! |              | [`memory::mx25lm51245g`]: 512 Mbit flash on one or eight lines          |
//! |              | [`memory::w29n01hv`]: 1 Gbit NAND flash                                 |
//! |              | [`memory::w956x8mbya`]: 64 Mbit HyperRAM                                |
//! |              | [`memory::sd_card`]: SD cards, on the SD bus or on SPI                  |
//! | [`io`]       | [`io::mcp23017`], [`io::mcp23s17`], [`io::pcf8574`]: I/O expanders.     |
//! |              | [`io::pca9685`]: I²C PWM. [`io::um245r`]: USB parallel FIFO             |
//! |              | [`io::fm6047`]: constant-current LED driver                             |
//! | [`passive`]  | [`passive::resistor`], [`passive::capacitor`], [`passive::crystal`]     |
//! | [`rtc`]      | [`rtc::ds3231`]: I²C real-time clock                                    |
//! | [`sensor`]   | [`sensor::ds18b20`]: 1-Wire thermometer                                 |
//! | [`usb`]      | [`usb::keyboard`]: USB keyboard                                         |
//!
//! A [`Description`](description::Description) has what a board needs to know
//! of a part: its names, its pins, its supply, its parameters and whether it
//! has contents. It places the part with its supplies checked. The parts of
//! [`DESCRIBED`] have one, which are all but the passive ones, the oscillator,
//! the SD card and the USB keyboard.
//!
//! Parts on a bus share its protocol, which is in `microsim-proto`:
//! [`i2c`](microsim_proto::i2c) for I²C, [`i2s`](microsim_proto::i2s) for I²S,
//! [`onewire`](microsim_proto::onewire) for 1-Wire,
//! [`spi`](microsim_proto::spi) for SPI and [`usb`](microsim_proto::usb) for
//! USB.
//!
//! # Building blocks
//!
//! What logic chips and memories share is in modules of its own, on hand for
//! parts written elsewhere too: combinational logic made with
//! [`gate`](gate::gate), [`decoder`]s, 3-state [`buffer`]s and the [`bits`] of
//! registers that may not be known. [`testing`] has benches that test a part
//! at its pins.

#[cfg(feature = "audio")]
pub mod audio;
pub mod bits;
pub mod blueprint;
pub mod buffer;
#[cfg(feature = "clock")]
pub mod clock;
pub mod decoder;
pub mod description;
#[cfg(feature = "discrete")]
pub mod discrete;
#[cfg(feature = "display")]
pub mod display;
pub mod gate;
#[cfg(feature = "io")]
pub mod io;
#[cfg(feature = "logic")]
pub mod logic;
#[cfg(feature = "memory")]
pub mod memory;
pub mod output;
#[cfg(feature = "passive")]
pub mod passive;
#[cfg(feature = "rtc")]
pub mod rtc;
#[cfg(feature = "sensor")]
pub mod sensor;
pub mod testing;
#[cfg(feature = "usb")]
pub mod usb;

/// The description of every part that has one, in the enabled groups.
pub static DESCRIBED: &[&description::Description] = &[
    #[cfg(feature = "audio")]
    &audio::mp34dt05a::MP34DT05A,
    #[cfg(feature = "audio")]
    &audio::pcm5102a::PCM5102A,
    #[cfg(feature = "discrete")]
    &discrete::ssm3j372r::SSM3J372R,
    #[cfg(feature = "display")]
    &display::nhd_480272ef::NHD_4_3_480272EF_ASXP,
    #[cfg(feature = "io")]
    &io::fm6047::FM6047,
    #[cfg(feature = "io")]
    &io::mcp23017::MCP23017,
    #[cfg(feature = "io")]
    &io::mcp23s17::MCP23S17,
    #[cfg(feature = "io")]
    &io::pca9685::PCA9685,
    #[cfg(feature = "io")]
    &io::pcf8574::PCF8574,
    #[cfg(feature = "io")]
    &io::pcf8574::PCF8574A,
    #[cfg(feature = "io")]
    &io::um245r::UM245R,
    #[cfg(feature = "logic")]
    &logic::cd4017::CD4017B,
    #[cfg(feature = "logic")]
    &logic::hc00::SN74HC00,
    #[cfg(feature = "logic")]
    &logic::hc04::SN74HC04,
    #[cfg(feature = "logic")]
    &logic::hc08::SN74HC08,
    #[cfg(feature = "logic")]
    &logic::hc10::SN74HC10,
    #[cfg(feature = "logic")]
    &logic::hc138::SN74HC138,
    #[cfg(feature = "logic")]
    &logic::hc153::SN74HC153,
    #[cfg(feature = "logic")]
    &logic::hc154::CD74HC154,
    #[cfg(feature = "logic")]
    &logic::hc161::SN74HC161,
    #[cfg(feature = "logic")]
    &logic::hc165::SN74HC165,
    #[cfg(feature = "logic")]
    &logic::hc244::SN74HC244,
    #[cfg(feature = "logic")]
    &logic::hc245::SN74HC245,
    #[cfg(feature = "logic")]
    &logic::hc283::CD74HC283,
    #[cfg(feature = "logic")]
    &logic::hc32::SN74HC32,
    #[cfg(feature = "logic")]
    &logic::hc540::SN74HC540,
    #[cfg(feature = "logic")]
    &logic::hc573::SN74HC573A,
    #[cfg(feature = "logic")]
    &logic::hc595::SN74HC595,
    #[cfg(feature = "logic")]
    &logic::hc74::SN74HC74,
    #[cfg(feature = "logic")]
    &logic::hc86::SN74HC86,
    #[cfg(feature = "logic")]
    &logic::hcs138::SN74HCS138,
    #[cfg(feature = "logic")]
    &logic::hct04::SN74HCT04,
    #[cfg(feature = "logic")]
    &logic::hct138::CD74HCT138,
    #[cfg(feature = "logic")]
    &logic::hct139::CD74HCT139,
    #[cfg(feature = "logic")]
    &logic::hct151::CD74HCT151,
    #[cfg(feature = "logic")]
    &logic::hct161::CD74HCT161,
    #[cfg(feature = "logic")]
    &logic::hct574::CD74HCT574,
    #[cfg(feature = "logic")]
    &logic::ls00::SN74LS00,
    #[cfg(feature = "logic")]
    &logic::ls02::SN74LS02,
    #[cfg(feature = "logic")]
    &logic::ls04::SN74LS04,
    #[cfg(feature = "logic")]
    &logic::ls08::SN74LS08,
    #[cfg(feature = "logic")]
    &logic::ls107::SN74LS107A,
    #[cfg(feature = "logic")]
    &logic::ls138::SN74LS138,
    #[cfg(feature = "logic")]
    &logic::ls139::SN74LS139A,
    #[cfg(feature = "logic")]
    &logic::ls157::SN74LS157,
    #[cfg(feature = "logic")]
    &logic::ls161::SN74LS161A,
    #[cfg(feature = "logic")]
    &logic::ls173::SN74LS173A,
    #[cfg(feature = "logic")]
    &logic::ls245::SN74LS245,
    #[cfg(feature = "logic")]
    &logic::ls273::SN74LS273,
    #[cfg(feature = "logic")]
    &logic::ls283::SN74LS283,
    #[cfg(feature = "logic")]
    &logic::ls32::SN74LS32,
    #[cfg(feature = "logic")]
    &logic::ls593::SN74LS593,
    #[cfg(feature = "logic")]
    &logic::ls76::SN74LS76A,
    #[cfg(feature = "logic")]
    &logic::ls86::SN74LS86A,
    #[cfg(feature = "memory")]
    &memory::aps512xxn::APS512XXN_OBR_BE,
    #[cfg(feature = "memory")]
    &memory::aps512xxn::APS512XXN_OBR_BG,
    #[cfg(feature = "memory")]
    &memory::aps512xxn::APS512XXN_OBRX_BE,
    #[cfg(feature = "memory")]
    &memory::aps512xxn::APS512XXN_OBRX_BG,
    #[cfg(feature = "memory")]
    &memory::aps6408l::APS6408L_3OBM,
    #[cfg(feature = "memory")]
    &memory::aps6408l::APS6408L_3OBMX,
    #[cfg(feature = "memory")]
    &memory::as6c62256::AS6C62256_55,
    #[cfg(feature = "memory")]
    &memory::at27c1024::AT27C1024_45,
    #[cfg(feature = "memory")]
    &memory::at27c1024::AT27C1024_70,
    #[cfg(feature = "memory")]
    &memory::at28c16::AT28C16_15,
    #[cfg(feature = "memory")]
    &memory::at28c16::AT28C16E_15,
    #[cfg(feature = "memory")]
    &memory::at28c256::AT28C256_15,
    #[cfg(feature = "memory")]
    &memory::at28c256::AT28C256F_15,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24AA01,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24LC01B,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24FC01,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24AA02,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24LC02B,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24FC02,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24AA04,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24LC04B,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24FC04,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24AA08,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24LC08B,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24FC08,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24AA16,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24LC16B,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24FC16,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24AA32A,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24LC32A,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24AA64,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24LC64,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24FC64,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24AA128,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24LC128,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24FC128,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24AA256,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24LC256,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24FC256,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24AA512,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24LC512,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24FC512,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24AA1025,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24LC1025_I,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24LC1025_E,
    #[cfg(feature = "memory")]
    &memory::eeprom_24xx::EEPROM_24FC1025,
    #[cfg(feature = "memory")]
    &memory::f189::F189,
    #[cfg(feature = "memory")]
    &memory::m27c322::M27C322_80,
    #[cfg(feature = "memory")]
    &memory::m27c322::M27C322_100,
    #[cfg(feature = "memory")]
    &memory::mt45w4mw16bcgb::MT45W4MW16BCGB_7013,
    #[cfg(feature = "memory")]
    &memory::mt45w4mw16bcgb::MT45W4MW16BCGB_701,
    #[cfg(feature = "memory")]
    &memory::mt45w4mw16bcgb::MT45W4MW16BCGB_708,
    #[cfg(feature = "memory")]
    &memory::mx25lm51245g::MX25LM51245G_XD,
    #[cfg(feature = "memory")]
    &memory::mx25lm51245g::MX25LM51245G_M,
    #[cfg(feature = "memory")]
    &memory::p25q16h::P25Q16H,
    #[cfg(feature = "memory")]
    &memory::w25q16jv::W25Q16JV_Q,
    #[cfg(feature = "memory")]
    &memory::w25q16jv::W25Q16JV_M,
    #[cfg(feature = "memory")]
    &memory::w29n01hv::W29N01HV,
    #[cfg(feature = "memory")]
    &memory::w956x8mbya::W956D8MBYA,
    #[cfg(feature = "memory")]
    &memory::w956x8mbya::W956A8MBYA,
    #[cfg(feature = "rtc")]
    &rtc::ds3231::DS3231S,
    #[cfg(feature = "rtc")]
    &rtc::ds3231::DS3231SN,
    #[cfg(feature = "sensor")]
    &sensor::ds18b20::DS18B20,
    #[cfg(feature = "sensor")]
    &sensor::ds18b20::DS18B20U,
    #[cfg(feature = "sensor")]
    &sensor::ds18b20::DS18B20Z,
];
