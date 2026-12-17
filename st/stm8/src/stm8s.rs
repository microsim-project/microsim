//! The STM8S series, from its description files in `chips/stm8s`.
//!
//! The files cite their sources: the reference manual RM0016 and the
//! datasheet of each chip, such as DS6120 for the STM8S103 and DS5855 for the
//! STM8S105.

use microsim_chipdesc::{Chip, Error};

/// The family file.
const FAMILY: &str = include_str!("../chips/stm8s/family.toml");

/// Every kind of peripheral in the series, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc1", include_str!("../chips/stm8s/adc1.toml")),
    ("adc2", include_str!("../chips/stm8s/adc2.toml")),
    ("awu", include_str!("../chips/stm8s/awu.toml")),
    ("beep", include_str!("../chips/stm8s/beep.toml")),
    ("cfg", include_str!("../chips/stm8s/cfg.toml")),
    ("clk", include_str!("../chips/stm8s/clk.toml")),
    ("cpu", include_str!("../chips/stm8s/cpu.toml")),
    ("dm", include_str!("../chips/stm8s/dm.toml")),
    ("exti", include_str!("../chips/stm8s/exti.toml")),
    ("flash", include_str!("../chips/stm8s/flash.toml")),
    ("gpio", include_str!("../chips/stm8s/gpio.toml")),
    ("i2c", include_str!("../chips/stm8s/i2c.toml")),
    ("itc", include_str!("../chips/stm8s/itc.toml")),
    ("iwdg", include_str!("../chips/stm8s/iwdg.toml")),
    ("rst", include_str!("../chips/stm8s/rst.toml")),
    ("spi", include_str!("../chips/stm8s/spi.toml")),
    ("swim", include_str!("../chips/stm8s/swim.toml")),
    ("tim1", include_str!("../chips/stm8s/tim1.toml")),
    ("tim2", include_str!("../chips/stm8s/tim2.toml")),
    ("tim3", include_str!("../chips/stm8s/tim3.toml")),
    ("tim4", include_str!("../chips/stm8s/tim4.toml")),
    ("uart1", include_str!("../chips/stm8s/uart1.toml")),
    ("uart2", include_str!("../chips/stm8s/uart2.toml")),
    ("uart3", include_str!("../chips/stm8s/uart3.toml")),
    ("wwdg", include_str!("../chips/stm8s/wwdg.toml")),
];

const STM8S103_FILE: &str = include_str!("../chips/stm8s/stm8s103.toml");
const STM8S003_FILE: &str = include_str!("../chips/stm8s/stm8s003.toml");
const STM8S105_FILE: &str = include_str!("../chips/stm8s/stm8s105.toml");
const STM8S207_FILE: &str = include_str!("../chips/stm8s/stm8s207.toml");

/// The STM8S103F2 and STM8S103F3, as their description files give them.
pub fn stm8s103() -> Result<Chip, Error> {
    microsim_chipdesc::load(FAMILY, KINDS, STM8S103_FILE)
}

/// The STM8S003F3, as its description files give it.
pub fn stm8s003() -> Result<Chip, Error> {
    microsim_chipdesc::load(FAMILY, KINDS, STM8S003_FILE)
}

/// The STM8S105C4/6, STM8S105S4/6 and STM8S105K4/6, as their description files
/// give them.
pub fn stm8s105() -> Result<Chip, Error> {
    microsim_chipdesc::load(FAMILY, KINDS, STM8S105_FILE)
}

/// The STM8S207xx, as its description files give it.
pub fn stm8s207() -> Result<Chip, Error> {
    microsim_chipdesc::load(FAMILY, KINDS, STM8S207_FILE)
}

#[cfg(test)]
mod tests;
