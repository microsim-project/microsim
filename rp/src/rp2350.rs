//! The RP2350, from its description files in `chips/rp2350`.
//!
//! The files cite their source, the RP2350 datasheet.
//!
//! This is a description only. No chip can be built from it, as none of its
//! peripherals has a model. [`Chip::unchecked`] lists them.

use microsim_desc::{Chip, Error};

/// The family file.
const FAMILY: &str = include_str!("../chips/rp2350/family.toml");

/// Every kind of peripheral on the chip, by name.
const KINDS: &[(&str, &str)] = &[
    ("accessctrl", include_str!("../chips/rp2350/accessctrl.toml")),
    ("adc", include_str!("../chips/rp2350/adc.toml")),
    ("bootram", include_str!("../chips/rp2350/bootram.toml")),
    ("busctrl", include_str!("../chips/rp2350/busctrl.toml")),
    ("clocks", include_str!("../chips/rp2350/clocks.toml")),
    ("coresight_trace", include_str!("../chips/rp2350/coresight_trace.toml")),
    ("dma", include_str!("../chips/rp2350/dma.toml")),
    ("eppb", include_str!("../chips/rp2350/eppb.toml")),
    ("glitch_detector", include_str!("../chips/rp2350/glitch_detector.toml")),
    ("hstx_ctrl", include_str!("../chips/rp2350/hstx_ctrl.toml")),
    ("hstx_fifo", include_str!("../chips/rp2350/hstx_fifo.toml")),
    ("i2c", include_str!("../chips/rp2350/i2c.toml")),
    ("io_bank0", include_str!("../chips/rp2350/io_bank0.toml")),
    ("io_qspi", include_str!("../chips/rp2350/io_qspi.toml")),
    ("otp", include_str!("../chips/rp2350/otp.toml")),
    ("pads_bank0", include_str!("../chips/rp2350/pads_bank0.toml")),
    ("pads_qspi", include_str!("../chips/rp2350/pads_qspi.toml")),
    ("pio", include_str!("../chips/rp2350/pio.toml")),
    ("pll", include_str!("../chips/rp2350/pll.toml")),
    ("powman", include_str!("../chips/rp2350/powman.toml")),
    ("psm", include_str!("../chips/rp2350/psm.toml")),
    ("pwm", include_str!("../chips/rp2350/pwm.toml")),
    ("qmi", include_str!("../chips/rp2350/qmi.toml")),
    ("resets", include_str!("../chips/rp2350/resets.toml")),
    ("rosc", include_str!("../chips/rp2350/rosc.toml")),
    ("sha256", include_str!("../chips/rp2350/sha256.toml")),
    ("sio", include_str!("../chips/rp2350/sio.toml")),
    ("spi", include_str!("../chips/rp2350/spi.toml")),
    ("syscfg", include_str!("../chips/rp2350/syscfg.toml")),
    ("sysinfo", include_str!("../chips/rp2350/sysinfo.toml")),
    ("tbman", include_str!("../chips/rp2350/tbman.toml")),
    ("ticks", include_str!("../chips/rp2350/ticks.toml")),
    ("timer", include_str!("../chips/rp2350/timer.toml")),
    ("trng", include_str!("../chips/rp2350/trng.toml")),
    ("uart", include_str!("../chips/rp2350/uart.toml")),
    ("usbctrl_regs", include_str!("../chips/rp2350/usbctrl_regs.toml")),
    ("watchdog", include_str!("../chips/rp2350/watchdog.toml")),
    ("xip_aux", include_str!("../chips/rp2350/xip_aux.toml")),
    ("xip_ctrl", include_str!("../chips/rp2350/xip_ctrl.toml")),
    ("xosc", include_str!("../chips/rp2350/xosc.toml")),
];

const CHIP: &str = include_str!("../chips/rp2350/rp2350.toml");

/// The RP2350, as its description files give it, with the parts RP2350A and
/// RP2350B.
///
/// Its core is the Cortex-M33, which the chip starts with by default, and the
/// alternative is the Hazard3.
pub fn description() -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, KINDS, CHIP)
}
