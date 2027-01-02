//! The RTC controller: the resets of the chip and their causes, the clocks of
//! the RTC, the RTC timer, and the power of the chip's parts. TRM 1.4 sections
//! 6.1 and 6.2.4.4 and chapter 9.
//!
//! # Resets
//!
//! A chip reset comes from the supply or from CHIP_EN, which holds the chip in
//! reset for as long as it is low. Datasheet v2.5 table 2-11 has it low for at
//! least 50 µs, and here any low level resets. A pin that nothing is connected
//! to is high here, though the datasheet says not to leave it floating (table
//! 2-8).
//!
//! The firmware resets the CPU or the whole digital system (table 6.1-1).
//! Another peripheral asks for a reset with a [`Cause`]. A reset of the CPU
//! alone lets it start again at once, and one of more on the next cycle, unless
//! it has a length.
// TODO: measure on hardware how long the CPU stands still in a reset.
//!
//! What a reset of each kind leaves alone: one of the CPU everything but the
//! CPU, a core reset the RTC controller, and a system reset the RTC timer.
//! Every reset keeps the memory. The cause says which came last. On an ESP32-C3
//! of revision 0.4 a reset of the CPU also resets the interrupt matrix and the
//! permission control, and leaves GPIO, IO_MUX, SYSTIMER and the timer groups.
//!
//! The header of ESP-IDF has fields for a second CPU in
//! RTC_CNTL_RESET_STATE_REG. On that chip the cause of this one is that of the
//! last reset of more than the CPU, and the flags ALL_RESET_FLAG of both were
//! set after each reset that the firmware or USB began.
// TODO: measure on hardware whether a system reset keeps RTC_CNTL_STOREn_REG and
// RTC_CNTL_OPTION1_REG, which are 0 after it here, and ALL_RESET_FLAG after a chip
// reset, which is clear here.
//!
//! # Power
//!
//! The registers of what sleep does, such as how long the parts of the chip
//! take to power up, keep what is written and do nothing, as no sleep has a
//! model. So do those that force the power or the isolation of the parts that
//! Wi-Fi and Bluetooth need, and the voltages.
//!
//! The brownout detector sees no brownout: DET reads 0 whatever the supply is.
//!
//! # Watchdogs
//!
//! The RTC watchdog runs after a reset if the chip boots from the flash, until
//! WDT_FLASHBOOT_MOD_EN is cleared (section 12.2.2.4).
//!
//! The super watchdog runs from a reset of the system on, whatever is booted.
//! Its timeout is "slightly less than one second" and its interrupt "about 100
//! ms" earlier (section 12.3): 950 ms and 850 ms here.
// TODO: measure both on hardware.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - sleep and a stalled CPU
//! - a part powered down that the CPU or a peripheral with a model needs
//! - pins that are held
//! - the crystal of 32 kHz, and its watchdog
//! - a divided RTC_SLOW_CLK from RC_FAST_DIV_CLK, and a divided RC_FAST_CLK
//!   from which another clock comes
//! - an alarm of the RTC timer at a time that is over

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset, Signal};
use microsim_core::sim::net::{InputId, Level, NetId};
use microsim_core::sim::{Time, first};

use crate::Shared;
use crate::block::{Block, Model, READ_ONLY, RESET, Refused, cycle_of, is_chip_reset};
use crate::clocks::{Beat, Counted, Source};
use crate::watchdog::{Action, Gated, KEY, Resets, Stages, reset_length};

const OPTIONS0: u32 = 0x000;
const SLP_TIMER0: u32 = 0x004;
const SLP_TIMER1: u32 = 0x008;
const TIME_UPDATE: u32 = 0x00C;
const TIME_LOW0: u32 = 0x010;
const TIME_HIGH0: u32 = 0x014;
const STATE0: u32 = 0x018;
const TIMER1: u32 = 0x01C;
const TIMER2: u32 = 0x020;
const TIMER3: u32 = 0x024;
const TIMER4: u32 = 0x028;
const TIMER5: u32 = 0x02C;
const TIMER6: u32 = 0x030;
const ANA_CONF: u32 = 0x034;
const RESET_STATE: u32 = 0x038;
const WAKEUP_STATE: u32 = 0x03C;
const INT_ENA: u32 = 0x040;
const INT_RAW: u32 = 0x044;
const INT_ST: u32 = 0x048;
const INT_CLR: u32 = 0x04C;
const STORE0: u32 = 0x050;
const STORE3: u32 = 0x05C;
const EXT_XTL_CONF: u32 = 0x060;
const EXT_WAKEUP_CONF: u32 = 0x064;
const SLP_REJECT_CONF: u32 = 0x068;
const CLK_CONF: u32 = 0x070;
const SLOW_CLK_CONF: u32 = 0x074;
const BIAS_CONF: u32 = 0x07C;
const REGULATOR: u32 = 0x080;
const PWC: u32 = 0x084;
const DIG_PWC: u32 = 0x088;
const DIG_ISO: u32 = 0x08C;
const WDTCONFIG0: u32 = 0x090;
const WDTCONFIG4: u32 = 0x0A0;
const WDTFEED: u32 = 0x0A4;
const WDTWPROTECT: u32 = 0x0A8;
const SWD_CONF: u32 = 0x0AC;
const SWD_WPROTECT: u32 = 0x0B0;
const SW_CPU_STALL: u32 = 0x0B4;
const STORE4: u32 = 0x0B8;
const STORE7: u32 = 0x0C4;
const PAD_HOLD: u32 = 0x0D0;
const DIG_PAD_HOLD: u32 = 0x0D4;
const BROWN_OUT: u32 = 0x0D8;
const TIME_LOW1: u32 = 0x0DC;
const TIME_HIGH1: u32 = 0x0E0;
const XTAL32K_CLK_FACTOR: u32 = 0x0E4;
const XTAL32K_CONF: u32 = 0x0E8;
const SLP_REJECT_CAUSE: u32 = 0x0F0;
const OPTION1: u32 = 0x0F4;
const SLP_WAKEUP_CAUSE: u32 = 0x0F8;
const INT_ENA_W1TS: u32 = 0x100;
const INT_ENA_W1TC: u32 = 0x104;
const RETENTION_CTRL: u32 = 0x108;
const FIB_SEL: u32 = 0x10C;
const GPIO_WAKEUP: u32 = 0x110;
const SENSOR_CTRL: u32 = 0x11C;
const DATE: u32 = 0x1FC;

/// The fields of RTC_CNTL_OPTIONS0_REG (register 9.1).
const SW_PROCPU_RST: u32 = 1 << 5;
const PLL_FORCE_PD: u32 = 1 << 6 | 1 << 8 | 1 << 10;
const SW_SYS_RST: u32 = 1 << 31;

/// The fields of RTC_CNTL_SLP_TIMER1_REG (register 9.3).
const SLP_VAL_HI: u32 = 0xFFFF;
const MAIN_TIMER_ALARM_EN: u32 = 1 << 16;

/// The fields of RTC_CNTL_TIME_UPDATE_REG (register 9.4).
const TIMER_SYS_RST: u32 = 1 << 29;
const TIME_UPDATE_NOW: u32 = 1 << 31;

/// The bit of RTC_CNTL_STATE0_REG that clears the cause of a rejected sleep
/// (register 9.7).
const SLP_REJECT_CAUSE_CLR: u32 = 1 << 1;

/// STAT_VECTOR_SEL_PROCPU and the bit below it of
/// RTC_CNTL_RESET_STATE_REG (register 9.12), which are set after a reset.
const STAT_VECTOR_SEL: u32 = 3 << 12;
/// ALL_RESET_FLAG_PROCPU and ALL_RESET_FLAG_APPCPU, and how far above them the
/// bits are that clear them.
const ALL_RESET_FLAG: u32 = 3 << 14;
const ALL_RESET_FLAG_CLR: u32 = 2;
/// RESET_CAUSE_APPCPU.
const RESET_CAUSE_APPCPU: u32 = 6;

/// The interrupts (register 9.14): all that RTC_CNTL_INT_ENA_RTC_REG has, and
/// the RTC timer's.
const INTERRUPTS: u32 = 0x19_860B;
const MAIN_TIMER_INT: u32 = 1 << 10;
const WDT_INT: u32 = 1 << 3;
const SWD_INT: u32 = 1 << 15;

/// The fields of RTC_CNTL_CLK_CONF_REG (register 9.25). FOSC is RC_FAST_CLK.
const FOSC_DIV_SEL_VLD: u32 = 1 << 3;
const FOSC_DIV: u32 = 3 << 4;
const ENB_FOSC: u32 = 1 << 6;
const ENB_FOSC_DIV: u32 = 1 << 7;
const FOSC_DIV_SEL: u32 = 7 << 12;
const FOSC_FORCE_PD: u32 = 1 << 25;
const XTAL_GLOBAL_FORCE_GATING: u32 = 1 << 27;
const ANA_CLK_RTC_SEL: u32 = 3 << 30;
/// The bits that the register has.
const CLK_CONF_BITS: u32 = 0xFFFF_F7FE;

/// The fields of RTC_CNTL_SLOW_CLK_CONF_REG (register 9.26, and for the last
/// the SVD).
const ANA_CLK_DIV_VLD: u32 = 1 << 22;
const ANA_CLK_DIV: u32 = 0xFF << 23;
const SLOW_CLK_NEXT_EDGE: u32 = 1 << 31;

/// The fields of RTC_CNTL_WDTCONFIG0_REG (register 9.31, and for the first the
/// SVD).
const WDT_CHIP_RESET_EN: u32 = 1 << 8;
const WDT_PROCPU_RESET_EN: u32 = 1 << 11;
const WDT_FLASHBOOT_MOD_EN: u32 = 1 << 12;
const WDT_SYS_RESET_LENGTH: u32 = 13;
const WDT_CPU_RESET_LENGTH: u32 = 16;
/// The field of stage 0. Each stage after it has the three bits below.
const WDT_STG0: u32 = 28;
const WDT_EN: u32 = 1 << 31;

/// The fields of RTC_CNTL_SWD_CONF_REG (register 9.38).
const SWD_RESET_FLAG: u32 = 1;
const SWD_FEED_INT: u32 = 1 << 1;
const SWD_BYPASS_RST: u32 = 1 << 17;
const SWD_SIGNAL_WIDTH: u32 = 0x3FF << 18;
const SWD_RST_FLAG_CLR: u32 = 1 << 28;
const SWD_FEED: u32 = 1 << 29;
const SWD_DISABLE: u32 = 1 << 30;
const SWD_AUTO_FEED_EN: u32 = 1 << 31;

/// The key of the super watchdog's registers (section 12.3.2.2).
const SWD_KEY: u32 = 0x8F1D_312A;

/// How long after it was fed the super watchdog asks to be fed, and how long
/// after that it resets the chip.
const SWD_ASKS: Time = Time::from_ms(850);
const SWD_WAITS: Time = Time::from_ms(100);

/// The counter of the RTC timer has 48 bits (section 9.3.3).
const TIMER_MASK: u64 = (1 << 48) - 1;

/// The name of the pin that resets the chip.
pub(crate) const CHIP_EN: &str = "CHIP_EN";

/// A register that keeps what is written and does nothing that the models have.
struct Kept {
    offset: u32,
    reset: u32,
    /// The bits that do nothing here.
    free: u32,
    /// The bits whose value after a reset the models rely on.
    fixed: u32,
    /// What changing one of those is.
    what: &'static str,
}

const fn free(offset: u32, reset: u32, free: u32) -> Kept {
    Kept { offset, reset, free, fixed: 0, what: "" }
}

const KEPT: [Kept; 29] = [
    Kept {
        offset: OPTIONS0,
        reset: 0x1C00_A000,
        // SW_STALL_PROCPU_C0 stalls the CPU only together with the field in
        // SW_CPU_STALL.
        free: 0x1C73_EFCF,
        fixed: 1 << 4 | 1 << 12 | 7 << 23 | 3 << 29,
        what: "the crystal powered down, an analog part isolated, or a forced reset",
    },
    free(SLP_TIMER0, 0, u32::MAX),
    free(TIMER1, 0x2814_0403, u32::MAX),
    free(TIMER2, 0x0100_0000, 0xFF00_0000),
    free(TIMER3, 0x0A08_0A08, u32::MAX),
    free(TIMER4, 0x1020_0A08, u32::MAX),
    free(TIMER5, 0x0000_8000, 0xFF00),
    free(TIMER6, 0x0A08_0000, 0xFFFF_0000),
    free(ANA_CONF, 0x00C4_0000, 0xDFDC_0000),
    free(WAKEUP_STATE, 0x0006_0000, 0xFFFF_8000),
    Kept {
        offset: EXT_XTL_CONF,
        reset: 0x0006_6C80,
        free: 0x000E_FF7E,
        // XTAL32K_WDT_EN, XTAL32K_XPD_FORCE, XPD_XTAL_32K and XTAL32K_GPIO_SEL,
        // and the control of the 40 MHz crystal from outside.
        fixed: 1 | 1 << 7 | 1 << 16 | 1 << 23 | 3 << 30,
        what: "XTAL32K_CLK, or a crystal controlled from outside",
    },
    free(EXT_WAKEUP_CONF, 0, 1 << 31),
    free(SLP_REJECT_CONF, 0, 0xFFFF_F000),
    free(BIAS_CONF, 0x0001_0800, 0x03FF_FDFF),
    Kept {
        offset: REGULATOR,
        reset: 0xA000_0000,
        free: 0xB03F_C080,
        fixed: 1 << 30,
        what: "the regulator of the RTC powered down",
    },
    Kept { offset: PWC, reset: 0, free: 0, fixed: 1 << 21, what: "pins that are held" },
    Kept {
        offset: DIG_PWC,
        reset: 0x0055_5010,
        free: 0xF857_581F,
        // DG_PERI, FASTMEM, DG_WRAP and CPU_TOP.
        fixed: 1 << 13 | 1 << 15 | 1 << 19 | 1 << 21,
        what: "the digital system, its peripherals, the CPU or the RTC memory powered down",
    },
    Kept {
        offset: DIG_ISO,
        reset: 0xAA80_5080,
        // FORCE_ON, DG_PAD_FORCE_ISO, DG_PAD_FORCE_HOLD, and the isolation of
        // DG_PERI, CPU_TOP and DG_WRAP.
        free: 0xBAC0_5880,
        fixed: 1 << 8 | 1 << 13 | 1 << 15 | 1 << 24 | 1 << 26 | 1 << 30,
        what: "isolated or held pins, or an isolated part of the digital system",
    },
    free(SW_CPU_STALL, 0, 0xFFF0_0000),
    Kept { offset: PAD_HOLD, reset: 0, free: 0, fixed: 0x3F, what: "pins that are held" },
    Kept { offset: DIG_PAD_HOLD, reset: 0, free: 0, fixed: u32::MAX, what: "pins that are held" },
    // BROWN_OUT_CNT_CLR and DET are not kept.
    free(BROWN_OUT, 0x43FF_0010, 0x5FFF_FFF0),
    free(XTAL32K_CLK_FACTOR, 0, u32::MAX),
    free(XTAL32K_CONF, 0x0FF0_0000, u32::MAX),
    free(OPTION1, 0, 1),
    free(RETENTION_CTRL, 0xA0D0_0000, 0xFFFC_0000),
    free(FIB_SEL, 7, 7),
    free(SENSOR_CTRL, 0, 0xF800_0000),
    // GPIO_WAKEUP_STATUS reads 0, as nothing wakes the chip.
    free(GPIO_WAKEUP, 0, 0xFFFF_FF80),
];

/// The index of the register at `offset` among [`KEPT`].
fn kept(offset: u32) -> Option<usize> {
    KEPT.iter().position(|kept| kept.offset == offset)
}

/// What a reset reaches (section 6.1.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Reach {
    Cpu,
    /// The digital system except the RTC.
    Core,
    System,
}

/// The source of a reset (table 6.1-1). Its value is the code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub(crate) enum Cause {
    Chip = 0x01,
    SoftwareSystem = 0x03,
    Watchdog0Core = 0x07,
    Watchdog1Core = 0x08,
    RtcWatchdogCore = 0x09,
    Watchdog0Cpu = 0x0B,
    SoftwareCpu = 0x0C,
    RtcWatchdogCpu = 0x0D,
    RtcWatchdogSystem = 0x10,
    Watchdog1Cpu = 0x11,
    SuperWatchdog = 0x12,
    UsbSerialCore = 0x15,
}

impl Cause {
    /// Those of another peripheral.
    const OTHERS: [Cause; 5] = [
        Cause::Watchdog0Core,
        Cause::Watchdog1Core,
        Cause::Watchdog0Cpu,
        Cause::Watchdog1Cpu,
        Cause::UsbSerialCore,
    ];

    fn reach(self) -> Reach {
        match self {
            Cause::Chip | Cause::RtcWatchdogSystem | Cause::SuperWatchdog => Reach::System,
            Cause::SoftwareSystem
            | Cause::Watchdog0Core
            | Cause::Watchdog1Core
            | Cause::RtcWatchdogCore
            | Cause::UsbSerialCore => Reach::Core,
            Cause::SoftwareCpu
            | Cause::Watchdog0Cpu
            | Cause::Watchdog1Cpu
            | Cause::RtcWatchdogCpu => Reach::Cpu,
        }
    }

    /// The cause as the simulation has it.
    fn kind(self) -> Reset {
        match self {
            Cause::Chip => Reset::External,
            Cause::SoftwareSystem | Cause::SoftwareCpu => Reset::Software,
            _ => Reset::Watchdog,
        }
    }

    /// Have the RTC controller at `rtc_cntl` reset the chip, and hold it in
    /// reset for `length`, if it is more than the CPU that is reset.
    pub fn reset(self, rtc_cntl: u32, length: Time, bus: &mut BusCx) {
        let data = [self as u32, length.as_ps() as u32];
        bus.peripheral_signal(rtc_cntl, Signal { number: RESET, data });
    }
}

/// The RTC watchdog.
#[derive(Clone)]
struct Watchdog {
    /// EFUSE_WDT_DELAY_SEL.
    delay_sel: u32,
    /// RTC_CNTL_WDTCONFIG0_REG to RTC_CNTL_WDTCONFIG4_REG.
    conf: [u32; 5],
    key: u32,
    /// It counts RTC_SLOW_CLK.
    count: Gated,
    stages: Stages,
    /// The flash boot protection is on, by the strapping pins.
    protects: bool,
}

impl Watchdog {
    fn new(delay_sel: u32) -> Watchdog {
        Watchdog {
            delay_sel,
            // The TRM's reset values of registers 9.31 to 9.35.
            conf: [0x0001_3214, 200_000, 80_000, 0xFFF, 0xFFF],
            key: 0,
            count: Gated::default(),
            stages: Stages::default(),
            protects: false,
        }
    }

    /// The timeouts. "Thold0 = RTC_CNTL_WDT_STG0_HOLD << (EFUSE_WDT_DELAY_SEL +
    /// 1)" (section 12.2.2.2).
    fn holds(&self) -> [u64; 4] {
        let [_, hold_0, hold_1, hold_2, hold_3] = self.conf.map(u64::from);
        [hold_0 << (self.delay_sel + 1), hold_1, hold_2, hold_3]
    }

    fn field(conf: u32, stage: usize) -> Option<Action> {
        Action::of(conf >> (WDT_STG0 - 3 * stage as u32) & 7)
    }

    /// What the end of `stage` does. With the flash boot protection, "stage 0
    /// for RWDT is configured to system reset" (section 12.2.2.4).
    fn action(&self, stage: usize) -> Action {
        if stage == 0 && self.protects {
            return Action::System;
        }
        Watchdog::field(self.conf[0], stage).expect("the fields were looked at as they were set")
    }

    /// Follow the registers and the strapping pins, with RTC_SLOW_CLK at the
    /// edge `edge`.
    fn update(&mut self, boots_from_flash: bool, edge: u64) {
        self.protects = boots_from_flash && self.conf[0] & WDT_FLASHBOOT_MOD_EN != 0;
        self.count.set(self.is_on(), edge);
    }

    /// Whether it counts. While it does not, no stage ends, whatever its
    /// timeout is set to (section 12.2.2.1).
    fn is_on(&self) -> bool {
        self.protects || self.conf[0] & WDT_EN != 0
    }

    /// Write a register, whose key is right.
    fn write(&mut self, offset: u32, value: u32, edge: u64) -> Result<(), Refused> {
        match offset {
            WDTFEED if value >> 31 != 0 => self.stages.feed(self.count.count(edge)),
            WDTFEED => {}
            WDTCONFIG0 if value & WDT_CHIP_RESET_EN != 0 => {
                return Err(Refused::Unmodelled("the chip reset of the RTC watchdog"));
            }
            WDTCONFIG0 if (0..4).any(|stage| Watchdog::field(value, stage).is_none()) => {
                return Err(Refused::Undefined("an RTC_CNTL_WDT_STGn above 4"));
            }
            _ => self.conf[((offset - WDTCONFIG0) / 4) as usize] = value,
        }
        Ok(())
    }
}

/// The super watchdog.
#[derive(Clone)]
struct SuperWatchdog {
    /// The bits of RTC_CNTL_SWD_CONF_REG that stay.
    conf: u32,
    key: u32,
    fed: Time,
    /// It waits to be fed.
    asks: bool,
    /// The last reset was its own.
    has_reset: bool,
}

impl SuperWatchdog {
    fn new() -> SuperWatchdog {
        SuperWatchdog { conf: 0x04B0_0000, key: 0, fed: Time::ZERO, asks: false, has_reset: false }
    }

    fn feed(&mut self, now: Time) {
        (self.fed, self.asks) = (now, false);
    }

    fn read(&self) -> u32 {
        self.conf
            | if self.has_reset { SWD_RESET_FLAG } else { 0 }
            | if self.asks { SWD_FEED_INT } else { 0 }
    }

    /// Write RTC_CNTL_SWD_CONF_REG, whose key is right.
    fn write(&mut self, value: u32, now: Time) {
        let was_off = self.conf & SWD_DISABLE != 0;
        self.conf = value & (SWD_BYPASS_RST | SWD_SIGNAL_WIDTH | SWD_DISABLE | SWD_AUTO_FEED_EN);
        if value & SWD_RST_FLAG_CLR != 0 {
            self.has_reset = false;
        }
        if value & SWD_FEED != 0 || was_off {
            self.feed(now);
        }
    }

    /// When it does something next.
    fn due(&self) -> Option<Time> {
        let asks_at = self.fed + SWD_ASKS;
        let due = if self.asks { asks_at + SWD_WAITS } else { asks_at };
        (self.conf & SWD_DISABLE == 0).then_some(due)
    }

    /// Do what is due by `now`: whether it asks to be fed, and whether it
    /// resets the chip.
    fn advance(&mut self, now: Time) -> (bool, bool) {
        let mut asked = false;
        while let Some(due) = self.due().filter(|&due| due <= now) {
            if self.asks {
                self.feed(due);
                if self.conf & SWD_BYPASS_RST == 0 {
                    return (asked, true);
                }
            } else {
                asked = true;
                match self.conf & SWD_AUTO_FEED_EN {
                    0 => self.asks = true,
                    _ => self.feed(due),
                }
            }
        }
        (asked, false)
    }
}

#[derive(Clone)]
pub(crate) struct RtcCntl {
    /// The bit of its interrupt among the sources of the interrupt matrix.
    source: u32,
    /// The address of the permission control.
    pms: u32,
    /// CHIP_EN, if the package has the pin.
    enable: Option<(NetId, InputId)>,
    /// Its level when it was last looked at.
    enable_level: Option<Level>,
    /// The registers of [`KEPT`].
    kept: [u32; KEPT.len()],
    stores: [u32; 8],
    clk_conf: u32,
    /// RTC_CNTL_SLOW_CLK_CONF_REG, but for SLOW_CLK_NEXT_EDGE.
    slow_clk_conf: u32,
    /// The count of RTC_SLOW_CLK at which SLOW_CLK_NEXT_EDGE clears.
    next_edge: Option<u64>,
    /// RTC_SLOW_CLK, which the RTC timer counts.
    slow: Counted,
    /// SLP_VAL_HI.
    target_high: u32,
    /// The count of RTC_SLOW_CLK at which the RTC timer's alarm comes.
    alarm: Option<u64>,
    /// The bits of RTC_CNTL_TIME_UPDATE_REG that stay.
    time_update: u32,
    /// The RTC timer at the last trigger and at the one before.
    times: [u64; 2],
    int_ena: u32,
    int_raw: u32,
    watchdog: Watchdog,
    super_watchdog: SuperWatchdog,
    cause: Cause,
    /// That of the last reset of more than the CPU.
    system_cause: Cause,
    /// The bits of [`ALL_RESET_FLAG`] that are set.
    reset_flags: u32,
    /// The cause of the reset that is about to come, and its length.
    resetting: Option<(Cause, Time)>,
    /// How long the last reset holds the chip, if CHIP_EN does not.
    length: Time,
    date: u32,
}

impl RtcCntl {
    /// `delay_sel` is EFUSE_WDT_DELAY_SEL.
    /// `pms` is the address of the permission control, which hears of a reset
    /// of the CPU.
    pub fn new(source: u32, enable: Option<(NetId, InputId)>, delay_sel: u32, pms: u32) -> RtcCntl {
        RtcCntl {
            source,
            pms,
            enable,
            enable_level: None,
            kept: KEPT.map(|kept| kept.reset),
            stores: [0; 8],
            clk_conf: 0x1158_3218,
            slow_clk_conf: ANA_CLK_DIV_VLD,
            next_edge: None,
            slow: Counted::new(Beat::RC_SLOW, Time::ZERO),
            target_high: 0,
            alarm: None,
            time_update: 0,
            times: [0; 2],
            int_ena: 0,
            int_raw: 0,
            watchdog: Watchdog::new(delay_sel),
            super_watchdog: SuperWatchdog::new(),
            cause: Cause::Chip,
            system_cause: Cause::Chip,
            reset_flags: 0,
            resetting: None,
            length: Time::ZERO,
            date: 0x0200_7270,
        }
    }

    fn kept(&self, offset: u32) -> u32 {
        self.kept[kept(offset).expect("the register is one of those kept")]
    }

    fn kept_set(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        let index = kept(offset).ok_or(Refused::NoModel)?;
        let register = &KEPT[index];
        if (value ^ register.reset) & register.fixed != 0 {
            return Err(Refused::Unmodelled(register.what));
        }
        self.kept[index] = value & (register.free | register.fixed);
        Ok(())
    }

    /// RC_FAST_CLK and RC_FAST_DIV_CLK as `clk_conf` has them, if they are on.
    fn rc_fast(clk_conf: u32) -> (Option<Beat>, Option<Beat>) {
        if clk_conf & (ENB_FOSC | FOSC_FORCE_PD) != 0 {
            return (None, None);
        }
        // "the FOSC divider, which is reg_FOSC_div_sel + 1".
        let divider = (clk_conf & FOSC_DIV_SEL) >> FOSC_DIV_SEL.trailing_zeros();
        let fast = Beat::RC_FAST.divided(u64::from(divider) + 1);
        let shift = 7 + ((clk_conf & FOSC_DIV) >> FOSC_DIV.trailing_zeros());
        let divided = (clk_conf & ENB_FOSC_DIV == 0).then(|| fast.divided(1 << shift));
        (Some(fast), divided)
    }

    /// RTC_SLOW_CLK with `clk_conf` and `slow_clk_conf`.
    fn rtc_slow(clk_conf: u32, slow_clk_conf: u32) -> Result<Beat, Refused> {
        let divider = u64::from((slow_clk_conf & ANA_CLK_DIV) >> ANA_CLK_DIV.trailing_zeros()) + 1;
        match (clk_conf & ANA_CLK_RTC_SEL) >> ANA_CLK_RTC_SEL.trailing_zeros() {
            0 => Ok(Beat::RC_SLOW.divided(divider)),
            1 => Err(Refused::Unmodelled("XTAL32K_CLK as the clock of the RTC")),
            2 if divider != 1 => Err(Refused::Unmodelled(
                "RC_FAST_DIV_CLK divided once more as the clock of the RTC",
            )),
            2 => match RtcCntl::rc_fast(clk_conf).1 {
                // ESP-IDF names its frequency 17.5 MHz / 256, whatever
                // FOSC_DIV_SEL is, which it sets to 0.
                Some(beat) if clk_conf & FOSC_DIV_SEL == 0 => Ok(beat),
                Some(_) => {
                    Err(Refused::Unmodelled("a divided RC_FAST_CLK behind the clock of the RTC"))
                }
                None => {
                    Err(Refused::Undefined("RC_FAST_DIV_CLK as the RTC's clock while it is off"))
                }
            },
            _ => Err(Refused::Undefined("an ANA_CLK_RTC_SEL of 3")),
        }
    }

    /// Set the registers of the clocks. "Note that you have to invalidate the
    /// bus before modifying the frequency divider, and then validate the new
    /// divider clock" (registers 9.25 and 9.26).
    fn clocks_set(
        &mut self,
        [clk_conf, slow_clk_conf]: [u32; 2],
        bus: &mut BusCx,
    ) -> Result<(), Refused> {
        if clk_conf & XTAL_GLOBAL_FORCE_GATING != 0 {
            return Err(Refused::Unmodelled("XTAL_CLK gated by RTC_CNTL_CLK_CONF_REG"));
        }
        let changes = (clk_conf ^ self.clk_conf) & FOSC_DIV_SEL != 0
            && self.clk_conf & clk_conf & FOSC_DIV_SEL_VLD != 0
            || (slow_clk_conf ^ self.slow_clk_conf) & ANA_CLK_DIV != 0
                && self.slow_clk_conf & slow_clk_conf & ANA_CLK_DIV_VLD != 0;
        if changes {
            return Err(Refused::Undefined("a change of a clock's divider while it is valid"));
        }
        let is_source = bus.shared::<Shared>().clocks.source == Source::RcFast;
        if is_source && RtcCntl::rc_fast(clk_conf).0 != Some(Beat::RC_FAST) {
            return Err(Refused::Undefined("RC_FAST_CLK changed while the CPU runs from it"));
        }
        let slow = RtcCntl::rtc_slow(clk_conf, slow_clk_conf)?;
        (self.clk_conf, self.slow_clk_conf) = (clk_conf, slow_clk_conf);
        // A divider that is not valid yet leaves the clock as it is.
        let is_valid = slow_clk_conf & ANA_CLK_DIV_VLD != 0;
        if is_valid && slow != self.slow.beat() {
            self.slow.switch(slow, bus.time());
        }
        self.clocks_publish(bus);
        Ok(())
    }

    /// Tell the clock tree of the RTC's clocks and of the PLL's power.
    fn clocks_publish(&self, bus: &mut BusCx) {
        let clocks = &mut bus.shared_mut::<Shared>().clocks;
        (clocks.rc_fast, clocks.rc_fast_div) = RtcCntl::rc_fast(self.clk_conf);
        clocks.rtc_slow = self.slow.beat();
        clocks.pll_is_on = self.kept(OPTIONS0) & PLL_FORCE_PD == 0;
    }

    fn options_set(&mut self, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        let is_source = bus.shared::<Shared>().clocks.source == Source::Pll;
        if is_source && value & PLL_FORCE_PD != 0 {
            return Err(Refused::Undefined("the PLL powered down while the CPU runs from it"));
        }
        self.kept_set(OPTIONS0, value)?;
        self.stall_check()?;
        self.clocks_publish(bus);
        if value & SW_SYS_RST != 0 {
            self.reset_start(Cause::SoftwareSystem, Time::ZERO, bus);
        } else if value & SW_PROCPU_RST != 0 {
            self.reset_start(Cause::SoftwareCpu, Time::ZERO, bus);
        }
        Ok(())
    }

    /// The CPU is stalled with SW_STALL_PROCPU_C0 at 2 and SW_STALL_PROCPU_C1
    /// at 0x21 (registers 9.1 and 9.40).
    fn stall_check(&self) -> Result<(), Refused> {
        match (self.kept(OPTIONS0) >> 2 & 3, self.kept(SW_CPU_STALL) >> 26) {
            (2, 0x21) => Err(Refused::Unmodelled("a CPU that is stalled")),
            _ => Ok(()),
        }
    }

    /// Reset the chip, or its CPU, for `cause`.
    fn reset_start(&mut self, cause: Cause, length: Time, bus: &mut BusCx) {
        if cause.reach() == Reach::Cpu {
            self.cause = cause;
            self.reset_flags = ALL_RESET_FLAG;
            bus.core_restart(0);
            bus.peripheral_signal(self.pms, Signal { number: RESET, data: [0; 2] });
        } else {
            self.resetting = Some((cause, length));
            bus.hold_in_reset(cause.kind());
        }
    }

    /// Log the RTC timer (section 9.3.3).
    fn time_log(&mut self, now: Time) {
        self.times = [self.slow.count(now) & TIMER_MASK, self.times[0]];
    }

    /// Enable the alarm of the RTC timer.
    fn alarm_set(&mut self, now: Time) -> Result<(), Refused> {
        let count = self.slow.count(now);
        let target = u64::from(self.target_high) << 32 | u64::from(self.kept(SLP_TIMER0));
        let target = count & !TIMER_MASK | target;
        if target <= count {
            let what = "an alarm of the RTC timer at a time that is over";
            return Err(Refused::Unmodelled(what));
        }
        self.alarm = Some(target);
        Ok(())
    }

    /// Have the RTC watchdog follow its registers and the strapping pins.
    fn watchdog_update(&mut self, bus: &BusCx) {
        let boots_from_flash = bus.shared::<Shared>().boots_from_flash;
        self.watchdog.update(boots_from_flash, self.slow.count(bus.time()));
    }

    /// Do what is due of the RTC watchdog at the edge `edge` of RTC_SLOW_CLK.
    fn watchdog_advance(&mut self, edge: u64, bus: &mut BusCx) {
        let watchdog = &mut self.watchdog;
        let count = watchdog.count.count(edge);
        while watchdog.is_on()
            && let Some(stage) = watchdog.stages.expire(count, watchdog.holds())
        {
            let action = watchdog.action(stage);
            if action == Action::Interrupt {
                self.int_raw |= WDT_INT;
            }
            let conf = watchdog.conf[0];
            let resets = Resets {
                cpu: Cause::RtcWatchdogCpu,
                core: Cause::RtcWatchdogCore,
                cpu_is_enabled: conf & WDT_PROCPU_RESET_EN != 0,
            };
            if let Some(cause) = resets.cause(action, bus) {
                let is_cpu = action == Action::Cpu;
                let length = if is_cpu { WDT_CPU_RESET_LENGTH } else { WDT_SYS_RESET_LENGTH };
                self.reset_start(cause, reset_length(conf >> length), bus);
                return;
            }
        }
    }

    /// Do what is due, and say when there is more.
    fn advance(&mut self, bus: &mut BusCx) -> Option<Time> {
        let now = bus.time();
        let count = self.slow.count(now);
        self.watchdog_advance(count, bus);
        let (asked, resets) = self.super_watchdog.advance(now);
        if asked {
            self.int_raw |= SWD_INT;
        }
        if resets {
            self.reset_start(Cause::SuperWatchdog, Time::ZERO, bus);
        }
        if self.alarm.is_some_and(|alarm| count >= alarm) {
            self.alarm = None;
            self.int_raw |= MAIN_TIMER_INT;
        }
        let watchdog = &self.watchdog;
        let edges = [self.alarm, watchdog.count.edge_of(watchdog.stages.due(watchdog.holds()))];
        let times = edges.into_iter().flatten().map(|edge| self.slow.time_of(edge));
        times.chain(self.super_watchdog.due()).min()
    }

    /// Whether CHIP_EN has the chip off, and its net.
    fn is_off(&mut self, bus: &mut BusCx) -> (bool, Option<NetId>) {
        let Some((net, input)) = self.enable else { return (false, None) };
        let (time, level) = (bus.time(), bus.nets.reading_at(input, bus.time()));
        let is_new = self.enable_level.replace(level) != Some(level);
        if is_new && (level != Level::Floating || bus.nets.component_count(net) > 1) {
            let by = "the chip's enable, CHIP_EN";
            if let Some(finding) = Finding::unclear_input(level, net, time, by) {
                bus.report(finding);
            }
        }
        (level == Level::Low, Some(net))
    }

    fn requests(&self) -> u32 {
        self.int_raw & self.int_ena
    }
}

impl Model for RtcCntl {
    fn read(&mut self, offset: u32, bus: &mut BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            SLP_TIMER1 => self.target_high,
            TIME_UPDATE => self.time_update,
            TIME_LOW0 => self.times[0] as u32,
            TIME_HIGH0 => (self.times[0] >> 32) as u32,
            TIME_LOW1 => self.times[1] as u32,
            TIME_HIGH1 => (self.times[1] >> 32) as u32,
            // Those that can only be written read 0: ESP-IDF's `rwdt_ll_feed`
            // and `rwdt_ll_clear_intr_status` read and write them to set one
            // bit.
            STATE0 | SLP_REJECT_CAUSE | SLP_WAKEUP_CAUSE | INT_CLR | INT_ENA_W1TS
            | INT_ENA_W1TC | WDTFEED => 0,
            RESET_STATE => {
                let system = (self.system_cause as u32) << RESET_CAUSE_APPCPU;
                STAT_VECTOR_SEL | self.reset_flags | system | self.cause as u32
            }
            INT_ENA => self.int_ena,
            INT_RAW => self.int_raw,
            INT_ST => self.requests(),
            STORE0..=STORE3 => self.stores[(offset - STORE0) as usize / 4],
            STORE4..=STORE7 => self.stores[4 + (offset - STORE4) as usize / 4],
            CLK_CONF => self.clk_conf,
            SLOW_CLK_CONF => {
                let count = self.slow.count(bus.time());
                let waits = self.next_edge.is_some_and(|edge| count < edge);
                self.slow_clk_conf | if waits { SLOW_CLK_NEXT_EDGE } else { 0 }
            }
            WDTCONFIG0..=WDTCONFIG4 => self.watchdog.conf[((offset - WDTCONFIG0) / 4) as usize],
            WDTWPROTECT => self.watchdog.key,
            SWD_CONF => self.super_watchdog.read(),
            SWD_WPROTECT => self.super_watchdog.key,
            DATE => self.date,
            _ => self.kept[kept(offset).ok_or(Refused::NoModel)?],
        })
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        match offset {
            OPTIONS0 => self.options_set(value, bus)?,
            SLP_TIMER1 => {
                self.target_high = value & SLP_VAL_HI;
                if value & MAIN_TIMER_ALARM_EN != 0 {
                    self.alarm_set(bus.time())?;
                }
            }
            TIME_UPDATE => {
                self.time_update = value & (7 << 27);
                if value & TIME_UPDATE_NOW != 0 {
                    self.time_log(bus.time());
                }
            }
            STATE0 if value & !SLP_REJECT_CAUSE_CLR != 0 => {
                return Err(Refused::Unmodelled("sleep, or an interrupt by RTC_CNTL_STATE0_REG"));
            }
            RESET_STATE if (value ^ STAT_VECTOR_SEL) & (0xF << 12 | 3 << 18 | 3 << 24) != 0 => {
                return Err(Refused::Unmodelled("another reset vector, or a halt after a reset"));
            }
            RESET_STATE => self.reset_flags &= !(value >> ALL_RESET_FLAG_CLR),
            // There is no cause of a rejected sleep.
            STATE0 => {}
            TIME_LOW0 | TIME_HIGH0 | TIME_LOW1 | TIME_HIGH1 | INT_RAW | INT_ST
            | SLP_REJECT_CAUSE | SLP_WAKEUP_CAUSE => return Err(READ_ONLY),
            INT_ENA => self.int_ena = value & INTERRUPTS,
            INT_ENA_W1TS => self.int_ena |= value & INTERRUPTS,
            INT_ENA_W1TC => self.int_ena &= !value,
            INT_CLR => self.int_raw &= !value,
            STORE0..=STORE3 => self.stores[(offset - STORE0) as usize / 4] = value,
            STORE4..=STORE7 => self.stores[4 + (offset - STORE4) as usize / 4] = value,
            CLK_CONF => self.clocks_set([value & CLK_CONF_BITS, self.slow_clk_conf], bus)?,
            SLOW_CLK_CONF => {
                let conf = value & (ANA_CLK_DIV_VLD | ANA_CLK_DIV);
                self.clocks_set([self.clk_conf, conf], bus)?;
                if value & SLOW_CLK_NEXT_EDGE != 0 {
                    self.next_edge = Some(self.slow.count(bus.time()) + 1);
                }
            }
            SW_CPU_STALL => {
                self.kept_set(offset, value)?;
                self.stall_check()?;
            }
            WDTWPROTECT => self.watchdog.key = value,
            // "Will be ignored" (section 12.2.2.3).
            WDTCONFIG0..=WDTFEED if self.watchdog.key != KEY => {}
            WDTCONFIG0..=WDTFEED => {
                self.watchdog.write(offset, value, self.slow.count(bus.time()))?;
                self.watchdog_update(bus);
            }
            SWD_WPROTECT => self.super_watchdog.key = value,
            SWD_CONF if self.super_watchdog.key != SWD_KEY => {}
            SWD_CONF => self.super_watchdog.write(value, bus.time()),
            DATE => self.date = value & 0x0FFF_FFFF,
            _ => self.kept_set(offset, value)?,
        }
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.requests() != 0) << self.source
    }

    /// Another peripheral asks for a reset.
    fn signal(&mut self, [code, length]: [u32; 2], bus: &mut BusCx) {
        let cause = Cause::OTHERS.into_iter().find(|&cause| cause as u32 == code);
        let cause = cause.expect("the reset has a cause");
        self.reset_start(cause, Time::from_ps(length.into()), bus);
    }

    fn reset(&mut self, initial: &Self, cause: Reset, bus: &mut BusCx) {
        let now = bus.time();
        let started = self.resetting.take();
        // A reset that comes from outside the chip is one of the chip.
        let started = started.filter(|_| !is_chip_reset(cause));
        let (cause, length) = started.unwrap_or((Cause::Chip, Time::ZERO));
        if cause.reach() == Reach::System {
            let slow = self.slow;
            let times = self.times;
            self.clone_from(initial);
            // "any reset / sleep other than power-up reset will not stop or
            // reset the RTC timer" (section 9.3.3).
            if cause == Cause::Chip {
                self.slow = Counted::new(self.slow.beat(), now);
            } else {
                (self.slow, self.times) = (slow, times);
                self.slow.switch(initial.slow.beat(), now);
            }
            self.super_watchdog.fed = now;
            self.super_watchdog.has_reset = cause == Cause::SuperWatchdog;
        }
        self.cause = cause;
        self.system_cause = cause;
        self.reset_flags = if cause == Cause::Chip { 0 } else { ALL_RESET_FLAG };
        self.length = length;
        self.clocks_publish(bus);
    }
}

/// Hold the chip in reset as long as the reset lasts and as CHIP_EN is low, and
/// then follow CHIP_EN and the RTC timer.
pub(crate) async fn run(cx: Cx<Block<RtcCntl>>) {
    cx.access(|block, bus| block.model.clocks_publish(bus));
    let is_held = cx.running_since().is_none();
    if is_held {
        let length = cx.regs(|block| std::mem::take(&mut block.model.length));
        let end = cx.access(|_, bus| bus.time()) + length;
        cx.until(cycle_of(&cx, end).max(cx.now() + 1)).await;
        while let (true, Some(net)) = cx.access(|block, bus| block.model.is_off(bus)) {
            cx.changed(net).await;
        }
        cx.access(|block, bus| {
            // The RTC starts as CHIP_EN goes high.
            if block.model.cause == Cause::Chip {
                block.model.slow = Counted::new(block.model.slow.beat(), bus.time());
                block.model.super_watchdog.feed(bus.time());
            }
            if block.model.time_update & TIMER_SYS_RST != 0 {
                block.model.time_log(bus.time());
            }
            bus.reset_release();
        });
    }
    // The GPIO samples the strapping pins as the chip comes out of its reset.
    cx.running().await;
    cx.until(cx.now() + 1).await;
    cx.access(|block, bus| block.model.watchdog_update(bus));
    let (mut is_off, net) = cx.access(|block, bus| block.model.is_off(bus));
    loop {
        if is_off {
            cx.access(|block, bus| block.model.reset_start(Cause::Chip, Time::ZERO, bus));
        }
        let due = cx.access(|block, bus| block.model.advance(bus));
        let waits = [
            Some(cx.written()),
            Some(cx.clock_changed()),
            due.map(|time| cx.until(cycle_of(&cx, time))),
        ];
        let waits = waits.into_iter().flatten().chain(net.map(|net| cx.changed(net)));
        first(waits).await;
        if net.is_some() {
            (is_off, _) = cx.access(|block, bus| block.model.is_off(bus));
        }
    }
}
