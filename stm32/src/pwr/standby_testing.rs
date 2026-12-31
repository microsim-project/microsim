//! The bench of the Standby tests, which the chips share.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::Fault;
use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::Config;

pub(super) const PWR: u32 = 0x4000_7000;
pub(super) const IWDG: u32 = 0x4000_3000;
pub(super) const RTC: u32 = 0x4000_2800;
pub(super) const RCC_CR: u32 = 0x4002_1000;
pub(super) const RCC_APBENR1: u32 = 0x4002_103C;
pub(super) const RCC_CSR1: u32 = 0x4002_105C;
pub(super) const RCC_CSR2: u32 = 0x4002_1060;
pub(super) const DBG_CR: u32 = 0x4001_5804;
pub(super) const GPIOA: u32 = 0x5000_0000;

/// RCC_APBENR1's bits: the RTC, USART2, I2C1, DBG and PWR. RM0490 rev 6
/// section 6.4.14.
pub(super) const APB1: u32 = 1 << 10 | 1 << 17 | 1 << 21 | 1 << 27 | 1 << 28;

/// Two words at the ends of the SRAM: the first has the firmware go into
/// Standby.
pub(super) const GO: u32 = 0x2000_0000;
pub(super) const LAST: u32 = 0x2000_2FFC;

/// Drives PA5 high, and goes into deep sleep once the test sets [`GO`].
const FIRMWARE: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0x40021034   @ RCC_IOPENR
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x50000018   @ GPIOA_BSRR
        movs r1, #0x20        @ PA5
        str r1, [r0]
        ldr r0, =0x50000000   @ GPIOA_MODER: PA5 an output
        ldr r1, =0xEBFFF7FF
        str r1, [r0]
        ldr r0, =0x20000000
        ldr r2, =0xE000ED10   @ SCR
        movs r3, #4           @ SLEEPDEEP
        str r3, [r2]
    wait:
        ldr r1, [r0]
        cmp r1, #0
        beq wait
        wfi
        b wait
    "
);

pub(super) struct Bench {
    pub mcu: Standalone,
    pub pa0: DriverId,
    pub nrst: DriverId,
}

/// The chip of `config`, set up as a chip whose deep sleep is Standby,
/// with PA0 driven low from outside and enabled as WKUP1, and a driver on NRST
/// that lets it go.
pub(super) fn on(config: Config) -> Bench {
    let config = config.params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    let part = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(part, mcu.rails);
    let [pa0, nrst] = ["PA0", "PF2"].map(|pin| {
        let net = mcu.pad(pin).unwrap();
        mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER)
    });
    mcu.drive(pa0, Drive::Low);
    let mut b = Bench { mcu, pa0, nrst };
    b.after(Time::from_us(10)).set(RCC_APBENR1, APB1);
    b.set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY).set(PWR + reg::CR3, EIWUL | 1);
    b
}

impl Bench {
    pub fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    pub fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    pub fn run(&mut self, time: Time) -> Result<Stop, Fault> {
        let end = self.mcu.sim.now() + time;
        self.mcu.advance_to(end)
    }

    pub fn after(&mut self, time: Time) -> &mut Self {
        assert_eq!(self.run(time), Ok(Stop::Deadline));
        self
    }

    /// Have the firmware go into Standby, and run for 10 µs.
    pub fn sleep(&mut self) -> Result<Stop, Fault> {
        self.set(GO, 1).run(Time::from_us(10))
    }

    #[track_caller]
    pub fn standby(&mut self) -> &mut Self {
        assert_eq!(self.sleep(), Ok(Stop::Deadline));
        assert!(self.off(), "the chip is in Standby");
        self
    }

    pub fn level(&self, pin: &str) -> Level {
        self.mcu.nets().level(self.mcu.pad(pin).unwrap())
    }

    /// Whether PA5 is let go: the firmware does not run.
    pub fn off(&self) -> bool {
        self.level("PA5") == Level::Floating
    }

    /// Raise PA0, and return when it rose.
    pub fn press(&mut self) -> Time {
        self.mcu.drive(self.pa0, Drive::High);
        self.mcu.sim.now()
    }

    /// When a pin last went to `level`.
    pub fn went(&self, pin: &str, level: Level) -> Time {
        let history = self.mcu.nets().history(self.mcu.pad(pin).unwrap());
        history.iter().rev().find(|&&(_, to)| to == level).unwrap().0
    }

    /// PWR's register at `offset`, with PWR's clock enabled as a reset leaves
    /// it disabled.
    pub fn pwr(&mut self, offset: u32) -> u32 {
        self.set(RCC_APBENR1, APB1).read(PWR + offset)
    }
}
