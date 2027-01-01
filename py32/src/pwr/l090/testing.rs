//! The bench of the tests of the PY32L090's deep sleep.
//!
//! The firmware drives PB5 high while it runs, and low right before it goes
//! into deep sleep, which it does once the test sets [`GO`]. It runs with
//! PRIMASK set, so that an interrupt wakes it without a handler.

use microsim_asm::thumb_asm;
use microsim_core::Fault;
use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{DriverId, Level};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::py32l090::{self, Standalone};
use crate::{Config, testing};

pub const PWR: u32 = 0x4000_7000;
pub const RCC_CR: u32 = 0x4002_1000;
pub const RCC_ICSCR: u32 = 0x4002_1004;
pub const RCC_CFGR: u32 = 0x4002_1008;
pub const RCC_BDCR: u32 = 0x4002_105C;
pub const GPIOA: u32 = 0x5000_0000;
pub const EXTI: u32 = 0x4001_0400;
pub const GO: u32 = 0x2000_0000;

/// PWR_CR1's VR_MODE, RM section 5.4.1.
pub const LPR: u32 = 0b01 << 9;
pub const DLPR: u32 = 0b10 << 9;

const FIRMWARE: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0x40021034   @ RCC_IOPENR
        movs r1, #0xF
        str r1, [r0]
        ldr r0, =0x50000400   @ GPIOB
        movs r4, #0x20        @ PB5
        lsls r5, r4, #16
        str r4, [r0, #0x18]   @ BSRR
        ldr r1, =0xFFFFF7FF   @ MODER: PB5 an output
        str r1, [r0]
        ldr r1, =0xE000E100   @ NVIC_ISER
        ldr r2, =0x61861025   @ those that can wake the chip
        str r2, [r1]
        ldr r1, =0xE000ED10   @ SCR
        movs r2, #4           @ SLEEPDEEP
        str r2, [r1]
        ldr r3, =0x20000000
        movs r2, #0
    wait:
        ldr r1, [r3]
        cmp r1, #0
        beq wait
        str r2, [r3]
        str r5, [r0, #0x18]
        wfi
        str r4, [r0, #0x18]
        b wait
    "
);

pub struct Asleep {
    pub mcu: Standalone,
    pub pa1: DriverId,
    pub nrst: DriverId,
}

/// A chip with PA1, which is WKUP4, an input under EXTI's line 1 for rising
/// edges and driven low from outside, and a driver on NRST that lets it go.
pub fn on(config: Config) -> Asleep {
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    let part = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(part, mcu.rails);
    let [pa1, nrst] = ["PA1", "PD13"].map(|pin| {
        let net = mcu.pad(pin).unwrap();
        mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER)
    });
    mcu.drive(pa1, Drive::Low);
    let mut b = Asleep { mcu, pa1, nrst };
    b.after(Time::from_us(20)).modify(testing::RCC_APBENR1, 0, 1 << 28);
    b.modify(GPIOA, 0b11 << 2, 0).set(EXTI, 1 << 1).modify(EXTI + 0x18, 0, 1 << 1);
    b
}

pub fn bench() -> Asleep {
    on(Config::new(py32l090::device()))
}

impl Asleep {
    #[track_caller]
    pub fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    #[track_caller]
    pub fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    #[track_caller]
    pub fn modify(&mut self, addr: u32, clear: u32, set: u32) -> &mut Self {
        let value = self.read(addr) & !clear | set;
        self.set(addr, value)
    }

    /// Set PWR_CR1 to `bits` besides its reset value, without `clear`.
    #[track_caller]
    pub fn cr1(&mut self, clear: u32, bits: u32) -> &mut Self {
        self.set(PWR + reg::CR1, CR1_RESET & !clear | bits)
    }

    pub fn run(&mut self, time: Time) -> Result<Stop, Fault> {
        let end = self.mcu.now() + time;
        self.mcu.advance_to(end)
    }

    #[track_caller]
    pub fn after(&mut self, time: Time) -> &mut Self {
        assert_eq!(self.run(time), Ok(Stop::Deadline));
        self
    }

    /// Have the firmware go into deep sleep.
    #[track_caller]
    pub fn sleep(&mut self) -> &mut Self {
        self.set(GO, 1).after(Time::from_us(50));
        assert_ne!(self.level("PB5"), Level::High, "nothing woke the chip");
        self
    }

    /// The text of the fault that going into deep sleep raises.
    #[track_caller]
    pub fn refused(&mut self) -> String {
        self.set(GO, 1).run(Time::from_us(50)).unwrap_err().to_string()
    }

    pub fn level(&self, pin: &str) -> Level {
        self.mcu.nets().level(self.mcu.pad(pin).unwrap())
    }

    /// Raise PA1, and give the time until the firmware runs, which it does
    /// within `within`.
    #[track_caller]
    pub fn wake(&mut self, within: Time) -> Time {
        let pressed = self.mcu.now();
        self.mcu.drive(self.pa1, Drive::High);
        self.after(within);
        assert_eq!(self.level("PB5"), Level::High, "the chip runs");
        let history = self.mcu.nets().history(self.mcu.pad("PB5").unwrap());
        history.iter().rev().find(|&&(_, to)| to == Level::High).unwrap().0 - pressed
    }

    /// Change the clock to the MSI, and go into low-power run mode.
    pub fn low_power_run(&mut self) -> &mut Self {
        self.modify(RCC_CR, 0, 1 << 7).after(Time::from_us(10)).set(RCC_CFGR, 0b101);
        self.cr1(0, LPMS_LPRUN).cr1(0, LPMS_LPRUN | LPR)
    }
}
