//! A clock output of RCC, MCO or MCO2, up to the port that carries it, or LSCO:
//! RM0490 rev 6 section 6.2.13 on the C0, RM0444 rev 6 section 5.2.15 on the
//! G0, and RM0456 rev 7 section 11.4.22 on the U5, whose outputs do as the
//! C0's.
//!
//! RCC says which clock its registers select, and the [`Output`] drives it on a
//! net inside the chip as one [`Drive::Clock`], which the port passes on to the
//! pin (see `crate::gpio`). It starts with the clock's next rising edge, and
//! a divided clock is divided from there. An oscillator that starts has its
//! first rising edge when it is ready, and the output is low until then.
//!
//! How an output changes from one clock to another is one of its [`Traits`].
//! The manuals warn: "This clock output may have some truncated cycles at
//! startup or during MCO clock source switching" (RM0490 rev 6 section 6.4.3,
//! RM0444 rev 6 section 5.4.3). The STM32's MCO changes at once: a revision B
//! STM32G071 on a NUCLEO-G071RB cuts the half it is in short, and has the new
//! clock at the level it is at, whether that is another oscillator, SYSCLK
//! over another MCOPRE or no clock. Other outputs end the high half they are
//! in, and go on with the next rising edge of the new clock.
//!
//! RCC puts other clocks on nets of their own in the same way, for the timers
//! to capture: RTCCLK, the HSE over 32, the LSI and the LSE, and on the U5 its
//! other oscillators and the RNG's clock, and for the CRS. A net whose clock is
//! off is at a level nobody knows.
//!
//! With no clock, the output drives its idle level. On the C0 that is a level
//! nobody knows, as RM0490 does not say what a pin with the output's alternate
//! function does then. A revision B STM32G071 on a NUCLEO-G071RB drives MCO
//! low with MCOSEL at 0, and with any clock it selects off, and LSCO low while
//! its clock is off, so the G0 drives them low. LSCO drives its pin itself,
//! and lets go of it at once as it is switched off.
// TODO: measure on hardware how the output starts.

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Square};
use microsim_core::sim::{Rate, Time};
use microsim_core::units::Frequency;

use crate::Context;

/// The signals of the clock outputs.
pub const MCO: &str = "RCC_MCO";
pub const MCO2: &str = "RCC_MCO2";

/// The signal that is high while LSCO has its pin, for the ports to let go of
/// it.
pub const LSCO_PIN: &str = "RCC_LSCO_PIN";

/// The signals of the clocks that only the timers read: RM0490 rev 6 section
/// 6.2.14.
pub const RTCCLK: &str = "RCC_RTCCLK";
pub const HSE_32: &str = "RCC_HSE_32";
pub const LSI: &str = "RCC_LSI";
pub const LSE: &str = "RCC_LSE";

/// More of them on the U5: RM0456 rev 7 tables 564, 578 and 609, and the HSI48
/// for the CRS. RCC_CCIPR1's
/// TIMICSEL selects the MSI that is divided.
pub const MSIS: &str = "RCC_MSIS";
pub const MSIK: &str = "RCC_MSIK";
pub const HSI16: &str = "RCC_HSI16";
pub const HSI48: &str = "RCC_HSI48";
pub const MSI_1024: &str = "RCC_MSI_1024";
pub const MSI_4: &str = "RCC_MSI_4";
pub const HSI_256: &str = "RCC_HSI_256";

/// The signal of the clock that RCC_CCIPR2's RNGSEL has for the U5's RNG.
pub const RNG: &str = "RCC_RNG";

/// The signal of the clock that RCC_CCIPR2's SAESSEL has for the U5's SAES.
pub const SAES: &str = "RCC_SAES";

/// The signal of USB_ker_ck, which RCC_CCIPR1's ICLKSEL selects for the U5's
/// USB.
pub const USB: &str = "RCC_USB";

/// The signal of the clock that RCC_CCIPR2's OTGHSSEL has for the PHY of the
/// OTG_HS.
pub const OTG_HS_PHY: &str = "RCC_OTG_HS_PHY";

/// What refuses Stop mode while an output has a clock.
pub const IN_STOP: PeripheralFault = PeripheralFault::Unmodelled {
    what: "Stop mode with a clock output on (RCC_CFGR MCOSEL), whose level then the manual does \
           not give",
};

/// A clock that an output can carry: `hz` over `divider`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Source {
    hz: u64,
    divider: u32,
    edges: Edges,
}

/// Which edges a clock has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Edges {
    /// Those of SYSCLK, which the chip's clock has or divides, after it has
    /// changed this often.
    SysClk(u32),
    /// Those of an oscillator that has its first at this time.
    From(Time),
}

impl Source {
    /// SYSCLK, at `rate` over `divider`, after `changes` changes.
    pub fn sysclk((rate, divider): (Rate, u64), changes: u32) -> Source {
        Source { hz: rate.hz, divider: 1, edges: Edges::SysClk(changes) }.divided_by(divider)
    }

    /// A clock with the edges of an oscillator, at `rate` over `divider`, that
    /// is or will be ready at `ready`.
    pub fn from_ready((rate, divider): (Rate, u64), ready: Time) -> Source {
        Source { hz: rate.hz, divider: 1, edges: Edges::From(ready) }.divided_by(divider)
    }

    /// An oscillator at `rate` over `divider` that is or will be ready at
    /// `ready`. It is `None` for one that is off, which is refused: RM0490
    /// does not have the output start it, nor say what it carries then.
    pub fn oscillator(rate: (Rate, u64), ready: Option<Time>) -> Result<Source, PeripheralFault> {
        let Some(ready) = ready else {
            return Err(PeripheralFault::Unmodelled {
                what: "a clock output (RCC_CFGR MCOSEL) of a clock that is off",
            });
        };
        Ok(Source::from_ready(rate, ready))
    }

    /// This clock over `divider` more.
    #[must_use]
    pub fn divided_by(self, divider: u64) -> Source {
        let divider = u32::try_from(divider).expect("RCC's dividers are small");
        Source { divider: self.divider * divider, ..self }
    }

    /// This clock, low until its second rising edge after `time`, and from then
    /// on as it was. SYSCLK is left as it is.
    #[must_use]
    pub fn from_second_rise_after(self, time: Time) -> Source {
        let Edges::From(ready) = self.edges else { return self };
        let square = Square::new(Frequency::from_hz(self.hz), ready);
        let second = square.rises().nth_after(time, 2).expect("the clock goes on");
        Source { edges: Edges::From(second), ..self }
    }

    /// The clock as it is at `now`, an edge of the chip's clock: an oscillator
    /// with the phase it has had since it was ready, divided from there, and
    /// SYSCLK from a rising edge at `now`.
    fn drive_now(self, now: Time) -> Drive {
        let start = match self.edges {
            Edges::SysClk(_) => now,
            Edges::From(ready) => ready,
        };
        Drive::Clock(Square::new(Frequency::from_hz(self.hz), start).divided_by(self.divider))
    }

    /// The clock from its first rising edge at or after `now`, an edge of the
    /// chip's clock, on.
    fn drive_from(self, now: Time) -> Drive {
        let frequency = Frequency::from_hz(self.hz);
        let start = match self.edges {
            Edges::SysClk(_) => now,
            Edges::From(ready) => {
                let rise = Square::new(frequency, ready).rise_at_or_after(now);
                rise.expect("the clock goes on")
            }
        };
        Drive::Clock(Square::new(frequency, start).divided_by(self.divider))
    }
}

/// What an output does with its net.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Carried {
    /// It leaves it undriven.
    Released,
    /// It has no clock, and drives its idle level.
    NoClock,
    Clock(Source),
}

/// What an output does where the manuals leave it open.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Traits {
    /// What it drives with no clock.
    pub idle: Drive,
    /// It changes from one clock to another at once. Otherwise it ends the
    /// high half it is in, and goes on with the next rising edge of the new
    /// clock.
    pub at_once: bool,
}

impl Traits {
    /// Those of an output that has not been measured: at a level nobody knows
    /// with no clock, and no high half cut short.
    pub const UNMEASURED: Traits = Traits { idle: Drive::Unknown, at_once: false };
}

/// A clock output, on its net.
#[derive(Debug)]
pub struct Output {
    net: NetId,
    driver: DriverId,
    /// The number of its wait among RCC's.
    wait: u64,
    /// It waits for the end of the high half it is in.
    waits: bool,
    carried: Carried,
    traits: Traits,
}

impl Output {
    /// The output on the net of `signal`, such as `"RCC_MCO"`, with no clock,
    /// and `traits`. RCC keeps the number `wait` for its wait.
    pub fn new(signal: &str, wait: u64, traits: Traits, cx: &mut Context) -> Output {
        let net = cx.signal(signal);
        // Nothing outside the chip loads the net.
        let driver = cx.sim.driver_add(net, Electrical::PLACEHOLDER);
        let now = cx.sim.now();
        cx.sim.nets_mut().drive(driver, traits.idle, now);
        Output { net, driver, wait, waits: false, carried: Carried::NoClock, traits }
    }

    /// An output with `traits` that drives `net` with `driver` itself, and has
    /// left it undriven so far. RCC keeps the number `wait` for its wait.
    pub fn on_net(net: NetId, driver: DriverId, wait: u64, traits: Traits) -> Output {
        Output { net, driver, wait, waits: false, carried: Carried::Released, traits }
    }

    /// Carry `source`, or no clock, as RCC is polled: see [`Output::carry`].
    pub fn follow(&mut self, source: Option<Source>, waker: Option<&Waker>, cx: &mut BusCx) {
        self.carry(source.map_or(Carried::NoClock, Carried::Clock), waker, cx);
    }

    /// Carry `what`, as RCC is polled. Unless the output changes at once, have
    /// the chip poll RCC again when it is low, if it is not, and it is not to
    /// let go of the net.
    pub fn carry(&mut self, what: Carried, waker: Option<&Waker>, cx: &mut BusCx) {
        if std::mem::take(&mut self.waits) {
            cx.wait(WaitRequest::Cancel(self.wait, WaitFor::Net(self.net)));
        }
        if what == self.carried {
            return;
        }
        if !self.traits.at_once
            && what != Carried::Released
            && cx.nets.level(self.net) == Level::High
            && let Some(waker) = waker
        {
            cx.wait(WaitRequest::Wait(self.wait, WaitFor::Net(self.net), waker.clone()));
            self.waits = true;
            return;
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let drive = match what {
            Carried::Released => Drive::HighZ,
            Carried::NoClock => self.traits.idle,
            Carried::Clock(source) if self.traits.at_once => source.drive_now(now),
            Carried::Clock(source) => source.drive_from(now),
        };
        cx.pass_on(self.driver, drive);
        self.carried = what;
    }

    /// Go on as before after a reset of the chip, which has forgotten the
    /// waits.
    pub fn wait_forget(&mut self) {
        self.waits = false;
    }

    /// Carry no clock, as after a reset of the chip, which has forgotten the
    /// waits.
    pub fn reset(&mut self, cx: &mut BusCx) {
        (self.carried, self.waits) = (Carried::NoClock, false);
        cx.pass_on(self.driver, self.traits.idle);
    }
}

#[cfg(all(test, feature = "stm32c0", feature = "stm32g0"))]
mod tests;
