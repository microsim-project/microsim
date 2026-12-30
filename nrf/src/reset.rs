//! The reset logic, which has no registers: POWER's RESETREAS says what it did.
//!
//! 4413_417 v1.11 section 5.3.6. The core asks for a soft reset through
//! AIRCR.SYSRESETREQ. How long the chip stays in reset the document does not
//! say, so it leaves it at the next cycle. After power-on it runs at once,
//! while the chip takes a millisecond or more (tPOR, section 5.3.8.3).
//!
//! P0.18 is the reset pin, nRESET, if both PSELRESET registers of the UICR say
//! so. A low level on it holds the chip in reset, from a cycle on. It has a
//! pull-up, as the time tPINR that the chip needs to pull up a capacitor there
//! tells: 32.5 ms for 500 nF. That is 5 times RPU for the capacitor. A pin that
//! is low since power-on extends the power-on reset.
//!
//! In System OFF it leaves the chip in reset, until a low level on the pin
//! resets it after that cause. [`crate::power`] has the rest of that mode.
//!
//! The logic also tells the GPIO which pins the UICR takes from it, the reset
//! pin and those of the NFC antenna.
//!
//! A lockup of the core stops the run with a fault, where the chip resets
//! itself.
//!
//! A reset starts the function again, so that it keeps nothing of its own. It
//! works out from the pin's history what is left to do.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Rails, Thresholds};
use microsim_core::sim::{self, Clock, Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::PadDrivers;

use crate::pads::{NRESET, pin_change};

/// PSELRESET0, PSELRESET1 and NFCPINS of the UICR.
const PSELRESET: [u32; 2] = [0x1000_1200, 0x1000_1204];
const NFCPINS: u32 = 0x1000_120C;
/// CONNECT of PSELRESET: disconnected.
const DISCONNECTED: u32 = 1 << 31;
/// PORT and PIN.
const PIN: u32 = 0x3F;
/// P0.18.
const NRESET_PIN: u32 = 18;
/// PROTECT of NFCPINS: "Operation as NFC antenna pins."
const NFC: u32 = 1;
/// P0.09 and P0.10 (section 7.1).
const NFC_PINS: [usize; 2] = [9, 10];

/// What a finding of the reset pin names as having noticed it.
const BY: &str = "the nRESET pin";

/// The reset pin: its net, what reads it, and what pulls it up.
#[derive(Clone, Copy)]
struct Pin {
    net: NetId,
    input: InputId,
    driver: DriverId,
}

#[derive(Clone)]
pub(crate) struct Logic {
    /// `None` if the package has no such pin.
    pin: Option<Pin>,
}

impl MemoryMapped for Logic {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the reset logic has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the reset logic has no registers")
    }
}

impl Registers for Logic {
    fn reset_requested(&mut self, bus: &mut BusCx) -> bool {
        bus.hold_in_reset(Reset::Software);
        true
    }
}

/// The reset logic of the chip being built, with nRESET on `net`.
pub(crate) fn new(
    sim: &mut sim::Builder,
    rails: Rails,
    net: Option<NetId>,
    thresholds: &[(f64, Thresholds)],
    drivers: &PadDrivers,
) -> Async<Logic> {
    let pin = net.map(|net| {
        let now = sim.now();
        let input = sim.nets_mut().input_add(net, rails, thresholds.to_vec(), now);
        Pin { net, input, driver: sim.driver_add(net, drivers.of(NRESET)) }
    });
    Async::new(Logic { pin }, run)
}

async fn run(cx: Cx<Logic>) {
    let has_pin = uicr_load(&cx).await;
    let pin = cx.regs(|logic| logic.pin).filter(|_| has_pin);
    let Some(Pin { net, input, driver }) = pin else {
        released(&cx).await;
        return;
    };
    cx.drive(driver, Drive::PullUp);
    // The pull-up acts after this poll.
    cx.clocks(1).await;
    let powered = cx.powered_at();
    loop {
        let changed = cx.changed(net);
        let now = cx.now();
        let state = cx.nets(|nets, clock| {
            state(nets.reading_stretches(input, clock.time_of_edge(now)), clock, powered, now)
        });
        match state {
            State::Low(cause) => {
                cx.access(|_, bus| bus.hold_in_reset(cause));
                changed.await;
            }
            State::Starting { cause, release } => {
                // Resets the chip if a pulse came and went unseen.
                cx.access(|_, bus| bus.hold_in_reset(cause));
                if first([cx.until(release), changed]).await.0 == 0 {
                    cx.access(|_, bus| bus.reset_release());
                }
            }
            State::Running => {
                released(&cx).await;
                changed.await;
            }
            State::Unclear(level, at) => {
                if let Some(finding) = Finding::unclear_input(level, net, at, BY) {
                    cx.report(finding);
                }
                changed.await;
            }
        }
    }
}

/// Read the UICR, and tell the GPIO which pins it takes. Returns whether P0.18
/// is the reset pin.
async fn uicr_load(cx: &Cx<Logic>) -> bool {
    let mut words = [0; 3];
    for (word, address) in words.iter_mut().zip([PSELRESET[0], PSELRESET[1], NFCPINS]) {
        *word = cx.bus_read(address, Size::Word).await.expect("the UICR is memory");
    }
    let [first, second, nfc] = words;
    // "If values are not the same, there will be no nRESET function exposed on
    // a GPIO."
    let has_pin = first == second && first & DISCONNECTED == 0;
    if has_pin && first & PIN != NRESET_PIN {
        cx.fault(PeripheralFault::Undefined { what: "a PSELRESET of another pin than P0.18" });
    }
    cx.access(|_, bus| {
        if has_pin {
            let by = "the GPIO of P0.18, which PSELRESET makes the reset pin,";
            pin_change(bus, NRESET_PIN as usize, |pin| pin.reserved = Some(by));
        }
        if nfc & NFC != 0 {
            let by = "the GPIO of P0.09 and P0.10, which UICR.NFCPINS gives to the NFC antenna,";
            for pin in NFC_PINS {
                pin_change(bus, pin, |pin| pin.reserved = Some(by));
            }
        }
    });
    has_pin
}

/// Let the chip out of a reset that holds it, a cycle after it began at the
/// earliest. System OFF is POWER's to end.
async fn released(cx: &Cx<Logic>) {
    let is_off = cx.last_reset().is_some_and(|(cause, _)| cause == Reset::Standby);
    if cx.running_since().is_none() && !is_off {
        cx.clocks(1).await;
        cx.access(|_, bus| bus.reset_release());
    }
}

/// What is to be done about the pin.
enum State {
    /// It is low: hold the chip in reset after this cause.
    Low(Reset),
    /// It has risen: hold the chip in reset until cycle `release`.
    Starting { cause: Reset, release: u64 },
    /// It does not hold the chip in reset.
    Running,
    /// It has a level that nobody knows, since this time.
    Unclear(Level, Time),
}

/// What is to be done at cycle `now` of `clock`, with `stretches` what the pin
/// has read as, newest first.
fn state(
    mut stretches: impl Iterator<Item = (Time, Level)>,
    clock: &Clock,
    powered: Time,
    now: u64,
) -> State {
    let cause = |fell: Time| if fell <= powered { Reset::PowerOn } else { Reset::External };
    let (at, level) = stretches.next().expect("an input is always in a stretch");
    match level {
        Level::Low => State::Low(cause(at)),
        Level::High => {
            let Some((fell, Level::Low)) = stretches.next().filter(|_| at > powered) else {
                return State::Running;
            };
            let release = clock.edge_at_or_after(at).max(clock.edge_at_or_after(fell) + 1);
            match release > now {
                true => State::Starting { cause: cause(fell), release },
                false => State::Running,
            }
        }
        Level::Floating | Level::Unknown | Level::Conflict => State::Unclear(level, at),
    }
}
