//! The clocks on the pins and the serial interface of the ADF: RM0456 rev 7
//! sections 40.4.3 and 40.4.5.
//!
//! The interface takes a bit at each edge of the clock that the filter wants:
//! of the clock generator's own one as the LF_MASTER, or of the one on the pin
//! in the normal SPI mode. In the Manchester modes it tells long gaps between
//! two transitions from short ones by STH, and has the bits from that.

use std::future::{Future, poll_fn};
use std::pin::pin;
use std::task::{Context, Poll};

use microsim_core::peripheral::task::{Cx, Wait};
use microsim_core::sim::net::{Drive, NetId, Square};
use microsim_core::sim::{Time, first};
use microsim_core::units::Frequency;
use microsim_core::{Finding, PeripheralFault};

use super::{BY, CCK0DIR, CCK0EN, CCK1DIR, CCK1EN, CCKDIV, Enable, Regs, field, undefined};

// MDF_SITFxCR, section 40.8.3.
pub const SITFEN: u32 = 1 << 0;
pub const SCKSRC: u32 = 0b11 << 1;
pub const SITFMOD: u32 = 0b11 << 4;
pub const STH: u32 = 0b1_1111 << 8;
pub const SITFCR_BITS: u32 = STH | SITFMOD | SCKSRC | SITFEN;

#[derive(Clone)]
pub struct Serial {
    pub cr: u32,
    pub enable: Enable,
    /// The interface has no clock, or is not synchronised to the Manchester
    /// code.
    pub is_silent: bool,
    sdi: NetId,
}

impl Serial {
    pub fn new(sdi: NetId) -> Serial {
        Serial { cr: STH, enable: Enable::default(), is_silent: false, sdi }
    }

    /// Whether the interface detects that there is no clock: "The clock absence
    /// detection feature is not available in the LF_MASTER SPI mode".
    pub fn has_absence(&self) -> bool {
        field(self.cr, SITFMOD) != 0
    }
}

/// Check what SITFEN starts the interface with, and give the pin whose clock it
/// takes.
pub fn check(cr: u32, ckgcr: u32) -> Result<Option<usize>, PeripheralFault> {
    let mode = field(cr, SITFMOD);
    if mode != 0 && field(cr, STH) < 4 {
        return undefined("a threshold of a serial interface of less than 4 (SITFxCR STH)");
    }
    if mode > 1 {
        return Ok(None);
    }
    let pin = field(cr, SCKSRC) as usize;
    let Some(&direction) = [CCK0DIR, CCK1DIR].get(pin) else {
        return undefined("a reserved clock of a serial interface (SITFxCR SCKSRC)");
    };
    // Table 393.
    let divider = field(ckgcr, CCKDIV) + 1;
    if mode == 0 && divider < 2 || mode == 1 && ckgcr & direction != 0 && divider < 4 {
        return undefined(
            "a processing clock that is less than twice the clock of a serial interface in the \
             LF_MASTER SPI mode, or less than four times in the normal one",
        );
    }
    Ok(Some(pin))
}

/// Run the ADF.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    cx.access(|regs, bus| {
        bus.drive(regs.trgo, Drive::Low);
        bus.drive(regs.detection, Drive::Low);
    });
    let mut controls = Controls::new(&cx);
    let mut pins = [0, 1].map(|index| Box::pin(clock_pin(cx, index)));
    let mut interface = Box::pin(interface(cx));
    poll_fn(|context| {
        loop {
            controls.work();
            for pin in &mut pins {
                let _: Poll<()> = pin.as_mut().poll(context);
            }
            let _: Poll<()> = interface.as_mut().poll(context);
            // What the others have changed.
            controls.work();
            if controls.poll(context).is_pending() {
                return Poll::<()>::Pending;
            }
        }
    })
    .await;
}

/// What is due by itself, by a write or by a trigger.
struct Controls<'a> {
    cx: &'a Cx<Regs>,
    due: Option<(u64, Wait<'a, Regs>)>,
    /// The nets of the triggers.
    nets: [Option<NetId>; 3],
    waits: Vec<Wait<'a, Regs>>,
    /// The frequency of the kernel clock with which the ADF has started.
    hz: Option<u64>,
}

impl<'a> Controls<'a> {
    fn new(cx: &'a Cx<Regs>) -> Controls<'a> {
        let waits = vec![cx.written(), cx.clock_changed()];
        Controls { cx, due: None, nets: [None; 3], waits, hz: None }
    }

    fn work(&mut self) {
        let cx = self.cx;
        let (due, nets, hz) = cx.access(|regs, bus| {
            for index in 0..regs.triggers.len() {
                if regs.triggers[index].net().is_some()
                    && let Err(fault) = regs.trigger_take(index, bus)
                {
                    bus.fault(fault);
                }
            }
            let due = regs.catch_up(bus);
            let nets = [0, 1, 2].map(|index| regs.triggers[index].net());
            (due, nets, (!regs.clock.is_off()).then(|| bus.clock.hz()))
        });
        if self.hz.is_some() && hz.is_some() && self.hz != hz {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a change of the kernel clock of an ADF with CKGDEN set",
            });
        }
        self.hz = hz;
        if self.due.as_ref().map(|&(at, _)| at) != due {
            self.due = due.map(|at| (at, cx.until(at)));
        }
        self.waits.iter_mut().for_each(Wait::renew);
        if self.nets != nets {
            self.nets = nets;
            self.waits.truncate(2);
            self.waits.extend(nets.iter().flatten().map(|&net| cx.changed(net)));
        }
    }

    /// Wait for one of the things that there are to do.
    fn poll(&mut self, context: &mut Context<'_>) -> Poll<()> {
        let due = self.due.iter_mut().map(|(_, wait)| wait);
        for wait in due.chain(&mut self.waits) {
            if pin!(wait).poll(context).is_ready() {
                return Poll::Ready(());
            }
        }
        Poll::Pending
    }
}

/// Wait until the registers are as `is` has them. [`behaviour`] polls all that
/// waits, whatever has changed them.
async fn when(cx: Cx<Regs>, is: impl Fn(&Regs) -> bool) {
    poll_fn(|_| if cx.regs(|regs| is(regs)) { Poll::Ready(()) } else { Poll::Pending }).await;
}

// ---- the clocks ----

/// Whether the clock generator gives pin `index` the clock, and whether the pin
/// is an output: table 392.
fn pin_state(regs: &Regs, index: usize) -> (bool, bool) {
    let (enable, direction) = [(CCK0EN, CCK0DIR), (CCK1EN, CCK1DIR)][index];
    let has_clock = regs.ckgcr & enable != 0 && regs.pins_since.is_some();
    (has_clock, regs.ckgcr & direction != 0)
}

/// The first rising edge of the clock on the pins after `cycle`, where the
/// divider has started at `since`.
fn rising_after(since: u64, divider: u64, cycle: u64) -> u64 {
    since + (cycle + 1).saturating_sub(since).max(1).next_multiple_of(divider)
}

/// Drive CCK0 or CCK1. Its clock starts with a rising edge, and ends after a
/// whole period.
async fn clock_pin(cx: Cx<Regs>, index: usize) {
    let driver = cx.regs(|regs| regs.pins[index].driver);
    loop {
        let (has_clock, is_output) = cx.regs(|regs| pin_state(regs, index));
        if !has_clock {
            cx.drive(driver, if is_output { Drive::Low } else { Drive::HighZ });
            when(cx, |regs| pin_state(regs, index) != (false, is_output)).await;
            continue;
        }
        let divider = cx.regs(|regs| regs.pins_divider());
        let since = cx.regs(|regs| regs.pins_since).expect("the clock runs");
        let start = rising_after(since, divider, cx.now());
        let (hz, period) = cx.nets(|_, clock| (clock.hz(), divider));
        cx.regs(|regs| regs.pins[index].since = Some(start));
        cx.drive(driver, Drive::Low);
        cx.until(start).await;
        let from = cx.nets(|_, clock| clock.time_of_edge(start));
        let square = Square::new(Frequency::from_hz(hz), from);
        let period = u32::try_from(period).expect("the dividers have eleven bits");
        cx.drive(driver, Drive::Clock(square.divided_by(period)));
        when(cx, |regs| !pin_state(regs, index).0).await;
        cx.until(rising_after(start, divider, cx.now().max(start))).await;
        cx.drive(driver, Drive::Low);
        cx.regs(|regs| regs.pins[index].since = None);
    }
}

// ---- the serial interface ----

/// Take the bits while the interface is active.
async fn interface(cx: Cx<Regs>) {
    loop {
        when(cx, |regs| regs.serial.enable.is_active()).await;
        let mode = cx.regs(|regs| field(regs.serial.cr, SITFMOD));
        let mut bits = pin!(async {
            match mode {
                0 => master(cx).await,
                1 => spi(cx).await,
                _ => manchester(cx, mode == 3).await,
            }
        });
        poll_fn(|context| {
            if cx.regs(|regs| !regs.serial.enable.is_active()) {
                return Poll::Ready(());
            }
            bits.as_mut().poll(context)
        })
        .await;
    }
}

/// The last time at which SDI was read, and the times for which it has to be
/// stable around that: tsu(SDI) and th(SDI) of DS14216 rev 5 table 120.
struct Reader {
    cx: Cx<Regs>,
    sdi: NetId,
    setup: Time,
    hold: Time,
    read_at: Option<Time>,
}

impl Reader {
    fn new(cx: Cx<Regs>, setup: Time, hold: Time) -> Reader {
        Reader { cx, sdi: cx.regs(|regs| regs.serial.sdi), setup, hold, read_at: None }
    }

    /// Take the bit at an edge of the clock, which was at `time`, if the filter
    /// wants it.
    fn read(&mut self, is_falling: bool, time: Time) {
        let cx = self.cx;
        self.check();
        let is_wanted = cx.regs(|regs| {
            regs.filter.enable.is_active() && regs.filter.bssel == u32::from(is_falling)
        });
        if !is_wanted {
            return;
        }
        let level = cx.nets(|nets, _| nets.level_at(self.sdi, time));
        if cx.regs(|regs| regs.filter.runs) {
            if let Some(finding) = Finding::unclear_input(level, self.sdi, time, BY) {
                cx.report(finding);
            }
            self.read_at = Some(time);
        }
        cx.access(|regs, bus| regs.bit_take(is_falling, level.bit() == Some(true), bus));
    }

    /// Check the setup and the hold time of the last bit.
    fn check(&mut self) {
        let Some(edge) = self.read_at.take() else { return };
        let finding = self.cx.nets(|nets, _| {
            let change = nets.changes_in(self.sdi, ..edge + self.hold).next_back()?;
            if change.time >= edge {
                Some(Finding::hold_time(self.sdi, change.time, BY))
            } else if change.time + self.setup > edge {
                Some(Finding::setup_time(self.sdi, change.time, BY))
            } else {
                None
            }
        });
        if let Some(finding) = finding {
            self.cx.report(finding);
        }
    }
}

/// The LF_MASTER SPI mode: "the selected clock source is the clock directly
/// provided by the CCKDIV".
async fn master(cx: Cx<Regs>) {
    let index = cx.regs(|regs| field(regs.serial.cr, SCKSRC) as usize);
    let mut reader = Reader::new(cx, Time::from_ps(19_500), Time::ZERO);
    loop {
        when(cx, |regs| pin_state(regs, index).0 && regs.pins[index].since.is_some()).await;
        let (since, divider, is_falling) = cx.regs(|regs| {
            let since = regs.pins[index].since.expect("the pin has the clock");
            (since, regs.pins_divider(), regs.filter.bssel != 0)
        });
        // With an odd divider, CCK falls between two edges of the kernel clock.
        let half = if is_falling { divider.div_ceil(2) } else { 0 };
        let passed = (cx.now() + 1).saturating_sub(since + half);
        let edge = since + half + passed.next_multiple_of(divider);
        cx.until(edge).await;
        if cx.regs(|regs| regs.pins[index].since != Some(since)) {
            continue;
        }
        let time = cx.nets(|_, clock| {
            let time = clock.time_of_edge(edge);
            if is_falling && !divider.is_multiple_of(2) {
                time - Time::from_ps((time - clock.time_of_edge(edge - 1)).as_ps() / 2)
            } else {
                time
            }
        });
        reader.read(is_falling, time);
    }
}

/// How long a count of the processing clock is, and the time of one cycle.
fn processed_time(cx: Cx<Regs>, count: u32) -> Time {
    let divider = cx.regs(|regs| regs.divider());
    let hz = cx.nets(|_, clock| clock.hz());
    Time::from_ps(1_000_000_000_000 * divider * u64::from(count) / hz)
}

fn moment(cx: Cx<Regs>) -> Time {
    cx.access(|_, bus| bus.moment())
}

/// Wait for `net` to change, or for `count` cycles of the processing clock
/// without that. Returns whether it changed.
async fn changed_within(cx: Cx<Regs>, net: NetId, count: u32) -> bool {
    let cycles = cx.regs(|regs| regs.divider()) * u64::from(count);
    let (index, ()) = first([cx.changed(net), cx.until(cx.now() + cycles + 1)]).await;
    index == 0
}

/// The normal SPI mode: "a copy of the clock present on the ADF_CCK0 or
/// ADF_CCK1 pin".
async fn spi(cx: Cx<Regs>) {
    let (net, is_own, threshold) = cx.regs(|regs| {
        let index = field(regs.serial.cr, SCKSRC) as usize;
        (regs.pins[index].input, pin_state(regs, index).1, field(regs.serial.cr, STH))
    });
    let (setup, hold) = if is_own { (5_500, 3_000) } else { (4_500, 1_500) };
    let mut reader = Reader::new(cx, Time::from_ps(setup), Time::from_ps(hold));
    let fastest = processed_time(cx, 4).max(Time::from_ns(40));
    let mut was = cx.level(net).bit();
    let mut risen_at = None::<Time>;
    loop {
        if !changed_within(cx, net, threshold).await {
            cx.regs(|regs| regs.silence(true));
            cx.changed(net).await;
        }
        let Some(level) = cx.level(net).bit() else { continue };
        if was.replace(level).is_none_or(|was| was == level) {
            continue;
        }
        cx.regs(|regs| regs.silence(false));
        let time = moment(cx);
        if level && let Some(last) = risen_at.replace(time) {
            // To the picosecond of a clock that is just that fast.
            if time - last + Time::from_ps(1) < fastest {
                cx.report(Finding::clock_frequency(net, time, BY));
            }
        }
        reader.read(!level, time);
    }
}

/// The Manchester modes. The level changes in the middle of each bit, so that a
/// long gap, of a whole bit, ends in the middle of one, and a short one there
/// or between two bits.
async fn manchester(cx: Cx<Regs>, rising_is_one: bool) {
    let (sdi, threshold) = cx.regs(|regs| (regs.serial.sdi, field(regs.serial.cr, STH)));
    let long = processed_time(cx, threshold);
    let fastest = processed_time(cx, 6).max(Time::from_ns(50));
    let mut was = cx.level(sdi).bit();
    // The last transition, and whether that was in the middle of a bit, once
    // the interface is synchronised.
    let (mut last, mut is_middle) = (None::<Time>, None::<bool>);
    loop {
        if !changed_within(cx, sdi, 2 * threshold).await {
            (last, is_middle) = (None, None);
            cx.regs(|regs| regs.silence(true));
            cx.changed(sdi).await;
        }
        let Some(level) = cx.level(sdi).bit() else { continue };
        if was.replace(level).is_none_or(|was| was == level) {
            continue;
        }
        let time = moment(cx);
        let Some(gap) = last.replace(time).map(|last| time - last) else { continue };
        if gap >= long {
            if gap + Time::from_ps(1) < fastest {
                cx.report(Finding::clock_frequency(sdi, time, BY));
            }
            is_middle = Some(true);
            cx.regs(|regs| regs.silence(false));
        } else {
            is_middle = is_middle.map(|is_middle| !is_middle);
        }
        if is_middle == Some(true) {
            cx.access(|regs, bus| regs.bit_take(false, level == rising_is_one, bus));
        }
    }
}
