//! The W65C22 Versatile Interface Adapter, after the W65C22 datasheet of
//! 2010-09-13, cited below as "the datasheet".
//!
//! Modelled: ports A and B with their data direction registers and input
//! latching, CA1, CA2, CB1 and CB2 as interrupt inputs, CA2 and CB2 as
//! fixed, handshake and pulse outputs, the interrupt flags and enables
//! with IRQB, T1 in its one-shot and free-run modes with its output on
//! PB7, T2 as an interval timer and as a counter of pulses on PB6, and the
//! shift register in all its modes.
//!
//! The timers are not stepped every cycle. They catch up when a register is
//! accessed, and the `async` function waits for the cycle at which an
//! enabled flag is set, to drive IRQB.
//!
//! Timing, from figures 2-3 and 2-4: after a write to T1C-H or T2C-H in
//! cycle W of N, the counter reads N in cycle W+1, 0 in cycle W+N+1 and
//! 0xFFFF in cycle W+N+2, when the flag is set. T1 then reloads from its
//! latches, and times out every N+2 cycles. T2 counts on through 0xFFFF.
// TODO: the figures have IRQB fall half a cycle into W+N+2. This sets the
// flag and drives IRQB at the start of that cycle, which needs a test on
// hardware.

use std::iter;
use std::ops::Bound;

use microsim_core::PeripheralFault;
use microsim_core::finding::{ComponentId, Finding};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{
    Change, Cursor, Drive, DriverId, Electrical, Electricals, Level, NetId, Nets,
};
use microsim_core::sim::{Time, first};
use microsim_desc::Peripheral as Description;
use shift::Shift;

/// What the outputs of a W65C22S drive through, table 4-2b, by supply. The
/// datasheet gives the least currents at a VOL of 0.4 V and a VOH of 0.4 V
/// below VDD, with the lowest VDD of each range, and no most that a pin may
/// carry.
fn outputs() -> Electricals {
    // VDD in volts, and IOL and IOH in milliamperes.
    const CURRENTS: [(f64, f64, f64); 5] =
        [(1.71, 0.5, 0.1), (2.37, 1.0, 0.2), (2.85, 1.6, 0.3), (2.97, 1.6, 0.35), (4.5, 3.2, 3.2)];
    Electricals::by_supply(CURRENTS.map(|(vdd, low, high)| {
        let ohms = |ma: f64| 0.4 / ma * 1000.0;
        (vdd, Electrical { low: ohms(low), high: ohms(high), ..Electrical::PLACEHOLDER })
    }))
}

mod shift;

/// The registers at RS3 to RS0. Table 2-1.
const REGISTERS: [&str; 16] = [
    "ORB", "ORA", "DDRB", "DDRA", "T1CL", "T1CH", "T1LL", "T1LH", "T2CL", "T2CH", "SR", "ACR",
    "PCR", "IFR", "IER", "ORA_NH",
];

/// The bits of IFR and IER. Table 2-11.
const CA2: u8 = 1 << 0;
const CA1: u8 = 1 << 1;
const SR: u8 = 1 << 2;
const CB2: u8 = 1 << 3;
const CB1: u8 = 1 << 4;
const T2: u8 = 1 << 5;
const T1: u8 = 1 << 6;
const FLAGS: u8 = 0x7F;

/// tIL, the time for which port data must be valid before the active edge
/// on CA1 or CB1 that latches it, table 4-4b. The board's supply is not
/// modelled, so this is the shortest, at 5.0 V.
const T_IL: Time = Time::from_ps(62_000);

/// What noticed a finding about PB6.
const PULSE_COUNTER: &str = "the W65C22's T2, counting pulses on PB6";

/// The control lines, in the order of [`Via::control`], with their flags.
const CONTROL: [(u8, &str); 4] = [
    (CA1, "the W65C22's CA1"),
    (CA2, "the W65C22's CA2"),
    (CB1, "the W65C22's CB1"),
    (CB2, "the W65C22's CB2"),
];

/// The pins of a W65C22, on the board's nets.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub pa: [NetId; 8],
    pub pb: [NetId; 8],
    /// CA1, CA2, CB1 and CB2.
    pub control: [NetId; 4],
    /// The net IRQB reaches through a diode that conducts while IRQB is
    /// low, as section 3.5 suggests for sharing the line: IRQB pulls it
    /// low, or leaves it alone.
    pub irqb: NetId,
}

/// The drivers of the pins that can be outputs.
#[derive(Clone, Copy, Debug)]
struct Drivers {
    pa: [DriverId; 8],
    pb: [DriverId; 8],
    ca2: DriverId,
    cb1: DriverId,
    cb2: DriverId,
    irqb: DriverId,
}

/// What an input register with latching on holds. Table 2-3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Latch {
    /// No active edge since latching was turned on.
    Empty,
    /// The pins at the last active edge, not read yet.
    Held(u8),
    /// The pins at the last active edge, read once.
    Read,
}

/// When a handshake or pulse output on CA2 or CB2 is low: from cycle
/// `from`, and until cycle `until` if it is known yet.
#[derive(Clone, Copy, Debug)]
struct Low {
    from: u64,
    until: Option<u64>,
}

/// A count down of T1 or T2: the counter reads `value` in cycle `from`, and
/// one less in each cycle after.
#[derive(Clone, Copy, Debug)]
struct Run {
    from: u64,
    value: u16,
}

impl Run {
    /// The cycle in which the counter reads 0xFFFF, when the flag is set.
    fn timeout(self) -> u64 {
        self.from + u64::from(self.value) + 1
    }

    /// What the counter reads in `cycle`.
    fn at(self, cycle: u64) -> u16 {
        self.value.wrapping_sub(cycle.saturating_sub(self.from) as u16)
    }
}

/// T2's count: down at PHI2, or down with each pulse on PB6, at this
/// value. ACR5, table 2-8.
#[derive(Clone, Copy, Debug)]
enum Count {
    Timed(Run),
    Pulses(u16),
}

/// What T2 has seen of PB6 while counting pulses: its history up to `seen`,
/// and its last fall and rise.
#[derive(Clone, Copy, Debug)]
struct Pb6 {
    seen: Time,
    fall: Option<Time>,
    rise: Option<Time>,
}

/// The registers and the state of a W65C22.
#[derive(Clone, Debug)]
pub struct Via {
    base: u32,
    /// The bytes from one copy of the registers to the next.
    repeat: u32,
    pins: Pins,
    drivers: Drivers,
    ora: u8,
    orb: u8,
    ddra: u8,
    ddrb: u8,
    acr: u8,
    pcr: u8,
    ifr: u8,
    ier: u8,
    /// T1's low and high latches, undefined until written.
    t1_latch: [Option<u8>; 2],
    /// T1's count, undefined until T1C-H is written.
    t1: Option<Run>,
    /// In one-shot mode, T1 sets its flag once for each load.
    t1_armed: bool,
    /// T1's output, which ACR7 puts on PB7: high while true.
    pb7: bool,
    /// The cycle from which a load of T1 makes its output low.
    pb7_low_from: Option<u64>,
    t2_latch: Option<u8>,
    t2: Option<Count>,
    /// T2 sets its flag once for each load.
    t2_armed: bool,
    /// PB6, while T2 counts pulses on it.
    pb6: Option<Pb6>,
    shift: Shift,
    /// IRA and IRB, where latching is on. ACR bits 0 and 1.
    latch: [Option<Latch>; 2],
    /// When CA2 and CB2 are low as handshake or pulse outputs.
    low: [Option<Low>; 2],
    /// CA2 and CB2 as last driven.
    output: [Option<Drive>; 2],
    /// The control lines as last seen high or low.
    control: [Option<bool>; 4],
    /// How far the changes of the control lines are seen.
    control_seen: [Cursor; 4],
    /// IRQB as last driven: low while true.
    irqb: Option<bool>,
}

/// A W65C22 as `description` places it, on `pins`, with its drivers in
/// `component`. Its registers must be where table 2-1 puts them.
pub fn new(
    description: &Description,
    pins: Pins,
    nets: &mut Nets,
    component: ComponentId,
) -> Result<Async<Via>, String> {
    let name = &description.name;
    let (Some(base), Some(size)) = (description.base, description.size) else {
        return Err(format!("{name} has no block"));
    };
    let repeat = description.repeat.unwrap_or(size);
    if repeat != 16 {
        return Err(format!("{name}'s registers take {repeat} bytes, not 16"));
    }
    for (offset, register) in REGISTERS.iter().enumerate() {
        let address = base + offset as u32;
        if !description.registers.iter().any(|r| r.name == *register && r.address == address) {
            return Err(format!("{name} has no {register} at {address:#06x}"));
        }
    }
    let outputs = outputs();
    let drivers = Drivers {
        pa: pins.pa.map(|net| nets.add_driver(net, component, &outputs)),
        pb: pins.pb.map(|net| nets.add_driver(net, component, &outputs)),
        ca2: nets.add_driver(pins.control[1], component, &outputs),
        cb1: nets.add_driver(pins.control[2], component, &outputs),
        cb2: nets.add_driver(pins.control[3], component, &outputs),
        irqb: nets.add_driver(pins.irqb, component, &outputs),
    };
    let via = Via {
        base,
        repeat,
        pins,
        drivers,
        ora: 0,
        orb: 0,
        ddra: 0,
        ddrb: 0,
        acr: 0,
        pcr: 0,
        ifr: 0,
        ier: 0,
        t1_latch: [None; 2],
        t1: None,
        t1_armed: false,
        pb7: true,
        pb7_low_from: None,
        t2_latch: None,
        t2: None,
        t2_armed: false,
        pb6: None,
        shift: Shift::default(),
        latch: [None; 2],
        low: [None; 2],
        output: [None; 2],
        control: [None; 4],
        control_seen: [Cursor::START; 4],
        irqb: None,
    };
    Ok(Async::new(via, behaviour))
}

/// Catch up, look at the control lines and drive IRQB: whenever a register
/// is written, a control line changes, or an enabled timer sets its flag.
async fn behaviour(cx: Cx<Via>) {
    loop {
        let (wake, inputs) = cx.access(|via, bus| {
            via.catch_up(bus.cycle);
            via.count_pulses(bus);
            via.shift(bus);
            via.edges(bus);
            via.drive_irqb(bus);
            via.drive_control(bus);
            if via.acr & 0x80 != 0 {
                via.drive_pins(bus);
            }
            let pb6 = via.pb6.is_some().then_some(via.pins.pb[6]);
            (via.next_wake(bus.cycle), via.pins.control.into_iter().chain(pb6))
        });
        let lines = inputs.map(|net| cx.changed(net));
        first(iter::once(cx.written()).chain(lines).chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Via {
    /// Whether T1 runs freely, ACR6. Table 2-8.
    fn free_run(&self) -> bool {
        self.acr & 0x40 != 0
    }

    /// The mode of CA2, or with `b` CB2: PCR bits 1 to 3 or 5 to 7.
    /// Table 2-5.
    fn mode2(&self, b: bool) -> u8 {
        let shift = if b { 5 } else { 1 };
        (self.pcr >> shift) & 7
    }

    /// Whether CA2, or with `b` CB2, is an independent interrupt input,
    /// whose flag an access to ORA or ORB leaves alone. Table 2-5.
    fn independent(&self, b: bool) -> bool {
        matches!(self.mode2(b), 1 | 3)
    }

    /// Set the timers' flags, and T1's output, as they are due by `cycle`.
    fn catch_up(&mut self, cycle: u64) {
        if let Some(from) = self.pb7_low_from
            && from <= cycle
        {
            self.pb7 = false;
            self.pb7_low_from = None;
        }
        if let Some(run) = self.t1
            && run.timeout() <= cycle
        {
            // After the first timeout, T1 reloads from its latches and
            // times out every latch + 2 cycles: catch up on all of them.
            let latch = self.t1_latch();
            let period = u64::from(latch) + 2;
            let timeouts = (cycle - run.timeout()) / period + 1;
            if self.t1_armed || self.free_run() {
                self.ifr |= T1;
            }
            // T1's output rises at the first timeout after a load, and in
            // free-run mode inverts at each. Sections 2.6 and 2.7.
            if self.free_run() {
                self.pb7 ^= timeouts % 2 == 1;
            } else if self.t1_armed {
                self.pb7 = true;
            }
            self.t1_armed = false;
            self.t1 = Some(Run { from: run.timeout() + 1 + (timeouts - 1) * period, value: latch });
        }
        if let Some(Count::Timed(run)) = self.t2
            && self.t2_armed
            && run.timeout() <= cycle
        {
            self.ifr |= T2;
            self.t2_armed = false;
        }
    }

    /// Count the pulses on PB6 up to the cycle being processed, while T2
    /// counts them: one for each fall. T2 sets its flag when it reaches 0.
    /// Section 2.10. A pulse or a gap between two shorter than 2 cycles is
    /// a finding, tIPW and tIPS in table 4-4b.
    fn count_pulses(&mut self, cx: &mut BusCx) {
        let Some(mut pb6) = self.pb6 else { return };
        let net = self.pins.pb[6];
        let two_cycles = 2_000_000_000_000 / cx.clock.hz();
        let short = |since: Option<Time>, time: Time| {
            since.is_some_and(|since| time.as_ps() - since.as_ps() < two_cycles)
        };
        let unseen = (Bound::Excluded(pb6.seen), Bound::Included(cx.time()));
        for Change { time, from: before, to: level } in cx.nets.changes_in(net, unseen) {
            match (before, level) {
                (Level::High, Level::Low) => {
                    if short(pb6.rise, time) {
                        cx.report(Finding::pulse_duration(net, time, PULSE_COUNTER));
                    }
                    pb6.fall = Some(time);
                    if let Some(Count::Pulses(count)) = &mut self.t2 {
                        *count = count.wrapping_sub(1);
                        if *count == 0 && self.t2_armed {
                            self.ifr |= T2;
                            self.t2_armed = false;
                        }
                    }
                }
                (Level::Low, Level::High) => {
                    if short(pb6.fall, time) {
                        cx.report(Finding::pulse_duration(net, time, PULSE_COUNTER));
                    }
                    pb6.rise = Some(time);
                }
                _ => {
                    if let Some(finding) = Finding::unclear_input(level, net, time, PULSE_COUNTER) {
                        cx.report(finding);
                    }
                }
            }
        }
        pb6.seen = cx.time();
        self.pb6 = Some(pb6);
    }

    /// T1's latches, which a running T1 has both of.
    fn t1_latch(&self) -> u16 {
        let [Some(low), Some(high)] = self.t1_latch else {
            unreachable!("T1 is loaded only from defined latches")
        };
        u16::from_le_bytes([low, high])
    }

    /// The cycle at which an enabled timer next sets its flag, T1 next
    /// changes PB7, or CA2 or CB2 next changes as a handshake or pulse
    /// output.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let seen = self.ier & T1 != 0 || self.acr & 0x80 != 0;
        let t1 = self.t1.filter(|_| seen && (self.t1_armed || self.free_run()));
        let t2 = match self.t2 {
            Some(Count::Timed(run)) if self.ier & T2 != 0 && self.t2_armed => Some(run),
            _ => None,
        };
        let timers = [t1, t2].into_iter().flatten().map(Run::timeout);
        let outputs = self.low.iter().flatten().flat_map(|low| [Some(low.from), low.until]);
        let changes = outputs.chain([self.pb7_low_from]).flatten().filter(|&at| at > cycle);
        timers.chain(changes).chain(self.shift_wake(cycle)).min()
    }

    /// Set the flags of the control lines that changed to their active
    /// level, also for less than a cycle. A line at neither level is a
    /// finding where its interrupt is enabled, and is no edge.
    fn edges(&mut self, cx: &mut BusCx) {
        for index in 0..CONTROL.len() {
            let input = match index {
                1 => self.mode2(false) < 4,
                2 => !self.mode().on(),
                3 => self.mode2(true) < 4 && !self.mode().on(),
                _ => true,
            };
            let net = self.pins.control[index];
            let changes = cx.nets.changes_since(net, &mut self.control_seen[index], cx.time());
            if !input {
                continue;
            }
            for Change { time, to, .. } in changes {
                self.control_at(index, to, time, cx);
            }
            // The line may be an input only now, or its interrupt enabled.
            let (time, level) = cx.nets.stretch_at(net, cx.time());
            self.control_at(index, level, time, cx);
        }
    }

    /// Control line `index` has been at `level` since `time`.
    fn control_at(&mut self, index: usize, level: Level, time: Time, cx: &mut BusCx) {
        let (flag, by) = CONTROL[index];
        let high = match level {
            Level::High => true,
            Level::Low => false,
            _ => {
                let net = self.pins.control[index];
                if self.ier & flag != 0
                    && let Some(finding) = Finding::unclear_input(level, net, cx.time(), by)
                {
                    cx.report(finding);
                }
                return;
            }
        };
        // CA1 and CB1 have their edge in PCR bits 0 and 4, CA2 and CB2 in bits
        // 2 and 6. Table 2-5.
        let positive = self.pcr & [0x01, 0x04, 0x10, 0x40][index] != 0;
        if self.control[index] == Some(!high) && high == positive {
            self.ifr |= flag;
            if index.is_multiple_of(2) {
                self.active_edge(index / 2, time, cx);
            }
        }
        self.control[index] = Some(high);
    }

    /// An active edge on CA1, or with `port` 1 on CB1, at `time`: latch the
    /// port's pins where latching is on, and end a handshake on CA2 or CB2.
    /// "Input latching" and figures 2-1, 2-2, 4-4 and 4-6.
    fn active_edge(&mut self, port: usize, time: Time, cx: &mut BusCx) {
        if self.latch[port].is_some() {
            let (pins, by) = if port == 0 {
                (self.pins.pa, "the W65C22's input latch on PA")
            } else {
                (self.pins.pb, "the W65C22's input latch on PB")
            };
            let mut value = 0;
            for (bit, &pin) in pins.iter().enumerate() {
                let level = cx.nets.level_at(pin, time);
                if let Some(finding) = Finding::unclear_input(level, pin, time, by) {
                    cx.report(finding);
                }
                let (last, _) = cx.nets.stretch_at(pin, time);
                if last != Time::ZERO && last + T_IL > time {
                    cx.report(Finding::setup_time(pin, time, by));
                }
                if level == Level::High {
                    value |= 1 << bit;
                }
            }
            self.latch[port] = Some(Latch::Held(value));
        }
        let handshake = self.mode2(port == 1) == 4;
        if let Some(low) = &mut self.low[port]
            && handshake
            && low.until.is_none()
            && low.from <= cx.cycle
        {
            low.until = Some(cx.cycle);
        }
    }

    /// Drive IRQB low while an enabled flag is set, section 2.14, and
    /// high otherwise, which the diode keeps off the line.
    fn drive_irqb(&mut self, cx: &mut BusCx) {
        let low = self.ifr & self.ier & FLAGS != 0;
        if self.irqb != Some(low) {
            self.irqb = Some(low);
            cx.drive(self.drivers.irqb, if low { Drive::Low } else { Drive::HighZ });
        }
    }

    /// Drive the ports. A pin is an output where its DDR bit is 1, at its OR
    /// bit, table 2-4, but for PB7, which ACR7 gives to T1, table 2-8.
    fn drive_pins(&self, cx: &mut BusCx) {
        let level = |high: bool| if high { Drive::High } else { Drive::Low };
        let orb =
            if self.acr & 0x80 != 0 { self.orb & 0x7F | u8::from(self.pb7) << 7 } else { self.orb };
        for bit in 0..8 {
            let output = |ddr: u8, or: u8| {
                if ddr & 1 << bit != 0 { level(or & 1 << bit != 0) } else { Drive::HighZ }
            };
            cx.drive(self.drivers.pa[bit], output(self.ddra, self.ora));
            cx.drive(self.drivers.pb[bit], output(self.ddrb, orb));
        }
    }

    /// Fault where T1 drives PB7 while DDRB makes it an input, or T2
    /// counts pulses on PB6 while DDRB makes it an output, which the datasheet
    /// does not describe.
    // TODO: settle on hardware whether ACR7 drives PB7 with DDRB7 clear.
    fn check_pb6_and_pb7(&self, acr: u8, ddrb: u8) -> Result<(), PeripheralFault> {
        if acr & 0x80 != 0 && ddrb & 0x80 == 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "T1's output on PB7 while DDRB makes PB7 an input",
            });
        }
        if acr & 0x20 != 0 && ddrb & 0x40 != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "counting pulses on PB6 while DDRB makes PB6 an output",
            });
        }
        Ok(())
    }

    /// Drive CA2 and CB2 where they are outputs: fixed, or high but for
    /// a handshake or pulse, table 2-5, or CB2 as the shift register has
    /// it, and CB1 as its clock.
    fn drive_control(&mut self, cx: &mut BusCx) {
        self.drive_cb1(cx);
        for (port, driver) in [self.drivers.ca2, self.drivers.cb2].into_iter().enumerate() {
            let low = self.low[port].is_some_and(|low| {
                low.from <= cx.cycle && low.until.is_none_or(|until| cx.cycle < until)
            });
            let drive = match self.mode2(port == 1) {
                _ if port == 1 && self.mode().on() => self.shift_cb2(),
                4 | 5 if low => Drive::Low,
                4 | 5 | 7 => Drive::High,
                6 => Drive::Low,
                _ => Drive::HighZ,
            };
            if self.output[port] != Some(drive) {
                self.output[port] = Some(drive);
                cx.drive(driver, drive);
            }
        }
    }

    /// Start a handshake or a pulse on CA2, or with `port` 1 on CB2, after
    /// an access to ORA or ORB in the cycle being processed. CA2 falls at
    /// the end of a read, figure 4-3, and at the next PHI2 rising edge
    /// after a write, figure 4-5, which the model takes as the start of
    /// the next cycle too. A pulse lasts a cycle.
    fn handshake(&mut self, port: usize, cx: &mut BusCx) {
        if port == 1 && self.mode().on() {
            return;
        }
        let from = cx.cycle + 1;
        self.low[port] = match self.mode2(port == 1) {
            4 => Some(Low { from, until: None }),
            5 => Some(Low { from, until: Some(from + 1) }),
            _ => return,
        };
        cx.wake();
    }

    /// The input register of port A, or with `port` 1 of port B, where
    /// latching is on: the pins at the last active edge on CA1 or CB1.
    // Table 2-3 has a read of IRA with latching on give "the level of the PA
    // pin at the time of the last CA1 active transition", and table 2-2 the
    // same of IRB. Section 2.1 says that "once IRA has been read, it will
    // appear transparent, reflecting the current state of the PA bus pins
    // until the next CA1 latching transition", and that IRB "operates
    // similar". A second read before the next edge faults.
    // TODO: settle on hardware what a second read gives.
    fn latched(&mut self, port: usize) -> Result<Option<u8>, PeripheralFault> {
        match self.latch[port] {
            None => Ok(None),
            Some(Latch::Held(value)) => {
                self.latch[port] = Some(Latch::Read);
                Ok(Some(value))
            }
            Some(Latch::Empty) => Err(PeripheralFault::Undefined {
                what: "a latched input register before the active edge that latches it",
            }),
            Some(Latch::Read) => Err(PeripheralFault::Unmodelled {
                what: "a second read of a latched input register before the next active edge",
            }),
        }
    }

    /// The levels of a port's pins, for a read in the cycle being
    /// processed. A pin at neither level is a finding, and reads as 0.
    fn port(&self, nets: [NetId; 8], mask: u8, by: &'static str, cx: &mut BusCx) -> u8 {
        let mut value = 0;
        for (bit, &net) in nets.iter().enumerate().filter(|&(bit, _)| mask & 1 << bit != 0) {
            let level = cx.nets.level_at(net, cx.time());
            if let Some(finding) = Finding::unclear_input(level, net, cx.time(), by) {
                cx.report(finding);
            }
            if level == Level::High {
                value |= 1 << bit;
            }
        }
        value
    }

    /// The register at `addr`, by its number. Table 2-1.
    fn register(&self, addr: u32) -> u32 {
        (addr - self.base) % self.repeat
    }

    /// An access to ORA, or with `b` ORB, clears the flags of the port's
    /// control lines, CA2's and CB2's unless they are independent
    /// inputs. Table 2-11.
    fn clear_port_flags(&mut self, b: bool) {
        let (one, two) = if b { (CB1, CB2) } else { (CA1, CA2) };
        self.ifr &= !one;
        if !self.independent(b) {
            self.ifr &= !two;
        }
    }

    /// Fault on an access to T2 that would disturb its timing of the
    /// shift register, which the datasheet does not describe. T2's low latch
    /// sets the rate in modes 001, 100 and 101. Sections 2.12.2 and 2.13.1.
    fn check_t2_free(&self) -> Result<(), PeripheralFault> {
        if self.mode().under_t2() {
            return Err(PeripheralFault::Unmodelled {
                what: "T2 while it times the shift register",
            });
        }
        Ok(())
    }

    /// Register 15 is ORA "except no Handshake", table 2-1. The datasheet
    /// does not say whether it clears the flags of CA1 and CA2, so an
    /// access while either is set faults.
    // TODO: settle on hardware whether an access to register 15 clears
    // IFR0 and IFR1.
    fn check_ora_nh(&self) -> Result<(), PeripheralFault> {
        if self.ifr & (CA1 | CA2) != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to ORA without handshake while CA1's or CA2's flag is set",
            });
        }
        Ok(())
    }

    fn read_register(&mut self, register: u32, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        let undefined = |what| PeripheralFault::Undefined { what };
        Ok(match register {
            // IRB: the pins where an input, or what CB1 latched, and ORB
            // where an output. Table 2-2.
            0x0 => {
                let pins = match self.latched(1)? {
                    Some(latched) => latched & !self.ddrb,
                    None => self.port(self.pins.pb, !self.ddrb, "the W65C22's IRB", cx),
                };
                self.clear_port_flags(true);
                // With ACR7 set, bit 7 reads T1's output on PB7.
                // TODO: table 2-2 has outputs read ORB, and does not say
                // what bit 7 reads while T1 drives PB7.
                let orb = if self.acr & 0x80 != 0 {
                    self.orb & 0x7F | u8::from(self.pb7) << 7
                } else {
                    self.orb
                };
                (orb & self.ddrb) | pins
            }
            // IRA: the pins, inputs and outputs alike, or what CA1 latched.
            // Table 2-3. Register 15 has no handshake.
            0x1 | 0xF => {
                if register == 0xF {
                    self.check_ora_nh()?;
                } else {
                    self.clear_port_flags(false);
                    self.handshake(0, cx);
                }
                match self.latched(0)? {
                    Some(latched) => latched,
                    None => self.port(self.pins.pa, 0xFF, "the W65C22's IRA", cx),
                }
            }
            0x2 => self.ddrb,
            0x3 => self.ddra,
            // Reading T1C-L clears T1's flag. Table 2-6.
            0x4 | 0x5 => {
                let run = self.t1.ok_or(undefined("T1's counter before T1C-H was written"))?;
                let value = if cx.cycle < run.from {
                    0xFFFF
                } else {
                    run.value - (cx.cycle - run.from) as u16
                };
                if register == 0x4 {
                    self.ifr &= !T1;
                }
                value.to_le_bytes()[register as usize - 0x4]
            }
            0x6 => self.t1_latch[0].ok_or(undefined("T1's low latch before it was written"))?,
            // TODO: table 2-7 has a read of T1L-H give T1's high counter
            // byte, as a read of T1C-H does. This needs a test on hardware.
            0x7 => return Err(PeripheralFault::Unmodelled { what: "a read of T1L-H" }),
            // Reading T2C-L clears T2's flag. Table 2-9.
            0x8 | 0x9 => {
                self.check_t2_free()?;
                let value = match self.t2 {
                    Some(Count::Timed(run)) => run.at(cx.cycle),
                    Some(Count::Pulses(count)) => count,
                    None => return Err(undefined("T2's counter before T2C-H was written")),
                };
                if register == 0x8 {
                    self.ifr &= !T2;
                }
                value.to_le_bytes()[register as usize - 0x8]
            }
            // Section 2.11.
            0xA => self.read_shift(cx)?,
            0xB => self.acr,
            0xC => self.pcr,
            // Bit 7 is set while any enabled flag is. Section 2.14.
            0xD => {
                let irq = if self.ifr & self.ier & FLAGS != 0 { 0x80 } else { 0 };
                self.ifr | irq
            }
            // Bit 7 reads as 1. Table 2-12.
            0xE => self.ier | 0x80,
            _ => unreachable!("a W65C22 has 16 registers"),
        })
    }

    #[expect(clippy::too_many_lines, reason = "one match over the W65C22's registers")]
    fn write_register(
        &mut self,
        register: u32,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match register {
            // Only a write to ORB starts a handshake on CB2. Section 2.2.
            0x0 => {
                self.orb = value;
                self.clear_port_flags(true);
                self.handshake(1, cx);
            }
            0x1 | 0xF => {
                if register == 0xF {
                    self.check_ora_nh()?;
                } else {
                    self.clear_port_flags(false);
                    self.handshake(0, cx);
                }
                self.ora = value;
            }
            0x2 => {
                self.check_pb6_and_pb7(self.acr, value)?;
                self.ddrb = value;
            }
            0x3 => self.ddra = value,
            // T1C-L and T1L-L both write the low latch. Tables 2-6 and 2-7.
            0x4 | 0x6 => self.t1_latch[0] = Some(value),
            // T1C-H loads the counter from the latches and starts it.
            // Table 2-6 and section 2.6.
            0x5 => {
                self.t1_latch[1] = Some(value);
                if self.t1_latch[0].is_none() {
                    return Err(PeripheralFault::Undefined {
                        what: "T1's low latch, loaded into its counter by a write to T1C-H",
                    });
                }
                self.t1 = Some(Run { from: cx.cycle + 1, value: self.t1_latch() });
                self.t1_armed = true;
                self.ifr &= !T1;
                // T1's output falls after the load. Figures 2-3 and 2-4.
                self.pb7_low_from = Some(cx.cycle + 1);
            }
            // T1L-H writes the high latch alone, and clears T1's flag.
            // Table 2-7.
            0x7 => {
                self.t1_latch[1] = Some(value);
                self.ifr &= !T1;
            }
            0x8 => {
                if self.mode().under_t2() && self.shift.running() {
                    return Err(PeripheralFault::Unmodelled {
                        what: "T2 while it times the shift register",
                    });
                }
                self.t2_latch = Some(value);
            }
            // T2C-H loads the counter and starts it. Table 2-9.
            0x9 => {
                self.check_t2_free()?;
                let Some(low) = self.t2_latch else {
                    return Err(PeripheralFault::Undefined {
                        what: "T2's low latch, loaded into its counter by a write to T2C-H",
                    });
                };
                let count = u16::from_le_bytes([low, value]);
                self.t2 = Some(if self.pb6.is_some() {
                    Count::Pulses(count)
                } else {
                    Count::Timed(Run { from: cx.cycle + 1, value: count })
                });
                self.t2_armed = true;
                self.ifr &= !T2;
            }
            // Section 2.11.
            0xA => self.write_shift(value, cx)?,
            // Table 2-8.
            0xB => {
                self.check_pb6_and_pb7(value, self.ddrb)?;
                self.check_shift(value, self.ier)?;
                self.set_shift_mode(value, cx)?;
                // Bit 0 turns latching on for PA, and bit 1 for PB.
                for (port, latch) in self.latch.iter_mut().enumerate() {
                    let on = value & 1 << port != 0;
                    if on != latch.is_some() {
                        *latch = on.then_some(Latch::Empty);
                    }
                }
                // ACR5 switches T2 between counting PHI2 and pulses on PB6.
                // The count carries over.
                let pulses = value & 0x20 != 0;
                if pulses != self.pb6.is_some() {
                    self.t2 = self.t2.map(|count| match count {
                        Count::Timed(run) if pulses => Count::Pulses(run.at(cx.cycle)),
                        Count::Pulses(value) if !pulses => {
                            Count::Timed(Run { from: cx.cycle, value })
                        }
                        count => count,
                    });
                    self.pb6 = pulses.then_some(Pb6 { seen: cx.time(), fall: None, rise: None });
                }
                self.acr = value;
            }
            // Table 2-5.
            // A handshake or pulse output starts high.
            // TODO: the datasheet does not say at what level CA2 and CB2
            // start when the PCR makes them handshake or pulse outputs.
            0xC => {
                for (port, shift) in [(0, 1), (1, 5)] {
                    if (value >> shift) & 7 != (self.pcr >> shift) & 7 {
                        self.low[port] = None;
                    }
                }
                self.pcr = value;
            }
            // A 1 clears a flag. Section 2.14.
            0xD => self.ifr &= !(value & FLAGS),
            // Bit 7 says whether the 1s set or clear enables. Table 2-12.
            0xE if value & 0x80 != 0 => {
                self.check_shift(self.acr, self.ier | value)?;
                self.ier |= value & FLAGS;
            }
            0xE => self.ier &= !(value & FLAGS),
            _ => unreachable!("a W65C22 has 16 registers"),
        }
        self.drive_pins(cx);
        Ok(())
    }
}

impl MemoryMapped for Via {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.catch_up(cx.cycle);
        self.count_pulses(cx);
        self.shift(cx);
        let value = self.read_register(self.register(addr), cx)?;
        self.drive_irqb(cx);
        self.drive_control(cx);
        if self.acr & 0x80 != 0 {
            self.drive_pins(cx);
        }
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle);
        self.count_pulses(cx);
        self.shift(cx);
        self.write_register(self.register(addr), value as u8, cx)?;
        self.drive_irqb(cx);
        self.drive_control(cx);
        Ok(())
    }
}

impl Registers for Via {}

#[cfg(test)]
mod tests;
