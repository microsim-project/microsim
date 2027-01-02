//! What the panel makes of its inputs: its lines, its frames and their checks.
//!
//! A line is read from the history of the nets once DEN goes low, so that the
//! panel does not wake for each pixel.

use microsim_core::sim::net::{Level, NetId, Nets};
use microsim_core::sim::{TaskCx, Time};
use microsim_core::{ComponentFault, Finding};

use super::{
    AROUND, CLOCK, FRAME, FRAME_BACK, FRAME_FRONT, FRAME_PULSE, HEIGHT, LINE, LINE_BACK,
    LINE_FRONT, LINE_PULSE, Latch, Pins, Range, Screen, WIDTH,
};
use crate::display::{Image, Rgb};

/// The data lines, in the order of the bits of a pixel.
const DATA: usize = 24;

/// How often VSD may change without a line in between: twice for a pulse, and a
/// few times more as the signals start.
const IDLE_CHANGES: u32 = 6;

const PS: Time = Time::from_ps(1);

/// A time that DEN was high.
#[derive(Clone, Copy, Debug)]
struct Line {
    rise: Time,
    fall: Time,
}

/// The panel while STBYB is high.
pub(super) struct Scan<'a> {
    cx: TaskCx,
    pins: Pins,
    data: [NetId; DATA],
    screen: &'a Screen,
    /// When STBYB rose.
    since: Time,
    /// Whether that was within a line, which still goes on.
    is_cut: bool,
    /// When DEN rose, while it is high.
    rise: Option<Time>,
    last: Option<Line>,
    /// From where on the changes of the control signals are to be checked.
    checked: Time,
    /// VSD's last plain level, and how often it changed since the last line.
    vsd: Option<bool>,
    idle_changes: u32,
    /// The time from one line to the next, once there was one.
    line: Option<Time>,
    /// The frame that is coming in.
    frame: Option<Frame>,
}

struct Frame {
    image: Image,
    /// When its first line began, and how many it had.
    start: Time,
    lines: usize,
}

impl Scan<'_> {
    pub fn new(cx: TaskCx, pins: Pins, screen: &Screen) -> Scan<'_> {
        let Pins { red, green, blue, .. } = pins;
        let now = cx.now();
        Scan {
            cx,
            pins,
            data: std::array::from_fn(|bit| [blue, green, red][bit / 8][bit % 8]),
            screen,
            since: now,
            is_cut: cx.level(pins.den) != Level::Low,
            rise: None,
            last: None,
            checked: now,
            vsd: cx.level(pins.vsd).bit(),
            idle_changes: 0,
            line: None,
            frame: None,
        }
    }

    /// Act on a change of a control signal at this instant.
    pub fn step(&mut self) {
        let now = self.cx.now();
        let den = self.cx.level(self.pins.den);
        self.is_cut &= den != Level::Low;
        match (den, self.rise) {
            _ if self.is_cut => {}
            (Level::High, None) => self.rise = Some(now),
            (Level::High, Some(_)) | (_, None) => {}
            (_, Some(rise)) => {
                self.rise = None;
                self.line_end(Line { rise, fall: now });
            }
        }
        let vsd = self.cx.level(self.pins.vsd).bit();
        if vsd.is_some() && vsd != self.vsd {
            self.vsd = vsd;
            self.idle_changes += 1;
        }
        if self.idle_changes > IDLE_CHANGES {
            self.idle_changes = 0;
            match Finding::unclear_input(den, self.pins.den, now, "DEN") {
                Some(finding) => self.cx.report(finding),
                None => self.cx.fault(ComponentFault::Unmodelled {
                    what: "SYNC mode of the NHD-4.3-480272EF-ASXP, in which DEN is low",
                }),
            }
        }
    }

    fn line_end(&mut self, line: Line) {
        self.idle_changes = 0;
        let latch = self.screen.shown().latch;
        let clkin = self.pins.clkin;
        let edges = self.cx.nets(|nets| edges(nets, clkin, latch, line.rise, line.fall - PS));
        let [first, .., end] = edges[..] else {
            self.cx.report(Finding::no_clock(clkin, line.fall, "CLKIN while DEN is high"));
            return;
        };
        // In femtoseconds, as the edges are at whole picoseconds.
        let clock = Period((end - first).as_ps() * 1_000 / (edges.len() as u64 - 1));
        self.clock_check(&edges, latch);
        self.control_check(latch, line.fall);

        let origin = self.last.map_or(self.since, |last| last.rise);
        let clocks = clock.round(line.rise - origin);
        if clocks > 2 * LINE.1 {
            self.frame_start(line);
        } else if let Some(last) = self.last {
            self.range_check(
                clocks,
                LINE,
                self.pins.den,
                "485 to 598 clocks from line to line (Th)",
            );
            self.line = Some(line.rise - last.rise);
            self.line_sync_check(last, line, clock);
        }
        self.last = Some(line);

        if edges.len() != WIDTH {
            let by = "DEN high for 480 clocks (Thd)";
            self.cx.report(Finding::protocol(self.pins.den, line.fall, by));
        }
        self.pixels_take(&edges);
    }

    /// Hold `count` to what page 6 has for it.
    fn range_check(&self, count: u64, (least, most): Range, net: NetId, by: &'static str) {
        if !(least..=most).contains(&count) {
            self.cx.report(Finding::protocol(net, self.cx.now(), by));
        }
    }

    /// Check CLKIN by the first and the last of the edges of a line, and its
    /// duty cycle by the first two.
    fn clock_check(&self, edges: &[Time], latch: Latch) {
        let clkin = self.pins.clkin;
        let (first, next, end) = (edges[0], edges[1], edges[edges.len() - 1]);
        let clocks = (edges.len() as u128 - 1) * 1_000_000_000_000;
        let span = u128::from((end - first).as_ps());
        // The edges are rounded down to the picosecond.
        if clocks > u128::from(CLOCK.1) * (span + 1) {
            self.cx.report(Finding::clock_frequency(clkin, end, "CLKIN at 12 MHz at most (Fclk)"));
        }
        if clocks < u128::from(CLOCK.0) * (span - 1) {
            self.cx.report(Finding::clock_frequency(clkin, end, "CLKIN at 8 MHz at least (Fclk)"));
        }
        let other = match latch {
            Latch::Rising => Latch::Falling,
            Latch::Falling => Latch::Rising,
        };
        let between = self.cx.nets(|nets| self::edges(nets, clkin, other, first, next));
        let duty = between.first().map(|&edge| (edge - first).as_ps() * 100);
        let period = (next - first).as_ps();
        if duty.is_none_or(|duty| duty + 100 < 40 * period || duty > 60 * period + 100) {
            let by = "CLKIN high for 40 % to 60 % of its period (Tcwh)";
            self.cx.report(Finding::pulse_duration(clkin, next, by));
        }
    }

    /// Check the setup and hold times of DEN, HSD and VSD, up to where the next
    /// edges of CLKIN are not known yet.
    fn control_check(&mut self, latch: Latch, now: Time) {
        let until = now - AROUND;
        let from = std::mem::replace(&mut self.checked, until);
        let clkin = self.pins.clkin;
        for (net, by) in [
            (self.pins.den, ["DEN before CLKIN (Tdest)", "DEN after CLKIN (Tdehd)"]),
            (self.pins.hsd, ["HSD before CLKIN (Thst)", "HSD after CLKIN (Thhd)"]),
            (self.pins.vsd, ["VSD before CLKIN (Tvst)", "VSD after CLKIN (Tvhd)"]),
        ] {
            let finding = self.cx.nets(|nets| {
                let changes = nets.changes_in(net, from..until);
                // A pin that floats is not set up yet.
                let mut changes = changes.filter(|change| change.from != Level::Floating);
                changes.find_map(|change| {
                    let time = change.time;
                    let after = time.max(AROUND) - AROUND + PS;
                    let before = edges(nets, clkin, latch, after, time - PS);
                    let next = edges(nets, clkin, latch, time, time + AROUND - PS);
                    if !before.is_empty() {
                        Some(Finding::hold_time(net, time, by[1]))
                    } else {
                        next.first().map(|&edge| Finding::setup_time(net, edge, by[0]))
                    }
                })
            });
            finding.into_iter().for_each(|finding| self.cx.report(finding));
        }
    }

    /// Check HSD between two lines of a frame.
    fn line_sync_check(&self, last: Line, line: Line, clock: Period) {
        let net = self.pins.hsd;
        let Some((start, end)) = self.pulse(net, last.rise, line.rise, "HSD low in DE mode") else {
            return;
        };
        let clocks = |from: Time, to: Time| clock.round(to.max(from) - from);
        for (count, range, by) in [
            (clocks(start, end), LINE_PULSE, "HSD's pulse of 2 to 43 clocks (Thpw)"),
            (clocks(start, line.rise), LINE_BACK, "a back porch of 3 to 43 clocks (Thb)"),
            (clocks(last.fall, start), LINE_FRONT, "a front porch of 2 to 75 clocks (Thfp)"),
        ] {
            self.range_check(count, range, net, by);
        }
    }

    /// The last pulse on `net` between the starts of two lines, if there is
    /// one: when it began and ended. Without one, the net has to be low, for
    /// which `by` is the requirement.
    fn pulse(&self, net: NetId, from: Time, to: Time, by: &'static str) -> Option<(Time, Time)> {
        // Newest first, without the levels that nobody knows in between.
        let mut plain = Vec::new();
        self.cx.nets(|nets| {
            let mut at = to;
            while plain.len() < 2 {
                let (since, level) = nets.stretch_at(net, at);
                plain.extend(level.bit().map(|is_high| (since, is_high)));
                if since <= from {
                    break;
                }
                at = since - PS;
            }
        });
        if let [(end, rest), (start, pulse)] = plain[..]
            && start > from
            && rest != pulse
        {
            return Some((start, end));
        }
        let level = self.cx.nets(|nets| nets.level_at(net, to));
        if level != Level::Low {
            let unclear = Finding::unclear_input(level, net, to, by);
            self.cx.report(unclear.unwrap_or(Finding::protocol(net, to, by)));
        }
        None
    }

    /// Begin a frame with `line`, and check how the last one ended.
    fn frame_start(&mut self, line: Line) {
        let (den, vsd) = (self.pins.den, self.pins.vsd);
        let image = Image::new(WIDTH, HEIGHT);
        let frame = Frame { image, start: line.rise, lines: 0 };
        let Some(before) = self.frame.replace(frame) else { return };
        if before.lines != HEIGHT {
            self.cx.report(Finding::protocol(den, line.rise, "272 lines in a frame (Tvd)"));
        }
        let (Some(last), Some(period)) = (self.last, self.line) else { return };
        let period = period.as_ps();
        let lines = |from: Time, to: Time| (to.max(from) - from).as_ps() / period;
        let nearest = |from, to: Time| lines(from, to + Time::from_ps(period / 2));
        let by = "276 to 321 lines from frame to frame (Tv)";
        self.range_check(nearest(before.start, line.rise), FRAME, den, by);
        let Some((start, end)) = self.pulse(vsd, last.rise, line.rise, "VSD low in DE mode") else {
            return;
        };
        for (count, range, by) in [
            (nearest(start, end), FRAME_PULSE, "VSD's pulse of 2 to 12 lines (Tvpw)"),
            (lines(start, line.rise), FRAME_BACK, "a back porch of 2 to 12 lines (Tvbp)"),
            (lines(last.rise, start), FRAME_FRONT, "a front porch of 2 to 37 lines (Tvfp)"),
        ] {
            self.range_check(count, range, vsd, by);
        }
    }

    /// Put the line with its pixels at `edges` into the picture.
    fn pixels_take(&mut self, edges: &[Time]) {
        // The panel may have come out of standby within a frame.
        let Some(frame) = &mut self.frame else { return };
        frame.lines += 1;
        if frame.lines > HEIGHT {
            if frame.lines == HEIGHT + 1 {
                let by = "272 lines in a frame (Tvd)";
                self.cx.report(Finding::protocol(self.pins.den, self.cx.now(), by));
            }
            return;
        }
        let edges = &edges[..edges.len().min(WIDTH)];
        let (pixels, finding) = self.cx.nets(|nets| pixels(nets, &self.data, edges));
        frame.image.row_mut(frame.lines - 1)[..pixels.len()].copy_from_slice(&pixels);
        finding.into_iter().for_each(|finding| self.cx.report(finding));
        if frame.lines == HEIGHT {
            let mut shown = self.screen.shown();
            shown.image = Some(frame.image.clone());
            shown.frames += 1;
        }
    }
}

/// The period of CLKIN in femtoseconds.
#[derive(Clone, Copy)]
struct Period(u64);

impl Period {
    /// How many there are in `span`, to the nearest.
    fn round(self, span: Time) -> u64 {
        ((u128::from(span.as_ps()) * 1_000 + u128::from(self.0) / 2) / u128::from(self.0)) as u64
    }
}

/// The edges of `clkin` at which the panel latches, in a span with its ends.
fn edges(nets: &Nets, clkin: NetId, latch: Latch, from: Time, to: Time) -> Vec<Time> {
    let level = match latch {
        Latch::Rising => Level::High,
        Latch::Falling => Level::Low,
    };
    let changes = nets.changes_in(clkin, from..=to).filter(|change| change.to == level);
    changes.map(|change| change.time).collect()
}

/// The colours on the data lines at `edges`, and the first thing wrong with
/// them: an unclear level, or a setup or hold time.
fn pixels(
    nets: &Nets,
    data: &[NetId; DATA],
    edges: &[Time],
) -> (Vec<Option<Rgb>>, Option<Finding<()>>) {
    let (first, last) = (edges[0], edges[edges.len() - 1]);
    let mut high = vec![0u32; edges.len()];
    let mut known = vec![true; edges.len()];
    let mut finding = None;
    for (bit, &net) in data.iter().enumerate() {
        let from = first.max(AROUND) - AROUND;
        let mut level = nets.level_at(net, from);
        let mut next = 0;
        let mut take = |level: Level, range: std::ops::Range<usize>| match level {
            Level::Low => {}
            Level::High => high[range].iter_mut().for_each(|pixel| *pixel |= 1 << bit),
            _ => {
                if let Some(&edge) = edges.get(range.start).filter(|_| !range.is_empty()) {
                    let unclear = Finding::unclear_input(level, net, edge, "a data line");
                    finding = finding.take().or(unclear);
                }
                known[range].fill(false);
            }
        };
        let mut missed = None;
        for change in nets.changes_in(net, from + PS..last + AROUND) {
            let time = change.time;
            let after = next + edges[next..].iter().take_while(|&&edge| edge < time).count();
            take(level, next..after);
            (level, next) = (change.to, after);
            if after > 0 && time - edges[after - 1] < AROUND {
                let by = "data after CLKIN (Tdhd)";
                missed = missed.or(Some(Finding::hold_time(net, time, by)));
            }
            if let Some(&edge) = edges.get(after).filter(|&&edge| edge - time < AROUND) {
                let by = "data before CLKIN (Tdsu)";
                missed = missed.or(Some(Finding::setup_time(net, edge, by)));
            }
        }
        take(level, next..edges.len());
        finding = finding.or(missed);
    }
    let colour = |(high, known): (u32, bool)| {
        let [blue, green, red, _] = high.to_le_bytes();
        known.then_some([red, green, blue])
    };
    (high.into_iter().zip(known).map(colour).collect(), finding)
}
