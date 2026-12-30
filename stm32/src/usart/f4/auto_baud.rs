//! Automatic baud rate detection: section 26.3.6.

use std::ops::Bound;

use super::{
    ABRE, ABREN, ABRF, ABRMOD, ABRMOD_LONG, Cx, FE, Level, NetId, PeripheralFault, RXNE, Regs,
    first, level_at, unmodelled,
};

/// The lengths of a bit that the detection takes, in PCLK cycles: a baud rate
/// "between fCK/65535 and fCK/16".
const RANGE: std::ops::RangeInclusive<u64> = 16..=65_535;

/// What the detection made of a character.
pub(super) enum Detected {
    /// The length of a bit in PCLK cycles.
    Bit(u64),
    /// It is an error that ABRE shows.
    Error,
    Fault(PeripheralFault),
}

impl Regs {
    /// Whether the next character is to be measured.
    pub(super) fn detects_baud_rate(&self) -> bool {
        self.cr3 & ABREN != 0 && self.sr & ABRF == 0
    }

    /// The detection failed. Section 26.5.1, ABRF: "(ABRE = 1, RXNE = 1, FE =
    /// 1)".
    pub(super) fn baud_rate_error(&mut self, cycle: u64) {
        for flag in [ABRE, ABRF, RXNE, FE] {
            self.raise(flag, cycle);
        }
    }
}

/// Measure the character whose start bit's sample 1 is cycle `start`.
pub(super) async fn detect(cx: &Cx<Regs>, rx: NetId, start: u64) -> Detected {
    match cx.regs(|regs| regs.cr3 & (ABRMOD_LONG | ABRMOD)) {
        // 7Fh and 55h, by the bits at whose ends the line changes. The start
        // bit is bit 0 here.
        ABRMOD_LONG => detect_eight(cx, rx, start, &[1, 8]).await,
        mode if mode & ABRMOD_LONG != 0 => {
            detect_eight(cx, rx, start, &[1, 2, 3, 4, 5, 6, 7, 8]).await
        }
        _ => detect_two(cx, rx, start).await,
    }
}

/// Measure a character that changes after as many bits as `edges` says, of
/// which the last is after eight: PY32F032 Reference Manual (Chinese) V0.3
/// section 27.3.7, modes 2 and 3. Any other is an error.
async fn detect_eight(cx: &Cx<Regs>, rx: NetId, start: u64, edges: &[u64]) -> Detected {
    let pclk = cx.regs(|regs| regs.apb_divider);
    let mut cycles = Vec::new();
    let mut from = start;
    for (index, &bits) in edges.iter().enumerate() {
        let to = if index % 2 == 0 { Level::High } else { Level::Low };
        // Once a bit is known, an edge that does not come is an error too.
        let limit = match cycles.first() {
            Some(&first) => start + (bits + 1) * (first - start),
            None => start + (RANGE.end() + 1) * pclk,
        };
        let Some(cycle) = edge(cx, rx, from, to, limit).await else { return Detected::Error };
        cycles.push(cycle);
        from = cycle;
    }
    let eight = from - start;
    // How far the edge that is furthest from its place is, in bits: `off` /
    // `eight`.
    let off = cycles.iter().zip(edges);
    let off = off.map(|(&cycle, &bits)| (8 * (cycle - start)).abs_diff(bits * eight));
    let off = off.max().expect("there is an edge");
    if 16 * off >= 5 * eight {
        return Detected::Error;
    }
    if 16 * off > eight {
        return Detected::Fault(unmodelled(OUT_OF_STEP));
    }
    let bit = eight.div_ceil(pclk) / 8;
    if RANGE.contains(&bit) { Detected::Bit(bit) } else { Detected::Error }
}

const OUT_OF_STEP: &str =
    "automatic baud rate detection with an edge 1/16 to 5/16 of a bit out of step";

async fn detect_two(cx: &Cx<Regs>, rx: NetId, start: u64) -> Detected {
    let (pclk, by_two) = cx.regs(|regs| (regs.apb_divider, regs.cr3 & ABRMOD != 0));
    let lasted = |end: u64| (end - start).div_ceil(pclk);
    let longest = |bits: u64| start + bits * (RANGE.end() + 1) * pclk;
    let Some(rise) = edge(cx, rx, start, Level::High, longest(1)).await else {
        return Detected::Error;
    };
    let mut bit = lasted(rise);
    if by_two {
        let Some(fall) = edge(cx, rx, rise, Level::Low, longest(2)).await else {
            return Detected::Error;
        };
        let two = lasted(fall);
        // How far the edge between the two bits is from their middle, in bits:
        // `off` / `two`. A character that starts with 11 or 010 has it a third
        // of a bit off or more.
        let off = (2 * bit).abs_diff(two);
        if 16 * off >= 5 * two {
            return Detected::Error;
        }
        if 16 * off > two {
            return Detected::Fault(unmodelled(OUT_OF_STEP));
        }
        bit = two / 2;
    }
    if RANGE.contains(&bit) { Detected::Bit(bit) } else { Detected::Error }
}

/// The first cycle after `from` that sees RX at `to`, waiting for it until the
/// cycle `limit`.
async fn edge(cx: &Cx<Regs>, rx: NetId, from: u64, to: Level, limit: u64) -> Option<u64> {
    let was = if to == Level::High { Level::Low } else { Level::High };
    // A pulse of less than a cycle is over already.
    if to == Level::High && level_at(cx, rx, from) {
        return Some(from);
    }
    loop {
        let found = cx.nets(|nets, clock| {
            let range = (Bound::Included(clock.time_of_edge(from)), Bound::Unbounded);
            let change = nets.changes_in(rx, range).find(|change| change.to != was)?;
            // The first edge after the change, as in `Regs::start_edge`.
            Some(clock.edge_at_or_after(change.time + super::Time::from_ps(1)))
        });
        if let Some(cycle) = found {
            // The edge itself is what reports a level that nobody knows.
            cx.until(cycle).await;
            level_at(cx, rx, cycle);
            return Some(cycle);
        }
        if cx.now() >= limit {
            return None;
        }
        first([cx.changed(rx), cx.until(limit)]).await;
    }
}
