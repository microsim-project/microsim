//! SDMMC_CK, and the steps that the command path and the data path take with
//! it.
//!
//! What is received is sampled at the rising edges, for which the receive clock
//! is the interface's own (SELCLKRX at 0). What is sent changes at the falling
//! edge with NEGEDGE set, and otherwise half a cycle of the kernel clock after
//! the rising one.

use std::future::{Future, poll_fn};
use std::pin::{Pin, pin};
use std::task::Poll;

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level, NetId};

use super::{BY, CLKDIV, DISABLED, Line, NEGEDGE, PWRSAV, Regs, command, data, idma, sdio};
use crate::dlyb::Input;
use crate::late::Delay;
use crate::{Shared, supply, u5};

/// The idle cycles after which power saving stops SDMMC_CK, section 31.5.4.
const IDLE: u32 = 8;

/// Run the IDMA, and SDMMC_CK with what goes by it.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    let mut idma = pin!(idma::run(&cx));
    let mut clock = pin!(clock(&cx));
    poll_fn(|context| {
        // Each sees what the other has done to the FIFO at this edge.
        let _: Poll<()> = idma.as_mut().poll(context);
        let _: Poll<()> = clock.as_mut().poll(context);
        let _: Poll<()> = idma.as_mut().poll(context);
        Poll::<()>::Pending
    })
    .await;
}

/// Wait until the registers are as `is` has it, by a write or by the other of
/// the two futures.
pub(super) async fn when(cx: &Cx<Regs>, is: impl Fn(&Regs) -> bool) {
    let mut written = cx.written();
    poll_fn(|context| {
        loop {
            if cx.regs(|regs| is(regs)) {
                return Poll::Ready(());
            }
            written.renew();
            if Pin::new(&mut written).poll(context).is_pending() {
                return Poll::Pending;
            }
        }
    })
    .await;
}

/// Wait for the next rising edge of SDMMC_CK, in the command path and the data
/// path, which [`clock`] polls at each.
pub(super) async fn rising() {
    let mut is_next = false;
    poll_fn(
        |_| if std::mem::replace(&mut is_next, true) { Poll::Ready(()) } else { Poll::Pending },
    )
    .await;
}

/// Make SDMMC_CK from the power-on, and have the paths take their steps.
async fn clock(cx: &Cx<Regs>) {
    when(cx, Regs::is_on).await;
    let (mut commands, mut transfers) = (pin!(command::path(cx)), pin!(data::path(cx)));
    let ck = cx.regs(|regs| regs.pins.ck);
    let mut settings = None;
    let (mut cycles, mut idle) = (0, 0);
    // Whether the delay block knows of SDMMC_CK as it is.
    let mut is_told = false;
    // From an edge of the kernel clock, as the write may come between two.
    cx.until(cx.now() + 1).await;
    let mut rise = cx.now() + half(cx);
    loop {
        let clkcr = cx.regs(|regs| regs.clkcr);
        if settings.replace(clkcr) != Some(clkcr) {
            settings_take(cx, clkcr);
            is_told = false;
        }
        let half = half(cx);
        if !std::mem::replace(&mut is_told, true) {
            delay_block_tell(cx, Some([rise, rise + half, rise + 2 * half]));
        }
        cx.until(rise).await;
        cx.drive(ck, Drive::High);
        if cycles < DISABLED {
            cycles += 1;
        } else {
            sdio::interrupt_sample(cx);
            poll_fn(|context| {
                let _: Poll<()> = commands.as_mut().poll(context);
                let _: Poll<()> = transfers.as_mut().poll(context);
                Poll::Ready(())
            })
            .await;
        }
        if clkcr & NEGEDGE == 0 {
            outputs_change(cx);
        }
        idle = if cx.regs(|regs| regs.is_active()) { 0 } else { idle + 1 };
        cx.until(rise + half).await;
        cx.drive(ck, Drive::Low);
        inputs_check(cx, rise);
        if clkcr & NEGEDGE != 0 {
            outputs_change(cx);
        }
        rise += 2 * half;
        if cx.regs(|regs| regs.is_stalled) {
            delay_block_tell(cx, None);
            is_told = false;
            when(cx, Regs::may_go_on).await;
            cx.regs(|regs| regs.is_stalled = false);
            rise = rise.max(cx.now() + half);
        }
        if cx.regs(|regs| regs.is_paused) {
            delay_block_tell(cx, None);
            is_told = false;
            sdio::stopped(cx, |regs| !regs.is_paused).await;
            rise = rise.max(cx.now() + half);
        }
        // Section 31.5.4: "The clock is stopped eight cycles after both the
        // command/response CPSM and data path DPSM subunits have enter the Idle
        // phase."
        let is_awake = |regs: &Regs| regs.is_active() || regs.clkcr & PWRSAV == 0;
        if idle > IDLE && !cx.regs(|regs| is_awake(regs)) {
            delay_block_tell(cx, None);
            is_told = false;
            sdio::stopped(cx, is_awake).await;
            rise = rise.max(cx.now() + half);
        }
    }
}

/// Tell the delay block of SDMMC_CK, which rises, falls and rises again at the
/// edges of the kernel clock in `cycle`, or that it stops. The block delays it
/// for its length sampler alone, as nothing is received with it.
fn delay_block_tell(cx: &Cx<Regs>, cycle: Option<[u64; 3]>) {
    let input = cycle.map(|cycle| {
        let [edge, falls, end] = cx.nets(|_, clock| cycle.map(|edge| clock.time_of_edge(edge)));
        Input { edge, period: end - edge, high: falls - edge }
    });
    cx.access(|regs, bus| {
        bus.shared_mut::<Shared>().u5.delay_blocks.sdmmcs[regs.index].input = input;
    });
}

/// How long SDMMC_CK is high, and low.
fn half(cx: &Cx<Regs>) -> u64 {
    cx.regs(|regs| (regs.clkcr & CLKDIV).into())
}

/// Whether VDD is in the range of DS14216 rev 5 table 131, and not of 132. The
/// tables leave out what is between them, for which the model takes 132.
fn is_high_vdd(cx: &Cx<Regs>) -> bool {
    cx.access(|_, bus| supply::vdd(bus)).is_none_or(|microvolts| microvolts >= 2_700_000)
}

/// Take new settings from SDMMC_CLKCR: check SDMMC_CK's frequency, and set when
/// the outputs change.
///
/// DS14216 rev 5 table 131: with SD's default mode, they are valid after 2 ns
/// at most and hold for 0. In the high-speed modes these are 7 and 3 ns, which
/// is 2 ns around half a cycle of a kernel clock at 100 MHz. DS13086 rev 10
/// table 145 has 6 and 4 ns there, and the same in the default mode, of which
/// the model takes the latter. Below 2.7 V, its table 146 has them valid after
/// 13 ns, or 15 ns for SDMMC2, and hold for 7 ns, with half a cycle of 84 MHz
/// in them.
///
/// DS13633 rev 3 table 144 has 7.5 ns, or 8.5 ns for SDMMC2, and 3 ns in the
/// high-speed modes, and 3 and 0.5 ns in the default mode. Its table 145 has 14
/// ns, or 16 ns for SDMMC2, and 6 ns.
fn settings_take(cx: &Cx<Regs>, clkcr: u32) {
    let hz = cx.nets(|_, clock| clock.hz());
    let is_high = is_high_vdd(cx);
    let fastest = if is_high { 100_000_000 } else { 84_000_000 };
    if hz > fastest * 2 * u64::from(clkcr & CLKDIV) {
        let net = cx.regs(|regs| regs.pins.ck_out);
        cx.report(Finding::clock_frequency(net, time(cx), BY));
    }
    let after = if clkcr & NEGEDGE == 0 { 500_000_000_000 / hz } else { 0 };
    let line = cx.access(|_, bus| u5::line(bus));
    cx.regs(|regs| {
        let second = if regs.index == 0 { 0 } else { 1_000 };
        let (hold, valid) = match (line, is_high) {
            (u5::Line::U545, _) | (u5::Line::U585, true) => {
                (after.saturating_sub(2_000), after + 2_000)
            }
            (u5::Line::U585, false) => (after + 1_000, after + 7_000 + 2 * second),
            (u5::Line::U595, true) if after == 0 => (500, 3_000),
            (u5::Line::U595, true) => (after.saturating_sub(2_000), after + 2_500 + second),
            (u5::Line::U595, false) => (after, after + 8_000 + 2 * second),
        };
        let [hold, valid] = [hold, valid].map(Time::from_ps);
        regs.pins.delay.set(Delay { hold, valid });
    });
}

/// Drive the lines to what the paths want.
fn outputs_change(cx: &Cx<Regs>) {
    cx.access(|regs, bus| {
        let wanted = regs.wanted;
        if wanted != regs.outputs {
            regs.outputs_drive(wanted, bus);
        }
        regs.note(bus);
    });
}

/// The time of the edge of the kernel clock that is processed.
fn time(cx: &Cx<Regs>) -> Time {
    cx.nets(|_, clock| clock.time_of_edge(cx.now()))
}

/// Report the lines sampled at the edge `rise` that changed too close to it:
/// tISU and tIH of DS14216 rev 5 tables 131 and 132, and of DS13633 rev 3 table
/// 145.
fn inputs_check(cx: &Cx<Regs>, rise: u64) {
    let (sampled, lines) = cx.regs(|regs| {
        let Line { input, .. } = regs.pins.cmd;
        (
            std::mem::take(&mut regs.sampled),
            [input].into_iter().chain(regs.pins.data.map(|line| line.input)).collect::<Vec<_>>(),
        )
    });
    if sampled == 0 {
        return;
    }
    let line = cx.access(|_, bus| u5::line(bus));
    let [setup, hold] = match is_high_vdd(cx) {
        true => [3_500, 1_500],
        false if line == u5::Line::U595 => [3_000, 2_000],
        false => [2_500, 2_000],
    };
    let findings: Vec<_> = cx.nets(|nets, clock| {
        let edge = clock.time_of_edge(rise);
        let lines = (0..).zip(lines).filter(|(index, _)| sampled >> index & 1 != 0);
        let changes = lines.filter_map(|(_, line)| {
            let change = nets.changes_in(line, ..=edge + Time::from_ps(hold)).next_back()?;
            if change.time >= edge {
                Some(Finding::hold_time(line, change.time, BY))
            } else if change.time + Time::from_ps(setup) > edge {
                Some(Finding::setup_time(line, change.time, BY))
            } else {
                None
            }
        });
        changes.collect()
    });
    findings.into_iter().for_each(|finding| cx.report(finding));
}

/// The level of a line at the edge that is processed, which is `index` in
/// [`Regs::sampled`]. A floating or unknown one is a finding, and high if that
/// is allowed.
fn sample(cx: &Cx<Regs>, index: usize) -> bool {
    let net = cx.regs(|regs| {
        regs.sampled |= 1 << index;
        if index == 0 { regs.pins.cmd.input } else { regs.pins.data[index - 1].input }
    });
    is_high(cx, net)
}

/// The level of a data line now, which may change at any time.
pub(super) fn data_level(cx: &Cx<Regs>, line: usize) -> bool {
    is_high(cx, cx.regs(|regs| regs.pins.data[line].input))
}

fn is_high(cx: &Cx<Regs>, net: NetId) -> bool {
    let level = cx.level(net);
    if let Some(finding) = Finding::unclear_input(level, net, time(cx), BY) {
        cx.report(finding);
    }
    level != Level::Low
}

/// CMD at the edge that is processed.
pub(super) fn cmd(cx: &Cx<Regs>) -> bool {
    sample(cx, 0)
}

/// D0 at the edge that is processed.
pub(super) fn d0(cx: &Cx<Regs>) -> bool {
    sample(cx, 1)
}

/// The data lines that are in use at the edge that is processed, D0 the lowest
/// bit.
pub(super) fn data_in(cx: &Cx<Regs>) -> u8 {
    let lines = cx.regs(|regs| regs.lines());
    (0..lines).fold(0, |bits, line| bits | u8::from(sample(cx, line + 1)) << line)
}
