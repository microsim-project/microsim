//! What the OTG does by itself, and the device's side of the bus, on the 48
//! MHz clock. `host::bus` has the host's side.

use std::future::poll_fn;
use std::task::Poll;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Time, first};
use microsim_proto::Context;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, TokenPid};
use microsim_proto::usb::{Event, LineState, Role, Transceiver};

use super::endpoint::{BERR, ITTXFE, NAK, OTEPDIS, TOC, Way};
use super::registers::{CIDSCHG, ISOODRP, NZLSOHSK, RWUSIG, STPPCLK};
use super::{Regs, Wires, host, undefined};
use crate::Shared;
use crate::full_speed::{self, Phy, Task, next_event, pid, waits};

type Bus = full_speed::Bus<Regs>;

/// How many cycles of HCLK SOF is high for: section 72.8, "with a width
/// of 20 HCLK cycles".
const SOF_CYCLES: u64 = 20;

/// Do all that the OTG does by itself. It starts with the clock.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    let wires = cx.regs(|regs| regs.wires);
    // The timers come after what sets them.
    let tasks: [Task; 12] = [
        Box::pin(clock_follow(cx, wires.phy)),
        Box::pin(vbus_follow(cx, wires)),
        Box::pin(id_follow(cx, wires)),
        Box::pin(mode_changes(cx)),
        Box::pin(wakes(cx, wires.phy)),
        Box::pin(attached(cx, wires)),
        Box::pin(host::bus::wakes(cx, wires.phy)),
        Box::pin(host::bus::hosted(cx, wires)),
        Box::pin(halts_end(cx)),
        Box::pin(sof_pulses(cx, wires)),
        Box::pin(quiet_follow(cx, wires.phy)),
        Box::pin(period_end(cx)),
    ];
    first(tasks).await;
}

/// Follow the clock from RCC. Signalling that the device misses without it is a
/// fault, but for what wakes it.
async fn clock_follow(cx: Cx<Regs>, phy: Phy) {
    loop {
        let mut events = vec![cx.wave_changed(phy.clock)];
        events.extend(phy.enable().map(|enable| cx.changed(enable)));
        if let Err(what) = cx.access(Regs::clock_follow) {
            let misses = cx.regs(|regs| regs.is_attached && regs.pcgcctl & STPPCLK == 0);
            let hosts = cx.regs(|regs| regs.host_needs_clock());
            if hosts || misses && phy.levels(cx)[0] != Level::High {
                cx.fault(PeripheralFault::Undefined { what });
            }
            events.push(cx.changed(phy.pins.dp));
        }
        first(events).await;
    }
}

/// Follow VBUS, which starts and ends the session.
async fn vbus_follow(cx: Cx<Regs>, wires: Wires) {
    loop {
        cx.changed(wires.vbus[0]).await;
        let result = cx.access(|regs, bus| regs.noting(bus.cycle, |regs| regs.vbus_follow(bus)));
        if let Err(fault) = result {
            cx.fault(fault);
        }
    }
}

/// Follow the ID pin, whose change sets CIDSCHG.
async fn id_follow(cx: Cx<Regs>, wires: Wires) {
    let mut was_host = false;
    loop {
        cx.changed(wires.id).await;
        let is_host = Cx::level(&cx, wires.id) == Level::Low;
        if std::mem::replace(&mut was_host, is_host) == is_host {
            continue;
        }
        let result = cx.access(|regs, bus| {
            regs.noting(bus.cycle, |regs| {
                regs.gintsts |= CIDSCHG;
                regs.mode_follow(false, bus)
            })
        });
        if let Err(fault) = result {
            cx.fault(fault);
        }
    }
}

/// Change the mode once what firmware has forced takes effect.
async fn mode_changes(cx: Cx<Regs>) {
    loop {
        due(cx, |regs| regs.host.mode_due).await;
        // Firmware may have changed its mind since.
        let is_due = |regs: &Regs, now| regs.host.mode_due.is_some_and(|due| due <= now);
        let result = act(cx, |regs, bus| match is_due(regs, bus.time()) {
            true => regs.mode_change(bus),
            false => Ok(()),
        });
        if let Err(fault) = result {
            cx.fault(fault);
        }
    }
}

/// Finish the halts of the host's channels.
async fn halts_end(cx: Cx<Regs>) {
    loop {
        due(cx, |regs| regs.host.halt_due()).await;
        act(cx, |regs, bus| regs.halts_end(bus.time()));
    }
}

/// Wake the suspended device when the bus is not idle, for which it needs no
/// clock.
async fn wakes(cx: Cx<Regs>, phy: Phy) {
    loop {
        waits(cx, |regs| regs.is_attached && regs.is_suspended()).await;
        if !phy.is_idle(cx) {
            act(cx, |regs, bus| regs.wake(bus.time()));
            continue;
        }
        first([cx.changed(phy.pins.dp), cx.changed(phy.pins.dm), cx.written()]).await;
    }
}

/// Give the pulses of SOF.
async fn sof_pulses(cx: Cx<Regs>, wires: Wires) {
    let mut last = cx.regs(|regs| regs.bus.sofs);
    loop {
        poll_fn(|_| match cx.regs(|regs| regs.bus.sofs) {
            sofs if sofs != last => {
                last = sofs;
                Poll::Ready(())
            }
            _ => Poll::Pending,
        })
        .await;
        let hclk = cx.access(|_, bus| bus.shared::<Shared>().clocks.hclk());
        let end = Context::now(&cx) + Time::from_ps(SOF_CYCLES * 1_000_000_000_000 / hclk);
        wires.sof.into_iter().flatten().for_each(|driver| Cx::drive(&cx, driver, Drive::High));
        Context::until(&cx, end).await;
        wires.sof.into_iter().flatten().for_each(|driver| Cx::drive(&cx, driver, Drive::Low));
    }
}

/// Count the idle time of the bus, up to the suspend.
async fn quiet_follow(cx: Cx<Regs>, phy: Phy) {
    loop {
        due(cx, Regs::quiet_due).await;
        if phy.is_idle(cx) {
            act(cx, |regs, _| regs.quiet());
        } else {
            // Signalling that is no packet, such as the host's resume, which
            // idle time follows.
            phy.changed(cx).await;
            act(cx, |regs, bus| regs.heard(bus.time()));
        }
    }
}

/// End the time for periodic transactions in each frame.
async fn period_end(cx: Cx<Regs>) {
    loop {
        due(cx, |regs| regs.bus.period_end).await;
        act(cx, |regs, _| regs.period_end());
    }
}

/// Wait until what `when` says.
async fn due(cx: Cx<Regs>, when: fn(&Regs) -> Option<Time>) {
    loop {
        // The other tasks set it, and have this one looked at after them.
        let due = poll_fn(|_| match cx.regs(|regs| when(regs)) {
            Some(due) => Poll::Ready(due),
            None => Poll::Pending,
        });
        let due = due.await;
        if Context::now(&cx) >= due {
            return;
        }
        Context::until(&cx, due).await;
    }
}

/// Take part in what happens on the bus while the device is attached.
async fn attached(cx: Cx<Regs>, wires: Wires) {
    loop {
        waits(cx, |regs| regs.is_attached).await;
        // The pull-up acts from here on.
        cx.clocks(1).await;
        // A detach comes before the end of a transaction.
        let tasks: [Task; 2] =
            [Box::pin(waits(cx, |regs| !regs.is_attached)), Box::pin(listen(cx, wires))];
        first(tasks).await;
        wires.phy.connection.release(&cx);
        wires.phy.noe_drive(cx, Drive::High);
    }
}

async fn listen(cx: Cx<Regs>, wires: Wires) {
    let phy = wires.phy;
    let mut bus = Transceiver::connect(cx, phy.connection, Role::Device);
    loop {
        let Some(event) = next_event(cx, &mut bus, |regs| regs.dctl & RWUSIG != 0).await else {
            full_speed::resume_send(cx, &phy, &mut bus, |regs| regs.dctl & RWUSIG == 0).await;
            act(cx, |regs, bus| regs.heard(bus.time()));
            continue;
        };
        // With its clock stopped the device hears nothing but the signalling
        // that wakes it.
        let is_deaf = cx.regs(|regs| !regs.is_clocked());
        match event {
            Event::Reset => reset(cx, &phy, &mut bus).await,
            Event::Packet(_) if is_deaf => {}
            Event::Packet(packet) => {
                act(cx, |regs, bus| regs.heard(bus.time()));
                match packet {
                    Ok(Packet::Sof { frame }) => {
                        act(cx, |regs, bus| regs.start_of_frame(frame, bus.time()));
                    }
                    Ok(Packet::Token { pid, address, endpoint }) => {
                        transact(cx, &mut bus, pid, (address, endpoint)).await;
                        act(cx, |regs, _| regs.transaction_end());
                    }
                    // The others belong to a transaction with another device.
                    // The transceiver has reported one with an error, which
                    // gets no answer (USB 2.0 section 8.3.1).
                    Ok(_) | Err(_) => {}
                }
            }
            // The timer finds a suspend, and `wakes` its end.
            Event::Suspend | Event::Resume => {}
        }
    }
}

/// Take a reset of the USB, or what is left of it when the device gets its
/// clock.
async fn reset(cx: Cx<Regs>, phy: &Phy, bus: &mut Bus) {
    while cx.regs(|regs| !regs.is_clocked()) {
        if bus.line_state() != LineState::Se0 {
            return;
        }
        let lines = [cx.changed(phy.pins.dp), cx.changed(phy.pins.dm), cx.written()];
        first(lines).await;
    }
    act(cx, |regs, _| regs.usb_reset());
    while bus.line_state() == LineState::Se0 {
        phy.changed(cx).await;
    }
    act(cx, |regs, bus| regs.reset_end(bus.time()));
}

/// Take part in the transaction that a token to an endpoint starts, if the
/// device has the endpoint.
async fn transact(cx: Cx<Regs>, bus: &mut Bus, pid: TokenPid, to: (u8, u8)) {
    let way = if pid == TokenPid::In { Way::In } else { Way::Out };
    let found = cx.access(|regs, bus| {
        let n = regs.endpoint_at(to, way)?;
        // Only a control endpoint takes a SETUP (USB 2.0 section 8.5.3).
        let n = n.filter(|&n| pid != TokenPid::Setup || n == 0);
        if n.is_some() {
            regs.answer_check(bus)?;
        }
        Ok(n)
    });
    let result = match found {
        Ok(None) => return,
        Ok(Some(n)) => {
            if n == 0 && pid != TokenPid::Setup {
                act(cx, |regs, _| regs.setup_end());
            }
            cx.regs(|regs| regs.bus.busy = Some((way, n)));
            match pid {
                TokenPid::Setup => setup(cx, bus).await,
                TokenPid::Out => out(cx, bus, n).await,
                TokenPid::In => r#in(cx, bus, n).await,
                // Full speed has no PING.
                TokenPid::Ping => Ok(()),
            }
        }
        Err(fault) => Err(fault),
    };
    if let Err(fault) = result {
        cx.fault(fault);
    }
}

/// Take a SETUP, which every state of the endpoint lets through (section
/// 72.16.5).
///
/// One that is not 8 bytes of DATA0 is none (USB 2.0 sections 8.5.3 and 9.3):
/// it is a finding, and gets no answer, as one without space gets none.
async fn setup(cx: Cx<Regs>, bus: &mut Bus) -> Result<(), PeripheralFault> {
    let phy = phy(cx);
    let Some(data) = full_speed::data_receive(cx, &phy, bus).await? else { return Ok(()) };
    if data.pid != DataPid::Data0 || data.bytes.len() != 8 {
        full_speed::report(cx, &phy, "USB, a SETUP whose data is not eight bytes of DATA0");
        return Ok(());
    }
    if data.is_intact && cx.regs(|regs| regs.receive.has_space(8, true)) {
        full_speed::handshake(cx, &phy, bus, HandshakePid::Ack).await;
        act(cx, |regs, _| regs.set_up(&data.bytes));
    }
    Ok(())
}

/// What an OUT finds.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Found {
    Nak,
    Stall,
    Ready,
}

impl Regs {
    /// Whether OUT endpoint `n` takes a packet now, for which there has to be
    /// space for one of the maximum size.
    fn out_find(&mut self, n: usize) -> Found {
        let endpoint = &mut self.outs[n];
        if endpoint.stalls {
            return Found::Stall;
        }
        if n == 0 && !endpoint.is_enabled {
            endpoint.flags |= OTEPDIS;
        }
        let most = if n == 0 { self.ins[0].most(0) } else { endpoint.most(n) };
        let is_open = endpoint.is_enabled && !endpoint.naks && !self.naks_out;
        if is_open && endpoint.packets > 0 && self.receive.has_space(most as usize, false) {
            Found::Ready
        } else {
            endpoint.flags |= NAK;
            Found::Nak
        }
    }

    /// The data that an IN to endpoint `n` gets, or `None` for a NAK.
    fn packet_find(&mut self, n: usize) -> Option<Vec<u8>> {
        let endpoint = &mut self.ins[n];
        if endpoint.naks || self.naks_in {
            endpoint.flags |= NAK;
            return None;
        }
        let packet = self.transmit.get(endpoint.fifo()).and_then(|fifo| fifo.first());
        let empty = (endpoint.is_enabled && endpoint.sends_empty).then(Vec::new);
        let packet = if endpoint.is_enabled { packet.cloned().or(empty) } else { None };
        if packet.is_none() {
            endpoint.flags |= ITTXFE | NAK;
        }
        packet
    }
}

/// Answer the data of an OUT. Data with an error gets no answer.
async fn out(cx: Cx<Regs>, bus: &mut Bus, n: usize) -> Result<(), PeripheralFault> {
    if cx.regs(|regs| regs.outs[n].is_isochronous()) {
        return isochronous_out(cx, bus, n).await;
    }
    let phy = phy(cx);
    let Some(data) = full_speed::data_receive(cx, &phy, bus).await? else { return Ok(()) };
    if !data.is_intact {
        return Ok(());
    }
    let (most, is_repeated, is_refused) = cx.regs(|regs| {
        let endpoint = &regs.outs[n];
        let most = if n == 0 { regs.ins[0].most(0) } else { endpoint.most(n) };
        let is_refused = n == 0 && regs.is_status_out && regs.dcfg & NZLSOHSK != 0;
        (most as usize, data.pid != pid(endpoint.odd), is_refused && !data.bytes.is_empty())
    });
    if data.bytes.len() > most {
        // Section 72.15.50 of BERR: "when babble is received".
        act(cx, |regs, _| regs.outs[n].flags |= BERR);
        full_speed::report(cx, &phy, "USB, a packet longer than the endpoint's maximum");
        return Ok(());
    }
    if cx.regs(|regs| regs.outs[n].is_undecided() && !regs.naks_out) {
        return super::unmodelled(
            "an OUT to an endpoint of the OTG that has CNAK, but not EPENA, of OTG_DOEPCTLx",
        );
    }
    let found = act(cx, |regs, _| regs.out_find(n));
    let answer = match found {
        Found::Stall => HandshakePid::Stall,
        // The host sends it again as it did not see the last ACK, which comes
        // whether there is space or not.
        _ if is_repeated => HandshakePid::Ack,
        Found::Nak => HandshakePid::Nak,
        Found::Ready if is_refused => HandshakePid::Stall,
        Found::Ready => HandshakePid::Ack,
    };
    full_speed::handshake(cx, &phy, bus, answer).await;
    if found == Found::Ready && answer == HandshakePid::Ack && !is_repeated {
        act(cx, |regs, _| {
            let toggle = regs.outs[n].odd;
            regs.outs[n].odd = !toggle;
            if n == 0 && regs.is_status_out {
                regs.control_end();
            }
            regs.store(n, toggle, data.bytes)
        })?;
    }
    Ok(())
}

/// Take the data of an OUT to an isochronous endpoint, without a handshake (USB
/// 2.0 section 8.5.5). What comes in a frame that the endpoint is not for, or
/// with an error, is dropped.
async fn isochronous_out(cx: Cx<Regs>, bus: &mut Bus, n: usize) -> Result<(), PeripheralFault> {
    let data = full_speed::data_receive(cx, &phy(cx), bus).await?;
    let Some(data) = data.filter(|data| data.is_intact) else { return Ok(()) };
    act(cx, |regs, _| {
        let endpoint = &mut regs.outs[n];
        let is_open = endpoint.is_enabled && !endpoint.naks && !regs.naks_out;
        if !is_open || endpoint.packets == 0 || !endpoint.is_for_frame(regs.bus.frame) {
            return Ok(());
        }
        if data.bytes.len() as u32 > endpoint.most(n) {
            return undefined("an isochronous packet to the OTG longer than its MPSIZ");
        }
        if !regs.receive.has_space(data.bytes.len(), false) {
            regs.gintsts |= ISOODRP;
            return Ok(());
        }
        regs.store(n, data.pid == DataPid::Data1, data.bytes)
    })
}

/// Answer an IN, and wait for the host to acknowledge data. Without that the
/// data goes again with the next IN (USB 2.0 section 8.6.4).
async fn r#in(cx: Cx<Regs>, bus: &mut Bus, n: usize) -> Result<(), PeripheralFault> {
    let phy = phy(cx);
    if cx.regs(|regs| regs.ins[n].is_isochronous()) {
        // "Isochronous IN tokens receive a zero-data-length packet reply".
        let packet = act(cx, |regs, _| {
            let is_due = regs.ins[n].is_for_frame(regs.bus.frame);
            if is_due { regs.packet_find(n) } else { None }
        });
        let (is_sent, data) = (packet.is_some(), packet.unwrap_or_default());
        full_speed::send(cx, &phy, bus, &Packet::Data { pid: DataPid::Data0, data }).await;
        if is_sent {
            act(cx, |regs, _| regs.sent(n));
        }
        return Ok(());
    }
    if cx.regs(|regs| regs.ins[n].stalls) {
        full_speed::handshake(cx, &phy, bus, HandshakePid::Stall).await;
        return Ok(());
    }
    let Some(data) = act(cx, |regs, _| regs.packet_find(n)) else {
        full_speed::handshake(cx, &phy, bus, HandshakePid::Nak).await;
        return Ok(());
    };
    cx.access(|regs, bus| regs.empty_check(n, data.is_empty(), bus));
    let pid = pid(cx.regs(|regs| regs.ins[n].odd));
    full_speed::send(cx, &phy, bus, &Packet::Data { pid, data }).await;
    match bus.response_receive().await {
        Some(Ok(Packet::Handshake(HandshakePid::Ack))) => act(cx, |regs, _| {
            regs.ins[n].odd = !regs.ins[n].odd;
            if n == 0 && !regs.is_status_out {
                regs.control_end();
            }
            regs.sent(n);
        }),
        response => {
            if let Some(Ok(_)) = response {
                full_speed::report(cx, &phy, "USB, a response from the host other than ACK");
            }
            // The host did not answer, or with an error.
            act(cx, |regs, _| regs.ins[n].flags |= TOC);
        }
    }
    Ok(())
}

fn phy(cx: Cx<Regs>) -> Phy {
    cx.regs(|regs| regs.wires.phy)
}

/// Change the registers as the bus has it.
pub(super) fn act<T>(cx: Cx<Regs>, change: impl FnOnce(&mut Regs, &mut BusCx) -> T) -> T {
    cx.access(|regs, bus| regs.noting(bus.cycle, |regs| change(regs, bus)))
}
