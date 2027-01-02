//! What the USB does by itself, and the device's side of the bus, on
//! USB_ker_ck.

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

use super::endpoint::{Endpoint, NAK, STALL, Way};
use super::{ERR, L2RES, Regs, SUSPEN, Wires, host, memory};
use crate::full_speed::{self, Data, Phy, Task, next_event, pid, waits};

type Bus = full_speed::Bus<Regs>;

/// How many cycles USB_SOF is high for.
const SOF_CYCLES: u64 = 24;

/// Do all that the USB does by itself. It starts with the clock.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    let wires = cx.regs(|regs| regs.wires);
    // The frame timer comes after what sets it.
    let tasks: [Task; 7] = [
        Box::pin(clock_follow(cx, wires)),
        Box::pin(wakes(cx, wires)),
        Box::pin(attached(cx, wires)),
        Box::pin(host::bus::hosted(cx, wires)),
        Box::pin(host::bus::wakes(cx, wires)),
        Box::pin(sof_pulses(cx, wires)),
        Box::pin(frames_miss(cx)),
    ];
    first(tasks).await;
}

/// Follow the clock from RCC. Signalling that the device misses without it is a
/// fault, but for what wakes it. A host that is not suspended needs it anyway.
async fn clock_follow(cx: Cx<Regs>, wires: Wires) {
    loop {
        let mut events = vec![cx.wave_changed(wires.phy.clock)];
        if let Err(what) = cx.access(Regs::clock_follow) {
            let (misses, is_host) = cx.regs(|regs| (!regs.sleeps, regs.is_hosting()));
            let hears = || cx.regs(|regs| regs.listens()) && wires.phy.levels(cx)[0] != Level::High;
            if misses && (is_host || hears()) {
                cx.fault(PeripheralFault::Undefined { what });
            }
            events.push(cx.changed(wires.phy.pins.dp));
        }
        first(events).await;
    }
}

/// Wake the suspended device when the bus is not idle, "asynchronously".
async fn wakes(cx: Cx<Regs>, wires: Wires) {
    loop {
        waits(cx, |regs| regs.cntr & SUSPEN != 0 && regs.listens()).await;
        if !wires.phy.is_idle(cx) {
            act(cx, |regs, bus| regs.wake(bus.time()));
            continue;
        }
        let changes = [wires.phy.pins.dp, wires.phy.pins.dm].map(|net| cx.changed(net));
        first(changes.into_iter().chain([cx.written()])).await;
    }
}

/// End the pulses of USB_SOF.
async fn sof_pulses(cx: Cx<Regs>, wires: Wires) {
    let (net, driver) = wires.sof;
    loop {
        cx.changed(net).await;
        if Cx::level(&cx, net) == Level::High {
            cx.clocks(SOF_CYCLES).await;
            Cx::drive(&cx, driver, Drive::Low);
        }
    }
}

/// Say of each SOF that does not come.
async fn frames_miss(cx: Cx<Regs>) {
    loop {
        // The other tasks set it, and have this one looked at after them.
        let due = poll_fn(|_| match cx.regs(|regs| regs.frames.due) {
            Some(due) => Poll::Ready(due),
            None => Poll::Pending,
        });
        let due = due.await;
        if Context::now(&cx) < due {
            Context::until(&cx, due).await;
        } else {
            act(cx, |regs, bus| regs.frame_missed(bus.time()));
        }
    }
}

/// Take part in what happens on the bus while the device is attached.
async fn attached(cx: Cx<Regs>, wires: Wires) {
    loop {
        waits(cx, Regs::listens).await;
        // The pull-up acts from here on.
        cx.clocks(1).await;
        // A reset by firmware comes before the end of a transaction.
        let tasks: [Task; 2] =
            [Box::pin(waits(cx, |regs| !regs.listens())), Box::pin(listen(cx, wires))];
        first(tasks).await;
        wires.phy.connection.release(&cx);
        wires.phy.noe_drive(cx, Drive::High);
    }
}

async fn listen(cx: Cx<Regs>, wires: Wires) {
    let mut bus = Transceiver::connect(cx, wires.phy.connection, Role::Device);
    loop {
        let Some(event) = next_event(cx, &mut bus, |regs| regs.cntr & L2RES != 0).await else {
            full_speed::resume_send(cx, &wires.phy, &mut bus, |regs| regs.cntr & L2RES == 0).await;
            continue;
        };
        if matches!(event, Event::Packet(_)) {
            act(cx, |regs, bus| regs.heard(bus.time()));
        }
        match event {
            Event::Reset => {
                act(cx, |regs, _| regs.usb_reset());
                while bus.line_state() == LineState::Se0 {
                    wires.phy.changed(cx).await;
                }
                act(cx, |regs, bus| regs.reset_end(bus.time()));
            }
            Event::Packet(Ok(Packet::Sof { frame })) => {
                act(cx, |regs, bus| regs.start_of_frame(frame, bus.time()));
                Cx::drive(&cx, wires.sof.1, Drive::High);
            }
            Event::Packet(Ok(Packet::Token { pid, address, endpoint })) => {
                transact(cx, &mut bus, pid, (address, endpoint)).await;
            }
            // The transceiver has reported it. It gets no answer (USB 2.0
            // section 8.3.1).
            Event::Packet(Err(_)) => error(cx),
            // The others belong to a transaction with another device. The frame
            // timer finds a suspend, and `wakes` its end.
            Event::Packet(_) | Event::Suspend | Event::Resume => {}
        }
    }
}

/// Take part in the transaction that a token to an endpoint starts, if the
/// device has the endpoint.
async fn transact(cx: Cx<Regs>, bus: &mut Bus, pid: TokenPid, to: (u8, u8)) {
    let way = if pid == TokenPid::In { Way::Tx } else { Way::Rx };
    let found = cx.access(|regs, bus| {
        let n = regs.endpoint_at(to, way, pid == TokenPid::Setup)?;
        if n.is_some() {
            regs.answer_check(bus)?;
        }
        Ok(n.map(|n| Transaction { n, endpoint: regs.endpoints[n] }))
    });
    let result = match found {
        Ok(None) => return,
        Ok(Some(it)) => match pid {
            TokenPid::Setup => it.setup(cx, bus).await,
            TokenPid::Out if it.endpoint.is_isochronous() => it.isochronous_out(cx, bus).await,
            TokenPid::Out => it.out(cx, bus).await,
            TokenPid::In => it.r#in(cx, bus).await,
            // Full speed has no PING.
            TokenPid::Ping => Ok(()),
        },
        Err(fault) => Err(fault),
    };
    if let Err(fault) = result {
        cx.fault(fault);
    }
}

/// A transaction with an endpoint.
struct Transaction {
    n: usize,
    /// The endpoint as the token found it.
    endpoint: Endpoint,
}

impl Transaction {
    /// The index of its buffer descriptor.
    fn descriptor(&self, way: Way) -> usize {
        2 * self.n + self.endpoint.descriptor(way)
    }

    /// Change the endpoint at the end of the transaction.
    fn end(&self, cx: Cx<Regs>, change: impl FnOnce(&mut Regs, &mut Endpoint, Time)) {
        act(cx, |regs, bus| {
            let mut endpoint = regs.endpoints[self.n];
            change(regs, &mut endpoint, bus.time());
            regs.endpoints[self.n] = endpoint;
        });
    }

    fn store(&self, cx: Cx<Regs>, data: &[u8]) -> Result<bool, PeripheralFault> {
        let descriptor = self.descriptor(Way::Rx);
        cx.access(|regs, bus| {
            regs.memory_follow(bus);
            regs.memory.store(descriptor, data)
        })
    }

    /// Take the request of a SETUP, whatever STATRX is. A SETUP while VTRX is
    /// set gets no answer (section 71.5.2).
    ///
    /// One that is not 8 bytes of DATA0 is none (USB 2.0 sections 8.5.3 and
    /// 9.3): it is a finding, and gets no answer either.
    async fn setup(self, cx: Cx<Regs>, bus: &mut Bus) -> Result<(), PeripheralFault> {
        if self.endpoint.has_ended(Way::Rx) {
            return Ok(());
        }
        let Some(data) = data_receive(cx, bus).await? else { return Ok(()) };
        if data.pid != DataPid::Data0 || data.bytes.len() != 8 {
            report(cx, "USB, a SETUP whose data is not eight bytes of DATA0");
            return Ok(());
        }
        let fits = self.store(cx, &data.bytes)?;
        if !data.is_intact {
            return Ok(());
        }
        if !fits {
            handshake(cx, bus, HandshakePid::Stall).await;
            return Ok(());
        }
        handshake(cx, bus, HandshakePid::Ack).await;
        self.end(cx, |regs, endpoint, now| {
            regs.memory.count_set(self.descriptor(Way::Rx), 8, now);
            endpoint.set_up();
        });
        Ok(())
    }

    /// Answer the data of an OUT. Data with an error gets no answer.
    async fn out(self, cx: Cx<Regs>, bus: &mut Bus) -> Result<(), PeripheralFault> {
        let answer = self.endpoint.answer(Way::Rx)?;
        let Some(data) = data_receive(cx, bus).await? else { return Ok(()) };
        if let NAK | STALL = answer {
            if data.is_intact {
                let pid = if answer == NAK { HandshakePid::Nak } else { HandshakePid::Stall };
                handshake(cx, bus, pid).await;
            }
            return Ok(());
        }
        let fits = self.store(cx, &data.bytes)?;
        if !data.is_intact {
            return Ok(());
        }
        let is_refused = self.endpoint.is_status_out() && !data.bytes.is_empty();
        if data.pid != pid(self.endpoint.toggle(Way::Rx)) {
            // The host sends it again as it did not see the last ACK.
            handshake(cx, bus, HandshakePid::Ack).await;
        } else if is_refused || !fits {
            handshake(cx, bus, HandshakePid::Stall).await;
        } else {
            handshake(cx, bus, HandshakePid::Ack).await;
            self.end(cx, |regs, endpoint, now| {
                regs.memory.count_set(self.descriptor(Way::Rx), data.bytes.len(), now);
                endpoint.ended(Way::Rx);
            });
        }
        Ok(())
    }

    /// Take the data of an OUT to an isochronous endpoint, whether DATA0 or
    /// DATA1, without a handshake (USB 2.0 section 8.5.5). Data that has an
    /// error or does not fit counts too (section 71.5.5).
    async fn isochronous_out(self, cx: Cx<Regs>, bus: &mut Bus) -> Result<(), PeripheralFault> {
        self.endpoint.answer(Way::Rx)?;
        let Some(data) = data_receive(cx, bus).await? else { return Ok(()) };
        memory::isochronous_check(data.bytes.len())?;
        self.store(cx, &data.bytes)?;
        let room = cx.regs(|regs| regs.memory.room(self.descriptor(Way::Rx)))?;
        self.end(cx, |regs, endpoint, now| {
            let count = data.bytes.len().min(room);
            regs.memory.count_set(self.descriptor(Way::Rx), count, now);
            endpoint.ended(Way::Rx);
        });
        Ok(())
    }

    /// Answer an IN, and wait for the host to acknowledge data. Without that
    /// the data goes again with the next IN (USB 2.0 section 8.6.4).
    async fn r#in(self, cx: Cx<Regs>, bus: &mut Bus) -> Result<(), PeripheralFault> {
        match self.endpoint.answer(Way::Tx)? {
            NAK => {
                handshake(cx, bus, HandshakePid::Nak).await;
                return Ok(());
            }
            STALL => {
                handshake(cx, bus, HandshakePid::Stall).await;
                return Ok(());
            }
            _ => {}
        }
        let is_isochronous = self.endpoint.is_isochronous();
        let most = if is_isochronous { memory::SIZE } else { memory::MAX_PACKET };
        let data = cx.access(|regs, bus| {
            regs.memory_follow(bus);
            regs.memory.packet(self.descriptor(Way::Tx), most)
        })?;
        if is_isochronous {
            memory::isochronous_check(data.len())?;
            full_speed::send(cx, &phy(cx), bus, &Packet::Data { pid: DataPid::Data0, data }).await;
            self.end(cx, |_, endpoint, _| endpoint.ended(Way::Tx));
            return Ok(());
        }
        let pid = pid(self.endpoint.toggle(Way::Tx));
        full_speed::send(cx, &phy(cx), bus, &Packet::Data { pid, data }).await;
        match bus.response_receive().await {
            Some(Ok(Packet::Handshake(HandshakePid::Ack))) => {
                self.end(cx, |_, endpoint, _| endpoint.ended(Way::Tx));
            }
            Some(Ok(_)) => {
                report(cx, "USB, a response from the host other than ACK");
                error(cx);
            }
            // The host did not answer, or with an error.
            None | Some(Err(_)) => error(cx),
        }
        Ok(())
    }
}

/// Take the data packet that follows a token. Without one, or with one that has
/// an error, ERR is set. The data comes with an error of its CRC, as it is in
/// the packet memory then, but not with one of its signalling.
async fn data_receive(cx: Cx<Regs>, bus: &mut Bus) -> Result<Option<Data>, PeripheralFault> {
    let data = full_speed::data_receive(cx, &phy(cx), bus).await?;
    if data.as_ref().is_none_or(|data| !data.is_intact) {
        error(cx);
    }
    Ok(data)
}

fn phy(cx: Cx<Regs>) -> Phy {
    cx.regs(|regs| regs.wires.phy)
}

async fn handshake(cx: Cx<Regs>, bus: &mut Bus, pid: HandshakePid) {
    full_speed::handshake(cx, &phy(cx), bus, pid).await;
}

fn error(cx: Cx<Regs>) {
    act(cx, |regs, _| regs.istr |= ERR);
}

/// Change the registers as the bus has it.
pub(super) fn act<T>(cx: Cx<Regs>, change: impl FnOnce(&mut Regs, &mut BusCx) -> T) -> T {
    cx.access(|regs, bus| regs.noting(bus.cycle, |regs| change(regs, bus)))
}

pub(super) fn report(cx: Cx<Regs>, by: &'static str) {
    full_speed::report(cx, &phy(cx), by);
}
