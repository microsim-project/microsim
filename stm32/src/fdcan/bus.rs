//! The controller's side of the bus.

use std::future::poll_fn;
use std::pin::{Pin, pin};
use std::task::{Poll, ready};

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::Level;
use microsim_proto::can::{Counters, Event, Fragment, Frame, Host, Mode, Node};

use super::{ASM, IDLE, MON, PXE, RECEIVER, Regs, SYNCHRONIZING, TRANSMITTER, TXP};

/// Take part in the traffic whenever INIT in FDCAN_CCCR is clear.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    loop {
        let (turn, takes_part) = cx.regs(|regs| (regs.turns, regs.takes_part()));
        let mut events: Vec<Pin<Box<dyn Future<Output = ()> + Send>>> = Vec::new();
        if takes_part {
            events.push(Box::pin(node(cx).run()));
        }
        // After the node, which goes bus off, and fills the FIFOs.
        events.push(Box::pin(turns(cx, turn)));
        events.push(Box::pin(timers(cx)));
        events.push(Box::pin(captures(cx)));
        events.push(Box::pin(counts(cx)));
        events.push(Box::pin(forces(cx)));
        first(events).await;
        let (connection, forced) = cx.regs(|regs| (regs.connection, regs.forced()));
        connection.drive(&cx, forced.unwrap_or(true));
    }
}

/// Wait for the controller to leave the bus, or to go back to it: by a write,
/// or by the node, with which this is polled.
async fn turns(cx: Cx<Regs>, turn: u64) {
    let mut written = pin!(cx.written());
    poll_fn(|context| {
        while cx.regs(|regs| regs.turns) == turn {
            ready!(written.as_mut().poll(context));
            written.set(cx.written());
        }
        Poll::Ready(())
    })
    .await;
}

/// Have the timestamp and the timeout counter set their flags in time. What
/// they do next can change with a write, or by the node.
async fn timers(cx: Cx<Regs>) {
    let mut written = pin!(cx.written());
    let mut wait = None;
    poll_fn(|context| {
        loop {
            while written.as_mut().poll(context).is_ready() {
                written.set(cx.written());
            }
            cx.access(|regs, bus| regs.noting(bus, |_, _| ()));
            let Some(at) = cx.regs(|regs| regs.time_next()) else { return Poll::<()>::Pending };
            if wait.as_ref().is_none_or(|&(until, _)| until != at) {
                wait = Some((at, cx.until(at)));
            }
            if let Some((_, wait)) = &mut wait
                && Pin::new(wait).poll(context).is_pending()
            {
                return Poll::Pending;
            }
        }
    })
    .await;
}

/// The count of TIM3, its lower half.
async fn count(cx: Cx<Regs>) -> u16 {
    let addr = cx.regs(|regs| regs.tim3).expect("a chip with TIM3");
    // Without its clock TIM3 reads as 0, or stops the run if it is not at 0.
    cx.bus_read(addr, Size::Word).await.expect("TIM3 is on the bus") as u16
}

/// Capture the count of TIM3 as a frame starts.
async fn captures(cx: Cx<Regs>) {
    loop {
        // The node is polled before this, and says so then.
        poll_fn(|_| match cx.regs(|regs| std::mem::take(&mut regs.time.captures)) {
            true => Poll::Ready(()),
            false => Poll::Pending,
        })
        .await;
        let count = count(cx).await;
        cx.regs(|regs| regs.time.captured = count);
    }
}

/// Answer the reads of FDCAN_TSCV with the count of TIM3.
async fn counts(cx: Cx<Regs>) {
    loop {
        let access = cx.deferred().await;
        let count = count(cx).await;
        cx.answer(access, Ok(count.into()));
    }
}

/// Put on the pin what TX in FDCAN_TEST has there. As it lets go, a node on the
/// bus drives the pin from its next bit on: "TX is controlled by the CAN core,
/// updated at the end of the CAN bit time" (section 70.4.4).
async fn forces(cx: Cx<Regs>) {
    let mut last = cx.regs(|regs| regs.forced());
    loop {
        cx.written().await;
        let (connection, forced, takes_part) =
            cx.regs(|regs| (regs.connection, regs.forced(), regs.takes_part()));
        if forced != last && (forced.is_some() || !takes_part) {
            connection.drive(&cx, forced.unwrap_or(true));
        }
        last = forced;
    }
}

/// The node on the bus, as the registers have it.
fn node(cx: Cx<Regs>) -> Node<Cx<Regs>, Controller> {
    let clock = cx.nets(|_, clock| clock.clone());
    let (connection, timing, counters, flexible) =
        cx.regs(|regs| (regs.connection, regs.timing(), regs.counters, regs.flexible()));
    let node = Node::new(cx, connection, clock, timing, counters, Controller(cx));
    match flexible {
        Some(flexible) => node.with_flexible(flexible),
        None => node,
    }
}

/// The registers, as the node's host.
struct Controller(Cx<Regs>);

impl Controller {
    fn act<T>(&self, change: impl FnOnce(&mut Regs, &mut BusCx) -> T) -> T {
        self.0.access(|regs, bus| regs.noting(bus, change))
    }
}

impl Host for Controller {
    fn frame(&mut self) -> Option<Frame> {
        let result: Result<_, PeripheralFault> = self.act(|regs, bus| {
            regs.activity = IDLE;
            // The node also asks as another starts a frame.
            if regs.loops_back() || bus.nets.level(regs.rx) == Level::High {
                regs.clock_stop();
            }
            regs.transmission_start(bus)
        });
        result.unwrap_or_else(|fault| {
            self.0.fault(fault);
            None
        })
    }

    async fn changed(&mut self) {
        self.0.written().await;
    }

    fn mode(&self) -> Mode {
        self.0.regs(|regs| {
            let (loops_back, is_silent) = (regs.loops_back(), regs.cccr & MON != 0);
            Mode {
                internal: loops_back && is_silent,
                deaf: loops_back,
                silent: is_silent,
                forced: regs.forced(),
                ..Mode::default()
            }
        })
    }

    /// Section 70.3.4: in restricted operation mode, "In case of an error
    /// condition or overload condition, it does not send dominant bits.
    /// Instead, it waits for the occurrence of a bus-idle condition".
    fn signals_errors(&self) -> bool {
        self.0.regs(|regs| regs.cccr & ASM == 0)
    }

    fn signals_overload(&self) -> bool {
        self.signals_errors()
    }

    /// Section 70.4.13: "129 occurrences of bus-idle (129 × 11 consecutive
    /// recessive bits)". The CAN specification has 128.
    fn recoveries(&self) -> u8 {
        129
    }

    /// Section 70.4.6: with TXP set, it "pauses for two CAN bit times before
    /// starting the next transmission after successfully transmitting a frame".
    fn pause(&self) -> u32 {
        if self.0.regs(|regs| regs.cccr & TXP != 0) { 2 } else { 0 }
    }

    fn event(&mut self, event: Event) {
        self.act(|regs, bus| match event {
            Event::Started { transmits } => {
                regs.stamp_capture();
                regs.activity = if transmits { TRANSMITTER } else { RECEIVER };
            }
            Event::ArbitrationLost { .. } => {
                regs.activity = RECEIVER;
                regs.transmission_end(false);
            }
            Event::Received(frame) => {
                regs.frame_end();
                regs.received(&frame, bus);
            }
            Event::Transmitted => {
                regs.frame_end();
                let sent = regs.transmission_end(true);
                // "In loop-back mode, the FDCAN treats its own transmitted
                // messages as received messages" (section 70.3.4).
                if let Some(frame) = sent
                    && regs.loops_back()
                {
                    regs.received(&frame, bus);
                }
            }
            Event::Error { kind, .. } => {
                regs.error(kind);
                // Only a transmitter has a frame that this can end.
                regs.transmission_end(false);
            }
            Event::Recovered => {}
        });
    }

    fn damaged(&mut self, fragment: Fragment) {
        self.act(|regs, bus| regs.damaged(&fragment, bus));
    }

    fn data_phase(&mut self) {
        if let Err(fault) = self.act(|regs, _| regs.data_phase()) {
            self.0.fault(fault);
        }
    }

    /// Section 70.3.4: "the operation state to change from receiver
    /// (ACT[1:0] = 10 in FDCAN_PSR) to integrating".
    fn exception(&mut self) {
        self.act(|regs, _| {
            regs.last_flexible |= PXE;
            regs.activity = SYNCHRONIZING;
        });
    }

    fn compensated(&mut self, position: u32) {
        self.act(|regs, _| regs.compensation = position);
    }

    fn counted(&mut self, counters: Counters) {
        self.act(|regs, _| regs.counted(counters));
    }
}
