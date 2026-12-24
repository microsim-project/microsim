//! The controller's side of the bus, on the clock that CANSEL selects.

use std::future::poll_fn;
use std::pin::{Pin, pin};
use std::task::{Poll, ready};

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_proto::can::{Counters, Event, Frame, Host, Mode, Node};

use super::buffers::Status;
use super::{AIF, ALIF, LBME, LBMI, Regs, TPIF, TSIF};

/// Take part in the traffic whenever CAN_MCR's RESET is clear.
///
/// The function starts with the clock, which firmware's first access starts.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    loop {
        let (turn, takes_part) = cx.regs(|regs| (regs.turns, !regs.reset));
        let mut events: Vec<Pin<Box<dyn Future<Output = ()> + Send>>> =
            vec![Box::pin(clock_fails(cx))];
        if takes_part {
            events.push(Box::pin(node(cx).run()));
        }
        // After the node, which goes bus off.
        events.push(Box::pin(turns(cx, turn)));
        first(events).await;
        let connection = cx.regs(|regs| regs.connection);
        connection.release(&cx);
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

/// Fault once the clock changes, or stops, while the controller takes part.
/// While it does not, the next access has it follow.
async fn clock_fails(cx: Cx<Regs>) {
    loop {
        let source = cx.access(|regs, bus| regs.source(bus));
        cx.wave_changed(source).await;
        if !cx.regs(|regs| regs.reset)
            && let Err(what) = cx.access(Regs::follow_clock)
        {
            cx.fault(PeripheralFault::Unmodelled { what });
        }
    }
}

/// The node on the bus, as the registers have it.
fn node(cx: Cx<Regs>) -> Node<Cx<Regs>, Controller> {
    let clock = cx.nets(|_, clock| clock.clone());
    let (connection, timing, counters) =
        cx.regs(|regs| (regs.connection, regs.timing(), regs.counters()));
    Node::new(cx, connection, clock, timing, counters, Controller(cx))
}

/// The registers, as the node's host.
struct Controller(Cx<Regs>);

impl Controller {
    /// Change the registers as the bus has it, and note what interrupts follow.
    fn act(&self, change: impl FnOnce(&mut Regs) -> Result<(), PeripheralFault>) {
        let result = self.0.access(|regs, bus| {
            let result = regs.noting(bus.cycle, change);
            regs.hold(bus);
            result
        });
        if let Err(fault) = result {
            self.0.fault(fault);
        }
    }
}

impl Host for Controller {
    fn frame(&mut self) -> Option<Frame> {
        self.0.regs(|regs| {
            regs.in_frame = false;
            regs.transmit.start()
        })
    }

    fn changed(&mut self) -> impl Future<Output = ()> + Send {
        self.0.written()
    }

    fn mode(&self) -> Mode {
        self.0.regs(|regs| regs.mode())
    }

    fn event(&mut self, event: Event) {
        self.act(|regs| {
            match event {
                Event::Started { .. } => {
                    regs.in_frame = true;
                    if regs.looped {
                        let what = "CAN after a loopback mode without a software reset";
                        return Err(PeripheralFault::Undefined { what });
                    }
                }
                Event::ArbitrationLost { position } => {
                    regs.alc = position;
                    regs.ifr |= ALIF;
                    regs.ended(Status::LostArbitration)?;
                }
                Event::Received(frame) => regs.receive(frame, false)?,
                Event::Transmitted => regs.ended(Status::Transmitted)?,
                Event::Error { kind, .. } => {
                    regs.error(kind);
                    // Only a transmitter has a message that this can end.
                    regs.ended(Status::Disturbed)?;
                }
                Event::Recovered => regs.recovered(),
            }
            Ok(())
        });
    }

    fn counted(&mut self, counters: Counters) {
        self.act(|regs| {
            regs.counted(counters);
            Ok(())
        });
    }
}

impl Regs {
    /// The message that was being sent has come to `status`.
    fn ended(&mut self, status: Status) -> Result<(), PeripheralFault> {
        let (outcome, sent) = self.transmit.ended(status);
        for (set, bit) in
            [(outcome.primary, TPIF), (outcome.secondary, TSIF), (outcome.aborted, AIF)]
        {
            self.ifr |= if set { bit } else { 0 };
        }
        match sent {
            // Section 33.3.15: "Both loopback modes can receive their own data
            // frames".
            Some(frame) if self.mcr & (LBME | LBMI) != 0 => self.receive(frame, true),
            _ => Ok(()),
        }
    }
}
