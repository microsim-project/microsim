//! USART behaviour as `async` tasks.
//!
//! Each engine is a loop that reads like the description of what it does.
//! Where it is in the frame is the position in the code, not a field.
//!
//! The tasks share the registers with the bus side below. A register write
//! raises a signal; the tasks do the rest on their own, at the clock edges
//! they wait for.

use super::{Regs, Usart, write_register};
use crate::avr::Fault;
use crate::sim::net::{Drive, DriverId, Level, NetId};
use crate::sim::{ClockId, Cx, DeviceId, Signal, Sim, State, TaskCx};

async fn transmit(cx: TaskCx, mut regs: State<Regs>, written: Signal, clock: ClockId, txd: DriverId) {
    loop {
        // Wait for a byte, then for the next tick of the bit clock.
        while regs.get(|regs| regs.tx_buffer.is_none()) {
            written.wait().await;
        }
        cx.until_edge(clock, regs.get(|regs| regs.bit_tick_after(regs.tx_written_at))).await;

        // Send frames back to back for as long as bytes keep coming.
        while regs.get(|regs| regs.tx_buffer.is_some()) {
            let now = cx.edge(clock);
            let byte = regs.with(|regs| regs.take_tx_byte(now));
            let bit = regs.get(Regs::bit_cycles);
            cx.drive(txd, Drive::Low);
            cx.edges(clock, bit).await;
            for index in 0..8 {
                cx.drive(txd, if byte >> index & 1 != 0 { Drive::High } else { Drive::Low });
                cx.edges(clock, bit).await;
            }
            cx.drive(txd, Drive::High);
            cx.edges(clock, bit).await;
        }
        let now = cx.edge(clock);
        regs.with(|regs| regs.transmit_complete(now));
    }
}

async fn receive(cx: TaskCx, mut regs: State<Regs>, clock: ClockId, rxd: NetId) {
    loop {
        // Wait for a falling edge while enabled.
        cx.changed(rxd).await;
        if !regs.get(Regs::rx_enabled) || cx.level(rxd) != Level::Low {
            continue;
        }
        let first_sample = cx.view(|view| regs.get(|regs| regs.first_sample(view.nets, view.clock(clock), rxd)));

        // A start bit that votes high was noise.
        cx.until_edge(clock, regs.get(|regs| regs.bit_decided_at(first_sample, 0))).await;
        if cx.view(|view| regs.get(|regs| regs.vote(first_sample, 0, view.nets, view.clock(clock), rxd))) {
            continue;
        }

        cx.until_edge(clock, regs.get(|regs| regs.bit_decided_at(first_sample, 9))).await;
        let now = cx.edge(clock);
        let (byte, frame_error) =
            cx.view(|view| regs.get(|regs| regs.frame(first_sample, view.nets, view.clock(clock), rxd)));
        regs.with(|regs| regs.receive(byte, frame_error, now));
    }
}

/// The bus side: registers, and a signal for the tasks.
pub struct AsyncUsart {
    regs: State<Regs>,
    written: Signal,
    txd: DriverId,
}

impl AsyncUsart {
    /// Start the two tasks as part of the chip `owner`, counting cycles of
    /// `clock`.
    pub fn new(sim: &mut Sim, owner: DeviceId, clock: ClockId, txd: DriverId, rxd: NetId) -> Self {
        let regs = State::new(Regs::default());
        let written = sim.signal();
        sim.spawn_for(owner, |cx| transmit(cx, regs.clone(), written.clone(), clock, txd));
        sim.spawn_for(owner, |cx| receive(cx, regs.clone(), clock, rxd));
        AsyncUsart { regs, written, txd }
    }
}

impl Usart for AsyncUsart {
    fn read(&mut self, addr: u16, _: &mut Cx) -> u8 {
        self.regs.with(|regs| regs.read(addr))
    }

    fn write(&mut self, addr: u16, value: u8, cx: &mut Cx) -> Result<(), Fault> {
        self.regs.with(|regs| write_register(regs, addr, value, self.txd, cx))?;
        self.written.raise();
        Ok(())
    }

    fn next_wake(&self, cycle: u64) -> Option<u64> {
        self.regs.get(|regs| regs.next_interrupt_change(cycle))
    }

    fn interrupts(&self, cycle: u64) -> u32 {
        self.regs.get(|regs| regs.interrupts(cycle))
    }

    fn acknowledge(&mut self, vector: u32) {
        self.regs.with(|regs| regs.acknowledge(vector));
    }

    fn pins_taken(&self) -> (bool, bool) {
        self.regs.get(|regs| (regs.tx_enabled(), regs.rx_enabled()))
    }
}
