//! USART behaviour as `async` tasks.
//!
//! Each engine is a loop that reads like the description of what it does.
//! Where it is in the frame is the position in the code, not a field.

use std::cell::RefCell;
use std::rc::Rc;

use super::{Regs, Usart, write_register};
use crate::avr::Fault;
use crate::sim::net::{Drive, DriverId, Level, NetId, Nets};
use crate::sim::task::{Cx, Handle, Signal, Tasks};

async fn transmit(p: Handle<Regs>, txd: DriverId) {
    loop {
        // Wait for a byte, then for the next tick of the bit clock.
        while p.with(|regs| regs.tx_buffer.is_none()) {
            p.signal(Signal::Write).await;
        }
        p.until(p.with(|regs| regs.bit_tick_after(regs.tx_written_at))).await;

        // Send frames back to back for as long as bytes keep coming.
        while p.with(|regs| regs.tx_buffer.is_some()) {
            let now = p.now();
            let byte = p.with(|regs| regs.take_tx_byte(now));
            p.drive(txd, Drive::Low);
            next_bit(&p).await;
            for bit in 0..8 {
                p.drive(txd, if byte >> bit & 1 != 0 { Drive::High } else { Drive::Low });
                next_bit(&p).await;
            }
            p.drive(txd, Drive::High);
            next_bit(&p).await;
        }
        let now = p.now();
        p.with(|regs| regs.transmit_complete(now));
    }
}

/// Wait one bit time.
async fn next_bit(p: &Handle<Regs>) {
    p.until(p.now() + p.with(|regs| regs.bit_cycles())).await;
}

async fn receive(p: Handle<Regs>, rxd: NetId) {
    loop {
        // Wait for a falling edge while enabled.
        p.signal(Signal::Net).await;
        let falling = p.board(|regs, nets, _| regs.rx_enabled() && nets.level(rxd) == Level::Low);
        if !falling {
            continue;
        }
        let first_sample = p.board(|regs, nets, clock| regs.first_sample(nets, clock, rxd));

        // A start bit that votes high was noise.
        p.until(p.with(|regs| regs.bit_decided_at(first_sample, 0))).await;
        if p.board(|regs, nets, clock| regs.vote(first_sample, 0, nets, clock, rxd)) {
            continue;
        }

        p.until(p.with(|regs| regs.bit_decided_at(first_sample, 9))).await;
        let now = p.now();
        p.board(|regs, nets, clock| {
            let (byte, frame_error) = regs.frame(first_sample, nets, clock, rxd);
            regs.receive(byte, frame_error, now);
        });
    }
}

pub struct AsyncUsart {
    tasks: Tasks<Regs>,
    txd: DriverId,
}

impl AsyncUsart {
    /// `nets` is the simulation's handle to its nets, which the tasks read.
    pub fn new(txd: DriverId, rxd: NetId, nets: Rc<RefCell<Nets>>) -> Self {
        let mut tasks = Tasks::new(Regs::default(), nets);
        tasks.spawn(|p| transmit(p, txd));
        tasks.spawn(|p| receive(p, rxd));
        AsyncUsart { tasks, txd }
    }
}

impl Usart for AsyncUsart {
    fn read(&mut self, addr: u16, _: &mut Cx) -> u8 {
        self.tasks.regs(|regs| regs.read(addr))
    }

    fn write(&mut self, addr: u16, value: u8, cx: &mut Cx) -> Result<(), Fault> {
        self.tasks.regs(|regs| write_register(regs, addr, value, self.txd, cx))?;
        self.tasks.run(cx, Some(Signal::Write));
        Ok(())
    }

    fn run(&mut self, cx: &mut Cx) {
        // A task that wakes may wait for a cycle that is already due.
        while self.tasks.next_wake().is_some_and(|at| at <= cx.cycle) {
            let due = self.tasks.next_wake().expect("checked above");
            self.tasks.run(&mut Cx { cycle: due, nets: cx.nets, clock: cx.clock, effects: cx.effects }, None);
        }
    }

    fn rx_changed(&mut self, cx: &mut Cx) {
        self.tasks.run(cx, Some(Signal::Net));
    }

    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let interrupt = self.tasks.regs(|regs| regs.next_interrupt_change(cycle));
        [self.tasks.next_wake(), interrupt].into_iter().flatten().min()
    }

    fn interrupts(&self, cycle: u64) -> u32 {
        self.tasks.regs(|regs| regs.interrupts(cycle))
    }

    fn acknowledge(&mut self, vector: u32) {
        self.tasks.regs(|regs| regs.acknowledge(vector));
    }

    fn pins_taken(&self) -> (bool, bool) {
        self.tasks.regs(|regs| (regs.tx_enabled(), regs.rx_enabled()))
    }
}
