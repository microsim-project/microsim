//! The external memory interface of the ATmega640 family, DS40002211A
//! chapter 9.
//!
//! With SRE set, the data space above SRAM is external memory, reached
//! through AD7:0, A15:8, ALE, RD and WR, which the interface takes over from
//! the ports. The address space can be split in two sectors with wait
//! states of their own, and XMM gives the high address lines that are not
//! needed back to port C.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): each
//! access to external memory holds the instruction that makes it, while
//! the interface runs a bus cycle on the pins, and answers at its end. The
//! core counts how much that lengthens the instruction.
//!
//! # Timing model
//!
//! A bus cycle starts in T1, the cycle before the one in which an access to
//! SRAM is made, and lasts 3 cycles, 4, 5 or 6 with one to three wait
//! states (figures 9-3 to 9-6):
//!
//! - T1: ALE rises, and the address goes out on A15:8.
//! - T2: the address goes out on AD7:0, and ALE falls.
//! - T3: RD or WR falls. A read lets AD7:0 go, and a write puts its data on
//!   them.
//! - One, two or three cycles later: the strobe rises, and a read takes AD7:0
//!   as it is just then.
//! - With three wait states, one more cycle passes before the next address.
//!
//! The chip counts whole cycles, so a change happens at the rising edge
//! that starts its cycle. The figures have ALE rise and fall half a cycle
//! later, at the falling edges of T1 and T2, and the data of a write, or a
//! read letting AD7:0 go, half way through T3. The model keeps the order
//! the latch and the memory rely on: ALE falls after the address is on
//! AD7:0, in the same instant, and AD7:0 change only a cycle later.
//!
//! Between bus cycles ALE is low, RD and WR are high, A15:8 keep the last
//! address, and AD7:0 the data of a write until the next address. After a
//! read, or before the first access, the interface does not drive AD7:0.
//! Then they are inputs, with their pull-ups as PORTA says (table 13-4),
//! and the bus keeper, if XMBK is set, holds the last level on them
//! (section 9.4.2).
//!
//! # Internal accesses
//!
//! While SRE is set, an access to internal memory through the data space
//! shows on the pins too, without RD or WR (section 9.1.1). That is any
//! access LD, ST, LDS, STS, PUSH, POP, a call, a return or an interrupt
//! entry makes below external memory, to the registers too, but not one of
//! IN or OUT. It runs the bus cycle of an external access from the same T1
//! to T3, where a write puts its data out and a read lets AD7:0 go, and
//! does not lengthen the instruction. The next access cuts it short.
//!
//! The datasheet says no more than that. An Arduino Mega 2560 settled the
//! rest (`tests/firmware/xmem-internal.c`): one ALE pulse for each such
//! instruction, none for IN and OUT, the address and then the data of a
//! write on AD7:0, later than for an external one, and after a read the
//! address. A call or return moves its bytes in the same cycle, so they
//! give one pulse there too. Which address AD7:0 then show, the hardware
//! test did not see: the model shows the last byte's.
//!
//! Not modelled, and a fault when used: an access to external memory while
//! SRE is clear, which the datasheet leaves undefined. Section 9.1.1 says
//! only that the space above SRAM is then not mapped into SRAM.

use crate::layout::{Layout, ModelledRegister};
use microsim_core::Finding;
use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Deferred, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId};
use microsim_core::sim::{first, join};
use std::pin::Pin;

#[cfg(test)]
mod tests;

/// External Memory Control Register A, section 9.4.1. The ATmega328P has
/// no external memory interface, so the model knows its registers at the
/// ATmega2560's addresses.
pub const XMCRA: u16 = 0x74;
/// External Memory Control Register B, section 9.4.2.
pub const XMCRB: u16 = 0x75;

/// The registers the model implements.
pub const REGISTERS: [ModelledRegister; 2] = [
    ModelledRegister { name: "XMCRA", bytes: &[XMCRA], reset: Some(0) },
    ModelledRegister { name: "XMCRB", bytes: &[XMCRB], reset: Some(0) },
];

// XMCRA
/// External SRAM/XMEM Enable.
const SRE: u8 = 1 << 7;

/// Wait-state Sector Limit, bits 6:4.
const SRL_SHIFT: u8 = 4;
/// Wait-state Select Bits for the Upper Sector, bits 3:2.
const SRW1_SHIFT: u8 = 2;
/// Wait-state Select Bits for the Lower Sector, bits 1:0.
const SRW0_SHIFT: u8 = 0;

// XMCRB
/// External Memory Bus-keeper Enable.
const XMBK: u8 = 1 << 7;
/// External Memory High Mask, bits 2:0. Bits 6:3 are reserved and read as
/// zero.
const XMM: u8 = 0b111;

/// The number of the signal that internal memory is read: its data is the
/// address.
const INTERNAL_READ: u32 = 0;
/// The number of the signal that internal memory is written: its data is the
/// address and the value.
const INTERNAL_WRITE: u32 = 1;

/// What the core tells the interface about an access to internal memory at
/// `addr`, which writes the value `write` or reads, so that it shows on the
/// pins.
pub fn internal(addr: u16, write: Option<u8>) -> Signal {
    let number = if write.is_some() { INTERNAL_WRITE } else { INTERNAL_READ };
    Signal { number, data: [addr.into(), write.unwrap_or(0).into()] }
}

/// What the interface drives, and what it reads.
#[derive(Clone, Copy, Debug)]
pub struct Wires {
    /// High while SRE is set, which makes the port give AD7:0 over:
    /// [`crate::gpio::Takeover::Bus`].
    pub enabled: DriverId,
    /// AD0 to AD7, which the port passes on to the pins while `enabled`.
    pub ad: [DriverId; 8],
    /// The inputs of the pins of AD0 to AD7.
    pub ad_in: [InputId; 8],
    /// The bus keeper on each pin of AD0 to AD7.
    pub keepers: [DriverId; 8],
    /// A8 to A15, which the port passes on to the pins while they are
    /// driven: [`crate::gpio::Takeover::Output`]. So are ALE, RD and WR.
    pub a: [DriverId; 8],
    pub ale: DriverId,
    pub rd: DriverId,
    pub wr: DriverId,
    /// A net of the interface's own that it toggles with `settle` to wait
    /// for the pins to take what it drove, before ALE falls.
    pub settled: NetId,
    pub settle: DriverId,
}

/// The external memory interface as a peripheral of the chip.
pub type Xmem = Async<Regs>;

/// The interface with its registers where `layout` puts them, and external
/// memory from `external` to the end of the data space.
pub fn placed(wires: Wires, layout: Layout, external: u16) -> Xmem {
    let regs = Regs { wires, layout, external, xmcra: 0, xmcrb: 0, address: 0, shown: None };
    Async::new(regs, behaviour)
}

/// Everything the interface does over time.
async fn behaviour(cx: Cx<Regs>) {
    join(bus(&cx), keeper(&cx)).await;
}

/// An access that the interface runs a bus cycle for.
enum Access {
    /// To external memory, which the bus cycle answers.
    External(Deferred),
    Internal(Internal),
}

/// An access to internal memory, as the interface shows it.
#[derive(Clone, Copy, Debug)]
struct Internal {
    addr: u16,
    /// The value of a write.
    write: Option<u8>,
}

/// What the bus task races: the next access of either kind, or the end of a
/// bus cycle.
type Race<'a> = Pin<Box<dyn Future<Output = Option<Access>> + Send + 'a>>;

/// The two kinds of access to race for the next one.
fn next_access(cx: &Cx<Regs>) -> [Race<'_>; 2] {
    let external = async { Some(Access::External(cx.deferred().await)) };
    let internal = async {
        loop {
            if let Some(internal) = cx.regs(|regs| regs.shown.take()) {
                return Some(Access::Internal(internal));
            }
            cx.written().await;
        }
    };
    [Box::pin(external), Box::pin(internal)]
}

/// Run a bus cycle for each access, from its T1. One to external memory
/// is answered at the end of its bus cycle. The instruction does not wait for
/// that of one to internal memory, and the next access cuts it short.
async fn bus(cx: &Cx<Regs>) {
    let mut next = None;
    loop {
        let access = match next.take() {
            Some(access) => access,
            None => first(next_access(cx)).await.1.expect("only accesses race"),
        };
        match access {
            Access::External(access) => {
                let write = access.write.map(|value| value as u8);
                let value = bus_cycle(cx, access.addr as u16, write, true).await;
                cx.answer(access, Ok(u32::from(value)));
            }
            Access::Internal(Internal { addr, write }) => {
                let shown: Race = Box::pin(async move {
                    bus_cycle(cx, addr, write, false).await;
                    None
                });
                // The next access comes first, so that a bus cycle cut short
                // does nothing more at the cycle the next one starts.
                next = first(next_access(cx).into_iter().chain([shown])).await.1;
            }
        }
    }
}

/// Run a bus cycle for an access to `addr` from T1, now, and return what a
/// read takes from AD7:0: 0 for internal memory, which `external` is
/// false for. Then RD and WR stay high, and the cycle ends in T3 with the
/// data of a write on AD7:0, or with them let go for a read.
async fn bus_cycle(cx: &Cx<Regs>, addr: u16, write: Option<u8>, external: bool) -> u8 {
    let t1 = cx.now();
    cx.access(|regs, bus| regs.address_out(addr, bus));
    cx.until(t1 + 1).await;
    // The port passes AD7:0 on to the pins a step after the interface
    // drives them. ALE goes the same way, so it falls a step after the
    // address is on the pins, and a latch on its falling edge takes it.
    let settled = cx.regs(|regs| regs.wires.settled);
    let toggle = if cx.level(settled) == Level::High { Drive::Low } else { Drive::High };
    let toggled = cx.changed(settled);
    cx.access(|regs, bus| {
        regs.drive_ad(addr as u8, bus);
        bus.drive(regs.wires.settle, toggle);
    });
    toggled.await;
    cx.access(|regs, bus| bus.drive(regs.wires.ale, Drive::Low));
    cx.until(t1 + 2).await;
    if !external {
        cx.access(|regs, bus| regs.data_out(write, bus));
        return 0;
    }
    let (strobe, idle) = cx.regs(|regs| regs.wait_states(addr));
    cx.access(|regs, bus| regs.strobe(write, bus));
    cx.until(t1 + 2 + strobe).await;
    let value = cx.access(|regs, bus| regs.strobe_ends(write.is_none(), bus));
    if idle > 0 {
        cx.until(t1 + 2 + strobe + idle).await;
    }
    value
}

/// Keep each line of AD7:0 at its last level while XMBK is set.
async fn keeper(cx: &Cx<Regs>) {
    let wires = cx.regs(|regs| regs.wires);
    let nets: [NetId; 8] = cx.nets(|nets, _| wires.ad_in.map(|input| nets.input_net(input)));
    let mut kept = [Drive::HighZ; 8];
    loop {
        let on = cx.regs(|regs| regs.xmcrb & XMBK != 0);
        for bit in 0..8 {
            let keep = match cx.level(nets[bit]) {
                _ if !on => Drive::HighZ,
                Level::High => Drive::PullUp,
                Level::Low => Drive::PullDown,
                // Nothing to keep yet.
                _ => kept[bit],
            };
            if keep != kept[bit] {
                kept[bit] = keep;
                cx.drive(wires.keepers[bit], keep);
            }
        }
        let changes = nets.map(|net| cx.changed(net));
        first(std::iter::once(cx.written()).chain(changes)).await;
    }
}

/// The registers, and what the interface last put on its lines.
#[derive(Clone)]
pub struct Regs {
    wires: Wires,
    layout: Layout,
    /// The first address of external memory: the one after SRAM.
    external: u16,
    xmcra: u8,
    xmcrb: u8,
    /// The last address the interface put out.
    address: u16,
    /// The access to internal memory to show next, until the bus task takes it.
    shown: Option<Internal>,
}

/// The drive of a line at `level`.
fn drive(level: bool) -> Drive {
    if level { Drive::High } else { Drive::Low }
}

impl Regs {
    /// Whether the interface is on: SRE.
    pub(crate) fn enabled(&self) -> bool {
        self.xmcra & SRE != 0
    }

    /// How many of A15:8, from A8 up, are the interface's, as XMM leaves
    /// them: table 9-4.
    fn high_bits(&self) -> usize {
        [8, 7, 6, 5, 4, 3, 2, 0][usize::from(self.xmcrb & XMM)]
    }

    /// The cycles RD or WR is low for an access to `addr`, and the cycles
    /// after, before the next address: tables 9-2 and 9-3.
    fn wait_states(&self, addr: u16) -> (u64, u64) {
        // Table 9-2: SRL 0 and 1 make the whole space the upper sector.
        let srl = self.xmcra >> SRL_SHIFT & 0b111;
        let lower = srl >= 2 && addr < u16::from(srl) << 13;
        let srw = self.xmcra >> if lower { SRW0_SHIFT } else { SRW1_SHIFT } & 0b11;
        // Table 9-3: wait one, two or two cycles during the strobe, and with
        // the last one cycle before driving out a new address.
        match srw {
            0 => (1, 0),
            1 => (2, 0),
            2 => (3, 0),
            _ => (3, 1),
        }
    }

    /// Drive A15:8 with the bits of `address` that are the interface's,
    /// and let the others go.
    fn drive_high_address(&self, bus: &mut BusCx) {
        let bits = if self.enabled() { self.high_bits() } else { 0 };
        for (bit, &driver) in self.wires.a.iter().enumerate() {
            let level = self.address >> (8 + bit) & 1 != 0;
            bus.drive(driver, if bit < bits { drive(level) } else { Drive::HighZ });
        }
    }

    /// Put `value` on AD7:0.
    fn drive_ad(&self, value: u8, bus: &mut BusCx) {
        for (bit, &driver) in self.wires.ad.iter().enumerate() {
            bus.drive(driver, drive(value >> bit & 1 != 0));
        }
    }

    /// Let AD7:0 go.
    fn release_ad(&self, bus: &mut BusCx) {
        for &driver in &self.wires.ad {
            bus.drive(driver, Drive::HighZ);
        }
    }

    /// T1: ALE rises, and the address goes out on A15:8.
    fn address_out(&mut self, addr: u16, bus: &mut BusCx) {
        self.address = addr;
        bus.drive(self.wires.ale, Drive::High);
        self.drive_high_address(bus);
    }

    /// T3: a read lets AD7:0 go, and a write puts its data out.
    fn data_out(&self, write: Option<u8>, bus: &mut BusCx) {
        match write {
            Some(value) => self.drive_ad(value, bus),
            None => self.release_ad(bus),
        }
    }

    /// T3 of an access to external memory: [`Regs::data_out`], and the
    /// strobe falls.
    fn strobe(&self, write: Option<u8>, bus: &mut BusCx) {
        self.data_out(write, bus);
        let strobe = if write.is_some() { self.wires.wr } else { self.wires.rd };
        bus.drive(strobe, Drive::Low);
    }

    /// The strobe rises. A read takes AD7:0 as they are just then, and
    /// returns it.
    ///
    /// A line that floats reads as 0, and one at a level nobody knows too.
    /// Either is a finding: the memory did not drive the bus.
    fn strobe_ends(&self, read: bool, bus: &mut BusCx) -> u8 {
        let mut value = 0;
        if read {
            let time = bus.clock.time_of_edge(bus.cycle);
            for (bit, &input) in self.wires.ad_in.iter().enumerate() {
                let net = bus.nets.input_net(input);
                match bus.nets.reading_at(input, time) {
                    Level::High => value |= 1 << bit,
                    Level::Low => {}
                    Level::Floating => {
                        bus.report(Finding::floating_input(net, time, "the XMEM interface"));
                    }
                    Level::Unknown | Level::Conflict => {
                        bus.report(Finding::unknown_input(net, time, "the XMEM interface"));
                    }
                }
            }
        }
        bus.drive(if read { self.wires.rd } else { self.wires.wr }, Drive::High);
        value
    }

    /// Take the pins over, or give them back, as SRE and XMM say.
    fn drive_pins(&self, was_enabled: bool, bus: &mut BusCx) {
        let on = self.enabled();
        self.drive_high_address(bus);
        if on == was_enabled {
            return;
        }
        let (enabled, idle_low, idle_high) = if on {
            (Drive::High, Drive::Low, Drive::High)
        } else {
            (Drive::HighZ, Drive::HighZ, Drive::HighZ)
        };
        bus.drive(self.wires.enabled, enabled);
        bus.drive(self.wires.ale, idle_low);
        bus.drive(self.wires.rd, idle_high);
        bus.drive(self.wires.wr, idle_high);
        self.release_ad(bus);
    }

    /// An access to external memory, which the bus cycle answers.
    fn external_access(&self, bus: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled() {
            return Err(PeripheralFault::Undefined {
                what: "an access above SRAM while the external memory interface is off (SRE)",
            });
        }
        bus.defer()
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let addr = addr as u16;
        if addr >= self.external {
            self.external_access(cx)?;
            return Ok(0);
        }
        Ok(u32::from(match self.layout.model(addr) {
            XMCRA => self.xmcra,
            XMCRB => self.xmcrb,
            _ => unreachable!("not an XMEM register: {addr:#x}"),
        }))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let addr = addr as u16;
        if addr >= self.external {
            return self.external_access(cx);
        }
        let was_enabled = self.enabled();
        match self.layout.model(addr) {
            XMCRA => self.xmcra = value as u8,
            XMCRB => self.xmcrb = value as u8 & (XMBK | XMM),
            _ => unreachable!("not an XMEM register: {addr:#x}"),
        }
        self.drive_pins(was_enabled, cx);
        Ok(())
    }
}

/// The interface raises no interrupts.
impl Registers for Regs {
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        let [addr, value] = signal.data;
        let write = match signal.number {
            INTERNAL_READ => None,
            INTERNAL_WRITE => Some(value as u8),
            number => unreachable!("the core has no signal {number} for the interface"),
        };
        self.shown = Some(Internal { addr: addr as u16, write });
        Ok(())
    }
}
