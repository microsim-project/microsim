//! The W65C22 Versatile Interface Adapter, after the W65C22 datasheet of
//! 2010-09-13, cited below as "the datasheet".
//!
//! Modelled: ports A and B with their data direction registers, CA1, CA2,
//! CB1 and CB2 as interrupt inputs and CA2 and CB2 as fixed outputs, the
//! interrupt flags and enables with IRQB, T1 in its one-shot and free-run
//! modes, and T2 as an interval timer. Not modelled, and a fault when
//! firmware selects it: the shift register, input latching, T1's output on
//! PB7, T2's counting of pulses on PB6, and the handshake and pulse outputs
//! on CA2 and CB2.
//!
//! The timers are not stepped every cycle. They catch up when a register is
//! accessed, and the `async` function waits for the cycle at which an
//! enabled flag is set, to drive IRQB.
//!
//! Timing, from figures 2-3 and 2-4: after a write to T1C-H or T2C-H in
//! cycle W of N, the counter reads N in cycle W+1, 0 in cycle W+N+1 and
//! 0xFFFF in cycle W+N+2, when the flag is set. T1 then reloads from its
//! latches, and times out every N+2 cycles. T2 counts on through 0xFFFF.
// TODO: the figures have IRQB fall half a cycle into W+N+2. This sets the
// flag and drives IRQB at the start of that cycle, which needs a test on
// hardware.

use std::iter;

use microsim_chipdesc::Peripheral as Description;
use microsim_core::Fault;
use microsim_core::finding::Finding;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets};

/// The registers at RS3 to RS0. Table 2-1.
const REGISTERS: [&str; 16] = [
    "ORB", "ORA", "DDRB", "DDRA", "T1CL", "T1CH", "T1LL", "T1LH", "T2CL", "T2CH", "SR", "ACR",
    "PCR", "IFR", "IER", "ORA_NH",
];

/// The bits of IFR and IER. Table 2-11.
const CA2: u8 = 1 << 0;
const CA1: u8 = 1 << 1;
const CB2: u8 = 1 << 3;
const CB1: u8 = 1 << 4;
const T2: u8 = 1 << 5;
const T1: u8 = 1 << 6;
const FLAGS: u8 = 0x7F;

/// The control lines, in the order of [`Via::control`], with their flags.
const CONTROL: [(u8, &str); 4] = [
    (CA1, "the W65C22's CA1"),
    (CA2, "the W65C22's CA2"),
    (CB1, "the W65C22's CB1"),
    (CB2, "the W65C22's CB2"),
];

/// The pins of a W65C22, on the board's nets.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub pa: [NetId; 8],
    pub pb: [NetId; 8],
    /// CA1, CA2, CB1 and CB2.
    pub control: [NetId; 4],
    /// The net IRQB reaches through a diode that conducts while IRQB is
    /// low, as section 3.5 suggests for sharing the line: IRQB pulls it
    /// low, or leaves it alone.
    pub irqb: NetId,
}

/// The drivers of the pins that can be outputs.
#[derive(Clone, Copy, Debug)]
struct Drivers {
    pa: [DriverId; 8],
    pb: [DriverId; 8],
    ca2: DriverId,
    cb2: DriverId,
    irqb: DriverId,
}

/// A count down of T1 or T2: the counter reads `value` in cycle `from`, and
/// one less in each cycle after.
#[derive(Clone, Copy, Debug)]
struct Run {
    from: u64,
    value: u16,
}

impl Run {
    /// The cycle in which the counter reads 0xFFFF, when the flag is set.
    fn timeout(self) -> u64 {
        self.from + u64::from(self.value) + 1
    }
}

/// The registers and the state of a W65C22.
#[derive(Clone, Debug)]
pub struct Via {
    name: String,
    base: u32,
    /// The bytes from one copy of the registers to the next.
    repeat: u32,
    pins: Pins,
    drivers: Drivers,
    ora: u8,
    orb: u8,
    ddra: u8,
    ddrb: u8,
    acr: u8,
    pcr: u8,
    ifr: u8,
    ier: u8,
    /// T1's low and high latches, undefined until written.
    t1_latch: [Option<u8>; 2],
    /// T1's count, undefined until T1C-H is written.
    t1: Option<Run>,
    /// In one-shot mode, T1 sets its flag once for each load.
    t1_armed: bool,
    t2_latch: Option<u8>,
    t2: Option<Run>,
    /// T2 sets its flag once for each load.
    t2_armed: bool,
    /// The control lines as last seen high or low.
    control: [Option<bool>; 4],
    /// IRQB as last driven: low while true.
    irqb: Option<bool>,
}

/// A W65C22 as `description` places it, on `pins`. Its registers must be
/// where table 2-1 puts them.
pub fn new(description: &Description, pins: Pins, nets: &mut Nets) -> Result<Async<Via>, String> {
    let name = &description.name;
    let (Some(base), Some(size)) = (description.base, description.size) else {
        return Err(format!("{name} has no block"));
    };
    let repeat = description.repeat.unwrap_or(size);
    if repeat != 16 {
        return Err(format!("{name}'s registers take {repeat} bytes, not 16"));
    }
    for (offset, register) in REGISTERS.iter().enumerate() {
        let address = base + offset as u32;
        if !description.registers.iter().any(|r| r.name == *register && r.address == address) {
            return Err(format!("{name} has no {register} at {address:#06x}"));
        }
    }
    let drivers = Drivers {
        pa: pins.pa.map(|net| nets.add_driver(net)),
        pb: pins.pb.map(|net| nets.add_driver(net)),
        ca2: nets.add_driver(pins.control[1]),
        cb2: nets.add_driver(pins.control[3]),
        irqb: nets.add_driver(pins.irqb),
    };
    let via = Via {
        name: name.clone(),
        base,
        repeat,
        pins,
        drivers,
        ora: 0,
        orb: 0,
        ddra: 0,
        ddrb: 0,
        acr: 0,
        pcr: 0,
        ifr: 0,
        ier: 0,
        t1_latch: [None; 2],
        t1: None,
        t1_armed: false,
        t2_latch: None,
        t2: None,
        t2_armed: false,
        control: [None; 4],
        irqb: None,
    };
    Ok(Async::new(via, behaviour))
}

/// Catch up, look at the control lines and drive IRQB: whenever a register
/// is written, a control line changes, or an enabled timer sets its flag.
async fn behaviour(cx: Cx<Via>) {
    loop {
        let (wake, control) = cx.access(|via, bus| {
            via.catch_up(bus.cycle);
            via.edges(bus);
            via.drive_irqb(bus);
            (via.next_wake(), via.pins.control)
        });
        let lines = control.into_iter().map(|net| cx.changed(net));
        first(iter::once(cx.written()).chain(lines).chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Via {
    fn unmodelled(&self, what: &'static str) -> Fault {
        Fault::UnmodelledIn { peripheral: self.name.clone(), what }
    }

    /// Whether T1 runs freely, ACR6. Table 2-8.
    fn free_run(&self) -> bool {
        self.acr & 0x40 != 0
    }

    /// The mode of CA2, or with `b` CB2: PCR bits 1 to 3 or 5 to 7.
    /// Table 2-5.
    fn mode2(&self, b: bool) -> u8 {
        let shift = if b { 5 } else { 1 };
        (self.pcr >> shift) & 7
    }

    /// Whether CA2, or with `b` CB2, is an independent interrupt input,
    /// whose flag an access to ORA or ORB leaves alone. Table 2-5.
    fn independent(&self, b: bool) -> bool {
        matches!(self.mode2(b), 1 | 3)
    }

    /// Set the timers' flags that are due by `cycle`.
    fn catch_up(&mut self, cycle: u64) {
        if let Some(run) = self.t1
            && run.timeout() <= cycle
        {
            // After the first timeout, T1 reloads from its latches and
            // times out every latch + 2 cycles: fire once for all of them.
            if self.t1_armed || self.free_run() {
                self.ifr |= T1;
            }
            self.t1_armed = false;
            let latch = self.t1_latch();
            let reload = Run { from: run.timeout() + 1, value: latch };
            let period = u64::from(latch) + 2;
            let mut next = reload;
            if reload.timeout() <= cycle {
                if self.free_run() {
                    self.ifr |= T1;
                }
                next.from += ((cycle - reload.timeout()) / period + 1) * period;
            }
            self.t1 = Some(next);
        }
        if let Some(run) = self.t2
            && self.t2_armed
            && run.timeout() <= cycle
        {
            self.ifr |= T2;
            self.t2_armed = false;
        }
    }

    /// T1's latches, which a running T1 has both of.
    fn t1_latch(&self) -> u16 {
        let [Some(low), Some(high)] = self.t1_latch else {
            unreachable!("T1 is loaded only from defined latches")
        };
        u16::from_le_bytes([low, high])
    }

    /// The cycle at which an enabled timer next sets its flag.
    fn next_wake(&self) -> Option<u64> {
        let t1 = self.t1.filter(|_| self.ier & T1 != 0 && (self.t1_armed || self.free_run()));
        let t2 = self.t2.filter(|_| self.ier & T2 != 0 && self.t2_armed);
        [t1, t2].into_iter().flatten().map(Run::timeout).min()
    }

    /// Set the flags of the control lines that changed to their active
    /// level. A line at neither level is a finding where its interrupt is
    /// enabled, and is no edge.
    fn edges(&mut self, cx: &mut BusCx) {
        for (index, &(flag, by)) in CONTROL.iter().enumerate() {
            let input = match index {
                1 => self.mode2(false) < 4,
                3 => self.mode2(true) < 4,
                _ => true,
            };
            if !input {
                continue;
            }
            let net = self.pins.control[index];
            let level = cx.nets.level_at(net, cx.time());
            let high = match level {
                Level::High => true,
                Level::Low => false,
                _ => {
                    if self.ier & flag != 0
                        && let Some(finding) = Finding::unclear_input(level, net, cx.time(), by)
                    {
                        cx.report(finding);
                    }
                    continue;
                }
            };
            // CA1 and CB1 have their edge in PCR bits 0 and 4, CA2 and CB2
            // in bits 2 and 6. Table 2-5.
            let positive = self.pcr & [0x01, 0x04, 0x10, 0x40][index] != 0;
            if self.control[index] == Some(!high) && high == positive {
                self.ifr |= flag;
            }
            self.control[index] = Some(high);
        }
    }

    /// Drive IRQB low while an enabled flag is set, section 2.14, and
    /// high otherwise, which the diode keeps off the line.
    fn drive_irqb(&mut self, cx: &mut BusCx) {
        let low = self.ifr & self.ier & FLAGS != 0;
        if self.irqb != Some(low) {
            self.irqb = Some(low);
            cx.drive(self.drivers.irqb, if low { Drive::Low } else { Drive::HighZ });
        }
    }

    /// Drive the ports and the fixed outputs on CA2 and CB2. A pin is an
    /// output where its DDR bit is 1, at its OR bit. Table 2-4.
    fn drive_pins(&self, cx: &mut BusCx) {
        let level = |high: bool| if high { Drive::High } else { Drive::Low };
        for bit in 0..8 {
            let output = |ddr: u8, or: u8| {
                if ddr & 1 << bit != 0 { level(or & 1 << bit != 0) } else { Drive::HighZ }
            };
            cx.drive(self.drivers.pa[bit], output(self.ddra, self.ora));
            cx.drive(self.drivers.pb[bit], output(self.ddrb, self.orb));
        }
        for (b, driver) in [(false, self.drivers.ca2), (true, self.drivers.cb2)] {
            let drive = match self.mode2(b) {
                6 => Drive::Low,
                7 => Drive::High,
                _ => Drive::HighZ,
            };
            cx.drive(driver, drive);
        }
    }

    /// The levels of a port's pins, for a read in the cycle being
    /// processed. A pin at neither level is a finding, and reads as 0.
    fn port(&self, nets: [NetId; 8], mask: u8, by: &'static str, cx: &mut BusCx) -> u8 {
        let mut value = 0;
        for (bit, &net) in nets.iter().enumerate().filter(|&(bit, _)| mask & 1 << bit != 0) {
            let level = cx.nets.level_at(net, cx.time());
            if let Some(finding) = Finding::unclear_input(level, net, cx.time(), by) {
                cx.report(finding);
            }
            if level == Level::High {
                value |= 1 << bit;
            }
        }
        value
    }

    /// The register at `addr`, by its number. Table 2-1.
    fn register(&self, addr: u32) -> u32 {
        (addr - self.base) % self.repeat
    }

    /// An access to ORA, or with `b` ORB, clears the flags of the port's
    /// control lines, CA2's and CB2's unless they are independent
    /// inputs. Table 2-11.
    fn clear_port_flags(&mut self, b: bool) {
        let (one, two) = if b { (CB1, CB2) } else { (CA1, CA2) };
        self.ifr &= !one;
        if !self.independent(b) {
            self.ifr &= !two;
        }
    }

    /// Register 15 is ORA "except no Handshake", table 2-1. The datasheet
    /// does not say whether it clears the flags of CA1 and CA2, so an
    /// access while either is set faults.
    // TODO: settle on hardware whether an access to register 15 clears
    // IFR0 and IFR1.
    fn check_ora_nh(&self) -> Result<(), Fault> {
        if self.ifr & (CA1 | CA2) != 0 {
            return Err(self.unmodelled(
                "an access to ORA without handshake while CA1's or CA2's flag is set",
            ));
        }
        Ok(())
    }

    fn read_register(&mut self, register: u32, cx: &mut BusCx) -> Result<u8, Fault> {
        let undefined = |what| Fault::Undefined { what };
        Ok(match register {
            // IRB: the pins where an input, ORB where an output. Table 2-2.
            0x0 => {
                let pins = self.port(self.pins.pb, !self.ddrb, "the W65C22's IRB", cx);
                self.clear_port_flags(true);
                (self.orb & self.ddrb) | pins
            }
            // IRA: the pins, inputs and outputs alike. Table 2-3.
            0x1 | 0xF => {
                if register == 0xF {
                    self.check_ora_nh()?;
                } else {
                    self.clear_port_flags(false);
                }
                self.port(self.pins.pa, 0xFF, "the W65C22's IRA", cx)
            }
            0x2 => self.ddrb,
            0x3 => self.ddra,
            // Reading T1C-L clears T1's flag. Table 2-6.
            0x4 | 0x5 => {
                let run = self.t1.ok_or(undefined("T1's counter before T1C-H was written"))?;
                let value = if cx.cycle < run.from {
                    0xFFFF
                } else {
                    run.value - (cx.cycle - run.from) as u16
                };
                if register == 0x4 {
                    self.ifr &= !T1;
                }
                value.to_le_bytes()[register as usize - 0x4]
            }
            0x6 => self.t1_latch[0].ok_or(undefined("T1's low latch before it was written"))?,
            // TODO: table 2-7 has a read of T1L-H give T1's high counter
            // byte, as a read of T1C-H does. This needs a test on hardware.
            0x7 => return Err(self.unmodelled("a read of T1L-H")),
            // Reading T2C-L clears T2's flag. Table 2-9.
            0x8 | 0x9 => {
                let run = self.t2.ok_or(undefined("T2's counter before T2C-H was written"))?;
                let value = run.value.wrapping_sub((cx.cycle - run.from) as u16);
                if register == 0x8 {
                    self.ifr &= !T2;
                }
                value.to_le_bytes()[register as usize - 0x8]
            }
            0xA => return Err(self.unmodelled("the shift register")),
            0xB => self.acr,
            0xC => self.pcr,
            // Bit 7 is set while any enabled flag is. Section 2.14.
            0xD => {
                let irq = if self.ifr & self.ier & FLAGS != 0 { 0x80 } else { 0 };
                self.ifr | irq
            }
            // Bit 7 reads as 1. Table 2-12.
            0xE => self.ier | 0x80,
            _ => unreachable!("a W65C22 has 16 registers"),
        })
    }

    fn write_register(&mut self, register: u32, value: u8, cx: &mut BusCx) -> Result<(), Fault> {
        match register {
            0x0 => {
                self.orb = value;
                self.clear_port_flags(true);
            }
            0x1 | 0xF => {
                if register == 0xF {
                    self.check_ora_nh()?;
                } else {
                    self.clear_port_flags(false);
                }
                self.ora = value;
            }
            0x2 => self.ddrb = value,
            0x3 => self.ddra = value,
            // T1C-L and T1L-L both write the low latch. Tables 2-6 and 2-7.
            0x4 | 0x6 => self.t1_latch[0] = Some(value),
            // T1C-H loads the counter from the latches and starts it.
            // Table 2-6 and section 2.6.
            0x5 => {
                self.t1_latch[1] = Some(value);
                if self.t1_latch[0].is_none() {
                    return Err(Fault::Undefined {
                        what: "T1's low latch, loaded into its counter by a write to T1C-H",
                    });
                }
                self.t1 = Some(Run { from: cx.cycle + 1, value: self.t1_latch() });
                self.t1_armed = true;
                self.ifr &= !T1;
            }
            // T1L-H writes the high latch alone, and clears T1's flag.
            // Table 2-7.
            0x7 => {
                self.t1_latch[1] = Some(value);
                self.ifr &= !T1;
            }
            0x8 => self.t2_latch = Some(value),
            // T2C-H loads the counter and starts it. Table 2-9.
            0x9 => {
                let Some(low) = self.t2_latch else {
                    return Err(Fault::Undefined {
                        what: "T2's low latch, loaded into its counter by a write to T2C-H",
                    });
                };
                self.t2 = Some(Run { from: cx.cycle + 1, value: u16::from_le_bytes([low, value]) });
                self.t2_armed = true;
                self.ifr &= !T2;
            }
            0xA => return Err(self.unmodelled("the shift register")),
            // Table 2-8.
            0xB => {
                if value & 0x80 != 0 {
                    return Err(self.unmodelled("T1's output on PB7"));
                }
                if value & 0x20 != 0 {
                    return Err(self.unmodelled("T2's counting of pulses on PB6"));
                }
                if value & 0x1C != 0 {
                    return Err(self.unmodelled("the shift register"));
                }
                if value & 0x03 != 0 {
                    return Err(self.unmodelled("input latching"));
                }
                self.acr = value;
            }
            // Table 2-5.
            0xC => {
                if matches!((value >> 1) & 7, 4 | 5) {
                    return Err(self.unmodelled("CA2's handshake and pulse outputs"));
                }
                if matches!((value >> 5) & 7, 4 | 5) {
                    return Err(self.unmodelled("CB2's handshake and pulse outputs"));
                }
                self.pcr = value;
            }
            // A 1 clears a flag. Section 2.14.
            0xD => self.ifr &= !(value & FLAGS),
            // Bit 7 says whether the 1s set or clear enables. Table 2-12.
            0xE if value & 0x80 != 0 => self.ier |= value & FLAGS,
            0xE => self.ier &= !(value & FLAGS),
            _ => unreachable!("a W65C22 has 16 registers"),
        }
        self.drive_pins(cx);
        Ok(())
    }
}

impl Registers for Via {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        self.catch_up(cx.cycle);
        let value = self.read_register(self.register(addr), cx)?;
        self.drive_irqb(cx);
        Ok(value.into())
    }

    fn write(&mut self, addr: u32, _: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        self.catch_up(cx.cycle);
        self.write_register(self.register(addr), value as u8, cx)?;
        self.drive_irqb(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
