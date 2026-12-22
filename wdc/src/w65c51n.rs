//! The W65C51N Asynchronous Communications Interface Adapter, after the
//! W65C51N datasheet of 2024-03-18, cited below as "the datasheet".
//!
//! Modelled: sending and receiving at the baud rate generator's rates, with
//! 5 to 8 data bits and 1, 1½ or 2 stop bits, the receiver data register
//! with its full, overrun and framing error bits, the status register's
//! DSRB and DCDB bits with their interrupt, IRQB, DTRB and RTSB, a break on
//! TxD, and the programmed reset. Not modelled, and a fault when firmware
//! selects it: parity, the receiver echo mode, the transmitter control that
//! the datasheet says not to use, a receiver clocked from RxC, and changes
//! of the settings while a byte is being sent or received.
//!
//! The baud rate generator runs from the crystal between XTLI and XTLO, or from
//! a clock that the board drives into XTLI with XTLO left open (figure 4b), not
//! from PHI2. The board puts the model in an oscillator that finds either as
//! the simulation starts, with [`find_clock`], so that the model counts XTLI's
//! cycles, and TxD changes at its rising edges. The receiver samples RxD at
//! those edges, from the net's history, and sets its flags and IRQB there. A
//! register access comes at a PHI2 edge, which the model sees at XTLI's last
//! edge. A clock on XTLI that stops or becomes another is not modelled, and a
//! fault.
//!
//! The transmit data register empty bit always reads 1, as the datasheet
//! says: firmware has to wait out each byte. Writing the next byte before
//! the last has gone out is a finding.

use std::iter;
use std::ops::Bound;

use microsim_core::PeripheralFault;
use microsim_core::chip::oscillator::{self, crystal_circuit, external_clock};
use microsim_core::chip::{BoardClock, StartCx};
use microsim_core::finding::{ComponentId, Finding};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, PeripheralId, Size};
use microsim_core::sim::net::{
    Cursor, Drive, DriverId, Electrical, InputId, Level, NetId, Nets, Square,
};
use microsim_core::sim::{Time, first};
use microsim_desc::Peripheral as Description;

/// What the outputs drive through, "DC Characteristics": a VOL of at most 0.4 V
/// at 1.6 mA, and at least 200 µA at a VOH of 2.4 V, with a VCC of 4.75 V. The
/// 100 µA that the datasheet also gives for that VOH ask for less. It gives no
/// most that a pin may carry.
const OUTPUT: Electrical = Electrical { low: 250.0, high: 11_750.0, ..Electrical::PLACEHOLDER };

/// The registers at RS1 and RS0. Table 1.
const REGISTERS: [&str; 4] = ["DATA", "STATUS", "COMMAND", "CONTROL"];

/// The bits of the status register. "Status Register".
const IRQ: u8 = 1 << 7;
const DSRB: u8 = 1 << 6;
const DCDB: u8 = 1 << 5;
const TDRE: u8 = 1 << 4;
const RDRF: u8 = 1 << 3;
const OVRN: u8 = 1 << 2;
const FE: u8 = 1 << 1;

/// For each value of control register bits 0 to 3, what the baud rate
/// generator divides XTLI/16 by. The datasheet lists the rates: each is
/// 115,200, which is 1.8432 MHz/16, divided by this, such as 109.92 by
/// 1,048.
const DIVISORS: [u64; 16] =
    [1, 2304, 1536, 1048, 856, 768, 384, 192, 96, 64, 48, 32, 24, 16, 12, 6];

/// The crystal's frequency. "Test and Crystal Specifications".
const XTLI_HZ: u64 = 1_843_200;

/// The highest frequency of a clock driven into XTLI: table 3 has tCCY of at
/// least 400 ns, and tCH and tCL of 175 ns, which half of that is above.
const MAX_CLOCK_HZ: u64 = 2_500_000;

/// What noticed a finding.
const TRANSMITTER: &str = "the W65C51N's transmitter";
const RECEIVER: &str = "the W65C51N's receiver";

/// The pins of a W65C51N, on the board's nets.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub txd: NetId,
    pub rxd: NetId,
    /// The receive clock, which only a receiver clocked from RxC uses.
    pub rxc: NetId,
    pub rtsb: NetId,
    pub ctsb: NetId,
    pub dtrb: NetId,
    pub dsrb: NetId,
    pub dcdb: NetId,
    /// IRQB is an open drain output, "Interrupt Request (IRQB)": it pulls
    /// the net low, or leaves it alone.
    pub irqb: NetId,
}

/// The drivers of the outputs.
#[derive(Clone, Copy, Debug)]
struct Drivers {
    txd: DriverId,
    rtsb: DriverId,
    dtrb: DriverId,
    irqb: DriverId,
}

/// A byte going out: TxD's level from each of these cycles of the crystal
/// on, and the cycle at which its stop bits end.
#[derive(Clone, Debug)]
struct Sending {
    levels: Vec<(u64, bool)>,
    end: u64,
}

/// What the receiver is doing.
#[derive(Clone, Copy, Debug)]
enum Receiving {
    /// Waiting for RxD to fall after this time, for a start bit.
    Idle { after: Time },
    /// A frame whose start bit the receiver saw at the crystal's cycle
    /// `start`, with bit `next` the next to sample, counting the start bit
    /// as 0, and the data bits so far.
    Frame { start: u64, next: u32, data: u8 },
}

/// The registers and the state of a W65C51N.
#[derive(Clone, Debug)]
pub struct Acia {
    base: u32,
    /// The bytes from one copy of the registers to the next.
    repeat: u32,
    pins: Pins,
    drivers: Drivers,
    /// The clock that the board drives into XTLI, which the input reads, if the
    /// W65C51N runs from one.
    clock: Option<(InputId, Square)>,
    command: u8,
    control: u8,
    /// The status register's IRQ, RDRF, OVRN and FE bits.
    status: u8,
    /// The receiver data register, undefined until a byte is received and
    /// after an overrun.
    rdr: Option<u8>,
    sending: Option<Sending>,
    /// `None` until the function first runs.
    receiving: Option<Receiving>,
    /// The status register's DSRB and DCDB bits, once the pins are seen.
    modem: Option<u8>,
    /// An interrupt for a change of DSRB or DCDB holds the bits until the
    /// status register is read. "Data Carrier Detect (Bit 5) and Data Set
    /// Ready (Bit 6)".
    modem_held: bool,
    /// How far the changes of DSRB and DCDB are seen.
    modem_seen: [Cursor; 2],
    /// What happened between accesses that the model does not follow. The
    /// next access faults with it.
    unmodelled: Option<&'static str>,
    /// TxD and IRQB as last driven: high, and low, while true.
    txd: Option<bool>,
    irqb: Option<bool>,
}

/// A W65C51N as `description` places it, on `pins`, with its drivers in
/// `component`.
///
/// Its registers must be where table 1 puts them. The board puts it in an
/// oscillator of the clock that [`find_clock`] finds.
pub fn new(
    description: &Description,
    pins: Pins,
    nets: &mut Nets,
    component: ComponentId,
) -> Result<Async<Acia>, String> {
    let name = &description.name;
    let (Some(base), Some(size)) = (description.base, description.size) else {
        return Err(format!("{name} has no block"));
    };
    let repeat = description.repeat.unwrap_or(size);
    if repeat != 4 {
        return Err(format!("{name}'s registers take {repeat} bytes, not 4"));
    }
    for (offset, register) in REGISTERS.iter().enumerate() {
        let address = base + offset as u32;
        if !description.registers.iter().any(|r| r.name == *register && r.address == address) {
            return Err(format!("{name} has no {register} at {address:#06x}"));
        }
    }
    let drivers = Drivers {
        txd: nets.add_driver(pins.txd, component, OUTPUT),
        rtsb: nets.add_driver(pins.rtsb, component, OUTPUT),
        dtrb: nets.add_driver(pins.dtrb, component, OUTPUT),
        irqb: nets.add_driver(pins.irqb, component, OUTPUT),
    };
    let acia = Acia {
        base,
        repeat,
        pins,
        drivers,
        clock: None,
        command: 0,
        control: 0,
        status: 0,
        rdr: None,
        sending: None,
        receiving: None,
        modem: None,
        modem_held: false,
        modem_seen: [Cursor::START; 2],
        unmodelled: None,
        txd: None,
        irqb: None,
    };
    Ok(Async::new(acia, behaviour))
}

/// What the W65C51N `acia` runs its baud rate generator from on its board.
///
/// That is the crystal between XTLI and XTLO, the input and output of `pins`,
/// or the clock that `xtli`, an input on XTLI, reads. A fault says why it does
/// not run from what is there.
///
/// Figure 4a has a capacitor from the crystal to ground at XTLI, and none at
/// XTLO. One that is not there is a finding. The resistor across the crystal is
/// not asked for.
pub fn find_clock(
    cx: &mut StartCx,
    acia: PeripheralId,
    pins: oscillator::Pins,
    xtli: InputId,
) -> Result<BoardClock, PeripheralFault> {
    let Some(circuit) = crystal_circuit(cx.nets, pins)? else {
        return find_external(cx, acia, pins, xtli);
    };
    if circuit.crystal.frequency.as_hz() != XTLI_HZ {
        let what = "a crystal other than one of 1.8432 MHz on XTLI and XTLO";
        return Err(PeripheralFault::Circuit { part: circuit.component, what });
    }
    if circuit.input_capacitance.is_none() {
        cx.report(Finding::load_capacitor(pins.input, cx.time, "the crystal oscillator"));
    }
    Ok(BoardClock { hz: XTLI_HZ, phase: None })
}

/// The clock on XTLI, on a board without a crystal there.
///
/// "Crystal Pins (XTLI, XTLO)": "an externally generated clock can drive the
/// XTLI pin, in which case the XTLO pin must float."
fn find_external(
    cx: &mut StartCx,
    acia: PeripheralId,
    pins: oscillator::Pins,
    xtli: InputId,
) -> Result<BoardClock, PeripheralFault> {
    let Some(external) = external_clock(cx.nets, xtli) else {
        if cx.nets.driver_count(pins.input) > 0 {
            cx.wait_an_instant_for_clock(pins.input);
        }
        return Err(PeripheralFault::Undefined {
            what: "running without a crystal on XTLI and XTLO or a clock on XTLI",
        });
    };
    if cx.nets.driver_count(pins.output) > 0 || cx.nets.elements_on(pins.output).next().is_some() {
        return Err(PeripheralFault::Undefined { what: "a clock on XTLI with XTLO connected" });
    }
    let Some(hz) = external.clock.hz() else {
        return Err(PeripheralFault::Unmodelled {
            what: "a clock on XTLI that is not a whole number of hertz",
        });
    };
    if hz > MAX_CLOCK_HZ {
        return Err(PeripheralFault::Undefined {
            what: "a clock on XTLI above 2.5 MHz, whose period is below tCCY",
        });
    }
    if let Some(finding) = external.check_levels(pins.input, cx.time, "XTLI") {
        cx.report(finding);
    }
    let clock = Some((xtli, external.clock));
    cx.io.peripherals.typed_mut::<Async<Acia>>(acia).rebuild(|acia| acia.clock = clock);
    Ok(BoardClock { hz, phase: Some(external.clock.from()) })
}

/// Catch up whenever a register is written, an input changes, or a bit is
/// due to go out or be sampled.
async fn behaviour(cx: Cx<Acia>) {
    let clock = cx.regs(|acia| acia.clock);
    loop {
        if let Some((xtli, clock)) = clock
            && cx.nets(|nets, _| external_clock(nets, xtli)).map(|now| now.clock) != Some(clock)
        {
            cx.fault(PeripheralFault::Unmodelled { what: "a change of the clock on XTLI" });
            return;
        }
        let (wake, pins) = cx.access(|acia, bus| {
            acia.catch_up(bus);
            acia.drive_outputs(bus);
            (acia.next_wake(bus), acia.pins)
        });
        let inputs = [pins.rxd, pins.ctsb, pins.dsrb, pins.dcdb].map(|net| cx.changed(net));
        let clock = clock.map(|(xtli, _)| cx.nets(|nets, _| nets.input_net(xtli)));
        let clock = clock.map(|net| cx.wave_changed(net));
        let wake = wake.map(|cycle| cx.until(cycle));
        first(iter::once(cx.written()).chain(inputs).chain(clock).chain(wake)).await;
    }
}

impl Acia {
    /// The data bits of a frame, from control register bits 5 and 6.
    fn word_length(&self) -> u32 {
        8 - u32::from((self.control >> 5) & 3)
    }

    /// The stop bits, in half bits, from control register bit 7: 1½ for a
    /// word of 5 bits, and 2 for the others.
    fn stop_halves(&self) -> u64 {
        match (self.control & 0x80 != 0, self.word_length()) {
            (false, _) => 2,
            (true, 5) => 3,
            (true, _) => 4,
        }
    }

    /// A bit's length in cycles of the crystal: 16 of the baud rate
    /// generator's.
    fn bit_length(&self) -> u64 {
        16 * DIVISORS[usize::from(self.control & 0x0F)]
    }

    /// Whether the receiver runs at the baud rate generator's rate, from
    /// control register bit 4.
    fn receiver_at_baud_rate(&self) -> bool {
        self.control & 0x10 != 0
    }

    /// Whether interrupts are enabled: by DTR, command register bit 0,
    /// unless IRD, bit 1, disables them.
    fn interrupts_enabled(&self) -> bool {
        self.command & 0x03 == 0x01
    }

    /// Whether TxD carries a break: command register bits 2 and 3 both set.
    fn breaking(&self) -> bool {
        self.command & 0x0C == 0x0C
    }

    /// Whether a byte is going out in `cycle`.
    fn sending_in(&self, cycle: u64) -> bool {
        self.sending.as_ref().is_some_and(|sending| cycle < sending.end)
    }

    /// Whether a byte is going out or coming in, in `cycle`.
    fn busy(&self, cycle: u64) -> bool {
        self.sending_in(cycle) || matches!(self.receiving, Some(Receiving::Frame { .. }))
    }

    /// Bring everything up to the cycle being processed.
    fn catch_up(&mut self, cx: &mut BusCx) {
        if self.receiving.is_none() {
            self.receiving = Some(Receiving::Idle { after: cx.time() });
        }
        self.send(cx);
        self.receive(cx);
        self.watch_modem(cx);
        self.drive_irqb(cx);
    }

    /// The cycle of the next bit to go out or be sampled.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let send = self.sending.as_ref().and_then(|sending| {
            let next = sending.levels.iter().map(|&(cycle, _)| cycle).find(|&c| c > cx.cycle);
            next.or(Some(sending.end).filter(|&end| end > cx.cycle))
        });
        let receive = match self.receiving {
            Some(Receiving::Frame { start, next, .. }) => Some(self.sample_cycle(start, next)),
            _ => None,
        };
        [send, receive].into_iter().flatten().min()
    }

    /// Drive TxD for the cycle being processed: the bit going out, high
    /// between bytes, or low for a break. The transmitter stops while CTSB
    /// is high, "Clear to Send (CTSB)", which the model does not follow in
    /// the middle of a byte.
    fn send(&mut self, cx: &mut BusCx) {
        let high = match &self.sending {
            Some(sending) if cx.cycle < sending.end => {
                let level = cx.nets.level_at(self.pins.ctsb, cx.time());
                if let Some(finding) =
                    Finding::unclear_input(level, self.pins.ctsb, cx.time(), TRANSMITTER)
                {
                    cx.report(finding);
                } else if level == Level::High {
                    self.unmodelled.get_or_insert("CTSB going high while a byte is being sent");
                }
                let current = sending.levels.iter().rev().find(|&&(cycle, _)| cycle <= cx.cycle);
                current.is_none_or(|&(_, high)| high)
            }
            _ => {
                self.sending = None;
                !self.breaking()
            }
        };
        if self.txd != Some(high) {
            self.txd = Some(high);
            cx.drive(self.drivers.txd, if high { Drive::High } else { Drive::Low });
        }
    }

    /// The crystal's cycle in the middle of bit `bit` of a frame whose
    /// start bit the receiver saw at its cycle `start`: where the receiver
    /// samples it.
    // TODO: the datasheet does not say where in a bit the receiver samples
    // RxD, nor how soon after RxD falls it takes it for a start bit. This
    // sees the fall at the crystal's first edge at or after it, and samples
    // each bit in its middle, counting from there. It needs a test on
    // hardware.
    fn sample_cycle(&self, start: u64, bit: u32) -> u64 {
        start + u64::from(bit) * self.bit_length() + self.bit_length() / 2
    }

    /// Receive what RxD carried up to the cycle being processed.
    fn receive(&mut self, cx: &mut BusCx) {
        let now = cx.time();
        loop {
            match self.receiving.expect("the receiver starts before it receives") {
                Receiving::Idle { after } => {
                    let Some(fell) = fall(cx.nets, self.pins.rxd, after, now) else {
                        return;
                    };
                    let start = cx.clock.edge_at_or_after(fell);
                    self.receiving = Some(Receiving::Frame { start, next: 0, data: 0 });
                    if !self.receiver_at_baud_rate() {
                        // The datasheet's table has control register bit 4
                        // at 0 select an "External receiver clock", on RxC,
                        // and its text "1/16 an XTLI external clock". The
                        // board leaves RxC unconnected.
                        // TODO: settle on hardware which clock it is.
                        let level = cx.nets.level_at(self.pins.rxc, fell);
                        let by = "the W65C51N's receive clock, on RxC";
                        match Finding::unclear_input(level, self.pins.rxc, fell, by) {
                            Some(finding) => cx.report(finding),
                            None => {
                                self.unmodelled.get_or_insert("a receiver clocked from RxC");
                            }
                        }
                        self.receiving = Some(Receiving::Idle { after: fell });
                    }
                }
                Receiving::Frame { start, next, data } => {
                    let cycle = self.sample_cycle(start, next);
                    if cycle > cx.cycle {
                        return;
                    }
                    let time = cx.clock.time_of_edge(cycle);
                    let level = cx.nets.level_at(self.pins.rxd, time);
                    if let Some(finding) =
                        Finding::unclear_input(level, self.pins.rxd, time, RECEIVER)
                    {
                        cx.report(finding);
                    }
                    let high = level == Level::High;
                    let bits = self.word_length();
                    self.receiving = Some(if next == 0 && high {
                        // RxD rose again: no start bit after all.
                        Receiving::Idle { after: time }
                    } else if next == 0 {
                        Receiving::Frame { start, next: 1, data }
                    } else if next <= bits {
                        let data = data | u8::from(high) << (next - 1);
                        Receiving::Frame { start, next: next + 1, data }
                    } else {
                        self.transfer(data, !high);
                        Receiving::Idle { after: time }
                    });
                }
            }
        }
    }

    /// Move a received byte into the receiver data register, in the middle
    /// of its first stop bit, with a framing error if that was low.
    ///
    /// "Receiver Data Register Full (Bit 3)", "Overrun". The datasheet does
    /// not say when in the stop bit the byte moves. The middle is where the
    /// stop bit is sampled, and is unconfirmed on hardware.
    // TODO: the datasheet does not say whether an overrun keeps the byte
    // that was not read or takes the new one. This leaves the register
    // undefined until it is read.
    fn transfer(&mut self, data: u8, framing_error: bool) {
        if self.status & RDRF != 0 {
            self.status |= OVRN;
            self.rdr = None;
        } else {
            self.rdr = Some(data);
        }
        if framing_error {
            self.status |= FE;
        }
        self.status |= RDRF;
        if self.interrupts_enabled() {
            self.status |= IRQ;
        }
    }

    /// DSRB and DCDB as status bits 6 and 5, if both are at a level.
    fn modem_pins(&self, time: Time, cx: &BusCx) -> Option<u8> {
        let bit = |net, mask| match cx.nets.level_at(net, time) {
            Level::High => Some(mask),
            Level::Low => Some(0),
            _ => None,
        };
        Some(bit(self.pins.dsrb, DSRB)? | bit(self.pins.dcdb, DCDB)?)
    }

    /// Follow DSRB and DCDB into the status register: a change interrupts,
    /// if interrupts are enabled, and holds the bits until the status
    /// register is read. "Data Carrier Detect (Bit 5) and Data Set Ready
    /// (Bit 6)".
    ///
    /// A change for less than a cycle counts too.
    fn watch_modem(&mut self, cx: &BusCx) {
        let pins = [self.pins.dsrb, self.pins.dcdb];
        let mut times = Vec::new();
        for (net, seen) in iter::zip(pins, &mut self.modem_seen) {
            let changes = cx.nets.changes_since(net, seen, cx.time());
            times.extend(changes.map(|change| change.time));
        }
        times.sort();
        for time in times {
            self.modem_at(time, cx);
        }
        self.modem_at(cx.time(), cx);
    }

    /// Take in DSRB and DCDB as they are at `time`.
    fn modem_at(&mut self, time: Time, cx: &BusCx) {
        let Some(pins) = self.modem_pins(time, cx) else { return };
        match self.modem {
            None => self.modem = Some(pins),
            Some(bits) if self.modem_held || bits == pins => {}
            Some(_) => {
                self.modem = Some(pins);
                if self.interrupts_enabled() {
                    self.status |= IRQ;
                    self.modem_held = true;
                }
            }
        }
    }

    /// Pull IRQB low while the status register's IRQ bit is set.
    /// "Interrupt Request (IRQB)".
    fn drive_irqb(&mut self, cx: &mut BusCx) {
        let low = self.status & IRQ != 0;
        if self.irqb != Some(low) {
            self.irqb = Some(low);
            cx.drive(self.drivers.irqb, if low { Drive::Low } else { Drive::HighZ });
        }
    }

    /// Drive DTRB low while DTR, command register bit 0, is set, and RTSB
    /// low while bits 2 and 3 are not both clear. "Command Register".
    fn drive_outputs(&self, cx: &mut BusCx) {
        let level = |low: bool| if low { Drive::Low } else { Drive::High };
        cx.drive(self.drivers.dtrb, level(self.command & 0x01 != 0));
        cx.drive(self.drivers.rtsb, level(self.command & 0x0C != 0));
    }

    /// The register at `addr`, by its number. Table 1.
    fn register(&self, addr: u32) -> u32 {
        (addr - self.base) % self.repeat
    }

    /// Start sending `value` from the crystal's next edge, the first at
    /// which the transmitter sees the write.
    // TODO: the datasheet does not say how soon after the write the start
    // bit begins. This begins it at the crystal's next edge. It needs a
    // test on hardware.
    fn start_sending(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.breaking() {
            return Err(PeripheralFault::Unmodelled { what: "a byte to send during a break" });
        }
        let level = cx.nets.level_at(self.pins.ctsb, cx.time());
        if let Some(finding) = Finding::unclear_input(level, self.pins.ctsb, cx.time(), TRANSMITTER)
        {
            cx.report(finding);
        } else if level == Level::High {
            return Err(PeripheralFault::Unmodelled { what: "a byte to send while CTSB is high" });
        }
        // "Transmitter Data Register Empty (Bit 4)": the shift register is
        // loaded at once, so a byte that has not gone out yet is lost, at
        // best.
        if self.sending_in(cx.cycle) {
            cx.report(Finding::busy(cx.time(), TRANSMITTER));
        }
        let start = cx.cycle + 1;
        let bits = self.word_length();
        let length = self.bit_length();
        let mut levels = vec![(start, false)];
        for bit in 0..bits {
            levels.push((start + u64::from(bit + 1) * length, value & 1 << bit != 0));
        }
        let stop = start + u64::from(bits + 1) * length;
        levels.push((stop, true));
        let end = stop + self.stop_halves() * length / 2;
        self.sending = Some(Sending { levels, end });
        Ok(())
    }

    fn read_register(&mut self, register: u32, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        Ok(match register {
            // Reading the receiver data register clears RDRF, "Receiver
            // Data Register Full (Bit 3)", and the error bits, "Status
            // Register Bit Description".
            0 => {
                let Some(data) = self.rdr else {
                    return Err(PeripheralFault::Undefined {
                        what: if self.status & OVRN != 0 {
                            "the W65C51N's receiver data register after an overrun"
                        } else {
                            "the W65C51N's receiver data register before it received a byte"
                        },
                    });
                };
                self.status &= !(RDRF | OVRN | FE);
                data
            }
            // Reading the status register clears its IRQ bit, "Interrupt
            // (Bit 7)", and lets DSRB and DCDB in again.
            1 => {
                for net in [self.pins.dsrb, self.pins.dcdb] {
                    let level = cx.nets.level_at(net, cx.time());
                    let by = "the W65C51N's status register";
                    if let Some(finding) = Finding::unclear_input(level, net, cx.time(), by) {
                        cx.report(finding);
                    }
                }
                let value = self.status | self.modem.unwrap_or(0) | TDRE;
                self.status &= !IRQ;
                self.modem_held = false;
                self.watch_modem(cx);
                value
            }
            2 => self.command,
            3 => self.control,
            _ => unreachable!("a W65C51N has 4 registers"),
        })
    }

    fn write_register(
        &mut self,
        register: u32,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match register {
            0 => self.start_sending(value, cx)?,
            // A programmed reset clears command register bits 0 to 4 and
            // the overrun bit. Table 1.
            1 => {
                if self.busy(cx.cycle) {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a programmed reset while a byte is being sent or received",
                    });
                }
                self.command &= 0xE0;
                self.status &= !OVRN;
            }
            // "Command Register".
            2 => {
                if value & 0x20 != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "parity, which the datasheet says not to enable",
                    });
                }
                if value & 0x10 != 0 {
                    return Err(PeripheralFault::Unmodelled { what: "the receiver echo mode" });
                }
                if value & 0x0C == 0x04 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "transmitter interrupt control 01, which the datasheet says not to use",
                    });
                }
                if value & 0x0C == 0x0C && self.sending_in(cx.cycle) {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a break while a byte is being sent",
                    });
                }
                self.command = value;
            }
            // "Control Register".
            3 => {
                if value != self.control && self.busy(cx.cycle) {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a change of the control register while a byte is being sent or received",
                    });
                }
                self.control = value;
            }
            _ => unreachable!("a W65C51N has 4 registers"),
        }
        Ok(())
    }

    /// Fault with what happened since the last access that the model
    /// does not follow, if anything did.
    fn check(&mut self) -> Result<(), PeripheralFault> {
        match self.unmodelled.take() {
            Some(what) => Err(PeripheralFault::Unmodelled { what }),
            None => Ok(()),
        }
    }
}

/// When `net` first fell to low after `after`, up to `now`.
fn fall(nets: &Nets, net: NetId, after: Time, now: Time) -> Option<Time> {
    let window = (Bound::Excluded(after), Bound::Included(now));
    let mut changes = nets.changes_in(net, window);
    changes.find(|change| change.to == Level::Low && change.from != Level::Low).map(|c| c.time)
}

impl MemoryMapped for Acia {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.catch_up(cx);
        self.check()?;
        let value = self.read_register(self.register(addr), cx)?;
        self.drive_irqb(cx);
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx);
        self.check()?;
        self.write_register(self.register(addr), value as u8, cx)?;
        self.catch_up(cx);
        self.drive_outputs(cx);
        Ok(())
    }
}

impl Registers for Acia {}

#[cfg(test)]
mod tests;
