//! The registers of the GPIO and the GPIO matrix, and the interrupts of the
//! pins. TRM 1.4 sections 5.14.1 and 5.15.1.
//!
//! The pins are in [`crate::pads`]. A write reaches them at the edge that ends
//! it, and IN reads their level at the start of the cycle of the read. It reads
//! 0 for a pin whose input is not enabled. Reading a pin that floats, or whose
//! level lies between the thresholds, is a finding, if something is connected
//! to it.
//!
//! # Interrupts
//!
//! A pin sets its bit in STATUS by INT_TYPE of its PINn register, whether or
//! not INT_ENA enables the interrupt. The pins are looked at on each edge of
//! the clock, and a level is pending for as long as it lasts: clearing its bit
//! has no effect before. An ESP32-C3 of revision 0.4 did the same.
//!
//! On that chip a load right behind the store that changes a pin had the level
//! in IN, and not yet in STATUS. The next one, 12 cycles of a CPU at 160 MHz
//! later, had it in STATUS too. Here that takes [`SYNC`] cycles of APB_CLK.
//!
//! # Strapping pins
//!
//! STRAP has the levels of GPIO2, GPIO8 and GPIO9 as the chip came out of its
//! reset (section 7.1). Only documented patterns should be used (section 7.1),
//! so reading it is a finding if a pin floated that decides the boot mode then.
//! Of GPIO9 and GPIO8 and GPIO2 the next one only matters if the one before is
//! low (table 7.2-1). One that does not matter reads as 0 if it floated.
//!
//! # Not modelled
//!
//! A fault, besides what [`crate::pads`] lists:
//!
//! - the synchronisation of an input to an edge of the clock, SYNC1_BYPASS and
//!   SYNC2_BYPASS
//! - a pin's non-maskable interrupt
//! - BT_SELECT and STATUS_NEXT, and a stopped clock
//!
//! FUNCn_IN_SEL_CFG, which selects the pin of a peripheral's input signal,
//! keeps what is written, for the peripherals that have a model.

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Time, first};

use crate::Shared;
use crate::block::{Block, Model, READ_ONLY, Refused, cycle_of, is_chip_reset};
use crate::pads::{INPUTS, PINS, Pin, input_select_set, pin_change, select_set};

const OUT: u32 = 0x004;
const OUT_W1TS: u32 = 0x008;
const OUT_W1TC: u32 = 0x00C;
const ENABLE: u32 = 0x020;
const ENABLE_W1TS: u32 = 0x024;
const ENABLE_W1TC: u32 = 0x028;
const STRAP: u32 = 0x038;
const IN: u32 = 0x03C;
const STATUS: u32 = 0x044;
const STATUS_W1TS: u32 = 0x048;
const STATUS_W1TC: u32 = 0x04C;
const PCPU_INT: u32 = 0x05C;
const PIN0: u32 = 0x074;
const PIN_LAST: u32 = PIN0 + 4 * (PINS as u32 - 1);
const FUNC0_IN_SEL_CFG: u32 = 0x154;
const FUNC_IN_LAST: u32 = FUNC0_IN_SEL_CFG + 4 * (INPUTS as u32 - 1);
const FUNC0_OUT_SEL_CFG: u32 = 0x554;
const FUNC_OUT_LAST: u32 = FUNC0_OUT_SEL_CFG + 4 * (PINS as u32 - 1);
const CLOCK_GATE: u32 = 0x62C;
const DATE: u32 = 0x6FC;

/// A bit for each pin. Bits 25 to 22 "are invalid" (register 5.2).
const ALL: u32 = (1 << PINS) - 1;

/// The cycles of APB_CLK from a change of a pin to STATUS.
const SYNC: u64 = 3;

/// The fields of GPIO_PINn_REG (register 5.14).
const SYNC2_BYPASS: u32 = 3;
const PAD_DRIVER: u32 = 1 << 2;
const SYNC1_BYPASS: u32 = 3 << 3;
const INT_TYPE: u32 = 7;
const INT_ENA_CPU: u32 = 1 << 13;
const INT_ENA_NMI: u32 = 1 << 14;
/// The bits that the register has.
const PIN_BITS: u32 = 0x3_FF9F;

/// The strapping pins (section 7.1).
const GPIO2: usize = 2;
const GPIO8: usize = 8;
const GPIO9: usize = 9;

#[derive(Clone)]
pub(crate) struct Gpio {
    /// The bit of its interrupt among the sources of the interrupt matrix.
    source: u32,
    /// GPIO_PINn_REG.
    pins: [u32; PINS],
    status: u32,
    /// What is on its way to STATUS, and when it gets there.
    coming: Vec<(Time, u32)>,
    /// The levels of the pins when they were last looked at.
    seen: u32,
    clock_gate: u32,
    date: u32,
    /// The levels of the strapping pins as the chip came out of its reset, in
    /// the order of their bits in STRAP.
    straps: Option<[Level; 4]>,
}

impl Gpio {
    pub fn new(source: u32) -> Gpio {
        Gpio {
            source,
            pins: [0; PINS],
            status: 0,
            coming: Vec::new(),
            seen: 0,
            clock_gate: 1,
            date: 0x0200_6130,
            straps: None,
        }
    }

    /// The pins for which `is` holds, by bit.
    fn bits(bus: &BusCx, is: impl Fn(&Pin) -> bool) -> u32 {
        let pins = bus.shared::<Shared>().pads.pins().iter().enumerate();
        pins.fold(0, |bits, (n, pin)| bits | u32::from(is(pin)) << n)
    }

    /// Give the pins whose bits differ between `from` and `to` their bit of
    /// `to`.
    fn bits_set(
        bus: &mut BusCx,
        [from, to]: [u32; 2],
        set: impl Fn(&mut Pin, bool),
    ) -> Result<(), Refused> {
        for n in (0..PINS).filter(|n| (from ^ to) & ALL & 1 << n != 0) {
            pin_change(bus, n, |pin| set(pin, to >> n & 1 != 0))?;
        }
        Ok(())
    }

    fn out_set(bus: &mut BusCx, change: impl Fn(u32) -> u32) -> Result<(), Refused> {
        let out = Gpio::bits(bus, |pin| pin.out);
        Gpio::bits_set(bus, [out, change(out)], |pin, bit| pin.out = bit)
    }

    fn enable_set(bus: &mut BusCx, change: impl Fn(u32) -> u32) -> Result<(), Refused> {
        let enable = Gpio::bits(bus, |pin| pin.enable);
        Gpio::bits_set(bus, [enable, change(enable)], |pin, bit| pin.enable = bit)
    }

    /// The levels of those of the pins `which` whose inputs are enabled, as
    /// `by` reads them.
    fn levels(bus: &mut BusCx, which: u32, by: &'static str) -> u32 {
        let time = bus.time();
        let mut levels = 0;
        let mut findings = Vec::new();
        for (n, pin) in bus.shared::<Shared>().pads.pins().iter().enumerate() {
            let Some((net, input)) = pin.input().filter(|_| which >> n & 1 != 0) else { continue };
            match bus.nets.reading_at(input, time) {
                Level::High => levels |= 1 << n,
                Level::Floating if bus.nets.component_count(net) > 1 => {
                    findings.push(Finding::floating_input(net, time, by));
                }
                Level::Unknown | Level::Conflict => {
                    findings.push(Finding::unknown_input(net, time, by));
                }
                Level::Floating | Level::Low => {}
            }
        }
        findings.into_iter().for_each(|finding| bus.report(finding));
        levels
    }

    /// INT_TYPE of the pin with the number `n`.
    fn int_type(&self, n: usize) -> u32 {
        self.pins[n] >> 7 & INT_TYPE
    }

    /// The pins that have an interrupt, by bit.
    fn watched(&self) -> u32 {
        (0..PINS).filter(|&n| self.int_type(n) != 0).fold(0, |bits, n| bits | 1 << n)
    }

    /// Set the bits of STATUS that are due at `now`.
    fn status_advance(&mut self, now: Time) {
        let status = &mut self.status;
        self.coming.retain(|&(due, bits)| {
            *status |= if due <= now { bits } else { 0 };
            due > now
        });
    }

    /// Look at the pins that have an interrupt, and note which are pending.
    fn sense(&mut self, bus: &mut BusCx) {
        let now = bus.time();
        self.status_advance(now);
        let watched = self.watched();
        if watched == 0 {
            return;
        }
        let levels = Gpio::levels(bus, watched, "a GPIO's interrupt");
        let (rise, fall) = (levels & !self.seen, self.seen & !levels);
        let mut changed = 0;
        for n in 0..PINS {
            // What is pending by a change, and by a level that was there
            // before.
            let (change, level) = match self.int_type(n) {
                1 => (rise, 0),
                2 => (fall, 0),
                3 => (rise | fall, 0),
                4 => (fall, !levels & !self.seen),
                5 => (rise, levels & self.seen),
                _ => (0, 0),
            };
            changed |= change & 1 << n;
            self.status |= level & 1 << n;
        }
        self.seen = levels;
        if changed != 0 {
            let apb = bus.shared::<Shared>().clocks.apb.beat().hz();
            self.coming.push((now + Time::from_ps(SYNC * 1_000_000_000_000 / apb), changed));
        }
    }

    fn pin_write(&mut self, n: usize, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        if value & (SYNC1_BYPASS | SYNC2_BYPASS) != 0 {
            return Err(Refused::Unmodelled("the synchronisation of a pin's input"));
        }
        if value & INT_ENA_NMI != 0 {
            return Err(Refused::Unmodelled("a pin's non-maskable interrupt"));
        }
        if value >> 7 & INT_TYPE > 5 {
            return Err(Refused::Undefined("a reserved INT_TYPE of a pin"));
        }
        pin_change(bus, n, |pin| pin.is_open_drain = value & PAD_DRIVER != 0)?;
        // What came before the pin is watched is no edge.
        if self.int_type(n) == 0 && value >> 7 & INT_TYPE != 0 {
            let level = Gpio::levels(bus, 1 << n, "a GPIO's interrupt");
            self.seen = self.seen & !(1 << n) | level;
        }
        self.pins[n] = value & PIN_BITS;
        Ok(())
    }

    /// The pins whose interrupt is pending and enabled.
    fn requests(&self) -> u32 {
        let enabled = (0..PINS).filter(|&n| self.pins[n] & INT_ENA_CPU != 0);
        self.status & enabled.fold(0, |bits, n| bits | 1 << n)
    }

    /// Note the levels of the strapping pins, if the chip has just come out of
    /// the reset that does so.
    fn straps_sample(&mut self, bus: &mut BusCx) {
        if self.straps.is_some() {
            return;
        }
        let pins = bus.shared::<Shared>().pads.pins();
        let level = |pin: usize| {
            let input = pins[pin].input();
            input.map_or(Level::Floating, |(_, input)| bus.nets.reading_at(input, bus.time()))
        };
        let boot = level(GPIO9);
        self.straps = Some([level(GPIO2), Level::Low, level(GPIO8), boot]);
        // "SPI Boot mode" (table 7.1-2).
        bus.shared_mut::<Shared>().boots_from_flash = boot == Level::High;
    }

    fn strap(&mut self, bus: &mut BusCx) -> u32 {
        self.straps_sample(bus);
        let straps = self.straps.expect("the pins were sampled");
        for (bit, pin) in [(3, GPIO9), (2, GPIO8), (0, GPIO2)] {
            match straps[bit] {
                Level::High => break,
                Level::Low => {}
                unclear => {
                    let (time, by) = (bus.time(), "a strapping pin that decides the boot mode");
                    let input = bus.shared::<Shared>().pads.pins()[pin].input();
                    if let Some((net, _)) = input
                        && let Some(finding) = Finding::unclear_input(unclear, net, time, by)
                    {
                        bus.report(finding);
                    }
                    break;
                }
            }
        }
        let high = straps.iter().enumerate().filter(|(_, level)| **level == Level::High);
        high.fold(0, |bits, (bit, _)| bits | 1 << bit)
    }

    /// The nets of the pins that have an interrupt.
    fn nets(&self, bus: &BusCx) -> Vec<NetId> {
        let watched = self.watched();
        let pins = bus.shared::<Shared>().pads.pins().iter().enumerate();
        let inputs = pins.filter(|(n, _)| watched >> n & 1 != 0).filter_map(|(_, pin)| pin.input());
        inputs.map(|(net, _)| net).collect()
    }
}

impl Model for Gpio {
    fn read(&mut self, offset: u32, bus: &mut BusCx) -> Result<u32, Refused> {
        self.status_advance(bus.time());
        Ok(match offset {
            OUT => Gpio::bits(bus, |pin| pin.out),
            ENABLE => Gpio::bits(bus, |pin| pin.enable),
            // ESP-IDF sets a bit of them with a read before the write, which
            // would change other pins if it read anything but 0. So it is on an
            // ESP32-C3 of revision 0.4.
            OUT_W1TS | OUT_W1TC | ENABLE_W1TS | ENABLE_W1TC | STATUS_W1TS | STATUS_W1TC => 0,
            STRAP => self.strap(bus),
            IN => Gpio::levels(bus, ALL, "GPIO_IN"),
            STATUS => self.status,
            PCPU_INT => self.requests(),
            PIN0..=PIN_LAST => self.pins[(offset - PIN0) as usize / 4],
            FUNC0_IN_SEL_CFG..=FUNC_IN_LAST => {
                let signal = (offset - FUNC0_IN_SEL_CFG) as usize / 4;
                bus.shared::<Shared>().pads.input_select(signal)
            }
            FUNC0_OUT_SEL_CFG..=FUNC_OUT_LAST => {
                let pins = bus.shared::<Shared>().pads.pins();
                pins[(offset - FUNC0_OUT_SEL_CFG) as usize / 4].select
            }
            CLOCK_GATE => self.clock_gate,
            DATE => self.date,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        self.status_advance(bus.time());
        match offset {
            OUT => Gpio::out_set(bus, |_| value)?,
            OUT_W1TS => Gpio::out_set(bus, |out| out | value)?,
            OUT_W1TC => Gpio::out_set(bus, |out| out & !value)?,
            ENABLE => Gpio::enable_set(bus, |_| value)?,
            ENABLE_W1TS => Gpio::enable_set(bus, |enable| enable | value)?,
            ENABLE_W1TC => Gpio::enable_set(bus, |enable| enable & !value)?,
            STRAP | IN | PCPU_INT => return Err(READ_ONLY),
            STATUS => self.status = value & ALL,
            STATUS_W1TS => self.status |= value & ALL,
            STATUS_W1TC => self.status &= !value,
            PIN0..=PIN_LAST => self.pin_write((offset - PIN0) as usize / 4, value, bus)?,
            FUNC0_IN_SEL_CFG..=FUNC_IN_LAST => {
                input_select_set(bus, (offset - FUNC0_IN_SEL_CFG) as usize / 4, value)?;
            }
            FUNC0_OUT_SEL_CFG..=FUNC_OUT_LAST => {
                select_set(bus, (offset - FUNC0_OUT_SEL_CFG) as usize / 4, value)?;
            }
            // "If set to 1, the clock is free running." The chip stops and
            // starts it by itself otherwise.
            CLOCK_GATE => self.clock_gate = value & 1,
            DATE => self.date = value & 0x0FFF_FFFF,
            _ => return Err(Refused::NoModel),
        }
        // A level that is still there is pending again at once.
        self.sense(bus);
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.requests() != 0) << self.source
    }

    /// The strapping pins are sampled "during Chip Reset", and the latches hold
    /// "until the chip is powered down or shut down" (section 7.1).
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        let straps = self.straps.filter(|_| !is_chip_reset(cause));
        self.clone_from(initial);
        self.straps = straps;
    }
}

/// Look at the pins whenever one that has an interrupt changes.
pub(crate) async fn run(cx: Cx<Block<Gpio>>) {
    cx.running().await;
    cx.access(|block, bus| block.model.straps_sample(bus));
    loop {
        let (nets, due) = cx.access(|block, bus| {
            block.model.sense(bus);
            let due = block.model.coming.iter().map(|&(due, _)| due).min();
            (block.model.nets(bus), due)
        });
        let due = due.map(|due| cx.until(cycle_of(&cx, due)));
        let changes = nets.into_iter().map(|net| cx.changed(net));
        first(changes.chain([cx.written()]).chain(due)).await;
    }
}
