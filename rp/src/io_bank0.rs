//! The function select and overrides of the user bank's pins: RP2040
//! datasheet section 2.19.6.1.
//!
//! The registers are those of the pads the peripherals share, see
//! [`crate::pad`]. A write changes what the pin is driven to at once.
//!
//! An `async` function, [`follow`], passes the signals between the pins
//! and the UARTs: a pin that is a UART's transmit data follows the UART's
//! output, and a UART's receive data follows the pin that has the
//! function. "If the same peripheral input is connected to multiple
//! GPIOs, the peripheral sees the logical OR of these GPIO inputs"
//! (section 2.19.2). With no pin, nothing drives the receive data. A pin
//! with a PIO block as its function follows the block's output for it, and
//! one with PWM as its function the slice's output. One with a clock output as
//! its function has the clock itself, and no wait for each edge. A slice's B
//! input is the logical OR of the pins with its B as their function, whose pads
//! have their input enabled. With none, nothing drives it. A clock on one such
//! pin goes to the B input whole too.
//!
//! The pins' interrupts are modelled (section 2.19.3): a pin's levels as they
//! are, and its edges, which INTR holds until they are cleared. Each processor
//! has enables, forces and a status of its own. The edges are those the pin's
//! net has had since IO_BANK0 came out of reset, whether an interrupt is
//! enabled or not. A pin that is neither high nor low counts as low.
//!
//! The status registers and the wake from dormant mode have no model.
// TODO: check on hardware how long after a change of a pin the interrupt
// is requested. The model has the level of the cycle the change falls
// into, and requests the interrupt from the next, without the delay of
// the synchroniser inputs have on the chip.
// TODO: a pad whose input is disabled has its pin's edges all the same.
// Reading them, or enabling an interrupt of the pin, is a fault while the
// input is disabled, but not once it is enabled again.

use std::ops::Bound;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::{Cx, Wait};
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Wave};
use microsim_core::sim::{Time, first};

use crate::bus::{Block, Bus, Modelled, Refused};
use crate::pad::{GPIOS, IO_BITS, IO_RESET, Pad};
use crate::{Shared, pwm};

/// What reads the PWM's B inputs, for the findings of the pins.
const B_INPUTS: [&str; 8] = [
    "PWM0's B input",
    "PWM1's B input",
    "PWM2's B input",
    "PWM3's B input",
    "PWM4's B input",
    "PWM5's B input",
    "PWM6's B input",
    "PWM7's B input",
];

/// GPIO0's control register. The others follow, eight bytes apart (table
/// 284).
const GPIO0_CTRL: u32 = 0x004;

const NAMES: [&str; GPIOS.len()] = [
    "GPIO0_CTRL",
    "GPIO1_CTRL",
    "GPIO2_CTRL",
    "GPIO3_CTRL",
    "GPIO4_CTRL",
    "GPIO5_CTRL",
    "GPIO6_CTRL",
    "GPIO7_CTRL",
    "GPIO8_CTRL",
    "GPIO9_CTRL",
    "GPIO10_CTRL",
    "GPIO11_CTRL",
    "GPIO12_CTRL",
    "GPIO13_CTRL",
    "GPIO14_CTRL",
    "GPIO15_CTRL",
    "GPIO16_CTRL",
    "GPIO17_CTRL",
    "GPIO18_CTRL",
    "GPIO19_CTRL",
    "GPIO20_CTRL",
    "GPIO21_CTRL",
    "GPIO22_CTRL",
    "GPIO23_CTRL",
    "GPIO24_CTRL",
    "GPIO25_CTRL",
    "GPIO26_CTRL",
    "GPIO27_CTRL",
    "GPIO28_CTRL",
    "GPIO29_CTRL",
];

/// INTR0, the raw interrupts of GPIO0 to GPIO7. INTR1 to INTR3 follow for
/// the other pins, and then four registers each with processor 0's
/// enables, its forces and its status, and then processor 1's (table 284).
const INTR0: u32 = 0x0F0;
const PROC0_INTE0: u32 = 0x100;
const PROC0_INTF0: u32 = 0x110;
const PROC1_INTE0: u32 = 0x130;
const PROC1_INTS3: u32 = 0x15C;

const INTERRUPTS: [&str; 28] = [
    "INTR0",
    "INTR1",
    "INTR2",
    "INTR3",
    "PROC0_INTE0",
    "PROC0_INTE1",
    "PROC0_INTE2",
    "PROC0_INTE3",
    "PROC0_INTF0",
    "PROC0_INTF1",
    "PROC0_INTF2",
    "PROC0_INTF3",
    "PROC0_INTS0",
    "PROC0_INTS1",
    "PROC0_INTS2",
    "PROC0_INTS3",
    "PROC1_INTE0",
    "PROC1_INTE1",
    "PROC1_INTE2",
    "PROC1_INTE3",
    "PROC1_INTF0",
    "PROC1_INTF1",
    "PROC1_INTF2",
    "PROC1_INTF3",
    "PROC1_INTS0",
    "PROC1_INTS1",
    "PROC1_INTS2",
    "PROC1_INTS3",
];

/// A pin's four bits in each of those registers (table 287), which the
/// registers have for eight pins each, from the lowest bits on.
const LEVEL_LOW: u32 = 1 << 0;
const LEVEL_HIGH: u32 = 1 << 1;
const EDGE_LOW: u32 = 1 << 2;
const EDGE_HIGH: u32 = 1 << 3;
const BOTH_EDGES: u32 = EDGE_LOW | EDGE_HIGH;
/// The edges of eight pins.
const EDGES: u32 = 0xCCCC_CCCC;
/// The bits each of the four registers has: the last is for GPIO24 to
/// GPIO29 (table 290).
const BITS: [u32; 4] = [!0, !0, !0, 0x00FF_FFFF];

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &{
    let mut registers =
        [Modelled { name: "", offset: 0, reset: None }; NAMES.len() + INTERRUPTS.len()];
    let mut pad = 0;
    while pad < NAMES.len() {
        let offset = GPIO0_CTRL + 8 * pad as u32;
        registers[pad] = Modelled { name: NAMES[pad], offset, reset: Some(IO_RESET) };
        pad += 1;
    }
    let mut register = 0;
    while register < INTERRUPTS.len() {
        // The raw interrupts and the status have the pins' levels.
        let reset = if matches!(register, 0..4 | 12..16 | 24..) { None } else { Some(0) };
        let offset = INTR0 + 4 * register as u32;
        registers[NAMES.len() + register] = Modelled { name: INTERRUPTS[register], offset, reset };
        register += 1;
    }
    registers
};

/// The interrupts of the pins for one processor.
#[derive(Clone, Copy, Default)]
struct Processor {
    /// Its enables and forces.
    inte: [u32; 4],
    intf: [u32; 4],
    /// Its status when the pins were last looked at, and what of it was
    /// raised at the cycle `raised_at`.
    ints: [u32; 4],
    fresh: [u32; 4],
    raised_at: u64,
}

impl Processor {
    /// Work the status out anew from the `raw` interrupts, at `cycle`.
    fn update(&mut self, raw: [u32; 4], cycle: u64) {
        for (register, raw) in raw.into_iter().enumerate() {
            let ints = raw & self.inte[register] | self.intf[register];
            let new = ints & !self.ints[register];
            if new != 0 && self.raised_at != cycle {
                (self.fresh, self.raised_at) = ([0; 4], cycle);
            }
            self.fresh[register] |= new;
            self.ints[register] = ints;
        }
    }

    /// Whether the interrupt is requested at the clock edge `cycle`. One raised
    /// at an edge is requested from the next.
    ///
    /// "All interrupts are ORed together per-bank per-destination"
    /// (section 2.19.3).
    fn is_requested(&self, cycle: u64) -> bool {
        let fresh = if self.raised_at == cycle { self.fresh } else { [0; 4] };
        (0..4).any(|register| self.ints[register] & !fresh[register] != 0)
    }
}

#[derive(Clone)]
pub(crate) struct IoBank0 {
    /// The numbers of its interrupt for processors 0 and 1, among the chip's
    /// lines.
    interrupts: [u32; 2],
    /// The time up to which the pins' changes are in `levels` and
    /// `edges`, if any are since IO_BANK0 came out of reset.
    synced: Option<Time>,
    /// Whether each pin was high then, one bit each.
    levels: u32,
    /// The edges that INTR0 to INTR3 hold.
    edges: [u32; 4],
    processors: [Processor; 2],
    /// What a pin met that has no model.
    failed: Option<&'static str>,
}

impl IoBank0 {
    pub(crate) fn new(interrupts: [u32; 2]) -> IoBank0 {
        IoBank0 {
            interrupts,
            synced: None,
            levels: 0,
            edges: [0; 4],
            processors: Default::default(),
            failed: None,
        }
    }

    /// Take in what the pins have done up to this cycle.
    ///
    /// The edges come from the history of what the pads read, so that no pin
    /// has to be watched for them. If RESETS has had IO_BANK0 in reset
    /// since the pins were last looked at, they count from its release.
    fn sync(&mut self, cx: &BusCx) {
        let (now, shared) = (cx.time(), cx.shared::<Shared>());
        let from = match self.synced {
            Some(synced) if synced >= shared.bank0_released => synced,
            _ => {
                self.reset();
                let released = shared.bank0_released;
                let high = |pad: &Pad| cx.nets.reading_at(pad.reads, released) == Level::High;
                let pins = shared.bank0.iter().enumerate();
                self.levels =
                    pins.fold(0, |levels, (pin, pad)| levels | u32::from(high(pad)) << pin);
                shared.bank0_released
            }
        };
        for (pin, pad) in shared.bank0.iter().enumerate() {
            // A pin can change at `from` after it was looked at then. A change
            // that was seen is to the level that is known.
            let unseen = (Bound::Included(from), Bound::Included(now));
            for change in cx.nets.reading_changes_in(pad.reads, unseen) {
                // A clock has many edges, of which INTR holds one of each kind.
                if self.edges[pin / 8] >> (4 * (pin % 8)) & BOTH_EDGES == BOTH_EDGES {
                    let high = cx.nets.reading_at(pad.reads, now) == Level::High;
                    self.levels = self.levels & !(1 << pin) | u32::from(high) << pin;
                    break;
                }
                let high = change.to == Level::High;
                if high != (self.levels >> pin & 1 != 0) {
                    self.levels ^= 1 << pin;
                    let edge = if high { EDGE_HIGH } else { EDGE_LOW };
                    self.edges[pin / 8] |= edge << (4 * (pin % 8));
                }
            }
        }
        self.synced = Some(now);
    }

    /// The raw interrupts of the eight pins of INTR0 to INTR3: the edges
    /// that are held, and the levels as they are.
    ///
    /// "The level interrupts are not latched", and "The edge interrupts
    /// are stored in the INTR register" (section 2.19.3).
    fn raw(&self, register: usize) -> u32 {
        let levels = (0..8).fold(0, |levels, pin| {
            let high = self.levels >> (8 * register + pin) & 1 != 0;
            levels | (if high { LEVEL_HIGH } else { LEVEL_LOW }) << (4 * pin)
        });
        (self.edges[register] | levels) & BITS[register]
    }

    /// Work the processors' status out anew, at `cycle`.
    fn update(&mut self, cycle: u64) {
        let raw = [0, 1, 2, 3].map(|register| self.raw(register));
        for processor in &mut self.processors {
            processor.update(raw, cycle);
        }
    }

    /// The interrupts that either processor has enabled.
    fn inte(&self) -> [u32; 4] {
        let [first, second] = &self.processors;
        std::array::from_fn(|register| first.inte[register] | second.inte[register])
    }

    /// Have the pins, the UARTs' receive data, which `rx` drive, and the
    /// PWM's B inputs, which `b` drive, as the function selects say, and
    /// the interrupts as the pins are. Returns the nets to follow: the pins
    /// that are receive data or B inputs or have an interrupt enabled, and
    /// the PIO blocks', the PWM's, the SPIs' and the I2Cs' outputs that pins
    /// have. The second list has the clock outputs that pins have, and the pins
    /// that are B inputs, whose edges are not to be followed one by one if they
    /// carry a clock.
    ///
    /// Only the pins that need it are looked at, as this runs at every change
    /// of a peripheral's output. The others are driven as they are to be:
    /// whatever changes a pad's registers or the SIO's levels settles the pad.
    fn route(&mut self, rx: [DriverId; 2], b: [DriverId; 8], cx: &mut BusCx) -> [Vec<NetId>; 2] {
        // While no pin has an interrupt enabled, the edges can wait in the
        // nets' history until a register is accessed.
        let released = cx.shared::<Shared>().bank0_released;
        let in_reset_since = self.synced.is_none_or(|synced| synced < released);
        if in_reset_since || self.inte() != [0; 4] {
            self.sync(cx);
            self.update(cx.cycle);
        }
        let inte = self.inte();
        let enabled = |pin: usize| inte[pin / 8] >> (4 * (pin % 8)) & 0xF != 0;
        let pads = cx.shared::<Shared>().bank0.iter().enumerate();
        let mut pins = pads.fold(0_u32, |pins, (pin, pad)| {
            pins | u32::from(pad.has_inner_signal() || enabled(pin)) << pin
        });
        let (mut levels, mut b_drives) = ([None; 2], [Drive::HighZ; 8]);
        let (mut inputs, mut clocks) = (Vec::new(), Vec::new());
        while pins != 0 {
            let pin = pins.trailing_zeros() as usize;
            pins &= pins - 1;
            let pad = cx.shared::<Shared>().bank0[pin];
            pad.settle(cx);
            if let Some(pio) = pad.follows_pio() {
                inputs.extend([pio.out, pio.oe]);
            }
            inputs.extend(pad.follows_pwm());
            inputs.extend(pad.follows_spi());
            inputs.extend(pad.follows_i2c());
            clocks.extend(pad.follows_clock());
            // A pad with its input disabled gives the B input nothing, which
            // the PWM refuses if it counts the input.
            if let (Some(_), Some(slice)) = (pad.follows_pwm(), pwm::b_input_of_gpio(pin))
                && pad.input_enabled()
            {
                let (drive, whole) = b_input(&pad, slice, cx);
                if whole { &mut clocks } else { &mut inputs }.push(pad.net);
                b_drives[slice] = match (b_drives[slice], drive) {
                    // The OR of two clocks is none, so its edges are followed.
                    (Drive::Clock(_), Drive::Clock(_)) => {
                        let other = cx.shared::<Shared>().bank0[pin - pwm::CHANNELS];
                        inputs.extend([other.net, pad.net]);
                        let mut high = |pad: Pad| pad.input(B_INPUTS[slice], cx) == Ok(true);
                        driven(high(other) | high(pad))
                    }
                    (Drive::High, _) => Drive::High,
                    (clock @ Drive::Clock(_), Drive::Low) => clock,
                    (_, drive) => drive,
                };
            }
            if enabled(pin) {
                inputs.push(pad.net);
                // A pin that floats with something connected to it is a
                // finding.
                if pad.input("IO_BANK0's interrupts", cx).is_err() {
                    self.failed = Some("an interrupt of a pad with its input disabled");
                }
            }
            let Some(uart) = pad.receives_for() else { continue };
            inputs.push(pad.net);
            let by = ["UART0's receive data", "UART1's receive data"][uart];
            let level = pad.input(by, cx).unwrap_or_else(|_| {
                self.failed = Some("a UART's receive data from a pad with its input disabled");
                false
            });
            levels[uart] = Some(levels[uart].unwrap_or(false) | level);
        }
        let rx_drives = levels.map(|level| level.map_or(Drive::HighZ, driven));
        for (driver, drive) in rx.into_iter().zip(rx_drives).chain(b.into_iter().zip(b_drives)) {
            if cx.nets.drive_of(driver) != drive {
                cx.pass_on(driver, drive);
            }
        }
        [inputs, clocks]
    }
}

/// What drives a net inside the chip high or low.
fn driven(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// What `pad` gives slice `slice`'s B input, and whether that holds until the
/// pin carries something else, and not only until its level changes.
///
/// It does for a clock, which is passed on whole, unless the pad reads it as
/// something other than high and low.
fn b_input(pad: &Pad, slice: usize, cx: &mut BusCx) -> (Drive, bool) {
    match cx.nets.reading_wave(pad.reads) {
        Wave::Clock { clock, high: Level::High, low: Level::Low } => (Drive::Clock(clock), true),
        wave => {
            let level = pad.input(B_INPUTS[slice], cx).unwrap_or(false);
            (driven(level), wave.clock().is_none())
        }
    }
}

/// Pass the signals between the pins, the UARTs, the PIO blocks and the
/// PWM, and raise the pins' interrupts. Again whenever a register is
/// written, a UART's output, one of the nets `tx`, changes, a PIO block's
/// or the PWM's output that a pin has does, or a pin that is receive data,
/// a B input or has an interrupt enabled does. `rx` drive the UARTs'
/// receive data, and `b` the PWM's B inputs.
///
/// The signals pass with no clock, at the time they change: the bits of a
/// UART on a `clk_peri` of its own change between the edges of the system
/// clock.
pub(crate) async fn follow(
    cx: Cx<Bus<IoBank0>>,
    tx: [NetId; 2],
    rx: [DriverId; 2],
    b: [DriverId; 8],
) {
    let mut waits = vec![cx.written()];
    waits.extend(tx.map(|net| cx.changed(net)));
    // Those for the inputs and the clocks come after these. Which nets those
    // are seldom changes, so their waits are kept until it does.
    let (always, mut followed) = (waits.len(), [Vec::new(), Vec::new()]);
    loop {
        let nets = cx.access(|bank, bus| bank.block.route(rx, b, bus));
        if nets != followed {
            let [inputs, clocks] = &nets;
            waits.truncate(always);
            waits.extend(inputs.iter().map(|&net| cx.changed(net)));
            waits.extend(clocks.iter().map(|&net| cx.wave_changed(net)));
            followed = nets;
        }
        waits.iter_mut().for_each(Wait::renew);
        first(&mut waits).await;
    }
}

/// The place of the pad whose control register is at `offset`.
fn pad(offset: u32) -> Result<usize, Refused> {
    let from_first = offset.checked_sub(GPIO0_CTRL).ok_or(Refused::NoModel)?;
    match (from_first % 8, (from_first / 8) as usize) {
        (0, pad) if pad < NAMES.len() => Ok(pad),
        _ => Err(Refused::NoModel),
    }
}

/// The processor whose enables, forces or status the interrupt register at
/// `offset` has, and the first register of the kind, as processor 0's. The raw
/// interrupts are of neither.
fn processor(offset: u32) -> (usize, u32) {
    let first = offset & !0xC;
    match first.checked_sub(PROC1_INTE0) {
        Some(from_first) => (1, PROC0_INTE0 + from_first),
        None => (0, first),
    }
}

impl Block for IoBank0 {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        if let Some(what) = self.failed {
            return Err(Refused::Unmodelled(what));
        }
        if !(INTR0..=PROC1_INTS3).contains(&offset) {
            return Ok(cx.shared::<Shared>().bank0[pad(offset)?].io);
        }
        self.sync(cx);
        self.update(cx.cycle);
        let register = (offset as usize / 4) % 4;
        let (processor, kind) = processor(offset);
        let own = &self.processors[processor];
        match kind {
            INTR0 => {
                let pads = cx.shared::<Shared>().bank0.iter().skip(8 * register).take(8);
                if pads.into_iter().any(|pad| !pad.input_enabled()) {
                    let disabled = "a read of INTR for a pad with its input disabled";
                    return Err(Refused::Unmodelled(disabled));
                }
                Ok(self.raw(register))
            }
            PROC0_INTE0 => Ok(own.inte[register]),
            PROC0_INTF0 => Ok(own.intf[register]),
            // "Interrupt status after masking & forcing" (table 299).
            _ => Ok(own.ints[register]),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        if let Some(what) = self.failed {
            return Err(Refused::Unmodelled(what));
        }
        if (INTR0..=PROC1_INTS3).contains(&offset) {
            self.sync(cx);
            let register = (offset as usize / 4) % 4;
            let (processor, kind) = processor(offset);
            let own = &mut self.processors[processor];
            match kind {
                // The edges are cleared by a write of 1, and the levels
                // are read-only (table 287).
                INTR0 => self.edges[register] &= !(value & EDGES),
                PROC0_INTE0 => own.inte[register] = value & BITS[register],
                PROC0_INTF0 => own.intf[register] = value & BITS[register],
                // Read-only in table 299, which does not say what a write
                // does.
                _ => return Err(Refused::Unmodelled("a write to a read-only register")),
            }
            self.update(cx.cycle);
            return Ok(());
        }
        let pad = pad(offset)?;
        let io = value & IO_BITS;
        let shared = cx.shared::<Shared>();
        shared.bank0[pad].io_check(io)?;
        if let Some(index) = (Pad { io, ..shared.bank0[pad] }).clock_output() {
            shared.clocks.output(index, cx.time(), 0).map_err(Refused::Unmodelled)?;
        }
        let pad = &mut cx.shared_mut::<Shared>().bank0[pad];
        pad.io = io;
        let pad = *pad;
        pad.settle(cx);
        Ok(())
    }

    /// The pads are the chip's, which resets them. See [`Shared::hold`].
    fn clears(&self, offset: u32) -> u32 {
        // INTR0 to INTR3.
        match offset {
            INTR0..PROC0_INTE0 => !0,
            _ => 0,
        }
    }

    fn reset(&mut self) {
        *self = IoBank0::new(self.interrupts);
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        let line = |processor: usize| {
            u64::from(self.processors[processor].is_requested(cycle)) << self.interrupts[processor]
        };
        line(0) | line(1)
    }
}

#[cfg(test)]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::sim::net::Level;
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use crate::tests::{in_u1, release};

    const IO_BANK0: u32 = 0x4001_4000;
    const GPIO0_CTRL: u32 = IO_BANK0 + 0x04;
    const GPIO25_CTRL: u32 = IO_BANK0 + 0xCC;
    const GPIO25_PAD: u32 = 0x4001_C068;
    const GPIO_OUT: u32 = 0xD000_0010;
    const GPIO_OE: u32 = 0xD000_0020;
    const RESET_SET: u32 = 0x4000_C000 + 0x2000;

    /// GPIO25's bit in the SIO's registers (table 21).
    const GPIO25: u32 = 1 << 25;
    const SIO: u32 = 5;
    const NULL: u32 = 31;
    const OUTOVER: u32 = 8;
    const OEOVER: u32 = 12;

    /// A chip with the user bank's pads out of reset, and GPIO25 without
    /// its pull.
    fn chip() -> Standalone {
        let mut chip = crate::tests::chip();
        release(&mut chip, "IO_BANK0");
        release(&mut chip, "PADS_BANK0");
        chip.write(GPIO25_PAD, Size::Word, 0x52).unwrap();
        chip
    }

    fn level(chip: &Standalone, pin: &str) -> Level {
        chip.nets().level(chip.pad(pin).unwrap())
    }

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "IO_BANK0".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// After reset every pin of the user bank has the null function and no
    /// override.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 286: the registers of GPIO0 to
    /// GPIO29, at offsets 0x004 to 0x0ec (table 284), reset with FUNCSEL at
    /// 0x1f, "null", and the overrides at 0.
    #[test]
    fn after_reset_no_pin_has_a_function() {
        let mut chip = chip();
        for pad in 0..30 {
            assert_eq!(chip.read(GPIO0_CTRL + 8 * pad, Size::Word), Ok(0x1F), "GPIO{pad}");
        }
    }

    /// The SIO drives a pin of the user bank only while the pin has the SIO as
    /// its function.
    ///
    /// Section 2.3.1.2: "To drive a pin with the SIO's GPIO registers, the GPIO
    /// multiplexer for this pin must first be configured to select the SIO GPIO
    /// function", and the output enable is "0 for high-impedance, 1 for drive
    /// high/low based on" the output register. Table 280: SIO is function 5 of
    /// every pin of the user bank.
    #[test]
    fn the_sio_drives_a_pin_that_has_it_as_its_function() {
        let mut chip = chip();
        chip.write(GPIO_OUT, Size::Word, GPIO25).unwrap();
        chip.write(GPIO_OE, Size::Word, GPIO25).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::Floating, "no function");
        chip.write(GPIO25_CTRL, Size::Word, SIO).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::High);
        chip.write(GPIO_OUT, Size::Word, 0).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::Low);
        chip.write(GPIO_OE, Size::Word, 0).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::Floating);
    }

    /// Each pin of the user bank is driven from its own bit of the SIO's
    /// registers.
    ///
    /// Tables 21 and 25: bits 29 to 0 of GPIO_OUT and GPIO_OE are for
    /// "GPIO0...29".
    #[test]
    fn each_pin_is_driven_from_its_own_bit() {
        let mut chip = chip();
        for pad in 0..30 {
            chip.write(GPIO0_CTRL + 8 * pad, Size::Word, SIO).unwrap();
        }
        chip.write(GPIO_OE, Size::Word, 0x3FFF_FFFF).unwrap();
        for (bit, name) in crate::rp2040::GPIOS.into_iter().enumerate() {
            chip.write(GPIO_OUT, Size::Word, 1 << bit).unwrap();
            for (other, other_name) in crate::rp2040::GPIOS.into_iter().enumerate() {
                let expected = if other == bit { Level::High } else { Level::Low };
                assert_eq!(level(&chip, other_name), expected, "{other_name} with {name} high");
            }
        }
    }

    /// OUTOVER passes the function's output through, inverts it, or forces it
    /// low or high.
    ///
    /// Table 286: OUTOVER, bits 9 and 8, is 0 to "drive output from peripheral
    /// signal selected by funcsel", 1 for its inverse, 2 to "drive output low"
    /// and 3 to "drive output high".
    #[test]
    fn the_output_can_be_inverted_or_forced() {
        let mut chip = chip();
        chip.write(GPIO_OE, Size::Word, GPIO25).unwrap();
        for (out, outover, expected) in [
            (0, 0, Level::Low),
            (GPIO25, 0, Level::High),
            (0, 1, Level::High),
            (GPIO25, 1, Level::Low),
            (GPIO25, 2, Level::Low),
            (0, 3, Level::High),
        ] {
            chip.write(GPIO_OUT, Size::Word, out).unwrap();
            chip.write(GPIO25_CTRL, Size::Word, outover << OUTOVER | SIO).unwrap();
            assert_eq!(level(&chip, "GPIO25"), expected, "OUTOVER {outover}, out {out}");
        }
    }

    /// OEOVER passes the function's output enable through, inverts it, or
    /// forces it off or on.
    ///
    /// Table 286: OEOVER, bits 13 and 12, is 0 to "drive output enable from
    /// peripheral signal selected by funcsel", 1 for its inverse, 2 to "disable
    /// output" and 3 to "enable output".
    #[test]
    fn the_output_enable_can_be_inverted_or_forced() {
        let mut chip = chip();
        chip.write(GPIO_OUT, Size::Word, GPIO25).unwrap();
        for (oe, oeover, expected) in [
            (0, 0, Level::Floating),
            (GPIO25, 0, Level::High),
            (0, 1, Level::High),
            (GPIO25, 1, Level::Floating),
            (GPIO25, 2, Level::Floating),
            (0, 3, Level::High),
        ] {
            chip.write(GPIO_OE, Size::Word, oe).unwrap();
            chip.write(GPIO25_CTRL, Size::Word, oeover << OEOVER | SIO).unwrap();
            assert_eq!(level(&chip, "GPIO25"), expected, "OEOVER {oeover}, oe {oe}");
        }
    }

    /// A pad with its output disabled only pulls its pin, whatever the function
    /// drives.
    ///
    /// Table 346: OD, bit 7 of the pad's control, is "Output disable. Has
    /// priority over output enable from peripherals". Section 2.19.4: a pull
    /// sets "the output signal level when the output driver is disabled".
    #[test]
    fn a_pad_with_its_output_disabled_only_pulls() {
        let mut chip = chip();
        chip.write(GPIO25_CTRL, Size::Word, 3 << OEOVER | 3 << OUTOVER | SIO).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::High);
        chip.write(GPIO25_PAD, Size::Word, 0x80 | 0x56).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::Low);
        chip.write(GPIO25_PAD, Size::Word, 0x56).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::High);
    }

    /// The reserved bits of a pin's control register read as 0 whatever is
    /// written.
    ///
    /// Table 286: bits 31, 30, 27 to 18, 15, 14, 11, 10 and 7 to 5 are
    /// reserved.
    #[test]
    fn the_reserved_bits_of_a_control_register_stay_clear() {
        let mut chip = chip();
        chip.write(GPIO25_CTRL, Size::Word, 0xCFFC_FFFF).unwrap();
        assert_eq!(chip.read(GPIO25_CTRL, Size::Word), Ok(0x0000_331F));
    }

    /// A pin with a UART's transmit data as its function is driven with it, and
    /// one with its receive data is not driven.
    ///
    /// Table 280: function 2 of GPIO0 is UART0 TX, and of GPIO1 UART0 RX. A
    /// UART that sends nothing has its transmit data high, the marking state.
    /// That it is so in reset too is the model's.
    #[test]
    fn a_pin_with_a_uart_as_its_function_is_its_transmit_or_receive_data() {
        let mut chip = chip();
        chip.write(IO_BANK0 + 0x04, Size::Word, 2).unwrap();
        chip.write(IO_BANK0 + 0x0C, Size::Word, 2).unwrap();
        assert_eq!(level(&chip, "GPIO0"), Level::High);
        assert_eq!(level(&chip, "GPIO1"), Level::Low, "pulled down");
        chip.write(IO_BANK0 + 0x04, Size::Word, 1 << OUTOVER | 2).unwrap();
        assert_eq!(level(&chip, "GPIO0"), Level::Low, "inverted");
        chip.write(IO_BANK0 + 0x04, Size::Word, NULL).unwrap();
        assert_eq!(level(&chip, "GPIO0"), Level::Low, "pulled down");
    }

    /// A pin with an I2C as its function is not driven while the I2C releases
    /// the line: only its pad's pull acts.
    ///
    /// Table 280: function 3 of GPIO0 is I2C0 SDA, and of GPIO1 I2C0 SCL.
    /// Section 4.3.1.3: the I2C's "drivers drive a signal low, or when not
    /// driven the signal will be pulled high".
    #[test]
    fn a_pin_with_an_i2c_as_its_function_only_pulls_while_the_line_is_released() {
        let mut chip = chip();
        for ctrl in [0x04, 0x0C] {
            chip.write(IO_BANK0 + ctrl, Size::Word, 3).unwrap();
        }
        assert_eq!(level(&chip, "GPIO0"), Level::Low, "pulled down");
        assert_eq!(level(&chip, "GPIO1"), Level::Low, "pulled down");
        // GPIO0's pad, with PUE and not PDE (table 346).
        chip.write(0x4001_C004, Size::Word, 0x5A).unwrap();
        assert_eq!(level(&chip, "GPIO0"), Level::High, "pulled up");
    }

    /// Selecting a UART on a pin that is its CTS or RTS faults.
    ///
    /// Table 280: function 2 of GPIO2 is UART0 CTS and of GPIO3 UART0 RTS.
    /// Hardware flow control has no model.
    #[test]
    fn a_pin_for_hardware_flow_control_is_not_modelled() {
        let mut chip = chip();
        for pin in [2, 3, 6, 7, 26, 27] {
            assert_eq!(
                chip.write(GPIO0_CTRL + 8 * pin, Size::Word, 2),
                Err(unmodelled("a pin for a UART's hardware flow control")),
                "GPIO{pin}"
            );
        }
    }

    /// A UART's receive data from a pad whose input is disabled faults at the
    /// next access.
    ///
    /// Table 346: IE, bit 6 of a pad's control, is "Input enable". What a
    /// peripheral gets from a pad without it, the datasheet does not say.
    #[test]
    fn receive_data_from_a_pad_with_its_input_disabled_is_not_modelled() {
        let mut chip = chip();
        chip.write(0x4001_C008, Size::Word, 0x16).unwrap();
        chip.write(IO_BANK0 + 0x0C, Size::Word, 2).unwrap();
        let what = "a UART's receive data from a pad with its input disabled";
        assert_eq!(chip.read(IO_BANK0 + 0x0C, Size::Word), Err(unmodelled(what)));
    }

    /// Selecting a function other than the SIO, an SPI, a UART, an I2C, PWM,
    /// PIO, a clock and none faults.
    ///
    /// Table 280 has the functions of the user bank's pins: USB, function 9,
    /// and the clocks, function 8, which GPIO20 to GPIO25 have, besides the
    /// SPIs, function 1, the UARTs, function 2, the I2Cs, function
    /// 3, PWM, function 4, the SIO, function 5, and PIO0 and PIO1, functions 6
    /// and 7. Table 286 has function 0 as JTAG.
    #[test]
    fn a_function_that_has_no_model_is_not_modelled() {
        let mut chip = chip();
        let what = "a function of a pin other than the SIO, an SPI, a UART, an I2C, PWM, PIO and \
                    a clock";
        for pin in [0, 19, 26] {
            let ctrl = GPIO0_CTRL + 8 * pin;
            assert_eq!(chip.write(ctrl, Size::Word, 8), Err(unmodelled(what)), "GPIO{pin}");
        }
        for function in (0..31).filter(|function| ![1, 2, 3, 4, SIO, 6, 7, 8].contains(function)) {
            assert_eq!(
                chip.write(GPIO25_CTRL, Size::Word, function),
                Err(unmodelled(what)),
                "function {function}"
            );
        }
        assert_eq!(chip.read(GPIO25_CTRL, Size::Word), Ok(0x1F));
    }

    /// An override of a pin's input faults.
    ///
    /// Table 286: INOVER, bits 17 and 16, inverts or forces "the peri input".
    /// Whether the SIO's input register is behind it, the datasheet does not
    /// say.
    #[test]
    fn an_override_of_the_input_is_not_modelled() {
        let mut chip = chip();
        assert_eq!(
            chip.write(GPIO25_CTRL, Size::Word, 1 << 16 | NULL),
            Err(unmodelled("an override of a pin's input"))
        );
    }

    /// Pins stop driving while IO_BANK0 is in reset, and come out of it with
    /// the reset values.
    ///
    /// Section 2.14.3, table 202: a set bit of RESET "means the peripheral is
    /// in reset". Table 203: IO_BANK0 is bit 5. Table 286 gives the register
    /// after reset.
    #[test]
    fn pins_whose_function_select_is_put_into_reset_stop_driving() {
        let mut chip = chip();
        chip.write(GPIO25_CTRL, Size::Word, 3 << OEOVER | 3 << OUTOVER | SIO).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::High);
        chip.write(RESET_SET, Size::Word, 1 << 5).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::Floating);
        release(&mut chip, "IO_BANK0");
        assert_eq!(chip.read(GPIO25_CTRL, Size::Word), Ok(0x1F));
    }

    /// A reset of the whole chip stops the pins of the user bank driving.
    ///
    /// Section 2.12.5: "The chip can also be reset by taking its RUN pin low".
    /// Tables 21, 25, 286 and 346 give the registers after reset, with the pad
    /// pulling down.
    #[test]
    fn a_reset_of_the_chip_stops_the_pins_driving() {
        let mut chip = chip();
        chip.write(GPIO_OUT, Size::Word, GPIO25).unwrap();
        chip.write(GPIO_OE, Size::Word, GPIO25).unwrap();
        chip.write(GPIO25_CTRL, Size::Word, SIO).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::High);
        chip.reset(Reset::External).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::Low);
        assert_eq!(chip.read(GPIO_OUT, Size::Word), Ok(0));
        assert_eq!(chip.read(GPIO_OE, Size::Word), Ok(0));
    }

    /// An override of a pin's interrupt faults.
    ///
    /// Table 286: IRQOVER, bits 29 and 28, inverts or forces "the interrupt".
    #[test]
    fn an_override_of_the_interrupt_is_not_modelled() {
        let mut chip = chip();
        assert_eq!(
            chip.write(GPIO25_CTRL, Size::Word, 1 << 28 | NULL),
            Err(unmodelled("an override of a pin's interrupt"))
        );
    }

    /// The pins' status registers and the interrupt registers of the wake from
    /// dormant mode fault, naming the register.
    ///
    /// Table 284: each pin's status register is before its control register,
    /// and DORMANT_WAKE_INTE0 is at 0x160.
    #[test]
    fn the_status_registers_and_the_other_interrupt_registers_have_no_model() {
        let mut chip = chip();
        for (offset, name) in [(0x00, "GPIO0_STATUS"), (0x160, "DORMANT_WAKE_INTE0")] {
            let register = Some(name.into());
            assert_eq!(
                chip.read(IO_BANK0 + offset, Size::Word),
                Err(in_u1(ComponentFault::Peripheral {
                    peripheral: "IO_BANK0".into(),
                    fault: PeripheralFault::NoModel { register, offset }
                }))
            );
        }
    }
}

#[cfg(test)]
mod interrupt_tests {
    use microsim_arm::mcu::{Mcu, Standalone};
    use microsim_arm::scs::exception::IRQ0;
    use microsim_core::peripheral::Size;
    use microsim_core::sim::net::{Drive, DriverId, Electrical};
    use microsim_core::sim::{Sim, Time};
    use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

    use crate::rp2040::{Config, device};
    use crate::tests::{config, in_u1, release, rom_with};

    const IO_BANK0: u32 = 0x4001_4000;
    const GPIO0_CTRL: u32 = IO_BANK0 + 0x04;
    /// The registers that have GPIO15, in their bits 31 to 28, and those that
    /// have GPIO24 to GPIO29 (table 284).
    const INTR1: u32 = IO_BANK0 + 0xF4;
    const INTR3: u32 = IO_BANK0 + 0xFC;
    const INTE1: u32 = IO_BANK0 + 0x104;
    const INTE3: u32 = IO_BANK0 + 0x10C;
    const INTF1: u32 = IO_BANK0 + 0x114;
    const INTF3: u32 = IO_BANK0 + 0x11C;
    const INTS1: u32 = IO_BANK0 + 0x124;
    const INTS3: u32 = IO_BANK0 + 0x12C;
    const GPIO15_PAD: u32 = 0x4001_C040;
    const RESET_SET: u32 = 0x4000_C000 + 0x2000;

    /// GPIO15's bits (table 288).
    const LEVEL_LOW: u32 = 1 << 28;
    const LEVEL_HIGH: u32 = 1 << 29;
    const EDGE_LOW: u32 = 1 << 30;
    const EDGE_HIGH: u32 = 1 << 31;
    const GPIO15: u32 = 0xF << 28;

    /// A chip whose ROM loops, so that time passes, with a host on GPIO15 that
    /// drives it high, and the user bank's pads out of reset.
    fn chip() -> (Standalone, DriverId) {
        chip_with(config(&rom_loop()))
    }

    /// The image of a ROM with a nop, and a branch back to it.
    fn rom_loop() -> Vec<u8> {
        rom_with(&[0xC0, 0x46, 0xFD, 0xE7])
    }

    fn chip_with(config: Config) -> (Standalone, DriverId) {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let wire = sim.net_add("HOST");
        let host =
            sim.component_build("bench", None).on(rails).driver_add(wire, Electrical::PLACEHOLDER);
        sim.drive(host, Drive::High);
        let id =
            Mcu::builder("U1", config).pad("GPIO15", wire).rails(rails).build(&mut sim).unwrap();
        let mut chip = Standalone { sim, id, rails };
        release(&mut chip, "IO_BANK0");
        release(&mut chip, "PADS_BANK0");
        (chip, host)
    }

    /// Have the host drive the pin, and let it take effect.
    fn drive(chip: &mut Standalone, host: DriverId, drive: Drive) {
        let now = chip.now();
        chip.driver_schedule(host, drive, now + Time::from_us(1));
        chip.advance_to(now + Time::from_us(2)).unwrap();
    }

    fn read(chip: &mut Standalone, register: u32) -> u32 {
        chip.read(register, Size::Word).unwrap()
    }

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "IO_BANK0".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// A pin's level is a raw interrupt for as long as it lasts.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 2.19.3: "Level High: the
    /// GPIO pin is a logical 1", "Level Low: the GPIO pin is a logical 0", and
    /// "The level interrupts are not latched". Table 288: GPIO15_LEVEL_LOW is
    /// bit 28 of INTR1 and GPIO15_LEVEL_HIGH bit 29, both read-only. The other
    /// pins are pulled down (table 346).
    #[test]
    fn a_pins_level_is_a_raw_interrupt_for_as_long_as_it_lasts() {
        let (mut chip, host) = chip();
        assert_eq!(read(&mut chip, INTR1), LEVEL_HIGH | 0x0111_1111);
        drive(&mut chip, host, Drive::Low);
        assert_eq!(read(&mut chip, INTR1) & (LEVEL_HIGH | LEVEL_LOW), LEVEL_LOW);
        chip.write(INTR1, Size::Word, LEVEL_LOW).unwrap();
        assert_eq!(read(&mut chip, INTR1) & (LEVEL_HIGH | LEVEL_LOW), LEVEL_LOW);
    }

    /// An edge of a pin is held until it is cleared, whether an interrupt is
    /// enabled or not.
    ///
    /// Section 2.19.3: "Edge High: the GPIO has transitioned from a logical 0
    /// to a logical 1", "Edge Low: the GPIO has transitioned from a logical 1
    /// to a logical 0", and "The edge interrupts are stored in the INTR
    /// register and can be cleared by writing to the INTR register." Table 288:
    /// GPIO15_EDGE_LOW is bit 30 of INTR1 and GPIO15_EDGE_HIGH bit 31, both
    /// cleared by a write of 1.
    #[test]
    fn an_edge_is_held_until_it_is_cleared() {
        let (mut chip, host) = chip();
        assert_eq!(read(&mut chip, INTR1) & GPIO15, LEVEL_HIGH);
        drive(&mut chip, host, Drive::Low);
        assert_eq!(read(&mut chip, INTR1) & GPIO15, EDGE_LOW | LEVEL_LOW);
        drive(&mut chip, host, Drive::High);
        assert_eq!(read(&mut chip, INTR1) & GPIO15, EDGE_HIGH | EDGE_LOW | LEVEL_HIGH);
        chip.write(INTR1, Size::Word, EDGE_LOW).unwrap();
        assert_eq!(read(&mut chip, INTR1) & GPIO15, EDGE_HIGH | LEVEL_HIGH);
        chip.write(INTR1, Size::Word, EDGE_HIGH).unwrap();
        assert_eq!(read(&mut chip, INTR1) & GPIO15, LEVEL_HIGH);
    }

    /// The atomic clear of INTR clears the edges it names, and no others.
    ///
    /// Section 2.1.2: "Addr + 0x3000 : atomic bitmask clear on write". Table
    /// 288: a write of 1 clears an edge.
    #[test]
    fn an_atomic_clear_clears_the_edges_it_names() {
        let (mut chip, host) = chip();
        drive(&mut chip, host, Drive::Low);
        drive(&mut chip, host, Drive::High);
        chip.write(INTR1 + 0x3000, Size::Word, EDGE_LOW).unwrap();
        assert_eq!(read(&mut chip, INTR1) & GPIO15, EDGE_HIGH | LEVEL_HIGH);
    }

    /// An edge counts that comes at the very time of a read, but after it.
    /// Section 2.19.3 has no edge that is lost.
    #[test]
    fn an_edge_at_the_time_of_a_read_is_held() {
        let (mut chip, host) = chip();
        chip.advance_to(Time::from_us(1)).unwrap();
        assert_eq!(read(&mut chip, INTR1) & GPIO15, LEVEL_HIGH);
        chip.sim.drive(host, Drive::Low);
        assert_eq!(read(&mut chip, INTR1) & GPIO15, EDGE_LOW | LEVEL_LOW);
        // It counts once.
        chip.write(INTR1, Size::Word, EDGE_LOW).unwrap();
        assert_eq!(read(&mut chip, INTR1) & GPIO15, LEVEL_LOW);
    }

    /// The edges a pin had before its interrupt was enabled request it,
    /// although the pin is back at its level by then.
    ///
    /// Section 2.19.3: "The edge interrupts are stored in the INTR register and
    /// can be cleared by writing to the INTR register", whether they are
    /// enabled or not.
    #[test]
    fn a_pulse_before_the_interrupt_is_enabled_requests_it() {
        let (mut chip, host) = chip();
        drive(&mut chip, host, Drive::Low);
        // GPIO0 becomes UART0's transmit data between the two edges.
        chip.write(GPIO0_CTRL, Size::Word, 2).unwrap();
        drive(&mut chip, host, Drive::High);
        chip.write(INTE1, Size::Word, EDGE_LOW | EDGE_HIGH).unwrap();
        assert_eq!(read(&mut chip, INTS1), EDGE_LOW | EDGE_HIGH);
        chip.run(4).unwrap();
        assert!(chip.cpu.scs.is_pending(IRQ0 + 13));
    }

    /// Processor 0's status is the raw interrupts that are enabled, and those
    /// that are forced.
    ///
    /// Section 2.19.3: "For proc 0 the registers are enable (PROC0_INTE0),
    /// status (PROC0_INTS0), and force (PROC0_INTF0)". Table 300: PROC0_INTS1
    /// is the "Interrupt status after masking & forcing for proc0". Tables 292
    /// and 296: the enables and forces of GPIO15 are bits 31 to 28
    /// of PROC0_INTE1 and PROC0_INTF1.
    #[test]
    fn the_status_is_the_enabled_and_the_forced_interrupts() {
        let (mut chip, host) = chip();
        drive(&mut chip, host, Drive::Low);
        assert_eq!(read(&mut chip, INTS1), 0);
        chip.write(INTE1, Size::Word, EDGE_LOW | EDGE_HIGH | LEVEL_HIGH).unwrap();
        assert_eq!(read(&mut chip, INTE1), EDGE_LOW | EDGE_HIGH | LEVEL_HIGH);
        assert_eq!(read(&mut chip, INTS1), EDGE_LOW);
        chip.write(INTF1, Size::Word, LEVEL_HIGH | 1).unwrap();
        assert_eq!(read(&mut chip, INTF1), LEVEL_HIGH | 1);
        assert_eq!(read(&mut chip, INTS1), EDGE_LOW | LEVEL_HIGH | 1);
        let read_only = "a write to a read-only register";
        assert_eq!(chip.write(INTS1, Size::Word, 0), Err(unmodelled(read_only)));
    }

    /// The interrupt of the bank is requested while any pin's interrupt is in
    /// the status.
    ///
    /// Section 2.19.3: "All interrupts are ORed together per-bank
    /// per-destination". Table 81: IO_IRQ_BANK0 is interrupt 13.
    #[test]
    fn the_banks_interrupt_is_requested_while_the_status_has_an_interrupt() {
        let (mut chip, host) = chip();
        chip.write(INTE1, Size::Word, EDGE_LOW).unwrap();
        chip.run(4).unwrap();
        assert!(!chip.cpu.scs.is_pending(IRQ0 + 13));
        drive(&mut chip, host, Drive::Low);
        assert!(chip.cpu.scs.is_pending(IRQ0 + 13));
        assert_eq!(read(&mut chip, INTS1), EDGE_LOW);
    }

    /// Each processor has enables, forces and a status of its own, and the
    /// bank's interrupt 13 is another for each.
    ///
    /// Section 2.19.3: "There are enable, status, and force registers for three
    /// interrupt destinations: proc 0, proc 1, and dormant_wake". Section
    /// 2.3.2: "there is one GPIO interrupt per bank, per core. These are
    /// completely independent". Table 284: PROC1_INTE1 is at 0x134, PROC1_INTF1
    /// at 0x144 and PROC1_INTS1 at 0x154. Tables 304, 308 and 312 have the same
    /// bits as processor 0's.
    #[test]
    fn each_processor_has_the_pins_interrupts_it_enables() {
        let own = |processor: u32| [INTE1, INTF1, INTS1].map(|at| at + 0x30 * processor);
        for processor in [0, 1] {
            let (mut chip, host) = chip_with(Config::new(device(), &rom_loop()));
            let pending =
                |chip: &Standalone| [0, 1].map(|core| chip.core(core).scs.is_pending(IRQ0 + 13));
            let ([inte, intf, ints], [_, _, other]) = (own(processor), own(1 - processor));

            chip.write(inte, Size::Word, EDGE_LOW).unwrap();
            chip.run(4).unwrap();
            assert_eq!(pending(&chip), [false; 2]);
            drive(&mut chip, host, Drive::Low);
            assert_eq!([ints, other].map(|at| read(&mut chip, at)), [EDGE_LOW, 0]);
            assert_eq!(pending(&chip), [processor == 0, processor == 1]);

            chip.write(intf, Size::Word, 1).unwrap();
            assert_eq!(read(&mut chip, intf), 1);
            assert_eq!([ints, other].map(|at| read(&mut chip, at)), [EDGE_LOW | 1, 0]);
        }
    }

    /// A level interrupt is over when the pin leaves the level.
    ///
    /// Section 2.19.3: "if the pin is a logical 1 and the level high interrupt
    /// is active, it will become inactive as soon as the pin changes to a
    /// logical 0".
    #[test]
    fn a_level_interrupt_is_over_when_the_pin_leaves_the_level() {
        let (mut chip, host) = chip();
        chip.write(INTE1, Size::Word, LEVEL_HIGH).unwrap();
        assert_eq!(read(&mut chip, INTS1), LEVEL_HIGH);
        drive(&mut chip, host, Drive::Low);
        assert_eq!(read(&mut chip, INTS1), 0);
    }

    /// The last of the four registers has six pins.
    ///
    /// Tables 290, 294, 298 and 302: INTR3, PROC0_INTE3, PROC0_INTF3 and
    /// PROC0_INTS3 have GPIO24 to GPIO29 in bits 23 to 0, and bits 31 to 24 are
    /// reserved.
    #[test]
    fn the_last_register_of_each_four_has_six_pins() {
        let (mut chip, _) = chip();
        chip.write(INTE3, Size::Word, 0xFFFF_FFFF).unwrap();
        chip.write(INTF3, Size::Word, 0xFFFF_FFFF).unwrap();
        assert_eq!(read(&mut chip, INTE3), 0x00FF_FFFF);
        assert_eq!(read(&mut chip, INTF3), 0x00FF_FFFF);
        assert_eq!(read(&mut chip, INTS3), 0x00FF_FFFF);
        assert_eq!(read(&mut chip, INTR3), 0x0011_1111, "pulled down");
    }

    /// The edges count from when IO_BANK0 comes out of reset, and the enables
    /// are clear then.
    ///
    /// Section 2.14.3, table 202: a set bit of RESET "means the peripheral is
    /// in reset". Table 203: IO_BANK0 is bit 5. Tables 288 and 292 give the
    /// registers after reset.
    #[test]
    fn the_interrupts_come_out_of_reset_with_no_edge_and_none_enabled() {
        let (mut chip, host) = chip();
        chip.write(INTE1, Size::Word, GPIO15).unwrap();
        drive(&mut chip, host, Drive::Low);
        chip.write(RESET_SET, Size::Word, 1 << 5).unwrap();
        drive(&mut chip, host, Drive::High);
        release(&mut chip, "IO_BANK0");
        assert_eq!(read(&mut chip, INTR1) & GPIO15, LEVEL_HIGH);
        assert_eq!(read(&mut chip, INTE1), 0);
        drive(&mut chip, host, Drive::Low);
        assert_eq!(read(&mut chip, INTR1) & GPIO15, EDGE_LOW | LEVEL_LOW);
    }

    /// The interrupts of a pad whose input is disabled fault.
    ///
    /// Table 346: IE, bit 6 of a pad's control, is "Input enable". What the
    /// pin's level is to the interrupts without it, the datasheet does not say.
    #[test]
    fn the_interrupts_of_a_pad_with_its_input_disabled_are_not_modelled() {
        let (mut chip, _) = chip();
        chip.write(GPIO15_PAD, Size::Word, 0x16).unwrap();
        let disabled = "a read of INTR for a pad with its input disabled";
        assert_eq!(chip.read(INTR1, Size::Word), Err(unmodelled(disabled)));
        assert_eq!(chip.read(INTR3, Size::Word), Ok(0x0011_1111));
        chip.write(INTE1, Size::Word, EDGE_LOW).unwrap();
        let enabled = "an interrupt of a pad with its input disabled";
        assert_eq!(chip.read(INTS1, Size::Word), Err(unmodelled(enabled)));
    }

    /// An interrupt enabled on a pin that floats with something connected to it
    /// is a finding.
    ///
    /// A floating input is noise on hardware, and so are its edges.
    #[test]
    fn an_interrupt_of_a_floating_pin_that_something_is_connected_to_is_a_finding() {
        let (mut chip, host) = chip();
        chip.write(GPIO15_PAD, Size::Word, 0x52).unwrap();
        drive(&mut chip, host, Drive::HighZ);
        let written = chip.write(INTE1, Size::Word, EDGE_LOW);
        let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, .. }, .. }) =
            written
        else {
            panic!("no finding");
        };
        assert_eq!(kind, FindingKind::FloatingInput);
        assert_eq!((net.as_deref(), by), (Some("HOST"), "IO_BANK0's interrupts"));
    }
}
