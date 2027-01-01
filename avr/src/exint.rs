//! The external interrupts INT0 to INT7 and the pin change interrupts.
//!
//! The pin change interrupts come in groups of up to eight, PCINT0 to PCINT31,
//! of which a device has some. The ATmega328P has INT0 and INT1 and three
//! groups (DS40002061B section 13), the ATmega32U4 INT0 to INT3, INT6 and one
//! group (Atmel-7766J chapter 11). The sense control of INT0 to INT3 is in
//! EICRA, and of INT4 to INT7 in EICRB, two bits each, as INTn's bit in EIMSK
//! and EIFR is bit n.
//!
//! The ATtiny24A, 44A and 84A have the masks of both kinds of interrupt in
//! GIMSK and their flags in GIFR, and no EICRA: MCUCR has the sense control of
//! INT0, of which the system registers tell the model with [`sense`]
//! (DS40002269A section 9.3). The ATtiny25, 45 and 85 have them too, with one
//! group of pin change interrupts, whose mask is PCMSK (doc2586Q section 9.3).
//! The ATtiny2313A and 4313 have INT1 there too and three groups, of eight,
//! three and seven pins (doc8246B section 9.3). The ATtiny1634 has three
//! without INT1, of eight, four and six (doc8303H section 9.3). The ATtiny20
//! and 40 have two and three, without INT1, and the bits of GIMSK and GIFR in
//! places of their own, [`General`] (doc8235F and doc8263B, section 9.3). The
//! ATtiny48 and 88 have a fourth group, of four pins, and otherwise the
//! ATmega328P's registers (doc8008H section 9.3).
//!
//! The ATtiny261A, 461A and 861A have less of it (doc8197C section 9.3): one
//! sense control for INT0 and INT1, and two PCMSKx whose pins share one vector
//! and one flag, PCIF. PCIE0 enables PCINT8 to PCINT11, and PCIE1 the others.
//! The model has these as three groups with a flag each, of which PCIF shows
//! any: a pin that its PCIEx does not enable sets PCIF, but does not raise the
//! interrupt that the other PCIEx enables. PCMSK1 has the pins of XTAL1 and
//! XTAL2 set from reset. While the clock is on them, reading PCIF is a finding
//! and setting PCIE1 a fault, until the program clears them.
//!
//! Each pin is read through the same synchroniser as PINx: what a PINx read
//! in cycle k sees, the interrupt logic sees at edge k. From there:
//! - A change on a pin enabled in PCMSKx raises PCIFx two edges later, as in
//!   Figure 13-1 of section 13.1. PCICR does not matter for the flag, only for
//!   the interrupt.
//! - INTn in low-level mode requests their interrupt for as long as the
//!   synchronised level is low. INTFn reads as 0 then (section 13.2.3). Like a
//!   flag, the request follows the level from the edge after the
//!   synchroniser's, when it starts and when it ends.
//!
//! The logic clocked at an edge sees the registers as they were before it,
//! so a write takes effect for the edge after the one it is made at.
//!
//! The datasheet describes INTFn as a flag that an edge of the selected kind
//! sets. Microchip's simulator core for the ATmega168P behaves the same as
//! long as the sense mode stays put, but it keeps two records instead: that
//! the pin rose, and that it fell. Every edge sets its record one edge after
//! the synchroniser, whatever the mode, and INTFn shows the record the mode
//! selects: both for any change, none for low level. Clearing INTFn, by
//! writing 1 to it or by entering its handler, clears both. So after a
//! change of mode INTFn can show an edge from before it: with the pin
//! risen since INTFn was last cleared, switching to rising sets it, and so
//! does switching back to rising from falling. The model follows the core,
//! with the timing measured on it:
//! - a read sees a new mode from the second edge after the write
//! - the low-level request sees it from the edge after the write
//! - entering a handler clears what was raised before that edge, but not what
//!   is raised at it, while a write of 1 clears both
//!
//! In the sleep modes that stop clkI/O the pins go on requesting interrupts,
//! as levels, pin changes and most edges are "detected asynchronously"
//! (DS40002061B chapter 13). The rest, the edges of INT4 to INT7, and of
//! INT0 and INT1 on the ATmega168P, need clkI/O. The logic then sees such a
//! pin again as clkI/O starts, and a level that differs from before is an
//! edge.
//!
//! DS40002061B sections 10.4 and 10.5 have only an "external level interrupt
//! on INT0 or INT1" wake the ATmega328P from ADC noise reduction and
//! power-down mode. Its chapter 13 has the edges detected asynchronously, and
//! table 10-1 has INT1 and INT0 wake it without a note that limits them, as
//! the ATmega168P's has. The model follows those.
//!
//! The modes that stop the main clock also clamp the pins' inputs to ground
//! (DS40002061B section 14.2.5, which leaves out extended standby mode, but
//! section 10.8 has that "identical to Power-save"), but for a pin with an
//! interrupt that is enabled, by its bit in EIMSK or by those in PCMSKx and
//! PCICR. A clamped INTn pin that was high makes an edge, and another as the
//! chip wakes: "the corresponding External Interrupt Flag will be set when
//! resuming". The datasheets say so of INTn alone. An ATmega2560 on an Elegoo
//! Mega 2560 board (`tests/firmware/sleep.c`) sets no PCIFx for a high pin in
//! PCMSKx whose group PCICR does not enable, so the pin change logic holds the
//! level that a clamped pin had. No other model sees its pins in those modes.
//!
//! An enabled pin change interrupt keeps the digital input of its pin on, which
//! DIDRn disables otherwise, and an external interrupt enabled on a disabled
//! input is a fault: see [`crate::didr`].
//!
//! INTF0 triggers the ADC, and on the ATtiny25, 45 and 85 PCIF does too
//! (doc2586Q table 17-6).
// TODO: confirm the timing and the records of INTn on hardware, and measure
// whether a pin that changes while clamped sets PCIFx.

use std::iter;
use std::ops::Bound;

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, InputId, Level, NetId, Nets};
use microsim_core::{Finding, PeripheralFault};

use crate::adc::Trigger;
use crate::gpio::sample_time;
use crate::layout::{Layout, ModelledRegister};
use crate::sleep::{self, Mode};
use crate::timer::{changed_since, edge_seeing};
use crate::{didr, ulp_erratum};

// Data-space addresses on the ATmega328P.
pub const PCIFR: u16 = 0x3B;
pub const EIFR: u16 = 0x3C;
pub const EIMSK: u16 = 0x3D;
pub const PCICR: u16 = 0x68;
pub const EICRA: u16 = 0x69;
pub const PCMSK0: u16 = 0x6B;
pub const PCMSK1: u16 = 0x6C;
pub const PCMSK2: u16 = 0x6D;
/// Where the ATmega32U4 has EICRB. The ATmega328P has none, and nothing at
/// this address.
pub const EICRB: u16 = 0x6A;
/// The mask of the fourth group. The ATtiny88 has it at 0x6A, where the
/// ATmega32U4 has EICRB, so that the model knows it by an address at which
/// neither has anything.
pub const PCMSK3: u16 = 0x73;

// Where DS40002269A chapter 22 has the ATtiny84A's. The ATmega328P has nothing
// at these addresses.
pub const GIFR: u16 = 0x5A;
pub const GIMSK: u16 = 0x5B;

/// INT0's bit in GIMSK and GIFR, DS40002269A sections 9.3.2 and 9.3.3. INT1's
/// is above it, doc8246B sections 9.3.2 and 9.3.3.
const GENERAL_INT0: u8 = 6;
/// The bits of PCIEx in GIMSK and of PCIFx in GIFR by group, on a chip with
/// one group of pin change interrupts (doc2586Q sections 9.3.2 and 9.3.3), two
/// (DS40002269A sections 9.3.2 and 9.3.3) and three (doc8246B sections 9.3.2
/// and 9.3.3). No chip has GIMSK and four.
const GENERAL_PCINT: [[u8; GROUPS]; GROUPS] =
    [[1 << 5, 0, 0, 0], [1 << 4, 1 << 5, 0, 0], [1 << 5, 1 << 3, 1 << 4, 0], [0; GROUPS]];

/// Those of the ATtiny1634, with three groups and no INT1 (doc8303H sections
/// 9.3.2 and 9.3.3).
const GENERAL_PCINT_1634: [u8; GROUPS] = [1 << 3, 1 << 4, 1 << 5, 0];

/// The PCIEx of the ATtiny261A's groups in GIMSK, and their one PCIF in GIFR
/// (doc8197C sections 9.3.2 and 9.3.3).
const JOINED_PCIE: [u8; GROUPS] = [1 << 5, 1 << 4, 1 << 5, 0];
const JOINED_PCIF: [u8; GROUPS] = [1 << 5, 1 << 5, 1 << 5, 0];
/// What its PCMSKx reset to, by group (sections 9.3.4 and 9.3.5).
const JOINED_PCMSK: [u8; GROUPS] = [0xC8, 0x0F, 0xF0, 0];

/// Where GIMSK has the enable bits, and GIFR the flags.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct General {
    /// The number of INT0's and INTF0's bit. INT1's and INTF1's are above
    /// them.
    pub int0: u8,
    /// PCIEx and PCIFx by group, a mask each.
    pub pcie: [u8; GROUPS],
    pub pcif: [u8; GROUPS],
}

impl General {
    /// The bits on a chip with the interrupts `vectors`, where its description
    /// does not name them.
    pub fn of(vectors: &Vectors) -> General {
        if vectors.is_joined() {
            return General { int0: GENERAL_INT0, pcie: JOINED_PCIE, pcif: JOINED_PCIF };
        }
        let groups = vectors.pcint.iter().flatten().count();
        let bits = if groups == 3 && vectors.int[1].is_none() {
            GENERAL_PCINT_1634
        } else {
            GENERAL_PCINT[groups.saturating_sub(1)]
        };
        General { int0: GENERAL_INT0, pcie: bits, pcif: bits }
    }
}

/// What the system registers tell the model as the program writes the sense
/// control of INT0, and of INT1 above it, to MCUCR.
pub fn sense(isc: u8) -> Signal {
    Signal { number: 0, data: [isc.into(), 0] }
}

/// INT0 to INT7.
pub const INTS: usize = 8;
/// The groups of pin change interrupts, eight pins each.
pub const GROUPS: usize = 4;

/// The registers the model implements for a device with the interrupts
/// `vectors` gives: EICRB only for INT4 to INT7, and PCICR, PCIFR and a
/// PCMSKx for each group only where there are groups. With `general`, GIMSK and
/// GIFR in place of all but the PCMSKx. With `has_pcmsk`, PCMSK in place of
/// PCMSK0, on a chip with one group.
pub fn registers(vectors: &Vectors, general: bool, has_pcmsk: bool) -> Vec<ModelledRegister> {
    let register = |name, address| ModelledRegister { name, bytes: address, reset: Some(0) };
    let mut registers = if general {
        vec![register("GIMSK", &[GIMSK]), register("GIFR", &[GIFR])]
    } else {
        vec![register("EICRA", &[EICRA]), register("EIMSK", &[EIMSK]), register("EIFR", &[EIFR])]
    };
    if !general && vectors.int[4..].iter().any(Option::is_some) {
        registers.push(register("EICRB", &[EICRB]));
    }
    if !general && vectors.pcint.iter().any(Option::is_some) {
        registers.push(register("PCICR", &[PCICR]));
        registers.push(register("PCIFR", &[PCIFR]));
    }
    if vectors.is_joined() {
        let reset = |group: usize| Some(JOINED_PCMSK[group].into());
        registers.push(ModelledRegister { reset: reset(0), ..register("PCMSK0", &[PCMSK0]) });
        let reset = Some((JOINED_PCMSK[1] | JOINED_PCMSK[2]).into());
        registers.push(ModelledRegister { reset, ..register("PCMSK1", &[PCMSK1]) });
        return registers;
    }
    let first = if has_pcmsk { "PCMSK" } else { "PCMSK0" };
    let pcmsk =
        [(first, &[PCMSK0]), ("PCMSK1", &[PCMSK1]), ("PCMSK2", &[PCMSK2]), ("PCMSK3", &[PCMSK3])];
    for (group, (name, address)) in pcmsk.into_iter().enumerate() {
        if vectors.pcint[group].is_some() {
            registers.push(register(name, address));
        }
    }
    registers
}

/// The interrupt vector numbers on a device: of INTn by n, and of each group
/// of pin change interrupts, where the device has them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    pub int: [Option<u32>; INTS],
    pub pcint: [Option<u32>; GROUPS],
}

impl Vectors {
    /// Whether the groups of pin change interrupts have one vector and one
    /// flag, as on the ATtiny261A: PCINT0 to PCINT7, then PCINT8 to PCINT11 and
    /// PCINT12 to PCINT15, which share PCMSK1. INT0 and INT1 have one sense
    /// control then.
    pub fn is_joined(&self) -> bool {
        self.pcint[0].is_some() && self.pcint[0] == self.pcint[1]
    }
}

impl Default for Vectors {
    /// The vectors on the ATmega328P.
    fn default() -> Self {
        let mut int = [None; INTS];
        (int[0], int[1]) = (Some(1), Some(2));
        Vectors { int, pcint: [Some(3), Some(4), Some(5), None] }
    }
}

/// The nets of the pins: of INTn by n, which every INTn that has a vector
/// needs, and of PCINT0 to PCINT31 by group and bit, where the device has
/// them.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub int: [Option<InputId>; INTS],
    pub pcint: [[Option<InputId>; 8]; GROUPS],
    /// The inputs of XTAL1 and XTAL2, where they are port pins too and carry
    /// the clock that the chip runs from.
    pub clock: [Option<InputId>; 2],
    /// The net that is high while each does, on a chip that changes its clock
    /// while it runs. On another they always do.
    pub clocked: [Option<NetId>; 2],
}

/// The records of INTn: the pin rose, the pin fell.
const ROSE: u8 = 1 << 0;
const FELL: u8 = 1 << 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Flag {
    /// A record of INTn: [`ROSE`] or [`FELL`].
    Int(usize, u8),
    Pcint(usize),
}

/// A flag that triggers the ADC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    Intf0,
    /// The flag of the first group of pin change interrupts.
    Pcif0,
}

/// What INTF0 and PCIF are wired to as triggers of the ADC, where they are.
#[derive(Clone, Copy, Debug, Default)]
pub struct Triggers {
    pub intf0: Option<Trigger>,
    pub pcif0: Option<Trigger>,
}

/// When a flag or record that is set was raised.
#[derive(Clone, Copy, Debug, Default)]
struct Raised {
    /// The edge that set it, from which it requests its interrupt.
    first: u64,
    /// The last edge that raised it again, while it was set.
    last: u64,
}

#[derive(Clone)]
pub struct Exint {
    pins: Pins,
    /// The inputs whose changes the logic follows, each once: on the
    /// ATmega328P, INT0 and INT1 are also PCINT18 and PCINT19. See
    /// [`Exint::pins_follow`].
    inputs: Vec<InputId>,
    /// The INTn the device has, by n.
    ints: Vec<usize>,
    /// The groups the device has.
    groups: Vec<usize>,
    /// The bits of EIMSK and EIFR that are INTn the device has, of EICRA and
    /// EICRB, as `eicr` holds them, that are their sense control, and of
    /// PCICR and PCIFR that are its groups.
    eimsk_mask: u8,
    eicr_mask: u16,
    pcicr_mask: u8,
    /// Where GIMSK and GIFR have their bits, on a chip that has them.
    general: General,
    /// The bits of each PCMSKx that are pins of the device. The others are
    /// reserved.
    pcmsk_mask: [u8; GROUPS],
    /// The bits of each PCMSKx that are XTAL1's, and those that are XTAL2's.
    clocked: [[u8; GROUPS]; 2],
    /// Kept between uses to avoid allocating.
    edges: Vec<u64>,
    /// EICRA, and EICRB above it.
    eicr: u16,
    /// `eicr` before its last write, and the edge of that write.
    eicr_before: u16,
    eicr_from: u64,
    eimsk: u8,
    /// The records of INTn, by n, which INTFn shows as the mode selects.
    records: [u8; INTS],
    pcicr: u8,
    pcifr: u8,
    pcmsk: [u8; GROUPS],
    /// When each record and flag was raised, while it is set.
    record_raised: [[Raised; 2]; INTS],
    pcint_raised: [Raised; GROUPS],
    /// Flags on their way, with the edge at which they are raised.
    pending: Vec<(u64, Flag)>,
    /// The synchronised level of each pin, as of the edge `done`.
    int_level: [bool; INTS],
    pcint_level: [u8; GROUPS],
    /// The edge at which each INTn pin's synchronised level last changed.
    int_changed_at: [u64; INTS],
    /// The last edge the logic has run for.
    done: u64,
    layout: Layout,
    vectors: Vectors,
    /// The INTn, a bit each, whose edges only a running clkI/O detects.
    synchronous: u8,
    /// Whether a sleep mode has stopped clkI/O.
    io_stopped: bool,
    /// Whether a sleep mode clamps the inputs that no interrupt needs.
    clamping: bool,
    /// The flags that trigger the ADC, with what each is wired to and whether
    /// it drives its net high.
    triggers: Vec<(Source, Trigger, bool)>,
}

/// The records a sense mode selects: none for low level (0), both for any
/// change (1), [`FELL`] for falling (2) and [`ROSE`] for rising (3).
fn selected(mode: u8) -> u8 {
    match mode {
        1 => ROSE | FELL,
        2 => FELL,
        3 => ROSE,
        _ => 0,
    }
}

/// `groups`, as PCICR and PCIFR have them, as GIMSK and GIFR do, which have
/// each in its bit of `bits`.
fn general(groups: u8, bits: [u8; GROUPS]) -> u8 {
    let set = (0..GROUPS).filter(|group| groups & 1 << group != 0);
    set.fold(0, |value, group| value | bits[group])
}

/// The groups whose bits in `bits` `value`, of GIMSK or GIFR, has set, as PCICR
/// and PCIFR have them.
fn of_general(value: u8, bits: [u8; GROUPS]) -> u8 {
    let set = (0..GROUPS).filter(|&group| value & bits[group] != 0);
    set.fold(0, |groups, group| groups | 1 << group)
}

impl Exint {
    /// The external interrupts with their registers and vectors where a
    /// device has them.
    ///
    /// Panics if an INTn with a vector has no pin.
    pub fn placed(mut pins: Pins, layout: Layout, vectors: Vectors) -> Self {
        let ints: Vec<usize> = (0..INTS).filter(|&n| vectors.int[n].is_some()).collect();
        let groups: Vec<usize> = (0..GROUPS).filter(|&g| vectors.pcint[g].is_some()).collect();
        for &n in &ints {
            assert!(pins.int[n].is_some(), "INT{n} has a vector, but no pin");
        }
        let eimsk_mask = ints.iter().fold(0, |mask, &n| mask | 1 << n);
        let eicr_mask = ints.iter().fold(0, |mask, &n| mask | 3 << (2 * n));
        let pcicr_mask = groups.iter().fold(0, |mask, &group| mask | 1 << group);
        let pcmsk_mask = std::array::from_fn(|group| {
            let bits = pins.pcint[group].iter().enumerate().filter(|(_, net)| net.is_some());
            bits.fold(0, |mask, (bit, _)| mask | 1 << bit)
        });
        let joined = vectors.is_joined();
        let clocked = pins.clock.map(|clock| {
            pins.pcint.map(|inputs| {
                let is_clock = |input: Option<InputId>| input.is_some() && input == clock;
                let bits = inputs.iter().enumerate().filter(|&(_, &input)| is_clock(input));
                bits.fold(0, |mask, (bit, _)| mask | 1 << bit)
            })
        });
        if joined {
            // PCMSK1 has them set from reset. The logic does not look at them,
            // and says so if the program asks for what it would have made of
            // them.
            let pcint = pins.pcint.as_flattened_mut().iter_mut();
            pcint.filter(|input| pins.clock.contains(input)).for_each(|input| *input = None);
        }
        let mut exint = Exint {
            pins,
            inputs: Vec::new(),
            ints,
            groups,
            eimsk_mask,
            eicr_mask,
            pcicr_mask,
            general: General::of(&vectors),
            pcmsk_mask,
            clocked,
            edges: Vec::new(),
            eicr: 0,
            eicr_before: 0,
            eicr_from: 0,
            eimsk: 0,
            records: [0; INTS],
            pcicr: 0,
            pcifr: 0,
            pcmsk: if joined { JOINED_PCMSK } else { [0; GROUPS] },
            record_raised: [[Raised::default(); 2]; INTS],
            pcint_raised: [Raised::default(); GROUPS],
            pending: Vec::new(),
            int_level: [false; INTS],
            pcint_level: [0; GROUPS],
            int_changed_at: [0; INTS],
            done: 0,
            layout,
            vectors,
            synchronous: 0,
            io_stopped: false,
            clamping: false,
            triggers: Vec::new(),
        };
        exint.pins_follow();
        exint
    }

    /// Work out the inputs whose changes the logic follows: those of the INTn,
    /// whose records do not depend on EIMSK, and the pins that PCMSKx has set.
    ///
    /// The others cannot set a flag. One may carry a clock, such as XTAL1,
    /// whose every edge the logic would otherwise look at.
    fn pins_follow(&mut self) {
        let mut inputs: Vec<InputId> =
            self.ints.iter().filter_map(|&int| self.pins.int[int]).collect();
        for &group in &self.groups {
            let set = (0..8).filter(|bit| self.pcmsk[group] & 1 << bit != 0);
            inputs.extend(set.filter_map(|bit| self.pins.pcint[group][bit]));
        }
        inputs.sort_unstable();
        inputs.dedup();
        self.inputs = inputs;
    }

    /// Whether PCMSKx has a pin set of one of `groups` that carries the clock
    /// that the chip runs from.
    fn is_clock_selected(&self, groups: u8, nets: &Nets) -> bool {
        let is_clocked = |net: Option<NetId>| net.is_none_or(|net| nets.level(net) == Level::High);
        let clocked = self.clocked.iter().zip(self.pins.clocked);
        clocked.filter(|&(_, net)| is_clocked(net)).any(|(bits, _)| {
            let mut groups = (0..GROUPS).filter(|group| groups & 1 << group != 0);
            groups.any(|group| self.pcmsk[group] & bits[group] != 0)
        })
    }

    /// Fault if a pin change interrupt is enabled for a pin that carries the
    /// clock that the chip runs from.
    fn check_clock(&self, cx: &mut BusCx) {
        if self.is_clock_selected(self.pcicr, cx.nets) {
            // The synchroniser would sample the clock with itself.
            cx.fault(PeripheralFault::Undefined {
                what: "a pin change interrupt on the clock that the chip runs from (PCMSK)",
            });
        }
    }

    /// Report those of `inputs` whose level is not known. The logic looks at a
    /// pin as it changes, and such a one, as a pin of a crystal, may never do
    /// so.
    fn check_levels(inputs: impl Iterator<Item = InputId>, cx: &mut BusCx) {
        for input in inputs {
            if cx.nets.reading_at(input, cx.time()) == Level::Unknown {
                let net = cx.nets.input_net(input);
                cx.report(Finding::unknown_input(net, cx.time(), "an external interrupt"));
            }
        }
    }

    /// A clock source has taken XTAL1 or XTAL2, or let them go.
    fn clock_changed(&self, cx: &mut BusCx) {
        self.check_clock(cx);
        let clock = self.pins.clock.into_iter().zip(self.pins.clocked);
        let is_high = |net: Option<NetId>| net.is_some_and(|net| cx.nets.level(net) == Level::High);
        let on: Vec<_> = clock.filter(|&(_, net)| is_high(net)).map(|(input, _)| input).collect();
        let clocked: Vec<_> = self.enabled().filter(|&input| on.contains(&Some(input))).collect();
        Self::check_levels(clocked.into_iter(), cx);
    }

    /// Take the pins that PCMSKx has set from reset as they are, which is no
    /// change of them.
    fn start(&mut self, cx: &BusCx) {
        for index in 0..self.groups.len() {
            let group = self.groups[index];
            if self.pcmsk[group] != 0 {
                self.pcint_level[group] = self.sampled(group, cx.cycle.max(self.done), cx);
            }
        }
    }

    /// Set PCMSKx of `group` to `mask`, once the logic has run up to now. A pin
    /// that is set from now on starts from the level that the synchroniser has
    /// of it.
    fn pcmsk_write(&mut self, group: usize, mask: u8, cx: &BusCx) {
        self.pcmsk[group] = mask & self.pcmsk_mask[group];
        self.pins_follow();
        self.pcint_level[group] = self.sampled(group, self.done, cx);
    }

    /// What the synchroniser has of the pins of `group` at `edge`.
    fn sampled(&self, group: usize, edge: u64, cx: &BusCx) -> u8 {
        let time = sample_time(cx.clock, edge);
        let high = |input: InputId| cx.nets.reading_at(input, time) == Level::High;
        let pins = self.pins.pcint[group].into_iter().enumerate();
        let set = pins.filter(|&(_, input)| input.is_some_and(high));
        set.fold(0, |level, (bit, _)| level | 1 << bit)
    }

    /// The sense control of INTn as a part of the logic sees it in `cycle`,
    /// which sees a write `delay` edges late: 0 for low level, 1 to 3 for
    /// an edge.
    fn mode(&self, int: usize, cycle: u64, delay: u64) -> u8 {
        let eicr = if cycle >= self.eicr_from + delay { self.eicr } else { self.eicr_before };
        (eicr >> (2 * int) & 3) as u8
    }

    /// INTFn as a read in `cycle` sees it, from the records raised by then.
    fn intf(&self, int: usize, cycle: u64) -> bool {
        let raised = |record: usize| self.record_raised[int][record].first <= cycle;
        let records = (0..2)
            .filter(|&record| self.records[int] & 1 << record != 0 && raised(record))
            .fold(0, |records, record| records | 1 << record);
        records & selected(self.mode(int, cycle, 2)) != 0
    }

    fn eifr(&self, cycle: u64) -> u8 {
        let set = self.ints.iter().filter(|&&int| self.intf(int, cycle));
        set.fold(0, |eifr, int| eifr | 1 << int)
    }

    /// Run the logic for every edge up to `to`, and raise the flags due by
    /// then.
    fn catch_up(&mut self, to: u64, cx: &mut BusCx) {
        if to > self.done {
            // Only the edge after the last one run, which sees any register
            // written then, and the edges at which a pin's synchronised
            // level changes can do anything.
            let [since, until] = [self.done, to].map(|edge| sample_time(cx.clock, edge));
            let window = (Bound::Excluded(since), Bound::Included(until));
            let mut edges = std::mem::take(&mut self.edges);
            edges.push(self.done + 1);
            for &input in &self.inputs {
                let changes = cx.nets.reading_changes_in(input, window);
                edges.extend(changes.map(|change| edge_seeing(cx.clock, change.time)));
            }
            edges.sort_unstable();
            edges.dedup();
            let done = self.done;
            for &edge in edges.iter().filter(|&&edge| edge > done && edge <= to) {
                self.run(edge, cx);
            }
            edges.clear();
            self.edges = edges;
            self.done = to;
        }
        self.raise(to);
        self.triggers_drive(to, cx);
    }

    /// Whether `source` is set at `cycle`.
    fn is_set(&self, source: Source, cycle: u64) -> bool {
        match source {
            Source::Intf0 => self.intf(0, cycle),
            Source::Pcif0 => self.pcifr & 1 != 0,
        }
    }

    /// Drive the ADC's triggers as their flags are at `cycle`.
    fn triggers_drive(&mut self, cycle: u64, cx: &mut BusCx) {
        for index in 0..self.triggers.len() {
            let (source, trigger, driven) = self.triggers[index];
            let set = self.is_set(source, cycle);
            if set != driven {
                cx.drive(trigger.driver, if set { Drive::High } else { Drive::Low });
                self.triggers[index].2 = set;
            }
        }
    }

    /// The pins at whose next change a flag that the ADC follows can rise: it
    /// is clear, and INT0 senses an edge or PCMSK has the pin set.
    fn awaited(&self, cycle: u64, cx: &BusCx) -> Vec<InputId> {
        let followed = self.triggers.iter().find(|&&(source, trigger, _)| {
            cx.nets.level(trigger.selected) == Level::High && !self.is_set(source, cycle)
        });
        match followed {
            Some((Source::Intf0, ..)) if self.mode(0, cycle, 2) != 0 => {
                self.pins.int[0].into_iter().collect()
            }
            Some((Source::Pcif0, ..)) => {
                let pins = self.pins.pcint[0].into_iter().enumerate();
                pins.filter(|(bit, _)| self.pcmsk[0] & 1 << bit != 0)
                    .filter_map(|(_, pin)| pin)
                    .collect()
            }
            _ => Vec::new(),
        }
    }

    /// The logic at one edge.
    fn run(&mut self, edge: u64, cx: &mut BusCx) {
        let time = sample_time(cx.clock, edge);
        let unclamped: Option<Vec<InputId>> = self.clamping.then(|| self.enabled().collect());
        let clamped = |input: InputId| unclamped.as_ref().is_some_and(|on| !on.contains(&input));
        let mut high = |input: InputId, matters: bool| {
            if clamped(input) {
                return false;
            }
            let net = cx.nets.input_net(input);
            match cx.nets.reading_at(input, time) {
                Level::High => true,
                Level::Floating if matters && cx.nets.is_shared(net) => {
                    cx.report(Finding::floating_input(net, time, "an external interrupt"));
                    false
                }
                Level::Unknown | Level::Conflict if matters => {
                    cx.report(Finding::unknown_input(net, time, "an external interrupt"));
                    false
                }
                _ => false,
            }
        };

        for &int in &self.ints {
            let input = self.pins.int[int].expect("an INTn with a vector has a pin");
            // Without clkI/O, such a pin has only its level, for low level
            // mode.
            let unclocked = self.io_stopped && self.synchronous & 1 << int != 0;
            if unclocked && ((self.eicr >> (2 * int)) & 3 != 0 || clamped(input)) {
                continue;
            }
            let level = high(input, self.eimsk & 1 << int != 0);
            if level != self.int_level[int] {
                self.int_level[int] = level;
                self.int_changed_at[int] = edge;
                self.pending.push((edge + 1, Flag::Int(int, if level { ROSE } else { FELL })));
            }
        }

        let mut changed = Vec::new();
        for &group in &self.groups {
            let mut level = 0;
            for (bit, input) in self.pins.pcint[group].into_iter().enumerate() {
                let Some(input) = input else { continue };
                let matters = self.pcicr & 1 << group != 0 && self.pcmsk[group] & 1 << bit != 0;
                if clamped(input) {
                    level |= self.pcint_level[group] & 1 << bit;
                } else if high(input, matters) {
                    level |= 1 << bit;
                }
                if matters && (level ^ self.pcint_level[group]) & 1 << bit != 0 {
                    changed.push(input);
                }
            }
            if (level ^ self.pcint_level[group]) & self.pcmsk[group] != 0 {
                self.pending.push((edge + 2, Flag::Pcint(group)));
            }
            self.pcint_level[group] = level;
        }
        for input in changed {
            ulp_erratum::check(cx.nets.input_net(input), cx);
        }
    }

    /// Raise the flags due at or before `edge`.
    fn raise(&mut self, edge: u64) {
        let mut pending = std::mem::take(&mut self.pending);
        pending.sort_by_key(|&(at, _)| at);
        pending.retain(|&(at, flag)| {
            if at > edge {
                return true;
            }
            let (flags, bit, raised) = match flag {
                Flag::Int(int, record) => {
                    let index = record.trailing_zeros() as usize;
                    (&mut self.records[int], index, &mut self.record_raised[int][index])
                }
                Flag::Pcint(group) => (&mut self.pcifr, group, &mut self.pcint_raised[group]),
            };
            if *flags & 1 << bit == 0 {
                *flags |= 1 << bit;
                raised.first = at;
            }
            raised.last = at;
            false
        });
        self.pending = pending;
    }

    /// Read the register at `addr` during `cx.cycle`.
    pub fn read(&mut self, addr: u16, cx: &mut BusCx) -> u8 {
        self.catch_up(cx.cycle, cx);
        match self.layout.model(addr) {
            EICRA => self.eicr as u8,
            EICRB => (self.eicr >> 8) as u8,
            EIMSK => self.eimsk,
            EIFR => self.eifr(cx.cycle),
            PCICR => self.pcicr,
            PCIFR => self.pcifr,
            GIMSK => self.eimsk << self.general.int0 | general(self.pcicr, self.general.pcie),
            GIFR => {
                if self.vectors.is_joined() && self.is_clock_selected(self.pcicr_mask, cx.nets) {
                    let by = "PCIF (GIFR) with a pin of the chip's clock selected (PCMSK1)";
                    cx.report(Finding::undefined_register(cx.time(), by));
                }
                self.eifr(cx.cycle) << self.general.int0 | general(self.pcifr, self.general.pcif)
            }
            PCMSK0 => self.pcmsk[0],
            PCMSK1 if self.vectors.is_joined() => self.pcmsk[1] | self.pcmsk[2],
            PCMSK1 => self.pcmsk[1],
            PCMSK2 => self.pcmsk[2],
            PCMSK3 => self.pcmsk[3],
            _ => unreachable!("not an external interrupt register: {addr:#x}"),
        }
    }

    /// Write a register. The logic sees the new value from the edge after
    /// `cx.cycle`. Reserved bits are read-only zeros.
    pub fn write(&mut self, addr: u16, value: u8, cx: &mut BusCx) {
        self.catch_up(cx.cycle, cx);
        let before: Vec<InputId> = self.enabled().collect();
        match self.layout.model(addr) {
            EICRA => self.eicr_write(self.eicr & 0xFF00 | u16::from(value), cx.cycle),
            EICRB => self.eicr_write(self.eicr & 0x00FF | u16::from(value) << 8, cx.cycle),
            EIMSK => self.eimsk = value & self.eimsk_mask,
            EIFR => self.eifr_clear(value),
            GIMSK => {
                self.eimsk = value >> self.general.int0 & self.eimsk_mask;
                self.pcicr = of_general(value, self.general.pcie) & self.pcicr_mask;
            }
            GIFR => {
                self.eifr_clear(value >> self.general.int0);
                self.pcifr &= !of_general(value, self.general.pcif);
            }
            PCICR => self.pcicr = value & self.pcicr_mask,
            PCIFR => self.pcifr &= !value,
            PCMSK0 => self.pcmsk_write(0, value, cx),
            PCMSK1 => {
                self.pcmsk_write(1, value, cx);
                if self.vectors.is_joined() {
                    self.pcmsk_write(2, value, cx);
                }
            }
            PCMSK2 => self.pcmsk_write(2, value, cx),
            PCMSK3 => self.pcmsk_write(3, value, cx),
            _ => unreachable!("not an external interrupt register: {addr:#x}"),
        }
        self.triggers_drive(cx.cycle, cx);
        self.check_clock(cx);
        Self::check_levels(self.enabled().filter(|input| !before.contains(input)), cx);
    }

    /// Clear the flags INTFn whose bits `value` has set, as EIFR has them.
    /// Flags are cleared by writing 1 to them, and with INTFn its records,
    /// whether it shows them or not.
    fn eifr_clear(&mut self, value: u8) {
        for int in (0..INTS).filter(|&int| value & self.eimsk_mask & 1 << int != 0) {
            self.records[int] = 0;
        }
    }

    /// Write EICRA and EICRB, as `eicr` holds them, at `cycle`.
    fn eicr_write(&mut self, eicr: u16, cycle: u64) {
        self.eicr_before = self.eicr;
        self.eicr = eicr & self.eicr_mask;
        self.eicr_from = cycle;
    }

    /// SBI or CBI on a register. On EIFR, PCIFR and GIFR only setting a bit
    /// does anything: it clears that flag alone.
    pub fn bit_write(&mut self, addr: u16, bit: u8, value: bool, cx: &mut BusCx) {
        match self.layout.model(addr) {
            EIFR | PCIFR | GIFR => self.write(addr, if value { 1 << bit } else { 0 }, cx),
            _ => {
                let old = self.read(addr, cx);
                self.write(addr, if value { old | 1 << bit } else { old & !(1 << bit) }, cx);
            }
        }
    }

    /// Interrupt requests visible to the CPU at the instruction boundary at
    /// `cycle`, as a bit mask of vector numbers. As for the timers, a flag
    /// raised at one clock edge requests its interrupt from the next edge
    /// on, and so does a low level.
    pub fn interrupts(&self, cycle: u64) -> u64 {
        let mut vectors = 0;
        for &int in self.ints.iter().filter(|&&int| self.eimsk & 1 << int != 0) {
            let requested = if self.mode(int, cycle, 1) == 0 {
                // The level at the edge before `cycle`.
                let changed = self.int_changed_at[int] < cycle;
                let high = if changed { self.int_level[int] } else { !self.int_level[int] };
                !high
            } else {
                cycle > 0 && self.intf(int, cycle - 1)
            };
            if let (true, Some(vector)) = (requested, self.vectors.int[int]) {
                vectors |= 1 << vector;
            }
        }
        for &group in &self.groups {
            let set = self.pcicr & self.pcifr & 1 << group != 0;
            if let (true, Some(vector)) = (set, self.vectors.pcint[group])
                && self.pcint_raised[group].first < cycle
            {
                vectors |= 1 << vector;
            }
        }
        vectors
    }

    /// The CPU has started the handler for `vector`, at `cx.cycle`, which
    /// clears its flag. As in Microchip's core, that includes raises while
    /// the CPU was on its way to the handler, but not one at the same edge:
    /// the flag stays set for that.
    pub fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) {
        let cycle = cx.cycle.max(self.done);
        self.catch_up(cycle, cx);
        let clear = |flags: &mut u8, bit: usize, raised: &mut Raised| {
            if raised.last < cycle {
                *flags &= !(1 << bit);
            } else {
                raised.first = raised.last;
            }
        };
        for int in (0..INTS).filter(|&int| self.vectors.int[int] == Some(vector)) {
            for record in 0..2 {
                clear(&mut self.records[int], record, &mut self.record_raised[int][record]);
            }
        }
        for group in (0..GROUPS).filter(|&group| self.vectors.pcint[group] == Some(vector)) {
            clear(&mut self.pcifr, group, &mut self.pcint_raised[group]);
        }
        self.triggers_drive(cycle, cx);
    }

    /// The pins that can change an interrupt request as the registers are:
    /// INTn while EIMSK enables it, and a pin of a group that PCICR enables
    /// while its bit in PCMSKx is set.
    fn enabled(&self) -> impl Iterator<Item = InputId> {
        self.external().chain(self.pin_changes())
    }

    /// The pins of INTn while EIMSK enables it.
    fn external(&self) -> impl Iterator<Item = InputId> {
        let ints = self.ints.iter().filter(|&&int| self.eimsk & 1 << int != 0);
        ints.filter_map(|&int| self.pins.int[int])
    }

    /// The pins of the groups that PCICR enables while their bits in PCMSKx
    /// are set.
    fn pin_changes(&self) -> impl Iterator<Item = InputId> {
        self.groups.iter().filter(|&&group| self.pcicr & 1 << group != 0).flat_map(move |&group| {
            let pins = self.pins.pcint[group].into_iter().enumerate();
            let enabled = move |bit: usize| self.pcmsk[group] & 1 << bit != 0;
            pins.filter_map(move |(bit, input)| input.filter(|_| enabled(bit)))
        })
    }

    /// Tell DIDRn which interrupts are enabled.
    fn tell_didr(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        didr::interrupts_enabled(self.external().collect(), self.pin_changes().collect(), cx)
    }

    /// The next edge after `cycle` at which the logic has something to do.
    /// The logic must have run up to `cycle`.
    fn next_wake(&self, cycle: u64, cx: &BusCx) -> Option<u64> {
        let raise = self.pending.iter().map(|&(at, _)| at).min();
        // INTFn shows a new mode two edges after the write.
        let shown = Some(self.eicr_from + 2).filter(|&edge| edge > cycle);
        // A pin that changed after the synchroniser sampled it for this
        // edge needs a later edge, even when the change is one that leaves
        // the level low, such as a pin left floating.
        let behind = self.inputs.iter().any(|&input| changed_since(cx, input, cycle));
        let next = behind.then_some(cycle + 1);
        [raise, shown, next].into_iter().flatten().min()
    }
}

/// The external interrupts with their registers and vectors where a device
/// has them, those of the INTn in `synchronous`, a bit each, detecting edges
/// only while clkI/O runs. GIMSK and GIFR have their bits where `general` says.
///
/// INTF0 and PCIF trigger the ADC through `triggers`, where the chip has one.
pub fn placed(
    pins: Pins,
    layout: Layout,
    vectors: Vectors,
    synchronous: u8,
    general: General,
    triggers: Triggers,
) -> Async<Exint> {
    let intf0 = triggers.intf0.map(|trigger| (Source::Intf0, trigger, false));
    let pcif0 = triggers.pcif0.map(|trigger| (Source::Pcif0, trigger, false));
    let triggers = intf0.into_iter().chain(pcif0).collect();
    let exint = Exint { synchronous, general, triggers, ..Exint::placed(pins, layout, vectors) };
    Async::new(exint, behaviour)
}

/// Catch up, and again whenever an interrupt request can change: when a
/// flag on its way is raised, when the synchroniser has a change still to
/// take in, after a write, and when a pin whose interrupt is enabled
/// changes. While the ADC follows INTF0 or PCIF and it can rise, a change of
/// its pins too, and a change of whether it follows it.
///
/// The logic itself is in [`Exint::catch_up`], which the registers also run
/// before each access, as an access comes before this runs. So the other
/// pins need no wait: they set flags too, but those only show when a
/// register is read. Waiting for every pin was 11% of the Game of Life
/// benchmark's instructions.
async fn behaviour(cx: Cx<Exint>) {
    cx.access(|exint, bus| exint.start(bus));
    let clocked: Vec<_> = cx.regs(|exint| exint.pins.clocked.into_iter().flatten().collect());
    let mut clocks: Vec<_> = clocked.iter().map(|&net| cx.changed(net)).collect();
    let (mut enabled, mut pins) = (Vec::new(), Vec::new());
    loop {
        // The pins that matter change only with a write, and a pin change
        // is followed by the edges that raise its flags. So the waits stay
        // in place until a write enables other pins, and only one that is over
        // is replaced, which saves 3% of the Game of Life benchmark's
        // instructions over waiting for everything anew each time.
        let inputs = cx.regs(|exint| exint.enabled().collect::<Vec<_>>());
        let nets: Vec<_> =
            cx.nets(|nets, _| inputs.iter().map(|&input| nets.input_net(input)).collect());
        if nets == enabled {
            pins.iter_mut().for_each(Wait::renew);
        } else {
            pins = nets.iter().map(|&net| cx.changed(net)).collect();
            enabled = nets;
        }
        let mut written = cx.written();
        let selected: Vec<_> = cx
            .regs(|exint| exint.triggers.iter().map(|(_, trigger, _)| trigger.selected).collect());
        let mut selects: Vec<_> = selected.iter().map(|&net| cx.changed(net)).collect();
        let mut awaited = Vec::new();
        let mut triggers = Vec::new();
        loop {
            let (wake, awaits) = cx.access(|exint, bus| {
                let cycle = bus.cycle.max(exint.done);
                exint.catch_up(cycle, bus);
                let awaits = exint.awaited(cycle, bus).into_iter();
                let awaits: Vec<_> = awaits.map(|input| bus.nets.input_net(input)).collect();
                (exint.next_wake(cycle, bus), awaits)
            });
            if awaits != awaited {
                triggers = awaits.iter().map(|&net| cx.changed(net)).collect();
                awaited = awaits;
            }
            let reselected = enabled.len() + selected.len();
            let triggered = reselected + awaited.len();
            let reclocked = triggered + clocked.len();
            let mut edge = wake.map(|cycle| cx.until(cycle));
            let waits = iter::once(&mut written)
                .chain(&mut pins)
                .chain(&mut selects)
                .chain(&mut triggers)
                .chain(&mut clocks)
                .chain(&mut edge);
            match first(waits).await.0 {
                0 => break,
                pin if pin <= enabled.len() => pins[pin - 1] = cx.changed(enabled[pin - 1]),
                pin if pin <= reselected => {
                    let index = pin - 1 - enabled.len();
                    selects[index] = cx.changed(selected[index]);
                }
                pin if pin <= triggered => {
                    let index = pin - 1 - reselected;
                    triggers[index] = cx.changed(awaited[index]);
                }
                pin if pin <= reclocked => {
                    let index = pin - 1 - triggered;
                    clocks[index] = cx.changed(clocked[index]);
                    cx.access(|exint, bus| exint.clock_changed(bus));
                }
                _ => {}
            }
        }
    }
}

impl MemoryMapped for Exint {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(Exint::read(self, addr as u16, cx)))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Exint::write(self, addr as u16, value as u8, cx);
        self.tell_didr(cx)
    }

    fn bit_write(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        Exint::bit_write(self, addr as u16, bit, value, cx);
        self.tell_didr(cx)
    }
}

impl Registers for Exint {
    fn interrupts(&self, cycle: u64) -> u64 {
        Exint::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        let before = (self.records, self.pcifr);
        Exint::acknowledge(self, vector, cx);
        (self.records, self.pcifr) != before
    }

    /// A write of MCUCR that changes the sense control of its INTn. See
    /// [`sense`].
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle.max(self.done), cx);
        let isc = signal.data[0] as u16;
        let isc = if self.vectors.is_joined() { isc << 2 | isc } else { isc };
        self.eicr_write(isc, cx.cycle);
        self.triggers_drive(cx.cycle, cx);
        Ok(())
    }

    /// Every sleep mode but idle stops clkI/O.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.catch_up(cx.cycle.max(self.done), cx);
        self.io_stopped = sleep::stops_io(mode);
        self.clamping = mode.and_then(Mode::of).is_some_and(Mode::stops_main_clock);
        // The edge detectors that have stopped look at their pins again.
        Ok(true)
    }
}

#[cfg(test)]
mod tests;
