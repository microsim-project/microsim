//! The DMAs of the LPC55S69 against the user manual, UM11126 rev 2.8 chapters
//! 21 and 18.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId};

use crate::bench::{Bench, SYSCON};

const PRESETCTRLSET0: u32 = SYSCON + 0x120;
const PRESETCTRLCLR0: u32 = SYSCON + 0x140;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const AHBCLKCTRLCLR0: u32 = SYSCON + 0x240;
const CTIMERCLKSEL0: u32 = SYSCON + 0x26C;
const DMA0_BIT: u32 = 1 << 20;

pub const DMA0: u32 = 0x4008_2000;
pub const DMA1: u32 = 0x400A_7000;
const INPUTMUX: u32 = 0x4000_6000;

/// The registers of table 421, by their offsets.
const CTRL: u32 = 0x00;
const INTSTAT: u32 = 0x04;
pub const SRAMBASE: u32 = 0x08;
pub const ENABLESET: u32 = 0x20;
const ENABLECLR: u32 = 0x28;
pub const ACTIVE: u32 = 0x30;
const BUSY: u32 = 0x38;
pub const ERRINT: u32 = 0x40;
const INTENSET: u32 = 0x48;
const INTENCLR: u32 = 0x50;
pub const INTA: u32 = 0x58;
const INTB: u32 = 0x60;
const SETVALID: u32 = 0x68;
const SETTRIG: u32 = 0x70;
const ABORT: u32 = 0x78;

pub const fn cfg(channel: u32) -> u32 {
    0x400 + 0x10 * channel
}
const fn ctlstat(channel: u32) -> u32 {
    cfg(channel) + 4
}
pub const fn xfercfg(channel: u32) -> u32 {
    cfg(channel) + 8
}

/// CFG (table 438).
pub const PERIPHREQEN: u32 = 1 << 0;
const HWTRIGEN: u32 = 1 << 1;
const RISING: u32 = 1 << 4;
const LEVEL: u32 = 1 << 5;
const TRIGBURST: u32 = 1 << 6;
const SRCBURSTWRAP: u32 = 1 << 14;
const DSTBURSTWRAP: u32 = 1 << 15;
const fn burst_power(power: u32) -> u32 {
    power << 8
}
const fn priority(priority: u32) -> u32 {
    priority << 16
}

/// CTLSTAT (table 440).
const VALIDPENDING: u32 = 1;
const TRIG: u32 = 1 << 2;

/// XFERCFG (table 441).
pub const CFGVALID: u32 = 1;
const RELOAD: u32 = 1 << 1;
pub const SWTRIG: u32 = 1 << 2;
pub const CLRTRIG: u32 = 1 << 3;
pub const SETINTA: u32 = 1 << 4;
const SETINTB: u32 = 1 << 5;
pub const BYTES: u32 = 0 << 8;
pub const HALVES: u32 = 1 << 8;
pub const WORDS: u32 = 2 << 8;
pub const SRCINC: u32 = 1 << 12;
pub const DSTINC: u32 = 1 << 14;
/// Both addresses go on by the width.
const COPY: u32 = SRCINC | DSTINC;
/// A valid transfer that starts at once.
pub const NOW: u32 = CFGVALID | SWTRIG | CLRTRIG;
/// `count` transfers.
pub const fn transfers(count: u32) -> u32 {
    (count - 1) << 16
}

/// The table of descriptors, others that they link to, and data.
pub const TABLE: u32 = 0x2000_1000;
const LINKED: u32 = 0x2000_1200;
pub const FROM: u32 = 0x2000_2000;
pub const TO: u32 = 0x2000_3000;

const DIGIMODE: u32 = 1 << 8;

impl Bench {
    /// Turn both DMAs on, with INPUTMUX and their table of descriptors.
    pub fn dma_on(&mut self) {
        self.write(AHBCLKCTRLSET0, 1 << 11 | DMA0_BIT);
        self.write(AHBCLKCTRLSET2, 1 << 1);
        for dma in [DMA0, DMA1] {
            self.write(dma + SRAMBASE, TABLE);
            self.write(dma + CTRL, 1);
        }
    }

    /// Give `channel` a descriptor with these end addresses and `link`.
    pub fn descriptor_set(&mut self, channel: u32, source: u32, destination: u32, link: u32) {
        let entry = TABLE + 16 * channel;
        for (offset, value) in [(4, source), (8, destination), (12, link)] {
            self.write(entry + offset, value);
        }
    }

    /// Have a request of the peripheral of `channel` of DMA0 make each of the
    /// `count` transfers between these end addresses. INTA has the channel at
    /// the end.
    pub fn requests_serve(&mut self, channel: u32, ends: [u32; 2], xfercfg_value: u32, count: u32) {
        self.descriptor_set(channel, ends[0], ends[1], 0);
        self.write(DMA0 + cfg(channel), PERIPHREQEN);
        self.write(DMA0 + ENABLESET, 1 << channel);
        self.write(DMA0 + xfercfg(channel), NOW | SETINTA | xfercfg_value | transfers(count));
    }

    /// How many transfers `channel` of DMA0 still has to make.
    pub fn transfers_left(&mut self, channel: u32) -> u32 {
        (self.read(DMA0 + xfercfg(channel)) >> 16).wrapping_add(1) & 0x3FF
    }

    /// Put a descriptor for a reload at `at`.
    fn linked_set(&mut self, at: u32, xfercfg: u32, source: u32, destination: u32, link: u32) {
        for (offset, value) in [(0, xfercfg), (4, source), (8, destination), (12, link)] {
            self.write(at + offset, value);
        }
    }

    fn settle(&mut self) {
        self.wait(Time::from_us(20)).unwrap();
    }

    fn words<const N: usize>(&mut self, at: u32) -> [u32; N] {
        std::array::from_fn(|n| self.read(at + 4 * n as u32))
    }
}

/// A chip with its DMAs on, and the words 1, 2, 3 and so on at [`FROM`].
fn dma() -> Bench {
    let mut b = Bench::new();
    b.dma_on();
    for n in 0..64 {
        b.write(FROM + 4 * n, n + 1);
    }
    b
}

/// The same, in which `channel` of DMA0 copies `count` words as `xfercfg` says,
/// once it is triggered.
fn copying(channel: u32, count: u32, cfg_value: u32, xfercfg_value: u32) -> Bench {
    let mut b = dma();
    copy_set(&mut b, channel, count, cfg_value, xfercfg_value);
    b
}

fn copy_set(b: &mut Bench, channel: u32, count: u32, cfg_value: u32, xfercfg_value: u32) {
    let last = 4 * (count - 1);
    b.descriptor_set(channel, FROM + last, TO + last, 0);
    b.write(DMA0 + cfg(channel), cfg_value);
    b.write(DMA0 + ENABLESET, 1 << channel);
    b.write(DMA0 + xfercfg(channel), xfercfg_value | WORDS | COPY | transfers(count));
}

/// Table 421.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET0, DMA0_BIT);
    b.write(AHBCLKCTRLSET2, 1 << 1);
    for (dma, channels) in [(DMA0, 23), (DMA1, 10)] {
        for register in
            [CTRL, INTSTAT, SRAMBASE, ENABLESET, ACTIVE, BUSY, ERRINT, INTENSET, INTA, INTB]
        {
            assert_eq!(b.read(dma + register), 0, "{register:#x}");
        }
        for channel in 0..channels {
            assert_eq!(b.words(dma + cfg(channel)), [0; 3], "channel {channel}");
        }
        let past = b.0.read(dma + cfg(channels), Size::Word);
        assert!(past.is_err(), "{channels} channels");
    }
}

/// Tables 371, 376 to 379 and 382 to 393.
#[test]
fn inputmux_selects_and_enables_the_inputs_of_the_dmas() {
    let mut b = dma();
    for (triggers, channels, outputs, nothing) in [(0xE0, 23, 0x160, 0x1F), (0x200, 10, 0x240, 0xF)]
    {
        let inputs = (0..channels).map(|n| triggers + 4 * n).chain((0..4).map(|n| outputs + 4 * n));
        for register in inputs {
            assert_eq!(b.read(INPUTMUX + register), nothing, "{register:#x}");
            b.write(INPUTMUX + register, 4);
            assert_eq!(b.read(INPUTMUX + register), 4, "{register:#x}");
        }
    }
    for (enables, all) in [(0x740, 0x7F_FFFF), (0x760, 0x3FF), (0x780, 0x3F_FFFF), (0x7A0, 0x7FFF)]
    {
        assert_eq!(b.read(INPUTMUX + enables), all);
        b.write(INPUTMUX + enables + 0x10, 6);
        assert_eq!(b.read(INPUTMUX + enables), all & !6);
        b.write(INPUTMUX + enables + 0x8, 2);
        assert_eq!(b.read(INPUTMUX + enables), all & !4);
        b.write(INPUTMUX + enables, 1);
        assert_eq!(b.read(INPUTMUX + enables), 1);
    }
}

/// Section 21.5.3, and table 418: the descriptor has the end addresses. Table
/// 441: "XFERCOUNT = 0x3FF means all transfers are completed."
#[test]
fn a_channel_copies_memory_once_it_is_triggered_by_software() {
    let mut b = copying(5, 8, 0, CFGVALID | CLRTRIG | SETINTA);
    b.settle();
    assert_eq!((b.read(DMA0 + ACTIVE), b.read(TO)), (0, 0));
    b.write(DMA0 + SETTRIG, 1 << 5);
    assert_eq!(b.read(DMA0 + ACTIVE), 1 << 5);
    b.settle();
    assert_eq!(b.words(TO), [1, 2, 3, 4, 5, 6, 7, 8, 0]);
    assert_eq!((b.read(DMA0 + ACTIVE), b.read(DMA0 + INTA)), (0, 1 << 5));
    assert_eq!(b.read(DMA0 + xfercfg(5)) >> 16, 0x3FF);
    assert_eq!(b.read(DMA0 + ctlstat(5)), 0);
}

/// Table 441: SWTRIG, "When written by software, the trigger for this channel
/// is set immediately".
#[test]
fn swtrig_triggers_a_channel_as_xfercfg_is_written() {
    let mut b = copying(0, 2, 0, NOW);
    b.settle();
    assert_eq!(b.words(TO), [1, 2, 0]);
}

/// Section 21.3: DMA1 has channels of its own.
#[test]
fn dma1_copies_too() {
    let mut b = dma();
    b.descriptor_set(9, FROM + 4, TO + 4, 0);
    b.write(DMA1 + ENABLESET, 1 << 9);
    b.write(DMA1 + INTENSET, 1 << 9);
    b.write(DMA1 + xfercfg(9), NOW | SETINTB | WORDS | COPY | transfers(2));
    b.settle();
    assert_eq!(b.words(TO), [1, 2, 0]);
    assert_eq!((b.read(DMA1 + INTB), b.read(DMA1 + INTSTAT)), (1 << 9, 2));
}

/// Table 441: WIDTH, and SRCINC and DSTINC, by which an address goes on by 0,
/// 1, 2 or 4 times the width (section 21.5.5).
#[test]
fn the_addresses_go_on_by_a_multiple_of_the_width() {
    let mut b = dma();
    b.write(FROM, 0x4433_2211);
    b.write(FROM + 4, 0x8877_6655);
    b.write(DMA0 + ENABLESET, 1);
    let mut copy = |xfercfg_value: u32, source, destination| {
        (0..4).for_each(|n| b.write(TO + 4 * n, 0));
        b.descriptor_set(0, source, destination, 0);
        b.write(DMA0 + xfercfg(0), NOW | xfercfg_value);
        b.settle();
        b.words(TO)
    };
    let bytes = copy(BYTES | COPY | transfers(3), FROM + 3, TO + 2);
    assert_eq!(bytes, [0x0044_3322, 0, 0, 0]);
    let halves = copy(HALVES | COPY | transfers(3), FROM + 6, TO + 4);
    assert_eq!(halves, [0x6655_4433, 0x8877, 0, 0]);
    let twice = copy(HALVES | SRCINC | 2 << 14 | transfers(2), FROM + 2, TO + 4);
    assert_eq!(twice, [0x2211, 0x4433, 0, 0]);
    let four_times = copy(BYTES | 3 << 12 | DSTINC | transfers(2), FROM + 4, TO + 1);
    assert_eq!(four_times, [0x5511, 0, 0, 0]);
    let fixed = copy(WORDS | DSTINC | transfers(3), FROM + 4, TO + 8);
    assert_eq!(fixed, [0x8877_6655, 0x8877_6655, 0x8877_6655, 0]);
}

/// Sections 21.6.8 to 21.6.12.
#[test]
fn an_exhausted_descriptor_requests_the_interrupts_that_are_enabled() {
    const IRQ: u32 = 1;
    let mut b = Bench::counting(DMA0 + INTA, 8);
    b.dma_on();
    copy_set(&mut b, 3, 1, 0, NOW | SETINTA);
    b.settle();
    assert_eq!((b.read(DMA0 + INTA), b.read(DMA0 + INTSTAT), b.interrupts(IRQ)), (8, 0, 0));
    b.write(DMA0 + INTENSET, 8);
    b.settle();
    assert_eq!((b.read(DMA0 + INTA), b.interrupts(IRQ)), (0, 1));
    b.write(DMA0 + INTENCLR, 8);
    assert_eq!(b.read(DMA0 + INTENSET), 0);
}

/// Section 21.5.4 and table 420: two linked descriptors take turns. "When the
/// channel descriptor is exhausted, descriptor B is loaded".
#[test]
fn linked_descriptors_follow_each_other() {
    let mut b = dma();
    let (a, second) = (LINKED, LINKED + 16);
    let again = CFGVALID | RELOAD | CLRTRIG | WORDS | COPY | transfers(2);
    b.descriptor_set(1, FROM + 4, TO + 4, second);
    b.linked_set(second, again | SETINTB, FROM + 12, TO + 0x24, a);
    b.linked_set(a, again | SETINTA, FROM + 20, TO + 4, second);
    b.write(DMA0 + ENABLESET, 2);
    b.write(DMA0 + xfercfg(1), again | SETINTA);
    let mut seen = Vec::new();
    for _ in 0..3 {
        b.write(DMA0 + SETTRIG, 2);
        b.settle();
        // The channel stays active, and is not triggered.
        assert_eq!((b.read(DMA0 + ACTIVE), b.read(DMA0 + ctlstat(1))), (2, 0));
        seen.push((b.read(DMA0 + INTA), b.read(DMA0 + INTB), b.read(TO), b.read(TO + 0x20)));
        b.write(DMA0 + INTA, 2);
        b.write(DMA0 + INTB, 2);
    }
    assert_eq!(seen, [(2, 0, 1, 0), (0, 2, 1, 3), (2, 0, 5, 3)]);
}

/// Table 441, CLRTRIG 0: "The trigger is not cleared when this descriptor is
/// exhausted. If there is a reload, the next descriptor will be started."
#[test]
fn a_trigger_that_is_not_cleared_starts_the_next_descriptor() {
    let mut b = dma();
    b.descriptor_set(1, FROM, TO, LINKED);
    b.linked_set(LINKED, CFGVALID | CLRTRIG | WORDS, FROM + 4, TO + 4, 0);
    b.write(DMA0 + ENABLESET, 2);
    b.write(DMA0 + xfercfg(1), CFGVALID | SWTRIG | RELOAD | WORDS);
    b.settle();
    assert_eq!((b.words(TO), b.read(DMA0 + ACTIVE)), ([1, 2, 0], 0));
}

/// Section 21.6.13: a descriptor without CFGVALID waits for SETVALID0, or uses
/// one that was buffered.
#[test]
fn a_descriptor_that_is_not_valid_waits_for_setvalid() {
    let mut b = copying(2, 1, 0, SWTRIG | CLRTRIG);
    b.settle();
    assert_eq!((b.read(TO), b.read(DMA0 + ctlstat(2))), (0, TRIG));
    b.write(DMA0 + SETVALID, 4);
    b.settle();
    assert_eq!((b.read(TO), b.read(DMA0 + ctlstat(2))), (1, 0));
    b.write(DMA0 + SETVALID, 4);
    assert_eq!(b.read(DMA0 + ctlstat(2)), VALIDPENDING);
    b.write(TO, 0);
    b.write(DMA0 + xfercfg(2), SWTRIG | CLRTRIG | WORDS);
    b.settle();
    assert_eq!((b.read(TO), b.read(DMA0 + ctlstat(2))), (1, 0));
}

/// Section 21.6.4: "A channel can be paused and restarted by clearing, then
/// setting the enable bit for that channel."
#[test]
fn a_disabled_channel_pauses() {
    let mut b = copying(4, 64, 0, NOW);
    b.wait(Time::from_us(3)).unwrap();
    b.write(DMA0 + ENABLECLR, 1 << 4);
    b.wait(Time::from_us(1)).unwrap();
    let left = b.read(DMA0 + xfercfg(4)) >> 16;
    assert!((1..63).contains(&left), "{left}");
    b.settle();
    assert_eq!(b.read(DMA0 + xfercfg(4)) >> 16, left);
    assert_eq!((b.read(DMA0 + ACTIVE), b.read(DMA0 + BUSY)), (1 << 4, 0));
    b.write(DMA0 + ENABLESET, 1 << 4);
    b.settle();
    assert_eq!((b.read(TO + 4 * 63), b.read(DMA0 + ACTIVE)), (64, 0));
}

/// Section 21.6.15: an abort "prevents the channel from restarting an
/// incomplete operation when it is enabled again".
#[test]
fn an_aborted_channel_does_not_go_on() {
    let mut b = copying(4, 64, 0, NOW);
    b.wait(Time::from_us(3)).unwrap();
    let refused = b.refusal(DMA0 + ABORT, 1 << 4);
    assert!(refused.contains("an abort of a DMA channel that is enabled or busy"), "{refused}");
    let mut b = copying(4, 64, 0, NOW);
    b.wait(Time::from_us(3)).unwrap();
    b.write(DMA0 + ENABLECLR, 1 << 4);
    b.wait(Time::from_us(1)).unwrap();
    b.write(DMA0 + ABORT, 1 << 4);
    b.write(DMA0 + ENABLESET, 1 << 4);
    b.settle();
    assert_eq!((b.read(TO + 4 * 63), b.read(DMA0 + ACTIVE)), (0, 0));
}

/// Table 422: to disable the DMA "clears any triggers that were asserted at the
/// point when disabled".
#[test]
fn a_disabled_dma_forgets_its_triggers() {
    let mut b = copying(4, 64, 0, NOW);
    b.wait(Time::from_us(3)).unwrap();
    b.write(DMA0 + CTRL, 0);
    b.write(DMA0 + CTRL, 1);
    b.settle();
    assert_eq!((b.read(DMA0 + ctlstat(4)), b.read(TO + 4 * 63)), (0, 0));
    b.write(DMA0 + CTRL, 0);
    b.write(DMA0 + SETTRIG, 1 << 4);
    b.settle();
    assert_eq!((b.read(DMA0 + ctlstat(4)), b.read(TO + 4 * 63)), (TRIG, 0));
    b.write(DMA0 + CTRL, 1);
    b.settle();
    assert_eq!(b.read(TO + 4 * 63), 64);
}

/// Table 438, CHPRIORITY: "0x0 = highest priority."
#[test]
fn the_channel_with_the_highest_priority_goes_first() {
    for (priorities, first) in [([1, 0], 1), ([0, 1], 0), ([7, 6], 1)] {
        let mut b = dma();
        b.write(DMA0 + CTRL, 0);
        for channel in 0..2 {
            let to = TO + 0x100 * channel + 4 * 31;
            b.descriptor_set(channel, FROM + 4 * 31, to, 0);
            b.write(DMA0 + cfg(channel), priority(priorities[channel as usize]));
            b.write(DMA0 + xfercfg(channel), CFGVALID | WORDS | COPY | transfers(32));
        }
        b.write(DMA0 + ENABLESET, 3);
        b.write(DMA0 + CTRL, 1);
        b.write(DMA0 + SETTRIG, 3);
        b.wait(Time::from_us(5)).unwrap();
        let counts = [0, 1].map(|channel| b.read(DMA0 + xfercfg(channel)) >> 16);
        assert_eq!(counts[1 - first], 31, "{priorities:?}");
        assert!(counts[first] < 30, "{priorities:?}");
    }
}

/// Table 438: with SRCBURSTWRAP or DSTBURSTWRAP "the source address range for
/// each burst will be the same".
#[test]
fn an_address_can_wrap_after_each_burst() {
    let mut b = dma();
    b.descriptor_set(0, FROM + 4, TO + 20, 0);
    b.write(DMA0 + cfg(0), burst_power(1) | SRCBURSTWRAP);
    b.write(DMA0 + ENABLESET, 1);
    b.write(DMA0 + xfercfg(0), NOW | WORDS | COPY | transfers(6));
    b.settle();
    assert_eq!(b.words(TO), [1, 2, 1, 2, 1, 2, 0]);
    b.descriptor_set(0, FROM + 12, TO + 4, 0);
    b.write(DMA0 + cfg(0), burst_power(1) | DSTBURSTWRAP);
    b.write(DMA0 + xfercfg(0), NOW | WORDS | COPY | transfers(4));
    b.settle();
    assert_eq!(b.words(TO), [3, 4, 1, 2, 1, 2, 0]);
}

/// Section 21.6.8. What a channel does after an error is not in the manual.
#[test]
fn a_transfer_from_nowhere_is_an_error() {
    let mut b = dma();
    b.descriptor_set(6, 0x3FF0_0000, TO, 0);
    b.write(DMA0 + ENABLESET, 1 << 6);
    b.write(DMA0 + xfercfg(6), NOW | WORDS);
    b.settle();
    assert_eq!((b.read(DMA0 + ERRINT), b.read(DMA0 + INTSTAT)), (1 << 6, 4));
    b.write(DMA0 + ERRINT, 1 << 6);
    assert_eq!((b.read(DMA0 + ERRINT), b.read(DMA0 + INTSTAT)), (0, 0));
}

/// The pin PIO0_5 as the pin interrupt `input`, which has a request on a rising
/// edge, or while it is high.
fn pin_interrupt(b: &mut Bench, input: u32, by_level: bool) -> DriverId {
    const PINT: u32 = 0x4000_4000;
    let pin = b.driver_add("PIO0_5");
    b.drive(pin, Drive::Low);
    b.write(AHBCLKCTRLSET0, 1 << 13 | 1 << 18);
    b.write(0x4000_1014, DIGIMODE);
    b.write(INPUTMUX + 0xC0 + 4 * input, 5);
    b.write(PINT, u32::from(by_level) << input);
    // IENR, and for a level IENF, which selects a high one.
    b.write(PINT + 0x4, 1 << input);
    b.write(PINT + 0x10, u32::from(by_level) << input);
    b.settle();
    pin
}

/// Table 416 and table 438: an edge of the trigger starts the transfer.
#[test]
fn a_pin_interrupt_triggers_a_channel() {
    let mut b = dma();
    let pin = pin_interrupt(&mut b, 2, false);
    b.write(INPUTMUX + 0xE0 + 4 * 7, 2);
    copy_set(&mut b, 7, 4, HWTRIGEN | RISING, CFGVALID | CLRTRIG);
    b.settle();
    assert_eq!(b.read(TO), 0);
    b.drive(pin, Drive::High);
    b.settle();
    assert_eq!(b.words(TO), [1, 2, 3, 4, 0]);
}

/// Table 388: "If bit i is '1' the DMA trigger input #i is enabled."
#[test]
fn a_trigger_that_inputmux_does_not_enable_does_nothing() {
    let mut b = dma();
    let pin = pin_interrupt(&mut b, 2, false);
    b.write(INPUTMUX + 0xE0 + 4 * 7, 2);
    b.write(INPUTMUX + 0x790, 1 << 2);
    copy_set(&mut b, 7, 4, HWTRIGEN | RISING, CFGVALID | CLRTRIG);
    b.drive(pin, Drive::High);
    b.settle();
    assert_eq!((b.read(TO), b.read(DMA0 + ctlstat(7))), (0, 0));
}

/// Table 438: "Transfers continue as long as the trigger level is asserted.
/// Once the trigger is de-asserted, the transfer will be paused until the
/// trigger is, again, asserted. However, the transfer will not be paused until
/// any remaining transfers within the current BURSTPOWER length are completed."
#[test]
fn a_level_trigger_lets_a_channel_go_on() {
    for (burst, multiple) in [(0, 1), (TRIGBURST | burst_power(3), 8)] {
        let mut b = dma();
        let pin = pin_interrupt(&mut b, 0, true);
        b.write(INPUTMUX + 0xE0, 0);
        copy_set(&mut b, 0, 64, HWTRIGEN | RISING | LEVEL | burst, CFGVALID);
        b.settle();
        assert_eq!(b.read(DMA0 + xfercfg(0)) >> 16, 63);
        b.drive(pin, Drive::High);
        b.wait(Time::from_us(4)).unwrap();
        b.drive(pin, Drive::Low);
        b.settle();
        let done = 63 - (b.read(DMA0 + xfercfg(0)) >> 16);
        assert!((1..63).contains(&done) && done.is_multiple_of(multiple), "{done}");
        b.drive(pin, Drive::High);
        b.settle();
        assert_eq!(b.read(TO + 4 * 63), 64);
    }
}

/// CTIMER2 on the 1 MHz FRO, whose MR1 matches every `period` microseconds.
fn timer_start(b: &mut Bench, period: u32) {
    const CTIMER2: u32 = 0x4002_8000;
    b.write(AHBCLKCTRLSET1, 1 << 22);
    b.write(SYSCON + 0xA18, 1 << 6);
    b.write(CTIMERCLKSEL0 + 8, 4);
    b.write(CTIMER2 + 0x1C, period - 1);
    // MR1R.
    b.write(CTIMER2 + 0x14, 1 << 4);
    b.write(CTIMER2 + 0x4, 1);
}

/// Table 439, TRIGBURST 1: BURSTPOWER "determines how much data is transferred
/// for each trigger". Section 24.7.2: a match is a trigger "regardless" of MCR
/// and EMR, which "is cleared automatically when it is handled by the DMA
/// controller".
#[test]
fn each_match_of_a_timer_triggers_a_burst() {
    let mut b = dma();
    timer_start(&mut b, 100);
    b.write(INPUTMUX + 0xE0 + 4 * 21, 9);
    // A match before is not for this, as writing IR takes its trigger back.
    b.wait(Time::from_us(150)).unwrap();
    b.write(0x4002_8000, 2);
    b.write(0x4002_8008, 0);
    copy_set(&mut b, 21, 8, HWTRIGEN | RISING | TRIGBURST | burst_power(1), CFGVALID);
    for matches in 0..=4 {
        b.wait(Time::from_us(if matches == 0 { 90 } else { 100 })).unwrap();
        let left = (b.read(DMA0 + xfercfg(21)) >> 16).wrapping_add(1) & 0x3FF;
        assert_eq!(left, 8 - 2 * matches, "after {matches} matches");
    }
    assert_eq!(b.words(TO), [1, 2, 3, 4, 5, 6, 7, 8, 0]);
}

/// Section 21.5.8: a channel that takes the falling edge of another's trigger
/// output begins as that is done.
#[test]
fn a_channel_triggers_the_next() {
    let mut b = dma();
    // Trigger input 16 is the trigger output 1, that of channel 12.
    b.write(INPUTMUX + 0x164, 12);
    b.write(INPUTMUX + 0xE0 + 4 * 3, 16);
    b.descriptor_set(3, TO + 12, TO + 0x4C, 0);
    b.write(DMA0 + cfg(3), HWTRIGEN);
    b.write(DMA0 + xfercfg(3), CFGVALID | CLRTRIG | WORDS | COPY | transfers(4));
    b.write(DMA0 + ENABLESET, 1 << 3);
    copy_set(&mut b, 12, 4, 0, CFGVALID | CLRTRIG);
    b.settle();
    assert_eq!(b.read(DMA0 + ACTIVE), 0);
    b.write(DMA0 + SETTRIG, 1 << 12);
    b.settle();
    assert_eq!(b.words(TO + 0x40), [1, 2, 3, 4, 0]);
}

/// SYSCON resets a DMA (table 45).
#[test]
fn a_reset_stops_a_dma() {
    let mut b = copying(4, 64, 0, NOW);
    b.wait(Time::from_us(3)).unwrap();
    b.write(PRESETCTRLSET0, DMA0_BIT);
    b.write(PRESETCTRLCLR0, DMA0_BIT);
    b.settle();
    assert_eq!((b.read(DMA0 + CTRL), b.read(DMA0 + ENABLESET)), (0, 0));
    assert_eq!(b.read(TO + 4 * 63), 0);
}

#[test]
fn what_a_dma_has_no_model_for_is_a_fault() {
    let refusals = [
        (INPUTMUX + 0xE0, 21, "a trigger of a DMA by the Hash-Crypt engine"),
        (INPUTMUX + 0xE0, 19, "a trigger of a DMA by the SCTimer"),
        (INPUTMUX + 0xE0, 22, "a reserved"),
        (DMA0 + ENABLESET, 1 << 23, "a reserved bit"),
        (DMA0 + cfg(0), burst_power(11), "a BURSTPOWER of a DMA channel above 10"),
        (DMA0 + xfercfg(0), CFGVALID | 3 << 8, "the reserved WIDTH"),
        (DMA0 + ACTIVE, 1, "only read"),
    ];
    for (register, value, what) in refusals {
        let refused = dma().refusal(register, value);
        assert!(refused.contains(what), "{refused}");
    }
    let enabled = [
        (PERIPHREQEN, transfers(1), "the request of the Hash-Crypt engine"),
        (HWTRIGEN | LEVEL, transfers(1), "a level trigger of a DMA channel without an input"),
        (HWTRIGEN | TRIGBURST | burst_power(2), transfers(6), "not a multiple of its burst"),
    ];
    for (cfg_value, xfercfg_value, what) in enabled {
        let mut b = dma();
        b.write(DMA0 + cfg(0), cfg_value);
        b.write(DMA0 + xfercfg(0), CFGVALID | xfercfg_value);
        let refused = b.refusal(DMA0 + ENABLESET, 1);
        assert!(refused.contains(what), "{refused}");
    }
}

/// Section 21.5.7: "Transfers of 32 bit width require an address alignment to a
/// multiple of 4 bytes."
#[test]
fn a_transfer_at_an_address_that_is_not_aligned_is_a_fault() {
    let mut b = dma();
    b.descriptor_set(0, FROM + 2, TO, 0);
    b.write(DMA0 + ENABLESET, 1);
    b.write(DMA0 + xfercfg(0), NOW | WORDS);
    let fault = b.wait(Time::from_us(1)).unwrap_err().to_string();
    assert!(fault.contains("an address that is not aligned"), "{fault}");
}

#[test]
fn a_dma_without_its_clock_is_a_fault() {
    let mut b = copying(4, 64, 0, NOW);
    b.wait(Time::from_us(3)).unwrap();
    b.write(AHBCLKCTRLCLR0, DMA0_BIT);
    let fault = b.wait(Time::from_us(1)).unwrap_err().to_string();
    assert!(fault.contains("while its clock is off"), "{fault}");
}
