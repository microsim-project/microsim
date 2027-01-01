//! The GPIO and the secure GPIO: UM11126 rev 2.8 chapters 16 and 17.
//!
//! The pins are in [`crate::pads`]. A write reaches them at the edge that ends
//! it. A pin reads as its level, whatever its function and direction, or as 0
//! if the secure AHB controller hides it with `SEC_GPIO_MASK0` or `1` (section
//! 46.4.68).
//!
//! "GPIO port addresses can be read and written as bytes, half-words, or
//! words." A byte or half-word of a register that has a bit for each pin is of
//! those pins.
//!
//! Each port has a clock enable and a reset of its own in SYSCON, without which
//! it is a fault to use. So is making a pin an output that the package does not
//! have.
//!
//! The secure GPIO is another one of the same kind for port 0, with output bits
//! of its own, which drive the pins that have it as their function in IOCON. It
//! reads the pins that are hidden from the GPIO too.

use std::ops::Range;

use microsim_core::peripheral::{BusCx, Reset, Size};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::pads::{PORT, Pin, SECURE_PORT, output_change, pin_read, port_reset};
use crate::syscon::Gate;

/// The registers with a byte and with a word for each pin.
const BYTES: u32 = 0x0000;
const WORDS: u32 = 0x1000;
/// Those with a bit for each pin, of which port 0's is the first and port 1's
/// the second.
const DIR: u32 = 0x2000;
const MASK: u32 = 0x2080;
const PIN: u32 = 0x2100;
const MPIN: u32 = 0x2180;
const SET: u32 = 0x2200;
const CLR: u32 = 0x2280;
const NOT: u32 = 0x2300;
const DIRSET: u32 = 0x2380;
const DIRCLR: u32 = 0x2400;
const DIRNOT: u32 = 0x2480;

/// The registers the model implements, but for the most of those with a byte or
/// a word for each pin (table 344). What the pins read as after reset is up to
/// the board.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "B0_0", offset: BYTES, reset: None },
    Modelled { name: "B1_31", offset: BYTES + 63, reset: None },
    Modelled { name: "W0_0", offset: WORDS, reset: None },
    Modelled { name: "W1_31", offset: WORDS + 4 * 63, reset: None },
    Modelled { name: "DIR0", offset: DIR, reset: Some(0) },
    Modelled { name: "DIR1", offset: DIR + 4, reset: Some(0) },
    Modelled { name: "MASK0", offset: MASK, reset: Some(0) },
    Modelled { name: "MASK1", offset: MASK + 4, reset: Some(0) },
    Modelled { name: "PIN0", offset: PIN, reset: None },
    Modelled { name: "PIN1", offset: PIN + 4, reset: None },
    Modelled { name: "MPIN0", offset: MPIN, reset: None },
    Modelled { name: "MPIN1", offset: MPIN + 4, reset: None },
    Modelled { name: "SET0", offset: SET, reset: Some(0) },
    Modelled { name: "SET1", offset: SET + 4, reset: Some(0) },
    Modelled { name: "CLR0", offset: CLR, reset: None },
    Modelled { name: "CLR1", offset: CLR + 4, reset: None },
    Modelled { name: "NOT0", offset: NOT, reset: None },
    Modelled { name: "NOT1", offset: NOT + 4, reset: None },
    Modelled { name: "DIRSET0", offset: DIRSET, reset: None },
    Modelled { name: "DIRSET1", offset: DIRSET + 4, reset: None },
    Modelled { name: "DIRCLR0", offset: DIRCLR, reset: None },
    Modelled { name: "DIRCLR1", offset: DIRCLR + 4, reset: None },
    Modelled { name: "DIRNOT0", offset: DIRNOT, reset: None },
    Modelled { name: "DIRNOT1", offset: DIRNOT + 4, reset: None },
];

/// The same of the secure GPIO (table 357).
pub(crate) const SECURE_REGISTERS: &[Modelled] = &[
    Modelled { name: "B0_0", offset: BYTES, reset: None },
    Modelled { name: "B0_31", offset: BYTES + 31, reset: None },
    Modelled { name: "W0_0", offset: WORDS, reset: None },
    Modelled { name: "W0_31", offset: WORDS + 4 * 31, reset: None },
    Modelled { name: "DIR", offset: DIR, reset: Some(0) },
    Modelled { name: "MASK", offset: MASK, reset: Some(0) },
    Modelled { name: "PIN", offset: PIN, reset: None },
    Modelled { name: "MPIN", offset: MPIN, reset: None },
    Modelled { name: "SET", offset: SET, reset: Some(0) },
    Modelled { name: "CLR", offset: CLR, reset: None },
    Modelled { name: "NOT", offset: NOT, reset: None },
    Modelled { name: "DIRSET", offset: DIRSET, reset: None },
    Modelled { name: "DIRCLR", offset: DIRCLR, reset: None },
    Modelled { name: "DIRNOT", offset: DIRNOT, reset: None },
];

/// GPIO0's bit in AHBCLKCTRL0 and PRESETCTRL0. GPIO1 has the next.
pub(crate) const GPIO0_BIT: u32 = 14;

/// What reads a pin, for the findings.
const BY_PIN: &str = "a GPIO's pin register";
const BY_PORT: &str = "a GPIO's port register";

/// The GPIO or the secure GPIO, by the numbers of its ports among the
/// [`PORTS`](crate::pads::PORTS).
pub(crate) struct Gpio(Range<usize>);

/// A register of a port, whose number is the second field.
struct At(Register, usize);

enum Register {
    /// Those with a byte for each pin, from this pin of the port on.
    Bytes(usize),
    /// That with a word for this pin.
    Word(usize),
    /// Those at this offset, and the first bit of the access.
    Bits(u32, u32),
}

/// Check that `port` has its clock and is not held in reset. For the secure
/// GPIO that is done as for other peripherals.
fn port_check(port: usize, cx: &BusCx) -> Result<(), Refused> {
    if port == SECURE_PORT {
        return Ok(());
    }
    let gates = &cx.shared::<Shared>().gates;
    let gate = Gate::new(0, GPIO0_BIT + port as u32);
    gate.check(gates).map_err(Refused::Unmodelled)?;
    match gate.is_held(gates) {
        true => Err(Refused::Unmodelled("an access to a port that is held in reset (PRESETCTRL0)")),
        false => Ok(()),
    }
}

/// The number of the pin `n` of `port`.
fn number(port: usize, n: usize) -> usize {
    port % 2 * PORT + n
}

/// A word with a bit for each pin of `port`.
fn bits(port: usize, cx: &BusCx, bit: impl Fn(&Pin) -> bool) -> u32 {
    let pads = &cx.shared::<Shared>().pads;
    (0..PORT).fold(0, |bits, n| bits | u32::from(bit(pads.pin(number(port, n)))) << n)
}

/// The output bits of `port`, and its directions.
fn outputs(port: usize, cx: &BusCx) -> (u32, u32) {
    let io = port / 2;
    (bits(port, cx, |pin| pin.io[io].out), bits(port, cx, |pin| pin.io[io].dir))
}

/// The pins of `port` that the secure AHB controller does not hide.
fn readable(port: usize, cx: &BusCx) -> u32 {
    if port == SECURE_PORT { !0 } else { cx.shared::<Shared>().security.readable(port) }
}

/// The level of the pin `n` of `port`, or low if it is hidden.
fn level(port: usize, n: usize, cx: &mut BusCx) -> bool {
    readable(port, cx) >> n & 1 != 0 && pin_read(cx, number(port, n), BY_PIN, true)
}

/// The levels of the pins `wanted` of `port`, as [`level`] has them.
fn levels(port: usize, wanted: u32, cx: &mut BusCx) -> u32 {
    let wanted = wanted & readable(port, cx);
    (0..PORT)
        .filter(|n| wanted >> n & 1 != 0)
        .fold(0, |levels, n| levels | u32::from(pin_read(cx, number(port, n), BY_PORT, false)) << n)
}

/// Have the output bit of the pin `n` of `port` be `value`.
fn pin_write(port: usize, n: usize, value: bool, cx: &mut BusCx) {
    output_change(cx, number(port, n), port / 2, |output| output.out = value);
}

/// Have the output bits of `port` be `value`.
fn out_write(port: usize, value: u32, cx: &mut BusCx) {
    let changed = outputs(port, cx).0 ^ value;
    for n in (0..PORT).filter(|n| changed >> n & 1 != 0) {
        pin_write(port, n, value >> n & 1 != 0, cx);
    }
}

/// Have the directions of `port` be `value`.
fn dir_write(port: usize, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
    if value & !bits(port, cx, Pin::is_bonded) != 0 {
        return Err(Refused::Unmodelled("an output on a pin that the package does not have"));
    }
    let changed = outputs(port, cx).1 ^ value;
    for n in (0..PORT).filter(|n| changed >> n & 1 != 0) {
        output_change(cx, number(port, n), port / 2, |output| output.dir = value >> n & 1 != 0);
    }
    Ok(())
}

/// The bits of an access of `size`.
fn mask(size: Size) -> u32 {
    u32::MAX >> (32 - 8 * size.bytes())
}

impl Gpio {
    pub const GPIO: Gpio = Gpio(0..SECURE_PORT);
    pub const SECURE: Gpio = Gpio(SECURE_PORT..SECURE_PORT + 1);

    /// The register at `offset`, in a port that can be used.
    fn at(&self, offset: u32, cx: &BusCx) -> Result<At, Refused> {
        let pins = self.0.len() * PORT;
        let (register, port) = match offset as usize {
            pin if pin < pins => (Register::Bytes(pin % PORT), pin / PORT),
            word if (word.wrapping_sub(WORDS as usize) / 4) < pins => {
                let pin = (word - WORDS as usize) / 4;
                (Register::Word(pin % PORT), pin / PORT)
            }
            _ => (Register::Bits(offset & !0x7F, 8 * (offset % 4)), offset as usize / 4 % 32),
        };
        let is_known = match register {
            Register::Bits(register, _) => {
                (DIR..=DIRNOT).contains(&register) && port < self.0.len()
            }
            _ => true,
        };
        if !is_known {
            return Err(Refused::NoModel);
        }
        let port = self.0.start + port;
        port_check(port, cx)?;
        Ok(At(register, port))
    }
}

impl Block for Gpio {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.narrow_read(offset, Size::Word, cx)
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.narrow_write(offset, Size::Word, value, cx)
    }

    fn narrow_read(&mut self, offset: u32, size: Size, cx: &mut BusCx) -> Result<u32, Refused> {
        let At(register, port) = self.at(offset, cx)?;
        let (register, shift) = match register {
            Register::Bytes(first) => {
                let mut byte = |n| u32::from(level(port, first + n, cx)) << (8 * n);
                return Ok((0..size.bytes() as usize).fold(0, |value, n| value | byte(n)));
            }
            Register::Word(pin) => return Ok(if level(port, pin, cx) { mask(size) } else { 0 }),
            Register::Bits(register, shift) => (register, shift),
        };
        let wanted = mask(size) << shift;
        let value = match register {
            DIR => outputs(port, cx).1,
            MASK => cx.shared::<Shared>().pads.mask[port],
            PIN => levels(port, wanted, cx),
            MPIN => {
                let hidden = cx.shared::<Shared>().pads.mask[port];
                levels(port, wanted & !hidden, cx)
            }
            SET => outputs(port, cx).0,
            _ => return Err(Refused::Unmodelled("a read of a register that is only written")),
        };
        Ok((value & wanted) >> shift)
    }

    fn narrow_write(
        &mut self,
        offset: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), Refused> {
        let At(register, port) = self.at(offset, cx)?;
        let (register, shift) = match register {
            // Bits 7 to 1 are "ignored on write".
            Register::Bytes(first) => {
                for n in 0..size.bytes() as usize {
                    pin_write(port, first + n, value >> (8 * n) & 1 != 0, cx);
                }
                return Ok(());
            }
            Register::Word(pin) => {
                pin_write(port, pin, value != 0, cx);
                return Ok(());
            }
            Register::Bits(register, shift) => (register, shift),
        };
        let (value, written) = (value << shift, mask(size) << shift);
        let (out, dir) = outputs(port, cx);
        let hidden = cx.shared::<Shared>().pads.mask[port];
        match register {
            DIR => dir_write(port, dir & !written | value, cx)?,
            MASK => cx.shared_mut::<Shared>().pads.mask[port] = hidden & !written | value,
            PIN => out_write(port, out & !written | value, cx),
            MPIN => {
                let written = written & !hidden;
                out_write(port, out & !written | value & written, cx);
            }
            SET => out_write(port, out | value, cx),
            CLR => out_write(port, out & !value, cx),
            NOT => out_write(port, out ^ value, cx),
            DIRSET => dir_write(port, dir | value, cx)?,
            DIRCLR => dir_write(port, dir & !value, cx)?,
            _ => dir_write(port, dir ^ value, cx)?,
        }
        Ok(())
    }

    /// The chip puts back what the peripherals share, and IOCON drives the pins
    /// by it.
    fn reset(&mut self, _: Reset, _: &mut BusCx) {}

    /// SYSCON resets each port of the GPIO by itself.
    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.0.clone().for_each(|port| port_reset(cx, port));
        Ok(())
    }
}
