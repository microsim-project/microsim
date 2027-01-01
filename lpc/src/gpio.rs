//! The GPIO: UM11126 rev 2.8 chapter 16.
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

use microsim_core::peripheral::{BusCx, Reset, Size};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::pads::{PORT, Pin, pin_change, pin_read};
use crate::syscon::Gate;

/// The registers with a byte and with a word for each pin.
const BYTES: u32 = 0x0000;
const BYTES_END: u32 = 0x0040;
const WORDS: u32 = 0x1000;
const WORDS_END: u32 = 0x1100;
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
    Modelled { name: "B1_31", offset: BYTES_END - 1, reset: None },
    Modelled { name: "W0_0", offset: WORDS, reset: None },
    Modelled { name: "W1_31", offset: WORDS_END - 4, reset: None },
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

/// GPIO0's bit in AHBCLKCTRL0 and PRESETCTRL0. GPIO1 has the next.
pub(crate) const GPIO0_BIT: u32 = 14;

/// What reads a pin, for the findings.
const BY_PIN: &str = "a GPIO's pin register";
const BY_PORT: &str = "a GPIO's port register";

pub(crate) struct Gpio;

/// A register of the GPIO.
enum At {
    /// Those with a byte for each pin, from this pin on.
    Bytes(usize),
    /// That with a word for this pin.
    Word(usize),
    /// Those at this offset, for this port, and the first bit of the access.
    Port(u32, usize, u32),
}

impl At {
    fn new(offset: u32) -> Result<At, Refused> {
        match offset {
            BYTES..BYTES_END => Ok(At::Bytes(offset as usize)),
            WORDS..WORDS_END => Ok(At::Word((offset - WORDS) as usize / 4)),
            _ => {
                let (register, port) = (offset & !0x7F, offset as usize / 4 % 32);
                let known = (DIR..=DIRNOT).contains(&register) && port < 2;
                known.then_some(At::Port(register, port, 8 * (offset % 4))).ok_or(Refused::NoModel)
            }
        }
    }

    fn port(&self) -> usize {
        match *self {
            At::Bytes(pin) | At::Word(pin) => pin / PORT,
            At::Port(_, port, _) => port,
        }
    }
}

/// Check that `port` has its clock and is not held in reset.
fn port_check(port: usize, cx: &BusCx) -> Result<(), Refused> {
    let gates = &cx.shared::<Shared>().gates;
    let gate = Gate::new(0, GPIO0_BIT + port as u32);
    gate.check(gates).map_err(Refused::Unmodelled)?;
    match gate.is_held(gates) {
        true => Err(Refused::Unmodelled("an access to a port that is held in reset (PRESETCTRL0)")),
        false => Ok(()),
    }
}

/// A word with a bit for each pin of `port`.
fn bits(port: usize, cx: &BusCx, bit: impl Fn(&Pin) -> bool) -> u32 {
    let pins = cx.shared::<Shared>().pads.port(port).iter().enumerate();
    pins.fold(0, |bits, (n, pin)| bits | u32::from(bit(pin)) << n)
}

/// The level of `pin`, or low if the secure AHB controller hides it.
fn level(pin: usize, cx: &mut BusCx) -> bool {
    let readable = cx.shared::<Shared>().security.readable(pin / PORT);
    readable >> (pin % PORT) & 1 != 0 && pin_read(cx, pin, BY_PIN, true)
}

/// The levels of the pins `wanted` of `port`, as [`level`] has them.
fn levels(port: usize, wanted: u32, cx: &mut BusCx) -> u32 {
    let wanted = wanted & cx.shared::<Shared>().security.readable(port);
    (0..PORT)
        .filter(|n| wanted >> n & 1 != 0)
        .fold(0, |levels, n| levels | u32::from(pin_read(cx, port * PORT + n, BY_PORT, false)) << n)
}

/// Have the output bits of `port` be `value`.
fn out_write(port: usize, value: u32, cx: &mut BusCx) {
    let changed = bits(port, cx, |pin| pin.out) ^ value;
    for n in (0..PORT).filter(|n| changed >> n & 1 != 0) {
        pin_change(cx, port * PORT + n, |pin| pin.out = value >> n & 1 != 0);
    }
}

/// Have the directions of `port` be `value`.
fn dir_write(port: usize, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
    if value & !bits(port, cx, Pin::is_bonded) != 0 {
        return Err(Refused::Unmodelled("an output on a pin that the package does not have"));
    }
    let changed = bits(port, cx, |pin| pin.dir) ^ value;
    for n in (0..PORT).filter(|n| changed >> n & 1 != 0) {
        pin_change(cx, port * PORT + n, |pin| pin.dir = value >> n & 1 != 0);
    }
    Ok(())
}

/// The bits of an access of `size`.
fn mask(size: Size) -> u32 {
    u32::MAX >> (32 - 8 * size.bytes())
}

impl Block for Gpio {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.narrow_read(offset, Size::Word, cx)
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.narrow_write(offset, Size::Word, value, cx)
    }

    fn narrow_read(&mut self, offset: u32, size: Size, cx: &mut BusCx) -> Result<u32, Refused> {
        let at = At::new(offset)?;
        port_check(at.port(), cx)?;
        let (register, port, shift) = match at {
            At::Bytes(first) => {
                let pins = 0..size.bytes() as usize;
                return Ok(
                    pins.fold(0, |value, n| value | u32::from(level(first + n, cx)) << (8 * n))
                );
            }
            At::Word(pin) => return Ok(if level(pin, cx) { mask(size) } else { 0 }),
            At::Port(register, port, shift) => (register, port, shift),
        };
        let wanted = mask(size) << shift;
        let value = match register {
            DIR => bits(port, cx, |pin| pin.dir),
            MASK => cx.shared::<Shared>().pads.mask[port],
            PIN => levels(port, wanted, cx),
            MPIN => {
                let hidden = cx.shared::<Shared>().pads.mask[port];
                levels(port, wanted & !hidden, cx)
            }
            SET => bits(port, cx, |pin| pin.out),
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
        let at = At::new(offset)?;
        port_check(at.port(), cx)?;
        let (register, port, shift) = match at {
            // Bits 7 to 1 are "ignored on write".
            At::Bytes(first) => {
                for n in 0..size.bytes() as usize {
                    pin_change(cx, first + n, |pin| pin.out = value >> (8 * n) & 1 != 0);
                }
                return Ok(());
            }
            At::Word(pin) => {
                pin_change(cx, pin, |pin| pin.out = value != 0);
                return Ok(());
            }
            At::Port(register, port, shift) => (register, port, shift),
        };
        let (value, written) = (value << shift, mask(size) << shift);
        let out = bits(port, cx, |pin| pin.out);
        let dir = bits(port, cx, |pin| pin.dir);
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

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        unreachable!("PRESETCTRL0 resets each port by itself")
    }
}
