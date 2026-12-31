//! The Timer/Counter Output Compare Pin Mux of the ATtiny441, 841 and 828.
//!
//! Doc8495H section 12.12.4: TOCPMSA1 and TOCPMSA0 route one of the timers'
//! compare outputs to each of the pins TOCC0 to TOCC7. The even ones have OC0B,
//! OC1B or OC2B, and the odd ones OC0A, OC1A or OC2A (table 12-7). Section
//! 12.12.5: TOCPMCOE enables each pin's output.
//!
//! The ATtiny828 has two timers, and either output of both on every pin
//! (doc8371A section 12.11.4).
//!
//! TCCR1D of the ATtiny87 and 167 does the same for the two outputs of
//! Timer/Counter1, which have four pins each: OC1AU to OC1AX and OC1BU to OC1BX
//! (DS40002167A section 12.11.4). There is nothing to select, and an enabled
//! pin whose COM1x is 0 is the port's: "if either of the COM1A/B[1:0] bits are
//! set and if OCnxi respective bit is set" (section 12.8.1).
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]). Each timer
//! drives OCnx on a net of the chip's own while COMnx connects it, and this
//! passes the selected one on to the pin's port, whose value it overrides
//! (tables 10-4 and 10-6). DDRx still decides whether the pin is an output.
//!
//! # Not modelled
//!
//! An enabled channel of TOCPMCOE whose COMnx is 0 faults, once its pin is an
//! output. Section 12.12.5 has the bits enable the channel "regardless if the
//! output compare mode is selected, or not", but tables 11-2 to 11-7 and 12-2
//! to 12-4 have "Normal port operation, OCnA disconnected" with COMnx at 0.
// TODO: measure on hardware what such a pin has.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};

use crate::layout::{Layout, ModelledRegister};

#[cfg(test)]
mod tests;

/// The pins, TOCC0 to TOCC7.
pub const CHANNELS: usize = 8;

// Data-space addresses, as on the ATtiny841.
const TOCPMCOE: u16 = 0x66;
const TOCPMSA0: u16 = 0x67;
const TOCPMSA1: u16 = 0x68;

/// The registers the model implements.
pub const REGISTERS: [ModelledRegister; 3] = [
    ModelledRegister { name: "TOCPMCOE", bytes: &[TOCPMCOE], reset: Some(0) },
    ModelledRegister { name: "TOCPMSA0", bytes: &[TOCPMSA0], reset: Some(0) },
    ModelledRegister { name: "TOCPMSA1", bytes: &[TOCPMSA1], reset: Some(0) },
];

/// The register of the ATtiny87 and 167.
pub const TCCR1D_REGISTER: [ModelledRegister; 1] =
    [ModelledRegister { name: "TCCR{n}D", bytes: &[TOCPMCOE], reset: Some(0) }];

/// Their outputs, from bit 0 of TCCR1D on, as the description names them.
pub const TCCR1D_OUTPUTS: [&str; CHANNELS] =
    ["OCAU", "OCAV", "OCAW", "OCAX", "OCBU", "OCBV", "OCBW", "OCBX"];

/// The nets the multiplexer connects.
#[derive(Clone, Debug)]
pub struct Wires {
    /// OCnA and OCnB of each of the timers, which it drives while COMnx
    /// connects them. With one timer it is TCCR1D's.
    pub compares: Vec<[NetId; 2]>,
    /// For each TOCCn, the driver of its pin's port value, and the net that is
    /// high while DDRx makes the pin an output.
    pub pins: [(DriverId, NetId); CHANNELS],
}

/// The multiplexer's registers.
#[derive(Clone, Debug)]
pub struct Regs {
    layout: Layout,
    enabled: u8,
    /// TOCPMSA1 and TOCPMSA0.
    select: u16,
}

pub type Tocpm = Async<Regs>;

/// The multiplexer with its registers where `layout` has them, on `wires`.
pub fn placed(layout: Layout, wires: Wires) -> Tocpm {
    Async::new(Regs { layout, enabled: 0, select: 0 }, move |cx| behaviour(cx, wires.clone()))
}

async fn behaviour(cx: Cx<Regs>, wires: Wires) {
    let mut driven = [Drive::HighZ; CHANNELS];
    loop {
        for (channel, &(driver, output)) in wires.pins.iter().enumerate() {
            let compare = cx.regs(|regs| regs.compare(channel, &wires));
            let drive = match compare.map(|net| cx.level(net)) {
                Some(Level::High) => Drive::High,
                Some(Level::Low) => Drive::Low,
                Some(_) if wires.compares.len() > 1 && cx.level(output) == Level::High => {
                    cx.fault(PeripheralFault::Undefined {
                        what: "a pin with TOCCnOE set in TOCPMCOE while COMnx of its compare \
                               output is 0",
                    });
                    Drive::HighZ
                }
                None | Some(_) => Drive::HighZ,
            };
            if drive != driven[channel] {
                driven[channel] = drive;
                cx.drive(driver, drive);
            }
        }
        // Only what an enabled channel follows can change a pin.
        let enabled: Vec<NetId> = (0..CHANNELS)
            .filter_map(|channel| {
                let net = cx.regs(|regs| regs.compare(channel, &wires))?;
                Some([net, wires.pins[channel].1])
            })
            .flatten()
            .collect();
        let changes = enabled.into_iter().map(|net| cx.changed(net));
        first(std::iter::once(cx.written()).chain(changes)).await;
    }
}

impl Regs {
    /// The net of the compare output on TOCC`channel`, if that is enabled.
    fn compare(&self, channel: usize, wires: &Wires) -> Option<NetId> {
        if self.enabled & 1 << channel == 0 {
            return None;
        }
        let select = usize::from(self.select >> (2 * channel) & 0b11);
        Some(match wires.compares[..] {
            [timer1] => timer1[channel / 4],
            // The table of doc8371A section 12.11.4: OC0A, OC0B, OC1A and OC1B.
            [timer0, timer1] => [timer0, timer1][select >> 1][select & 1],
            // Doc8495H table 12-7: 00 is Timer/Counter0, 01 Timer/Counter1, and
            // 1X Timer/Counter2.
            _ => wires.compares[select.min(2)][1 - channel % 2],
        })
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let [select0, select1] = self.select.to_le_bytes();
        Ok(u32::from(match self.layout.model(addr as u16) {
            TOCPMCOE => self.enabled,
            TOCPMSA0 => select0,
            TOCPMSA1 => select1,
            _ => unreachable!("not a register of the multiplexer: {addr:#x}"),
        }))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let value = value as u8;
        let [select0, select1] = self.select.to_le_bytes();
        match self.layout.model(addr as u16) {
            TOCPMCOE => self.enabled = value,
            TOCPMSA0 => self.select = u16::from_le_bytes([value, select1]),
            TOCPMSA1 => self.select = u16::from_le_bytes([select0, value]),
            _ => unreachable!("not a register of the multiplexer: {addr:#x}"),
        }
        Ok(())
    }
}

impl Registers for Regs {}
