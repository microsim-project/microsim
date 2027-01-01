//! What the DMA2D does on the bus.

use std::collections::VecDeque;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::Size;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;

use super::pixel::{Input, Output, blended};
use super::{ABORT, Area, CTCIF, DT, EN, Mode, Regs, SUSP, TCIF, TEIF, TWIF, field, reg};
use crate::Shared;

/// What START in one of the registers has started.
#[derive(Clone)]
pub(super) enum Job {
    Transfer(Box<Transfer>),
    /// The automatic loading of a CLUT.
    Clut {
        layer: usize,
        address: u32,
        entries: u32,
        is_24_bit: bool,
    },
}

/// A transfer, as the registers had it when it started.
#[derive(Clone)]
pub(super) struct Transfer {
    pub mode: Mode,
    pub pixels: u32,
    pub lines: u32,
    /// The images of the foreground and the background, if they are read.
    pub areas: [Option<Area>; 2],
    pub inputs: [Input; 2],
    pub output: Area,
    pub format: Output,
    /// DMA2D_OCOLR.
    pub colour: u32,
    /// The bytes are swapped two by two.
    pub swaps: bool,
}

impl Transfer {
    /// Whether it looks the colours of a layer up in its CLUT.
    pub fn uses_clut(&self, layer: usize) -> bool {
        self.mode != Mode::Copy && self.areas[layer].is_some() && self.inputs[layer].uses_clut()
    }
}

/// Why a job ends before its time.
enum End {
    Aborted,
    /// An error on the bus.
    Error,
    Fault(PeripheralFault),
}

impl From<PeripheralFault> for End {
    fn from(fault: PeripheralFault) -> End {
        End::Fault(fault)
    }
}

/// Do the jobs as they come.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    loop {
        let Some(job) = cx.regs(|regs| regs.job.clone()) else {
            cx.written().await;
            continue;
        };
        let mut port = Port { cx, last: cx.now() };
        let (ended, flag) = match job {
            Job::Transfer(transfer) => (transfer_run(&mut port, &transfer).await, TCIF),
            Job::Clut { layer, address, entries, is_24_bit } => {
                let bits = if is_24_bit { 24 } else { 32 };
                (clut_load(&mut port, layer, address, entries, bits).await, CTCIF)
            }
        };
        let flags = match ended {
            Ok(()) => flag,
            Err(End::Aborted) => 0,
            Err(End::Error) => TEIF,
            Err(End::Fault(fault)) => {
                cx.fault(fault);
                0
            }
        };
        cx.access(|regs, bus| regs.end(flags, bus));
    }
}

/// The master port on the bus.
struct Port {
    cx: Cx<Regs>,
    /// The cycle of the last access.
    last: u64,
}

impl Port {
    /// Wait until the next access may be: a cycle after the last one, or more
    /// with the dead time of DMA2D_AMTCR, and not while SUSP is set.
    async fn turn(&mut self) -> Result<(), End> {
        loop {
            let (cr, amtcr) = self.cx.regs(|regs| (regs.get(reg::CR), regs.get(reg::AMTCR)));
            if cr & ABORT != 0 {
                return Err(End::Aborted);
            }
            if cr & SUSP != 0 {
                self.cx.written().await;
                continue;
            }
            let dead = if amtcr & EN != 0 { field(amtcr, DT) } else { 0 };
            let next = self.last + 1 + u64::from(dead);
            if self.cx.now() >= next {
                return Ok(());
            }
            first([self.cx.until(next), self.cx.written()]).await;
        }
    }

    /// Make an access, and return what was read.
    async fn access(&mut self, addr: u32, size: Size, value: Option<u32>) -> Result<u32, End> {
        self.turn().await?;
        let cx = self.cx;
        // Section 3.5.4: the GTZC gives a master the rights of its registers.
        let rights = cx.access(|regs, bus| bus.shared::<Shared>().u5.gtzc.master(regs.source));
        let answer = match value {
            Some(value) => cx.bus_write_as(rights, addr, size, value).await.map(|()| 0),
            None => cx.bus_read_as(rights, addr, size).await,
        };
        self.last = cx.now();
        answer.map_err(|_| End::Error)
    }
}

/// The largest access at `address` with `left` bytes to go.
fn size_of(address: u32, left: u32) -> Size {
    match (address % 4, left) {
        (0, 4..) => Size::Word,
        (0 | 2, 2..) => Size::Half,
        _ => Size::Byte,
    }
}

/// Reads the bytes of a line.
struct Reader {
    address: u32,
    left: u32,
    bytes: VecDeque<u8>,
    /// The upper half of a byte with two pixels.
    half: Option<u32>,
}

impl Reader {
    fn new(address: u32, left: u32) -> Reader {
        Reader { address, left, bytes: VecDeque::new(), half: None }
    }

    async fn byte(&mut self, port: &mut Port) -> Result<u8, End> {
        loop {
            if let Some(byte) = self.bytes.pop_front() {
                return Ok(byte);
            }
            let size = size_of(self.address, self.left);
            let value = port.access(self.address, size, None).await?;
            self.bytes.extend(&value.to_le_bytes()[..size.bytes() as usize]);
            self.address = self.address.wrapping_add(size.bytes());
            self.left -= size.bytes();
        }
    }

    /// A pixel of `bits`. Of two in a byte, the first is the lower one (table
    /// 159).
    async fn pixel(&mut self, port: &mut Port, bits: u32) -> Result<u32, End> {
        if bits == 4 {
            if let Some(half) = self.half.take() {
                return Ok(half);
            }
            let byte = u32::from(self.byte(port).await?);
            self.half = Some(byte >> 4);
            return Ok(byte & 0xF);
        }
        let mut pixel = 0;
        for shift in (0..bits).step_by(8) {
            pixel |= u32::from(self.byte(port).await?) << shift;
        }
        Ok(pixel)
    }
}

/// Writes the bytes of a line.
struct Writer {
    address: u32,
    left: u32,
    bytes: VecDeque<u8>,
    /// The first byte of a pair that is swapped, or `None` between two, if they
    /// are at all.
    pair: Option<Option<u8>>,
}

impl Writer {
    fn new(address: u32, left: u32, swaps: bool) -> Writer {
        Writer { address, left, bytes: VecDeque::new(), pair: swaps.then_some(None) }
    }

    async fn byte(&mut self, port: &mut Port, byte: u8) -> Result<(), End> {
        match &mut self.pair {
            None => self.bytes.push_back(byte),
            Some(first) => match first.take() {
                None => *first = Some(byte),
                Some(first) => self.bytes.extend([byte, first]),
            },
        }
        loop {
            let size = size_of(self.address, self.left);
            let bytes = size.bytes() as usize;
            if self.left == 0 || self.bytes.len() < bytes {
                return Ok(());
            }
            let taken = self.bytes.drain(..bytes).rev();
            let value = taken.fold(0, |value, byte| value << 8 | u32::from(byte));
            port.access(self.address, size, Some(value)).await?;
            self.address = self.address.wrapping_add(size.bytes());
            self.left -= size.bytes();
        }
    }
}

async fn transfer_run(port: &mut Port, transfer: &Transfer) -> Result<(), End> {
    let (mut areas, mut output) = (transfer.areas, transfer.output);
    for line in 1..=transfer.lines {
        let mut readers = areas.map(|area| area.map(|area| Reader::new(area.address, area.line)));
        let mut writer = Writer::new(output.address, output.line, transfer.swaps);
        if transfer.mode == Mode::Copy {
            let reader = readers[0].as_mut().expect("a copy has a source");
            for _ in 0..output.line {
                let byte = reader.byte(port).await?;
                writer.byte(port, byte).await?;
            }
        } else {
            for _ in 0..transfer.pixels {
                let pixel = pixel(port, transfer, &areas, &mut readers).await?;
                for &byte in &pixel.to_le_bytes()[..output.bits as usize / 8] {
                    writer.byte(port, byte).await?;
                }
            }
        }
        port.cx.regs(|regs| {
            if regs.get(reg::LWR) == line {
                regs.flag(TWIF);
            }
        });
        areas.iter_mut().flatten().for_each(Area::next);
        output.next();
    }
    Ok(())
}

/// The next pixel of the output.
async fn pixel(
    port: &mut Port,
    transfer: &Transfer,
    areas: &[Option<Area>; 2],
    readers: &mut [Option<Reader>; 2],
) -> Result<u32, End> {
    if transfer.mode == Mode::Fill {
        return Ok(transfer.format.fixed(transfer.colour));
    }
    let mut colours = [[0; 4]; 2];
    for layer in 0..if transfer.mode.blends() { 2 } else { 1 } {
        let raw = match (&areas[layer], &mut readers[layer]) {
            (Some(area), Some(reader)) => reader.pixel(port, area.bits).await?,
            _ => 0,
        };
        colours[layer] = transfer.inputs[layer].convert(raw)?;
    }
    let [foreground, background] = colours;
    let colour = if transfer.mode.blends() { blended(foreground, background) } else { foreground };
    Ok(transfer.format.convert(colour))
}

/// Load a CLUT, whose entries have `bits`.
async fn clut_load(
    port: &mut Port,
    layer: usize,
    address: u32,
    entries: u32,
    bits: u32,
) -> Result<(), End> {
    let mut reader = Reader::new(address, entries * bits / 8);
    for entry in 0..entries as usize {
        let value = reader.pixel(port, bits).await?;
        let alpha = if bits == 24 { 0xFF << 24 } else { 0 };
        port.cx.regs(|regs| regs.cluts[layer].set(entry, value | alpha));
    }
    Ok(())
}
