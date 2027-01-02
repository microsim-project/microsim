//! The timing generator of the LTDC, what it makes of the layers, and their
//! fetches.

use std::future::poll_fn;
use std::task::Poll;

use microsim_core::peripheral::Size;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, Square};
use microsim_core::sim::{Time, first, join};
use microsim_core::units::Frequency;
use microsim_core::{Finding, PeripheralFault};

use super::layer::Burst;
use super::lines::{Driven, Levels};
use super::{DEPOL, HSPOL, LINE, PCPOL, Position, RELOAD, Regs, TRANSFER_ERROR, UNDERRUN, VSPOL};
use crate::dma2d::pixel::channels;
use crate::{gtzc, master, supply};

const BY: &str = "the LTDC";

/// The format of LTDC_BCCR for [`channels`].
const RGB888: u32 = 1;

pub(super) async fn behaviour(cx: Cx<Regs>) {
    // In this order, a pixel that makes room in a FIFO has it filled at once.
    join(scan(cx), fetch(cx)).await;
}

/// Wait until the LTDC is enabled, or not.
async fn when(cx: Cx<Regs>, is_enabled: bool) {
    loop {
        let written = cx.written();
        if cx.regs(|regs| regs.is_enabled()) == is_enabled {
            return;
        }
        written.await;
    }
}

async fn scan(cx: Cx<Regs>) {
    let mut driven = Driven::new(cx.regs(|regs| regs.lines.clone()));
    driven.set(cx.regs(|regs| regs.blank()), &cx);
    loop {
        when(cx, true).await;
        driven.set(cx.regs(|regs| regs.blank()), &cx);
        cx.until(cx.now() + 1).await;
        clock_start(cx);
        let mut next = cx.now();
        while cx.regs(|regs| regs.is_enabled()) {
            let now = cx.now();
            next = if now < next {
                // What was written may change the next pixel, and not this one.
                now + 1
            } else {
                match cx.regs(|regs| regs.pixel(now)) {
                    Ok(levels) => driven.set(levels, &cx),
                    Err(fault) => cx.fault(fault),
                }
                if let Some((driver, drive)) = cx.regs(Regs::trigger) {
                    cx.drive(driver, drive);
                }
                cx.regs(|regs| regs.next(now))
            };
            first([cx.until(next), cx.written()]).await;
        }
        let (clock, idle) = cx.regs(|regs| (regs.lines.clock, regs.gcr & PCPOL == 0));
        cx.drive(clock, if idle { Drive::High } else { Drive::Low });
        driven.set(cx.regs(|regs| regs.blank()), &cx);
        cx.access(|regs, bus| {
            regs.running_since = None;
            regs.layers.iter_mut().for_each(super::Layer::stop);
            regs.note(bus);
        });
    }
}

/// Start LCD_CLK with the edge at which the first pixel comes.
fn clock_start(cx: Cx<Regs>) {
    let now = cx.now();
    let (hz, edge) = cx.nets(|_, clock| (clock.hz(), clock.time_of_edge(now)));
    let (clock, rises) = cx.regs(|regs| (regs.lines.clock, regs.gcr & PCPOL != 0));
    let half = Time::from_ps(1_000_000_000_000 / hz / 2);
    // The outputs change at the rising edge with PCPOL set, and at the falling
    // one otherwise.
    let from = if rises { edge } else { edge + half };
    cx.drive(clock, Drive::Clock(Square::new(Frequency::from_hz(hz), from)));
    cx.access(|regs, bus| {
        // DS13543 rev 3 and DS13633 rev 3 table 117. The model takes the faster
        // clock and the shorter time without a voltage, and the limit with 20
        // pF, as it does not know the load.
        let is_low = matches!(supply::vdd(bus), Some(..2_700_000));
        let (fastest, valid) = if is_low { (66_500_000, 7_500) } else { (116_000_000, 2_500) };
        if hz > fastest {
            bus.report(Finding::clock_frequency(regs.lines.clock_net, edge, BY));
        }
        regs.lines.delay_set(Time::from_ps(valid));
        regs.running_since = Some(now);
        regs.has_run = true;
    });
}

impl Regs {
    /// The levels of the lines for a position and a colour. HSYNC, VSYNC and DE
    /// are active high with HSPOL, VSPOL and, as DE is a "Not data enable",
    /// without DEPOL.
    fn levels(&self, [hsync, vsync, de]: [bool; 3], colour: Option<u32>) -> Levels {
        let has = |polarity| self.gcr & polarity != 0;
        Levels::new([hsync == has(HSPOL), vsync == has(VSPOL), de != has(DEPOL)], colour)
    }

    /// The lines without a picture.
    fn blank(&self) -> Levels {
        self.levels([false; 3], None)
    }

    /// Make the pixel at `cycle`, with what comes with it.
    fn pixel(&mut self, cycle: u64) -> Result<Levels, PeripheralFault> {
        let position = self.position(cycle);
        if position.0 == 0 {
            self.line_start(position.1)?;
        }
        let [hsync, vsync] = self.timings.is_sync(position);
        let is_active = self.timings.is_active(position) == [true; 2];
        let colour = if is_active { self.colour(position)? } else { None };
        Ok(self.levels([hsync, vsync, is_active], colour))
    }

    fn line_start(&mut self, line: u32) -> Result<(), PeripheralFault> {
        if line == self.lipcr {
            self.isr |= LINE;
        }
        // "at the beginning of the first line after the active display area".
        if line == self.timings.blanking() && std::mem::take(&mut self.reloads) {
            self.reload();
            self.isr |= RELOAD;
        }
        if line == 0 {
            self.frames += 1;
            let (porch, active) = (self.timings.back_porch(), self.timings.active());
            for layer in &mut self.layers {
                layer.frame_start((porch.0 + 1, active.0), (porch.1 + 1, active.1))?;
            }
        }
        Ok(())
    }

    /// The colour at a position of the active area.
    fn colour(&mut self, position: Position) -> Result<Option<u32>, PeripheralFault> {
        let mut colour = Some(channels(self.bccr, RGB888));
        let mut underruns = false;
        for layer in &mut self.layers {
            colour = layer.blend(colour, position, &mut underruns)?;
        }
        if underruns {
            self.isr |= UNDERRUN;
        }
        Ok(colour.map(|[_, red, green, blue]| red << 16 | green << 8 | blue))
    }

    /// The cycle of the next pixel that may differ from the one at `cycle`.
    fn next(&self, cycle: u64) -> u64 {
        let position = self.position(cycle);
        let (sync, porch) = (self.timings.sync().0, self.timings.back_porch().0);
        let (active, total) = (self.timings.active().0, self.timings.total().0);
        let next = match position.0 {
            x if x <= sync => sync,
            x if x <= porch => porch,
            x if x <= active => {
                // A run of pixels of one colour costs as much as one.
                let is_active = self.timings.is_active(position)[1];
                let runs =
                    self.layers.iter().filter(|_| is_active).map(|layer| layer.run(position));
                active.min(x.saturating_add(runs.min().unwrap_or(u32::MAX)))
            }
            _ => total,
        };
        cycle + u64::from(next + 1 - position.0)
    }
}

/// Fill the FIFOs of the layers, a burst at a time, that of the emptier one
/// first.
async fn fetch(cx: Cx<Regs>) {
    loop {
        let (layer, frame, Burst { address, words }) = poll_fn(|_| {
            // `scan` wakes the peripheral for each pixel.
            cx.regs(|regs| {
                let layers = regs.layers.iter().enumerate();
                let rooms = layers.filter_map(|(index, layer)| Some((layer.room()?, index)));
                let Some((_, index)) = rooms.min() else { return Poll::Pending };
                match regs.layers[index].burst() {
                    Some(burst) => Poll::Ready((index, regs.frames, burst)),
                    None => Poll::Pending,
                }
            })
        })
        .await;
        for word in 0..words {
            let address = address.wrapping_add(4 * word);
            let value = master::data_access(&cx, gtzc::LTDC, address, Size::Word, None).await;
            let is_wanted = cx.regs(|regs| {
                if value.is_none() {
                    regs.isr |= TRANSFER_ERROR;
                }
                let is_wanted = regs.frames == frame;
                if is_wanted {
                    regs.layers[layer].word(value);
                }
                is_wanted
            });
            if !is_wanted {
                break;
            }
        }
    }
}
