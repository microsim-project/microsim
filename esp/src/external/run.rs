//! What the controllers do on the pins.

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::Level;

use super::spi::{Pace, Sent, Transfer};
use super::{CYCLES, External, WORD, Work};
use crate::Shared;
use crate::pads::{self, Input, Output};

// The signals of the controllers, by number (table 5.11-1).
const SPIQ: usize = 0;
const SPID: usize = 1;
const SPIHD: usize = 2;
const SPIWP: usize = 3;
const SPICLK: usize = 4;
const SPICS0: usize = 5;

/// The data lines, from that with the lowest bit of a transfer on several.
const LINES: [usize; 4] = [SPID, SPIQ, SPIWP, SPIHD];

/// The cycles from a miss to the one in which SPI0 takes its transfer on. With
/// them a load of a block's first word takes the 555 cycles that it took an
/// ESP32-C3 of revision 0.4, with SPICLK at 20 MHz and the CPU at 160 MHz.
const MISS: u64 = 21;

/// An output that a peripheral leaves to the flash.
const RELEASED: Output = Output { level: false, is_enabled: false };

/// The outputs of the controllers and what they were last, and the time of the
/// chip select.
struct Wires<'a> {
    cx: &'a Cx<External>,
    outputs: [Output; 6],
    /// The level of SPIWP while it has no data.
    wp: bool,
    /// The first cycle at which the chip select may go low again.
    free: u64,
}

fn level(level: bool) -> Output {
    Output { level, is_enabled: true }
}

impl Wires<'_> {
    fn put(&mut self, changes: &[(usize, Output)]) {
        let changed = changes.iter().filter(|&&(signal, output)| self.outputs[signal] != output);
        let changed: Vec<_> = changed.copied().collect();
        if changed.is_empty() {
            return;
        }
        self.cx.access(|_, bus| {
            for &(signal, output) in &changed {
                pads::flash_output_set(bus, signal, output);
            }
        });
        for (signal, output) in changed {
            self.outputs[signal] = output;
        }
    }

    /// Put `out` on the data lines, as in [`LINES`].
    fn lines_put(&mut self, out: [Output; 4]) {
        self.put(&[0, 1, 2, 3].map(|line| (LINES[line], out[line])));
    }

    /// The data lines with the lowest `width` bits of `bits` on them.
    fn sending(&self, bits: u32, width: u32) -> [Output; 4] {
        let mut out = self.receiving(1);
        for (line, out) in out.iter_mut().enumerate().take(width as usize) {
            *out = level(bits >> line & 1 != 0);
        }
        out
    }

    /// The data lines while the flash sends on `width` of them.
    fn receiving(&self, width: u32) -> [Output; 4] {
        match width {
            4 => [RELEASED; 4],
            _ => [RELEASED, RELEASED, level(self.wp), level(true)],
        }
    }

    /// One period of SPICLK, which starts now, with `out` on the data lines.
    /// Returns what is on them at its end.
    async fn cycle(&mut self, pace: Pace, out: [Output; 4], width: Option<u32>) -> u32 {
        let start = self.cx.now();
        self.lines_put(out);
        self.cx.until(start + pace.low).await;
        self.put(&[(SPICLK, level(true))]);
        self.cx.until(start + pace.period()).await;
        let received = width.map_or(0, |width| self.sample(width));
        self.put(&[(SPICLK, level(false))]);
        received
    }

    /// What the flash sends on `width` lines now. On one line that is SPIQ.
    fn sample(&self, width: u32) -> u32 {
        let signals = match width {
            1 => &[SPIQ][..],
            _ => &LINES[..width as usize],
        };
        self.cx.access(|_, bus| {
            signals
                .iter()
                .enumerate()
                .fold(0, |bits, (bit, &signal)| bits | u32::from(input(bus, signal)) << bit)
        })
    }

    async fn send(&mut self, pace: Pace, Sent { value, bits, width }: Sent) {
        for clock in (0..bits / width).rev() {
            let out = self.sending(value >> (width * clock), width);
            self.cycle(pace, out, None).await;
        }
    }

    /// Carry out `transfer`, and return what it reads. If it is `for_cache`,
    /// that goes there too.
    async fn transfer(&mut self, transfer: &Transfer, for_cache: bool) -> Vec<u8> {
        let Transfer { pace, command, address, dummy, dummy_out, .. } = *transfer;
        self.wp = transfer.wp;
        self.cx.until(self.free).await;
        // The cycle in which the controller takes the transfer on.
        self.cx.clocks(CYCLES).await;
        self.put(&[(SPICS0, level(false)), (SPIWP, level(self.wp))]);
        self.cx.clocks(transfer.setup * pace.period()).await;
        for phase in [command, address].into_iter().flatten() {
            self.send(pace, phase).await;
        }
        let (read, width) = transfer.read;
        for _ in 0..dummy {
            let mut out = self.receiving(width);
            if let Some([d, q]) = dummy_out {
                [out[0], out[1]] = [level(d), level(q)];
            }
            self.cycle(pace, out, None).await;
        }
        let (write, write_width) = &transfer.write;
        for &byte in write {
            self.send(pace, Sent { value: byte.into(), bits: 8, width: *write_width }).await;
        }
        let out = self.receiving(width);
        let mut data = Vec::with_capacity(read);
        for _ in 0..read {
            let mut byte = 0;
            for _ in 0..8 / width {
                byte = byte << width | self.cycle(pace, out, Some(width)).await;
            }
            data.push(byte as u8);
            if for_cache && data.len().is_multiple_of(WORD) {
                let word = *data.last_chunk().expect("the word is there");
                if let Some(value) = self.cx.regs(|external| external.word_arrive(word)) {
                    let access = self.cx.deferred().await;
                    self.cx.answer(access, Ok(value));
                }
            }
        }
        self.cx.clocks(transfer.hold * pace.period()).await;
        self.idle();
        self.free = self.cx.now() + CYCLES * transfer.idle;
        data
    }

    /// The pins without a transfer.
    fn idle(&mut self) {
        self.put(&[(SPICS0, level(true)), (SPICLK, level(false))]);
        self.lines_put(self.receiving(1));
    }
}

/// The level of the input signal `signal`.
fn input(bus: &mut BusCx, signal: usize) -> bool {
    let (net, input, is_inverted) = match bus.shared::<Shared>().pads.input(signal) {
        Input::Constant(level) => return level,
        Input::Pin { net, input, is_inverted } => (net, input, is_inverted),
    };
    let time = bus.time();
    let level = bus.nets.reading_at(input, time);
    if let Some(finding) = Finding::unclear_input(level, net, time, "the flash's data") {
        bus.report(finding);
    }
    (level == Level::High) != is_inverted
}

/// Run the controllers and the cache for as long as the chip runs.
pub(crate) async fn run(cx: Cx<External>) {
    // As a reset leaves them.
    let outputs = pads::FLASH_IDLE;
    let mut wires = Wires { cx: &cx, outputs, wp: true, free: 0 };
    loop {
        match cx.regs(External::work_take) {
            None => cx.written().await,
            Some(Work::Fill { transfer, is_miss }) => {
                if is_miss {
                    cx.clocks(MISS).await;
                }
                wires.transfer(&transfer, true).await;
            }
            Some(Work::Refused(fault)) => cx.fault(fault),
            Some(Work::Command(transfer)) => {
                let data = wires.transfer(&transfer, false).await;
                cx.clocks(transfer.wait * transfer.pace.period()).await;
                cx.regs(|external| external.spi[1].command_end(&transfer, &data));
            }
        }
    }
}
