//! The DMA of the OTG_HS, which does for the FIFOs what firmware does without
//! it: RM0456 rev 7 sections 73.14.3 and 73.15.4.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::Time;
use microsim_proto::Context;

use super::bus::act;
use super::endpoint::{self, Endpoint};
use super::fifo::{Entry, Status, words};
use super::registers::DMAEN;
use super::{Regs, host, undefined};
use crate::full_speed::host::becomes;
use crate::master::data_access;
use crate::{Shared, gtzc};

/// What a buffer is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Owner {
    In(usize),
    Out(usize),
    Channel(usize),
}

/// What the DMA is doing.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Dma {
    /// The endpoint or the channel of the packet that it reads from the receive
    /// FIFO.
    receives: usize,
    /// The IN endpoint or the channel whose packet it is fetching, and the
    /// bytes that it has yet to fetch of it.
    fetches: Option<(usize, u32)>,
    /// The one that it fetched a packet for last.
    last: usize,
    /// It has met an error on the bus as a device, and makes no more accesses.
    /// As a host that is the end of the transfer alone.
    has_failed: bool,
}

/// A word that the DMA moves. One that has been received has a value.
#[derive(Clone, Copy, Debug)]
struct Beat {
    owner: Owner,
    address: u32,
    value: Option<u32>,
}

impl Regs {
    /// Whether the DMA is on.
    pub(super) fn has_dma(&self) -> bool {
        self.gahbcfg & DMAEN != 0
    }

    /// Whether there is a transfer, or something in a FIFO.
    pub(super) fn is_transferring(&self) -> bool {
        let is_enabled = |endpoint: &Endpoint| endpoint.is_enabled;
        self.ins.iter().chain(&self.outs).any(is_enabled)
            || !self.receive.is_empty()
            || !self.transmit.iter().all(super::Transmit::is_empty)
            || self.host.is_transferring()
    }

    /// Check that the transmit FIFO of IN endpoint `n` holds a packet, which
    /// the DMA needs: section 73.11.3, "the minimum RAM space required for each
    /// IN endpoint Transmit FIFO is the maximum packet size".
    pub(super) fn dma_fifo_check(&self, n: usize) -> Result<(), PeripheralFault> {
        let endpoint = &self.ins[n];
        let size = endpoint.most(n).min(endpoint.bytes);
        if self.has_dma() && self.transmit[endpoint.fifo()].config >> 16 < words(size as usize) {
            return undefined("a transmit FIFO of the OTG_HS too small for a packet, with its DMA");
        }
        Ok(())
    }

    /// Forget what was fetched of a packet for IN endpoint or channel `n`, as
    /// its transfer starts anew or its FIFO is flushed.
    pub(super) fn dma_fetch_drop(&mut self, n: usize) {
        self.dma.fetches.take_if(|(of, _)| *of == n);
    }

    /// The register with the address of a buffer.
    fn buffer_mut(&mut self, owner: Owner) -> &mut u32 {
        match owner {
            Owner::In(n) => &mut self.ins[n].dma,
            Owner::Out(n) => &mut self.outs[n].dma,
            Owner::Channel(n) => &mut self.channel_mut(n).dma,
        }
    }

    /// Whether the DMA can take the first entry of the receive FIFO. A SETUP
    /// waits for a buffer, which endpoint 0 has with EPENA.
    fn is_readable(&self) -> bool {
        let needs_buffer = |entry: &Entry| entry.status == Status::Setup;
        let has_entry = |entry: &Entry| !needs_buffer(entry) || self.outs[0].is_enabled;
        self.receive.is_reading() || self.receive.first().is_some_and(has_entry)
    }

    /// The bytes of the next packet that the DMA can fetch for IN endpoint or
    /// channel `n`.
    fn packet_size(&self, n: usize) -> Option<u32> {
        if self.host.is_on {
            return self.host_packet_due(n);
        }
        let endpoint = &self.ins[n];
        let size = endpoint.most(n).min(endpoint.bytes);
        let wants = self.is_sending(n) && size > 0;
        (wants && self.transmit[endpoint.fifo()].takes(size as usize)).then_some(size)
    }

    /// Whether the transfer of IN endpoint or channel `n` is still going on.
    /// EPDIS, a SETUP or a reset of the USB may have ended it.
    fn is_sending(&self, n: usize) -> bool {
        match self.host.is_on {
            true => self.host_goes_on(n),
            false => self.ins[n].is_enabled && !self.ins[n].is_stale,
        }
    }

    /// The next packet that the DMA fetches, for one after the other in turns.
    fn packet_due(&self) -> Option<(usize, u32)> {
        let count = if self.host.is_on { self.channels_count() } else { self.ins.len() };
        let mut turns = (1..=count).map(|after| (self.dma.last + after) % count);
        turns.find_map(|n| Some((n, self.packet_size(n)?)))
    }

    /// Whether the DMA has something to do.
    fn has_dma_work(&self) -> bool {
        let is_on = self.has_dma() && !self.dma.has_failed;
        is_on
            && (self.is_readable()
                || self.dma.fetches.is_some()
                || self.host.is_on && self.request_due().is_some()
                || self.packet_due().is_some())
    }

    /// Begin the next access, if what is next needs one.
    fn beat(&mut self, cx: &BusCx) -> Result<Option<Beat>, PeripheralFault> {
        if self.is_readable() {
            if !self.receive.is_reading() {
                self.dma.receives = self.receive.first().map_or(0, |entry| entry.endpoint);
                self.status_pop()?;
                if !self.receive.is_reading() {
                    return Ok(None);
                }
            }
            let n = self.dma.receives;
            let owner = if self.host.is_on { Owner::Channel(n) } else { Owner::Out(n) };
            let value = Some(self.data_read()?);
            return Ok(Some(Beat { owner, address: *self.buffer_mut(owner), value }));
        }
        if self.host.is_on
            && let Some(n) = self.request_due()
        {
            self.request_post(n, cx)?;
            return Ok(None);
        }
        let fetches = self.dma.fetches.filter(|&(n, _)| self.is_sending(n));
        self.dma.fetches = fetches.or_else(|| self.packet_due());
        let Some((n, _)) = self.dma.fetches else { return Ok(None) };
        self.dma.last = n;
        let owner = if self.host.is_on { Owner::Channel(n) } else { Owner::In(n) };
        Ok(Some(Beat { owner, address: *self.buffer_mut(owner), value: None }))
    }

    /// The access is over, with what was read.
    fn beat_end(
        &mut self,
        beat: Beat,
        answer: Option<u32>,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some(answer) = answer else {
            match beat.owner {
                Owner::In(n) => self.ins[n].flags |= endpoint::AHBERR,
                Owner::Out(n) => self.outs[n].flags |= endpoint::AHBERR,
                Owner::Channel(n) => {
                    self.channel_mut(n).end(host::AHBERR);
                    self.channel_over(n);
                }
            }
            self.dma.has_failed = !self.host.is_on;
            return Ok(());
        };
        // "This register is incremented on every AHB transaction", unless
        // firmware has just given it another buffer.
        let buffer = self.buffer_mut(beat.owner);
        if *buffer == beat.address {
            *buffer = beat.address.wrapping_add(4);
        }
        let Some((n, left)) = self.dma.fetches.filter(|_| beat.value.is_none()) else {
            return Ok(());
        };
        self.dma.fetches = left.checked_sub(4).filter(|&left| left > 0).map(|left| (n, left));
        match self.host.is_on {
            _ if !self.is_sending(n) => Ok(()),
            true => self.host_data_write(n, answer, cx),
            false => self.data_write(n, answer),
        }
    }
}

/// Move the data between the FIFOs and the memory, a word for each cycle of
/// HCLK.
// TODO: measure on hardware. Bursts and other masters may make it slower.
pub(super) async fn run(cx: Cx<Regs>) {
    loop {
        // The other tasks give it work, and have this one looked at after them.
        becomes(cx, Regs::has_dma_work).await;
        cycle(cx).await;
        while cx.regs(|regs| regs.has_dma_work()) {
            if let Err(fault) = step(cx).await {
                cx.fault(fault);
            }
            // This has the others see what it did, too.
            cycle(cx).await;
        }
    }
}

/// Wait for a cycle of HCLK.
async fn cycle(cx: Cx<Regs>) {
    let hclk = cx.access(|_, bus| bus.shared::<Shared>().clocks.hclk());
    let span = Time::from_ps(1_000_000_000_000u64.div_ceil(hclk));
    Context::until(&cx, Context::now(&cx) + span).await;
}

async fn step(cx: Cx<Regs>) -> Result<(), PeripheralFault> {
    let Some(beat) = act(cx, |regs, bus| regs.beat(bus))? else { return Ok(()) };
    if !beat.address.is_multiple_of(4) {
        return undefined("a buffer for the DMA of the OTG_HS that does not start at a word");
    }
    let Beat { address, value, .. } = beat;
    let answer = data_access(&cx, gtzc::OTG, address, Size::Word, value).await;
    act(cx, |regs, bus| regs.beat_end(beat, answer, bus))
}
