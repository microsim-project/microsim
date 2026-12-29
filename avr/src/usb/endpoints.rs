//! The USB controller's endpoints and the DPRAM they take their banks from,
//! Atmel-7766J sections 21.9 and 22.3 to 22.18.
//!
//! Modelled at the registers: selecting, enabling, configuring and resetting
//! endpoints, the allocation of their memory, and the CPU's side of their
//! banks. [`transactions`] has the host's side.
//!
//! A control endpoint has one bank for both directions. The model keeps what
//! was received apart from what is to be sent, as the firmware can hand over
//! the empty packet of a status stage before the host has sent the last of its
//! data (section 22.12.1).

pub mod transactions;

use std::collections::VecDeque;
use std::ops::Range;

use super::{
    PeripheralFault, UEBCHX, UEBCLX, UECFG0X, UECFG1X, UECONX, UEDATX, UEIENX, UEINT, UEINTX,
    UENUM, UERST, UESTA0X, UESTA1X,
};

/// UENUM's EPNUM, the selected endpoint, section 22.18.2. Bits 7 to 3 are
/// reserved.
pub(super) const UENUM_EPNUM: u8 = 0b111;

// Bits of UECONX, section 22.18.2. Bits 7, 6, 2 and 1 are reserved.
pub(super) const UECONX_STALLRQ: u8 = 1 << 5;
pub(super) const UECONX_STALLRQC: u8 = 1 << 4;
pub(super) const UECONX_RSTDT: u8 = 1 << 3;
pub(super) const UECONX_EPEN: u8 = 1;
pub(super) const UECONX_BITS: u8 = UECONX_STALLRQ | UECONX_STALLRQC | UECONX_RSTDT | UECONX_EPEN;

// Bits of UECFG0X, section 22.18.2. Bits 5 to 1 are reserved.
pub(super) const UECFG0X_EPTYPE: u8 = 0b11 << 6;
pub(super) const EPTYPE_CONTROL: u8 = 0;
pub(super) const EPTYPE_ISOCHRONOUS: u8 = 0b01 << 6;
pub(super) const UECFG0X_EPDIR: u8 = 1;

// Bits of UECFG1X, section 22.18.2. Bits 7 and 0 are reserved.
pub(super) const UECFG1X_EPSIZE: u8 = 0b111 << 4;
pub(super) const UECFG1X_EPBK: u8 = 0b11 << 2;
pub(super) const UECFG1X_ALLOC: u8 = 1 << 1;
/// EPBK's reserved values, 1xb.
pub(super) const EPBK_RESERVED: u8 = 0b10 << 2;
pub(super) const UECFG1X_BITS: u8 = UECFG1X_EPSIZE | UECFG1X_EPBK | UECFG1X_ALLOC;

// Bits of UESTA0X, section 22.18.2: CFGOK, OVERFI and UNDERFI, bit 4
// reserved, then DTSEQ and NBUSYBK.
pub(super) const UESTA0X_CFGOK: u8 = 1 << 7;
pub(super) const UESTA0X_OVERFI: u8 = 1 << 6;
pub(super) const UESTA0X_UNDERFI: u8 = 1 << 5;
pub(super) const UESTA0X_RESERVED: u8 = 1 << 4;

/// UESTA1X's CTRLDIR, section 22.18.2: 1 after a SETUP whose data goes to the
/// host.
pub(super) const UESTA1X_CTRLDIR: u8 = 1 << 2;

// Bits of UEINTX, section 22.18.2. Bit 2 is RXOUTI on an OUT endpoint and
// KILLBK on an IN endpoint.
pub(super) const UEINTX_FIFOCON: u8 = 1 << 7;
pub(super) const UEINTX_NAKINI: u8 = 1 << 6;
pub(super) const UEINTX_RWAL: u8 = 1 << 5;
pub(super) const UEINTX_NAKOUTI: u8 = 1 << 4;
pub(super) const UEINTX_RXSTPI: u8 = 1 << 3;
pub(super) const UEINTX_RXOUTI: u8 = 1 << 2;
pub(super) const UEINTX_KILLBK: u8 = 1 << 2;
pub(super) const UEINTX_STALLEDI: u8 = 1 << 1;
pub(super) const UEINTX_TXINI: u8 = 1;

/// The flags of UEINTX that UEIENX enables, each with its enable at the
/// same bit (figure 22-5).
pub(super) const UEINTX_INTERRUPTS: u8 =
    UEINTX_NAKINI | UEINTX_NAKOUTI | UEINTX_RXSTPI | UEINTX_RXOUTI | UEINTX_STALLEDI | UEINTX_TXINI;

/// UEIENX's FLERRE, which enables OVERFI and UNDERFI.
pub(super) const UEIENX_FLERRE: u8 = 1 << 7;

/// UEIENX's bits, section 22.18.2: bit 5 is reserved.
pub(super) const UEIENX_BITS: u8 = !(1 << 5);

/// What reading UEDATX faults with where there is nothing to read.
pub(super) const NO_DATA: &str =
    "reading UEDATX with no data in the USB endpoint's bank (UEINTX RWAL)";

/// What accessing UEDATX of an endpoint that cannot be used faults with.
pub(super) const INACTIVE: &str = "UEDATX of a USB endpoint that is not enabled, allocated and configured (UECONX EPEN, \
     UECFG1X ALLOC, UESTA0X CFGOK) or is held in reset (UERST)";

/// What asking an isochronous endpoint for a STALL faults with.
pub(super) const ISOCHRONOUS_STALL: &str =
    "requesting a STALL of a USB isochronous endpoint (UECONX STALLRQ)";

/// When a flag was raised that the registers have yet to take up.
const UNSEEN: u64 = u64::MAX;

/// The DPRAM of a controller, and the endpoints that take their banks from
/// it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Dpram {
    /// In bytes.
    pub size: u16,
    /// What each endpoint can have, from endpoint 0 on.
    pub endpoints: &'static [Limit],
    /// The EPSIZE values that are not reserved, from 000 on: 8 bytes and
    /// each double that.
    pub sizes: u8,
}

/// The largest bank an endpoint can have, and the most banks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limit {
    /// In bytes.
    pub size: u16,
    pub banks: u8,
}

impl Dpram {
    /// The DPRAM of the ATmega16U4 and ATmega32U4: 832 bytes (section 21.1),
    /// endpoint 0 of up to 64 bytes, endpoint 1 of up to 256 bytes "in
    /// ping-pong mode", two banks, and endpoints 2 to 6 of up to 64 bytes in
    /// two banks (section 22.1). Section 22.18.2: EPSIZE 110 is 512 bytes,
    /// and 111 is reserved.
    pub fn as_on_the_atmega32u4() -> Self {
        const SMALL: Limit = Limit { size: 64, banks: 2 };
        const ENDPOINTS: [Limit; 7] = [
            Limit { size: 64, banks: 1 },
            Limit { size: 256, banks: 2 },
            SMALL,
            SMALL,
            SMALL,
            SMALL,
            SMALL,
        ];
        Dpram { size: 832, endpoints: &ENDPOINTS, sizes: 7 }
    }

    /// The DPRAM of the ATmega8U2, ATmega16U2 and ATmega32U2: 176 bytes,
    /// endpoint 0 of up to 64 bytes, endpoints 1 and 2 of up to 64 bytes in
    /// one bank, and endpoints 3 and 4 of up to 64 bytes "with ping-pong
    /// mode", two banks. Atmel-7799E sections 20.1 and 21.1, and table 21-3:
    /// EPSIZE 011 is 64 bytes, and 100 to 111 are reserved.
    pub fn as_on_the_atmega16u2() -> Self {
        const ONE: Limit = Limit { size: 64, banks: 1 };
        const TWO: Limit = Limit { size: 64, banks: 2 };
        Dpram { size: 176, endpoints: &[ONE, ONE, ONE, TWO, TWO], sizes: 4 }
    }
}

/// One of the controller's endpoints.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct Endpoint {
    /// UECONX's EPEN and STALLRQ, the bits that read back.
    uecon: u8,
    uecfg0: u8,
    uecfg1: u8,
    ueien: u8,
    /// UEINTX's FIFOCON and interrupt flags. RWAL follows from the banks.
    flags: u8,
    /// UESTA0X's CFGOK, worked out when ALLOC is set.
    cfgok: bool,
    /// Where its memory starts in the DPRAM, while ALLOC is set.
    start: u16,
    /// The bank the CPU has, while it has one, with the bytes written.
    filling: Option<Vec<u8>>,
    /// The banks handed over to be sent, in the order they were written.
    busy: Vec<Vec<u8>>,
    /// The first of `busy` was sent, and the host has not acknowledged it.
    sent: bool,
    /// The packets received, without the bytes that the CPU has read. The
    /// first is in the CPU's bank.
    received: VecDeque<VecDeque<u8>>,
    /// Whether the next data packet to the host is DATA1.
    in_toggle: bool,
    /// Whether the next data packet from the host is DATA1.
    out_toggle: bool,
    /// Whether the last data packet received in each bank was DATA1.
    received_toggles: [bool; 2],
    /// UESTA0X's OVERFI and UNDERFI.
    errors: u8,
    /// UESTA1X's CTRLDIR.
    to_host: bool,
    /// The host has begun the status stage of a control read.
    status: bool,
    /// UESTA1X's CURRBK.
    bank: u8,
    /// The cycle at which a flag was last raised.
    raised_at: u64,
}

impl Endpoint {
    /// The size of a bank, from EPSIZE.
    fn size(&self) -> u16 {
        8 << ((self.uecfg1 & UECFG1X_EPSIZE) >> 4)
    }

    /// The number of banks, from EPBK.
    fn banks(&self) -> u8 {
        1 + ((self.uecfg1 & UECFG1X_EPBK) >> 2)
    }

    /// The bytes of DPRAM it takes while allocated.
    fn length(&self) -> u16 {
        self.size() * u16::from(self.banks())
    }

    fn allocated(&self) -> bool {
        self.uecfg1 & UECFG1X_ALLOC != 0
    }

    fn is_in(&self) -> bool {
        self.uecfg0 & UECFG0X_EPDIR != 0
    }

    fn is_control(&self) -> bool {
        self.uecfg0 & UECFG0X_EPTYPE == EPTYPE_CONTROL
    }

    fn is_isochronous(&self) -> bool {
        self.uecfg0 & UECFG0X_EPTYPE == EPTYPE_ISOCHRONOUS
    }

    /// Whether a bank holds bytes written by the CPU or received.
    fn holds_data(&self) -> bool {
        self.filling.as_ref().is_some_and(|bank| !bank.is_empty())
            || !self.busy.is_empty()
            || !self.received.is_empty()
    }

    /// Where bank `bank` is in the DPRAM.
    fn place_of(&self, bank: usize) -> Range<usize> {
        let size = usize::from(self.size());
        let start = usize::from(self.start) + bank * size;
        start..start + size
    }

    /// The bank `after` the one CURRBK has, or before it if negative.
    fn bank_at(&self, after: isize) -> usize {
        (isize::from(self.bank as i8) + after).rem_euclid(self.banks() as isize) as usize
    }

    /// The parts of the DPRAM that hold data: what was written of a bank to
    /// be sent, and all of a bank with a packet received until it is free.
    fn held(&self) -> impl Iterator<Item = Range<usize>> {
        let written = |bank: usize, length: usize| {
            let start = self.place_of(bank).start;
            start..start + length
        };
        // CURRBK is the bank after those handed over, whether or not it is
        // free.
        let busy = self.busy.iter().enumerate().map(move |(i, bank)| {
            let before = self.busy.len() as isize - i as isize;
            written(self.bank_at(-before), bank.len())
        });
        let filling = self.filling.iter().map(move |bank| written(self.bank_at(0), bank.len()));
        let received = (0..self.received.len()).map(|i| self.place_of(self.bank_at(i as isize)));
        busy.chain(filling).chain(received).filter(|held| !held.is_empty())
    }

    /// Whether the CPU can write to the bank it has: RWAL of an IN endpoint.
    /// Section 22.18.2: it is "never set if STALLRQ is set".
    fn writable(&self) -> bool {
        self.filling.as_ref().is_some_and(|bank| bank.len() < usize::from(self.size()))
            && self.uecon & UECONX_STALLRQ == 0
    }

    /// Whether the CPU can read from the bank it has: RWAL of an OUT endpoint,
    /// which is "never set if STALLRQ is set, or in case of error" (section
    /// 22.18.2). The model takes only OVERFI for one: after UNDERFI, and after
    /// a CRC error of an isochronous endpoint, the CPU can read the bank.
    // TODO: check on hardware which errors clear RWAL.
    fn readable(&self) -> bool {
        self.received.front().is_some_and(|bank| !bank.is_empty())
            && self.uecon & UECONX_STALLRQ == 0
            && self.errors & UESTA0X_OVERFI == 0
    }

    /// Reset the endpoint's banks, and the flags and status of UEINTX, UESTA0X
    /// and UESTA1X (section 22.3): "The data toggle field remains unchanged."
    fn clear(&mut self) {
        self.flags = 0;
        self.filling = None;
        self.busy.clear();
        self.sent = false;
        self.received.clear();
        self.errors = 0;
        self.to_host = false;
        self.status = false;
        self.bank = 0;
    }

    /// Have the next data packet of either direction be DATA0.
    fn toggles_clear(&mut self) {
        self.in_toggle = false;
        self.out_toggle = false;
        self.received_toggles = [false; 2];
    }

    /// Raise `flags` of UEINTX at `cycle`.
    fn raise(&mut self, flags: u8, cycle: u64) {
        self.flags |= flags;
        self.raised_at = cycle;
    }

    /// Raise `flag` of UESTA0X, OVERFI or UNDERFI, for the registers to take
    /// up.
    fn error(&mut self, flag: u8) {
        self.errors |= flag;
        self.raised_at = UNSEEN;
    }

    /// Give the CPU a free bank of an IN endpoint if it has none, raising
    /// TXINI and FIFOCON at `cycle`. Section 22.14: "The TXINI bit is set by
    /// hardware when the current bank becomes free", and "The FIFOCON bit is
    /// set at the same time." A bank is free once the endpoint is
    /// configured: the model has TXINI set then.
    ///
    /// Section 22.12 has TXINI of a control endpoint "set when the bank is
    /// ready to accept a new IN packet", so not while it holds a SETUP that the
    /// firmware has yet to acknowledge, nor once the host has ended the data
    /// stage. FIFOCON of one is "always 0".
    fn offer(&mut self, cycle: u64) {
        let ready = !self.is_control() || self.received.is_empty() && !self.status;
        if ready && self.filling.is_none() && self.busy.len() < usize::from(self.banks()) {
            self.filling = Some(Vec::new());
            let fifocon = if self.is_control() { 0 } else { UEINTX_FIFOCON };
            self.raise(UEINTX_TXINI | fifocon, cycle);
        }
    }

    /// Tell the CPU of the packet received in the bank it has, raising RXOUTI
    /// and, but for a control endpoint, FIFOCON at `cycle`.
    fn present(&mut self, cycle: u64) {
        let fifocon = if self.is_control() { 0 } else { UEINTX_FIFOCON };
        self.raise(UEINTX_RXOUTI | fifocon, cycle);
    }

    /// The endpoint's interrupt, EPINTx: a flag of UEINTX with its enable in
    /// UEIENX (figure 22-5). FLERRE enables OVERFI and UNDERFI.
    fn interrupt(&self) -> bool {
        self.flags & self.ueien & UEINTX_INTERRUPTS != 0
            || self.errors != 0 && self.ueien & UEIENX_FLERRE != 0
    }

    /// UESTA0X's DTSEQ. Section 22.18.2: "For OUT transfer, this value
    /// indicates the last data toggle received on the current bank. For IN
    /// transfer, it indicates the Toggle that will be used for the next packet
    /// to be sent." The model has a control endpoint follow CTRLDIR.
    fn dtseq(&self) -> u8 {
        let to_host = if self.is_control() { self.to_host } else { self.is_in() };
        u8::from(if to_host {
            self.in_toggle
        } else {
            self.received_toggles[usize::from(self.bank)]
        })
    }
}

/// The endpoints of a controller.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Endpoints {
    dpram: Dpram,
    uenum: u8,
    uerst: u8,
    endpoints: Vec<Endpoint>,
}

impl Endpoints {
    /// The endpoints as after reset, taking their memory from `dpram`.
    pub fn new(dpram: Dpram) -> Self {
        let endpoints = vec![Endpoint::default(); dpram.endpoints.len()];
        Endpoints { dpram, uenum: 0, uerst: 0, endpoints }
    }

    /// Reset the endpoints and free the DPRAM, as clearing USBE does
    /// (section 22.2).
    pub fn reset(&mut self) {
        *self = Endpoints::new(self.dpram);
    }

    /// A reset of the bus, as the controller hears it at `cycle`. Section 22.4:
    /// "all the endpoints are disabled", and "the default control endpoint
    /// remains configured (see "Endpoint Reset" ...)". Atmel-7799E section 21.4
    /// adds that its data toggle is cleared.
    ///
    /// The model takes "disabled" as clearing EPEN does, which keeps the
    /// endpoints' configuration and memory (section 22.6).
    pub fn bus_reset(&mut self, cycle: u64) {
        self.endpoints[0].clear();
        for n in 0..self.endpoints.len() {
            if n != 0 {
                self.endpoints[n].uecon &= !UECONX_EPEN;
            }
            self.endpoints[n].toggles_clear();
            self.settle(n, cycle);
        }
    }

    /// The selected endpoint's number.
    fn selected(&self) -> usize {
        usize::from(self.uenum)
    }

    /// Whether endpoint `n` can transfer: enabled, allocated and configured,
    /// and not held in reset. Section 22.6: "As long as the endpoint is not
    /// correctly configured (CFGOK cleared), the hardware does not
    /// acknowledge the packets sent by the host."
    fn active(&self, n: usize) -> bool {
        let endpoint = &self.endpoints[n];
        endpoint.uecon & UECONX_EPEN != 0
            && endpoint.allocated()
            && endpoint.cfgok
            && self.uerst & 1 << n == 0
    }

    /// Bring endpoint `n`'s banks in line with whether it is active at
    /// `cycle`: an endpoint that is not loses its banks, and an active IN
    /// or control endpoint has a free bank for the CPU where one is free.
    fn settle(&mut self, n: usize, cycle: u64) {
        let active = self.active(n);
        let endpoint = &mut self.endpoints[n];
        if !active {
            endpoint.clear();
        } else if endpoint.is_in() || endpoint.is_control() {
            endpoint.offer(cycle);
        }
    }

    /// Where an endpoint's memory goes when endpoint `n` is allocated: just
    /// after that of the allocated endpoint below it, or at the start.
    ///
    /// Section 21.9: the hardware "inserts it between the Pipe/Endpoints
    /// "ki-1" and "ki+1"". Where `n - 1` is not allocated, the datasheet does
    /// not say: the model takes the nearest allocated endpoint below.
    fn start_of(&self, n: usize) -> u16 {
        let below = self.endpoints[..n].iter().rev().find(|endpoint| endpoint.allocated());
        below.map_or(0, |endpoint| endpoint.start + endpoint.length())
    }

    /// Move the memory of endpoint `n + 1` to start at `start`, as allocating
    /// or freeing endpoint `n` does (section 21.9): ""ki+1" Pipe/Endpoint
    /// memory "slides" up and its data is lost", and "the "ki+2" and upper
    /// Pipe/Endpoint memory does not slide".
    ///
    /// Moving an endpoint that holds data faults, as the datasheet does not
    /// say what becomes of its banks. So does sliding past the end of the
    /// DPRAM. Nothing is changed where it faults.
    fn slide(&self, n: usize, start: u16) -> Result<Option<(usize, u16)>, PeripheralFault> {
        let Some(next) = self.endpoints.get(n + 1).filter(|next| next.allocated()) else {
            return Ok(None);
        };
        if next.start == start {
            return Ok(None);
        }
        if next.holds_data() {
            return Err(PeripheralFault::Undefined {
                what: "moving the memory of a USB endpoint that holds data (UECFG1X ALLOC)",
            });
        }
        self.fits(start, next.length())?;
        Ok(Some((n + 1, start)))
    }

    /// Fault where `length` bytes from `start` run past the end of the
    /// DPRAM. Section 22.6: "CFGOK is will not be sent if the Endpoint size
    /// parameter is bigger than the DPRAM size", but the datasheet does not
    /// say what allocating more than is left does.
    fn fits(&self, start: u16, length: u16) -> Result<(), PeripheralFault> {
        if u32::from(start) + u32::from(length) > u32::from(self.dpram.size) {
            Err(PeripheralFault::Undefined {
                what: "allocating USB endpoint memory past the end of the DPRAM (UECFG1X ALLOC)",
            })
        } else {
            Ok(())
        }
    }

    /// Fault where writing `length` bytes from `offset` into bank `bank` of
    /// endpoint `n` overwrites what a bank of another endpoint holds, as their
    /// memory overlaps.
    ///
    /// Section 21.9: "a memory conflict appear, in that both Endpoint 4 and 5
    /// use a common area. The data of those endpoints are potentially lost."
    /// The endpoints work as others do until one overwrites data of the other.
    /// The firmware of the Arduino Uno's ATmega16U2 relies on that, as it
    /// allocates endpoint 2 after 3 and 4, which share 8 bytes then.
    fn overwrite(
        &self,
        n: usize,
        bank: usize,
        offset: usize,
        length: usize,
    ) -> Result<(), PeripheralFault> {
        let start = self.endpoints[n].place_of(bank).start + offset;
        let written = start..start + length;
        let mut others = self.endpoints.iter().enumerate().filter(|&(m, _)| m != n);
        if others.any(|(_, other)| {
            other.held().any(|held| held.start < written.end && written.start < held.end)
        }) {
            return Err(PeripheralFault::Undefined {
                what: "overwriting the data of a USB endpoint whose memory overlaps another's \
                       (UECFG1X ALLOC)",
            });
        }
        Ok(())
    }

    /// The endpoint interrupts, EPINT6 to EPINT0 of UEINT (section 22.18.2).
    fn epint(&self) -> u8 {
        let interrupts = self.endpoints.iter().enumerate();
        interrupts
            .filter(|(_, endpoint)| endpoint.interrupt())
            .fold(0u8, |bits, (n, _)| bits | 1 << n)
    }

    /// Since which cycle the endpoints request the USB Endpoint interrupt.
    pub fn requested_at(&self) -> Option<u64> {
        let requests = self.endpoints.iter().filter(|endpoint| endpoint.interrupt());
        requests.map(|endpoint| endpoint.raised_at).min()
    }

    /// Whether a transaction has raised a flag that the registers have yet to
    /// take up.
    pub fn has_unseen(&self) -> bool {
        self.endpoints.iter().any(|endpoint| endpoint.raised_at == UNSEEN)
    }

    /// Have the registers take up at `cycle` the flags that transactions have
    /// raised.
    pub fn see(&mut self, cycle: u64) {
        for endpoint in &mut self.endpoints {
            if endpoint.raised_at == UNSEEN {
                endpoint.raised_at = cycle;
            }
        }
    }

    /// Read UEDATX: take a byte from the bank the CPU has, or `None` where it
    /// has no more.
    ///
    /// The datasheet has the CPU write an IN endpoint's banks and read an OUT
    /// endpoint's.
    pub fn take(&mut self) -> Result<Option<u8>, PeripheralFault> {
        let n = self.selected();
        if !self.active(n) {
            return Err(PeripheralFault::Undefined { what: INACTIVE });
        }
        let endpoint = &mut self.endpoints[n];
        if endpoint.is_in() {
            return Err(PeripheralFault::Undefined { what: "reading UEDATX of a USB IN endpoint" });
        }
        Ok(endpoint.received.front_mut().and_then(VecDeque::pop_front))
    }

    /// Read the register at `addr`, one of UEINTX to UEINT but UEDATX.
    pub fn read(&self, addr: u16) -> u8 {
        let n = self.selected();
        let endpoint = &self.endpoints[n];
        match addr {
            UENUM => self.uenum,
            UERST => self.uerst,
            UECONX => endpoint.uecon,
            UECFG0X => endpoint.uecfg0,
            UECFG1X => endpoint.uecfg1,
            UESTA0X => {
                let cfgok = if endpoint.cfgok { UESTA0X_CFGOK } else { 0 };
                let busy = endpoint.busy.len() + endpoint.received.len();
                // A control endpoint has one bank.
                let busy = busy.min(usize::from(endpoint.banks())) as u8;
                cfgok | endpoint.errors | endpoint.dtseq() << 2 | busy
            }
            // CURRBK is "all endpoints except Control endpoint".
            UESTA1X => {
                if endpoint.is_control() {
                    if endpoint.to_host { UESTA1X_CTRLDIR } else { 0 }
                } else {
                    endpoint.bank
                }
            }
            UEIENX => endpoint.ueien,
            // RWAL of a control endpoint is "always 0" (section 22.12).
            UEINTX => {
                let rwal = !endpoint.is_control() && (endpoint.writable() || endpoint.readable());
                endpoint.flags | if rwal { UEINTX_RWAL } else { 0 }
            }
            UEBCLX | UEBCHX => {
                let received = endpoint.received.front().map(VecDeque::len);
                let filled = || endpoint.filling.as_ref().map_or(0, Vec::len);
                let count = received.unwrap_or_else(filled) as u16;
                if addr == UEBCLX { count as u8 } else { (count >> 8) as u8 }
            }
            UEINT => self.epint(),
            _ => unreachable!("not a USB endpoint register: {addr:#x}"),
        }
    }

    /// Write the register at `addr`, one of UEINTX to UEINT, at `cycle`.
    ///
    /// Section 22.18.2: the reserved bits are "always 0. Do not set these
    /// bits." Setting one faults.
    pub fn write(&mut self, addr: u16, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        let reserved = |bits: u8, what| {
            if value & !bits != 0 { Err(PeripheralFault::Undefined { what }) } else { Ok(()) }
        };
        let n = self.selected();
        match addr {
            UENUM => {
                reserved(UENUM_EPNUM, "setting a reserved bit of UENUM")?;
                // Section 22.18.2: "EPNUM = 111b is forbidden".
                if usize::from(value) >= self.endpoints.len() {
                    return Err(PeripheralFault::Undefined {
                        what: "selecting a USB endpoint the controller does not have (UENUM)",
                    });
                }
                self.uenum = value;
            }
            UERST => {
                let endpoints = (1u16 << self.endpoints.len()) - 1;
                reserved(endpoints as u8, "setting a reserved bit of UERST")?;
                self.uerst = value;
                for m in 0..self.endpoints.len() {
                    self.settle(m, cycle);
                }
            }
            UECONX => {
                reserved(UECONX_BITS, "setting a reserved bit of UECONX")?;
                self.uecon_write(n, value, cycle)?;
            }
            UECFG0X => {
                reserved(UECFG0X_EPTYPE | UECFG0X_EPDIR, "setting a reserved bit of UECFG0X")?;
                self.uecfg0_write(n, value)?;
            }
            UECFG1X => {
                reserved(UECFG1X_BITS, "setting a reserved bit of UECFG1X")?;
                self.uecfg1_write(n, value, cycle)?;
            }
            // OVERFI and UNDERFI can only be cleared by software. The other
            // bits are read-only.
            UESTA0X => {
                reserved(!UESTA0X_RESERVED, "setting a reserved bit of UESTA0X")?;
                self.endpoints[n].errors &= value;
            }
            UEIENX => {
                reserved(UEIENX_BITS, "setting a reserved bit of UEIENX")?;
                self.endpoints[n].ueien = value;
            }
            UEINTX if self.endpoints[n].is_control() => {
                self.endpoints[n].control_ueint_write(value, cycle);
            }
            UEINTX => self.ueint_write(n, value, cycle)?,
            UEDATX => self.uedat_write(n, value)?,
            // Section 22.18.2: UESTA1X, the byte count and UEINT are
            // read-only.
            UESTA1X | UEBCLX | UEBCHX | UEINT => {}
            _ => unreachable!("not a USB endpoint register: {addr:#x}"),
        }
        Ok(())
    }

    /// Write UECONX of endpoint `n` at `cycle`.
    ///
    /// Section 22.11: STALLRQ is set by writing 1, and "Setting STALLRQC
    /// automatically clears the STALLRQ bit", which reads as 0. So does
    /// RSTDT, which resets the data toggle. Section 22.6: clearing EPEN "acts
    /// as an endpoint reset" that keeps the endpoint's configuration and
    /// memory, and "It resets the data toggle field".
    ///
    /// An isochronous endpoint has no handshake (USB 2.0 section 8.5.5), so no
    /// STALL to send. The datasheets do not say what STALLRQ does to one:
    /// setting it faults.
    fn uecon_write(&mut self, n: usize, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        let endpoint = &mut self.endpoints[n];
        if endpoint.is_isochronous() && value & (UECONX_STALLRQ | UECONX_STALLRQC) == UECONX_STALLRQ
        {
            return Err(PeripheralFault::Undefined { what: ISOCHRONOUS_STALL });
        }
        let stallrq = if value & UECONX_STALLRQC != 0 {
            0
        } else {
            (endpoint.uecon | value) & UECONX_STALLRQ
        };
        endpoint.uecon = stallrq | value & UECONX_EPEN;
        if value & UECONX_RSTDT != 0 || value & UECONX_EPEN == 0 {
            endpoint.toggles_clear();
        }
        self.settle(n, cycle);
        Ok(())
    }

    /// Write UECFG0X of endpoint `n`.
    ///
    /// Section 22.18.2: EPDIR sets "an IN direction for bulk, interrupt or
    /// isochronous endpoints", and the datasheet does not say what it does
    /// for a control endpoint: setting it on one faults. So does changing
    /// the type or direction of an endpoint whose memory is allocated, which
    /// the activation flow of section 22.6 does not do.
    fn uecfg0_write(&mut self, n: usize, value: u8) -> Result<(), PeripheralFault> {
        let endpoint = &mut self.endpoints[n];
        if value & UECFG0X_EPTYPE == EPTYPE_ISOCHRONOUS && endpoint.uecon & UECONX_STALLRQ != 0 {
            return Err(PeripheralFault::Undefined { what: ISOCHRONOUS_STALL });
        }
        if value & UECFG0X_EPTYPE == EPTYPE_CONTROL && value & UECFG0X_EPDIR != 0 {
            return Err(PeripheralFault::Undefined {
                what: "setting the IN direction of a USB control endpoint (UECFG0X EPDIR)",
            });
        }
        if endpoint.allocated() && value != endpoint.uecfg0 {
            return Err(PeripheralFault::Undefined {
                what: "changing the type or direction of an allocated USB endpoint (UECFG0X)",
            });
        }
        endpoint.uecfg0 = value;
        Ok(())
    }

    /// Write UECFG1X of endpoint `n` at `cycle`, allocating or freeing its
    /// memory as ALLOC changes (section 21.9).
    ///
    /// Section 22.18.2: EPSIZE 111b and EPBK 1xb are "Reserved. Do not use
    /// this configuration": using one faults. Section 22.6: "The following
    /// flow must be respected in order to activate an endpoint", which sets
    /// EPEN before ALLOC: setting ALLOC with EPEN clear faults. So does
    /// changing the size or banks while ALLOC is set, which the flow does not
    /// do either.
    fn uecfg1_write(&mut self, n: usize, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        if (value & UECFG1X_EPSIZE) >> 4 >= self.dpram.sizes {
            return Err(PeripheralFault::Undefined {
                what: "a reserved USB endpoint size (UECFG1X EPSIZE)",
            });
        }
        if value & EPBK_RESERVED != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a reserved USB endpoint bank count (UECFG1X EPBK)",
            });
        }
        let endpoint = &self.endpoints[n];
        let parameters = UECFG1X_EPSIZE | UECFG1X_EPBK;
        match (endpoint.allocated(), value & UECFG1X_ALLOC != 0) {
            (true, true) if (value ^ endpoint.uecfg1) & parameters != 0 => {
                return Err(PeripheralFault::Undefined {
                    what: "changing the size or banks of an allocated USB endpoint (UECFG1X)",
                });
            }
            (true, true) => {}
            (false, true) => self.allocate(n, value)?,
            (true, false) => {
                let slide = self.slide(n, endpoint.start)?;
                self.endpoints[n].uecfg1 = value;
                if let Some((next, start)) = slide {
                    self.endpoints[next].start = start;
                }
            }
            (false, false) => self.endpoints[n].uecfg1 = value,
        }
        self.settle(n, cycle);
        Ok(())
    }

    /// Allocate the memory of endpoint `n` as UECFG1X is written with `value`,
    /// which sets ALLOC.
    ///
    /// Section 22.18.2: CFGOK is "Set by hardware when the endpoint X size
    /// parameter (EPSIZE) and the bank parametrization (EPBK) are correct
    /// compared to the maximum FIFO capacity and the maximum number of
    /// allowed bank. This bit is updated when the bit ALLOC is set."
    fn allocate(&mut self, n: usize, value: u8) -> Result<(), PeripheralFault> {
        if self.endpoints[n].uecon & UECONX_EPEN == 0 {
            return Err(PeripheralFault::Undefined {
                what: "allocating the memory of a disabled USB endpoint (UECFG1X ALLOC, \
                       UECONX EPEN)",
            });
        }
        let start = self.start_of(n);
        let mut allocated = self.endpoints[n].clone();
        allocated.uecfg1 = value;
        allocated.start = start;
        self.fits(start, allocated.length())?;
        let slide = self.slide(n, start + allocated.length())?;
        let limit = self.dpram.endpoints[n];
        allocated.cfgok = allocated.size() <= limit.size && allocated.banks() <= limit.banks;
        // Atmel-7799E section 21.18.14: a "control endpoint can not be
        // configured in dual bank mode". The datasheets do not say what trying
        // to does where the endpoint can have two banks.
        if allocated.cfgok && allocated.is_control() && allocated.banks() == 2 {
            return Err(PeripheralFault::Undefined {
                what: "a USB control endpoint with two banks (UECFG1X EPBK)",
            });
        }
        self.endpoints[n] = allocated;
        if let Some((next, start)) = slide {
            self.endpoints[next].start = start;
        }
        Ok(())
    }

    /// Write UEINTX of endpoint `n` at `cycle`.
    ///
    /// Section 22.18.2: the interrupt flags "Shall be cleared by software.
    /// Setting by software has no effect." RWAL follows the bank. Clearing
    /// FIFOCON of an IN endpoint hands the bank over to be sent, and
    /// "Setting by software has no effect." Section 22.14: "TXINI shall
    /// always be cleared before clearing FIFOCON": a write that clears
    /// FIFOCON while TXINI stays set faults, and one that clears both is
    /// taken as clearing TXINI first.
    ///
    /// Clearing FIFOCON of an OUT endpoint frees the bank. Section 22.13.1:
    /// "RXOUTI shall always be cleared before clearing FIFOCON", which the
    /// model treats the same way.
    fn ueint_write(&mut self, n: usize, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        let endpoint = &mut self.endpoints[n];
        let flags = endpoint.flags & (value | UEINTX_FIFOCON);
        let release = endpoint.flags & UEINTX_FIFOCON != 0 && value & UEINTX_FIFOCON == 0;
        if !endpoint.is_in() {
            if release && flags & UEINTX_RXOUTI != 0 {
                return Err(PeripheralFault::Undefined {
                    what: "clearing FIFOCON before RXOUTI (UEINTX)",
                });
            }
            endpoint.flags = flags;
            if release {
                endpoint.free(cycle);
            }
            return Ok(());
        }
        if release && flags & UEINTX_TXINI != 0 {
            return Err(PeripheralFault::Undefined {
                what: "clearing FIFOCON before TXINI (UEINTX)",
            });
        }
        // Section 22.18.2: KILLBK is set "to kill the last written bank". Where
        // none is written there is nothing to kill: the USB core of the Arduino
        // Leonardo sets it on an empty endpoint each time the host configures
        // the device, and the endpoint works on hardware. The datasheet does
        // not say what it does where the CPU has written to its bank alone. An
        // ATmega32U4 on a Pro Micro board keeps those bytes.
        let kill = value & UEINTX_KILLBK != 0 && !endpoint.busy.is_empty();
        if kill && endpoint.sent && endpoint.busy.len() == 1 {
            return Err(PeripheralFault::Undefined {
                what: "killing a bank of a USB IN endpoint that is being sent (UEINTX KILLBK)",
            });
        }
        endpoint.flags = flags;
        if release {
            endpoint.release(cycle);
        }
        if kill {
            endpoint.kill(cycle);
        }
        Ok(())
    }

    /// Write `value` to UEDATX of endpoint `n`, into the bank the CPU has.
    fn uedat_write(&mut self, n: usize, value: u8) -> Result<(), PeripheralFault> {
        if !self.active(n) {
            return Err(PeripheralFault::Undefined { what: INACTIVE });
        }
        let endpoint = &self.endpoints[n];
        if !endpoint.is_in() && !endpoint.is_control() {
            return Err(PeripheralFault::Undefined {
                what: "writing UEDATX of a USB OUT endpoint",
            });
        }
        // Section 22.12.2: "When the controller detect the status stage, all
        // the data written by the CPU are erased".
        if endpoint.status {
            return Ok(());
        }
        if endpoint.is_control() && !endpoint.received.is_empty() {
            return Err(PeripheralFault::Undefined {
                what: "writing UEDATX while the USB control endpoint's bank holds a packet \
                       (UEINTX RXSTPI, RXOUTI)",
            });
        }
        // Section 22.18.2: RWAL is set when "the current bank is not full
        // i.e. the firmware can push data into the FIFO".
        if !endpoint.writable() {
            return Err(PeripheralFault::Undefined {
                what: "writing UEDATX while the USB endpoint's bank cannot be written (UEINTX \
                       RWAL)",
            });
        }
        if let Some(bank) = &endpoint.filling {
            self.overwrite(n, endpoint.bank_at(0), bank.len(), 1)?;
        }
        if let Some(bank) = &mut self.endpoints[n].filling {
            bank.push(value);
        }
        Ok(())
    }
}

impl Endpoint {
    /// Write UEINTX of a control endpoint at `cycle`, whose FIFOCON and RWAL
    /// are "irrelevant" (section 22.12).
    ///
    /// Section 22.12: RXSTPI and RXOUTI are cleared "to acknowledge the packet
    /// and to clear the endpoint bank", and TXINI "to send the packet". Section
    /// 22.12.2: once the host has begun the status stage of a read, "clearing
    /// TXINI has no effects", so nothing is sent.
    fn control_ueint_write(&mut self, value: u8, cycle: u64) {
        let cleared = self.flags & !value;
        self.flags &= value;
        if cleared & (UEINTX_RXSTPI | UEINTX_RXOUTI) != 0 {
            self.received.clear();
        }
        if cleared & UEINTX_TXINI != 0
            && let Some(bank) = self.filling.take()
            && !self.status
        {
            self.busy.push(bank);
        }
        self.offer(cycle);
    }

    /// Hand the bank the CPU has over to be sent, as clearing FIFOCON does,
    /// and move on to the next bank at `cycle` (section 22.14): "If the IN
    /// Endpoint is composed of multiple banks, this also switches to the
    /// next data bank." Where that bank is free, "TXINI is set immediately".
    fn release(&mut self, cycle: u64) {
        self.flags &= !UEINTX_FIFOCON;
        if let Some(bank) = self.filling.take() {
            self.busy.push(bank);
        }
        if self.banks() == 2 {
            self.bank ^= 1;
        }
        self.offer(cycle);
    }

    /// Free the bank of an OUT endpoint that the CPU has, as clearing FIFOCON
    /// does, and move on to the next bank at `cycle`. Section 22.13.1: "The
    /// RXOUTI and FIFOCON bits are then updated by hardware in accordance with
    /// the status of the new bank." What the CPU has not read is lost.
    fn free(&mut self, cycle: u64) {
        self.flags &= !UEINTX_FIFOCON;
        self.received.pop_front();
        if self.banks() == 2 {
            self.bank ^= 1;
        }
        if !self.received.is_empty() {
            self.present(cycle);
        }
    }

    /// Kill the last bank handed over, as setting KILLBK does (section
    /// 22.18.2), "Cleared by hardware when the bank is killed", at once in
    /// the model. Where the CPU had no bank, or one that it has not written to,
    /// the killed one becomes its bank, free, and TXINI is set as for any bank
    /// that becomes free. The datasheet does not say so, but an ATmega32U4 on a
    /// Pro Micro board has CURRBK go back to the killed bank.
    fn kill(&mut self, cycle: u64) {
        self.busy.pop();
        if self.filling.as_ref().is_none_or(Vec::is_empty) && self.banks() == 2 {
            self.bank ^= 1;
        }
        self.offer(cycle);
    }
}
