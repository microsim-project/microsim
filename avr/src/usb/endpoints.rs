//! The USB controller's endpoints and the DPRAM they take their banks from,
//! Atmel-7766J sections 21.9 and 22.3 to 22.18.
//!
//! Modelled at the registers: selecting, enabling, configuring and resetting
//! endpoints, the allocation of their memory, and the CPU's side of an IN
//! endpoint's banks, which it fills and hands over to be sent. No packet is
//! sent or received: an OUT endpoint's banks stay empty, an IN endpoint's
//! banks stay busy once handed over, and the data toggles stay 0.
//!
//! Not modelled, and a fault when used: isochronous endpoints, and the
//! transfers of a control endpoint, its UEINTX, UEDATX and byte count.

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
pub(super) const UESTA0X_RESERVED: u8 = 1 << 4;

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

/// UEIENX's bits, section 22.18.2: bit 5 is reserved.
pub(super) const UEIENX_BITS: u8 = !(1 << 5);

/// What accessing the transfers of a control endpoint faults with.
pub(super) const CONTROL: &str = "the USB control endpoint's transfers (UEINTX, UEDATX, UEBCX)";

/// What accessing UEDATX of an endpoint that cannot be used faults with.
pub(super) const INACTIVE: &str = "UEDATX of a USB endpoint that is not enabled, allocated and configured (UECONX EPEN, \
     UECFG1X ALLOC, UESTA0X CFGOK) or is held in reset (UERST)";

/// The DPRAM of a controller, and the endpoints that take their banks from
/// it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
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
#[derive(Clone, Debug, Default)]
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

    /// Whether a bank holds bytes written by the CPU or received.
    fn holds_data(&self) -> bool {
        self.filling.as_ref().is_some_and(|bank| !bank.is_empty()) || !self.busy.is_empty()
    }

    /// Whether the CPU can write to the bank it has: RWAL of an IN endpoint.
    /// Section 22.18.2: it is "never set if STALLRQ is set".
    fn writable(&self) -> bool {
        self.filling.as_ref().is_some_and(|bank| bank.len() < usize::from(self.size()))
            && self.uecon & UECONX_STALLRQ == 0
    }

    /// Reset the endpoint's banks, and the flags and status of UEINTX and
    /// UESTA1X (section 22.3).
    fn clear(&mut self) {
        self.flags = 0;
        self.filling = None;
        self.busy.clear();
        self.bank = 0;
    }

    /// Give the CPU a free bank of an IN endpoint if it has none, raising
    /// TXINI and FIFOCON at `cycle`. Section 22.14: "The TXINI bit is set by
    /// hardware when the current bank becomes free", and "The FIFOCON bit is
    /// set at the same time." A bank is free once the endpoint is
    /// configured: the model has TXINI set then.
    fn offer(&mut self, cycle: u64) {
        if self.filling.is_none() && self.busy.len() < usize::from(self.banks()) {
            self.filling = Some(Vec::new());
            self.flags |= UEINTX_TXINI | UEINTX_FIFOCON;
            self.raised_at = cycle;
        }
    }

    /// The endpoint's interrupt, EPINTx: a flag of UEINTX with its enable in
    /// UEIENX (figure 22-5). OVERFI and UNDERFI, which FLERRE enables, are
    /// of isochronous endpoints, which the model does not have.
    fn interrupt(&self) -> bool {
        self.flags & self.ueien & UEINTX_INTERRUPTS != 0
    }
}

/// The endpoints of a controller.
#[derive(Clone, Debug)]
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
    /// adds that its data toggle is cleared, which is 0 in the model.
    ///
    /// The model takes "disabled" as clearing EPEN does, which keeps the
    /// endpoints' configuration and memory (section 22.6).
    pub fn bus_reset(&mut self, cycle: u64) {
        self.endpoints[0].clear();
        for n in 1..self.endpoints.len() {
            self.endpoints[n].uecon &= !UECONX_EPEN;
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

    /// Fault where the transfers of endpoint `n` are accessed while it
    /// is an active control endpoint.
    fn transfers(&self, n: usize) -> Result<(), PeripheralFault> {
        if self.active(n) && self.endpoints[n].is_control() {
            Err(PeripheralFault::Unmodelled { what: CONTROL })
        } else {
            Ok(())
        }
    }

    /// Bring endpoint `n`'s banks in line with whether it is active at
    /// `cycle`: an endpoint that is not loses its banks, and an active IN
    /// endpoint has a free bank for the CPU where one is free.
    fn settle(&mut self, n: usize, cycle: u64) {
        let active = self.active(n);
        let endpoint = &mut self.endpoints[n];
        if !active {
            endpoint.clear();
        } else if endpoint.is_in() && !endpoint.is_control() {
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

    /// Whether endpoint `n`'s memory overlaps that of another allocated
    /// endpoint. Section 21.9: "a memory conflict appear, in that both
    /// Endpoint 4 and 5 use a common area. The data of those endpoints are
    /// potentially lost."
    fn conflicts(&self, n: usize) -> bool {
        let endpoint = &self.endpoints[n];
        let end = endpoint.start + endpoint.length();
        self.endpoints.iter().enumerate().any(|(m, other)| {
            m != n
                && other.allocated()
                && other.start < end
                && endpoint.start < other.start + other.length()
        })
    }

    /// The endpoint interrupts, EPINT6 to EPINT0 of UEINT (section 22.18.2).
    fn epint(&self) -> u8 {
        let interrupts = self.endpoints.iter().enumerate();
        interrupts
            .filter(|(_, endpoint)| endpoint.interrupt())
            .fold(0u8, |bits, (n, _)| bits | 1 << n)
    }

    /// Whether the endpoints request the USB Endpoint interrupt at the
    /// instruction boundary at `cycle`. A flag raised at one clock edge is
    /// seen from the next edge on.
    pub fn interrupt(&self, cycle: u64) -> bool {
        self.endpoints.iter().any(|endpoint| endpoint.interrupt() && endpoint.raised_at < cycle)
    }

    /// Read the register at `addr`, one of UEINTX to UEINT.
    pub fn read(&self, addr: u16) -> Result<u8, PeripheralFault> {
        let n = self.selected();
        let endpoint = &self.endpoints[n];
        Ok(match addr {
            UENUM => self.uenum,
            UERST => self.uerst,
            UECONX => endpoint.uecon,
            UECFG0X => endpoint.uecfg0,
            UECFG1X => endpoint.uecfg1,
            // DTSEQ is 0: no packet has been sent or received.
            UESTA0X => {
                let cfgok = if endpoint.cfgok { UESTA0X_CFGOK } else { 0 };
                cfgok | endpoint.busy.len() as u8
            }
            // CTRLDIR is 0: no SETUP has been received. CURRBK is "all
            // endpoints except Control endpoint".
            UESTA1X => {
                if endpoint.is_control() {
                    0
                } else {
                    endpoint.bank
                }
            }
            UEIENX => endpoint.ueien,
            UEINTX => {
                self.transfers(n)?;
                let rwal = if endpoint.writable() { UEINTX_RWAL } else { 0 };
                endpoint.flags | rwal
            }
            UEDATX => {
                self.transfers(n)?;
                if !self.active(n) {
                    return Err(PeripheralFault::Undefined { what: INACTIVE });
                }
                // The datasheet has the CPU write an IN endpoint's banks and
                // read an OUT endpoint's.
                if endpoint.is_in() {
                    return Err(PeripheralFault::Undefined {
                        what: "reading UEDATX of a USB IN endpoint",
                    });
                }
                return Err(PeripheralFault::Undefined {
                    what: "reading UEDATX with no data in the USB endpoint's bank (UEINTX RWAL)",
                });
            }
            UEBCLX | UEBCHX => {
                self.transfers(n)?;
                let count = endpoint.filling.as_ref().map_or(0, Vec::len) as u16;
                if addr == UEBCLX { count as u8 } else { (count >> 8) as u8 }
            }
            UEINT => self.epint(),
            _ => unreachable!("not a USB endpoint register: {addr:#x}"),
        })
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
                self.write_uecon(n, value, cycle);
            }
            UECFG0X => {
                reserved(UECFG0X_EPTYPE | UECFG0X_EPDIR, "setting a reserved bit of UECFG0X")?;
                self.write_uecfg0(n, value)?;
            }
            UECFG1X => {
                reserved(UECFG1X_BITS, "setting a reserved bit of UECFG1X")?;
                self.write_uecfg1(n, value, cycle)?;
            }
            // OVERFI and UNDERFI, which software can only clear, are of
            // isochronous endpoints, which the model does not have. The
            // other bits are read-only.
            UESTA0X => reserved(!UESTA0X_RESERVED, "setting a reserved bit of UESTA0X")?,
            UEIENX => {
                reserved(UEIENX_BITS, "setting a reserved bit of UEIENX")?;
                self.endpoints[n].ueien = value;
            }
            UEINTX => {
                self.transfers(n)?;
                self.write_ueint(n, value, cycle)?;
            }
            UEDATX => {
                self.transfers(n)?;
                self.write_uedat(n, value)?;
            }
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
    /// RSTDT, which resets the data toggle, 0 in the model. Section 22.6:
    /// clearing EPEN "acts as an endpoint reset" that keeps the endpoint's
    /// configuration and memory.
    fn write_uecon(&mut self, n: usize, value: u8, cycle: u64) {
        let endpoint = &mut self.endpoints[n];
        let stallrq = if value & UECONX_STALLRQC != 0 {
            0
        } else {
            (endpoint.uecon | value) & UECONX_STALLRQ
        };
        endpoint.uecon = stallrq | value & UECONX_EPEN;
        self.settle(n, cycle);
    }

    /// Write UECFG0X of endpoint `n`.
    ///
    /// Section 22.18.2: EPDIR sets "an IN direction for bulk, interrupt or
    /// isochronous endpoints", and the datasheet does not say what it does
    /// for a control endpoint: setting it on one faults. So does changing
    /// the type or direction of an endpoint whose memory is allocated, which
    /// the activation flow of section 22.6 does not do.
    fn write_uecfg0(&mut self, n: usize, value: u8) -> Result<(), PeripheralFault> {
        let endpoint = &mut self.endpoints[n];
        if value & UECFG0X_EPTYPE == EPTYPE_ISOCHRONOUS {
            return Err(PeripheralFault::Unmodelled {
                what: "USB isochronous endpoints (UECFG0X EPTYPE)",
            });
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
    fn write_uecfg1(&mut self, n: usize, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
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
    fn write_ueint(&mut self, n: usize, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        let endpoint = &mut self.endpoints[n];
        let flags = endpoint.flags & (value | UEINTX_FIFOCON);
        if !endpoint.is_in() {
            // An OUT endpoint's FIFOCON is set only as a bank is received,
            // which does not happen in the model.
            endpoint.flags = flags;
            return Ok(());
        }
        let release = endpoint.flags & UEINTX_FIFOCON != 0 && value & UEINTX_FIFOCON == 0;
        if release && flags & UEINTX_TXINI != 0 {
            return Err(PeripheralFault::Undefined {
                what: "clearing FIFOCON before TXINI (UEINTX)",
            });
        }
        let kill = value & UEINTX_KILLBK != 0;
        if kill && endpoint.busy.is_empty() {
            return Err(PeripheralFault::Undefined {
                what: "killing a bank of a USB IN endpoint with no busy bank (UEINTX KILLBK)",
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
    fn write_uedat(&mut self, n: usize, value: u8) -> Result<(), PeripheralFault> {
        if !self.active(n) {
            return Err(PeripheralFault::Undefined { what: INACTIVE });
        }
        if self.conflicts(n) {
            return Err(PeripheralFault::Undefined {
                what: "using a USB endpoint whose memory overlaps another's (UECFG1X ALLOC)",
            });
        }
        let endpoint = &mut self.endpoints[n];
        if !endpoint.is_in() {
            return Err(PeripheralFault::Undefined {
                what: "writing UEDATX of a USB OUT endpoint",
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
        if let Some(bank) = &mut endpoint.filling {
            bank.push(value);
        }
        Ok(())
    }
}

impl Endpoint {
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

    /// Kill the last bank handed over, as setting KILLBK does (section
    /// 22.18.2), "Cleared by hardware when the bank is killed", at once in
    /// the model. Where the CPU had no bank, the killed one becomes its
    /// bank, free, and TXINI is set as for any bank that becomes free.
    fn kill(&mut self, cycle: u64) {
        self.busy.pop();
        if self.filling.is_none() && self.banks() == 2 {
            self.bank ^= 1;
        }
        self.offer(cycle);
    }
}
