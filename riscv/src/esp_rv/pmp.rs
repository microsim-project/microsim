//! Physical memory protection: 16 regions, as the RISC-V privileged
//! architecture has them, but without priorities among them.
//!
//! ESP32-C3 TRM 1.4 section 1.8, and the RISC-V privileged architecture,
//! version 20211203, section 3.7.1. The manual refers to version 1.10 of it,
//! which has the same registers.

const REGIONS: usize = 16;

// The fields of a region's configuration byte.
const CFG_R: u8 = 1 << 0;
const CFG_W: u8 = 1 << 1;
const CFG_X: u8 = 1 << 2;
const CFG_A: u8 = 3 << 3;
const CFG_L: u8 = 1 << 7;
const A_OFF: u8 = 0 << 3;
const A_TOR: u8 = 1 << 3;
const A_NA4: u8 = 2 << 3;

/// The ones at the end of the address register of a NAPOT region of 1 GB, the
/// "maximum supported NAPOT range". Section 1.8.2.
const NAPOT_ONES_MAX: u32 = 27;

pub const PMPCFG0: u16 = 0x3A0;
pub const PMPCFG3: u16 = 0x3A3;
pub const PMPADDR0: u16 = 0x3B0;
pub const PMPADDR15: u16 = 0x3BF;

/// What an access does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    Load,
    Store,
    Fetch,
}

/// The PMP's registers.
#[derive(Clone, Debug, Default)]
pub struct Pmp {
    cfg: [u8; REGIONS],
    /// Bits 33 to 2 of an address.
    addr: [u32; REGIONS],
    /// A region is on, so that there is something to check in M-mode too.
    is_on: bool,
}

impl Pmp {
    /// Read PMP CSR `csr`.
    pub fn read(&self, csr: u16) -> u32 {
        match csr {
            PMPCFG0..=PMPCFG3 => {
                let first = 4 * usize::from(csr - PMPCFG0);
                let cfg = &self.cfg[first..first + 4];
                u32::from_le_bytes(cfg.try_into().expect("four bytes"))
            }
            PMPADDR0..=PMPADDR15 => self.addr[usize::from(csr - PMPADDR0)],
            _ => unreachable!("not a PMP CSR: {csr:#x}"),
        }
    }

    /// Write `value` to PMP CSR `csr`, or say what the manual leaves open about
    /// it. A locked region ignores it, and so does the address below a locked
    /// region that starts there.
    pub fn write(&mut self, csr: u16, value: u32) -> Result<(), &'static str> {
        let old = self.clone();
        match csr {
            PMPCFG0..=PMPCFG3 => {
                let first = 4 * usize::from(csr - PMPCFG0);
                for (i, byte) in (first..).zip(value.to_le_bytes()) {
                    if !self.is_locked(i) {
                        self.cfg[i] = byte & (CFG_L | CFG_A | CFG_X | CFG_W | CFG_R);
                    }
                }
            }
            PMPADDR0..=PMPADDR15 => {
                let i = usize::from(csr - PMPADDR0);
                let is_bottom =
                    self.cfg.get(i + 1).is_some_and(|cfg| cfg & (CFG_L | CFG_A) == CFG_L | A_TOR);
                if !self.is_locked(i) && !is_bottom {
                    self.addr[i] = value;
                }
            }
            _ => unreachable!("not a PMP CSR: {csr:#x}"),
        }
        let is_too_large = |i: usize| {
            self.cfg[i] & CFG_A == CFG_A && self.addr[i].trailing_ones() > NAPOT_ONES_MAX
        };
        if (0..REGIONS).any(is_too_large) {
            *self = old;
            return Err("a PMP region with NAPOT of more than 1 GB");
        }
        self.is_on = self.cfg.iter().any(|cfg| cfg & CFG_A != A_OFF);
        Ok(())
    }

    fn is_locked(&self, i: usize) -> bool {
        self.cfg[i] & CFG_L != 0
    }

    /// Whether region `i` has the byte address `addr`.
    fn is_match(&self, i: usize, addr: u32) -> bool {
        let word = addr >> 2;
        match self.cfg[i] & CFG_A {
            A_OFF => false,
            A_TOR => {
                let bottom = if i == 0 { 0 } else { self.addr[i - 1] };
                (bottom..self.addr[i]).contains(&word)
            }
            A_NA4 => self.addr[i] == word,
            _ => {
                let mask = u32::MAX << (self.addr[i].trailing_ones() + 1);
                word & mask == self.addr[i] & mask
            }
        }
    }

    /// Whether an `access` to the word or part of a word at `addr` is allowed,
    /// with U-mode's privilege if `user`.
    ///
    /// The regions have no priority: one that allows the access is enough
    /// (section 1.8.2). Where none matches, M-mode is allowed and U-mode is
    /// not. Only locked regions are for M-mode (section 1.8.3).
    // TODO: check on hardware that a region that is not locked and allows the
    // access helps M-mode past a locked one that does not, as here.
    pub fn allows(&self, addr: u32, access: Access, user: bool) -> bool {
        if !self.is_on {
            return !user;
        }
        let needs = match access {
            Access::Load => CFG_R,
            Access::Store => CFG_W,
            Access::Fetch => CFG_X,
        };
        let mut applies = user;
        for i in (0..REGIONS).filter(|&i| self.is_match(i, addr)) {
            if self.cfg[i] & needs != 0 {
                return true;
            }
            applies |= self.is_locked(i);
        }
        !applies
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const R: u32 = CFG_R as u32;
    const RW: u32 = (CFG_R | CFG_W) as u32;
    const L: u32 = CFG_L as u32;
    const TOR: u32 = A_TOR as u32;
    const NA4: u32 = A_NA4 as u32;
    const NAPOT: u32 = CFG_A as u32;

    /// A PMP with these registers, written in this order.
    fn pmp(registers: &[(u16, u32)]) -> Pmp {
        let mut pmp = Pmp::default();
        for &(csr, value) in registers {
            pmp.write(csr, value).unwrap();
        }
        pmp
    }

    /// The first and last words of those from `start` to `end` that U-mode may
    /// load.
    fn loads(pmp: &Pmp, start: u32, end: u32) -> Option<(u32, u32)> {
        let mut words = (start..end).step_by(4).filter(|&at| pmp.allows(at, Access::Load, true));
        let first = words.next()?;
        Some((first, words.next_back().unwrap_or(first)))
    }

    /// ESP32-C3 TRM 1.4, section 1.8.3: "By default, PMP grants permission to
    /// all accesses in machine-mode and revokes permission of all access in
    /// user-mode."
    #[test]
    fn with_no_region_only_m_mode_has_access() {
        let pmp = Pmp::default();
        for access in [Access::Load, Access::Store, Access::Fetch] {
            assert!(pmp.allows(0x1000, access, false));
            assert!(!pmp.allows(0x1000, access, true));
        }
    }

    /// RISC-V privileged architecture 20211203, section 3.7.1, and the grain of
    /// 4 bytes of ESP32-C3 TRM 1.4, section 1.8.2.
    #[test]
    fn each_mode_of_a_region_matches_its_addresses() {
        let na4 = pmp(&[(PMPADDR0, 0x1000 >> 2), (PMPCFG0, NA4 | R)]);
        assert_eq!(loads(&na4, 0, 0x2000), Some((0x1000, 0x1000)));
        let napot = pmp(&[(PMPADDR0, 0x1000 >> 2 | 0b11), (PMPCFG0, NAPOT | R)]);
        assert_eq!(loads(&napot, 0, 0x2000), Some((0x1000, 0x101C)));
        let tor = pmp(&[(PMPADDR0, 0x104 >> 2), (PMPCFG0, TOR | R)]);
        assert_eq!(loads(&tor, 0, 0x2000), Some((0, 0x100)));
        let above =
            pmp(&[(PMPADDR0, 0x104 >> 2), (PMPADDR0 + 1, 0x204 >> 2), (PMPCFG0, (TOR | R) << 8)]);
        assert_eq!(loads(&above, 0, 0x2000), Some((0x104, 0x200)));
    }

    /// ESP32-C3 TRM 1.4, section 1.8.2.
    #[test]
    fn a_napot_region_has_at_most_1_gb() {
        let largest = pmp(&[(PMPADDR0, 0x17FF_FFFF), (PMPCFG0, NAPOT | R)]);
        assert!(largest.allows(0x4000_0000, Access::Load, true));
        assert!(largest.allows(0x7FFF_FFFC, Access::Load, true));
        assert!(!largest.allows(0x8000_0000, Access::Load, true));
        assert!(!largest.allows(0x3FFF_FFFC, Access::Load, true));
        let mut pmp = pmp(&[(PMPADDR0, (1 << 28) - 1)]);
        assert!(pmp.write(PMPCFG0, NAPOT | R).is_err());
        assert_eq!(pmp.read(PMPCFG0), 0);
    }

    /// ESP32-C3 TRM 1.4, section 1.8.2: "access will succeed if it matches at
    /// least one of enabled PMP entries".
    #[test]
    fn one_of_overlapping_regions_is_enough() {
        let pmp = pmp(&[
            (PMPADDR0, 0x1000 >> 2),
            (PMPADDR0 + 1, 0x1000 >> 2),
            (PMPCFG0, (NA4 | RW) << 8 | NA4 | R),
        ]);
        assert!(pmp.allows(0x1000, Access::Store, true));
        assert!(!pmp.allows(0x1000, Access::Fetch, true));
    }

    /// ESP32-C3 TRM 1.4, section 1.8.3: the lock bit has a region checked in
    /// machine mode too, and only a reset clears it.
    #[test]
    fn a_locked_region_is_for_m_mode_too_and_stays() {
        let open = pmp(&[(PMPADDR0, 0x1000 >> 2), (PMPCFG0, NA4 | R)]);
        assert!(open.allows(0x1000, Access::Store, false));
        let mut pmp = pmp(&[(PMPADDR0, 0x1000 >> 2), (PMPCFG0, L | NA4 | R)]);
        assert!(!pmp.allows(0x1000, Access::Store, false));
        assert!(pmp.allows(0x1000, Access::Load, false));
        pmp.write(PMPCFG0, 0).unwrap();
        pmp.write(PMPADDR0, 0).unwrap();
        assert_eq!((pmp.read(PMPCFG0), pmp.read(PMPADDR0)), (L | NA4 | R, 0x1000 >> 2));
    }

    /// RISC-V privileged architecture 20211203, section 3.7.1: a locked region
    /// with TOR locks the address below it, which is its start.
    #[test]
    fn a_locked_tor_region_keeps_its_start() {
        let mut pmp = pmp(&[
            (PMPADDR0, 0x1000 >> 2),
            (PMPADDR0 + 1, 0x2000 >> 2),
            (PMPCFG0, (L | TOR | R) << 8),
        ]);
        pmp.write(PMPADDR0, 0).unwrap();
        assert_eq!(pmp.read(PMPADDR0), 0x1000 >> 2);
    }
}
