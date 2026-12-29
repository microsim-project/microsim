//! Physical memory protection: the RP2350's Hazard3 has eight regions that
//! software configures, three hardwired ones, and Xh3pmpm's PMPCFGM0.
//!
//! RP2350 datasheet f6dffdf503a8, sections 3.8.3, 3.8.6.2 and 3.8.8.1. A
//! region is off or NAPOT, with a 32-byte grain. Where the datasheet leaves
//! a detail open, Hazard3's hdl/hazard3_pmp.v at commit 86fc4e3 settles it.

/// Regions 0 to 10. Registers for regions 11 to 15 read as zero and ignore
/// writes.
const REGIONS: usize = 11;

/// The first hardwired region. Regions 8 to 10 are hardwired.
const HARDWIRED: usize = 8;

/// The hardwired regions' addresses: ROM at 0x0000_0000, the peripherals at
/// 0x4000_0000 and SIO at 0xD000_0000, NAPOT.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.8.1, and table 387.
const HARDWIRED_ADDR: [u32; 3] = [0x01FF_FFFF, 0x13FF_FFFF, 0x35FF_FFFF];

/// The hardwired regions' configuration: NAPOT with U-mode read, write and
/// execute, unlocked.
const HARDWIRED_CFG: u8 = 0x1F;

// The fields of a region's configuration byte.
//
// R, W and X are in the order of erratum RP2350-E6, X in bit 0 and R in
// bit 2, the reverse of the RISC-V privileged architecture 20211203,
// section 3.7.1. RP2350 datasheet f6dffdf503a8, section 3.8.3.2, and
// Hazard3's hdl/hazard3_pmp.v at commit 86fc4e3.
const CFG_X: u8 = 1 << 0;
const CFG_W: u8 = 1 << 1;
const CFG_R: u8 = 1 << 2;
const CFG_A: u8 = 3 << 3;
const CFG_L: u8 = 1 << 7;
const A_NAPOT: u8 = 3 << 3;

/// The bits of an address register below the grain, which read and match
/// as ones: a region is 32 bytes at least.
const GRAIN_BITS: u32 = 0b11;

// CSR addresses. RP2350 datasheet f6dffdf503a8, table 388.
pub(crate) const PMPCFG0: u16 = 0x3A0;
pub(crate) const PMPCFG3: u16 = 0x3A3;
pub(crate) const PMPADDR0: u16 = 0x3B0;
pub(crate) const PMPADDR15: u16 = 0x3BF;
pub(crate) const PMPCFGM0: u16 = 0xBD0;

/// The PMP's registers.
#[derive(Clone, Debug)]
pub(crate) struct Pmp {
    /// Each region's configuration byte, with A only off or NAPOT.
    cfg: [u8; REGIONS],
    /// Each region's address register: bits 33 to 2 of an address, of
    /// which the top two are zero.
    addr: [u32; REGIONS],
    /// PMPCFGM0: a region whose bit is set applies to M-mode too.
    cfgm: u32,
}

impl Pmp {
    /// The PMP after reset: the hardwired regions, and the others off.
    ///
    /// RP2350 datasheet f6dffdf503a8, tables 406 to 412.
    pub fn new() -> Pmp {
        let mut pmp = Pmp { cfg: [0; REGIONS], addr: [GRAIN_BITS; REGIONS], cfgm: 0 };
        for (i, &addr) in HARDWIRED_ADDR.iter().enumerate() {
            pmp.cfg[HARDWIRED + i] = HARDWIRED_CFG;
            pmp.addr[HARDWIRED + i] = addr;
        }
        pmp
    }

    /// Read PMP CSR `csr`, or None if it is not one.
    pub fn read(&self, csr: u16) -> Option<u32> {
        match csr {
            PMPCFG0..=PMPCFG3 => {
                let first = 4 * usize::from(csr - PMPCFG0);
                let bytes = (0..4).map(|i| u32::from(*self.cfg.get(first + i).unwrap_or(&0)));
                Some(bytes.enumerate().fold(0, |value, (i, byte)| value | byte << (8 * i)))
            }
            // An enabled region that software configures reads its bits
            // below the grain as zeros.
            //
            // That is Hazard3's hdl/hazard3_pmp.v at commit 86fc4e3, which
            // the differential tests run. RP2350 datasheet f6dffdf503a8,
            // section 3.8.3.1, says they are "hardwired to all-ones when
            // the region is enabled", as the RISC-V privileged architecture
            // 20211203, section 3.7.1, "Address Matching", has them. No test
            // on hardware settles it yet.
            PMPADDR0..=PMPADDR15 => Some(match usize::from(csr - PMPADDR0) {
                i if i < HARDWIRED && self.cfg[i] & CFG_A != 0 => self.addr[i] & !GRAIN_BITS,
                i if i < REGIONS => self.addr[i],
                _ => 0,
            }),
            PMPCFGM0 => Some(self.cfgm),
            _ => None,
        }
    }

    /// Write `value` to PMP CSR `csr`, which must be one.
    ///
    /// A locked region ignores writes to its configuration and address,
    /// and so do the hardwired regions. A region set to TOR or NA4 is off:
    /// the RP2350 has only NAPOT. RP2350 datasheet f6dffdf503a8, sections
    /// 3.8.3.1, 3.8.3.2 and 3.8.8.1.
    pub fn write(&mut self, csr: u16, value: u32) {
        match csr {
            PMPCFG0..=PMPCFG3 => {
                for byte in 0..4 {
                    let i = 4 * usize::from(csr - PMPCFG0) + byte;
                    if i >= HARDWIRED || self.locked(i) {
                        continue;
                    }
                    let cfg = (value >> (8 * byte)) as u8;
                    let a = if cfg & CFG_A == A_NAPOT { A_NAPOT } else { 0 };
                    self.cfg[i] = cfg & (CFG_L | CFG_R | CFG_W | CFG_X) | a;
                }
            }
            PMPADDR0..=PMPADDR15 => {
                let i = usize::from(csr - PMPADDR0);
                if i < HARDWIRED && !self.locked(i) {
                    self.addr[i] = value & 0x3FFF_FFFF | GRAIN_BITS;
                }
            }
            PMPCFGM0 => self.cfgm = value & ((1 << HARDWIRED) - 1),
            _ => unreachable!("not a PMP CSR: {csr:#x}"),
        }
    }

    fn locked(&self, i: usize) -> bool {
        self.cfg[i] & CFG_L != 0
    }

    /// Whether region `i` matches byte address `addr`.
    fn matches(&self, i: usize, addr: u32) -> bool {
        if self.cfg[i] & CFG_A == 0 {
            return false;
        }
        // A NAPOT region of 8 bytes times 2 to the power of the number of
        // trailing ones. RP2350 datasheet f6dffdf503a8, section 3.8.3.1.
        let size_log2 = self.addr[i].trailing_ones() + 3;
        let mask = u32::MAX.checked_shl(size_log2).unwrap_or(0);
        addr & mask == self.addr[i] << 2 & mask
    }

    /// The lowest-numbered region that matches any of `addrs`, which take
    /// effect, and whether it matches them all.
    fn region(&self, addrs: &[u32]) -> Option<(usize, bool)> {
        (0..REGIONS).find_map(|i| {
            let matched = addrs.iter().filter(|&&addr| self.matches(i, addr)).count();
            (matched > 0).then_some((i, matched == addrs.len()))
        })
    }

    /// Whether region `i`'s permissions apply to an access with `user`
    /// privilege: always for U-mode, and for M-mode if the region is locked
    /// or its PMPCFGM0 bit is set. RP2350 datasheet f6dffdf503a8, section
    /// 3.8.3.2.
    fn applies(&self, i: usize, user: bool) -> bool {
        user || self.locked(i) || self.cfgm >> i & 1 != 0
    }

    /// Whether a load, or a store if `write`, at `addr` with U-mode's
    /// privilege if `user` is allowed.
    ///
    /// An access that matches no region is allowed in M-mode only. One that
    /// is aligned lies in a single region, which matches its lowest byte.
    /// RP2350 datasheet f6dffdf503a8, sections 3.8.3.2 and 3.8.3.3.
    pub fn allows_data(&self, addr: u32, write: bool, user: bool) -> bool {
        match self.region(&[addr]) {
            None => !user,
            Some((i, _)) => {
                let needs = if write { CFG_W } else { CFG_R };
                !self.applies(i, user) || self.cfg[i] & needs != 0
            }
        }
    }

    /// Whether the instruction at `pc`, 32 bits if `wide`, may execute with
    /// U-mode's privilege if `user`.
    ///
    /// The lowest-numbered region that matches either halfword decides. For
    /// a 32-bit instruction it must match both, or the instruction faults,
    /// whatever the privilege. RP2350 datasheet f6dffdf503a8, section
    /// 3.8.3.3.
    ///
    /// A 16-bit instruction looks at the halfword after it too, as
    /// Hazard3's hdl/hazard3_pmp.v at commit 86fc4e3 does: a region that
    /// starts just after it, with a lower number than its own, decides. The
    /// datasheet does not say. No test on hardware settles it yet.
    pub fn allows_fetch(&self, pc: u32, wide: bool, user: bool) -> bool {
        match self.region(&[pc, pc.wrapping_add(2)]) {
            None => !user,
            Some((_, false)) if wide => false,
            Some((i, _)) => !self.applies(i, user) || self.cfg[i] & CFG_X != 0,
        }
    }
}
