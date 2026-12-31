//! The flash with TrustZone on, and the privilege of its pages and registers:
//! RM sections 7.5 and 7.7.
//!
//! The core runs Secure code from the RAM. A region of the SAU has the flash
//! and its registers outside the secure aliases as Non-secure, so that the core
//! makes Non-secure accesses there and Secure ones at the aliases.

use super::*;

const SECURE_FLASH: u32 = 0x0C00_0000;
const SECURE_BASE: u32 = 0x5002_2000;
/// How far the secure alias of the flash is above it.
const ALIAS: u32 = SECURE_FLASH - FLASH;
/// FLASH_S's interrupt line: RM table 186.
const IRQ_S: u32 = 7;
/// The start of bank 2, and a page of each bank that is not secure in
/// [`split`].
const OPEN: u32 = FLASH + 20 * PAGE;
const OPEN_2: u32 = BANK_2 + 20 * PAGE;
/// Pages that are secure there, outside the secure alias.
const CLOSED: u32 = FLASH + 8 * PAGE;
const CLOSED_2: u32 = BANK_2 + 8 * PAGE;

const SECBOOTADD0R: u32 = 0x4C;
const SECWM1R1: u32 = 0x50;
const SECWM1R2: u32 = 0x54;
const SECWM2R1: u32 = 0x60;
const SECWM2R2: u32 = 0x64;
const HDPEN: u32 = 1 << 31;

fn with_trustzone() -> Config {
    Config::new(device()).option("TZEN", 1)
}

/// The options for a chip whose pages 0 to 15 of each bank are secure.
fn split() -> Config {
    [("SECWM1_PSTRT", 0), ("SECWM1_PEND", 15), ("SECWM2_PSTRT", 0), ("SECWM2_PEND", 15)]
        .into_iter()
        .fold(with_trustzone(), |config, (name, value)| config.option(name, value))
}

/// The same with a hide protection area of the pages 0 to 9 of each bank.
fn hiding() -> Config {
    [("HDP1EN", 1), ("HDP1_PEND", 9), ("HDP2EN", 1), ("HDP2_PEND", 9)]
        .into_iter()
        .fold(split(), |config, (name, value)| config.option(name, value))
}

impl Bench {
    /// The chip of `config`, with the flash and its registers Non-secure
    /// outside the secure aliases.
    fn trustzone(config: Config) -> Bench {
        let mut b = Bench::of(config);
        b.sau_set();
        b
    }

    /// It clocks GTZC1 too, which hears of illegal accesses: RCC_AHB1ENR's
    /// GTZC1EN.
    fn sau_set(&mut self) {
        let enabled = self.mcu.read(0x4602_0C88, Size::Word).unwrap();
        self.mcu.write(0x4602_0C88, Size::Word, enabled | 1 << 24).unwrap();
        for (region, first, last) in [(0, FLASH, 0x0BFF_FFFF), (1, BASE, BASE + 0xFFF)] {
            self.store(0xE000_EDD8, region)
                .store(0xE000_EDDC, first)
                .store(0xE000_EDE0, last & !0x1F | 1);
        }
        self.store(0xE000_EDD0, 1);
    }

    /// Reset the chip, and set the SAU again.
    fn restart(&mut self) {
        self.mcu.reset(Reset::Software).unwrap();
        self.pass_us(2_000);
        self.mcu.cpu.pc = IN_RAM + 2;
        self.sau_set();
    }

    /// What the core reads at `address`.
    #[track_caller]
    fn load(&mut self, address: u32) -> u32 {
        self.go(IN_RAM, LOAD, address, 0);
        self.mcu.cpu.r[2] = 0xBAD0_BAD0;
        self.pass_us(3).mcu.cpu.r[2]
    }

    /// Unlock both control registers and set `cr` in them.
    fn both(&mut self, cr: u32) -> &mut Self {
        for key in KEYS {
            self.store(BASE + reg::NSKEYR, key).store(SECURE_BASE + reg::SECKEYR, key);
        }
        self.controls(cr)
    }

    fn controls(&mut self, cr: u32) -> &mut Self {
        self.store(BASE + reg::NSCR, cr).store(SECURE_BASE + reg::SECCR, cr)
    }

    /// The flags of FLASH_NSSR and FLASH_SECSR.
    fn flags(&mut self) -> [u32; 2] {
        [self.sr(), self.get(reg::SECSR)]
    }

    /// Clear them.
    fn flags_clear(&mut self) -> &mut Self {
        self.set(reg::NSSR, CLEARED).set(reg::SECSR, SECURE_CLEARED)
    }

    /// Have Thread mode be unprivileged, or not. The flash's page 0 is Secure.
    ///
    /// Unprivileged code cannot take the privilege back, so [`Bench::restart`]
    /// does.
    fn unprivileged(&mut self, stubs: u32) -> &mut Self {
        self.go(stubs, CONTROL, 0, 1).pass_us(2)
    }

    /// The same as [`Bench::load`] and [`Bench::store`], with the stubs at
    /// `stubs`.
    #[track_caller]
    fn load_from(&mut self, stubs: u32, address: u32) -> u32 {
        self.go(stubs, LOAD, address, 0);
        self.mcu.cpu.r[2] = 0xBAD0_BAD0;
        self.pass_us(3).mcu.cpu.r[2]
    }

    #[track_caller]
    fn store_from(&mut self, stubs: u32, address: u32, value: u32) -> &mut Self {
        self.go(stubs, STORE, address, value).pass_us(3)
    }

    /// Whether FLASH and FLASH_S request their interrupts.
    fn lines(&self) -> [bool; 2] {
        let lines = self.mcu.chip.io.interrupts(self.mcu.cycles());
        [IRQ, IRQ_S].map(|irq| {
            let line = Lines::line(irq);
            *lines == line || *lines == Lines::line(IRQ) | Lines::line(IRQ_S)
        })
    }
}

/// Where the stubs in the flash are for Secure code.
const IN_SECURE_FLASH: u32 = IN_FLASH + ALIAS;

impl Bench {
    /// The flags FLASH and FLASH_REG of GTZC1_TZIC_SR4, RM section 5.7.8, which
    /// this clears.
    fn events(&mut self) -> [bool; 2] {
        let flags = self.mcu.read(0x4003_281C, Size::Word).unwrap();
        self.mcu.write(0x4003_282C, Size::Word, flags).unwrap();
        assert_eq!(flags & !0b110, 0);
        [flags & 0b100 != 0, flags & 0b010 != 0]
    }
}

/// RM tables 68 and 70 to 72: an access of the other state is an illegal one,
/// and the TZIC hears of it. A write or an erase that write protection or hide
/// protection refuses is not.
#[test]
fn the_tzic_hears_of_an_access_of_the_other_state() {
    let mut b = Bench::trustzone(hiding().option("WRP1A_PSTRT", 21).option("WRP1A_PEND", 21));
    let nscr = |page: u32| PER | page << 3 | STRT;
    let (memory, registers, none) = ([true, false], [false, true], [false; 2]);
    b.both(PG);
    let hears = |b: &mut Bench, expected, what: &str| {
        assert_eq!(b.events(), expected, "{what}");
        b.flags_clear();
    };
    b.load(CLOSED);
    hears(&mut b, memory, "a Non-secure read of a secure page");
    b.load(OPEN + ALIAS);
    hears(&mut b, memory, "a Secure read of another page");
    b.load(OPEN);
    b.load(CLOSED + ALIAS);
    hears(&mut b, none, "reads of their own pages");
    b.store(CLOSED, 0);
    hears(&mut b, memory, "a write");
    b.load(BASE + reg::SECSR);
    hears(&mut b, registers, "a read of a secure register");
    b.store(BASE + reg::SECCR, 0);
    hears(&mut b, registers, "a write to one");
    b.load(BASE + reg::NSSR);
    hears(&mut b, none, "a read of another register");
    b.controls(0).store(BASE + reg::NSCR, nscr(8));
    hears(&mut b, memory, "an erase of a secure page");
    b.store(BASE + reg::NSCR, nscr(21));
    assert_eq!(b.flags(), [WRPERR, 0]);
    hears(&mut b, none, "an erase of a protected page");
    b.store(SECURE_BASE + reg::SECCR, MER1 | STRT);
    hears(&mut b, memory, "a mass erase of pages of both states");
    b.store(SECURE_BASE + reg::SECHDPCR, 0b11).load(CLOSED + ALIAS);
    b.store(SECURE_BASE + reg::SECCR, nscr(8));
    assert_eq!(b.flags(), [0, WRPERR]);
    hears(&mut b, none, "accesses to a hidden page");
    // Unprivileged code is silent. The blocks of SRAM1 take it.
    b.store(0x5003_2E00, 0);
    b.store(BASE + reg::PRIVBB1R1, 1 << 20).unprivileged(IN_RAM);
    b.load(OPEN);
    hears(&mut b, none, "an unprivileged read of a privileged page");
}

// ---- pages ----

/// RM table 58: with TZEN alone, "All flash memory secure" and "No secure HDP
/// area". Table 68: a Non-secure read of a secure page gives 0.
#[test]
fn all_pages_are_secure_as_shipped() {
    let mut b = Bench::trustzone(with_trustzone());
    for page in [0, 1, 31, 32, 63] {
        let addr = FLASH + page * PAGE + 0x100;
        assert_eq!((b.load(addr + ALIAS), b.load(addr)), (u32::MAX, 0), "page {page}");
    }
    assert_eq!(b.flags(), [0, 0], "a read sets no flag");
}

/// RM table 68: code reads the pages of its own state, and the others as 0.
/// Table 59: an area is from PSTRT to PEND, both of them.
#[test]
fn a_page_can_be_read_by_its_own_state_alone() {
    let mut b = Bench::trustzone(split());
    for bank in [FLASH, BANK_2] {
        for (page, is_secure) in [(1, true), (15, true), (16, false), (31, false)] {
            let addr = bank + page * PAGE;
            let ours = if is_secure { [u32::MAX, 0] } else { [0, u32::MAX] };
            assert_eq!([b.load(addr + ALIAS), b.load(addr)], ours, "{addr:#x}");
        }
    }
}

/// RM table 59: "No secure area" if PSTRT is above PEND, and one page if they
/// are equal.
#[test]
fn a_watermark_has_no_page_or_one() {
    let config = split().option("SECWM2_PSTRT", 9).option("SECWM2_PEND", 8);
    let mut b = Bench::trustzone(config);
    for page in [0, 8, 9, 31] {
        assert_eq!(b.load(BANK_2 + page * PAGE), u32::MAX, "page {page}");
    }
    let config = split().option("SECWM2_PSTRT", 9).option("SECWM2_PEND", 9);
    let mut b = Bench::trustzone(config);
    let read = [8, 9, 10].map(|page| b.load(BANK_2 + page * PAGE));
    assert_eq!(read, [u32::MAX, 0, u32::MAX]);
}

/// RM section 7.4 and table 68: Secure code programs a secure page with
/// FLASH_SECCR, and Non-secure code one that is not with FLASH_NSCR. Section
/// 7.9.8: BSY and WDW show an operation of either in both FLASH_NSSR and
/// FLASH_SECSR. EOP is in that of the operation.
#[test]
fn each_state_programs_its_pages_with_its_own_registers() {
    for (addr, eop) in [
        (OPEN, [EOP, 0]),
        (OPEN_2, [EOP, 0]),
        (CLOSED + ALIAS, [0, EOP]),
        (CLOSED_2 + ALIAS, [0, EOP]),
    ] {
        let mut b = Bench::trustzone(split());
        b.both(PG | EOPIE).store(addr, QUAD_WORD[0]);
        assert_eq!(b.flags(), [WDW, WDW], "{addr:#x}");
        for (offset, word) in [(4, QUAD_WORD[1]), (8, QUAD_WORD[2]), (12, QUAD_WORD[3])] {
            b.store(addr + offset, word);
        }
        assert_eq!(b.flags(), [BSY, BSY]);
        b.pass_us(120);
        assert_eq!(b.flags(), eop);
        assert_eq!([0, 4, 8, 12].map(|offset| b.load(addr + offset)), QUAD_WORD);
        assert_eq!(b.lines(), [eop[0] != 0, eop[1] != 0]);
        b.flags_clear();
        assert_eq!((b.flags(), b.lines()), ([0, 0], [false, false]));
    }
}

/// The PG of one state is not that of the other.
#[test]
fn a_write_goes_by_the_control_register_of_its_state() {
    let mut b = Bench::trustzone(split());
    b.both(0).store(BASE + reg::NSCR, PG).store(CLOSED + ALIAS, 0);
    assert_eq!(b.flags(), [0, PGSERR]);
    b.flags_clear().store(BASE + reg::NSCR, 0).store(SECURE_BASE + reg::SECCR, PG).store(OPEN, 0);
    assert_eq!(b.flags(), [PGSERR, 0]);
    // An error of one state does not keep the other from programming.
    b.program(CLOSED + ALIAS, QUAD_WORD).pass_us(120);
    assert_eq!((b.flags(), b.load(CLOSED + ALIAS)), ([PGSERR, 0], QUAD_WORD[0]));
}

/// RM table 68: a write to a page of the other state is "WI", with the WRPERR
/// of the state that makes it. With ERRIE, OPERR and the interrupt are its own
/// too.
#[test]
fn a_write_to_a_page_of_the_other_state_sets_its_own_wrperr() {
    for (addr, flags) in [(CLOSED, [WRPERR | OPERR, 0]), (OPEN + ALIAS, [0, WRPERR | OPERR])] {
        let mut b = Bench::trustzone(split());
        b.both(PG | ERRIE).program(addr, QUAD_WORD).pass_us(120);
        assert_eq!((b.flags(), b.lines()), (flags, flags.map(|flags| flags != 0)));
        assert_eq!(b.quad(addr & !ALIAS), ERASED);
    }
}

/// RM table 68: a page erase follows the same rules as a write.
#[test]
fn a_state_erases_its_own_pages_alone() {
    for (addr, bker) in [(OPEN, 0), (OPEN_2, BKER), (CLOSED, 0), (CLOSED_2, BKER)] {
        let is_secure = [CLOSED, CLOSED_2].contains(&addr);
        let alias = if is_secure { ALIAS } else { 0 };
        let mut b = Bench::trustzone(split());
        b.both(PG).program(addr + alias, QUAD_WORD).pass_us(120);
        let cr = PER | bker | ((addr % (BANK_2 - FLASH)) / PAGE) << 3 | STRT;
        let registers = [BASE + reg::NSCR, SECURE_BASE + reg::SECCR];
        let [own, other] = if is_secure { [1, 0] } else { [0, 1] };
        b.controls(0).store(registers[other], cr);
        let mut flags = [0; 2];
        flags[other] = WRPERR;
        assert_eq!(b.flags(), flags, "{addr:#x}");
        assert_eq!(b.quad(addr), QUAD_WORD);
        b.flags_clear().store(registers[own], cr).pass_us(1_510);
        assert_eq!((b.flags(), b.quad(addr)), ([0, 0], ERASED));
    }
}

/// RM sections 7.9.9 and 7.9.10: STRT is set in the register of the operation
/// until BSY clears. A write to FLASH_SECCR waits for that, as one to
/// FLASH_NSCR does. An erase that is refused does not set it.
#[test]
fn seccr_has_strt_and_waits_while_its_operation_runs() {
    let cr = PER | 8 << 3;
    let mut b = Bench::trustzone(split());
    b.both(0).set(reg::SECCR, cr | STRT);
    b.go(IN_RAM, STORE, SECURE_BASE + reg::SECCR, PG).pass_us(1_000);
    assert_eq!(b.flags(), [BSY; 2]);
    b.pass_us(520);
    assert_eq!((b.flags(), b.get(reg::SECCR)), ([0; 2], PG));
    b.set(reg::SECCR, cr | STRT).go(IN_RAM, LOAD, SECURE_BASE + reg::SECCR, 0);
    b.pass_us(1_000);
    assert_eq!(b.mcu.cpu.r[2], 0, "the load waits");
    b.pass_us(520);
    assert_eq!((b.mcu.cpu.r[2], b.get(reg::NSCR)), (cr, OPTLOCK));
    let open = PER | 20 << 3;
    assert_eq!(b.set(reg::SECCR, open | STRT).get(reg::SECCR), open);
    assert_eq!(b.flags(), [0, WRPERR]);
}

/// RM section 7.9.10: Secure code reaches FLASH_NSCR too, and what that starts
/// is a Non-secure operation.
#[test]
fn secure_code_erases_a_non_secure_page_with_nscr() {
    let mut b = Bench::trustzone(split());
    b.both(0).store(SECURE_BASE + reg::NSCR, PER | 8 << 3 | STRT);
    assert_eq!(b.flags(), [WRPERR, 0]);
    b.flags_clear().store(SECURE_BASE + reg::NSCR, PER | 20 << 3 | STRT);
    assert_eq!(b.flags(), [BSY; 2]);
}

/// ERRIE and BWR hold for the operations of their own register.
#[test]
fn errie_and_bwr_of_seccr_are_for_secure_operations() {
    let mut b = Bench::trustzone(split());
    b.both(0).store(SECURE_BASE + reg::SECCR, PG | BWR | ERRIE);
    b.program_from(IN_RAM, CLOSED + ALIAS, QUAD_WORD, 8).pass_us(20);
    assert_eq!(b.flags(), [BSY; 2]);
    b.pass_us(500);
    assert_eq!((b.flags(), b.quad(CLOSED + BURST - QUAD)), ([0; 2], QUAD_WORD));
    b.store(OPEN + ALIAS, 0).store(CLOSED, 0);
    assert_eq!(b.flags(), [WRPERR, WRPERR | OPERR]);
    // Writing 1 clears that flag alone.
    b.store(SECURE_BASE + reg::SECSR, WRPERR);
    assert_eq!(b.flags(), [WRPERR, OPERR]);
}

/// The interrupts of both sides wake the core from Sleep.
#[test]
fn the_end_of_an_operation_of_either_side_wakes_the_core() {
    for (register, page) in [(reg::NSCR, 20), (reg::SECCR, 8)] {
        let mut b = Bench::trustzone(split());
        b.both(0).store(0xE000_E100, 1 << IRQ | 1 << IRQ_S);
        b.set(register, PER | page << 3 | EOPIE | STRT).go(IN_RAM, SLEEP, 0, 0).pass_us(1_000);
        assert_eq!(b.mcu.cpu.r[2], 0);
        b.pass_us(510);
        assert_eq!(b.mcu.cpu.r[2], 1, "{register:#x}");
    }
}

/// RM table 70: a state erases a bank or both if all their pages are its own,
/// and sets its WRPERR with "Mix nonsecure and secure flash memory" too.
#[test]
fn a_mass_erase_needs_all_pages_to_be_of_its_state() {
    let wm =
        |first, last| with_trustzone().option("SECWM2_PSTRT", first).option("SECWM2_PEND", last);
    // Bank 1 is secure, and bank 2 too, or not, or in part.
    for (config, non_secure, secure) in [
        (wm(0, 31), WRPERR, BSY),
        (wm(1, 0), BSY, WRPERR),
        (wm(31, 31), WRPERR, WRPERR),
        (wm(0, 0), WRPERR, WRPERR),
    ] {
        let mut b = Bench::trustzone(config.clone());
        b.both(0).store(BASE + reg::NSCR, MER2 | STRT);
        assert_eq!(b.flags(), if non_secure == BSY { [BSY; 2] } else { [WRPERR, 0] });
        let mut b = Bench::trustzone(config);
        b.both(0).store(BASE + reg::NSCR, MER1 | MER2 | STRT);
        assert_eq!(b.flags(), [WRPERR, 0], "bank 1 is secure");
        b.flags_clear().store(SECURE_BASE + reg::SECCR, MER1 | MER2 | STRT);
        assert_eq!(b.flags(), if secure == BSY { [BSY; 2] } else { [0, WRPERR] });
    }
    let mut b = Bench::trustzone(wm(1, 0));
    b.both(0).store(SECURE_BASE + reg::SECCR, MER1 | STRT);
    assert_eq!(b.flags(), [BSY; 2]);
}

/// RM table 68: "WRP pages: WI and secure WRPERR flag set".
#[test]
fn write_protection_holds_for_secure_code_too() {
    let config = split().option("WRP1A_PSTRT", 8).option("WRP1A_PEND", 8);
    let mut b = Bench::trustzone(config);
    b.both(PG).program(CLOSED + ALIAS, QUAD_WORD).pass_us(120);
    assert_eq!((b.flags(), b.quad(CLOSED)), ([0, WRPERR], ERASED));
    b.flags_clear().store(SECURE_BASE + reg::SECCR, PER | 8 << 3 | STRT);
    assert_eq!(b.flags(), [0, WRPERR]);
}

/// The manual does not say what becomes of the words of one state as the other
/// writes.
#[test]
fn a_write_while_words_of_the_other_state_wait_is_a_fault() {
    let mut b = Bench::trustzone(split());
    b.both(PG).store(OPEN, 0).go(IN_RAM, STORE, CLOSED + ALIAS, 0);
    let error = b.try_for_us(3).unwrap_err();
    assert!(error.contains("while words of the other wait"), "{error}");
}

/// RM table 68: "Fetch Bus error" for a page of the other state, which stops
/// the run.
#[test]
fn a_fetch_from_a_page_of_the_other_state_is_a_fault() {
    let mut b = Bench::trustzone(split());
    b.mcu.cpu.pc = OPEN + ALIAS;
    let error = b.try_for_us(3).unwrap_err();
    assert!(error.contains("a fetch from memory that refuses code"), "{error}");
}

// ---- the blocks ----

/// RM section 7.5.4: a bit of FLASH_SECBB1R1 or FLASH_SECBB2R1 makes a page
/// secure "on-the-fly". A page of a watermark's area "keeps the watermark-based
/// protection". A reset clears them.
#[test]
fn secbb_makes_a_page_secure_until_a_reset() {
    for (register, open, closed) in
        [(reg::SECBB1R1, OPEN, CLOSED), (reg::SECBB2R1, OPEN_2, CLOSED_2)]
    {
        let mut b = Bench::trustzone(split());
        b.store(SECURE_BASE + register, 1 << 20);
        assert_eq!(b.load(SECURE_BASE + register), 1 << 20);
        assert_eq!([b.load(open), b.load(open + ALIAS)], [0, u32::MAX]);
        assert_eq!([b.load(open + PAGE), b.load(open + PAGE + ALIAS)], [u32::MAX, 0]);
        b.store(SECURE_BASE + register, 1 << 8);
        assert_eq!([b.load(closed), b.load(closed + ALIAS)], [0, u32::MAX]);
        b.store(SECURE_BASE + register, 0);
        assert_eq!([b.load(closed), b.load(open)], [0, u32::MAX]);
        b.store(SECURE_BASE + register, 1 << 20).restart();
        assert_eq!((b.load(SECURE_BASE + register), b.load(open)), (0, u32::MAX));
    }
}

/// RM table 75: everybody reads FLASH_SECBBxR1, Secure code writes it, and
/// unprivileged Secure code only the bits of the pages that are not privileged.
#[test]
fn secbb_is_for_secure_code_to_write() {
    for (secure, privileged) in [(reg::SECBB1R1, reg::PRIVBB1R1), (reg::SECBB2R1, reg::PRIVBB2R1)] {
        let mut b = Bench::trustzone(split());
        b.store(SECURE_BASE + secure, 0xF00F_0000).store(BASE + secure, 0);
        assert_eq!(b.load(BASE + secure), 0xF00F_0000);
        b.store(SECURE_BASE + privileged, 0xFF00_0000);
        b.store(SECURE_BASE + secure, 0).store(SECURE_BASE + secure, 0xF00F_0000);
        assert_eq!(b.load(SECURE_BASE + secure), 0xF00F_0000);
        b.unprivileged(IN_SECURE_FLASH);
        b.store_from(IN_SECURE_FLASH, SECURE_BASE + secure, 0x0F10_0000);
        assert_eq!(b.load_from(IN_SECURE_FLASH, SECURE_BASE + secure), 0xF010_0000);
    }
}

/// RM table 76: everybody reads FLASH_PRIVBBxR1, privileged code writes it, and
/// Non-secure code only the bits of the pages that are not secure, by the
/// watermark or by FLASH_SECBBxR1.
#[test]
fn privbb_is_for_privileged_code_to_write() {
    for (secure, privileged) in [(reg::SECBB1R1, reg::PRIVBB1R1), (reg::SECBB2R1, reg::PRIVBB2R1)] {
        let mut b = Bench::trustzone(split());
        b.store(SECURE_BASE + secure, 1 << 31).store(BASE + privileged, u32::MAX);
        assert_eq!(b.load(BASE + privileged), 0x7FFF_0000);
        b.store(SECURE_BASE + privileged, 0x8000_FF00).store(BASE + privileged, 0);
        assert_eq!(b.load(BASE + privileged), 0x8000_FF00);
        b.unprivileged(IN_SECURE_FLASH);
        for base in [BASE, SECURE_BASE] {
            b.store_from(IN_SECURE_FLASH, base + privileged, 0);
            assert_eq!(b.load_from(IN_SECURE_FLASH, base + privileged), 0x8000_FF00);
        }
    }
}

/// RM tables 73 and 77, with TrustZone off: unprivileged code reads a
/// privileged page as 0, and a write or an erase of it sets WRPERR. It cannot
/// make it unprivileged. A reset does.
#[test]
fn a_privileged_page_is_closed_to_unprivileged_code() {
    for (register, at, bker) in
        [(reg::PRIVBB1R1, TARGET, 0), (reg::PRIVBB2R1, BANK_2 + 8 * PAGE, BKER)]
    {
        let mut b = bench(PG);
        b.program(at, QUAD_WORD).pass_us(120).store(BASE + register, 1 << 8);
        assert_eq!(b.load(at), QUAD_WORD[0]);
        b.unprivileged(IN_RAM);
        assert_eq!([b.load(at), b.load(at + PAGE)], [0, u32::MAX]);
        b.store(BASE + register, 0);
        assert_eq!(b.load(BASE + register), 1 << 8);
        b.program(at + QUAD, QUAD_WORD).pass_us(120);
        assert_eq!((b.sr(), b.quad(at + QUAD)), (WRPERR, ERASED));
        b.set(reg::NSSR, WRPERR).store(BASE + reg::NSCR, PER | bker | 8 << 3 | STRT);
        assert_eq!((b.sr(), b.quad(at)), (WRPERR, QUAD_WORD));
        b.set(reg::NSSR, WRPERR).store(BASE + reg::NSCR, PER | bker | 9 << 3 | STRT);
        assert_eq!(b.sr(), BSY, "the next page");
        b.pass_us(1_510);
        b.mcu.reset(Reset::Software).unwrap();
        b.pass_us(2_000);
        b.mcu.cpu.pc = IN_RAM + 2;
        b.unprivileged(IN_RAM);
        assert_eq!((b.load(BASE + register), b.load(at)), (0, QUAD_WORD[0]));
    }
}

/// RM table 74: an unprivileged mass erase needs all the pages to be
/// unprivileged, and a privileged one does not.
#[test]
fn a_mass_erase_by_unprivileged_code_needs_all_pages_to_be_unprivileged() {
    for (register, own, other) in [(reg::PRIVBB1R1, MER1, MER2), (reg::PRIVBB2R1, MER2, MER1)] {
        for (cr, flag) in [(own, WRPERR), (MER1 | MER2, WRPERR), (other, BSY)] {
            let mut b = bench(0);
            b.store(BASE + register, 1 << 31).unprivileged(IN_RAM);
            b.store(BASE + reg::NSCR, cr | STRT);
            assert_eq!(b.sr(), flag, "{cr:#x}");
        }
        let mut b = bench(0);
        b.store(BASE + register, 1 << 31).store(BASE + reg::NSCR, own | STRT);
        assert_eq!(b.sr(), BSY);
    }
}

/// RM table 73, with TrustZone on: "access must be granted by security firewall
/// before privilege is considered". Unprivileged Secure code sets the secure
/// WRPERR.
#[test]
fn privilege_and_security_both_have_to_permit_an_access() {
    let mut b = Bench::trustzone(split());
    b.both(PG).store(SECURE_BASE + reg::PRIVBB1R1, 1 << 20 | 1 << 9);
    assert_eq!([b.load(OPEN), b.load(CLOSED + PAGE + ALIAS)], [u32::MAX; 2]);
    b.unprivileged(IN_SECURE_FLASH);
    let mut read = |addr| b.load_from(IN_SECURE_FLASH, addr);
    assert_eq!([read(OPEN), read(OPEN + PAGE)], [0, u32::MAX]);
    assert_eq!([read(CLOSED + PAGE + ALIAS), read(CLOSED + ALIAS)], [0, u32::MAX]);
    b.store_from(IN_SECURE_FLASH, CLOSED + PAGE + ALIAS, 0);
    assert_eq!(b.flags(), [0, WRPERR]);
    b.store_from(IN_SECURE_FLASH, OPEN, 0);
    assert_eq!(b.flags(), [WRPERR; 2]);
}

/// The STM32U535 with 128 KB has 8 pages a bank. A bit for a page that it does
/// not have is reserved.
#[test]
fn a_bit_for_a_page_beyond_the_bank_is_a_fault() {
    let mut b = small("STM32U535RBTQ").0;
    for register in [reg::PRIVBB1R1, reg::PRIVBB2R1] {
        assert_eq!(b.set(register, 0xFF).get(register), 0xFF);
        let text = b.refusal(register, 0x100);
        assert!(text.contains("a page that the bank does not have"), "{text}");
    }
}

// ---- hide protection ----

/// RM section 7.5.3 and table 68: with HDPx_ACCDIS set, Secure code reads the
/// area as 0, and a write or an erase of it sets the secure WRPERR.
/// "HDPx_ACCDIS can be only cleared by a system reset."
#[test]
fn hide_protection_closes_its_area_until_a_reset() {
    for (accdis, bank, bker, mer) in [(0b01, FLASH, 0, MER1), (0b10, BANK_2, BKER, MER2)] {
        let page = |page: u32| bank + page * PAGE + ALIAS;
        let mut b = Bench::trustzone(hiding());
        b.both(PG).program(page(9), QUAD_WORD).pass_us(120);
        assert_eq!(b.load(page(9)), QUAD_WORD[0], "ACCDIS is clear");
        b.store(SECURE_BASE + reg::SECHDPCR, accdis);
        assert_eq!([b.load(page(1)), b.load(page(9)), b.load(page(10))], [0, 0, u32::MAX]);
        let other = FLASH + BANK_2 - bank + 9 * PAGE + ALIAS;
        assert_eq!(b.load(other), u32::MAX, "the other bank");
        b.store(page(9) + QUAD, 0);
        assert_eq!(b.flags(), [0, WRPERR]);
        for erase in [PER | bker | 9 << 3, mer] {
            b.flags_clear().store(SECURE_BASE + reg::SECCR, erase | STRT);
            assert_eq!(b.flags(), [0, WRPERR], "{erase:#x}");
        }
        b.store(SECURE_BASE + reg::SECHDPCR, 0);
        assert_eq!(b.load(SECURE_BASE + reg::SECHDPCR), accdis);
        b.restart();
        assert_eq!(b.load(SECURE_BASE + reg::SECHDPCR), 0);
        assert_eq!(b.load(page(9)), QUAD_WORD[0]);
    }
}

/// RM section 7.5.3: "When HDPxEN is reset, there is no HDP area."
#[test]
fn accdis_hides_nothing_without_hide_protection() {
    let mut b = Bench::trustzone(split());
    b.store(SECURE_BASE + reg::SECHDPCR, 0b11);
    assert_eq!([b.load(CLOSED + ALIAS), b.load(CLOSED_2 + ALIAS)], [u32::MAX; 2]);
}

// ---- registers ----

/// The registers that Secure code has of its own.
const OWN: [u32; 9] = [
    reg::SECKEYR,
    reg::SECSR,
    reg::SECCR,
    reg::SECHDPCR,
    SECBOOTADD0R,
    SECWM1R1,
    SECWM1R2,
    SECWM2R1,
    SECWM2R2,
];

/// RM table 72: a secure register is RAZ/WI for Non-secure code. Secure code
/// reaches all of them, at both addresses.
#[test]
fn the_secure_registers_are_closed_to_non_secure_code() {
    let mut b = Bench::trustzone(split());
    for register in OWN {
        assert_eq!(b.load(BASE + register), 0, "{register:#x}");
    }
    assert_eq!(b.load(SECURE_BASE + reg::SECCR), LOCK);
    assert_eq!(b.load(SECURE_BASE + SECBOOTADD0R), 0x0C00_007C);
    for key in KEYS {
        b.store(BASE + reg::SECKEYR, key);
    }
    assert_eq!(b.get(reg::SECCR), LOCK);
    b.store(BASE + reg::SECHDPCR, 0b11);
    assert_eq!(b.get(reg::SECHDPCR), 0);
    for register in [reg::NSCR, reg::NSSR, reg::OPTR] {
        let both = [b.load(BASE + register), b.load(SECURE_BASE + register)];
        assert_eq!(both[0], both[1], "{register:#x}");
    }
}

/// RM section 7.5.1: with TrustZone off, "all secure registers are RAZ/WI".
#[test]
fn the_secure_registers_read_0_with_trustzone_off() {
    let mut b = bench(0);
    for register in OWN.into_iter().chain([reg::SECBB1R1, reg::SECBB2R1]) {
        if register != reg::SECBB1R1 && register != reg::SECBB2R1 {
            b.set(register, u32::MAX);
        }
        assert_eq!(b.set(register, 1).get(register), 0, "{register:#x}");
    }
}

/// RM table 72 and section 7.9.32: with NSPRIV set, the Non-secure registers
/// are RAZ/WI for unprivileged code. It works with TrustZone off, where SPRIV
/// cannot be set.
#[test]
fn nspriv_closes_the_non_secure_registers_to_unprivileged_code() {
    let mut b = bench(PG);
    b.store(BASE + reg::PRIVCFGR, 0b11);
    assert_eq!(b.load(BASE + reg::PRIVCFGR), protection::NSPRIV);
    b.unprivileged(IN_RAM);
    assert_eq!([b.load(BASE + reg::NSCR), b.load(BASE + reg::OPTR)], [0, 0]);
    b.store(BASE + reg::NSCR, 0).store(BASE + reg::PRIVCFGR, 0);
    assert_eq!(b.load(BASE + reg::PRIVCFGR), protection::NSPRIV);
    assert_eq!(b.get(reg::NSCR), PG | OPTLOCK);
}

/// RM table 72 and section 7.9.32: SPRIV is the same for the secure registers,
/// and a Non-secure access does not change it. Each leaves the other's
/// registers as they are.
#[test]
fn spriv_closes_the_secure_registers_to_unprivileged_code() {
    for (config, secure, non_secure) in [
        (protection::SPRIV, 0, LOCK | OPTLOCK),
        (protection::NSPRIV, LOCK, 0),
        (0, LOCK, LOCK | OPTLOCK),
    ] {
        let mut b = Bench::trustzone(split());
        b.store(SECURE_BASE + reg::PRIVCFGR, config);
        assert_eq!(b.load(BASE + reg::PRIVCFGR), config);
        b.store(BASE + reg::PRIVCFGR, config ^ protection::SPRIV);
        assert_eq!(b.load(BASE + reg::PRIVCFGR), config);
        b.unprivileged(IN_SECURE_FLASH);
        assert_eq!(b.load_from(IN_SECURE_FLASH, SECURE_BASE + reg::SECCR), secure);
        let boot = if secure == 0 { 0 } else { 0x0C00_007C };
        assert_eq!(b.load_from(IN_SECURE_FLASH, SECURE_BASE + SECBOOTADD0R), boot);
        assert_eq!(b.load_from(IN_SECURE_FLASH, BASE + reg::NSCR), non_secure);
        b.store_from(IN_SECURE_FLASH, SECURE_BASE + reg::PRIVCFGR, 0b11);
        assert_eq!(b.get(reg::PRIVCFGR), config);
    }
}

/// RM sections 7.3.5 and 7.9.10: the keys in FLASH_SECKEYR unlock FLASH_SECCR,
/// which resets to 0x8000_0000, and LOCK locks it again. It has no OPTLOCK. INV
/// is kept.
#[test]
fn two_keys_unlock_seccr() {
    let mut b = Bench::of(with_trustzone());
    b.set(reg::SECCR, PG).set(reg::SECKEYR, KEYS[0]);
    assert_eq!(b.get(reg::SECCR), LOCK);
    b.set(reg::SECKEYR, KEYS[1]);
    assert_eq!((b.get(reg::SECCR), b.get(reg::NSCR)), (0, LOCK | OPTLOCK));
    assert_eq!(b.set(reg::SECCR, INV | PG).get(reg::SECCR), INV | PG);
    assert_eq!(b.set(reg::SECCR, LOCK).get(reg::SECCR), LOCK);
    let text = b.set(reg::SECKEYR, KEYS[0]).refusal(reg::SECKEYR, KEYS[0]);
    assert!(text.contains("a wrong key in FLASH_SECKEYR"), "{text}");
}

/// RM sections 7.9.8, 7.9.10, 7.9.31 and 7.9.32: the bits that these registers
/// do not have, such as those of the options in FLASH_SECCR, are reserved.
#[test]
fn a_reserved_bit_of_a_secure_register_is_a_fault() {
    for (register, bits, name) in [
        (reg::SECCR, OPTSTRT, "FLASH_SECCR"),
        (reg::SECCR, OBL_LAUNCH, "FLASH_SECCR"),
        (reg::SECCR, OPTLOCK, "FLASH_SECCR"),
        (reg::SECSR, OPTWERR, "FLASH_SECSR"),
        (reg::SECSR, PD1, "FLASH_SECSR"),
        (reg::SECHDPCR, 1 << 2, "FLASH_SECHDPCR"),
        (reg::PRIVCFGR, 1 << 2, "FLASH_PRIVCFGR"),
    ] {
        let mut b = Bench::of(with_trustzone());
        b.set(reg::SECKEYR, KEYS[0]).set(reg::SECKEYR, KEYS[1]);
        let text = b.refusal(register, bits);
        assert!(text.contains(&format!("a reserved bit of {name}")), "{text}");
    }
    let mut b = Bench::of(with_trustzone());
    let error = b.mcu.write(BASE + reg::SECKEYR, Size::Half, 0x0123).unwrap_err().to_string();
    assert!(error.contains("FLASH_SECKEYR that is not a word"), "{error}");
}

/// RM section 7.9.7: the power-down of the banks shows in FLASH_NSSR alone.
#[test]
fn secsr_does_not_show_the_power_down() {
    let mut b = Bench::of(with_trustzone());
    for key in POWER_DOWN_KEYS[1] {
        b.set(reg::PDKEY2R, key);
    }
    b.set(reg::ACR, PDREQ2);
    assert_eq!(b.flags(), [PD1 << 1, 0]);
}

/// RM table 71: Secure code reads the OTP area, and a write of it sets the
/// secure WRPERR. Non-secure code programs it.
#[test]
fn the_otp_area_is_for_non_secure_code_to_program() {
    let mut b = Bench::trustzone(split());
    b.both(PG).store(OTP_START + ALIAS, 0);
    assert_eq!(b.flags(), [0, WRPERR]);
    b.flags_clear().program(OTP_START, QUAD_WORD).pass_us(120);
    assert_eq!(b.flags(), [0, 0]);
    assert_eq!([b.load(OTP_START), b.load(OTP_START + ALIAS)], [QUAD_WORD[0]; 2]);
}

// ---- options ----

/// Such a chip with the options unlocked.
fn unlocked(config: Config) -> Bench {
    let mut b = Bench::trustzone(config);
    b.both(0);
    for key in OPTION_KEYS {
        b.set(reg::OPTKEYR, key);
    }
    b
}

impl Bench {
    /// Program `value` in the option register `register`, and return the flags.
    #[track_caller]
    fn choose_secure(&mut self, register: u32, value: u32) -> u32 {
        self.set(reg::NSSR, OPTWERR).set(register, value).set(reg::NSCR, OPTSTRT);
        self.pass_us(1_620).sr()
    }

    /// Load the options.
    fn launch(&mut self) {
        self.set(reg::NSCR, OBL_LAUNCH).pass_us(2_000);
        self.mcu.cpu.pc = IN_RAM + 2;
        self.sau_set();
    }
}

/// RM sections 7.5.2, 7.9.17 and 7.9.18: Secure code moves the watermark and
/// the hide protection with the option bytes, and they hold once loaded.
#[test]
fn a_new_watermark_holds_once_it_is_loaded() {
    let mut b = unlocked(split());
    b.set(SECWM2R2, HDPEN | 3 << 16);
    assert_eq!(b.choose_secure(SECWM2R1, 5 << 16 | 2), 0);
    assert_eq!(b.load(BANK_2 + PAGE), 0, "not loaded");
    b.store(SECURE_BASE + reg::SECHDPCR, 0b10);
    assert_eq!(b.load(BANK_2 + 2 * PAGE + ALIAS), u32::MAX, "nor is the hide protection");
    b.launch();
    let read = [1, 2, 5, 6].map(|page| b.load(BANK_2 + page * PAGE));
    assert_eq!(read, [u32::MAX, 0, 0, u32::MAX]);
    b.store(SECURE_BASE + reg::SECHDPCR, 0b10);
    let read = [2, 3, 4].map(|page| b.load(BANK_2 + page * PAGE + ALIAS));
    assert_eq!(read, [0, 0, u32::MAX]);
}

/// RM table 60: OPTWERR is set if the hide protection area is not in the secure
/// one, "and option bytes modification is discarded".
#[test]
fn a_hide_protection_outside_the_secure_area_sets_optwerr() {
    for (watermark, hide) in [(SECWM1R1, SECWM1R2), (SECWM2R1, SECWM2R2)] {
        let mut b = unlocked(split());
        b.set(watermark, 9 << 16 | 4);
        for (end, flags) in [(3, OPTWERR), (10, OPTWERR), (4, 0), (9, 0)] {
            assert_eq!(b.choose_secure(hide, HDPEN | end << 16), flags, "page {end}");
        }
        assert_eq!(b.choose_secure(hide, 10 << 16), 0, "without HDPxEN");
    }
}

/// RM sections 7.5.2 and 7.5.3: "If HDPx_ACCDIS is set, HDPxEN and secure
/// watermark configuration cannot be modified until next system reset."
#[test]
fn the_secure_options_of_a_bank_cannot_change_while_it_hides() {
    let banks = [(0b01, SECWM1R1, SECWM1R2, SECWM2R1), (0b10, SECWM2R1, SECWM2R2, SECWM1R1)];
    for (accdis, watermark, hide, other) in banks {
        for (register, value) in [(watermark, 14 << 16), (hide, 0)] {
            let mut b = unlocked(hiding());
            b.store(SECURE_BASE + reg::SECHDPCR, accdis);
            let old = b.get(register);
            assert_eq!(b.choose_secure(register, value), OPTWERR, "{register:#x}");
            b.set(register, old);
            assert_eq!(b.choose_secure(other, 14 << 16), 0);
        }
    }
}

/// RM section 7.4.2: with BOOT_LOCK, SECBOOTADD0 cannot be modified, and
/// BOOT_LOCK can only be cleared at level 0 of the readout protection.
#[test]
fn boot_lock_keeps_the_secure_boot_address() {
    let shipped = 0x0C00_007C;
    let mut b = unlocked(with_trustzone().option("BOOT_LOCK", 1));
    assert_eq!(b.get(SECBOOTADD0R), shipped | 1);
    assert_eq!(b.choose_secure(SECBOOTADD0R, 0x0C00_4000 | 1), OPTWERR);
    assert_eq!(b.choose_secure(SECBOOTADD0R, shipped), 0);
    let mut b = unlocked(with_trustzone().option("BOOT_LOCK", 1).option("RDP", 0xBB));
    assert_eq!(b.choose_secure(SECBOOTADD0R, shipped), OPTWERR);
    let mut b = unlocked(with_trustzone().option("RDP", 0xBB));
    assert_eq!(b.choose_secure(SECBOOTADD0R, shipped | 1), 0);
}

/// The core cannot start elsewhere once it is built, or without TrustZone.
#[test]
fn an_option_of_trustzone_without_a_model_is_a_fault_when_it_is_programmed() {
    for (register, value, what) in [
        (SECBOOTADD0R, 0x0C00_4000, "SECBOOTADD0"),
        (reg::OPTR, 0x1FEF_F8AA, "TZEN"),
        (reg::OPTR, 0x9FEF_F855, "level 0.5"),
    ] {
        let mut b = unlocked(split());
        b.set(register, value);
        let text = b.refusal(reg::NSCR, OPTSTRT);
        assert!(text.contains(what), "{text}");
    }
}

/// Why the chip `config` is not built.
#[track_caller]
fn refused(config: Config) -> String {
    Standalone::new(config).err().expect("a refused chip").to_string()
}

/// RM table 26: "The boot space must be in the secure area". Section 7.6.2:
/// level 0.5 is there with TrustZone only. Without it, 0x55 is level 1 (table
/// 64).
#[test]
fn a_chip_that_cannot_start_securely_is_refused() {
    let boot = |addr: u32| with_trustzone().option("SECBOOTADD0", addr >> 7);
    for addr in [0x0C00_0000, 0x0C07_FF80] {
        assert!(Standalone::new(boot(addr)).is_ok(), "{addr:#x}");
    }
    for addr in [0x0BFF_FF80, 0x0800_0000, 0x0C08_0000, 0x0FF8_0000, 0x3000_0000] {
        let why = refused(boot(addr));
        assert!(why.contains(&format!("the boot address {addr:#010x}")), "{why}");
    }
    let last = |config: Config| config.option("SECBOOTADD0", (SECURE_FLASH + 15 * PAGE) >> 7);
    let next = |config: Config| config.option("SECBOOTADD0", (SECURE_FLASH + 16 * PAGE) >> 7);
    assert!(Standalone::new(last(split())).is_ok());
    assert!(refused(next(split())).contains("0x0c020000"));
    let bank_2 = |last| split().option("SECBOOTADD0", 0x0C04_2000 >> 7).option("SECWM2_PEND", last);
    assert!(Standalone::new(bank_2(1)).is_ok());
    assert!(refused(bank_2(0)).contains("0x0c042000"));
    assert!(refused(with_trustzone().option("RDP", 0x55)).contains("level 0.5"));
    assert!(Standalone::new(Config::new(device()).option("RDP", 0x55)).is_ok());
    for name in ["HDP1_PEND", "HDP2_PEND"] {
        assert!(refused(hiding().option(name, 16)).contains("HDP1_PEND"));
    }
}
