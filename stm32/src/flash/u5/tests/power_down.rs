//! The power-down of a bank: RM section 7.3.4.

use super::*;

const PDKEYS: [u32; 2] = [reg::PDKEY1R, reg::PDKEY2R];
const PDREQS: [u32; 2] = [PDREQ1, PDREQ2];
const PDS: [u32; 2] = [PD1, PD1 << 1];
const BANK: [u32; 2] = [FLASH, BANK_2];

impl Bench {
    fn power_down_unlock(&mut self, bank: usize) -> &mut Self {
        for key in POWER_DOWN_KEYS[bank] {
            self.set(PDKEYS[bank], key);
        }
        self
    }

    /// Put bank `bank`, 0 or 1, in power-down.
    fn power_down(&mut self, bank: usize) -> &mut Self {
        self.power_down_unlock(bank).set(reg::ACR, PDREQS[bank])
    }
}

/// RM section 7.3.4: "Set PDREQx in FLASH_ACR", and then "PDx is set", "PDREQx
/// in FLASH_ACR is automatically reset, and the PDKEYxR is locked".
#[test]
fn a_bank_powers_down_after_its_two_keys() {
    for bank in [0, 1] {
        let mut b = Bench::locked();
        b.set(reg::ACR, PRFTEN | PDREQS[bank]);
        assert_eq!((b.get(reg::ACR), b.sr()), (PRFTEN, 0), "write-protected");
        b.set(PDKEYS[bank], POWER_DOWN_KEYS[bank][0]).set(reg::ACR, PDREQS[bank]);
        assert_eq!(b.sr(), 0, "after one key");
        b.set(PDKEYS[bank], POWER_DOWN_KEYS[bank][1]).set(reg::ACR, PDREQ1 | PDREQ2 | PRFTEN);
        assert_eq!((b.get(reg::ACR), b.sr()), (PRFTEN, PDS[bank]));
        assert_eq!(b.get(PDKEYS[bank]), 0, "write-only");
        b.go(IN_RAM, LOAD, BANK[bank], 0).pass_us(8).set(reg::ACR, PDREQS[bank]);
        assert_eq!(b.sr(), 0, "locked again");
    }
}

/// RM section 7.3.4: "Requesting power-down entry for a bank already in
/// power-down mode has no effect."
#[test]
fn a_second_request_changes_nothing_but_locks_the_key() {
    let mut b = Bench::locked();
    b.power_down(1).power_down(1);
    assert_eq!((b.get(reg::ACR), b.sr()), (0, PDS[1]));
    b.go(IN_RAM, LOAD, BANK_2, 0).pass_us(8).set(reg::ACR, PDREQ2);
    assert_eq!(b.sr(), 0);
}

/// RM section 7.3.4: "Any access to a bank in power-down mode automatically
/// wakes up the bank. A penalty of 5 µs minimum is taken". Section 7.9.7: PDx
/// "is reset when bank 2 is in normal mode or being awaken". The other bank
/// reads on, and stays as it is.
#[test]
fn a_read_wakes_its_bank_in_5_us() {
    for bank in [0, 1] {
        let mut b = Bench::locked();
        let there = BANK.map(|at| b.word(at));
        b.power_down(bank);
        b.go(IN_RAM, LOAD, BANK[1 - bank], 0).pass_us(1);
        assert_eq!((b.mcu.cpu.r[2], b.sr()), (there[1 - bank], PDS[bank]));
        b.go(IN_RAM, LOAD, BANK[bank], 7).pass_us(4);
        assert_eq!((b.mcu.cpu.r[2], b.sr()), (0, 0), "waking");
        b.pass_us(3);
        assert_eq!(b.mcu.cpu.r[2], there[bank]);
        b.go(IN_RAM, LOAD, BANK[bank], 0).pass_us(1);
        assert_eq!(b.mcu.cpu.r[2], there[bank], "awake");
    }
}

/// The core reads a word that is half in each bank in parts, which wake one
/// bank after the other.
#[test]
fn a_read_across_the_banks_wakes_both() {
    let mut b = Bench::locked();
    b.power_down(0).power_down(1);
    assert_eq!(b.sr(), PDS[0] | PDS[1]);
    b.go(IN_RAM, LOAD, BANK_2 - 2, 0).pass_us(4);
    assert_eq!((b.mcu.cpu.r[2], b.sr()), (0, PDS[1]));
    b.pass_us(5);
    assert_eq!((b.mcu.cpu.r[2], b.sr()), (0, 0));
    b.pass_us(4);
    assert_eq!(b.mcu.cpu.r[2], u32::MAX);
}

/// Code in a bank wakes it with its next fetch.
#[test]
fn code_that_powers_down_its_own_bank_runs_on_after_5_us() {
    let mut b = Bench::locked();
    b.power_down_unlock(0);
    b.go(IN_FLASH, STORE, BASE + reg::ACR, PDREQ1).pass_us(20);
    assert_eq!((b.get(reg::ACR), b.sr()), (0, 0));
    b.go(IN_RAM, LOAD, BANK_2, 0).pass_us(1).power_down(0);
    assert_eq!(b.sr(), PDS[0]);
    b.go(IN_FLASH, LOAD, BANK_2, 0).pass_us(4);
    assert_eq!(b.mcu.cpu.r[2], 0);
    b.pass_us(3);
    assert_eq!(b.mcu.cpu.r[2], u32::MAX);
}

/// RM section 7.3.4: a bank wakes "upon a valid write access" to it.
#[test]
fn a_valid_write_wakes_its_bank_and_another_does_not() {
    let mut b = bench(PG);
    b.power_down(1).go(IN_RAM, STORE_HALF, BANK_2, 0).pass_us(3);
    assert_eq!(b.sr(), SIZERR | PDS[1]);
    b.set(reg::NSSR, SIZERR).program(BANK_2, QUAD_WORD);
    assert_eq!(b.sr(), 0, "waking");
    b.pass_us(4);
    assert_eq!(b.sr(), BSY);
    b.pass_us(120);
    assert_eq!((b.sr(), b.quad(BANK_2)), (0, QUAD_WORD));
}

/// A write waits for the operation in the other bank, and wakes its own.
#[test]
fn a_write_wakes_its_bank_while_the_other_is_programmed() {
    let mut b = bench(PG);
    b.power_down(1).program(TARGET, QUAD_WORD).program_from(IN_RAM, BANK_2, QUAD_WORD, 1);
    b.pass_us(10);
    assert_eq!((b.sr(), b.mcu.cpu.r[5]), (BSY, 1));
    b.pass_us(120);
    assert_eq!((b.sr(), b.quad(TARGET)), (BSY, QUAD_WORD));
    b.pass_us(110);
    assert_eq!((b.sr(), b.quad(BANK_2)), (0, QUAD_WORD));
}

/// A bank wakes while the other is erased, without waiting for the end.
#[test]
fn a_read_wakes_its_bank_while_the_other_is_erased() {
    let mut b = bench(PG);
    b.program(BANK_2, QUAD_WORD).pass_us(120).power_down(1);
    b.set(reg::NSCR, PER | 8 << 3 | STRT).go(IN_RAM, LOAD, BANK_2, 0).pass_us(8);
    assert_eq!((b.sr(), b.mcu.cpu.r[2]), (BSY, QUAD_WORD[0]));
}

/// RM section 7.3.4: a bank wakes "upon a valid bank erase" of it, and both
/// "upon a valid mass erase". The erase begins once they are awake.
#[test]
fn an_erase_wakes_the_banks_that_it_erases() {
    for (cr, left, us) in [
        (MER1, PDS[1], 49_005),
        (MER2, PDS[0], 49_005),
        (MER1 | MER2, 0, 98_005),
        (PER, PDS[1], 1_505),
        (PER | BKER, PDS[0], 1_505),
    ] {
        let mut b = bench(0);
        b.power_down(0).power_down(1).set(reg::NSCR, cr | STRT);
        assert_eq!(b.sr(), BSY | left, "{cr:#x}");
        b.pass_us(us - 4);
        assert_eq!(b.sr(), BSY | left);
        b.pass_us(4);
        assert_eq!(b.sr(), left);
    }
}

/// RM section 7.3.4: "If bank x is currently being accessed, the power-down
/// request is delayed until the access is completed."
#[test]
fn a_request_waits_for_the_operation_in_its_bank() {
    let mut b = bench(PG);
    b.program(BANK_2, QUAD_WORD).power_down(1).power_down(0);
    assert_eq!((b.get(reg::ACR), b.sr()), (PDREQ2, BSY | PDS[0]));
    b.set(reg::ACR, 0);
    assert_eq!(b.get(reg::ACR), PDREQ2, "set only");
    b.pass_us(120);
    assert_eq!((b.get(reg::ACR), b.sr()), (0, PDS[0] | PDS[1]));
}

/// The same for the read that wakes the bank.
#[test]
fn a_request_waits_until_the_bank_is_awake() {
    let mut b = bench(PG);
    b.program(BANK_2, QUAD_WORD).pass_us(120).power_down(1).power_down_unlock(1);
    b.go(IN_RAM, LOAD, BANK_2, 0).pass_us(1).set(reg::ACR, PDREQ2);
    assert_eq!((b.get(reg::ACR), b.sr(), b.mcu.cpu.r[2]), (PDREQ2, 0, 0));
    b.pass_us(4);
    assert_eq!((b.get(reg::ACR), b.sr(), b.mcu.cpu.r[2]), (0, PDS[1], QUAD_WORD[0]));
}

/// A write that is no valid one does not wake its bank while the other is busy
/// either. An erase does not wait for the other bank to wake.
#[test]
fn the_banks_wake_apart_from_each_other() {
    let mut b = bench(PG);
    b.power_down(1).program(TARGET, QUAD_WORD).go(IN_RAM, STORE_HALF, BANK_2, 0).pass_us(10);
    assert_eq!(b.sr(), BSY | PDS[1]);
    b.pass_us(120);
    assert_eq!(b.sr(), SIZERR | PDS[1]);

    let mut b = bench(0);
    b.power_down(1).go(IN_RAM, LOAD, BANK_2, 0).pass_us(1);
    b.set(reg::NSCR, PER | 8 << 3 | STRT).pass_us(1_496);
    assert_eq!(b.sr(), BSY);
    b.pass_us(3);
    assert_eq!(b.sr(), 0);
}

/// A read that waits for the operation gets its answer before the bank powers
/// down.
#[test]
fn a_request_waits_for_a_read_that_waits() {
    let mut b = bench(PG);
    b.program(BANK_2, QUAD_WORD).power_down(1).go(IN_RAM, LOAD, BANK_2, 0).pass_us(120);
    assert_eq!((b.mcu.cpu.r[2], b.sr()), (QUAD_WORD[0], PDS[1]));
}

/// RM section 7.3.4: both banks wake "upon system reset".
#[test]
fn a_reset_wakes_the_banks_and_locks_the_keys() {
    let mut b = Bench::locked();
    b.power_down(1).power_down(0).power_down_unlock(1);
    b.mcu.reset(Reset::External).unwrap();
    b.pass_us(2_000);
    assert_eq!(b.sr(), 0);
    b.go(IN_RAM, LOAD, BANK_2, 0).pass_us(1);
    assert_eq!(b.mcu.cpu.r[2], u32::MAX);
    b.set(reg::ACR, PDREQ2);
    assert_eq!((b.get(reg::ACR), b.sr()), (0, 0));
}

/// The manual does not say what a wrong key does, or one too many. Sections
/// 7.9.5 and 7.9.6: "word access".
#[test]
fn a_key_that_is_wrong_or_too_many_is_a_fault() {
    for bank in [0, 1] {
        let mut b = Bench::locked();
        let [first, second] = POWER_DOWN_KEYS[bank];
        assert!(b.refusal(PDKEYS[bank], second).contains("a wrong key in FLASH_PDKEY1R"));
        let mut b = Bench::locked();
        let text = b.power_down_unlock(bank).refusal(PDKEYS[bank], first);
        assert!(text.contains("after both were taken"), "{text}");
        let text = b.mcu.write(BASE + PDKEYS[bank], Size::Half, first & 0xFFFF).unwrap_err();
        assert!(text.to_string().contains("that is not a word"), "{text}");
    }
}
