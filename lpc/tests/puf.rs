//! The PUF controller and the key management of the LPC55S69 against the user
//! manual, UM11126 rev 2.8 section 47.11, and NXP's `fsl_puf.c`.

use microsim_core::sim::{Sim, Time};
use microsim_loader::Segment;
use microsim_lpc::lpc55s69::Standalone;

use crate::bench::{Bench, SYSCON, config};

const PRESETCTRLSET2: u32 = SYSCON + 0x128;
const PRESETCTRLCLR2: u32 = SYSCON + 0x148;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const AHBCLKCTRLCLR2: u32 = SYSCON + 0x248;
const SWR_RESET: u32 = SYSCON + 0x160;
const RESETCTRL: u32 = crate::bench::PMC + 0x8;
const HASH_BIT: u32 = 1 << 18;
const PUF_BIT: u32 = 1 << 23;
/// The interrupt of the PUF (table 8).
const IRQ: u32 = 56;

const PUF: u32 = 0x4003_B000;
const CTRL: u32 = PUF;
const KEYINDEX: u32 = PUF + 0x04;
const KEYSIZE: u32 = PUF + 0x08;
const STAT: u32 = PUF + 0x20;
const ALLOW: u32 = PUF + 0x28;
const KEYINPUT: u32 = PUF + 0x40;
const CODEINPUT: u32 = PUF + 0x44;
const CODEOUTPUT: u32 = PUF + 0x48;
const KEYOUTINDEX: u32 = PUF + 0x60;
const KEYOUTPUT: u32 = PUF + 0x64;
const IFSTAT: u32 = PUF + 0xDC;
const VERSION: u32 = PUF + 0xFC;
const INTEN: u32 = PUF + 0x100;
const INTSTAT: u32 = PUF + 0x104;
const PWRCTRL: u32 = PUF + 0x108;
const CFG: u32 = PUF + 0x10C;
const KEYLOCK: u32 = PUF + 0x200;
const KEYENABLE: u32 = PUF + 0x204;
pub const KEYRESET: u32 = PUF + 0x208;
const IDXBLK_L: u32 = PUF + 0x20C;
const IDXBLK_H_DP: u32 = PUF + 0x210;
const KEYMASK0: u32 = PUF + 0x214;
const IDXBLK_H: u32 = PUF + 0x254;
const IDXBLK_L_DP: u32 = PUF + 0x258;
const SHIFT_STATUS: u32 = PUF + 0x25C;

/// CTRL (table 952).
const ZEROIZE: u32 = 1 << 0;
const ENROLL: u32 = 1 << 1;
const START: u32 = 1 << 2;
const GENERATEKEY: u32 = 1 << 3;
const SETKEY: u32 = 1 << 4;
const GETKEY: u32 = 1 << 6;
/// STAT, and INTEN and INTSTAT but for READY in place of BUSY (tables 955, 964
/// and 965).
const BUSY: u32 = 1 << 0;
const READY: u32 = 1 << 0;
const SUCCESS: u32 = 1 << 1;
const ERROR: u32 = 1 << 2;
const KEYINREQ: u32 = 1 << 4;
const KEYOUTAVAIL: u32 = 1 << 5;
const CODEINREQ: u32 = 1 << 6;
const CODEOUTAVAIL: u32 = 1 << 7;
/// ALLOW (table 956).
const ALLOWENROLL: u32 = 1 << 0;
const ALLOWSTART: u32 = 1 << 1;
const ALLOWSETKEY: u32 = 1 << 2;
const ALLOWGETKEY: u32 = 1 << 3;
/// PWRCTRL (table 966).
const RAMON: u32 = 1;
const RAMSTAT: u32 = 2;
/// CFG (table 967).
const BLOCKENROLL_SETKEY: u32 = 1;
const BLOCKKEYOUTPUT: u32 = 2;

/// KEYLOCK and its neighbours with the field of each key as 0x1 and 0x2.
const NONE: u32 = 0x55;
const ALL: u32 = 0xAA;

/// The words of a key of 128 bits, and one of 256.
const KEY: [u32; 4] = [0x0302_0100, 0x0706_0504, 0x0B0A_0908, 0x0F0E_0D0C];
const LONG: [u32; 8] = [1, 2, 3, 4, 5, 6, 7, 8];

/// The key store in the protected flash region (table 179).
const KEY_STORE: u32 = 0x9_E600;
const KEY_STORE_VALID: u32 = 0x9595_9595;

fn on(mut b: Bench) -> Bench {
    b.write(AHBCLKCTRLSET2, PUF_BIT);
    b
}

/// A PUF that has initialized itself after power-on.
fn cold() -> Bench {
    let mut b = on(Bench::new());
    b.power_up();
    b
}

/// A PUF that is started with the activation code of its chip.
pub fn started() -> Bench {
    let code = cold().enroll();
    let mut b = cold();
    b.start(&code);
    b
}

impl Bench {
    fn power_up(&mut self) {
        self.write(PWRCTRL, RAMON);
        self.clocks(46_500);
        assert_eq!(self.read(STAT) & BUSY, 0);
    }

    /// Turn the SRAM off for `time` and on again.
    fn power_cycle(&mut self, time: Time) {
        self.write(PWRCTRL, 0);
        self.wait(time).unwrap();
        self.power_up();
    }

    pub fn puf_reset(&mut self) {
        self.write(PRESETCTRLSET2, PUF_BIT);
        self.write(PRESETCTRLCLR2, PUF_BIT);
    }

    /// Reset the chip, by SWRRESETENABLE of the PMC and SWR_RESET of SYSCON.
    pub fn chip_reset(&mut self) {
        self.write(RESETCTRL, 1 << 3);
        self.write(SWR_RESET, 0x5A00_0001);
        self.wait(Time::from_us(10)).unwrap();
        self.write(AHBCLKCTRLSET2, PUF_BIT);
    }

    /// Run on until STAT has one of `bits`, which takes at most 2000 clocks.
    fn stat_wait(&mut self, bits: u32) {
        for _ in 0..2000 {
            if self.read(STAT) & bits != 0 {
                return;
            }
            self.clocks(1);
        }
        panic!("STAT is {:#x} without {bits:#x}", self.read(STAT));
    }

    /// Write `words` as the PUF asks for them, or as many as it takes.
    fn give(&mut self, register: u32, words: &[u32]) {
        let request = if register == KEYINPUT { KEYINREQ } else { CODEINREQ };
        for &word in words {
            self.stat_wait(request | ERROR);
            if self.read(STAT) & ERROR != 0 {
                return;
            }
            self.write(register, word);
        }
    }

    /// Read words as the PUF has them, until the operation is over.
    fn take(&mut self, register: u32) -> Vec<u32> {
        let available = if register == KEYOUTPUT { KEYOUTAVAIL } else { CODEOUTAVAIL };
        let mut words = Vec::new();
        loop {
            self.stat_wait(available | SUCCESS | ERROR);
            if self.read(STAT) & available == 0 {
                return words;
            }
            words.push(self.read(register));
        }
    }

    fn enroll(&mut self) -> Vec<u32> {
        self.write(CTRL, ENROLL);
        self.take(CODEOUTPUT)
    }

    /// Start with `code`. Returns whether that was successful.
    fn start(&mut self, code: &[u32]) -> bool {
        self.write(CTRL, START);
        self.give(CODEINPUT, code);
        self.stat_wait(SUCCESS | ERROR);
        self.read(STAT) & SUCCESS != 0
    }

    /// The key code of `key` with the index `index`.
    fn key_set(&mut self, index: u32, key: &[u32]) -> Vec<u32> {
        self.write(KEYINDEX, index);
        self.write(KEYSIZE, (key.len() as u32 / 2) & 0x3F);
        self.write(CTRL, SETKEY);
        self.give(KEYINPUT, key);
        self.take(CODEOUTPUT)
    }

    /// The key code of a new key with `words` words.
    fn key_generate(&mut self, index: u32, words: u32) -> Vec<u32> {
        self.write(KEYINDEX, index);
        self.write(KEYSIZE, (words / 2) & 0x3F);
        self.write(CTRL, GENERATEKEY);
        self.take(CODEOUTPUT)
    }

    /// The key that is in `code`, which is empty for one of index 0.
    fn key_get(&mut self, code: &[u32]) -> Vec<u32> {
        self.write(CTRL, GETKEY);
        self.give(CODEINPUT, code);
        self.take(KEYOUTPUT)
    }

    /// Put `key` into the hold registers that `enable` has as enabled.
    pub fn key_hide(&mut self, enable: u32, key: &[u32]) {
        let code = self.key_set(0, key);
        self.write(KEYENABLE, enable);
        assert_eq!(self.key_get(&code), []);
        assert_eq!(self.read(STAT), SUCCESS);
    }
}

/// Tables 951 to 975.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = on(Bench::new());
    for register in [KEYINDEX, KEYSIZE, ALLOW, IFSTAT, VERSION, INTEN, INTSTAT, PWRCTRL, CFG] {
        assert_eq!(b.read(register), 0, "{register:#x}");
    }
    assert_eq!(b.read(STAT), BUSY);
    assert_eq!((b.read(KEYLOCK), b.read(KEYENABLE), b.read(SHIFT_STATUS)), (0xAA, 0x55, 0));
    assert_eq!((b.read(IDXBLK_L), b.read(IDXBLK_H)), (0x8000_AAAA, 0x8000_AAAA));
    assert_eq!((b.read(IDXBLK_L_DP), b.read(IDXBLK_H_DP)), (0xAAAA, 0xAAAA));
}

/// Table 966: RAMSTAT "is set to 1 when PUF RAM completes initialization after
/// RAMON bit is set and cleared when RAMON bit is cleared".
#[test]
fn ramstat_follows_ramon() {
    let mut b = on(Bench::new());
    b.write(PWRCTRL, RAMON);
    assert_eq!(b.read(PWRCTRL), RAMON);
    b.clocks(100);
    assert_eq!(b.read(PWRCTRL), RAMON | RAMSTAT);
    b.write(PWRCTRL, 0);
    assert_eq!(b.read(PWRCTRL), 0);
}

/// Table 976: 46.2 k clocks.
#[test]
fn the_puf_initializes_itself_after_power_on() {
    let mut b = on(Bench::new());
    b.write(PWRCTRL, RAMON);
    b.clocks(46_000);
    assert_eq!((b.read(STAT), b.read(ALLOW)), (BUSY, 0));
    b.clocks(400);
    assert_eq!((b.read(STAT), b.read(ALLOW)), (SUCCESS, ALLOWENROLL | ALLOWSTART));
}

/// Table 976, in which the numbers "may vary because of internal runtime
/// variations". They are for a program that waits for nothing else.
#[test]
fn the_operations_take_their_clocks() {
    let activation = cold().enroll();
    let clocks = |b: &mut Bench, operation: &dyn Fn(&mut Bench)| {
        let start = b.0.cycles();
        operation(b);
        b.0.cycles() - start
    };
    let is_about = |found: u64, expected: u64| {
        assert!(found.abs_diff(expected) <= expected / 50, "{found} for {expected}");
    };
    is_about(clocks(&mut cold(), &|b| _ = b.enroll()), 17_100);
    let mut b = cold();
    is_about(clocks(&mut b, &|b| assert!(b.start(&activation))), 37_000);
    for words in [4, 8] {
        is_about(clocks(&mut b, &|b| _ = b.key_generate(1, words)), 1_800);
        is_about(clocks(&mut b, &|b| _ = b.key_set(1, &LONG[..words as usize])), 2_000);
        let code = b.key_set(1, &LONG[..words as usize]);
        is_about(clocks(&mut b, &|b| _ = b.key_get(&code)), 2_100);
    }
}

/// Figure 179 and section 47.11.7.1: "After enrollment, only the Set Key
/// operations can be performed", and after the start "Set Key and Get Key".
#[test]
fn the_state_decides_which_operations_are_allowed() {
    let mut b = cold();
    let code = b.enroll();
    assert_eq!((b.read(STAT), b.read(ALLOW)), (SUCCESS, ALLOWSETKEY));
    b.key_set(1, &KEY);
    assert_eq!((b.read(STAT), b.read(ALLOW)), (SUCCESS, ALLOWSETKEY));
    let mut b = cold();
    b.write(CTRL, START);
    assert_eq!((b.read(STAT), b.read(ALLOW)), (BUSY, 0));
    b.give(CODEINPUT, &code);
    b.stat_wait(SUCCESS);
    assert_eq!(b.read(ALLOW), ALLOWSETKEY | ALLOWGETKEY);
    b.key_generate(1, 4);
    assert_eq!(b.read(ALLOW), ALLOWSETKEY | ALLOWGETKEY);
}

/// Figure 179: a reset leads from the cold state to itself, from the started to
/// the warm one, and from the enrolled to the error state.
#[test]
fn a_reset_goes_on_from_the_state_before() {
    let mut b = cold();
    b.puf_reset();
    assert_eq!((b.read(PWRCTRL), b.read(STAT)), (0, BUSY));
    b.power_up();
    assert_eq!(b.read(ALLOW), ALLOWENROLL | ALLOWSTART);
    let code = b.enroll();
    b.puf_reset();
    b.power_up();
    assert_eq!((b.read(STAT), b.read(ALLOW)), (ERROR, 0));

    let mut b = cold();
    assert!(b.start(&code));
    b.puf_reset();
    b.power_up();
    assert_eq!((b.read(STAT), b.read(ALLOW)), (SUCCESS, ALLOWSTART));
    assert!(b.start(&code));
}

/// Section 47.11.4: "up to 400 ms second delay is required before the PUF SRAM
/// can be powered again". Here it is always that long, for the worst case.
#[test]
fn an_sram_that_was_off_for_400_ms_starts_anew() {
    let mut b = cold();
    let code = b.enroll();
    b.power_cycle(Time::from_ms(50));
    assert_eq!((b.read(STAT), b.read(ALLOW)), (ERROR, 0));
    b.power_cycle(Time::from_ms(400));
    assert_eq!((b.read(STAT), b.read(ALLOW)), (SUCCESS, ALLOWENROLL | ALLOWSTART));
    assert!(b.start(&code));
}

/// Section 47.11.7.1: a zeroization or "a wrong activation code" leads to the
/// error state. "The only way to leave this state is by repowering the device."
#[test]
fn a_zeroization_and_a_wrong_activation_code_are_errors() {
    let mut code = cold().enroll();
    let mut b = cold();
    b.write(CTRL, ZEROIZE);
    assert_eq!((b.read(STAT), b.read(ALLOW)), (ERROR, 0));
    b.puf_reset();
    b.power_up();
    assert_eq!(b.read(STAT), ERROR);

    for word in [0, 1, 2, 297] {
        let mut b = cold();
        code[word] ^= 1 << 20;
        assert!(!b.start(&code), "{word}");
        assert_eq!((b.read(STAT), b.read(ALLOW)), (ERROR, 0));
        code[word] ^= 1 << 20;
    }
    assert!(cold().start(&code));
}

/// Section 47.11.7.2: "AC size = 9536 bits (1192 bytes)".
#[test]
fn an_activation_code_has_1192_bytes() {
    assert_eq!(4 * cold().enroll().len(), 1192);
}

/// Section 47.11.1: the secret is "derived from SRAM", so that the codes are of
/// one chip, which here the seed makes.
#[test]
fn the_activation_code_of_another_chip_does_not_start_the_puf() {
    let seeded = |seed| {
        let chip = Standalone::within(Sim::with_seed(seed), config(), |_, _, chip| chip).unwrap();
        let mut b = on(Bench::idling(chip));
        b.power_up();
        b
    };
    let code = seeded(1).enroll();
    assert!(seeded(1).start(&code));
    assert!(!seeded(2).start(&code));
}

/// Two enrollments give two activation codes, and the key codes are of one.
#[test]
fn a_key_code_is_of_one_enrollment() {
    let mut b = cold();
    let first = b.enroll();
    let key_code = b.key_set(3, &KEY);
    b.power_cycle(Time::from_ms(400));
    let second = b.enroll();
    assert_ne!(first, second);
    for (code, key) in [(first, &KEY[..]), (second, &[])] {
        let mut b = cold();
        assert!(b.start(&code));
        assert_eq!(b.key_get(&key_code), key);
    }
}

/// Table 977, and table 978 and figure 180 for the header: the type, the index
/// and KEYSIZE in the bytes 0, 1 and 3.
#[test]
fn a_key_code_has_the_size_and_the_header_of_the_tables() {
    let mut b = started();
    for (size, bytes) in
        [(1, 52), (2, 52), (4, 52), (5, 84), (8, 84), (9, 116), (16, 148), (32, 276), (0, 532)]
    {
        let words = if size == 0 { 128 } else { 2 * size };
        let code = b.key_generate(5, words);
        assert_eq!((4 * code.len(), code[0]), (bytes, size << 24 | 5 << 8 | 1), "{size}");
        let key: Vec<u32> = (0..words).collect();
        let code = b.key_set(15, &key);
        assert_eq!((4 * code.len(), code[0]), (bytes, size << 24 | 15 << 8), "{size}");
        assert_eq!(b.key_get(&code), key, "{size}");
    }
}

/// Section 47.11.3: Get Key retrieves the key of a Set Key operation, and "Each
/// time a Generate Key operation is executed a new unique key is generated".
#[test]
fn a_key_comes_back_from_its_key_code() {
    let mut b = started();
    let code = b.key_set(0xA, &LONG);
    assert!(!code.windows(2).any(|words| LONG.windows(2).any(|key| key == words)));
    assert_eq!(b.key_get(&code), LONG);
    let [first, second] = [(); 2].map(|_| b.key_generate(1, 8));
    let keys = [&first, &second].map(|code| b.key_get(code));
    assert_eq!(keys[0].len(), 8);
    assert_ne!(keys[0], keys[1]);
    assert_eq!(b.key_get(&first), keys[0]);
}

/// Section 47.11.7.4: "The key index related to this KC appears on KEYOUTIDX".
#[test]
fn keyoutindex_has_the_index_of_the_key() {
    let mut b = started();
    let code = b.key_set(0xA, &KEY);
    b.write(KEYINDEX, 3);
    b.write(CTRL, GETKEY);
    b.give(CODEINPUT, &code);
    b.stat_wait(KEYOUTAVAIL);
    assert_eq!(b.read(KEYOUTINDEX), 0xA);
}

/// Table 965: the error state, "for example, an incorrect key code". The type
/// of a header has reserved values (table 978).
#[test]
fn a_wrong_key_code_is_an_error() {
    let activation = cold().enroll();
    for (word, bits) in [(0, 2), (0, 1), (0, 1 << 8), (0, 1 << 16), (1, 1), (12, 1 << 31)] {
        let mut b = cold();
        assert!(b.start(&activation));
        let mut code = b.key_set(1, &KEY);
        code[word] ^= bits;
        assert_eq!(b.key_get(&code), [], "{word} {bits:#x}");
        assert_eq!((b.read(STAT), b.read(ALLOW)), (ERROR, 0), "{word} {bits:#x}");
    }
}

/// Table 962 has what sets ERROR, and "writing a 1 clears the error flag".
#[test]
fn a_wrong_access_sets_the_error_of_the_interface() {
    let mut b = cold();
    let check = |b: &mut Bench, what: &str| {
        assert_eq!(b.read(IFSTAT), 1, "{what}");
        b.write(IFSTAT, 0);
        assert_eq!(b.read(IFSTAT), 1, "{what}");
        b.write(IFSTAT, 1);
        assert_eq!(b.read(IFSTAT), 0, "{what}");
    };
    for register in [STAT, ALLOW, CODEOUTPUT, KEYOUTINDEX, KEYOUTPUT, VERSION] {
        b.write(register, 0);
        check(&mut b, &format!("a write of {register:#x}, which is read-only"));
    }
    for register in [KEYINPUT, CODEINPUT] {
        b.read(register);
        check(&mut b, &format!("a read of {register:#x}, which is write-only"));
        b.write(register, 0);
        check(&mut b, &format!("a write of {register:#x} without a request"));
    }
    for register in [CODEOUTPUT, KEYOUTPUT, KEYOUTINDEX] {
        b.read(register);
        check(&mut b, &format!("a read of {register:#x} with nothing available"));
    }
    b.write(CTRL, ENROLL | START);
    check(&mut b, "two commands");
    for command in [SETKEY, GENERATEKEY, GETKEY] {
        b.write(CTRL, command);
        check(&mut b, &format!("the command {command:#x}, which is not allowed"));
    }
    assert_eq!((b.read(STAT), b.read(ALLOW)), (SUCCESS, ALLOWENROLL | ALLOWSTART));
}

/// Tables 964 and 965: the flags are those of STAT, of which the program clears
/// READY with a 1 alone, and the interrupt has those that are enabled.
#[test]
fn intstat_has_the_enabled_flags() {
    let mut b = on(Bench::new());
    b.write(INTEN, READY);
    b.power_up();
    assert_eq!(b.read(INTSTAT), READY);
    b.write(INTSTAT, READY);
    assert_eq!(b.read(INTSTAT), 0);
    b.write(INTEN, SUCCESS | CODEOUTAVAIL);
    assert_eq!(b.read(INTSTAT), SUCCESS);
    b.write(INTSTAT, SUCCESS);
    assert_eq!(b.read(INTSTAT), SUCCESS);
    b.write(CTRL, ENROLL);
    assert_eq!(b.read(INTSTAT), 0);
    b.stat_wait(CODEOUTAVAIL);
    assert_eq!(b.read(INTSTAT), CODEOUTAVAIL);
    b.read(CODEOUTPUT);
    assert_eq!(b.read(INTSTAT), 0);
    b.write(INTEN, ERROR);
    b.write(CTRL, ZEROIZE);
    assert_eq!(b.read(INTSTAT), ERROR);
}

/// Table 8 has the interrupt.
#[test]
fn an_enabled_flag_interrupts() {
    let mut b = on(Bench::counting(INTSTAT, READY));
    b.write(INTEN, READY);
    b.power_up();
    b.clocks(100);
    assert_eq!(b.interrupts(IRQ), 1);
    b.write(CTRL, ENROLL);
    b.take(CODEOUTPUT);
    b.clocks(100);
    assert_eq!(b.interrupts(IRQ), 2);
}

/// Table 967: BLOCKENROLL_SETKEY blocks the enrollment and new key codes until
/// a reset. Section 47.11.3 has the register as "R/W1S".
#[test]
fn blocked_enrollments_and_key_codes_are_not_allowed() {
    let mut b = cold();
    b.write(CFG, BLOCKENROLL_SETKEY);
    b.write(CFG, 0);
    assert_eq!((b.read(CFG), b.read(ALLOW)), (BLOCKENROLL_SETKEY, ALLOWSTART));
    b.write(CTRL, ENROLL);
    assert_eq!((b.read(IFSTAT), b.read(STAT)), (1, SUCCESS));
    let mut b = started();
    b.write(CFG, BLOCKENROLL_SETKEY);
    assert_eq!(b.read(ALLOW), ALLOWGETKEY);
    b.chip_reset();
    assert_eq!(b.read(CFG), 0);
}

/// Table 967: BLOCKKEYOUTPUT is for the key of index 15.
#[test]
fn a_blocked_key_output_hides_the_key_of_index_15() {
    let mut b = started();
    let codes = [14, 15].map(|index| b.key_set(index, &KEY));
    b.write(CFG, BLOCKKEYOUTPUT);
    assert_eq!(b.key_get(&codes[0]), KEY);
    assert_eq!(b.key_get(&codes[1]), [0; 4]);
}

/// Tables 971 to 974: an index is accessible if its fields in the register and
/// in the duplicate are 0x2. With LOCK_IDX as 0x1 they stay until a power-on
/// reset.
#[test]
fn a_blocked_index_gives_no_key() {
    for (register, index, value) in [
        (IDXBLK_L, 2, 0x8000_AA9A),
        (IDXBLK_L_DP, 2, 0xAA9A),
        (IDXBLK_H, 12, 0x8000_A9AA),
        (IDXBLK_H_DP, 12, 0xA9AA),
    ] {
        let mut b = started();
        let blocked = b.key_set(index, &KEY);
        let other = b.key_set(index + 1, &KEY);
        b.write(register, value);
        assert_eq!(b.read(register), value);
        assert_eq!(b.key_get(&other), KEY);
        b.write(CTRL, GETKEY);
        b.give(CODEINPUT, &blocked[..12]);
        b.stat_wait(CODEINREQ);
        let fault = b.refusal(CODEINPUT, blocked[12]);
        assert!(fault.contains("PUF") && fault.contains("blocked index"), "{fault}");
    }
    let mut b = on(Bench::new());
    b.write(IDXBLK_H, 0x4000_AAA9);
    b.write(IDXBLK_H, 0x8000_AAAA);
    b.write(IDXBLK_H_DP, 0xAAAA);
    b.chip_reset();
    assert_eq!(b.read(IDXBLK_H), 0x4000_AAA9);
}

/// Section 47.11.5.1, the key loading procedure, and table 975. `fsl_puf.c`
/// checks that the count is that of the words less one.
#[test]
fn a_key_of_index_0_goes_into_the_enabled_hold_register() {
    let mut b = started();
    b.key_hide(0x56, &LONG);
    assert_eq!(b.read(SHIFT_STATUS), 0x0007);
    b.write(KEYMASK0, 0x1234_5678);
    b.key_hide(0x95, &KEY);
    assert_eq!(b.read(SHIFT_STATUS), 0x3007);
    b.write(KEYRESET, 0x56);
    assert_eq!(b.read(SHIFT_STATUS), 0x3000);
    // Without a register that is enabled it goes nowhere.
    b.key_hide(NONE, &KEY);
    assert_eq!(b.read(SHIFT_STATUS), 0x3000);
}

/// Section 47.11.5.1 has the hold register reset before a key is loaded. What
/// another key does is not in the manual.
#[test]
fn a_key_for_a_hold_register_that_has_one_is_a_fault() {
    let mut b = started();
    b.key_hide(0x56, &KEY);
    let code = b.key_set(0, &KEY);
    b.write(CTRL, GETKEY);
    b.give(CODEINPUT, &code[..12]);
    b.stat_wait(CODEINREQ);
    let fault = b.refusal(CODEINPUT, code[12]);
    assert!(fault.contains("hold register that has one"), "{fault}");
}

/// Table 968: with 0x1, a write to the key's fields of KEYENABLE and KEYRESET
/// "is NOT allowed", and the field stays "until a POR occurs".
#[test]
fn a_locked_key_stays() {
    let mut b = started();
    b.key_hide(0x56, &KEY);
    b.write(KEYLOCK, 0xA9);
    b.write(KEYLOCK, ALL);
    assert_eq!(b.read(KEYLOCK), 0xA9);
    b.write(KEYRESET, ALL);
    b.write(KEYENABLE, NONE);
    assert_eq!((b.read(SHIFT_STATUS), b.read(KEYENABLE)), (0x3, 0x56));
    b.chip_reset();
    assert_eq!(b.read(KEYLOCK), 0xA9);
}

/// Section 47.11.2: "certain registers in key management wrapper are reset only
/// on global system reset, not on this IP reset".
#[test]
fn the_keys_stay_through_a_reset_of_the_puf_alone() {
    let mut b = started();
    b.key_hide(0x56, &KEY);
    b.write(CFG, BLOCKKEYOUTPUT);
    b.puf_reset();
    assert_eq!((b.read(SHIFT_STATUS), b.read(KEYENABLE)), (0x3, 0x56));
    assert_eq!((b.read(CFG), b.read(KEYINDEX), b.read(KEYSIZE)), (BLOCKKEYOUTPUT, 0, 0));
    b.chip_reset();
    assert_eq!((b.read(SHIFT_STATUS), b.read(KEYENABLE)), (0, 0x55));
}

/// What is reserved in tables 952 to 974.
#[test]
fn a_reserved_value_is_a_fault() {
    for (register, value) in [
        (CTRL, 1 << 5),
        (KEYINDEX, 16),
        (KEYSIZE, 64),
        (INTEN, 1 << 3),
        (PWRCTRL, 4),
        (CFG, 4),
        (KEYLOCK, 0xA8),
        (KEYENABLE, 0x57),
        (KEYRESET, 0x1AA),
        (IDXBLK_L, 0x8000_AA8A),
        (IDXBLK_H, 0x0000_AAAA),
        (IDXBLK_H_DP, 0xAAAB),
    ] {
        let fault = cold().refusal(register, value);
        assert!(fault.contains("PUF"), "{register:#x}: {fault}");
    }
}

#[test]
fn the_puf_does_not_work_without_its_clock() {
    let mut b = cold();
    b.write(CTRL, ENROLL);
    b.write(AHBCLKCTRLCLR2, PUF_BIT);
    let fault = b.wait(Time::from_ms(1)).unwrap_err().to_string();
    assert!(fault.contains("the PUF at work while its clock is off"), "{fault}");
}

/// Section 7.2.6.2: if the key store is valid, the "ROM issues PUF start
/// procedure, which initializes PUF and loads the activation code".
#[test]
fn a_key_store_has_the_boot_start_the_puf() {
    let mut b = cold();
    let activation = b.enroll();
    let key_code = b.key_set(4, &KEY);
    let store = |header: u32, code: &[u32]| {
        let words = [header, 0].into_iter().chain(code.iter().copied());
        let data = words.flat_map(u32::to_le_bytes).collect();
        let mut b = Bench::new();
        b.0.load(&[Segment { addr: KEY_STORE, data }]).unwrap();
        b
    };
    let mut b = store(KEY_STORE_VALID, &activation);
    for _ in 0..2 {
        b.wait(Time::from_us(10)).unwrap();
        b.write(AHBCLKCTRLSET2, PUF_BIT);
        assert_eq!((b.read(STAT), b.read(ALLOW)), (SUCCESS, ALLOWSETKEY | ALLOWGETKEY));
        assert_eq!(b.key_get(&key_code), KEY);
        b.chip_reset();
    }

    let mut b = on(store(0, &activation));
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!((b.read(PWRCTRL), b.read(STAT)), (0, BUSY));

    let mut other = activation;
    other[100] ^= 1;
    let fault = store(KEY_STORE_VALID, &other).wait(Time::from_us(10)).unwrap_err().to_string();
    assert!(fault.contains("activation code is not of this chip"), "{fault}");
}

/// The engine, its registers and the bits of section 47.12.
const HASHCRYPT: u32 = 0x400A_4000;
const HASH_CTRL: u32 = HASHCRYPT;
const HASH_STATUS: u32 = HASHCRYPT + 0x04;
const INDATA: u32 = HASHCRYPT + 0x20;
const OUTDATA0: u32 = HASHCRYPT + 0x40;
const CRYPTCFG: u32 = HASHCRYPT + 0x80;
const NEW_AES: u32 = 1 << 4 | 4;
const NEEDKEY: u32 = 1 << 4;
/// Big-endian blocks, AESSECRET, and the size of 256 bits.
const SECRET: u32 = 0xF | 1 << 7;
const AES256: u32 = 2 << 8;

/// FIPS 197 appendix C: the plain text, and what it gives with the keys that
/// count from 0x00 on, of 128, 192 and 256 bits.
const PLAIN: u128 = 0x00112233_44556677_8899AABB_CCDDEEFF;
const CIPHERS: [u128; 3] = [
    0x69C4E0D8_6A7B0430_D8CDB780_70B4C55A,
    0xDDA97CA4_864CDFE0_6EAF70A0_EC0D7191,
    0x8EA2B7CA_516745BF_EAFC4990_4B496089,
];

/// The words of the key of `count` words that counts from 0x00 on, as
/// `PUF_SetUserKey` writes one of index 0: the last first, and big-endian.
fn counting(count: u32) -> Vec<u32> {
    (0..count).rev().map(|n| 0x0001_0203 + 0x0404_0404 * n).collect()
}

/// A started PUF with the AES engine's clock on.
fn with_engine() -> Bench {
    let mut b = started();
    b.write(AHBCLKCTRLSET2, HASH_BIT);
    b
}

impl Bench {
    /// The result of AES for [`PLAIN`].
    fn encrypt(&mut self) -> u128 {
        for bytes in PLAIN.to_be_bytes().as_chunks().0 {
            self.write(INDATA, u32::from_le_bytes(*bytes));
        }
        self.clocks(80);
        (0..4).fold(0, |result, n| result << 32 | u128::from(self.read(OUTDATA0 + 4 * n)))
    }
}

/// Section 47.12.2: with AESSECRET the key is that of the PUF. Section 47.11.5:
/// "The AES key can be 128-bits, 192-bits or 256-bits in length."
#[test]
fn aes_takes_the_hidden_key() {
    for (n, cipher) in (0..).zip(CIPHERS) {
        let mut b = with_engine();
        b.key_hide(0x56, &counting(4 + 2 * n));
        b.write(CRYPTCFG, SECRET | n << 8);
        b.write(HASH_CTRL, NEW_AES);
        b.clocks(3);
        assert_eq!(b.read(HASH_STATUS) & NEEDKEY, 0);
        assert_eq!(b.encrypt(), cipher, "{n}");
    }
}

/// Table 984: NEEDKEY is for a key that is not there, which `fsl_hashcrypt.c`
/// takes for a hidden key that is missing.
#[test]
fn aes_waits_for_a_hidden_key_that_is_not_there() {
    let mut b = with_engine();
    b.write(CRYPTCFG, SECRET);
    b.write(HASH_CTRL, NEW_AES);
    b.clocks(3);
    assert_eq!(b.read(HASH_STATUS) & NEEDKEY, NEEDKEY);
    b.key_hide(0x56, &counting(4));
    assert_eq!(b.read(HASH_STATUS) & NEEDKEY, 0);
    assert_eq!(b.encrypt(), CIPHERS[0]);
    b.write(CRYPTCFG, SECRET | AES256);
    let fault = b.refusal(HASH_CTRL, NEW_AES);
    assert!(fault.contains("another length than AESKEYSZ"), "{fault}");
}
