//! The secure AHB controller of the LPC55S69 against the user manual, UM11126
//! rev 2.8 section 46.4, and NXP's SDK.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_lpc::lpc55s69::Config;

use crate::bench::{Bench, PMC, SYSCON, config};
use crate::cpu1;
use crate::dma::{
    self, DMA0, DMA1, DSTINC, ENABLESET, ERRINT, FROM, NOW, SRCINC, TO, WORDS, transfers,
};
use crate::hashcrypt::{self, MEMADDR, MEMCTRL, SHA256, STATUS};

/// The registers of table 873.
const BASE: u32 = 0x400A_C000;
const FLASH_MEM_RULE0: u32 = BASE + 0x10;
const RAM0_SLAVE_RULE: u32 = BASE + 0x50;
const RAM0_MEM_RULE0: u32 = BASE + 0x60;
const RAM3_SLAVE_RULE: u32 = BASE + 0xB0;
const APB_BRIDGE_SLAVE_RULE: u32 = BASE + 0xF0;
const BRIDGE0_MEM_CTRL0: u32 = BASE + 0x100;
const SEC_CTRL_MEM_RULE: u32 = BASE + 0x150;
const VIO_ADDR0: u32 = BASE + 0xE00;
const VIO_MISC_INFO0: u32 = BASE + 0xE80;
const VIO_INFO_VALID: u32 = BASE + 0xF00;
const GPIO_MASK0: u32 = BASE + 0xF80;
const CPU_INT_MASK0: u32 = BASE + 0xF90;
const MASK_LOCK: u32 = BASE + 0xFBC;
const SEC_LEVEL: u32 = BASE + 0xFD0;
const ANTI_POL: u32 = BASE + 0xFD4;
const CPU0_LOCK: u32 = BASE + 0xFEC;
const CPU1_LOCK: u32 = BASE + 0xFF0;
const MISC_CTRL_DP: u32 = BASE + 0xFF8;
const MISC_CTRL: u32 = BASE + 0xFFC;

/// MISC_CTRL_REG as NXP's `tzm_config.c` has it: with the checking on, in
/// strict mode and without a check of the privilege (table 950).
const CHECKED: u32 = 0xAAA6;
/// The same with both checks of the privilege, and in tier mode.
const PRIVILEGE: u32 = CHECKED ^ 0b1111 << 4;
const TIERS: u32 = PRIVILEGE ^ 0b1111 << 10;

/// The levels that a rule names (table 874).
const NS_USER: u32 = 0;
const NS_PRIV: u32 = 1;
const S_USER: u32 = 2;
const S_PRIV: u32 = 3;

/// Bit 28 of an address.
const SECURE: u32 = 1 << 28;

/// Where the program of [`Probe`] has what it is to do, and what came of it.
const BOX: u32 = 0x2003_0000;

/// A chip whose CPU0 loads and stores what a test asks for, at any of the four
/// levels: Secure or not by bit 28 of the address, as the SAU has the addresses
/// without it from 0x0008_0000 on as Non-secure, and as unprivileged code does
/// by LDRT and STRT. It keeps what a BusFault says.
struct Probe(Bench);

impl Probe {
    /// One with the checking off.
    fn new() -> Probe {
        Probe::of(config())
    }

    /// The same for a chip of `config`.
    #[expect(clippy::too_many_lines, reason = "most of it is the program")]
    fn of(config: Config) -> Probe {
        let program = thumb_asm!(
            cpu = "cortex-m33",
            base = "0x0",
            "
                .word 0x3003F000, main, 0, hard, 0, bus
                .fill 59, 4, 0
                .word call // 49
                .fill 3, 4, 0
                .word violation // 53
                .org 0x200
                .thumb_func
            hard:
                b .
                .thumb_func
            bus:
                ldr r4, =0xE000ED28
                ldr r5, [r4]
                str r5, [r4]
                str r5, [r0, #12]
                ldr r5, [r4, #16]
                str r5, [r0, #16]
                ldr r5, [sp, #24] // go on after the access
                add r5, #4
                str r5, [sp, #24]
                bx lr
                .thumb_func
            call:
                ldr r5, [r0, #20]
                add r5, #1
                str r5, [r0, #20]
                bx lr
                .thumb_func
            violation:
                ldr r5, [r0, #24]
                add r5, #1
                str r5, [r0, #24]
                ldr r4, =0xE000E184 // once only
                mov r5, #0x200000
                str r5, [r4]
                dsb
                bx lr
                .thumb_func
            main:
                ldr r0, =0xE000ED24
                mov r1, #0x20000 // BUSFAULTENA
                str r1, [r0]
                ldr r0, =0xE000E104
                mov r1, #0x220000
                str r1, [r0]
                ldr r0, =0xE000EDD0
                ldr r3, =regions
                mov r1, #0
            1:
                str r1, [r0, #8]
                ldr r2, [r3], #4
                str r2, [r0, #12]
                ldr r2, [r3], #4
                str r2, [r0, #16]
                add r1, #1
                cmp r1, #3
                bne 1b
                mov r1, #1
                str r1, [r0]
                dsb
                isb
                ldr r0, =0x30030000
            next:
                ldr r1, [r0]
                cmp r1, #0
                beq next
                ldr r2, [r0, #4]
                ldr r3, [r0, #8]
                cmp r1, #2
                beq 2f
                cmp r1, #3
                beq 3f
                cmp r1, #4
                beq 4f
                cmp r1, #5
                beq 5f
                ldr.w r3, [r2]
                b done
            2:
                str.w r3, [r2]
                b done
            3:
                ldrt r3, [r2]
                b done
            4:
                strt r3, [r2]
                b done
            5:
                bx r2
            done:
                dsb
                str r3, [r0, #8]
                mov r1, #0
                str r1, [r0]
                b next
                .balign 4
            regions:
                .word 0x00080000, 0x000FFFE1
                .word 0x20000000, 0x2FFFFFE1
                .word 0x40000000, 0x4FFFFFE1
            "
        );
        let mut b = Bench::running_with(config, program);
        b.wait(Time::from_us(20)).unwrap();
        Probe(b)
    }

    /// One with `control` in MISC_CTRL_REG and its duplicate. The flash and
    /// SRAM 3, which the program needs, take Secure privileged accesses.
    fn with(control: u32) -> Probe {
        let mut probe = Probe::new();
        probe.0.write(FLASH_MEM_RULE0, S_PRIV);
        probe.0.write(RAM3_SLAVE_RULE, S_PRIV);
        probe.0.write(MISC_CTRL, control);
        probe.0.write(MISC_CTRL_DP, control);
        probe
    }

    fn start(&mut self, command: u32, address: u32, value: u32) {
        self.0.write(BOX + 4, address);
        self.0.write(BOX + 8, value);
        self.0.write(BOX + 12, 0);
        self.0.write(BOX, command);
    }

    fn access_start(&mut self, level: u32, address: u32, stored: Option<u32>) {
        let command = 1 + u32::from(stored.is_some()) + if level & 1 == 0 { 2 } else { 0 };
        self.start(command, at(level, address), stored.unwrap_or(0));
    }

    /// Load from `address`, or store to it, at `level`. What is read, or the
    /// address of a precise BusFault.
    fn access(&mut self, level: u32, address: u32, stored: Option<u32>) -> Result<u32, u32> {
        self.access_start(level, address, stored);
        self.0.wait(Time::from_us(20)).unwrap();
        assert_eq!(self.0.read(BOX), 0, "the program is done with the access");
        match self.0.read(BOX + 12) {
            0 => Ok(self.0.read(BOX + 8)),
            cfsr => {
                assert_eq!(cfsr, 0x8200, "PRECISERR and BFARVALID");
                Err(self.0.read(BOX + 16))
            }
        }
    }

    fn load(&mut self, level: u32, address: u32) -> Result<u32, u32> {
        self.access(level, address, None)
    }

    fn store(&mut self, level: u32, address: u32, value: u32) -> Result<u32, u32> {
        self.access(level, address, Some(value))
    }

    /// What an access at `level` stops the run with.
    fn fault(&mut self, level: u32, address: u32, stored: Option<u32>) -> String {
        self.access_start(level, address, stored);
        self.0.wait(Time::from_us(20)).unwrap_err().to_string()
    }

    /// How often the interrupts HYPERVISOR and SEC_VIO were taken. The latter
    /// is turned off by the first.
    fn interrupts(&mut self) -> (u32, u32) {
        (self.0.read(BOX + 20), self.0.read(BOX + 24))
    }

    /// The address and the information of the most recent violation on `port`.
    fn violation(&mut self, port: u32) -> (u32, u32) {
        (self.0.read(VIO_ADDR0 + 4 * port), self.0.read(VIO_MISC_INFO0 + 4 * port))
    }

    /// Have all of SRAM 0 at `level`.
    fn ram0(&mut self, level: u32) {
        self.0.write(RAM0_SLAVE_RULE, 0);
        self.0.write(RAM0_MEM_RULE0, 0x1111_1111 * level);
        self.0.write(RAM0_MEM_RULE0 + 4, 0x1111_1111 * level);
    }
}

/// `address` as an access at `level` has it.
fn at(level: u32, address: u32) -> u32 {
    if level & 2 != 0 { address | SECURE } else { address }
}

const RAM0: u32 = 0x2000_0000;
const RAM3: u32 = 0x2003_0000;
const SYSCON_REGISTER: u32 = SYSCON + 0x200;

/// Tables 944 to 950. Table 873 has 0 for these registers, against those and
/// NXP's `PERI_AHB_SECURE_CTRL.h`.
#[test]
fn nothing_is_checked_or_locked_after_reset() {
    let mut b = Bench::new();
    for (register, value) in [
        (RAM0_MEM_RULE0, 0),
        (GPIO_MASK0, 0xFFFF_FFFF),
        (CPU_INT_MASK0 + 4, 0xFFFF_FFFF),
        (MASK_LOCK, 0xAAA),
        (SEC_LEVEL, 0x8000_0000),
        (ANTI_POL, 0xBFFF_FFFF),
        (CPU0_LOCK, 0x8000_02AA),
        (CPU1_LOCK, 0x8000_000A),
        (MISC_CTRL, 0xAAAA),
        (MISC_CTRL_DP, 0xAAAA),
    ] {
        assert_eq!(b.read(register), value, "{register:#x}");
    }
    let mut probe = Probe::new();
    probe.ram0(S_PRIV);
    assert_eq!(probe.store(NS_USER, RAM0, 5), Ok(5));
    assert_eq!(probe.load(NS_USER, RAM0), Ok(5));
    assert_eq!(probe.0.read(VIO_INFO_VALID), 0);
}

/// Table 950: in strict mode a CPU "Can execute, read and write to memories at
/// same level only", and the privilege counts with the two checks of it.
#[test]
fn in_strict_mode_an_access_takes_the_level_of_the_rule() {
    for (control, same) in [(CHECKED, 2), (PRIVILEGE, 3)] {
        let mut probe = Probe::with(control);
        for rule in 0..4 {
            probe.ram0(rule);
            probe.0.write(BRIDGE0_MEM_CTRL0, rule);
            for level in 0..4 {
                let admitted = rule & same == level & same;
                for address in [RAM0, SYSCON_REGISTER] {
                    let read = probe.load(level, address);
                    let expected = if admitted { Ok(()) } else { Err(at(level, address)) };
                    assert_eq!(read.map(|_| ()), expected, "{rule} {level} {address:#x}");
                }
                probe.0.write(RAM0, 0);
                let written = probe.store(level, RAM0, 7);
                assert_eq!(written.is_ok(), admitted, "{rule} {level}");
                assert_eq!(probe.0.read(RAM0), if admitted { 7 } else { 0 });
            }
        }
    }
}

/// Section 46.3.3: "Data accesses are allowed from higher tier master to same
/// or lower tier slave".
#[test]
fn in_tier_mode_data_may_be_at_a_lower_level() {
    let mut probe = Probe::with(TIERS);
    for rule in 0..4 {
        probe.ram0(rule);
        probe.0.write(BRIDGE0_MEM_CTRL0, rule);
        for level in 0..4 {
            for address in [RAM0, SYSCON_REGISTER] {
                let read = probe.load(level, address);
                assert_eq!(read.is_ok(), level >= rule, "{rule} {level} {address:#x}");
            }
            assert_eq!(probe.store(level, RAM0, 7).is_ok(), level >= rule, "{rule} {level}");
        }
    }
}

/// Section 46.3.3: "instruction accesses are stricter, a master can access a
/// slave only at same security tier". No document says how the Cortex-M33 takes
/// the error, so it stops the run.
#[test]
fn a_fetch_at_another_level_stops_the_run_in_either_mode() {
    for control in [CHECKED, TIERS] {
        for (rule, refused) in [(S_PRIV, false), (NS_PRIV, true)] {
            let mut probe = Probe::with(control);
            probe.ram0(rule);
            probe.0.write(RAM0, 0xE7FE_E7FE); // B .
            probe.start(5, RAM0 | SECURE | 1, 0);
            let stop = probe.0.wait(Time::from_us(20));
            assert_eq!(stop.is_err(), refused, "{control:#x} {rule}: {stop:?}");
            if let Err(fault) = stop {
                let fault = fault.to_string();
                assert!(fault.contains("a fetch from memory that refuses code"), "{fault}");
            }
        }
    }
}

/// Table 927: whether it was a write, 1 for data, the level, its inverse and
/// the number of the master, where CPU0's code bus is 0 and its system bus 1.
/// Table 939 has the flags, and section 46.3.3.4 the interrupt.
#[test]
fn a_violation_is_kept_by_the_port_and_requests_an_interrupt() {
    let mut probe = Probe::with(PRIVILEGE);
    probe.ram0(S_PRIV);
    assert_eq!(probe.0.read(VIO_INFO_VALID), 0);
    assert_eq!(probe.load(NS_PRIV, RAM0 + 0x1234), Err(RAM0 + 0x1234));
    assert_eq!(probe.violation(2), (RAM0 + 0x1234, 1 << 8 | 0b10 << 6 | 0b01 << 4 | 0b10));
    assert_eq!(probe.0.read(VIO_INFO_VALID), 1 << 2);
    assert_eq!(probe.interrupts(), (0, 1));
    // The most recent one stays.
    let secure = RAM0 | SECURE;
    assert_eq!(probe.store(S_USER, RAM0, 1), Err(secure));
    assert_eq!(probe.violation(2), (secure, 1 << 8 | 0b01 << 6 | 0b10 << 4 | 0b11));
    // The flash, on the code bus.
    probe.0.write(FLASH_MEM_RULE0 + 8, S_PRIV);
    assert_eq!(probe.load(NS_USER, 0x0008_0000), Err(0x0008_0000));
    assert_eq!(probe.violation(0), (0x0008_0000, 0b11 << 6 | 0b10));
    assert_eq!(probe.0.read(VIO_INFO_VALID), 0b101);
    probe.0.write(VIO_INFO_VALID, 0b100);
    assert_eq!(probe.0.read(VIO_INFO_VALID), 0b001);
}

/// The peripherals by their addresses, the offset and the first bit of their
/// rule and their port: tables 5, 6 and 899 to 911.
const PERIPHERALS: [(u32, u32, u32, u32); 52] = [
    (0x4000_0000, 0x100, 0, 7),
    (0x4000_1000, 0x100, 4, 7),
    (0x4000_2000, 0x100, 8, 7),
    (0x4000_3000, 0x100, 12, 7),
    (0x4000_4000, 0x100, 16, 7),
    (0x4000_5000, 0x100, 20, 7),
    (0x4000_6000, 0x100, 24, 7),
    (0x4000_8000, 0x104, 0, 7),
    (0x4000_9000, 0x104, 4, 7),
    (0x4000_C000, 0x104, 16, 7),
    (0x4000_D000, 0x104, 20, 7),
    (0x4000_E000, 0x104, 24, 7),
    (0x4001_3000, 0x108, 12, 7),
    (0x4002_0000, 0x110, 0, 7),
    (0x4002_3000, 0x110, 12, 7),
    (0x4002_8000, 0x114, 0, 7),
    (0x4002_9000, 0x114, 4, 7),
    (0x4002_A000, 0x114, 8, 7),
    (0x4002_C000, 0x114, 16, 7),
    (0x4002_D000, 0x114, 20, 7),
    (0x4003_4000, 0x118, 16, 7),
    (0x4003_5000, 0x118, 20, 7),
    (0x4003_8000, 0x11C, 0, 7),
    (0x4003_A000, 0x11C, 8, 7),
    (0x4003_B000, 0x11C, 12, 7),
    (0x4003_D000, 0x11C, 20, 7),
    (0x4008_2000, 0x120, 8, 8),
    (0x4008_4000, 0x120, 16, 8),
    (0x4008_5000, 0x120, 20, 8),
    (0x4008_6000, 0x120, 24, 8),
    (0x4008_7000, 0x120, 28, 8),
    (0x4008_8000, 0x124, 0, 8),
    (0x4008_9000, 0x124, 4, 8),
    (0x4008_A000, 0x124, 8, 8),
    (0x4008_B000, 0x124, 12, 8),
    (0x4008_C000, 0x124, 16, 8),
    (0x4009_4000, 0x130, 16, 9),
    (0x4009_5000, 0x130, 20, 9),
    (0x4009_6000, 0x130, 24, 9),
    (0x4009_7000, 0x130, 28, 9),
    (0x4009_8000, 0x134, 0, 9),
    (0x4009_B000, 0x134, 12, 9),
    (0x4009_C000, 0x134, 16, 9),
    (0x4009_F000, 0x134, 28, 9),
    (0x400A_0000, 0x140, 0, 10),
    (0x400A_2000, 0x140, 8, 10),
    (0x400A_3000, 0x140, 12, 10),
    (0x400A_4000, 0x140, 16, 10),
    (0x400A_5000, 0x140, 20, 10),
    (0x400A_6000, 0x140, 24, 10),
    (0x400A_7000, 0x140, 28, 10),
    (0x400A_8000, 0x144, 0, 10),
];

#[test]
fn each_peripheral_has_its_rule_and_its_port() {
    let mut probe = Probe::with(CHECKED);
    for (address, register, shift, port) in PERIPHERALS {
        // It alone is Secure.
        probe.0.write(BASE + register, S_USER << shift);
        probe.0.write(VIO_INFO_VALID, 0xFFF);
        assert_eq!(probe.load(NS_PRIV, address), Err(address));
        assert_eq!(probe.0.read(VIO_INFO_VALID), 1 << port, "{address:#x}");
        // It alone is not.
        probe.0.write(BASE + register, 0x2222_2222 & !(3 << shift));
        assert_eq!(probe.load(S_PRIV, address), Err(address | SECURE));
        probe.0.write(BASE + register, 0);
    }
}

/// Tables 868, 875 to 897 and 914: the parts of the flash have 32 kB, and those
/// of the ROM and the RAMs 4 kB.
#[test]
fn each_part_of_a_memory_has_its_rule() {
    let mut probe = Probe::with(CHECKED);
    // The clocks of the RAMs that do not have theirs on after reset.
    probe.0.write(SYSCON + 0x220, 0b1111 << 3);
    probe.0.write(SYSCON + 0x228, 1 << 6);
    for (start, count, size, register, port) in [
        (0x0000_0000, 20, 0x8000, 0x10, 0),
        (0x0300_0000, 32, 0x1000, 0x20, 0),
        (0x0400_0000, 8, 0x1000, 0x40, 1),
        (0x2000_0000, 16, 0x1000, 0x60, 2),
        (0x2001_0000, 16, 0x1000, 0x80, 3),
        (0x2002_0000, 16, 0x1000, 0xA0, 4),
        (RAM3, 16, 0x1000, 0xC0, 5),
        (0x2004_0000, 4, 0x1000, 0xE0, 6),
        (0x4010_0000, 4, 0x1000, 0x170, 11),
    ] {
        for register in (0..count).step_by(8).map(|part| BASE + register + part / 2) {
            probe.0.write(register, 0x2222_2222);
        }
        if start == RAM3 {
            probe.0.write(RAM3_SLAVE_RULE, 0);
        }
        for part in 0..count {
            // The program has the first part of the flash, and its data is in
            // the first of SRAM 3 and its stack in the 15th.
            if matches!((start, part), (0 | RAM3, 0) | (RAM3, 14)) {
                continue;
            }
            let register = BASE + register + part / 8 * 4;
            probe.0.write(register, 0x2222_2222 & !(3 << (part % 8 * 4)));
            probe.0.write(VIO_INFO_VALID, 0xFFF);
            for address in [start + part * size, start + (part + 1) * size - 4] {
                assert_eq!(probe.load(S_PRIV, address), Err(address | SECURE));
            }
            assert_eq!(probe.0.read(VIO_INFO_VALID), 1 << port, "{start:#x}");
            probe.0.write(register, 0x2222_2222);
        }
    }
    assert_eq!(probe.load(S_PRIV, 0x2000_1000), Ok(0));
}

/// Table 882 and its like: the rule for the whole memory "supersedes more
/// granular security rules", and so does that of an APB bridge (table 898).
/// With 0 for the former NXP's `tzm_config.c` relies on the latter.
#[test]
fn a_rule_for_the_whole_goes_before_those_of_the_parts() {
    let mut probe = Probe::with(CHECKED);
    probe.0.write(RAM0_MEM_RULE0, 0);
    assert_eq!(probe.load(NS_USER, RAM0), Ok(0));
    probe.0.write(RAM0_SLAVE_RULE, S_USER);
    assert_eq!(probe.load(NS_USER, RAM0), Err(RAM0));
    assert_eq!(probe.load(S_USER, RAM0), Ok(0));
    for (address, shift) in [(SYSCON, 0), (PMC, 4)] {
        // By its own rule, which is 0.
        probe.0.write(APB_BRIDGE_SLAVE_RULE, 0);
        assert_eq!(probe.load(S_USER, address), Err(address | SECURE));
        probe.0.write(APB_BRIDGE_SLAVE_RULE, S_USER << shift);
        assert_eq!(probe.load(NS_USER, address), Err(address));
    }
}

/// Section 46.4.40: "Write access attributes for this module are tier-4 (secure
/// privileged)". Section 46.4.80: a "Non-secure access of the secure AHB
/// Controller (always tier-4) will raise an interrupt", HYPERVISOR.
#[test]
fn only_secure_privileged_code_writes_the_registers() {
    let mut probe = Probe::with(PRIVILEGE);
    probe.0.write(SEC_CTRL_MEM_RULE, S_PRIV);
    assert_eq!(probe.store(S_PRIV, BRIDGE0_MEM_CTRL0, S_PRIV), Ok(S_PRIV));
    assert_eq!(probe.load(S_PRIV, BRIDGE0_MEM_CTRL0), Ok(S_PRIV));
    assert_eq!(probe.store(S_USER, BRIDGE0_MEM_CTRL0, 0), Err(BRIDGE0_MEM_CTRL0 | SECURE));
    assert_eq!(probe.interrupts(), (0, 1));
    assert_eq!(probe.store(NS_PRIV, BRIDGE0_MEM_CTRL0, 0), Err(BRIDGE0_MEM_CTRL0));
    assert_eq!(probe.interrupts(), (1, 1));
    assert_eq!(probe.load(NS_PRIV, BRIDGE0_MEM_CTRL0), Err(BRIDGE0_MEM_CTRL0));
    assert_eq!(probe.interrupts(), (2, 1));
    assert_eq!(probe.0.read(BRIDGE0_MEM_CTRL0), S_PRIV);
    assert_eq!(probe.0.read(VIO_INFO_VALID), 1 << 10);
}

/// The manual has a rule that lets other code read the registers, and that
/// "Non-secure accesses are denied" (note 1 of table 873).
#[test]
fn a_read_of_the_registers_by_other_code_that_its_rule_admits_has_no_model() {
    let mut probe = Probe::with(CHECKED);
    probe.0.write(SEC_CTRL_MEM_RULE, NS_USER);
    let fault = probe.fault(NS_USER, MISC_CTRL, None);
    assert!(fault.contains("AHB_SECURE_CTRL: a read that is not Secure and priv"), "{fault}");
    let fault = Probe::new().fault(NS_PRIV, MISC_CTRL, Some(0));
    assert!(fault.contains("without ENABLE_SECURE_CHECKING"), "{fault}");
}

/// Table 949: a field that differs between the two registers has its
/// restrictive value, which is the strict mode and the checks that are on.
#[test]
fn a_field_that_differs_from_its_duplicate_restricts() {
    let mut probe = Probe::with(0xAAAA);
    probe.0.write(FLASH_MEM_RULE0, S_USER);
    probe.0.write(RAM3_SLAVE_RULE, S_USER);
    assert_eq!(probe.load(S_USER, RAM0), Ok(0));
    probe.0.write(MISC_CTRL_DP, CHECKED);
    assert_eq!(probe.load(S_USER, RAM0), Err(RAM0 | SECURE));
    // The same with tier mode in one of them.
    probe.0.write(MISC_CTRL, CHECKED ^ 0b11 << 12);
    assert_eq!(probe.load(S_USER, RAM0), Err(RAM0 | SECURE));
    probe.0.write(MISC_CTRL_DP, CHECKED ^ 0b11 << 12);
    assert_eq!(probe.load(S_USER, RAM0), Ok(0));
}

/// Tables 949 and 950: a WRITE_LOCK of 1, or two that differ, locks both
/// registers and the rules. NXP's `tzm_config.c` locks the duplicate alone.
#[test]
fn a_write_lock_holds_until_a_reset() {
    for register in [MISC_CTRL, MISC_CTRL_DP] {
        let mut b = Bench::new();
        b.write(RAM0_MEM_RULE0, 0x1);
        b.write(register, 0xAAA9);
        for (locked, value) in [(RAM0_MEM_RULE0, 2), (MISC_CTRL, 0xAA9A), (MISC_CTRL_DP, 0xAA9A)] {
            let before = b.read(locked);
            b.write(locked, value);
            assert_eq!(b.read(locked), before, "{locked:#x}");
        }
        b.0.reset(Reset::External).unwrap();
        assert_eq!((b.read(RAM0_MEM_RULE0), b.read(register)), (0, 0xAAAA));
        b.write(RAM0_MEM_RULE0, 2);
        assert_eq!(b.read(RAM0_MEM_RULE0), 2);
    }
}

/// Table 944 and the last fields of tables 945 to 948.
#[test]
fn a_lock_keeps_its_register_until_a_reset() {
    let mut b = Bench::new();
    for (shift, register) in
        [(0, GPIO_MASK0), (2, GPIO_MASK0 + 4), (8, CPU_INT_MASK0), (10, CPU_INT_MASK0 + 4)]
    {
        b.write(register, 0xFFFF_0000);
        let locks = b.read(MASK_LOCK);
        b.write(MASK_LOCK, locks & !(3 << shift) | 1 << shift);
        b.write(MASK_LOCK, 0xAAA);
        b.write(register, 0);
        assert_eq!(b.read(register), 0xFFFF_0000, "{register:#x}");
    }
    assert_eq!(b.read(MASK_LOCK), 0x5A5);
    for (register, open, locked) in [
        (SEC_LEVEL, 0x8000_0010, 0x4000_0000),
        (ANTI_POL, 0xBFFF_FFEF, 0x3FFF_FFFF),
        (CPU0_LOCK, 0x8000_02AA, 0x4000_02AA),
        (CPU1_LOCK, 0x8000_000A, 0x4000_000A),
    ] {
        b.write(register, open);
        assert_eq!(b.read(register), open);
        b.write(register, locked);
        b.write(register, open);
        assert_eq!(b.read(register), locked);
    }
    b.0.reset(Reset::External).unwrap();
    assert_eq!((b.read(SEC_LEVEL), b.read(MASK_LOCK)), (0x8000_0000, 0xAAA));
}

#[test]
fn what_has_no_model_is_a_fault() {
    for (register, value, what) in [
        (MISC_CTRL, 0xAAA2, "a reserved value"),
        (MISC_CTRL, 0x1_AAAA, "a reserved value"),
        (MISC_CTRL, 0x6AAA, "IDAU_ALL_NS"),
        (SEC_LEVEL, 0x8000_0001, "a reserved value"),
        (MASK_LOCK, 0x1AAA, "a reserved value"),
        (CPU0_LOCK, 0x8000_02A9, "locking the registers of a CPU"),
        (CPU1_LOCK, 0x8000_0006, "locking the registers of a CPU"),
        (VIO_ADDR0, 0, "only read"),
    ] {
        let fault = Bench::new().refusal(register, value);
        assert!(fault.contains(what), "{register:#x}: {fault}");
    }
    // Without an abort, and with a field that differs from its duplicate.
    for (control, duplicate) in [(0xA9A6, 0xA9A6), (0xA9A6, CHECKED)] {
        let mut probe = Probe::with(CHECKED);
        probe.0.write(MISC_CTRL, control);
        probe.0.write(MISC_CTRL_DP, duplicate);
        let fault = probe.fault(S_PRIV, RAM0, None);
        assert!(fault.contains("DISABLE_VIOLATION_ABORT"), "{fault}");
    }
}

/// Have the master whose field is at `shift` at `level`, in MASTER_SEC_LEVEL
/// and its inverse (tables 945 and 946).
fn master_level(b: &mut Bench, shift: u32, level: u32) {
    b.write(SEC_LEVEL, 2 << 30 | level << shift);
    b.write(ANTI_POL, 2 << 30 | 0x3FFF_FFFF & !(level << shift));
}

/// Have `dma` copy four words from [`FROM`] to [`TO`], at these addresses with
/// `high` added.
fn copy(b: &mut Bench, dma: u32, high: u32) {
    b.dma_on();
    b.write(dma + dma::SRAMBASE, dma::TABLE + high);
    b.write(FROM + 12, 0x103);
    b.descriptor_set(0, FROM + 12 + high, TO + 12 + high, 0);
    b.write(dma + ENABLESET, 1);
    b.write(dma + dma::cfg(0), 0);
    b.write(dma + dma::xfercfg(0), NOW | WORDS | SRCINC | DSTINC | transfers(4));
}

/// A chip whose CPU0 idles in Secure flash, with the checking on.
fn checking(control: u32) -> Bench {
    let mut b = Bench::new();
    b.write(FLASH_MEM_RULE0, S_USER);
    b.write(MISC_CTRL, control);
    b.write(MISC_CTRL_DP, control);
    b
}

/// Section 46.3.3.3: with strict checking, "Secure data accesses can access
/// secure memory only", and there is an option "to disable strict checking".
/// Table 927 has the numbers of the DMAs, and section 21.6.8 the error.
#[test]
fn a_dma_has_the_level_that_it_is_given() {
    for (dma, shift, number) in [(DMA0, 10, 5), (DMA1, 24, 12)] {
        for (level, rule, strict, admitted) in [
            (NS_USER, NS_USER, true, true),
            (NS_USER, S_USER, true, false),
            (S_PRIV, S_USER, true, true),
            (S_PRIV, NS_USER, true, false),
            (S_PRIV, NS_USER, false, true),
            (NS_PRIV, S_USER, false, false),
        ] {
            // DISABLE_SIMPLE_MASTER_STRICT_MODE.
            let mut b = checking(if strict { CHECKED } else { CHECKED ^ 0b11 << 10 });
            b.write(RAM0_SLAVE_RULE, rule);
            master_level(&mut b, shift, level);
            copy(&mut b, dma, at(level, 0));
            b.wait(Time::from_us(20)).unwrap();
            assert_eq!(b.read(dma + ERRINT), u32::from(!admitted), "{level} {rule} {strict}");
            assert_eq!(b.read(TO + 12), if admitted { 0x103 } else { 0 });
            let seen = (b.read(VIO_INFO_VALID), b.read(VIO_ADDR0 + 8), b.read(VIO_MISC_INFO0 + 8));
            let info = number << 8 | (level ^ 3) << 6 | level << 4 | 0b10;
            // The first that it reads is the source's end in its descriptor.
            let refused = (1 << 2, at(level, dma::TABLE + 4), info);
            assert_eq!(seen, if admitted { (0, 0, 0) } else { refused });
        }
    }
}

/// Section 46.3.3.3: a Secure master "must output the address with AHB address
/// bit 28 to be 1". Table 946: a level "Must be equal to" the inverse of that
/// in the other register.
/// Table 945 has the level of the hash engine at bits 21:20, and table 927 its
/// number.
#[test]
fn the_hash_engine_has_the_level_that_it_is_given() {
    for (level, rule, admitted) in
        [(NS_USER, NS_USER, true), (NS_USER, S_USER, false), (S_PRIV, S_USER, true)]
    {
        let mut b = checking(CHECKED);
        b.write(SYSCON + 0x228, 1 << 18);
        b.write(RAM0_SLAVE_RULE, rule);
        master_level(&mut b, 20, level);
        b.write(hashcrypt::CTRL, hashcrypt::NEW_HASH | SHA256);
        b.wait(Time::from_us(1)).unwrap();
        b.write(MEMADDR, at(level, FROM));
        b.write(MEMCTRL, 1 << 16 | 1);
        b.wait(Time::from_us(20)).unwrap();
        assert_eq!(b.read(STATUS) & hashcrypt::ERROR != 0, !admitted, "{level} {rule}");
        let seen = (b.read(VIO_INFO_VALID), b.read(VIO_ADDR0 + 8), b.read(VIO_MISC_INFO0 + 8));
        let info = 10 << 8 | (level ^ 3) << 6 | level << 4 | 0b10;
        assert_eq!(seen, if admitted { (0, 0, 0) } else { (1 << 2, at(level, FROM), info) });
    }
}

/// ES_LPC55S6x rev 2.9 section 3.18, erratum AES.1: on revision 0A a hidden
/// key, by AESSECRET, needs accesses at "secure-privilege level 3".
#[test]
fn on_revision_0a_a_hidden_key_needs_secure_privileged_accesses() {
    for (revision, level, is_refused) in [
        ("0A", NS_USER, true),
        ("0A", NS_PRIV, true),
        ("0A", S_USER, true),
        ("0A", S_PRIV, false),
        ("1B", NS_USER, false),
    ] {
        let mut probe = Probe::of(config().revision(revision).unwrap());
        probe.0.write(SYSCON + 0x228, 1 << 18);
        probe.0.write(hashcrypt::HASHCRYPT + 0x80, 1 << 7);
        let start = Some(hashcrypt::NEW_HASH | 4);
        if is_refused {
            let fault = probe.fault(level, hashcrypt::CTRL, start);
            assert!(fault.contains("erratum AES.1"), "{level}: {fault}");
        } else {
            assert_eq!(probe.access(level, hashcrypt::CTRL, start).err(), None, "{revision}");
        }
    }
}

#[test]
fn a_dma_that_breaks_the_rules_for_its_level_stops_the_run() {
    let mut b = checking(CHECKED);
    master_level(&mut b, 10, S_USER);
    copy(&mut b, DMA0, 0);
    let fault = b.wait(Time::from_us(20)).unwrap_err().to_string();
    assert!(fault.contains("a Secure bus master to an address with bit 28 clear"), "{fault}");

    let mut b = checking(CHECKED);
    b.write(SEC_LEVEL, 2 << 30 | S_USER << 10);
    copy(&mut b, DMA0, SECURE);
    let fault = b.wait(Time::from_us(20)).unwrap_err().to_string();
    assert!(fault.contains("DMA0: a level in MASTER_SEC_LEVEL"), "{fault}");
}

#[test]
fn a_dma_has_no_access_to_the_controller() {
    let mut b = Bench::new();
    copy(&mut b, DMA0, 0);
    b.descriptor_set(0, FROM + 12, MISC_CTRL, 0);
    let fault = b.wait(Time::from_us(20)).unwrap_err().to_string();
    assert!(fault.contains("DMA0: a bus master's access to AHB_SECURE_CTRL"), "{fault}");
}

/// Where CPU1's program is, in the second part of the flash.
const SECOND: u32 = 0x8000;
/// The words that it uses: the address that it is to read, the number of its
/// reads, and what a BusFault has in BFAR. Then one for each interrupt.
const WORDS_OF_CPU1: u32 = 0x2000_1000;

/// A chip that checks accesses, privilege included, whose CPU1 is at `level`
/// and reads an address again and again once it has one.
fn two_cpus(level: u32) -> Bench {
    let mut b = Bench::new();
    b.write(FLASH_MEM_RULE0, S_PRIV | level << 4);
    b.write(RAM0_SLAVE_RULE, level);
    master_level(&mut b, 4, level * 0b101);
    b.write(MISC_CTRL, PRIVILEGE);
    b.write(MISC_CTRL_DP, PRIVILEGE);
    let program = thumb_asm!(
        cpu = "cortex-m33",
        base = "0x8000",
        "
            .word 0x2000A000, main, 0, main, 0, bus
            .fill 10, 4, 0
            .rept 60
            .word interrupt
            .endr
            .thumb_func
        bus:
            ldr r1, =0xE000ED38
            ldr r1, [r1]
            str r1, [r0, #8]
            b .
            .thumb_func
        interrupt: // count it, and turn it off
            mrs r1, ipsr
            sub r1, #16
            mov r2, #1
            add r3, r0, #0x100
            str r2, [r3, r1, lsl #2]
            lsr r3, r1, #5
            and r1, #31
            lsl r2, r1
            ldr r1, =0xE000E180
            str r2, [r1, r3, lsl #2]
            dsb
            bx lr
            .thumb_func
        main:
            ldr r0, =0xE000ED24
            mov r1, #0x20000 // BUSFAULTENA
            str r1, [r0]
            ldr r1, =0xE000E100
            mov r2, #-1
            str r2, [r1]
            str r2, [r1, #4]
            ldr r0, =0x20001000
        1:
            ldr r1, [r0]
            cmp r1, #0
            beq 1b
            ldr r1, [r1]
            ldr r1, [r0, #4]
            add r1, #1
            str r1, [r0, #4]
            b 1b
        "
    );
    b.0.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    cpu1::start_at(&mut b, SECOND);
    b
}

/// Table 945 has the level of CPU1, and table 927 its number: 3 on its system
/// bus and 2 on its code bus.
#[test]
fn cpu1_has_the_level_that_it_is_given() {
    for (level, rule, admitted) in [
        (NS_USER, NS_USER, true),
        (NS_USER, NS_PRIV, false),
        (NS_PRIV, NS_PRIV, true),
        (NS_PRIV, S_PRIV, false),
    ] {
        let mut b = two_cpus(level);
        b.write(RAM3_SLAVE_RULE, rule);
        b.write(WORDS_OF_CPU1, RAM3);
        b.wait(Time::from_us(20)).unwrap();
        assert_eq!(b.read(WORDS_OF_CPU1 + 4) != 0, admitted, "{level} {rule}");
        let info = 3 << 8 | (level ^ 3) << 6 | level << 4 | 0b10;
        let seen = (b.read(WORDS_OF_CPU1 + 8), b.read(VIO_MISC_INFO0 + 4 * 5));
        assert_eq!(seen, if admitted { (0, 0) } else { (RAM3, info) }, "{level} {rule}");
    }
    let mut b = two_cpus(NS_PRIV);
    b.write(FLASH_MEM_RULE0 + 8, S_PRIV);
    b.write(WORDS_OF_CPU1, 0x0008_0000);
    b.wait(Time::from_us(20)).unwrap();
    assert_eq!(b.read(VIO_MISC_INFO0), 2 << 8 | 0b10 << 6 | 0b01 << 4 | 0b10);
}

#[test]
fn a_level_of_cpu1_that_has_no_model_is_a_fault() {
    for (levels, inverse, what) in [
        (S_USER * 0b101, S_USER * 0b101, "CPU1 as a Secure master"),
        (NS_PRIV, NS_PRIV, "CPU1's code bus"),
        (NS_PRIV * 0b101, 0, "the inverse of"),
    ] {
        let mut b = Bench::new();
        b.write(SEC_LEVEL, 2 << 30 | levels << 4);
        b.write(ANTI_POL, 2 << 30 | 0x3FFF_FFFF & !(inverse << 4));
        let fault = b.refusal(MISC_CTRL, CHECKED);
        assert!(fault.contains(what), "{fault}");
    }
}

/// Tables 942 and 943: a 0 for an interrupt keeps it from CPU1, those of
/// CTIMER3 and CTIMER4 here, which are 13 and 37 (table 8).
#[test]
fn a_masked_interrupt_does_not_reach_cpu1() {
    for (masks, taken) in
        [([!0, !0], [1, 1]), ([!(1 << 13), !0], [0, 1]), ([!0, !(1 << 5)], [1, 0])]
    {
        let mut b = two_cpus(NS_PRIV);
        b.write(CPU_INT_MASK0, masks[0]);
        b.write(CPU_INT_MASK0 + 4, masks[1]);
        b.write(SYSCON + 0x228, 3 << 21);
        for (timer, select) in [(0x4002_9000, 0x278), (0x4002_A000, 0x27C)] {
            b.write(SYSCON + select, 0);
            b.write(timer + 0x18, 10); // MR0
            b.write(timer + 0x14, 1); // MR0I
            b.write(timer + 0x04, 1); // CEN
        }
        b.wait(Time::from_us(50)).unwrap();
        let count = [13, 37].map(|irq| b.read(WORDS_OF_CPU1 + 0x100 + 4 * irq));
        assert_eq!(count, taken, "{masks:x?}");
    }
}

/// Section 46.4.68: "If masked, GPIO IP would read the state as 0 independent
/// of the activity on the Pin".
///
/// Tables 940 and 941 have a 1 for a pin that is masked. By that the GPIO could
/// read nothing after reset, when all bits are 1. For a 1, NXP's
/// `PERI_AHB_SECURE_CTRL.h` has "Pin state is readable by non-secure world", as
/// here.
#[test]
fn the_gpio_reads_a_masked_pin_as_0() {
    let mut b = Bench::new();
    b.write(SYSCON + 0x220, 1 << 13 | 3 << 14);
    for (pad, port, pin) in [("PIO0_4", 0, 4), ("PIO1_6", 1, 6)] {
        b.write(0x4000_1000 + 0x80 * port + 4 * pin, 1 << 8);
        let driver = b.driver_add(pad);
        b.drive(driver, Drive::High);
        b.wait(Time::from_us(1)).unwrap();
        let reads = |b: &mut Bench| {
            let byte = b.0.read(0x4008_C000 + 32 * port + pin, Size::Byte).unwrap();
            [b.read(0x4008_E100 + 4 * port) >> pin & 1, byte]
        };
        assert_eq!(reads(&mut b), [1, 1]);
        b.write(GPIO_MASK0 + 4 * port, !(1 << pin));
        assert_eq!(reads(&mut b), [0, 0]);
        b.write(GPIO_MASK0 + 4 * port, 1 << pin);
        assert_eq!(reads(&mut b), [1, 1]);
    }
}
