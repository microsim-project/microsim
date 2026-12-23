//! The FRAM controller of the MSP430FR2433, and writes to FRAM, through
//! firmware. SLAU445I chapter 6 and section 1.9.3.
//!
//! FRCTL0 is at 01A0h, GCCTL0 at 01A4h and GCCTL1 at 01A6h, SLASE59F table
//! 6-29. SYSCFG0 is at 0160h.

use microsim_asm::msp430_asm;
use microsim_core::chip::Memory;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::{ComponentFault, PeripheralFault};

use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{config, load, named, of_u1, r};

/// The chip after it ran `elf` for 200 µs.
fn ran(elf: &[u8]) -> Standalone {
    let mut mcu = load(config(), elf);
    mcu.run_until(Time::from_us(200)).unwrap();
    mcu
}

/// The fault that `elf` stops with within 200 µs, the FLL locking in 1 ms.
fn fault(elf: &[u8]) -> ComponentFault {
    let config = config().param("tFLL,lock", Time::from_ms(1)).unwrap();
    of_u1(load(config, elf).run_until(Time::from_us(200)).unwrap_err())
}

/// The registers read their reset values, SLAU445I table 6-1. GCCTL0's
/// FRLPMPWR "always reads as 1 after reset" on the MSP430FR2433, table 6-3.
#[test]
fn the_registers_read_their_reset_values() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x01a0, r5
         mov &0x01a4, r6
         mov &0x01a6, r7
         jmp ."
    ));
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x9600, 0x0006, 0x0000]);
}

/// "To enable write access to the FRCTL registers, write A5h", and NWAITS
/// then takes the wait states, SLAU445I table 6-2. FRCTLPW "Always reads as
/// 96h".
#[test]
fn frctl0_takes_nwaits_with_its_password() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xa510, &0x01a0
         mov &0x01a0, r5
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0x9610);
}

/// "A word write of any other value causes a PUC", SLAU445I table 6-2,
/// which SYSRSTIV gives as 1Ah, SLASE59F table 6-9.
#[test]
fn a_word_with_a_wrong_password_to_frctl0_causes_a_puc() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         cmp #2, r5
         jne done
         mov #0x0010, &0x01a0
     done:
         mov #1, r7
         jmp ."
    ));
    assert_eq!([r(&mcu, 5), r(&mcu, 7)], [0x1A, 1]);
}

/// "A write access to a register other than FRCTL while write access is not
/// enabled causes a PUC", SLAU445I section 6.10.
#[test]
fn a_write_to_gcctl0_while_locked_causes_a_puc() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         cmp #2, r5
         jne done
         mov #0x0026, &0x01a4
     done:
         mov #1, r7
         jmp ."
    ));
    assert_eq!([r(&mcu, 5), r(&mcu, 7)], [0x1A, 1]);
}

/// "After a correct password is written and register access is enabled,
/// write a wrong password in byte mode to disable the access. In this case,
/// no PUC is generated", SLAU445I table 6-2: a write to GCCTL0 after that
/// causes one.
#[test]
fn a_wrong_password_in_a_byte_locks_the_registers_again() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         cmp #2, r5
         jne done
         mov #0xa500, &0x01a0
         mov.b #0, &0x01a1
         mov #0x0026, &0x01a4
     done:
         mov #1, r7
         jmp ."
    ));
    assert_eq!([r(&mcu, 5), r(&mcu, 7)], [0x1A, 1]);
}

/// With the password GCCTL0 takes the ECC's enables, SLAU445I table 6-3.
/// The FRAM has no bit errors here, so they request nothing.
#[test]
fn gcctl0_takes_the_ecc_s_enables_with_the_password() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xa500, &0x01a0
         mov #0x0026, &0x01a4
         mov &0x01a4, r5
         mov.b #0, &0x01a1
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0x0026);
}

/// "The bits UBDRSTEN and UBDIE are mutual exclusive and are not allowed to
/// be set simultaneously", SLAU445I table 6-3.
#[test]
fn ubdrsten_and_ubdie_together_are_undefined() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xa500, &0x01a0
         mov #0x00c6, &0x01a4
         jmp ."
    );
    let what = "UBDRSTEN and UBDIE set together, which SLAU445I table 6-3 does not allow";
    assert_eq!(fault(elf), named("FRCTL", PeripheralFault::Undefined { what }));
}

/// FRPWR = 0 turns the FRAM off until an access turns it on, after a time
/// that SLAU445I section 6.8 does not give.
#[test]
fn turning_the_fram_off_has_no_model() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xa500, &0x01a0
         mov #0x0002, &0x01a4
         jmp ."
    );
    let what = "FRPWR = 0, which turns the FRAM off until an access turns it on after a time \
                that SLAU445I does not give";
    assert_eq!(fault(elf), named("FRCTL", PeripheralFault::Unmodelled { what }));
}

/// NWAITS is `-[0]`, reset only by a BOR, SLAU445I figure 6-3: a PUC by the
/// watchdog's password keeps it, and PMMSWBOR's BOR clears it. R5 has
/// SYSRSTIV after the last reset, and R7 FRCTL0 after the BOR. FRCTL0 after
/// the PUC is in RAM at 2000h, which the resets keep.
#[test]
fn a_puc_keeps_nwaits_and_a_bor_clears_it() {
    let mut mcu = load(
        config(),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov &0x015e, r5
         cmp #0x02, r5
         jeq first
         cmp #0x18, r5
         jeq puc
         mov &0x01a0, r7
         jmp .
     first:
         mov #0xa510, &0x01a0
         mov #0, &0x01cc
     puc:
         mov &0x01a0, &0x2000
         mov.b #0xa5, &0x0121
         bis.b #0x04, &0x0120
         jmp ."
        ),
    );
    mcu.run_until(Time::from_ms(10)).unwrap();
    assert_eq!([r(&mcu, 5), r(&mcu, 7)], [0x06, 0x9600]);
    assert_eq!(mcu.mem.debug_read(0x2000, Size::Half), Some(0x9610));
}

/// The MCLK cycles that the instruction at `addr` takes, once the chip that
/// runs `elf` gets to it.
fn cycles_at(elf: &[u8], addr: u32) -> u64 {
    let mut mcu = load(config(), elf);
    mcu.mem.debug_write(0xC500, Size::Half, 0x1234).unwrap().unwrap();
    for _ in 0..10_000 {
        if mcu.cpu.cpu.registers().pc() == addr {
            let before = mcu.cpu.cpu.now();
            mcu.step().unwrap();
            return mcu.cpu.cpu.now() - before;
        }
        mcu.step().unwrap();
    }
    panic!("never at {addr:#x}");
}

/// NWAITS is the "number of wait states (0 to 7) required for an FRAM access
/// (cache miss)", SLAU445I table 6-2, and "RAM and peripheral accesses are
/// always executed without wait states", SLASE59F section 5.3. The model
/// takes each access to FRAM as a miss. `mov r5, r6`, 1 cycle, fetches one
/// word. `mov &0C500h, r7`, 3 cycles, fetches two and reads FRAM.
/// `mov r5, &2000h`, 3 cycles, fetches two and writes RAM. SLAU445I table
/// 4-10.
#[test]
fn each_access_to_fram_waits_nwaits_cycles() {
    let program = |frctl0: &str| {
        let elf = match frctl0 {
            "a500" => msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0xa500, &0x01a0
                 mov r5, r6
                 mov &0xc500, r7
                 mov r5, &0x2000
                 jmp ."
            ),
            _ => msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0xa520, &0x01a0
                 mov r5, r6
                 mov &0xc500, r7
                 mov r5, &0x2000
                 jmp ."
            ),
        };
        [0xC406, 0xC408, 0xC40C].map(|addr| cycles_at(elf, addr))
    };
    assert_eq!(program("a500"), [1, 3, 3]);
    assert_eq!(program("a520"), [1 + 2, 3 + 2 * 3, 3 + 2 * 2]);
}

/// A program that locks the FLL at 16 MHz, CSCTL1 = 003Bh and CSCTL2 = 487,
/// with NWAITS = 0.
fn at_16_mhz_with_nwaits_0() -> &'static [u8] {
    msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis #0x40, sr
         mov #0x10, &0x0186
         mov #0, &0x0180
         mov #0x003b, &0x0182
         mov #487, &0x0184
         nop
         nop
         nop
         bic #0x40, sr
         jmp ."
    )
}

/// "No FRAM wait states (NWAITSx = 0)" allows MCLK up to 8 MHz, SLASE59F
/// section 5.3, and otherwise "a PUC might be generated to avoid erratic
/// FRAM accesses", SLAU445I section 6.5.
#[test]
fn fram_at_16_mhz_without_a_wait_state_is_undefined() {
    let what = "an access to FRAM with MCLK above 8 MHz and NWAITS = 0, which SLASE59F section \
                5.3 does not allow and which SLAU445I section 6.5 says might cause a PUC";
    assert_eq!(fault(at_16_mhz_with_nwaits_0()), ComponentFault::Undefined { what });
}

/// With NWAITS = 1 the core runs at 16 MHz, SLASE59F section 5.3.
#[test]
fn fram_at_16_mhz_with_a_wait_state_runs() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xa510, &0x01a0
         mov #0x5a80, &0x01cc
         bis #0x40, sr
         mov #0x10, &0x0186
         mov #0, &0x0180
         mov #0x003b, &0x0182
         mov #487, &0x0184
         nop
         nop
         nop
         bic #0x40, sr
         mov #1, r7
         jmp ."
    );
    let config = config().param("tFLL,lock", Time::from_ms(1)).unwrap();
    let mut mcu = load(config, elf);
    mcu.run_until(Time::from_us(1_500)).unwrap();
    assert_eq!((r(&mcu, 7), mcu.chip.clock().hz()), (1, 488 * 32768));
}

/// With DFWP cleared firmware writes the information memory, 1800h to 19FFh,
/// and reads it back, SLAU445I section 1.9.3. Setting DFWP again protects it.
#[test]
fn firmware_writes_the_information_memory_with_dfwp_cleared() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xa501, &0x0160
         mov #0x1234, &0x1800
         mov.b #0x56, &0x19ff
         mov #0xa503, &0x0160
         mov &0x1800, r5
         mov.b &0x19ff, r6
         jmp ."
    ));
    assert_eq!([r(&mcu, 5), r(&mcu, 6)], [0x1234, 0x56]);
}

/// With PFWP cleared firmware writes the main memory too.
#[test]
fn firmware_writes_the_main_memory_with_pfwp_cleared() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xa502, &0x0160
         mov #0xbeef, &0xc800
         mov #0xa503, &0x0160
         mov &0xc800, r5
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0xBEEF);
}

/// "After a PUC reset, both bits default to 1 and writes to FRAM are
/// disabled", SLAU445I section 1.12.2.1, and a write then "causes an invalid
/// write operation", section 1.9.3, which is undefined: here to the
/// information memory, and to the main memory with only DFWP cleared.
#[test]
fn a_write_to_protected_fram_is_undefined() {
    let what = "a write to FRAM that SYSCFG0 protects, which SLAU445I section 1.9.3 calls an \
                invalid write operation";
    let info = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov #1, &0x1800\n jmp .");
    assert_eq!(fault(info), ComponentFault::Undefined { what });
    let main = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xa501, &0x0160
         mov #1, &0xc800
         jmp ."
    );
    assert_eq!(fault(main), ComponentFault::Undefined { what });
}
