//! What CRCSCAN finds in the flash of an ATtiny1614, and how long it takes.
//! Section numbers are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_loader::Segment;

use super::checksum;
use crate::xt::chip::Config;
use crate::xt::testing::{Bench, assert_fault, config, config_of_32_kb};

const CTRLA: u32 = 0x120;
const CTRLB: u32 = 0x121;
const STATUS: u32 = 0x122;

const RESET: u8 = 1 << 7;
const NMIEN: u8 = 1 << 1;
const ENABLE: u8 = 1 << 0;
const OK: u8 = 1 << 1;
const BUSY: u8 = 1 << 0;

/// Scan with the CTRLA in GPIOR0 and the CTRLB in GPIOR1, and read STATUS
/// before the scan into r20 and after it into r21. The handler of the NMI
/// counts in r22 up to 3. TCB0 is started just before, and its count goes to
/// r24 and r25.
const SCANS: &[u8] = avr_asm!(
    mcu = "attiny1614",
    "jmp main
    inc r22
    cpi r22, 3
    breq .-2
    reti
    main: ldi r17, 0xFF
    sts 0xA4C, r17
    sts 0xA4D, r17
    ldi r17, 1
    lds r18, 0x1C
    lds r19, 0x1D
    sts 0x121, r19
    sts 0xA40, r17
    sts 0x120, r18
    lds r20, 0x122
    nop
    lds r21, 0x122
    lds r24, 0xA4A
    lds r25, 0xA4B
    rjmp .-2"
);

/// The chip of `config` with [`SCANS`], and the checksum of each of the
/// sections that end at `ends` in its last two bytes, the first section first.
fn bench(config: Config, ends: &[u32], ctrla: u8, ctrlb: u8) -> Bench {
    let mut mcu = Bench::with(config, SCANS);
    for &end in ends {
        let words = mcu.mem.flash_start(end / 2 - 1).unwrap();
        // The high byte is the first.
        let data = checksum(words).to_be_bytes().to_vec();
        mcu.load(&[Segment { addr: end - 2, data }]).unwrap();
    }
    mcu.put(0x1C, ctrla).unwrap();
    mcu.put(0x1D, ctrlb).unwrap();
    mcu
}

/// Section 27.2: CRC-16-CCITT from 0xFFFF on, the most significant bit first.
/// The check value of that for the digits 1 to 9 is 0x29B1.
#[test]
fn the_checksum_is_crc_16_ccitt() {
    let digits = [*b"12", *b"34", *b"56", *b"78"].map(u16::from_le_bytes);
    // With the digit 9 and a byte 0 after it, which shifts eight times more.
    let last = u16::from_le_bytes([b'9', 0]);
    let mut words = digits.to_vec();
    words.push(last);
    let mut expected = 0x29B1u16;
    for _ in 0..8 {
        expected = expected << 1 ^ if expected >> 15 != 0 { 0x1021 } else { 0 };
    }
    assert_eq!(checksum(&words), expected);
}

/// Section 27.3.2.1: the checksum is in the last two bytes, its high byte
/// first. Section 27.5.3: OK says that it is right.
#[test]
fn a_scan_tells_whether_the_checksum_is_right() {
    for (ends, status) in [(&[0x4000][..], OK), (&[], 0)] {
        let mut mcu = bench(config(), ends, ENABLE, 0);
        mcu.halt();
        assert_eq!((mcu.r(20), mcu.r(21)), (OK | BUSY, status));
        assert_eq!((mcu.get(STATUS), mcu.get(CTRLA)), (status, ENABLE));
    }
}

/// Sections 27.3.1 and 27.3.2: the scan starts after three cycles, and halts
/// the CPU for three more for each word.
#[test]
fn a_scan_halts_the_cpu_for_three_cycles_for_each_word() {
    let count = |ctrla| {
        let mut mcu = bench(config(), &[0x4000], ctrla, 0);
        mcu.halt();
        u16::from_le_bytes([mcu.r(24), mcu.r(25)])
    };
    assert_eq!(count(ENABLE) - count(0), 3 * 0x2000);
}

/// Section 27.5.2: SRC selects the sections, which BOOTEND and APPEND end.
#[test]
fn src_selects_the_sections() {
    let config = || config().fuse("BOOTEND", 1).fuse("APPEND", 4);
    for (source, end) in [(2, 0x100), (1, 0x400), (0, 0x4000)] {
        for (written, status) in [(end, OK), (0x800, 0)] {
            let mut mcu = bench(config(), &[written], ENABLE, source);
            mcu.halt();
            assert_eq!(mcu.r(21), status, "SRC {source}, checksum before {written:#x}");
        }
    }
}

/// Section 27.3.3: a failure with NMIEN set requests an NMI, with I clear too,
/// until a reset.
#[test]
fn a_failure_requests_a_non_maskable_interrupt_until_a_reset() {
    for (ends, count) in [(&[][..], 3), (&[0x4000], 0)] {
        let mut mcu = bench(config(), ends, NMIEN | ENABLE, 0);
        mcu.run_for(30_000);
        assert_eq!(mcu.r(22), count);
    }
    let mut mcu = bench(config(), &[], NMIEN | ENABLE, 0);
    mcu.run_for(30_000);
    // Sections 27.5.1 and 27.5.2: then neither register can be written.
    mcu.put(CTRLA, RESET).unwrap();
    mcu.put(CTRLB, 1).unwrap();
    assert_eq!((mcu.get(CTRLA), mcu.get(CTRLB)), (NMIEN | ENABLE, 0));
}

/// Section 27.5.1: RESET clears the registers and ends a scan, but not NMIEN,
/// and not during a scan with it.
#[test]
fn reset_clears_the_registers() {
    for (nmien, status) in [(0, OK), (NMIEN, OK | BUSY)] {
        let mut mcu = Bench::new(avr_asm!(mcu = "attiny1614", "rjmp .-2"));
        mcu.put(CTRLB, 1).unwrap();
        mcu.put(CTRLA, nmien | ENABLE).unwrap();
        // Section 27.5.2: nor is CTRLB writable then.
        mcu.put(CTRLB, 2).unwrap();
        assert_eq!((mcu.get(CTRLB), mcu.get(STATUS)), (1, OK | BUSY));
        mcu.put(CTRLA, RESET).unwrap();
        assert_eq!(mcu.get(STATUS), status);
        assert_eq!(mcu.get(CTRLB), if nmien == 0 { 0 } else { 1 });
    }
}

/// Section 27.3.4: a scan that the CPU sleeps before comes as it wakes, and
/// before the handler.
#[test]
fn a_scan_waits_for_the_cpu_to_wake() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "jmp main
        .org 4 * 6
        lds r20, 0x122
        ldi r16, 1
        sts 0x146, r16
        reti
        .org 4 * 30
        main: ldi r16, 1
        sts 0x50, r16
        sts 0x120, r16
        sei
        sleep
        rjmp .-2"
    ));
    // RTC.CNT's overflow at 32 cycles of its clock wakes the chip.
    for (addr, value) in [(0x148, 31), (0x149, 0), (0x142, 1), (0x140, 1)] {
        mcu.put(addr, value).unwrap();
    }
    mcu.run_for(1_000);
    assert!(mcu.sleeps());
    assert_eq!(mcu.get(STATUS), OK | BUSY);
    mcu.run_for(35_000);
    assert_eq!(mcu.r(20), 0);
}

/// Section 27.5.2: the other settings are reserved.
#[test]
fn reserved_settings_fault() {
    for value in [3, 1 << 4] {
        let mut mcu = Bench::new(avr_asm!(mcu = "attiny1614", "rjmp .-2"));
        assert_fault(&mcu.put(CTRLB, value).unwrap_err(), "CRCSCAN", "a reserved mode or source");
    }
}

/// DS40002342C section 2.5.1: "Running CRC Scan on Part of The Flash is
/// Non-Functional" on an ATtiny3227. The whole flash is scanned, also by a SRC
/// of a boot section that is all of it.
#[test]
fn with_the_erratum_only_the_whole_flash_is_scanned() {
    let program = avr_asm!(
        mcu = "attiny3227",
        "lds r19, 0x1D
        sts 0x121, r19
        ldi r18, 1
        sts 0x120, r18
        nop
        nop
        lds r21, 0x122
        rjmp .-2"
    );
    let bench = |bootend, source| {
        let config = config_of_32_kb().fuse("BOOTEND", bootend);
        let mut mcu = Bench::with(config, program);
        let data = checksum(mcu.mem.flash_start(0x3FFF).unwrap()).to_be_bytes().to_vec();
        mcu.load(&[Segment { addr: 0x7FFE, data }]).unwrap();
        mcu.put(0x1D, source).unwrap();
        mcu
    };
    for (bootend, source) in [(0, 0), (1, 0), (0, 2)] {
        let mut mcu = bench(bootend, source);
        mcu.halt();
        assert_eq!(mcu.r(21), OK, "BOOTEND {bootend}, SRC {source}");
    }
    let fault = bench(1, 2).fault();
    assert!(fault.to_string().contains("erratum"), "{fault}");
}
