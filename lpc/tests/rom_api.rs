//! The functions of the boot ROM for the flash, against the user manual,
//! UM11126 rev 2.8 chapter 9.
//!
//! The tests call them as NXP's `fsl_iap.c` does.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_loader::Segment;
use microsim_lpc::lpc55s69::Config;

use crate::bench::{Bench, PMC, SYSCON, config};

/// The tree of the ROM's functions, by `fsl_iap.c`. The example of section
/// 9.3.2.1 has the flash driver as its fourth word, where `fsl_iap.c` has the
/// fifth.
const TREE: u32 = 0x1300_10F0;
const DRIVER: u32 = TREE + 0x10;

/// Of SYSCON, with PREFEN as bit 5.
const FMCCR: u32 = 0x4000_0400;

/// The functions of the driver, by their words (section 9.3.2).
const INIT: u32 = 1;
const ERASE: u32 = 2;
const PROGRAM: u32 = 3;
const VERIFY_ERASE: u32 = 4;
const VERIFY_PROGRAM: u32 = 5;
const GET_PROPERTY: u32 = 6;
const FFR_INIT: u32 = 10;
const FACTORY_PAGE_WRITE: u32 = 12;
const GET_UUID: u32 = 13;
const GET_CUSTOMER_DATA: u32 = 14;
const KEYSTORE_WRITE: u32 = 15;
const INFIELD_PAGE_WRITE: u32 = 18;
const GET_INFIELD_DATA: u32 = 19;

/// `FLASH_Read` of `fsl_iap.c`, which is not in the tree.
const READ: u32 = 0x1300_7539;

/// Table 260.
const SUCCESS: u32 = 0;
const INVALID_ARGUMENT: u32 = 4;
const ALIGNMENT_ERROR: u32 = 101;
const ADDRESS_ERROR: u32 = 102;
const UNKNOWN_PROPERTY: u32 = 106;
const ERASE_KEY_ERROR: u32 = 107;
const ECC_ERROR: u32 = 116;
const COMPARE_ERROR: u32 = 117;
const OUT_OF_DATE_PAGE: u32 = 132;
const BLANK_PAGE: u32 = 133;
const SEALED: u32 = 137;

/// "Must be set to kFLASH_ApiEraseKey" (table 255). `fsl_iap.h` has it as
/// "lfek", but the manual's example as 0x6B65666B. The function has a single
/// key, and programs with NXP's SDK erase flash on the chip, so the SDK is
/// taken to be right.
const KEY: u32 = 0x6B65_666C;
/// That of the manual's example.
const KEY_OF_THE_EXAMPLE: u32 = 0x6B65_666B;

/// The function to call, its arguments, and what it returned, for the program
/// below.
const CALL: u32 = 0x2000_0000;
/// flash_config_t, and buffers of a page and a little.
const CONFIG: u32 = 0x2000_1000;
const FROM: u32 = 0x2000_2000;
const TO: u32 = 0x2000_4000;
const PAGE_OF_ZEROS: u32 = 0x2000_6000;
/// The registers of the flash controller.
const FLASH: u32 = 0x4003_4000;

/// Pages that the program of the bench is not in.
const PAGE: u32 = 0x4_0000;
/// The CFPA, with its scratch, ping and pong pages, and the CMPA (table 272 and
/// figure 13).
const CFPA: u32 = 0x9_DE00;
const CMPA: u32 = 0x9_E400;
const NOTHING: u32 = 0xFFFF_FFFF;

/// A chip that calls the function whose address a test writes to CALL.
fn bench_with(config: Config) -> Bench {
    let program = thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r7, =0x20000000
        wait:
            ldr r6, [r7]
            cmp r6, #0
            beq wait
            ldr r0, [r7, #20]
            ldr r1, [r7, #24]
            push {r0, r1}
            ldrd r0, r1, [r7, #4]
            ldrd r2, r3, [r7, #12]
            blx r6
            add sp, #8
            str r0, [r7, #28]
            movs r0, #0
            str r0, [r7]
            b wait
        "
    );
    Bench::running_with(config, program)
}

fn bench() -> Bench {
    let mut b = bench_with(config());
    assert_eq!(b.call(INIT, &[CONFIG]), SUCCESS);
    b
}

impl Bench {
    fn call_start(&mut self, address: u32, arguments: &[u32]) {
        self.write(CALL + 28, NOTHING);
        for (n, &argument) in (1..).zip(arguments) {
            self.write(CALL + 4 * n, argument);
        }
        self.write(CALL, address);
    }

    /// Call the function at `address` and return what it does.
    fn call_at(&mut self, address: u32, arguments: &[u32]) -> u32 {
        self.call_start(address, arguments);
        while self.read(CALL) != 0 {
            self.wait(Time::from_us(50)).unwrap();
        }
        self.read(CALL + 28)
    }

    /// The address of a function of the flash driver, by its word.
    fn function(&mut self, function: u32) -> u32 {
        let driver = self.read(DRIVER);
        self.read(driver + 4 * function)
    }

    /// Call a function of the flash driver, by its word.
    fn call(&mut self, function: u32, arguments: &[u32]) -> u32 {
        let address = self.function(function);
        self.call_at(address, arguments)
    }

    /// What a call stops the run with.
    fn call_fault(&mut self, address: u32, arguments: &[u32]) -> String {
        self.call_start(address, arguments);
        self.wait(Time::from_ms(5)).unwrap_err().to_string()
    }

    /// Have `len` bytes from `addr` be those that the tests program.
    fn pattern_set(&mut self, addr: u32, len: u32) {
        let data = (0..len).map(pattern).collect();
        self.0.load(&[Segment { addr, data }]).unwrap();
    }
}

fn pattern(n: u32) -> u8 {
    (n * 7 + n / 256) as u8
}

/// Section 9.3.2.1 and table 259: flash_init fills the configuration in, whose
/// properties flash_get_property returns. Table 272: the protected flash region
/// is from 0x9DE00 on. The size is what `FLASH_Init` of `fsl_iap.c` takes its
/// pages off.
#[test]
fn the_flash_has_its_properties_once_it_is_initialised() {
    let mut b = bench();
    for (property, value) in [
        (0x01, 0xA_0000),
        (0x02, 0xA_0000),
        (0x03, 1),
        (0x04, 0),
        (0x30, 512),
        (0x41, 17 * 512),
        (0x42, 0x9_DE00),
        (0x43, 512),
    ] {
        assert_eq!(b.call(GET_PROPERTY, &[CONFIG, property, TO]), SUCCESS);
        assert_eq!(b.read(TO), value, "{property:#x}");
    }
    assert_eq!(b.call(GET_PROPERTY, &[CONFIG, 0x99, TO]), UNKNOWN_PROPERTY);
}

/// Sections 9.3.2.2 to 9.3.2.5. The controller takes 2 ms for the erase and
/// 1.09 ms for each page (LPC55S6x rev 2.5 table 26).
#[test]
fn pages_are_erased_programmed_and_verified() {
    let mut b = bench();
    b.pattern_set(PAGE, 2048);
    b.pattern_set(FROM + 1, 1024);
    assert_eq!(b.call(VERIFY_ERASE, &[CONFIG, PAGE + 512, 1024]), COMPARE_ERROR);
    let start = b.0.sim.now();
    assert_eq!(b.call(ERASE, &[CONFIG, PAGE + 512, 1024, KEY]), SUCCESS);
    let took = b.0.sim.now() - start;
    assert!(took > Time::from_ms(2) && took < Time::from_us(2100), "{took}");
    assert_eq!(b.call(VERIFY_ERASE, &[CONFIG, PAGE + 512, 1024]), SUCCESS);
    let start = b.0.sim.now();
    // The source can be anywhere.
    assert_eq!(b.call(PROGRAM, &[CONFIG, PAGE + 512, FROM + 1, 1024]), SUCCESS);
    assert!(b.0.sim.now() - start > Time::from_us(2180));
    for n in 0..1024 {
        let read = b.0.read(PAGE + 512 + n, Size::Byte);
        assert_eq!(read, Ok(pattern(n).into()), "{n}");
    }
    let verify = [CONFIG, PAGE + 512, 1024, FROM + 1, TO, TO + 4];
    assert_eq!(b.call(VERIFY_PROGRAM, &verify), SUCCESS);
    // The pages before and after are as they were.
    assert_eq!(b.0.read(PAGE + 511, Size::Byte), Ok(pattern(511).into()));
    assert_eq!(b.0.read(PAGE + 1536, Size::Byte), Ok(pattern(1536).into()));
}

/// Table 258: FailedAddress and FailedData get where the flash differs and what
/// is there. The example has NULL for both.
#[test]
fn a_verification_gives_the_first_word_that_differs() {
    let mut b = bench();
    b.pattern_set(PAGE, 512);
    b.pattern_set(FROM, 512);
    let differs = b.read(FROM + 0x64);
    b.write(FROM + 0x64, !differs);
    b.write(FROM + 0x80, 0);
    let verify = [CONFIG, PAGE, 512, FROM, TO, TO + 4];
    assert_eq!(b.call(VERIFY_PROGRAM, &verify), COMPARE_ERROR);
    assert_eq!((b.read(TO), b.read(TO + 4)), (PAGE + 0x64, differs));
    assert_eq!(b.call(VERIFY_PROGRAM, &[CONFIG, PAGE, 512, FROM, 0, 0]), COMPARE_ERROR);
    // Table 260: 116 is an "ECC error detected during executing a FLASH API".
    let verify = [CONFIG, PAGE + 512, 512, FROM, 0, 0];
    assert_eq!(b.call(VERIFY_PROGRAM, &verify), ECC_ERROR);
}

/// `FLASH_Read` of `fsl_iap.h`. An erased page gives it an ECC error, and no
/// hard fault.
#[test]
fn a_read_copies_the_flash_or_finds_it_erased() {
    let mut b = bench();
    b.pattern_set(PAGE, 512);
    assert_eq!(b.call_at(READ, &[CONFIG, PAGE + 16, TO + 1, 32]), SUCCESS);
    for n in 0..32 {
        assert_eq!(b.0.read(TO + 1 + n, Size::Byte), Ok(pattern(16 + n).into()));
    }
    assert_eq!(b.0.read(TO + 33, Size::Byte), Ok(0));
    assert_eq!(b.call_at(READ, &[CONFIG, PAGE + 512, TO, 32]), ECC_ERROR);
    assert_eq!(b.call_at(READ, &[CONFIG, 0xA_0000, TO, 16]), ADDRESS_ERROR);
    assert_eq!(b.call_at(READ, &[CONFIG, 0x9_FFF0, TO, 32]), ADDRESS_ERROR);
    assert_eq!(b.call_at(READ, &[0, PAGE, TO, 16]), INVALID_ARGUMENT);
    assert_eq!(b.call_at(READ, &[CONFIG, PAGE, 0, 16]), INVALID_ARGUMENT);
}

/// Tables 255 to 258 and 260: the start and the length are page-aligned, the
/// range is in the flash, and the key is right.
#[test]
fn a_wrong_argument_is_an_error_and_changes_nothing() {
    let mut b = bench();
    b.pattern_set(PAGE, 512);
    let past = 0xA_0000;
    for (start, len, error) in [
        (PAGE + 256, 512, ALIGNMENT_ERROR),
        (PAGE, 256, ALIGNMENT_ERROR),
        (PAGE + 1, 512, ALIGNMENT_ERROR),
        (past, 512, ADDRESS_ERROR),
        (past - 512, 1024, ADDRESS_ERROR),
        (0, past + 512, ADDRESS_ERROR),
        (0xFFFF_FE00, 1024, ADDRESS_ERROR),
    ] {
        assert_eq!(b.call(ERASE, &[CONFIG, start, len, KEY]), error, "{start:#x}");
        assert_eq!(b.call(PROGRAM, &[CONFIG, start, FROM, len]), error, "{start:#x}");
        assert_eq!(b.call(VERIFY_ERASE, &[CONFIG, start, len]), error, "{start:#x}");
        assert_eq!(b.call(VERIFY_PROGRAM, &[CONFIG, start, len, FROM, 0, 0]), error, "{start:#x}");
    }
    assert_eq!(b.call(ERASE, &[CONFIG, PAGE, 512, KEY_OF_THE_EXAMPLE]), ERASE_KEY_ERROR);
    for (function, arguments) in [
        (INIT, vec![0]),
        (ERASE, vec![0, PAGE, 512, KEY]),
        (PROGRAM, vec![0, PAGE, FROM, 512]),
        (PROGRAM, vec![CONFIG, PAGE + 512, 0, 512]),
        (VERIFY_ERASE, vec![0, PAGE, 512]),
        (VERIFY_PROGRAM, vec![0, PAGE, 512, FROM, 0, 0]),
        (VERIFY_PROGRAM, vec![CONFIG, PAGE, 512, 0, 0, 0]),
        (GET_PROPERTY, vec![0, 1, TO]),
        (GET_PROPERTY, vec![CONFIG, 1, 0]),
    ] {
        assert_eq!(b.call(function, &arguments), INVALID_ARGUMENT, "{function}");
    }
    assert_eq!(b.0.read(PAGE + 1, Size::Byte), Ok(pattern(1).into()));
}

/// The size that `FLASH_Init` of `fsl_iap.c` changes in the configuration keeps
/// the protected flash region out of reach.
#[test]
fn the_size_in_the_configuration_limits_the_range() {
    let mut b = bench();
    b.write(CONFIG + 4, 0x9_DE00);
    assert_eq!(b.call(ERASE, &[CONFIG, 0x9_DE00, 512, KEY]), ADDRESS_ERROR);
    assert_eq!(b.call(ERASE, &[CONFIG, 0x9_D600, 512, KEY]), SUCCESS);
}

/// Figure 46: a function without a model is a fault that names it.
#[test]
fn a_function_without_a_model_is_a_fault_that_names_it() {
    let names = [
        (FFR_INIT + 1, "ffr_deinit"),
        (FFR_INIT + 6, "ffr_keystore_get_ac"),
        (FFR_INIT + 7, "ffr_keystore_get_kc"),
    ];
    for (function, name) in names {
        let mut b = bench();
        let address = b.function(function);
        let fault = b.call_fault(address, &[CONFIG]);
        assert!(fault.contains(name), "{name}: {fault}");
    }
    // The start of the boot loader, its API and the authentication.
    for (table, function, name) in [
        (0, 0, "runBootloader"),
        (0x14, 0, "iap_api_init"),
        (0x14, 1, "iap_api_deinit"),
        (0x14, 2, "iap_api_execute"),
        (0x28, 0, "skboot_authenticate"),
        (0x28, 1, "Hash-Crypt"),
    ] {
        let mut b = bench();
        let table = if table == 0 { TREE } else { b.read(TREE + table) };
        let address = b.read(table + 4 * function);
        let fault = b.call_fault(address, &[]);
        assert!(fault.contains(name), "{name}: {fault}");
    }
}

/// What the manual does not say: an empty range, a read that is not of whole
/// words of 16 bytes, and the properties that only `fsl_iap.h` has.
#[test]
fn what_the_manual_leaves_open_is_a_fault() {
    for (function, arguments, what) in [
        (ERASE, vec![CONFIG, PAGE, 0, KEY], "for no bytes"),
        (PROGRAM, vec![CONFIG, PAGE, FROM, 0], "for no bytes"),
        (ERASE, vec![CONFIG, CFPA, 512, KEY], "for the end of the flash"),
        (PROGRAM, vec![CONFIG, CMPA, FROM, 512], "for the end of the flash"),
        (ERASE, vec![CONFIG, 0x9_D600, 1024, KEY], "for the end of the flash"),
        (FACTORY_PAGE_WRITE, vec![CONFIG, FROM, 1], "seal_part"),
        (GET_CUSTOMER_DATA, vec![CONFIG, TO, 0, 528], "more than a page"),
        (GET_CUSTOMER_DATA, vec![CONFIG, TO, 512, 16], "more than a page"),
        (GET_CUSTOMER_DATA, vec![CONFIG, TO, 4, 16], "whole words of 16 bytes"),
        (GET_CUSTOMER_DATA, vec![CONFIG, TO, 0, 4], "whole words of 16 bytes"),
        (GET_CUSTOMER_DATA, vec![CONFIG, TO, 0, 0], "whole words of 16 bytes"),
        (GET_INFIELD_DATA, vec![CONFIG, TO, 496, 32], "more than a page"),
        (GET_PROPERTY, vec![CONFIG, 0, TO], "flash_get_property"),
        (GET_PROPERTY, vec![CONFIG, 0x31, TO], "flash_get_property"),
        (GET_PROPERTY, vec![CONFIG, 0x40, TO], "flash_get_property"),
    ] {
        let mut b = bench();
        let address = b.function(function);
        let fault = b.call_fault(address, &arguments);
        assert!(fault.contains(what), "{fault}");
    }
    for (start, len) in [(PAGE + 4, 16), (PAGE, 4), (PAGE, 0)] {
        let fault = bench().call_fault(READ, &[CONFIG, start, TO, len]);
        assert!(fault.contains("whole words of 16 bytes"), "{fault}");
    }
}

/// Section 10.2.2: "Page with higher version number is picked as active page by
/// ROM". `fsl_iap.c` takes the pong page if both have the same, as this does.
#[test]
fn the_newer_page_of_the_cfpa_is_the_one_that_is_read() {
    for (ping, pong, page) in [(0, 0, 2), (3, 2, 1), (2, 3, 2), (5, 5, 2)] {
        let mut b = bench();
        for (n, version) in [(1, ping), (2, pong)] {
            let words = [0, version, 0, 0x100 * n];
            let data = words.iter().flat_map(|word: &u32| word.to_le_bytes()).collect();
            b.0.load(&[Segment { addr: CFPA + 512 * n, data }]).unwrap();
        }
        assert_eq!(b.call(FFR_INIT, &[CONFIG]), SUCCESS);
        let newest = ping.max(pong);
        assert_eq!((b.read(CONFIG + 32), b.read(CONFIG + 36)), (newest, page));
        assert_eq!(b.call(GET_INFIELD_DATA, &[CONFIG, TO, 0, 512]), SUCCESS);
        assert_eq!((b.read(TO + 4), b.read(TO + 12)), (newest, 0x100 * page));
        // `fsl_iap.c` chooses the page itself by this field.
        b.write(CONFIG + 36, 3 - page);
        assert_eq!(b.call(GET_INFIELD_DATA, &[CONFIG, TO, 0, 16]), SUCCESS);
        assert_eq!(b.read(TO + 12), 0x100 * (3 - page));
        b.write(CONFIG + 36, 3);
        let address = b.function(GET_INFIELD_DATA);
        let fault = b.call_fault(address, &[CONFIG, TO, 0, 16]);
        assert!(fault.contains("without a page chosen by ffr_init"), "{fault}");
    }
}

/// Section 9.3.3.9 writes the page, and by section 10.2.2 that is the scratch
/// page, which "On subsequent boot" the ROM makes the active one. Table 260:
/// "CFPA page version is out of date".
#[test]
fn a_new_page_of_the_cfpa_is_active_after_the_next_start() {
    let mut b = bench();
    b.pattern_set(FROM, 512);
    // What a digest and the counters of the other page leave open.
    b.0.load(&[Segment { addr: FROM + 0x1C, data: vec![0; 20] }]).unwrap();
    b.0.load(&[Segment { addr: FROM + 0x1E0, data: vec![0; 32] }]).unwrap();
    b.write(FROM + 4, 0);
    assert_eq!(b.call(INFIELD_PAGE_WRITE, &[CONFIG, FROM, 512]), OUT_OF_DATE_PAGE);
    assert_eq!(b.read(CFPA + 8), 0);
    b.write(FROM + 4, 1);
    let start = b.0.now();
    assert_eq!(b.call(INFIELD_PAGE_WRITE, &[CONFIG, FROM, 512]), SUCCESS);
    // An erase and a program of a page (LPC55S6x rev 2.5 table 26).
    assert!(b.0.now() - start > Time::from_us(3090));
    let expected = [0, 4, 0x100, 0x1DC].map(|offset| b.read(FROM + offset));
    let page =
        |b: &mut Bench, n: u32| [0, 4, 0x100, 0x1DC].map(|offset| b.read(CFPA + 512 * n + offset));
    assert_eq!((page(&mut b, 0), page(&mut b, 1), page(&mut b, 2)), (expected, [0; 4], [0; 4]));
    b.write(PMC + 0x8, 1 << 3);
    b.write(SYSCON + 0x160, 0x5A00_0001);
    b.wait(Time::from_ms(4)).unwrap();
    assert_eq!((page(&mut b, 1), page(&mut b, 2)), (expected, [0; 4]));
    assert_eq!(b.call(FFR_INIT, &[CONFIG]), SUCCESS);
    assert_eq!((b.read(CONFIG + 32), b.read(CONFIG + 36)), (1, 1));
    // The same page again is not newer.
    assert_eq!(b.call(INFIELD_PAGE_WRITE, &[CONFIG, FROM, 512]), OUT_OF_DATE_PAGE);
}

/// Table 269: "The length must equal the page size", and `fsl_iap_ffr.h`: "An
/// invalid argument is provided".
#[test]
fn a_page_of_the_cfpa_has_the_size_of_a_page() {
    let mut b = bench();
    b.write(FROM + 4, 1);
    for arguments in [[CONFIG, FROM, 256], [CONFIG, 0, 512], [0, FROM, 512], [CONFIG, FROM, 1024]] {
        assert_eq!(b.call(INFIELD_PAGE_WRITE, &arguments), INVALID_ARGUMENT);
    }
    assert_eq!(b.read(CFPA + 4), 0);
}

/// Sections 9.3.3.3, 9.3.3.5 and 9.3.3.6.
#[test]
fn the_cmpa_and_the_key_store_are_written_and_read() {
    let mut b = bench();
    let data: Vec<u8> = (0..1536).map(|n| pattern(n) ^ 0x33).collect();
    b.0.load(&[Segment { addr: FROM, data: data.clone() }]).unwrap();
    // It has no digest.
    b.0.load(&[Segment { addr: FROM + 0x1E0, data: vec![0; 32] }]).unwrap();
    assert_eq!(b.call(FACTORY_PAGE_WRITE, &[CONFIG, FROM, 0]), SUCCESS);
    b.0.load(&[Segment { addr: FROM, data: data.clone() }]).unwrap();
    assert_eq!(b.call(KEYSTORE_WRITE, &[CONFIG, FROM]), SUCCESS);
    assert_eq!(b.call(GET_CUSTOMER_DATA, &[CONFIG, TO, 16, 32]), SUCCESS);
    for n in 0..32 {
        let byte = b.0.read(TO + n, Size::Byte).unwrap();
        assert_eq!(byte, data[16 + n as usize].into(), "{n}");
    }
    for n in 0..1536 {
        let byte = b.0.read(CMPA + 512 + n, Size::Byte).unwrap();
        assert_eq!(byte, data[n as usize].into(), "{n}");
    }
    // It leaves the CFPA as it was.
    assert_eq!(b.read(CMPA - 4), 0);
    // Both write again what is not sealed.
    assert_eq!(b.call(FACTORY_PAGE_WRITE, &[CONFIG, PAGE_OF_ZEROS, 0]), SUCCESS);
    assert_eq!(b.read(CMPA), 0);
}

/// `fsl_iap_ffr.h`: "A page is said to be sealed if the SHA256 value in the
/// page has non-zero value", and table 260 for the error.
#[test]
fn a_sealed_cmpa_is_not_written() {
    for addr in [CMPA + 0x1E0, CMPA + 0x1FF] {
        let mut b = bench();
        b.0.load(&[Segment { addr, data: vec![1] }]).unwrap();
        assert_eq!(b.call(FACTORY_PAGE_WRITE, &[CONFIG, FROM, 0]), SEALED);
        assert_eq!(b.call(KEYSTORE_WRITE, &[CONFIG, FROM]), SEALED);
    }
    let mut b = bench();
    b.0.load(&[Segment { addr: CMPA + 0x1DF, data: vec![1] }]).unwrap();
    assert_eq!(b.call(FACTORY_PAGE_WRITE, &[CONFIG, PAGE_OF_ZEROS, 0]), SUCCESS);
}

/// Table 260: "Blank page cannot be read".
#[test]
fn an_erased_page_of_the_region_is_not_read_but_written() {
    let mut b = bench();
    for page in [CFPA + 512, CMPA] {
        b.write(FLASH + 0x10, page / 16);
        b.write(FLASH + 0x14, page / 16);
        b.write(FLASH, 4);
        b.wait(Time::from_ms(3)).unwrap();
    }
    assert_eq!(b.call(GET_CUSTOMER_DATA, &[CONFIG, TO, 0, 16]), BLANK_PAGE);
    assert_eq!(b.call(FFR_INIT, &[CONFIG]), BLANK_PAGE);
    assert_eq!(b.call(FACTORY_PAGE_WRITE, &[CONFIG, PAGE_OF_ZEROS, 0]), SUCCESS);
    assert_eq!(b.call(GET_CUSTOMER_DATA, &[CONFIG, TO, 0, 16]), SUCCESS);
}

/// Section 9.3.3.4.
#[test]
fn the_uuid_is_copied() {
    let mut b = bench();
    // To anywhere, as it is a uint8_t *.
    assert_eq!(b.call(GET_UUID, &[CONFIG, TO + 1]), SUCCESS);
    for n in 0..16 {
        let byte = |b: &mut Bench, addr| b.0.read(addr, Size::Byte).unwrap();
        assert_eq!(byte(&mut b, TO + 1 + n), byte(&mut b, 0x9_FC70 + n), "{n}");
    }
}

/// `fsl_iap_ffr.h`: "An invalid argument is provided".
#[test]
fn a_null_pointer_is_an_invalid_argument_for_the_protected_region() {
    let mut b = bench();
    assert_eq!(b.call(FFR_INIT, &[0]), INVALID_ARGUMENT);
    for (function, rest) in [
        (FACTORY_PAGE_WRITE, [0, 0]),
        (GET_UUID, [0, 0]),
        (GET_CUSTOMER_DATA, [0, 16]),
        (KEYSTORE_WRITE, [0, 0]),
        (GET_INFIELD_DATA, [0, 16]),
    ] {
        let [offset, length] = rest;
        assert_eq!(b.call(function, &[0, TO, offset, length]), INVALID_ARGUMENT, "{function}");
        assert_eq!(b.call(function, &[CONFIG, 0, offset, length]), INVALID_ARGUMENT, "{function}");
    }
}

/// `fsl_iap.c` takes the major version 3 for the ROM with this driver. The rest
/// of the ROM is a fault to read, such as the driver's version.
#[test]
fn the_rest_of_the_rom_is_a_fault() {
    let mut b = bench();
    assert_eq!(b.read(TREE + 4) >> 16 & 0xFF, 3);
    // The same at the Non-secure address.
    assert_eq!(b.read(TREE + 4 - 0x1000_0000) >> 16 & 0xFF, 3);
    let driver = b.read(DRIVER);
    for addr in [TREE + 8, TREE + 12, driver, driver + 28, 0x1300_0000, 0x1301_FFFC] {
        let fault = b.0.read(addr, Size::Word).unwrap_err().to_string();
        assert!(fault.contains("the boot ROM"), "{addr:#x}: {fault}");
    }
}

/// "The prefetch bit must be disabled before executing any flash
/// programming/erasing and flash controller commands" (table 113, note 2).
/// `SystemInit` of NXP's SDK sets it and `fsl_iap.c` does not clear it, so the
/// functions are taken to do that. The manual does not say so.
#[test]
fn the_functions_turn_the_prefetch_off_for_their_commands() {
    let mut b = bench();
    b.write(FMCCR, 0x203A);
    assert_eq!(b.call(ERASE, &[CONFIG, PAGE, 512, KEY]), SUCCESS);
    assert_eq!(b.call(VERIFY_ERASE, &[CONFIG, PAGE, 512]), SUCCESS);
    assert_eq!(b.read(FMCCR), 0x203A);
}

/// Figure 46 is that of the silicon of revision 1B. `fsl_iap.c` has other
/// addresses for revision 0A.
#[test]
fn the_rom_of_revision_0a_has_no_model() {
    let mut b = bench_with(config().revision("0A").unwrap());
    let fault = b.0.read(TREE + 4, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("the boot ROM"), "{fault}");
}
