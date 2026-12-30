//! The QSPI. 4413_417 v1.11 section 6.19.
//!
//! The memory is a P25Q16H, the one of the XIAO nRF52840, on that board's pins.

use microsim_asm::thumb_asm;
use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_nrf::nrf52840::Standalone;
use microsim_parts::memory::p25q16h::{self, Flash, Timing};

use crate::chip::{Bus, chip, crystal_place, idle, level, program, skip, trace, until, wait, word};

const QSPI: u32 = 0x4002_9000;
const IRQ: u32 = 41;

const ACTIVATE: u32 = QSPI;
const READSTART: u32 = QSPI + 0x004;
const WRITESTART: u32 = QSPI + 0x008;
const ERASESTART: u32 = QSPI + 0x00C;
const DEACTIVATE: u32 = QSPI + 0x010;
const READY: u32 = QSPI + 0x100;
const INTENSET: u32 = QSPI + 0x304;
const ENABLE: u32 = QSPI + 0x500;
const READ_SRC: u32 = QSPI + 0x504;
const READ_DST: u32 = QSPI + 0x508;
const READ_CNT: u32 = QSPI + 0x50C;
const WRITE_DST: u32 = QSPI + 0x510;
const WRITE_SRC: u32 = QSPI + 0x514;
const WRITE_CNT: u32 = QSPI + 0x518;
const ERASE_PTR: u32 = QSPI + 0x51C;
const ERASE_LEN: u32 = QSPI + 0x520;
const PSEL_SCK: u32 = QSPI + 0x524;
const PSEL_CSN: u32 = QSPI + 0x528;
const PSEL_IO0: u32 = QSPI + 0x530;
const PSEL_IO1: u32 = QSPI + 0x534;
const PSEL_IO2: u32 = QSPI + 0x538;
const PSEL_IO3: u32 = QSPI + 0x53C;
const XIPOFFSET: u32 = QSPI + 0x540;
const IFCONFIG0: u32 = QSPI + 0x544;
const IFCONFIG1: u32 = QSPI + 0x600;
const STATUS: u32 = QSPI + 0x604;
const DPMDUR: u32 = QSPI + 0x614;
const ADDRCONF: u32 = QSPI + 0x624;
const CINSTRCONF: u32 = QSPI + 0x634;
const CINSTRDAT0: u32 = QSPI + 0x638;
const CINSTRDAT1: u32 = QSPI + 0x63C;
const IFTIMING: u32 = QSPI + 0x640;

/// IFCONFIG0.
const ADDRMODE_32: u32 = 1 << 6;
const DPMENABLE: u32 = 1 << 7;
const PPSIZE_512: u32 = 1 << 12;

/// IFCONFIG1: its reserved bits with SCKDELAY of 1, which is 62.5 ns, at
/// 32 MHz.
const FAST: u32 = 0x0004_0401;
const DPMEN: u32 = 1 << 24;
const MODE_3: u32 = 1 << 25;
/// STATUS.DPM.
const DPM: u32 = 1 << 2;
/// SCKFREQ that makes 8 MHz.
const M8: u32 = 3 << 28;

/// CINSTRCONF.
const LIO2: u32 = 1 << 12;
const LIO3: u32 = 1 << 13;
const WIPWAIT: u32 = 1 << 14;
const WREN: u32 = 1 << 15;
const LFEN: u32 = 1 << 16;
const LFSTOP: u32 = 1 << 17;

const PINS: [(u32, u32); 6] = [
    (PSEL_SCK, 21),
    (PSEL_CSN, 25),
    (PSEL_IO0, 20),
    (PSEL_IO1, 24),
    (PSEL_IO2, 22),
    (PSEL_IO3, 23),
];
const SCK: &str = "P0.21";
const CSN: &str = "P0.25";
const IO: [&str; 4] = ["P0.20", "P0.24", "P0.22", "P0.23"];

const P0_PIN_CNF: u32 = 0x5000_0700;
const PULL_DOWN: u32 = 1 << 2;

/// The reserved bit of STATUS that reads as 1.
const STATUS_RESERVED: u32 = 1 << 1;

/// Where the tests have their buffer.
const RAM: u32 = 0x2000_0400;

/// Run until READY, for at most 100 ms, and clear it.
#[track_caller]
fn ready(mcu: &mut Standalone) {
    let end = mcu.now() + Time::from_ms(100);
    while mcu.get(READY) == 0 {
        assert!(mcu.now() < end, "no READY");
        skip(mcu, 16);
    }
    mcu.set(READY, 0);
}

/// Trigger `task` and wait for READY.
#[track_caller]
fn done(mcu: &mut Standalone, task: u32) {
    mcu.set(task, 1);
    ready(mcu);
}

/// Send a custom instruction of `bytes`, with `settings` of CINSTRCONF.
#[track_caller]
fn custom(mcu: &mut Standalone, bytes: &[u8], settings: u32) {
    let mut data = [0; 8];
    data[..bytes.len() - 1].copy_from_slice(&bytes[1..]);
    let data = u64::from_le_bytes(data);
    mcu.set(CINSTRDAT0, data as u32);
    mcu.set(CINSTRDAT1, (data >> 32) as u32);
    mcu.set(CINSTRCONF, u32::from(bytes[0]) | (bytes.len() as u32) << 8 | settings);
}

/// A QSPI with its pins and `settings`, which is enabled.
fn enabled(settings: &[(u32, u32)]) -> Standalone {
    let mut mcu = idle();
    enable(&mut mcu, settings);
    mcu
}

fn enable(mcu: &mut Standalone, settings: &[(u32, u32)]) {
    for &(register, value) in PINS.iter().chain(settings) {
        mcu.set(register, value);
    }
    mcu.set(ENABLE, 1);
}

/// An activated one without a memory, whose data lines are pulled down, so that
/// a status register reads as 0.
fn alone(settings: &[(u32, u32)]) -> Standalone {
    let mut mcu = enabled(&[&[(IFCONFIG1, FAST)], settings].concat());
    for &(_, pin) in &PINS[2..] {
        mcu.set(P0_PIN_CNF + 4 * pin, PULL_DOWN);
    }
    done(&mut mcu, ACTIVATE);
    mcu
}

/// The byte at each address of the memory's image.
fn image_byte(address: u32) -> u8 {
    (address * 7 + address / 256 + 3) as u8
}

/// Put a P25Q16H with `image` on the pins of the QSPI.
pub fn flash_add(mcu: &mut Standalone, image: &[u8]) -> Flash {
    let [cs, sclk, si, so, wp, hold] =
        [CSN, SCK, IO[0], IO[1], IO[2], IO[3]].map(|pad| mcu.pad(pad).unwrap());
    let pins = p25q16h::Pins { cs, sclk, si, so, wp, hold };
    let rails = mcu.rails;
    let mut board = mcu.sim.component_build("U2", Some("P25Q16H")).on(rails);
    p25q16h::add(&mut board, pins, Timing::MAX, image)
}

/// An activated QSPI with a P25Q16H whose bit QE is set.
fn with_flash(settings: &[(u32, u32)]) -> (Standalone, Flash) {
    let mut mcu = idle();
    let image: Vec<u8> = (0..0x2_0000).map(image_byte).collect();
    let flash = flash_start(&mut mcu, settings, &image);
    (mcu, flash)
}

fn flash_start(mcu: &mut Standalone, settings: &[(u32, u32)], image: &[u8]) -> Flash {
    enable(mcu, settings);
    let flash = flash_add(mcu, image);
    done(mcu, ACTIVATE);
    custom(mcu, &[0x01, 0, 2], LIO3 | WREN | WIPWAIT);
    ready(mcu);
    wait(mcu, Time::from_ms(13));
    flash
}

fn ram_fill(mcu: &mut Standalone, bytes: &[u8]) {
    for (n, word) in bytes.as_chunks().0.iter().enumerate() {
        program(mcu, RAM + 4 * n as u32, u32::from_le_bytes(*word));
    }
}

fn ram(mcu: &Standalone, size: u32) -> Vec<u8> {
    (0..size).step_by(4).flat_map(|n| word(mcu, RAM + n).to_le_bytes()).collect()
}

fn read_start(mcu: &mut Standalone, address: u32, size: u32) {
    for (register, value) in [(READ_SRC, address), (READ_DST, RAM), (READ_CNT, size)] {
        mcu.set(register, value);
    }
    mcu.set(READSTART, 1);
}

fn write_start(mcu: &mut Standalone, address: u32, size: u32) {
    for (register, value) in [(WRITE_DST, address), (WRITE_SRC, RAM), (WRITE_CNT, size)] {
        mcu.set(register, value);
    }
    mcu.set(WRITESTART, 1);
}

/// What is on IO3 to IO0 at each rising edge of SCK, for each time that CSN is
/// low, until READY.
fn frames(mcu: &mut Standalone) -> Vec<Vec<u8>> {
    let mut frames = Vec::new();
    let (mut was_selected, mut was_high) = (false, level(mcu, SCK) == Level::High);
    while mcu.get(READY) == 0 {
        let next = mcu.cycles() + 1;
        until(mcu, next);
        let is_selected = level(mcu, CSN) == Level::Low;
        let is_high = level(mcu, SCK) == Level::High;
        if is_selected && !was_selected {
            frames.push(Vec::new());
        }
        if is_selected && is_high && !was_high {
            let lines = IO
                .iter()
                .rev()
                .fold(0, |lines, pad| lines << 1 | u8::from(level(mcu, pad) == Level::High));
            frames.last_mut().expect("CSN is low").push(lines);
        }
        (was_selected, was_high) = (is_selected, is_high);
    }
    mcu.set(READY, 0);
    frames
}

/// The periods of SCK in which `bytes` are on IO0 alone, with IO2 low and IO3
/// high.
fn one(bytes: &[u8]) -> Vec<u8> {
    bits(bytes, 1).map(|bits| bits | 0b1000).collect()
}

/// The same for IO0 and IO1.
fn two(bytes: &[u8]) -> Vec<u8> {
    bits(bytes, 2).map(|bits| bits | 0b1000).collect()
}

fn four(bytes: &[u8]) -> Vec<u8> {
    bits(bytes, 4).collect()
}

/// `bytes`, `lines` bits at a time and the most significant ones first.
fn bits(bytes: &[u8], lines: u32) -> impl Iterator<Item = u8> + '_ {
    let bits = move |byte| {
        (1..=8 / lines)
            .map(move |n| (u32::from(byte) >> (8 - lines * n)) as u8 & ((1 << lines) - 1))
    };
    bytes.iter().copied().flat_map(bits)
}

/// The instructions that go before a read, and before each page of a write.
fn polled() -> Vec<u8> {
    one(&[0x05, 0])
}

/// Section 6.19.3, with each value of READOC of section 6.19.10.26.
#[test]
fn a_read_moves_a_block_from_the_memory_to_the_ram() {
    for readoc in 0..5 {
        let (mut mcu, _) = with_flash(&[(IFCONFIG0, readoc)]);
        read_start(&mut mcu, 0x1234, 600);
        ready(&mut mcu);
        let expected: Vec<u8> = (0x1234..0x1234 + 600).map(image_byte).collect();
        assert_eq!(ram(&mcu, 600), expected, "{readoc}");
        assert_eq!(word(&mcu, RAM + 600), 0);
        assert_eq!(mcu.sim.findings(), []);
    }
}

/// Section 6.19.2: "The QSPI peripheral automatically takes care of splitting
/// DMA transfers into page writes." The P25Q16H does not have PP4IO.
#[test]
fn a_write_moves_a_block_from_the_ram_to_the_memory_page_by_page() {
    for writeoc in 0..3 {
        let (mut mcu, flash) = with_flash(&[(IFCONFIG0, writeoc << 3)]);
        let block: Vec<u8> = (0..600).map(|n| (n * 5 + 1) as u8).collect();
        ram_fill(&mut mcu, &block);
        write_start(&mut mcu, 0x10_00F0, 600);
        ready(&mut mcu);
        let memory = flash.memory(&mut mcu.sim);
        assert_eq!(memory[0x10_00F0..0x10_00F0 + 600], block, "{writeoc}");
        assert_eq!(memory[0x10_00EF], 0xFF);
        assert_eq!(memory[0x10_00F0 + 600], 0xFF);
        assert_eq!(mcu.sim.findings(), []);
    }
}

/// Section 6.19.10.18: ERASE.LEN erases 4 kB, 64 kB or everything.
#[test]
fn an_erase_clears_a_sector_a_block_or_the_whole_memory() {
    for (length, erased) in [(0, 0x1_2000..0x1_3000), (1, 0x1_0000..0x2_0000), (2, 0..0x2_0000)] {
        let (mut mcu, flash) = with_flash(&[(ERASE_PTR, 0x1_2344), (ERASE_LEN, length)]);
        done(&mut mcu, ERASESTART);
        wait(&mut mcu, Time::from_ms(25));
        let memory = flash.memory(&mut mcu.sim);
        for (address, byte) in (0..0x2_0000).zip(memory) {
            let is_erased = erased.contains(&address);
            assert_eq!(byte, if is_erased { 0xFF } else { image_byte(address) }, "{address:#x}");
        }
    }
}

/// Section 6.19.4: "the READY event will not indicate that the erase operation
/// of the flash has been completed", and its status "can normally be read from
/// the external flash using a custom instruction".
#[test]
fn ready_does_not_wait_for_the_end_of_an_erase() {
    let (mut mcu, _) = with_flash(&[]);
    done(&mut mcu, ERASESTART);
    custom(&mut mcu, &[0x05, 0], LIO3);
    ready(&mut mcu);
    assert_eq!(mcu.get(CINSTRDAT0) & 1, 1);
    wait(&mut mcu, Time::from_ms(25));
    custom(&mut mcu, &[0x05, 0], LIO3);
    ready(&mut mcu);
    assert_eq!(mcu.get(CINSTRDAT0) & 1, 0);
}

/// nrfx, `nrfx_qspi.h`: "Write, read, and erase operations check memory device
/// busy state before starting the operation."
#[test]
fn a_read_waits_for_the_erase_before_it() {
    let (mut mcu, _) = with_flash(&[]);
    done(&mut mcu, ERASESTART);
    read_start(&mut mcu, 0, 4);
    skip(&mut mcu, 10_000);
    assert_eq!(mcu.get(READY), 0);
    // SREG has WIP and WEL, and READY is 0.
    assert_eq!(mcu.get(STATUS), 3 << 24 | STATUS_RESERVED);
    ready(&mut mcu);
    assert_eq!(word(&mcu, RAM), u32::MAX);
    assert_eq!(mcu.get(STATUS), 1 << 3 | STATUS_RESERVED);
}

/// Figures 93 to 97 and 102 to 106.
#[test]
fn the_reads_have_the_lines_and_dummy_bits_of_the_figures() {
    // The third period on, IO3 is high in figure 97.
    let zeros = [vec![0; 2], vec![0b1000; 4]].concat();
    let reads = |address: &[u8], quad_dummies: &[u8]| {
        [
            [one(&[0x0B]), one(address), one(&[0; 5])].concat(),
            [one(&[0x3B]), one(address), one(&[0]), two(&[0; 4])].concat(),
            [one(&[0xBB]), two(address), two(&[0; 5])].concat(),
            [one(&[0x6B]), one(address), one(&[0]), four(&[0; 4])].concat(),
            [&one(&[0xEB])[..], &four(address), quad_dummies, &four(&[0; 4])].concat(),
        ]
    };
    let short = reads(&[0xA5, 0x3C, 0x78], &zeros);
    let long = reads(&[0x81, 0xA5, 0x3C, 0x78], &[0; 6]);
    for (addressing, address, reads) in [(0, 0xA5_3C78, short), (ADDRMODE_32, 0x81A5_3C78, long)] {
        for (readoc, read) in (0..).zip(reads) {
            let mut mcu = alone(&[(IFCONFIG0, readoc | addressing)]);
            read_start(&mut mcu, address, 4);
            assert_eq!(frames(&mut mcu), [polled(), read], "{readoc} {address:#x}");
        }
    }
}

/// Figures 98 to 101 and 107 to 110.
#[test]
fn the_writes_have_the_lines_of_the_figures() {
    let data = [0x12, 0x34, 0x56, 0x9A];
    let writes = |address: &[u8]| {
        [
            [one(&[0x02]), one(address), one(&data)].concat(),
            [one(&[0xA2]), one(address), two(&data)].concat(),
            [one(&[0x32]), one(address), four(&data)].concat(),
            [one(&[0x38]), four(address), four(&data)].concat(),
        ]
    };
    let (short, long) = (writes(&[0xA5, 0x3C, 0x78]), writes(&[0x81, 0xA5, 0x3C, 0x78]));
    for (addressing, address, writes) in [(0, 0xA5_3C78, short), (ADDRMODE_32, 0x81A5_3C78, long)] {
        for (writeoc, write) in (0..).zip(writes) {
            let mut mcu = alone(&[(IFCONFIG0, writeoc << 3 | addressing)]);
            ram_fill(&mut mcu, &data);
            write_start(&mut mcu, address, 4);
            let expected = [polled(), one(&[0x06]), write];
            assert_eq!(frames(&mut mcu), expected, "{writeoc} {address:#x}");
        }
    }
}

/// Section 6.19.10.18 and table 34.
#[test]
fn the_erases_have_their_opcodes_and_addresses() {
    let erases = [&[0x20, 0xA5, 0x3C, 0x78][..], &[0xD8, 0xA5, 0x3C, 0x78], &[0xC7]];
    for (length, erase) in (0..).zip(erases) {
        let mut mcu = alone(&[(ERASE_PTR, 0xA5_3C78), (ERASE_LEN, length)]);
        mcu.set(ERASESTART, 1);
        assert_eq!(frames(&mut mcu), [polled(), one(&[0x06]), one(erase)]);
    }
}

/// Section 6.19.10.26: PPSIZE is the "page size for commands PP, PP2O, PP4O and
/// PP4IO", 256 or 512 bytes.
#[test]
fn a_write_is_split_at_the_pages_of_ppsize() {
    for (ppsize, pages) in [(0, vec![4, 256, 256, 4]), (PPSIZE_512, vec![260, 260])] {
        let mut mcu = alone(&[(IFCONFIG0, ppsize)]);
        write_start(&mut mcu, 0x1FC - 0x100 * u32::from(ppsize != 0), 520);
        let frames = frames(&mut mcu);
        let writes = frames.iter().filter(|frame| frame.len() > 16);
        let sizes: Vec<_> = writes.map(|frame| frame.len() / 8 - 4).collect();
        assert_eq!(sizes, pages);
    }
}

/// Section 6.19.10.27: "SCK frequency is given as 32 MHz / (SCKFREQ + 1)", and
/// SCKDELAY is how long "the CSN pin must stay high before it can go low again
/// [...] in number of 16 MHz periods".
#[test]
fn ifconfig1_sets_the_rate_and_how_long_csn_is_high() {
    for (sckfreq, sckdelay) in [(0, 1), (1, 10), (15, 128)] {
        let settings = [(IFCONFIG1, sckfreq << 28 | 0x0004_0400 | sckdelay)];
        let mut mcu = alone(&settings);
        mcu.set(ERASE_LEN, 2);
        mcu.set(ERASESTART, 1);
        let [csn, sck] = trace(&mut mcu, [CSN, SCK], 4000);
        let half = sckfreq as usize + 1;
        // RDSR and its answer, WREN, and the erase. The last is over before the
        // trace is.
        let period = "0".repeat(half) + &"1".repeat(half);
        assert!(sck.contains(&("0".repeat(half) + &period.repeat(16) + &"0".repeat(half))));
        let highs = csn.trim_matches('1').split('0').filter(|high| !high.is_empty());
        let highs: Vec<_> = highs.map(str::len).collect();
        assert_eq!(highs, [4 * sckdelay as usize; 2]);
    }
}

/// Section 6.19.10.27: in mode 3 the "base level of clock is 1". By IFTIMING
/// data is read from the rising edge on, which is not the one that IFCONFIG1
/// names.
#[test]
fn mode_3_has_sck_high_between_instructions() {
    let settings = [(IFCONFIG1, FAST | MODE_3), (IFCONFIG0, 4 | 2 << 3)];
    let (mut mcu, flash) = with_flash(&settings);
    assert_eq!(level(&mcu, SCK), Level::High);
    read_start(&mut mcu, 0x100, 32);
    ready(&mut mcu);
    let expected: Vec<u8> = (0x100..0x120).map(image_byte).collect();
    assert_eq!(ram(&mcu, 32), expected);
    write_start(&mut mcu, 0x10_0000, 32);
    ready(&mut mcu);
    assert_eq!(flash.memory(&mut mcu.sim)[0x10_0000..0x10_0020], expected);
    assert_eq!(level(&mcu, SCK), Level::High);
    assert_eq!(mcu.sim.findings(), []);
}

/// Section 6.19.10.34: RXDELAY is the "number of 64 MHz cycles (15.625 ns)
/// delay from the the rising edge of the SPI Clock (SCK) until the input serial
/// data is sampled". With the memory's data valid 7 ns after the falling edge
/// any works at 8 MHz. By those words 2 and more read the next bit at 32 MHz,
/// but the reset value is 2.
#[test]
fn a_read_works_with_each_rxdelay() {
    for rate in [0, M8] {
        for delay in 0..8 {
            let settings = [(IFCONFIG1, FAST | rate), (IFTIMING, delay << 8)];
            let (mut mcu, _) = with_flash(&settings);
            read_start(&mut mcu, 0x10, 8);
            ready(&mut mcu);
            let expected: Vec<u8> = (0x10..0x18).map(image_byte).collect();
            assert_eq!(ram(&mcu, 8), expected, "{rate:#x} {delay}");
        }
    }
}

/// Section 6.19.6: "It is possible to send an instruction consisting of a
/// one-byte opcode and up to 8 bytes of additional data and to read its
/// response."
#[test]
fn a_custom_instruction_gets_its_response() {
    let (mut mcu, _) = with_flash(&[]);
    custom(&mut mcu, &[0x9F, 0, 0, 0], LIO3);
    ready(&mut mcu);
    assert_eq!(mcu.get(CINSTRDAT0), 0x15_6085);
    // READ of five bytes after the three of the address.
    custom(&mut mcu, &[0x03, 0, 0, 0x40, 0, 0, 0, 0, 0], LIO3);
    ready(&mut mcu);
    let response = [mcu.get(CINSTRDAT0), mcu.get(CINSTRDAT1)].map(u32::to_le_bytes).concat();
    let expected: Vec<u8> = (0x40..0x45).map(image_byte).collect();
    assert_eq!(response[3..], expected);
    assert_eq!(mcu.sim.findings(), []);
}

/// Section 6.19.10.31: LIO2 and LIO3 are the levels of IO2 and IO3 "during
/// transmission of custom instruction", LENGTH has how much is sent, WIPWAIT
/// waits "for write complete before sending command", and WREN sends that
/// "before instruction".
#[test]
fn cinstrconf_says_what_a_custom_instruction_sends() {
    for (settings, before) in [
        (0, vec![]),
        (WIPWAIT, vec![polled()]),
        (WREN, vec![one(&[0x06])]),
        (WIPWAIT | WREN, vec![polled(), one(&[0x06])]),
    ] {
        for (levels, high) in [(0, 0), (LIO2, 0b0100), (LIO3, 0b1000), (LIO2 | LIO3, 0b1100)] {
            for length in 1..=9 {
                let mut mcu = alone(&[]);
                let bytes = [0x5A, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF];
                custom(&mut mcu, &bytes[..length], settings | levels);
                let sent = bits(&bytes[..length], 1).map(|bit| bit | high).collect();
                assert_eq!(frames(&mut mcu), [&before[..], &[sent]].concat());
            }
        }
    }
}

/// Section 6.19.6.1: OPCODE "will be transmitted after the first write to
/// CINSTRCONF [...] and will be omitted in every subsequent write", LIO2 and
/// LIO3 "are set in the first write", and LFSTOP finalises the frame.
#[test]
fn a_long_frame_goes_on_until_lfstop() {
    let mut mcu = alone(&[]);
    custom(&mut mcu, &[0x5A, 0x11], LFEN | LIO3);
    let mut sent = frames(&mut mcu).remove(0);
    assert_eq!(level(&mcu, CSN), Level::Low);
    skip(&mut mcu, 1000);
    for (bytes, stop) in [(&[0xFF, 0x22, 0x33][..], 0), (&[0, 0x44], LFSTOP)] {
        custom(&mut mcu, bytes, LFEN | stop);
        // CSN is low already, so that these begin a frame of their own here.
        sent.extend(frames(&mut mcu).remove(0));
    }
    assert_eq!(sent, one(&[0x5A, 0x11, 0x22, 0x33, 0x44]));
    assert_eq!(level(&mcu, CSN), Level::High);
}

/// Section 6.19.6.1, with a Page Program and a Read of the memory.
#[test]
fn a_long_frame_reads_and_writes_the_memory() {
    let (mut mcu, flash) = with_flash(&[]);
    custom(&mut mcu, &[0x02], LFEN | LIO3 | WREN);
    ready(&mut mcu);
    custom(&mut mcu, &[0, 0x10, 0, 0, 1, 2, 3, 4, 5], LFEN);
    ready(&mut mcu);
    custom(&mut mcu, &[0, 6, 7, 8], LFEN | LFSTOP);
    ready(&mut mcu);
    assert_eq!(flash.memory(&mut mcu.sim)[0x10_0000..0x10_0008], [1, 2, 3, 4, 5, 6, 7, 8]);
    custom(&mut mcu, &[0x03, 0, 0, 0x20], LFEN | LIO3 | WIPWAIT);
    ready(&mut mcu);
    for start in [0x20, 0x28] {
        custom(&mut mcu, &[0; 9], LFEN);
        ready(&mut mcu);
        let response = [mcu.get(CINSTRDAT0), mcu.get(CINSTRDAT1)].map(u32::to_le_bytes);
        assert_eq!(response.concat(), (start..start + 8).map(image_byte).collect::<Vec<_>>());
    }
    // A DEACTIVATE ends it too: nrfx has "the transfer will be interrupted".
    done(&mut mcu, DEACTIVATE);
    assert_eq!(level(&mcu, CSN), Level::High);
    assert_eq!(mcu.sim.findings(), []);
}

/// A response that nothing drives is only a finding once firmware reads it, as
/// a memory drives nothing while it is written to.
#[test]
fn a_response_that_nothing_drives_is_a_finding_as_it_is_read() {
    let (mut mcu, _) = with_flash(&[]);
    custom(&mut mcu, &[0x31, 0], LIO3);
    ready(&mut mcu);
    assert_eq!(mcu.sim.findings(), []);
    let read = mcu.try_get(CINSTRDAT0);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, .. }, .. }) = read
    else {
        panic!("no finding: {read:?}");
    };
    assert_eq!((kind, net.as_deref()), (FindingKind::FloatingInput, Some(IO[1])));
}

/// Section 6.19.10.30: ADDRCONF has the instruction that "enters the 32-bit
/// addressing mode". `nrf_qspi.h`: it "is sent during the start of the
/// peripheral".
#[test]
fn activate_sends_the_instruction_of_addrconf() {
    let bytes = [0xB7, 0x12, 0x34];
    for mode in 0..=3 {
        for (settings, before) in [(0, vec![]), (1 << 26 | 1 << 27, vec![polled(), one(&[0x06])])] {
            let mut mcu = alone(&[]);
            mcu.set(ADDRCONF, 0x34_12B7 | mode << 24 | settings);
            mcu.set(ACTIVATE, 1);
            let mut expected = Vec::new();
            if mode != 0 {
                expected.extend(before);
                expected.push(one(&bytes[..mode as usize]));
            }
            expected.push(polled());
            assert_eq!(frames(&mut mcu), expected);
        }
    }
}

/// Section 6.19.1: READY comes "when the interface has been activated and the
/// external flash memory is ready for access".
#[test]
fn activate_waits_for_the_memory() {
    let (mut mcu, _) = with_flash(&[]);
    done(&mut mcu, ERASESTART);
    done(&mut mcu, DEACTIVATE);
    let start = mcu.now();
    done(&mut mcu, ACTIVATE);
    assert!(mcu.now() - start > Time::from_ms(19));
}

/// Section 6.19.10.28: with STATUS.READY of 1 "it is allowed to trigger new
/// tasks". It is 0 after reset. Bit 1 is reserved, and read as 1 on an
/// nRF52840-QIAA-D.
#[test]
fn status_says_whether_the_qspi_is_ready() {
    let mut mcu = alone(&[]);
    assert_eq!(mcu.get(STATUS), 1 << 3 | STATUS_RESERVED);
    mcu.set(ERASESTART, 1);
    assert_eq!(mcu.get(STATUS), STATUS_RESERVED);
    ready(&mut mcu);
    assert_eq!(mcu.get(STATUS), 1 << 3 | STATUS_RESERVED);
    done(&mut mcu, DEACTIVATE);
    assert_eq!(mcu.get(STATUS), STATUS_RESERVED);
}

/// `nrfx_qspi.c` waits for READY with the pins disconnected, and the QSPI
/// disabled or not, for erratum 215: "Disconnect pins to not wait for response
/// from external memory."
#[test]
fn activate_gives_ready_without_pins() {
    let (mut mcu, _) = with_flash(&[]);
    for (register, _) in PINS {
        mcu.set(register, u32::MAX);
    }
    // The board holds CS#, which nothing drives now.
    done(&mut mcu, ACTIVATE);
    let mut mcu = idle();
    done(&mut mcu, ACTIVATE);
    assert!(mcu.try_set(CINSTRCONF, 0x19F).is_err());
}

/// Section 6.19.10.10: ENABLE has the QSPI "acquire the pins selected in PSELn
/// registers".
#[test]
fn an_enabled_qspi_has_its_pins() {
    let mut mcu = idle();
    for (register, value) in PINS {
        mcu.set(register, value);
    }
    assert_eq!(level(&mcu, CSN), Level::Floating);
    mcu.set(ENABLE, 1);
    assert_eq!([CSN, SCK].map(|pad| level(&mcu, pad)), [Level::High, Level::Low]);
    mcu.set(PSEL_CSN, 26);
    assert_eq!([CSN, "P0.26"].map(|pad| level(&mcu, pad)), [Level::Floating, Level::High]);
    mcu.set(ENABLE, 0);
    assert_eq!([SCK, "P0.26"].map(|pad| level(&mcu, pad)), [Level::Floating; 2]);
}

/// The document does not say what the data lines do between instructions. An
/// nRF52840-QIAA-D drove IO0 and IO2 low and IO3 high, against the pulls of the
/// pins, and left IO1 alone.
#[test]
fn the_data_lines_but_io1_are_driven_between_instructions() {
    let (mut mcu, _) = with_flash(&[]);
    let idle = [Level::Low, Level::Floating, Level::Low, Level::High];
    assert_eq!(IO.map(|pad| level(&mcu, pad)), idle);
    // Whatever the instruction had on them.
    custom(&mut mcu, &[0x9F, 0xFF, 0xFF, 0xFF], LIO2 | LIO3);
    ready(&mut mcu);
    skip(&mut mcu, 2);
    assert_eq!(IO.map(|pad| level(&mcu, pad)), idle);
}

/// Section 6.19.1 gives no time. An nRF52840-QIAA-D had READY 7.7 µs after the
/// first of the writes that set the QSPI up, which leaves 4 to 6 µs for it.
#[test]
fn activate_takes_about_5_us() {
    let (mut mcu, _) = with_flash(&[]);
    done(&mut mcu, DEACTIVATE);
    let start = mcu.now();
    done(&mut mcu, ACTIVATE);
    let time = mcu.now() - start;
    assert!(time > Time::from_us(4) && time < Time::from_us(6), "{time:?}");
}

/// Section 6.19.10.32 has CINSTRDAT0 as "Custom instruction data register 0",
/// without what a read gives. On an nRF52840-QIAA-D the bytes beyond a response
/// were those of the one before it, and not what firmware had written.
#[test]
fn a_short_response_leaves_the_rest_of_the_one_before() {
    let (mut mcu, _) = with_flash(&[]);
    custom(&mut mcu, &[0x9F, 0, 0, 0], LIO3);
    ready(&mut mcu);
    custom(&mut mcu, &[0x05, 0], LIO3);
    ready(&mut mcu);
    assert_eq!(mcu.get(CINSTRDAT0), 0x15_6000);
    // Reading it before the next one is sent was not measured.
    mcu.sim.allow(FindingKind::Undocumented);
    mcu.set(CINSTRDAT0, 1);
    mcu.get(CINSTRDAT0);
    assert_eq!(mcu.sim.findings().len(), 1);
}

/// Section 4.2.4: the QSPI has ID 41.
#[test]
fn ready_requests_the_interrupt() {
    let mut mcu = alone(&[(INTENSET, 1)]);
    assert!(!mcu.requested(IRQ));
    mcu.set(DEACTIVATE, 1);
    assert!(mcu.requested(IRQ));
}

/// `nrfx_qspi.h`: "read operations can be double-buffered".
#[test]
fn the_next_transfer_can_be_set_up_during_one() {
    let (mut mcu, _) = with_flash(&[]);
    read_start(&mut mcu, 0x100, 16);
    for (register, value) in [(READ_SRC, 0x200), (READ_DST, RAM + 16)] {
        mcu.set(register, value);
    }
    ready(&mut mcu);
    done(&mut mcu, READSTART);
    let expected: Vec<u8> = (0x100..0x110).chain(0x200..0x210).map(image_byte).collect();
    assert_eq!(ram(&mcu, 32), expected);
}

/// 4413_679 v1.4 section 3.8, erratum 122: the workaround writes 1 to
/// DEACTIVATE and to 0x40029054 "before disabling QSPI".
#[test]
fn the_workaround_for_erratum_122_is_let_through() {
    let mut mcu = alone(&[]);
    mcu.set(DEACTIVATE, 1);
    mcu.set(QSPI + 0x054, 1);
    mcu.set(ENABLE, 0);
    assert!(mcu.try_set(QSPI + 0x054, 2).is_err());
}

/// 4413_679 v1.4 section 3.49, erratum 244: "Wrong data is read or written" as
/// the "HF clock source is switching between HFXO and HFINT".
#[test]
fn a_transfer_as_the_hfclk_changes_its_source_is_a_fault() {
    for is_busy in [false, true] {
        let mut mcu = alone(&[(IFCONFIG1, FAST | 15 << 28)]);
        crystal_place(&mut mcu, ["XC1", "XC2"], 32_000_000, None);
        mcu.set(0x4000_0000, 1);
        if is_busy {
            read_start(&mut mcu, 0, 0x4000);
        }
        let end = mcu.now() + Time::from_ms(100);
        assert_eq!(mcu.advance_to(end).is_err(), is_busy);
    }
}

/// What the document does not define, or forbids.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    let refused = |settings: &[(u32, u32)], register, value| {
        let mut mcu = alone(&[(READ_DST, RAM), (WRITE_SRC, RAM), (READ_CNT, 4), (WRITE_CNT, 4)]);
        for &(register, value) in settings {
            mcu.set(register, value);
        }
        assert!(mcu.try_set(register, value).is_err(), "{settings:x?} {register:#x} {value:#x}");
    };
    // "It is not allowed to trigger any new tasks, writing custom
    // instructions".
    for task in [ACTIVATE, READSTART, WRITESTART, ERASESTART, DEACTIVATE] {
        refused(&[(READSTART, 1)], task, 1);
    }
    for (register, value) in [(CINSTRCONF, 0x19F), (IFCONFIG0, 0), (PSEL_SCK, 1), (ENABLE, 0)] {
        refused(&[(READSTART, 1)], register, value);
    }
    for task in [READSTART, WRITESTART, ERASESTART] {
        refused(&[(DEACTIVATE, 1)], task, 1);
        refused(&[(PSEL_IO1, u32::MAX)], task, 1);
    }
    refused(&[(PSEL_IO3, u32::MAX), (IFCONFIG0, 3)], READSTART, 1);
    refused(&[(PSEL_IO2, u32::MAX), (IFCONFIG0, 2 << 3)], WRITESTART, 1);
    // "The length must be a multiple of 4 bytes", from 1 to 0x3FFFF.
    refused(&[(READ_CNT, 0)], READSTART, 1);
    refused(&[(READ_CNT, 6)], READSTART, 1);
    refused(&[], WRITE_CNT, 0x4_0000);
    // "Word-aligned", and in the RAM.
    refused(&[(READ_SRC, 2)], READSTART, 1);
    refused(&[(WRITE_DST, 2)], WRITESTART, 1);
    refused(&[(ERASE_PTR, 2)], ERASESTART, 1);
    refused(&[(READ_DST, RAM + 2)], READSTART, 1);
    refused(&[(READ_DST, 0x2003_FFFC), (READ_CNT, 8)], READSTART, 1);
    refused(&[(WRITE_SRC, 0)], WRITESTART, 1);
    refused(&[(READ_SRC, 0xFF_FFFC), (READ_CNT, 8)], READSTART, 1);
    // Reserved values.
    refused(&[], ENABLE, 2);
    refused(&[], ERASE_LEN, 3);
    refused(&[], XIPOFFSET, 2);
    refused(&[], IFCONFIG0, 5);
    refused(&[], IFCONFIG0, 1 << 8);
    refused(&[], IFCONFIG1, 1);
    refused(&[], STATUS, 0);
    refused(&[], ADDRCONF, 1 << 28);
    refused(&[], IFTIMING, 1);
    refused(&[], CINSTRCONF, 0x09F);
    refused(&[], CINSTRCONF, 0xA9F);
    refused(&[], CINSTRCONF, 1 << 18 | 0x19F);
    refused(&[], CINSTRCONF, LFSTOP | 0x19F);
    // "Enable deep power-down mode (DPM) feature."
    refused(&[], IFCONFIG1, FAST | DPMEN);
    refused(&[(IFCONFIG0, DPMENABLE), (DEACTIVATE, 1)], IFCONFIG1, FAST | DPMEN);
    let enters = [(IFCONFIG0, DPMENABLE), (DPMDUR, 0), (IFCONFIG1, FAST | DPMEN)];
    refused(&enters, ERASESTART, 1);
}

/// Section 6.19.6.1: in a long frame "every write to the CINSTRCONF [...] must
/// have the LFEN field set to 1", and nothing else has the bus.
#[test]
fn a_long_frame_allows_nothing_else() {
    for (register, value) in [
        (CINSTRCONF, 0x200),
        (CINSTRCONF, 0x200 | LFEN | WREN),
        (CINSTRCONF, 0x200 | LFEN | WIPWAIT),
        (ERASESTART, 1),
        (ACTIVATE, 1),
        (PSEL_IO0, 3),
        (IFCONFIG1, FAST),
    ] {
        let mut mcu = alone(&[]);
        custom(&mut mcu, &[0x5A], LFEN);
        ready(&mut mcu);
        assert!(mcu.try_set(register, value).is_err(), "{register:#x} {value:#x}");
    }
}

/// Section 6.19.7 and 6.19.10.29: DPMEN enters and leaves the deep power-down
/// mode, with DP and DPE of table 34, and ENTER and EXIT of DPMDUR, in units of
/// "256 * 62.5 ns", are when STATUS tells and READY comes.
#[test]
fn dpmen_enters_and_leaves_deep_power_down() {
    let mut mcu = alone(&[(IFCONFIG0, DPMENABLE), (DPMDUR, 2 << 16 | 3)]);
    let ready = 1 << 3;
    for (dpmen, opcode, units, before, after) in [(DPMEN, 0xB9, 3, 0, DPM), (0, 0xAB, 2, DPM, 0)] {
        let start = mcu.cycles();
        mcu.set(IFCONFIG1, FAST | dpmen);
        assert_eq!(mcu.get(STATUS), STATUS_RESERVED | before);
        assert_eq!(frames(&mut mcu), [one(&[opcode])]);
        let passed = mcu.cycles() - start;
        assert!((units * 1024..units * 1024 + 40).contains(&passed), "{passed}");
        assert_eq!(mcu.get(STATUS), STATUS_RESERVED | ready | after);
    }
}

/// Section 6.19.7, with a memory that takes 3 µs to enter the mode and 8 µs to
/// leave it.
#[test]
fn the_memory_works_again_after_deep_power_down() {
    let (mut mcu, _) = with_flash(&[(IFCONFIG0, DPMENABLE), (DPMDUR, 1 << 16 | 1)]);
    for dpmen in [DPMEN, 0] {
        mcu.set(IFCONFIG1, FAST | dpmen);
        ready(&mut mcu);
    }
    read_start(&mut mcu, 0x80, 4);
    ready(&mut mcu);
    let expected: Vec<u8> = (0x80..0x84).map(image_byte).collect();
    assert_eq!(ram(&mcu, 4), expected);
    assert_eq!(mcu.sim.findings(), []);
}

/// The XIP region (section 4.2.3).
const XIP: u32 = 0x1200_0000;
/// What the programs wait for, their argument, and where they put their
/// results.
const GO: u32 = 0x2000_0000;
const ARGUMENT: u32 = 0x2000_0004;
const RESULTS: u32 = 0x2000_0008;

/// Calls the function at the argument, and stores what it returns.
const CALLS: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main
        .thumb_func
    main:
        ldr r4, =0x20000000
    1:  ldr r0, [r4]
        cmp r0, #0
        beq 1b
        ldr r0, [r4, #4]
        blx r0
        str r0, [r4, #8]
        b .
    "
);

/// The sum of the numbers from 1 to 10, with a constant from after the code.
const SUM: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x12000100",
    "
        .thumb_func
    sum:
        ldr r0, =0x10000
        movs r1, #10
    1:  adds r0, r1
        subs r1, #1
        bne 1b
        bx lr
    "
);

/// Eight instructions of 16 bits, and a return.
const STRAIGHT: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x12000100",
    "
        .thumb_func
    straight:
        movs r0, #1
        adds r0, #1
        adds r0, #1
        adds r0, #1
        adds r0, #1
        adds r0, #1
        adds r0, #1
        bx lr
    "
);

/// Loads a word, a halfword and a byte from the argument on.
const LOADS: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main
        .thumb_func
    main:
        ldr r4, =0x20000000
    1:  ldr r0, [r4]
        cmp r0, #0
        beq 1b
        ldr r0, [r4, #4]
        ldr r1, [r0]
        ldrh r2, [r0, #6]
        ldrb r3, [r0, #9]
        str r1, [r4, #8]
        str r2, [r4, #12]
        str r3, [r4, #16]
        b .
    "
);

/// Loads a pointer from the argument, and from 8 bytes after where it points.
const FOLLOWS: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main
        .thumb_func
    main:
        ldr r4, =0x20000000
    1:  ldr r0, [r4]
        cmp r0, #0
        beq 1b
        ldr r0, [r4, #4]
        ldr r1, [r0]
        ldr r2, [r1, #8]
        str r2, [r4, #8]
        b .
    "
);

/// The same with an instruction between the loads that takes a cycle, which a
/// NOP there does not.
const FOLLOWS_LATER: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main
        .thumb_func
    main:
        ldr r4, =0x20000000
    1:  ldr r0, [r4]
        cmp r0, #0
        beq 1b
        ldr r0, [r4, #4]
        ldr r1, [r0]
        mov r3, r0
        ldr r2, [r1, #8]
        str r2, [r4, #8]
        b .
    "
);

/// Loads two words from the argument on.
const LOADS_TWO: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main
        .thumb_func
    main:
        ldr r4, =0x20000000
    1:  ldr r0, [r4]
        cmp r0, #0
        beq 1b
        ldr r0, [r4, #4]
        ldr r1, [r0]
        ldr r2, [r0, #4]
        str r2, [r4, #8]
        b .
    "
);

/// Stores to the argument.
const STORES: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main
        .thumb_func
    main:
        ldr r4, =0x20000000
    1:  ldr r0, [r4]
        cmp r0, #0
        beq 1b
        ldr r0, [r4, #4]
        str r0, [r0]
        b .
    "
);

/// READOC of READ4IO.
const QUAD: (u32, u32) = (IFCONFIG0, 4);

/// A chip that runs `program`, which waits for `GO`, with an activated QSPI
/// whose memory has `image`.
fn waiting(program: &[u8], settings: &[(u32, u32)], image: &[u8]) -> Standalone {
    let mut mcu = chip();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    skip(&mut mcu, 100);
    flash_start(&mut mcu, settings, image);
    mcu
}

/// Have the program go on with `argument`.
fn go(mcu: &mut Standalone, argument: u32) {
    program(mcu, ARGUMENT, argument);
    program(mcu, GO, 1);
}

/// The image of a memory with `program` where it is in the XIP region.
fn image_of(program: &[u8]) -> Vec<u8> {
    let mut image = vec![0xFF; 0x2000];
    for segment in elf_parse(program, EM_ARM).unwrap() {
        let start = (segment.addr - XIP) as usize;
        image[start..start + segment.data.len()].copy_from_slice(&segment.data);
    }
    image
}

/// Run for 50 µs.
fn run(mut mcu: Standalone, argument: u32) -> (Standalone, Result<Stop, Fault>) {
    go(&mut mcu, argument);
    let end = mcu.now() + Time::from_us(50);
    let stop = mcu.advance_to(end);
    (mcu, stop)
}

/// Section 6.19.5: "the CPU can execute code from the external flash by
/// accessing the XIP memory region", whose start "will map to the address
/// XIPOFFSET".
#[test]
fn the_cpu_executes_from_the_memory() {
    for offset in [0, 0x1000] {
        for readoc in 0..5 {
            let mut image = vec![0xFF; offset as usize];
            image.extend(image_of(SUM));
            let settings = [(IFCONFIG0, readoc), (IFCONFIG1, FAST), (XIPOFFSET, offset)];
            let (mcu, stop) = run(waiting(CALLS, &settings, &image), XIP + 0x101);
            assert!(stop.is_ok(), "{stop:?}");
            assert_eq!(word(&mcu, RESULTS), 0x1_0037, "{offset:#x} {readoc}");
            assert_eq!(mcu.sim.findings(), []);
        }
    }
}

/// Section 6.19.5, for data of each size.
#[test]
fn the_cpu_loads_from_the_memory() {
    let image: Vec<u8> = (0..0x1000).map(image_byte).collect();
    let (mcu, stop) = run(waiting(LOADS, &[QUAD], &image), XIP + 0x204);
    assert!(stop.is_ok(), "{stop:?}");
    let byte = |address| u32::from(image_byte(address));
    let half = |address| byte(address) | byte(address + 1) << 8;
    let expected = [half(0x204) | half(0x206) << 16, half(0x20A), byte(0x20D)];
    assert_eq!([0, 4, 8].map(|n| word(&mcu, RESULTS + n)), expected);
}

/// Section 6.19.11.1: the "XIP fetch frequency for 16 bit instructions" is
/// 8 MHz, the four periods of SCK of their data on four lines at 32 MHz. That
/// leaves no time for the opcode, the address or a rise of CSN.
#[test]
fn consecutive_instructions_come_in_one_read() {
    let mut mcu = waiting(CALLS, &[QUAD, (IFCONFIG1, FAST)], &image_of(STRAIGHT));
    go(&mut mcu, XIP + 0x101);
    let start = mcu.cycles();
    let (mut csn, mut sck) = (String::new(), String::new());
    for cycle in start..start + 400 {
        mcu.advance_to(mcu.time_of_cycle(cycle)).unwrap();
        for (pad, levels) in [(CSN, &mut csn), (SCK, &mut sck)] {
            levels.push(if level(&mcu, pad) == Level::High { '1' } else { '0' });
        }
    }
    assert_eq!(word(&mcu, RESULTS), 7);
    let selected = csn.trim_start_matches('1');
    assert!(!selected.contains('1'));
    // The opcode on one line, the address and the dummy bits, and the data.
    assert_eq!(sck.matches("01").count(), 8 + 6 + 6 + 8 * 4);
    // Then another use of the QSPI ends it.
    mcu.set(PSEL_IO0, 20);
    assert_eq!(level(&mcu, CSN), Level::High);
}

/// Section 6.19.5: "the XIP memory region is read-only, writing to it will
/// result in a bus error."
#[test]
fn a_write_to_the_xip_region_is_a_bus_error() {
    let (_, stop) = run(waiting(STORES, &[QUAD], &[]), XIP + 0x10);
    let stopped = format!("{stop:?}");
    assert!(stopped.contains("BadDataAddress"), "{stopped}");
}

/// 4413_679 v1.4 section 3.38, erratum 215: "CPU halts" if firmware uses the
/// XIP region and then accesses "any QSPI register with an offset above 0x600",
/// but for an ACTIVATE and its READY in between.
#[test]
fn a_register_above_0x600_after_an_access_to_the_xip_region_is_a_fault() {
    let used = || {
        let (mut mcu, stop) = run(waiting(LOADS, &[QUAD], &[]), XIP);
        assert!(stop.is_ok());
        mcu.set(READY, 0);
        mcu
    };
    for register in [STATUS, ADDRCONF, CINSTRCONF, CINSTRDAT0, IFTIMING] {
        assert!(used().try_get(register).is_err(), "{register:#x}");
    }
    assert!(used().try_set(CINSTRCONF, 0x19F).is_err());
    let mut mcu = used();
    let conf = mcu.get(IFCONFIG1);
    mcu.set(IFCONFIG1, conf);
    done(&mut mcu, ACTIVATE);
    assert_eq!(mcu.get(STATUS), 1 << 3 | STATUS_RESERVED);
}

/// 4413_679 v1.4 section 3.39, erratum 216: the data is incorrect if code in
/// the internal flash "performs two consecutive LDR instructions from XIP
/// addresses where the result of the first LDR instruction is used as the
/// address of the second LDR".
#[test]
fn following_a_pointer_in_the_xip_region_at_once_is_a_fault() {
    // At 0x100 is a pointer to 0x1800, and at 0x200 one to 0x1F8, with an
    // offset of 8 to what lies next to it.
    let mut image: Vec<u8> = (0..0x2000).map(image_byte).collect();
    image[0x100..0x104].copy_from_slice(&(XIP + 0x1800).to_le_bytes());
    image[0x200..0x204].copy_from_slice(&(XIP + 0x1F8).to_le_bytes());
    let run = |program, argument| run(waiting(program, &[QUAD], &image), argument);
    let (_, stop) = run(FOLLOWS, XIP + 0x100);
    assert!(stop.is_err());
    let (mcu, stop) = run(FOLLOWS_LATER, XIP + 0x100);
    assert!(stop.is_ok(), "{stop:?}");
    let expected = [0x1808, 0x1809, 0x180A, 0x180B].map(image_byte);
    assert_eq!(word(&mcu, RESULTS), u32::from_le_bytes(expected));
    // Two words of a structure, the first of which points near it.
    let (_, stop) = run(LOADS_TWO, XIP + 0x200);
    assert!(stop.is_ok(), "{stop:?}");
}

/// What the document does not define of the XIP region.
#[test]
fn a_read_in_the_xip_region_needs_a_qspi_that_is_ready() {
    let refused = |settings: &[(u32, u32)], argument| {
        let mut mcu = waiting(LOADS, &[QUAD], &[]);
        for &(register, value) in settings {
            mcu.set(register, value);
        }
        assert!(run(mcu, argument).1.is_err(), "{settings:x?}");
    };
    refused(&[(DEACTIVATE, 1)], XIP);
    refused(&[(ENABLE, 0)], XIP);
    refused(&[(PSEL_IO3, u32::MAX)], XIP);
    refused(&[(ERASESTART, 1)], XIP);
    refused(&[(CINSTRCONF, 0x15A | LFEN)], XIP);
    refused(&[], XIP + 0x100_0000);
    refused(&[(XIPOFFSET, 0xFF_FFFC)], XIP + 4);
}
