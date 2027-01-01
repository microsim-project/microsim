//! A debugger on SWIO, as `microsim_devices::swio` has it, that has the core of
//! a CH32V003 do things.
//!
//! "DM" is the QingKeV2 Debug Manual V1.0.

use microsim_ch32::ch32v003::{Config, Param, Standalone, device};
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_devices::swio::{Error, Probe, register};
use microsim_loader::{EM_RISCV, Segment, elf_parse};

use super::third_party::chip;

const RAM: u32 = 0x2000_0000;
const PAGE: usize = 64;
/// c.ebreak.
const C_EBREAK: u16 = 0x9002;

/// Run `script` with a probe on the chip's SWIO.
#[track_caller]
fn run<F, T>(mcu: &mut Standalone, script: impl FnOnce(Probe) -> F) -> T
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let (swio, rails) = (mcu.pad("PD1").unwrap(), mcu.rails);
    let mut debugger = mcu.sim.component_build("debugger", None).on(rails);
    let probe = Probe::new(&mut debugger, swio);
    let task = debugger.spawn(|_| script(probe));
    let end = mcu.now() + Time::from_ms(500);
    while !mcu.sim.is_finished(&task) {
        assert!(mcu.now() < end, "the debugger takes too long");
        let until = mcu.now() + Time::from_us(100);
        mcu.run_until(until).unwrap();
    }
    mcu.sim.result_take(&task).expect("it is finished")
}

/// A chip that has run ch32fun's blink for a while, without delays at start-up.
fn blinking() -> Standalone {
    let mut mcu = chip("ch32fun-blink");
    mcu.run_until(Time::from_ms(10)).unwrap();
    mcu
}

/// The flash as ch32fun's blink has it, up to a whole page.
fn blink() -> Vec<u8> {
    let path = format!("{}/tests/third_party/ch32fun-blink.elf", env!("CARGO_MANIFEST_DIR"));
    let mut image = Vec::new();
    for segment in elf_parse(&std::fs::read(path).unwrap(), EM_RISCV).unwrap() {
        let start = segment.addr as usize & 0xFFFF;
        image.resize(image.len().max(start + segment.data.len()), 0xFF);
        image[start..start + segment.data.len()].copy_from_slice(&segment.data);
    }
    image.resize(image.len().next_multiple_of(PAGE), 0xFF);
    image
}

/// How often the pad PC0 changes in the next 600 ms. Blink toggles it every
/// 250 ms.
fn toggles(mcu: &mut Standalone) -> usize {
    let start = mcu.now();
    mcu.run_until(start + Time::from_ms(600)).unwrap();
    let history = mcu.nets().history(mcu.pad("PC0").unwrap());
    let is_toggle = |change: &&(Time, Level)| change.0 > start + Time::from_ms(50);
    history.iter().filter(is_toggle).count()
}

/// DM tables 3-15, 3-16 and 3-20 to 3-25.
#[test]
fn the_probe_halts_the_core_and_reaches_registers_and_memory() {
    let mut mcu = blinking();
    run(&mut mcu, |probe| async move {
        assert!(probe.attach().await);
        assert_eq!(probe.is_halted().await, Ok(false));
        probe.halt().await?;
        assert_eq!(probe.is_halted().await, Ok(true));
        let x8 = probe.register_read(register::X0 + 8).await?;
        let x15 = probe.register_read(register::X0 + 15).await?;
        probe.register_write(register::X0 + 15, 0x1234_5678).await?;
        probe.word_write(RAM + 0x700, 0x0BAD_CAFE).await?;
        assert_eq!(probe.word_read(RAM + 0x700).await, Ok(0x0BAD_CAFE));
        // Those keep what they had.
        assert_eq!(probe.register_read(register::X0 + 8).await, Ok(x8));
        assert_eq!(probe.register_read(register::X0 + 15).await, Ok(0x1234_5678));
        probe.register_write(register::X0 + 15, x15).await
    })
    .unwrap();
    assert!(mcu.cpu.halted());
    assert_eq!(mcu.read(RAM + 0x700, Size::Word), Ok(0x0BAD_CAFE));
    assert_eq!(toggles(&mut mcu), 0);
    run(&mut mcu, |probe| async move { probe.resume().await }).unwrap();
    assert!(toggles(&mut mcu) >= 2);
}

/// DM tables 3-17, 3-18 and 3-12, where the cause 5 is a reset.
#[test]
fn the_probe_resets_the_chip_and_halts_it_at_its_first_instruction() {
    let mut mcu = blinking();
    let (dpc, dcsr) = run(&mut mcu, |probe| async move {
        assert!(probe.attach().await);
        probe.reset_halted().await.unwrap();
        let dpc = probe.register_read(register::DPC).await.unwrap();
        (dpc, probe.register_read(register::DCSR).await.unwrap())
    });
    assert_eq!((dpc, dcsr >> 6 & 7), (0, 5));
    run(&mut mcu, |probe| async move { probe.reset().await }).unwrap();
    assert!(toggles(&mut mcu) >= 2);
}

/// DM tables 3-12 and 3-26.
#[test]
fn the_probe_steps_the_core_with_dcsr() {
    let mut mcu = blinking();
    let steps = run(&mut mcu, |probe| async move {
        assert!(probe.attach().await);
        probe.reset_halted().await?;
        probe.register_write(register::DCSR, 1 << 2).await?;
        let mut steps = Vec::new();
        for _ in 0..3 {
            probe.resume().await?;
            assert_eq!(probe.is_halted().await, Ok(true));
            steps.push(probe.register_read(register::DPC).await?);
        }
        Ok::<_, Error>(steps)
    })
    .unwrap();
    // The first instruction is the jump out of the vector table.
    assert!(steps[0] >= 0x9C && steps[0] < 0x1000, "{steps:x?}");
    assert!(steps[1] != steps[0] && steps[2] != steps[1], "{steps:x?}");
}

/// DM table 3-7.
#[test]
fn the_probe_gives_the_error_of_a_command_and_goes_on() {
    let mut mcu = blinking();
    run(&mut mcu, |probe| async move {
        assert!(probe.attach().await);
        assert_eq!(probe.register_read(register::X0).await, Err(Error::Command(4)));
        probe.halt().await?;
        // A misaligned address.
        assert_eq!(probe.word_read(RAM + 1).await, Err(Error::Command(3)));
        assert_eq!(probe.register_read(register::X0).await, Ok(0));
        // c.nop and c.ebreak.
        probe.program_run(&[u32::from(C_EBREAK) << 16 | 1]).await
    })
    .unwrap();
}

/// What ch32fun's minichlink has the programmer write to the debug module, in
/// its functions for a CH32V003, by minichlink.c of the commit cf6a465f. Left
/// out is what it finds the kind of chip with.
struct Minichlink {
    probe: Probe,
    sequence: Sequence,
    /// The address that the sequence goes on with.
    next: u32,
}

/// What is in the program buffer.
#[derive(Clone, Copy, PartialEq)]
enum Sequence {
    None,
    /// Whether the address goes on to the next word.
    Read(bool),
    /// Whether the words are for the flash.
    Write(bool),
}

const DATA0: u8 = 0x04;
const DATA1: u8 = 0x05;
const DMCONTROL: u8 = 0x10;
const ABSTRACTCS: u8 = 0x16;
const COMMAND: u8 = 0x17;
const ABSTRACTAUTO: u8 = 0x18;
const PROGBUF0: u8 = 0x20;

const FLASH_KEYR: u32 = 0x4002_2004;
const FLASH_OBKEYR: u32 = 0x4002_2008;
const FLASH_STATR: u32 = 0x4002_200C;
const FLASH_CTLR: u32 = 0x4002_2010;
const FLASH_ADDR: u32 = 0x4002_2014;
const FLASH_MODEKEYR: u32 = 0x4002_2024;

const STRT: u32 = 1 << 6;
const PAGE_PG: u32 = 1 << 16;
const PAGE_ER: u32 = 1 << 17;
const BUF_RST: u32 = 1 << 19;

impl Minichlink {
    fn new(probe: Probe) -> Minichlink {
        Minichlink { probe, sequence: Sequence::None, next: 0 }
    }

    async fn program_set(&self, first: u8, words: &[u32]) {
        for (register, &word) in (PROGBUF0 + first..).zip(words) {
            self.probe.write(register, word).await;
        }
    }

    /// `DefaultWaitForDoneOp`.
    async fn done(&self) {
        for _ in 0..100 {
            let abstractcs = self.probe.read(ABSTRACTCS).await.unwrap();
            if abstractcs & 1 << 12 == 0 {
                assert_eq!(abstractcs & 0x700, 0);
                return;
            }
        }
        panic!("the command does not end");
    }

    /// `StaticUpdatePROGBUFRegs`.
    async fn registers_set(&self) {
        self.probe.write(ABSTRACTAUTO, 0).await;
        let values = [0xE000_00F4, 0xE000_00F8, FLASH_STATR, 0x0005_0000];
        for (command, value) in (0x0023_100A..).zip(values) {
            self.probe.write(DATA0, value).await;
            self.probe.write(COMMAND, command).await;
        }
    }

    /// `DefaultWriteWord`. In the flash it loads the page buffer after each
    /// word, and waits for that in a loop.
    async fn word_write(&mut self, address: u32, value: u32) {
        let to_flash = address >> 24 == 0x08;
        if self.sequence == Sequence::Write(to_flash) {
            if address != self.next {
                self.probe.write(DATA1, address).await;
            }
            self.probe.write(DATA0, value).await;
        } else {
            let is_new = !matches!(self.sequence, Sequence::Write(_));
            if is_new {
                self.probe.write(ABSTRACTAUTO, 0).await;
                if self.sequence == Sequence::None {
                    self.registers_set().await;
                }
                self.program_set(0, &[0x4184_4100, 0x0491_C080]).await;
            }
            let end: &[u32] = if to_flash {
                &[0x0001_C184, 0x4200_C254, 0xFC75_8805, 0x9002_9002]
            } else {
                &[0x9002_C184]
            };
            self.program_set(2, end).await;
            self.probe.write(DATA1, address).await;
            self.probe.write(DATA0, value).await;
            if is_new {
                self.probe.write(COMMAND, 0x0024_0000).await;
                self.probe.write(ABSTRACTAUTO, 1).await;
            }
            self.sequence = Sequence::Write(to_flash);
        }
        if to_flash {
            self.done().await;
        }
        self.next = address + 4;
    }

    /// `DefaultReadWord`.
    async fn word_read(&mut self, address: u32) -> u32 {
        let goes_on = ![FLASH_STATR, FLASH_CTLR].contains(&address);
        if self.sequence != Sequence::Read(goes_on) || address != self.next {
            if !matches!(self.sequence, Sequence::Read(_)) || !goes_on {
                if !matches!(self.sequence, Sequence::Write(_)) {
                    self.registers_set().await;
                }
                self.probe.write(ABSTRACTAUTO, 0).await;
                let add = if goes_on { 0xC104_0411 } else { 0xC104_0001 };
                self.program_set(0, &[0x4004_4180, add, 0x9002_C180]).await;
                self.probe.write(ABSTRACTAUTO, 1).await;
                self.sequence = Sequence::Read(goes_on);
            }
            self.probe.write(DATA1, address).await;
            self.probe.write(COMMAND, 0x0024_0000).await;
            self.done().await;
        }
        // A program that stays at its address stays for the reads after it too,
        // each of which then sets the address.
        let has_gone_on = self.sequence == Sequence::Read(true);
        self.next = if has_gone_on { address + 4 } else { address };
        self.probe.read(DATA0).await.unwrap()
    }

    /// `DefaultWaitForFlash`.
    async fn flash_wait(&mut self) {
        loop {
            let statr = self.word_read(FLASH_STATR).await;
            if statr & 3 == 0 {
                assert_eq!(statr & 1 << 4, 0, "the flash is protected");
                return;
            }
        }
    }

    /// `InternalUnlockFlash`.
    async fn flash_unlock(&mut self) {
        assert_eq!(self.word_read(FLASH_CTLR).await & 0x8080, 0x8080);
        for register in [FLASH_KEYR, FLASH_OBKEYR, FLASH_MODEKEYR] {
            self.word_write(register, 0x4567_0123).await;
            self.word_write(register, 0xCDEF_89AB).await;
        }
        assert_eq!(self.word_read(FLASH_CTLR).await & 0x8080, 0);
    }

    /// `DefaultErase` and the part of `DefaultWriteBinaryBlob` for a whole
    /// page.
    async fn page_write(&mut self, address: u32, page: &[u8]) {
        self.word_write(FLASH_CTLR, PAGE_ER).await;
        self.word_write(FLASH_ADDR, address).await;
        self.word_write(FLASH_CTLR, STRT | PAGE_ER).await;
        self.flash_wait().await;
        self.word_write(FLASH_CTLR, PAGE_PG).await;
        self.word_write(FLASH_CTLR, BUF_RST | PAGE_PG).await;
        self.flash_wait().await;
        for (to, word) in (address..).step_by(4).zip(page.chunks(4)) {
            self.word_write(to, u32::from_le_bytes(word.try_into().unwrap())).await;
        }
        self.word_write(FLASH_ADDR, address).await;
        self.word_write(FLASH_CTLR, PAGE_PG | STRT).await;
        self.flash_wait().await;
    }

    /// Set the interface up and halt the core, as `DefaultSetupInterface` does,
    /// and clear old errors.
    async fn halt(&self) {
        // As the function to unbrick a chip does.
        while !self.probe.attach().await {}
        for _ in 0..3 {
            self.probe.write(DMCONTROL, 0x8000_0001).await;
        }
        while !self.probe.is_halted().await.unwrap() {}
        self.probe.write(ABSTRACTCS, 0x0800_0700).await;
    }

    /// `DefaultHaltMode` to reboot.
    async fn reboot(&self) {
        for value in [0x8000_0001, 0x8000_0001, 0x8000_0003, 0x4000_0001] {
            self.probe.write(DMCONTROL, value).await;
        }
    }
}

/// Program ch32fun's blink as minichlink does, and read it back.
#[track_caller]
fn blink_program(mcu: &mut Standalone) {
    let image = blink();
    let expected = image.clone();
    let read = run(mcu, |probe| async move {
        let mut programmer = Minichlink::new(probe);
        programmer.halt().await;
        programmer.flash_unlock().await;
        for (address, page) in (0x0800_0000..).step_by(PAGE).zip(image.chunks(PAGE)) {
            programmer.page_write(address, page).await;
        }
        let mut read = Vec::new();
        for address in (0x0800_0000..).step_by(4).take(image.len() / 4) {
            read.extend(programmer.word_read(address).await.to_le_bytes());
        }
        programmer.reboot().await;
        read
    });
    assert!(read == expected, "the flash has something else");
}

#[test]
fn minichlinks_sequence_replaces_the_program_in_the_flash() {
    let mut mcu = Standalone::new(Config::new(device()).params(Param::Typical)).unwrap();
    // c.nop, and a jump back to it.
    let data = 0xBFFD_0001_u32.to_le_bytes().to_vec();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    mcu.run_until(Time::from_ms(5)).unwrap();
    blink_program(&mut mcu);
    assert!(toggles(&mut mcu) >= 2);
}

/// An erased flash has no instruction to run, so the debugger has to halt the
/// core before its first one: in the reset at power-on.
#[test]
fn minichlinks_sequence_programs_a_chip_with_an_erased_flash() {
    let mut mcu = Standalone::new(Config::new(device()).params(Param::Typical)).unwrap();
    blink_program(&mut mcu);
    assert!(toggles(&mut mcu) >= 2);
}
