//! The chip through its bus: its memories, the peripherals that have models
//! and those that do not, its clock and its power-on reset.
//!
//! Programs start at 0x8000, where reset goes, without a vector table.

use microsim_asm::stm8_asm;
use microsim_core::chip::{BuildError, Core, DomainId};
use microsim_core::param::Param;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, FindingKind, Lines, PeripheralFault};
use microsim_desc::Limits;
use microsim_loader::{Segment, ihex_parse};

use super::{Config, Mcu, RESET_HZ, Standalone};
use crate::description::Description;
use crate::flag::I0;
use crate::halt::tests::{in_chip, in_u1, named, of_u1};
use crate::shared::Shared;
use crate::{Error, Sleep, stm8s, stm8s003, stm8s103, stm8s105, stm8s207};

/// The most cycles a test program runs.
const MAX_CYCLES: u64 = 10_000;

/// `device` with `hex` loaded, running its first instruction at power-on.
fn chip_of(device: &'static Description, hex: &str) -> Standalone {
    let config = Config::new(device).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    mcu
}

/// An STM8S103F3 with `hex` loaded, running its first instruction at
/// power-on.
fn chip(hex: &str) -> Standalone {
    chip_of(stm8s103::device(), hex)
}

/// The fault that the program `hex` stops with.
fn fault(hex: &str) -> ComponentFault {
    of_u1(chip(hex).run(MAX_CYCLES).unwrap_err())
}

// ---- memories ----

/// DS6120 rev 15 section 6.1: 1 Kbyte of RAM from 0x0000, flash from 0x8000.
#[test]
fn firmware_runs_from_flash_and_keeps_its_data_in_ram() {
    let mut mcu = chip(stm8_asm!("ld a, #0x42\n ld 0x0000, a\n ld 0x03FF, a\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x0000), mcu.mem.peek(0x03FF)), (Some(0x42), Some(0x42)));
    assert_eq!(mcu.mem.peek(0x0400), None);
}

/// DS6120 rev 15 table 9: SP is 0x03FF after reset, the top of RAM.
#[test]
fn the_stack_starts_at_the_top_of_ram() {
    let mut mcu = chip(stm8_asm!("ld a, #0x42\n push a\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x03FF), Some(0x42));
    assert_eq!(mcu.cpu.cpu.registers().sp, 0x03FE);
}

#[test]
fn an_address_that_nothing_has_faults() {
    assert_eq!(
        fault(stm8_asm!("ld a, 0x0400\n jra .")),
        ComponentFault::BadDataAddress { addr: 0x0400 }
    );
    assert_eq!(
        fault(stm8_asm!("jpf 0x00A000")),
        ComponentFault::BadProgramAddress { word_addr: 0xA000 }
    );
}

/// SRAM powers up holding no known value.
#[test]
fn a_read_of_ram_that_nothing_has_written_is_a_finding() {
    let hex = stm8_asm!("ld a, 0x0100\n ld 0x0000, a\n jra .");
    let ComponentFault::Finding { kind, by, .. } = fault(hex) else { panic!("not a finding") };
    assert_eq!((kind, by), (FindingKind::UnwrittenMemory, "the STM8 core"));
    let mut mcu = chip(hex);
    mcu.sim.allow(FindingKind::UnwrittenMemory);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
}

#[test]
fn running_code_from_ram_that_nothing_has_written_faults() {
    assert_eq!(
        fault(stm8_asm!("jp 0x0100")),
        ComponentFault::Undefined { what: "an instruction fetched from RAM nothing has written" }
    );
}

/// DS6120 rev 15 section 6.1: 640 bytes of data EEPROM from 0x4000. An
/// image puts data there, as a programmer does.
#[test]
fn the_eeprom_holds_what_the_image_puts_there() {
    let mut mcu = chip(stm8_asm!("ld a, 0x427F\n ld 0x0000, a\n jra ."));
    mcu.load(&[Segment { addr: 0x427F, data: vec![0x5A] }]).unwrap();
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x5A));
    let out = mcu.load(&[Segment { addr: 0x427F, data: vec![0, 0] }]);
    assert!(out.is_err(), "a segment past the EEPROM's end");
}

/// RM0016 rev 14 sections 4.6.2 and 4.6.4: erasing writes 0x00.
#[test]
fn erased_flash_reads_as_0x00() {
    let mut mcu = chip(stm8_asm!("ld a, 0x9FFF\n ld 0x0000, a\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x00));
}

/// Firmware that copies the 12 bytes of the STM8S103's unique ID, at
/// 0x4865, to RAM from 0x0000 on.
const COPY_S103_ID: &str = stm8_asm!(
    "
        clrw x
    copy:
        ld a, (0x4865, x)
        ld (0x0000, x), a
        incw x
        cpw x, #12
        jrne copy
        jra .
    "
);

/// The same for the STM8S105's, at 0x48CD.
const COPY_S105_ID: &str = stm8_asm!(
    "
        clrw x
    copy:
        ld a, (0x48CD, x)
        ld (0x0000, x), a
        incw x
        cpw x, #12
        jrne copy
        jra .
    "
);

/// The unique ID as firmware copied it into RAM.
fn copied_id(mcu: &mut Standalone) -> Vec<u8> {
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    (0..12).map(|addr| mcu.mem.peek(addr).unwrap()).collect()
}

/// DS6120 rev 15 section 6.1 and table 15: the STM8S103's 96-bit unique ID
/// at 0x4865, U_ID\[7:0\] first, and DS5855 rev 16 table 14 the STM8S105's
/// at 0x48CD. Firmware reads it "in single bytes".
#[test]
fn firmware_reads_the_unique_id_that_the_test_chose() {
    let id: Vec<u8> = (1..=12).collect();
    for (device, program) in
        [(stm8s103::device(), COPY_S103_ID), (stm8s105::device(), COPY_S105_ID)]
    {
        let config =
            Config::new(device).params(Param::Typical).skip_start_up().unique_id(&id).unwrap();
        let mut mcu = Standalone::new(config).unwrap();
        mcu.load(&ihex_parse(program).unwrap()).unwrap();
        assert_eq!(copied_id(&mut mcu), id, "{}", device.name);
    }
}

/// DS5855 rev 16 table 14: the X and Y co-ordinates on the wafer, the
/// wafer's number in U_ID\[39:32\] and the lot's above. Without a choice
/// every chip has the same.
#[test]
fn without_a_choice_the_unique_id_is_the_same_in_every_run() {
    let mut mcu = chip_of(stm8s105::device(), COPY_S105_ID);
    let id = copied_id(&mut mcu);
    assert_eq!(id[..5], [1, 0, 1, 0, 1]);
    assert_eq!(&id[5..], b"SIM0000");
}

/// DS6120 rev 15 section 9: "The 96 bits of the identifier can never be
/// altered by the user". What a write does is not given, so it faults, and
/// a debugger cannot write it either.
#[test]
fn writing_the_unique_id_faults() {
    let what = "a write of the unique ID";
    let mut mcu = chip(stm8_asm!("ld a, #1\n ld 0x4865, a\n jra ."));
    assert_eq!(mcu.mem.peek(0x4865), Some(1));
    assert_eq!(mcu.write(0x4865, Size::Byte, 7), Err(in_u1(ComponentFault::Unmodelled { what })));
    assert_eq!(of_u1(mcu.run(MAX_CYCLES).unwrap_err()), ComponentFault::Unmodelled { what });
}

/// DS7147 rev 10 figure 6 gives the STM8S003 no unique ID, so there is no
/// memory at 0x4865 and a test cannot choose one. One of another length is
/// refused too.
#[test]
fn a_unique_id_the_part_cannot_have_is_refused() {
    let mut s003 = chip_of(stm8s003::device(), stm8_asm!("ld a, 0x4865\n jra ."));
    let fault = ComponentFault::BadDataAddress { addr: 0x4865 };
    assert_eq!(s003.run(MAX_CYCLES), Err(in_chip(stm8s003::PART, fault)));
    let why = Config::new(stm8s003::device()).unique_id(&[0; 12]).unwrap_err();
    assert_eq!(why.to_string(), format!("the {} has no unique ID", stm8s003::device().name));
    let why = Config::new(stm8s103::device()).unique_id(&[0; 16]).unwrap_err();
    assert_eq!(
        why.to_string(),
        format!("the unique ID of the {} has 12 bytes, not 16", stm8s103::PART)
    );
}

/// DS5855 rev 16 table 6: the STM8S105 has 2 Kbytes of RAM from 0x0000.
/// Section 6.1: "The top of the stack is at the RAM end address".
///
/// Not settled: DS5855 table 9 gives SPH 0x03 after reset, which would put
/// the stack in the middle of RAM. RM0016 rev 14 section 3.1.2 and PM0044 rev
/// 3 section 3 have it start at the RAM end address.
#[test]
fn the_stm8s105s_stack_starts_at_the_top_of_its_2_kbytes_of_ram() {
    let mut mcu = chip_of(stm8s105::device(), stm8_asm!("ld a, #0x42\n push a\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x07FF), Some(0x42));
    assert_eq!(mcu.cpu.cpu.registers().sp, 0x07FE);
    assert_eq!(mcu.mem.peek(0x0800), None);
}

/// DS6120 rev 15 table 11: the option bytes from 0x4800, as shipped. The
/// firmware copies them to RAM.
#[test]
fn the_option_bytes_read_as_shipped() {
    let mut mcu = chip(stm8_asm!(
        "
        clrw x
    copy:
        ld a, (0x4800, x)
        ld (0x0000, x), a
        incw x
        cpw x, #11
        jrne copy
        jra .
        "
    ));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    let copied: Vec<_> = (0..11).map(|addr| mcu.mem.peek(addr).unwrap()).collect();
    let shipped = [0x00, 0x00, 0xFF, 0x00, 0xFF, 0x00, 0xFF, 0x00, 0xFF, 0x00, 0xFF];
    assert_eq!(copied, shipped);
}

/// DS5839 rev 13 table 12: the STM8S207's OPT7, of the flash wait state, and
/// OPTBL, of the bootloader, with their complements, as shipped.
#[test]
fn the_stm8s207s_wait_state_and_bootloader_option_bytes_read_as_shipped() {
    let mut mcu = chip_of(
        stm8s207::device(),
        stm8_asm!(
            "
            ldw x, 0x480D
            ldw 0x0000, x
            ldw x, 0x487E
            ldw 0x0002, x
            jra .
            "
        ),
    );
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    let copied: Vec<_> = (0..4).map(|addr| mcu.mem.peek(addr).unwrap()).collect();
    assert_eq!(copied, [0x00, 0xFF, 0x00, 0xFF]);
}

/// DS5855 rev 16 table 11: the STM8S105's option bytes from 0x480F to 0x487D
/// are reserved, and a read or a write of one faults.
#[test]
fn a_reserved_option_byte_faults_when_touched() {
    for program in [stm8_asm!("ld a, 0x480F\n jra ."), stm8_asm!("mov 0x487D, #0x00\n jra .")] {
        let mut mcu = chip_of(stm8s105::device(), program);
        let what = "an access to a reserved option byte";
        let fault = ComponentFault::Unmodelled { what };
        assert_eq!(mcu.run(MAX_CYCLES), Err(in_chip(stm8s105::PART, fault)));
    }
}

/// DS5855 rev 16 figure 7: the STM8S105's boot ROM at 0x6000.
#[test]
fn the_stm8s105s_boot_rom_faults_when_touched() {
    let mut mcu = chip_of(stm8s105::device(), stm8_asm!("ld a, 0x6000\n jra ."));
    let fault = ComponentFault::Unmodelled { what: "access to the boot ROM" };
    assert_eq!(mcu.run(MAX_CYCLES), Err(in_chip(stm8s105::PART, fault)));
}

/// DS5855 rev 16 table 9: DM_CR1 at 0x7F96, which has no model, and table
/// 8: no UART1.
#[test]
fn the_stm8s105s_dm_faults_naming_its_register_and_it_has_no_uart1() {
    let mut mcu = chip_of(stm8s105::device(), stm8_asm!("ld a, 0x7F96\n jra ."));
    let no_model =
        named("DM", PeripheralFault::NoModel { register: Some("CR1".into()), offset: 0x06 });
    assert_eq!(mcu.run(MAX_CYCLES), Err(in_chip(stm8s105::PART, no_model)));
    let mut mcu = chip_of(stm8s105::device(), stm8_asm!("ld a, 0x5230\n jra ."));
    let fault = ComponentFault::BadDataAddress { addr: 0x5230 };
    assert_eq!(mcu.run(MAX_CYCLES), Err(in_chip(stm8s105::PART, fault)));
}

/// DS5839 rev 13 table 10: SP is 0x17FF after reset, the end of the 6 Kbytes
/// of RAM of figure 8.
#[test]
fn the_stm8s207s_stack_starts_at_the_top_of_its_6_kbytes_of_ram() {
    let mut mcu = chip_of(stm8s207::device(), stm8_asm!("ld a, #0x42\n push a\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x17FF), Some(0x42));
    assert_eq!(mcu.cpu.cpu.registers().sp, 0x17FE);
    assert_eq!(mcu.mem.peek(0x1800), None);
}

/// DS5839 rev 13 table 7: the STM8S207RB's 128 Kbytes of program memory run
/// from 0x8000 to 0x27FFF, which LDF reaches. PM0044 rev 3 section 7.4, LDF.
#[test]
fn the_stm8s207rbs_flash_runs_to_0x27fff() {
    let mut mcu = chip_of(stm8s207::device(), stm8_asm!("ldf a, 0x027FFF\n ld 0x0000, a\n jra ."));
    mcu.load(&[Segment { addr: 0x27FFF, data: vec![0x5A] }]).unwrap();
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x5A));
    assert_eq!(mcu.mem.peek(0x28000), None);
}

/// DS5839 rev 13 table 10: DM_CR1 at 0x7F96, which has no model, and table
/// 9: no I2C_PECR, which rev 11 removed (table 58).
#[test]
fn the_stm8s207s_dm_faults_naming_its_register_and_it_has_no_i2c_pecr() {
    let mut mcu = chip_of(stm8s207::device(), stm8_asm!("ld a, 0x7F96\n jra ."));
    let no_model =
        named("DM", PeripheralFault::NoModel { register: Some("CR1".into()), offset: 0x06 });
    assert_eq!(mcu.run(MAX_CYCLES), Err(in_chip(stm8s207::PART, no_model)));
    let mut mcu = chip_of(stm8s207::device(), stm8_asm!("ld a, 0x521E\n jra ."));
    let fault = ComponentFault::BadDataAddress { addr: 0x521E };
    assert_eq!(mcu.run(MAX_CYCLES), Err(in_chip(stm8s207::PART, fault)));
}

/// PM0044 rev 3 section 4.2: the most significant byte of a word is at the
/// lower address.
#[test]
fn a_debugger_reads_words_most_significant_byte_first() {
    let mut mcu = chip(stm8_asm!("ld a, #0x12\n jra ."));
    assert_eq!(mcu.read(0x8000, Size::Half), Ok(0xA612));
    mcu.write(0x0010, Size::Half, 0x3456).unwrap();
    assert_eq!((mcu.mem.peek(0x0010), mcu.mem.peek(0x0011)), (Some(0x34), Some(0x56)));
}

// ---- peripherals ----

/// DS6120 rev 15 table 9: DM_CR1 at 0x7F96, 6 after the DM's base.
#[test]
fn a_peripheral_without_a_model_faults_naming_its_register() {
    assert_eq!(
        fault(stm8_asm!("ld a, 0x7F96\n jra .")),
        named("DM", PeripheralFault::NoModel { register: Some("CR1".into()), offset: 0x06 })
    );
}

/// RM0016 rev 14 section 1.2.2: the CPU registers "can only be accessed by
/// the debug module but not by memory access instructions".
#[test]
fn the_core_cannot_reach_its_own_registers_on_the_bus() {
    assert_eq!(
        fault(stm8_asm!("ld a, 0x7F0A\n jra .")),
        named("CPU", PeripheralFault::NoModel { register: Some("CCR".into()), offset: 0x0A })
    );
}

/// RM0016 rev 14 sections 6.5.2 and 6.9.2: level 0, 10, cannot be written,
/// and keeps the priority that was there. Its example: 0xCF, then 0x64
/// written, gives 0x44.
#[test]
fn a_priority_of_level_0_is_not_written() {
    let mut mcu = chip(stm8_asm!(
        "mov 0x7F71, #0xCF\n mov 0x7F71, #0x64\n ld a, 0x7F71\n ld 0x0000, a\n jra ."
    ));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x44));
}

/// RM0016 rev 14 section 6.9.2: "ITC_SPR1 bits 1:0 are forced to 1 by
/// hardware (TLI)" and "ITC_SPR8 bits 7:4 are forced to 1 by hardware".
///
/// Not settled: table 10 note 1 says TLI's bits "can be read and written",
/// and table 12 gives ITC_SPR8 no VECT29 in bits 3:2. The model follows
/// section 6.9.2.
#[test]
fn the_bits_of_tli_and_the_top_of_itc_spr8_are_forced_to_1() {
    let mut mcu = chip(stm8_asm!(
        "clr 0x7F70\n clr 0x7F77\n ld a, 0x7F70\n ld 0x0000, a\n ld a, 0x7F77\n ld 0x0001, a\n\
         jra ."
    ));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x0000), mcu.mem.peek(0x0001)), (Some(0x03), Some(0xF0)));
}

/// RM0016 rev 14 section 6.9.2: IRQ 3's priority is in ITC_SPR1 bits 7:6.
/// At level 1 in CC, a request of IRQ 3 at level 2, 00, is taken, and one
/// at level 1, 01, is not.
#[test]
fn the_core_takes_the_priorities_from_itc_spr() {
    for (spr1, taken) in [(0x3F, true), (0x7F, false)] {
        let hex = stm8_asm!("ld a, 0x0000\n ld 0x7F70, a\n jra .");
        let mut mcu = chip(hex);
        mcu.write(0x0000, Size::Byte, spr1).unwrap();
        assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
        let mut registers = mcu.cpu.cpu.registers();
        registers.cc = I0;
        mcu.cpu.cpu.registers_set(registers);
        assert_eq!(mcu.cpu.has_work(&Lines::line(3)), taken, "ITC_SPR1 {spr1:#04x}");
    }
}

/// RM0016 rev 14 section 1.3.3: AL is bit 1 of CFG_GCR.
#[test]
fn the_core_takes_the_activation_level_from_cfg_gcr() {
    let mut mcu = chip(stm8_asm!("mov 0x7F60, #0x02\n nop\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert!(mcu.cpu.cpu.al());
    assert_eq!(mcu.read(0x7F60, Size::Byte), Ok(0x02));
}

/// RM0016 rev 14 section 1.3.3: bits 7:2 of CFG_GCR are reserved.
#[test]
fn setting_a_reserved_bit_of_cfg_gcr_faults() {
    assert_eq!(
        fault(stm8_asm!("mov 0x7F60, #0x04\n jra .")),
        named("CFG", PeripheralFault::Unmodelled { what: "setting a reserved bit of CFG_GCR" })
    );
}

/// RM0016 rev 14 sections 1.3.3 and 6.9.2: CFG_GCR resets to 0x00 and
/// ITC_SPRx to 0xFF. Memory keeps what it holds.
#[test]
fn a_reset_resets_the_registers_and_keeps_ram() {
    let mut mcu =
        chip(stm8_asm!("mov 0x0000, #0x42\n mov 0x7F60, #0x02\n mov 0x7F70, #0x00\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.read(0x7F60, Size::Byte), Ok(0x00));
    assert_eq!(mcu.read(0x7F70, Size::Byte), Ok(0xFF));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x42));
    assert_eq!(mcu.cpu.cpu.registers().pc, 0x8000);
}

// ---- ports ----

/// The level of the chip's pin `name`.
fn level(mcu: &Standalone, name: &str) -> Level {
    mcu.nets().level(mcu.pad(name).unwrap())
}

/// A driver on the chip's pin `name`, as something on the board.
fn driver(mcu: &mut Standalone, name: &str) -> DriverId {
    let net = mcu.pad(name).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
}

/// DS6120 rev 15 table 6: the pads of the TSSOP20's pins, and none of the
/// ports' other bits, and NRST, which is no port's.
#[test]
fn the_chip_has_a_pin_for_each_bonded_pad_of_a_port_and_nrst() {
    let mcu = chip(stm8_asm!("jra ."));
    let pins: Vec<_> = mcu.pads().map(|(name, _)| name).collect();
    assert_eq!(
        pins,
        [
            "NRST", "PA1", "PA2", "PA3", "PB4", "PB5", "PC3", "PC4", "PC5", "PC6", "PC7", "PD1",
            "PD2", "PD3", "PD4", "PD5", "PD6"
        ]
    );
}

/// RM0016 rev 14 section 11.4: pins float in and after reset. Table 24
/// note 1: PD_CR1 resets to 0x02, which pulls PD1 up, as table 21 has it.
#[test]
fn the_pins_float_after_reset_but_pd1_is_pulled_up() {
    let mut mcu = chip(stm8_asm!("jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(level(&mcu, "PD5"), Level::Floating);
    assert_eq!(level(&mcu, "PD1"), Level::High);
    assert_eq!(mcu.read(0x5012, Size::Byte), Ok(0x02));
}

/// RM0016 rev 14 table 21: DDR = 1 and CR1 = 1 is a push-pull output, and
/// section 11.9.1: ODR drives the pin.
#[test]
fn a_push_pull_output_drives_odr() {
    let mut mcu =
        chip(stm8_asm!("mov 0x5011, #0x20\n mov 0x5012, #0x22\n mov 0x500F, #0x20\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(level(&mcu, "PD5"), Level::High);
    let mut mcu = chip(stm8_asm!("mov 0x5011, #0x20\n mov 0x5012, #0x22\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(level(&mcu, "PD5"), Level::Low);
}

/// RM0016 rev 14 table 21: DDR = 1 and CR1 = 0 is an open-drain output,
/// without the P-buffer: it drives 0 and releases the pin for 1.
#[test]
fn an_open_drain_output_only_pulls_low() {
    let mut mcu = chip(stm8_asm!("mov 0x500F, #0x20\n mov 0x5011, #0x20\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(level(&mcu, "PD5"), Level::Floating);
    let mut mcu = chip(stm8_asm!("mov 0x5011, #0x20\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(level(&mcu, "PD5"), Level::Low);
}

/// RM0016 rev 14 table 21: DDR = 0 and CR1 = 1 is an input with pull-up.
#[test]
fn an_input_with_cr1_set_is_pulled_up() {
    let mut mcu = chip(stm8_asm!("mov 0x5012, #0x22\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(level(&mcu, "PD5"), Level::High);
    let external = driver(&mut mcu, "PD5");
    mcu.drive(external, Drive::Low);
    assert_eq!(level(&mcu, "PD5"), Level::Low);
}

/// RM0016 rev 14 section 11.9.1: in input mode a write to ODR "latches the
/// value in the register but does not change the pin state".
#[test]
fn odr_does_not_drive_an_input() {
    let mut mcu = chip(stm8_asm!("mov 0x500F, #0x20\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(level(&mcu, "PD5"), Level::Floating);
    assert_eq!(mcu.read(0x500F, Size::Byte), Ok(0x20));
}

/// RM0016 rev 14 section 11.9.2: IDR reads the pins, inputs and outputs
/// alike, and is read-only.
#[test]
fn idr_reads_the_pins() {
    let mut mcu = chip(stm8_asm!(
        "mov 0x5011, #0x20\n mov 0x5012, #0x20\n mov 0x500F, #0x20\n mov 0x5010, #0x00\n\
         ld a, 0x5010\n ld 0x0000, a\n jra ."
    ));
    let external = driver(&mut mcu, "PD3");
    mcu.drive(external, Drive::High);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    // PD5 drives 1 and PD3 is driven to 1. Writing PD_CR1 took PD1's
    // pull-up away, so it floats.
    assert_eq!(mcu.mem.peek(0x0000), Some(0x28));
}

/// A floating pin that something on the board is connected to reads as
/// noise on hardware.
#[test]
fn reading_a_floating_pin_that_something_is_connected_to_is_a_finding() {
    let mut mcu = chip(stm8_asm!("ld a, 0x5010\n jra ."));
    driver(&mut mcu, "PD5");
    mcu.sim.allow(FindingKind::FloatingInput);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    let findings = mcu.sim.findings();
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!(findings[0].kind, FindingKind::FloatingInput);
}

/// The chip on 5 V running `hex`, with a source holding PD3 at `volts`
/// above VSS.
fn pd3_held_at(hex: &str, volts: f64) -> Standalone {
    let mut mcu = chip(hex);
    mcu.volts_set(5.0);
    let (net, gnd) = (mcu.pad("PD3").unwrap(), mcu.rails.gnd);
    mcu.sim.source_add(net, gnd, volts);
    mcu
}

/// Reads PD_IDR into RAM at 0x0000.
const READ_PD_IDR: &str = stm8_asm!("ld a, 0x5010\n ld 0x0000, a\n jra .");

/// PD3's bit of PD_IDR on the chip on 5 V, with PD3 at `volts`.
fn pd3_reads_at(volts: f64) -> u8 {
    let mut mcu = pd3_held_at(READ_PD_IDR, volts);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    mcu.mem.peek(0x0000).unwrap() >> 3 & 1
}

/// DS6120 rev 15 table 38: VIL is at most 0.3 VDD and VIH at least 0.7 VDD,
/// so on 5 V a pin is sure to read low up to 1.5 V and high from 3.5 V.
#[test]
fn a_pin_reads_low_up_to_0_3_vdd_and_high_from_0_7_vdd() {
    assert_eq!([0.0, 1.5, 3.5, 5.0].map(pd3_reads_at), [0, 0, 1, 1]);
}

/// A 3.3 V output into the chip on 5 V is below VIH, 3.5 V by DS6120 rev 15
/// table 38, and above VIL, where the datasheet does not say what the pin
/// reads.
#[test]
fn an_output_of_a_lower_supply_is_a_finding() {
    let mut mcu = pd3_held_at(READ_PD_IDR, 3.3);
    let fault = of_u1(mcu.run(MAX_CYCLES).unwrap_err());
    let ComponentFault::Finding { kind, net, by, .. } = fault else { panic!("{fault}") };
    let expected = (FindingKind::UnknownInput, Some("PD3".into()), "a GPIO input register");
    assert_eq!((kind, net, by), expected);
}

/// A source holds an input with its pull-up (RM0016 rev 14 table 21: DDR =
/// 0 and CR1 = 1) at 1 V of the chip's 5 V: the pin reads by the source's
/// voltage, not as the pull-up says.
#[test]
fn a_pin_that_a_source_holds_reads_by_its_voltage_against_the_pull_up() {
    let hex = stm8_asm!("mov 0x5012, #0x08\n ld a, 0x5010\n ld 0x0000, a\n jra .");
    let mut mcu = pd3_held_at(hex, 1.0);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0000).unwrap() & 0x08, 0);
}

/// The external interrupt of a pin reads the pin as IDR does (RM0016 rev 14
/// section 11.7.2), so a voltage between VIL and VIH, DS6120 rev 15 table
/// 38, is a finding there too.
#[test]
fn an_external_interrupt_at_a_voltage_between_the_thresholds_is_a_finding() {
    let mut mcu = pd3_held_at(stm8_asm!("mov 0x5013, #0x08\n jra ."), 2.5);
    let fault = of_u1(mcu.run(MAX_CYCLES).unwrap_err());
    let ComponentFault::Finding { kind, net, by, .. } = fault else { panic!("{fault}") };
    let expected = (FindingKind::UnknownInput, Some("PD3".into()), "an external interrupt");
    assert_eq!((kind, net, by), expected);
}

/// DS6120 rev 15 table 6 note 3: PB4 and PB5 are true open drain, without
/// the P-buffer and the weak pull-up, and RM0016 rev 14 section 11.9.4:
/// CR1 "has no effect on true open drain ports".
#[test]
fn a_true_open_drain_pin_has_neither_p_buffer_nor_pull_up() {
    let mut mcu =
        chip(stm8_asm!("mov 0x5005, #0x20\n mov 0x5007, #0x20\n mov 0x5008, #0x30\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(level(&mcu, "PB5"), Level::Floating);
    assert_eq!(level(&mcu, "PB4"), Level::Floating);
}

/// RM0016 rev 14 section 11.5: the bits of a port that the package does
/// not bond "can be written, but this will have no effect", and IDR reads
/// them as 0. The TSSOP20 bonds PA1 to PA3.
#[test]
fn a_bit_of_a_pad_the_package_does_not_bond_reads_as_0() {
    let mut mcu = chip(stm8_asm!(
        "mov 0x5000, #0xFF\n mov 0x5002, #0xFF\n mov 0x5003, #0xFF\n ld a, 0x5001\n\
         ld 0x0000, a\n jra ."
    ));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x0E));
}

/// RM0016 rev 14 section 5.3: until CFG_GCR.SWD is set, "The SWIM pin
/// cannot be used by the application as an I/O", and DS6120 rev 15 table
/// 6 has SWIM on PD1.
#[test]
fn the_swim_pin_is_an_output_only_once_swim_is_disabled() {
    assert_eq!(
        fault(stm8_asm!("mov 0x5011, #0x02\n jra .")),
        named(
            "PD",
            PeripheralFault::Unmodelled {
                what: "an output on the SWIM pin while SWIM has it (CFG_GCR.SWD = 0)"
            }
        )
    );
    let mut mcu = chip(stm8_asm!("mov 0x7F60, #0x01\n mov 0x5011, #0x02\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(level(&mcu, "PD1"), Level::Low);
}

/// RM0016 rev 14 section 5.3: "In case of a reset, the SWIM goes back to
/// OFF mode", where it has its pin.
#[test]
fn a_reset_gives_the_swim_pin_back_to_swim() {
    let mut mcu = chip(stm8_asm!("mov 0x7F60, #0x01\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    mcu.reset(Reset::External).unwrap();
    assert_eq!(
        mcu.write(0x5011, Size::Byte, 0x02),
        Err(in_u1(named(
            "PD",
            PeripheralFault::Unmodelled {
                what: "an output on the SWIM pin while SWIM has it (CFG_GCR.SWD = 0)"
            }
        )))
    );
}

/// RM0016 rev 14 section 1.3.3: clearing SWD enables SWIM again, which is
/// not modelled.
#[test]
fn giving_the_swim_pin_back_to_swim_faults() {
    assert_eq!(
        fault(stm8_asm!("mov 0x7F60, #0x01\n mov 0x7F60, #0x00\n jra .")),
        named(
            "CFG",
            PeripheralFault::Unmodelled {
                what: "giving the SWIM pin back to SWIM (clearing CFG_GCR.SWD)"
            }
        )
    );
}

/// RM0016 rev 14 section 11.4 and table 24: a reset makes the pins inputs
/// again.
#[test]
fn a_reset_lets_go_of_the_pins() {
    let mut mcu = chip(stm8_asm!("mov 0x5011, #0x20\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(level(&mcu, "PD5"), Level::Low);
    mcu.reset(Reset::External).unwrap();
    assert_eq!(level(&mcu, "PD5"), Level::Floating);
    assert_eq!(level(&mcu, "PD1"), Level::High);
}

// ---- external interrupts ----
//
// The programs start with the vectors of reset, TRAP and IRQ 0 to 6, at
// 0x8000 to 0x8020: IRQ 6 is port D's, DS6120 rev 15 table 10. Its handler
// counts in RAM at 0x0000. Most enable the interrupt of PD3 with its
// pull-up, keeping PD1's, and set EXTI_CR1's PDIS, bits 7:6.

/// Run `mcu` until it waits, with PD3 driven by `pd3` to each of `levels`
/// in turn, and give the count of interrupts after each.
fn count_interrupts(mcu: &mut Standalone, levels: &[Drive]) -> Vec<u8> {
    let pd3 = driver(mcu, "PD3");
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    let mut counts = Vec::new();
    for &drive in levels {
        mcu.drive(pd3, drive);
        assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
        counts.push(mcu.mem.peek(0x0000).unwrap());
    }
    counts
}

/// RM0016 rev 14 section 6.9.3: PDIS = 10 is "Falling edge only".
#[test]
fn a_falling_edge_requests_its_ports_interrupt() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5012, #0x0A\n\
         mov 0x5013, #0x08\n rim\n jra .\n\
         pd: inc 0x0000\n iret"
    ));
    let levels = [Drive::Low, Drive::High, Drive::Low, Drive::HighZ];
    assert_eq!(count_interrupts(&mut mcu, &levels), [1, 1, 2, 2]);
}

/// A falling edge requests the interrupt also if the pin is high again before
/// the next edge of fMASTER.
///
/// Not settled: RM0016 rev 14 does not say how short a pulse the external
/// interrupts take.
// TODO: measure on hardware.
#[test]
fn a_falling_edge_requests_its_interrupt_within_a_cycle_of_fmaster() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5012, #0x0A\n\
         mov 0x5013, #0x08\n rim\n jra .\n\
         pd: inc 0x0000\n iret"
    ));
    let pd3 = driver(&mut mcu, "PD3");
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    let at = mcu.time_of_cycle(mcu.cycles() + 10);
    mcu.driver_schedule(pd3, Drive::Low, at + Time::from_ns(10));
    mcu.driver_schedule(pd3, Drive::High, at + Time::from_ns(20));
    assert_eq!(mcu.advance_to(at + Time::from_us(100)), Ok(Stop::Deadline));
    assert_eq!(mcu.mem.peek(0x0000), Some(1));
}

/// RM0016 rev 14 section 6.9.3: PDIS = 01 is "Rising edge only".
#[test]
fn a_rising_edge_requests_its_ports_interrupt() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x40\n mov 0x5012, #0x0A\n\
         mov 0x5013, #0x08\n rim\n jra .\n\
         pd: inc 0x0000\n iret"
    ));
    let levels = [Drive::Low, Drive::High, Drive::Low, Drive::HighZ];
    assert_eq!(count_interrupts(&mut mcu, &levels), [0, 1, 1, 2]);
}

/// RM0016 rev 14 section 6.9.3: PDIS = 11 is "Rising and falling edge".
#[test]
fn both_edges_request_their_ports_interrupt() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0xC0\n mov 0x5012, #0x0A\n\
         mov 0x5013, #0x08\n rim\n jra .\n\
         pd: inc 0x0000\n iret"
    ));
    let levels = [Drive::Low, Drive::High, Drive::Low, Drive::HighZ];
    assert_eq!(count_interrupts(&mut mcu, &levels), [1, 2, 3, 4]);
}

/// RM0016 rev 14 sections 6.9.3 and 6.2: PDIS = 00 is "Falling edge and
/// low level", and "if the given level is still present at the end of the
/// interrupt routine, the interrupt remains activated".
#[test]
fn a_low_level_requests_its_ports_interrupt_for_as_long_as_it_lasts() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x00\n mov 0x5012, #0x0A\n\
         mov 0x5013, #0x08\n rim\n jra .\n\
         pd: inc 0x0000\n iret"
    ));
    let pd3 = driver(&mut mcu, "PD3");
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    mcu.drive(pd3, Drive::Low);
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    let count = mcu.mem.peek(0x0000).unwrap();
    assert!(count > 10, "{count} interrupts");
    mcu.drive(pd3, Drive::HighZ);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
}

/// RM0016 rev 14 section 6.2: the interrupt of a low level stays
/// requested "except if it has been inactivated in the routine", here by
/// clearing PD_CR2.
#[test]
fn a_low_level_stops_requesting_once_its_interrupt_is_disabled() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x5012, #0x0A\n mov 0x5013, #0x08\n rim\n jra .\n\
         pd: inc 0x0000\n clr 0x5013\n iret"
    ));
    assert_eq!(count_interrupts(&mut mcu, &[Drive::Low, Drive::HighZ]), [1, 1]);
}

/// RM0016 rev 14 sections 6.2 and 6.9.3: an interrupt that is masked is
/// latched and remains pending. A low pulse while the core is at level 3
/// is taken once it unmasks interrupts.
#[test]
fn an_edge_is_latched_until_its_handler_runs() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5012, #0x0A\n\
         mov 0x5013, #0x08\n ldw x, #1000\n wait: decw x\n jrne wait\n rim\n jra .\n\
         pd: inc 0x0000\n iret"
    ));
    let pd3 = driver(&mut mcu, "PD3");
    mcu.driver_schedule(pd3, Drive::Low, Time::from_us(100));
    mcu.driver_schedule(pd3, Drive::HighZ, Time::from_us(200));
    assert_eq!(mcu.run_until(Time::from_us(150)), Ok(Stop::Deadline));
    assert_eq!(mcu.mem.peek(0x0000), Some(0));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0000), Some(1));
}

/// RM0016 rev 14 table 22: "External interrupts cause the device to exit
/// from Wait mode".
#[test]
fn an_external_interrupt_wakes_the_core_from_wfi() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5012, #0x0A\n\
         mov 0x5013, #0x08\n rim\n wfi\n mov 0x0001, #0x42\n jra .\n\
         pd: inc 0x0000\n iret"
    ));
    assert_eq!(count_interrupts(&mut mcu, &[Drive::Low]), [1]);
    assert_eq!(mcu.mem.peek(0x0001), Some(0x42));
}

/// RM0016 rev 14 section 11.7.2: the interrupt needs CR2 set on an input.
/// CR2 on an output sets its speed.
#[test]
fn a_pin_requests_nothing_without_cr2_or_as_an_output() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0xC0\n mov 0x5012, #0x0A\n rim\n jra .\n\
         pd: inc 0x0000\n iret"
    ));
    assert_eq!(count_interrupts(&mut mcu, &[Drive::Low, Drive::HighZ]), [0, 0]);
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0xC0\n bset 0x500F, #3\n mov 0x5011, #0x08\n\
         mov 0x5013, #0x08\n rim\n jra .\n\
         pd: inc 0x0000\n iret"
    ));
    assert_eq!(count_interrupts(&mut mcu, &[Drive::Low, Drive::HighZ]), [0, 0]);
}

/// DS6120 rev 15 table 6 gives the STM8S103F3's PB4 no external interrupt,
/// and DS7147 rev 10 table 6 gives the STM8S003F3's one. IRQ 4 is port B's,
/// DS6120 rev 15 table 10.
///
/// Not settled: RM0016 rev 14 section 6.6 has interrupts on PB[7:0]. The
/// model follows each datasheet.
#[test]
fn pb4_has_an_external_interrupt_on_the_stm8s003_only() {
    let hex = stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n int pb\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x08\n mov 0x5009, #0x10\n rim\n jra .\n\
         pb: inc 0x0000\n iret"
    );
    for (device, count) in [(stm8s103::device(), 0), (stm8s003::device(), 1)] {
        let mut mcu = chip_of(device, hex);
        let pb4 = driver(&mut mcu, "PB4");
        mcu.drive(pb4, Drive::High);
        assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
        mcu.drive(pb4, Drive::Low);
        assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
        assert_eq!(mcu.mem.peek(0x0000), Some(count), "{}", device.name);
    }
}

/// RM0016 rev 14 section 6.6 has port A's external interrupts on PA[6:2], and
/// DS5839 rev 13 table 6 gives the STM8S207's PA2 one and its PA1 none. IRQ 3
/// is port A's, DS5855 rev 16 table 10.
///
/// Not settled: DS5855 table 5 gives the STM8S105's PA2 none either, though
/// its table 1 counts it.
#[test]
fn on_the_stm8s105_pa2_has_an_external_interrupt_and_pa1_none() {
    let pa1 = stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int pa\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x02\n mov 0x5004, #0x02\n rim\n jra .\n\
         pa: inc 0x0000\n iret"
    );
    let pa2 = stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int pa\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x02\n mov 0x5004, #0x04\n rim\n jra .\n\
         pa: inc 0x0000\n iret"
    );
    for (hex, pin, count) in [(pa1, "PA1", 0), (pa2, "PA2", 1)] {
        let mut mcu = chip_of(stm8s105::device(), hex);
        let driver = driver(&mut mcu, pin);
        mcu.drive(driver, Drive::High);
        assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
        mcu.drive(driver, Drive::Low);
        assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
        assert_eq!(mcu.mem.peek(0x0000), Some(count), "{pin}");
    }
}

/// RM0016 rev 14 section 6.2: the pins of a port "are logically ORed", but
/// not whether their levels or their edges.
#[test]
fn enabling_the_external_interrupts_of_two_pins_of_a_port_faults() {
    assert_eq!(
        fault(stm8_asm!("mov 0x5013, #0x0C\n jra .")),
        named(
            "PD",
            PeripheralFault::Unmodelled {
                what: "the external interrupts of two pins of a port, which RM0016 rev 14 ORs \
                   without saying how"
            }
        )
    );
}

/// A floating pin with its interrupt enabled would interrupt on noise.
#[test]
fn enabling_the_interrupt_of_a_floating_pin_is_a_finding() {
    let mut mcu = chip(stm8_asm!("nop\n nop\n mov 0x5013, #0x08\n jra ."));
    mcu.sim.allow(FindingKind::FloatingInput);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    let findings = mcu.sim.findings();
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!(findings[0].kind, FindingKind::FloatingInput);
    assert!(findings[0].time > Time::ZERO, "{findings:?}");
}

/// RM0016 rev 14 section 6.9.3: the sensitivity bits "can only be written
/// when I1 and I0 in the CCR register are both set to 1 (level 3)". RIM
/// sets level 0.
#[test]
fn writing_the_sensitivity_below_interrupt_level_3_faults() {
    assert_eq!(
        fault(stm8_asm!("rim\n mov 0x50A0, #0x80\n jra .")),
        ComponentFault::Undefined {
            what: "a write to EXTI_CR1 or EXTI_CR2 below interrupt level 3, which RM0016 rev \
                   14 forbids"
        }
    );
}

/// RM0016 rev 14 section 6.9.4: bits 7:3 of EXTI_CR2 are reserved.
#[test]
fn setting_a_reserved_bit_of_exti_cr2_faults() {
    assert_eq!(
        fault(stm8_asm!("mov 0x50A1, #0x08\n jra .")),
        named("EXTI", PeripheralFault::Unmodelled { what: "setting a reserved bit of EXTI_CR2" })
    );
}

// ---- the core ----

/// PM0044 rev 3 section 7.4: WFI waits for an interrupt, which nothing
/// raises here.
#[test]
fn wfi_sleeps_until_an_interrupt() {
    let mut mcu = chip(stm8_asm!("wfi\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.cpu.sleeping(), Some(Sleep::Wait));
    assert!(mcu.cpu.has_work(&Lines::line(3)), "WFI sets level 0");
}

// ---- clock and power-on ----

/// RM0016 rev 14 section 9.1.2: "At startup the master clock source is
/// automatically selected as HSI RC clock output divided by 8", and DS6120
/// rev 15 table 34 gives the HSI 16 MHz.
#[test]
fn the_chip_runs_at_2_mhz_after_reset() {
    let mcu = chip(stm8_asm!("jra ."));
    assert_eq!(RESET_HZ, 2_000_000);
    assert_eq!(mcu.time_of_cycle(2), Time::from_us(1));
}

/// The master clock is off by as much as the HSI is, which DS6120 rev 15 table
/// 34 has within 3 %.
#[test]
fn the_chips_clock_is_off_by_as_much_as_its_hsi() {
    let hz = |param| {
        let config = Config::new(stm8s103::device()).params(param);
        Standalone::new(config).unwrap().chip.clock().hz()
    };
    assert_eq!(hz(Param::Minimum), 1_940_000);
    assert_eq!(hz(Param::Typical), 2_000_000);
    assert_eq!(hz(Param::Maximum), 2_060_000);
    let own = Config::new(stm8s103::device()).param("fHSI", "15.8 MHz").unwrap();
    assert_eq!(Standalone::new(own).unwrap().chip.clock().hz(), 1_975_000);
}

/// Unless told otherwise, the seed chooses the HSI's frequency.
#[test]
fn the_hsi_differs_from_seed_to_seed() {
    let hz = |seed| {
        let mut sim = Sim::with_seed(seed);
        let rails = sim.supply_add("VDD", "GND", 5.0);
        let chip = Mcu::builder("U1", Config::new(stm8s103::device())).rails(rails);
        let mcu = chip.build(&mut sim).unwrap();
        sim.get(mcu).chip.clock().hz()
    };
    assert_eq!(hz(1), hz(1));
    assert_ne!(hz(1), hz(2));
    assert!((1..20).all(|seed| (1_940_000..=2_060_000).contains(&hz(seed))));
}

/// DS6120 rev 15 table 20: "Reset is always generated after a tTEMP
/// delay", of 1.7 ms at most.
#[test]
fn the_first_instruction_runs_after_t_temp() {
    let mut mcu = Standalone::new(stm8s103::device()).unwrap();
    mcu.load(&ihex_parse(stm8_asm!("mov 0x0000, #0x42\n jra .")).unwrap()).unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(1699)), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.cpu.registers().pc, 0x8000);
    assert_eq!(mcu.advance_to(Time::from_us(1710)), Ok(Stop::Deadline));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x42));
}

/// DS6120 rev 15 table 20 gives tTEMP no typical value, so it cannot be
/// set to one.
#[test]
fn t_temp_is_not_set_to_a_typical_value() {
    let error = Config::new(stm8s103::device()).param("tTEMP", Param::Typical).unwrap_err();
    assert_eq!(
        error.to_string(),
        "parameter tTEMP: the datasheet gives no typical, only a maximum"
    );
    let error = Config::new(stm8s103::device()).param("tTEMPO", Param::Typical).unwrap_err();
    let error = error.to_string();
    assert!(error.starts_with("the STM8S103 has no parameter tTEMPO, only ROH, ROL"), "{error}");
}

// ---- the clock controller ----

/// The time 16 cycles take, from the core's cycle on.
fn sixteen_cycles(mcu: &Standalone) -> Time {
    let cycle = mcu.cycles();
    mcu.time_of_cycle(cycle + 16) - mcu.time_of_cycle(cycle)
}

/// RM0016 rev 14 section 9.9.6: HSIDIV, CLK_CKDIVR bits 4:3, divides the
/// HSI by 1, 2, 4 or 8, and section 9.1.2 makes that fMASTER after reset.
/// DS6120 rev 15 table 34 gives the HSI 16 MHz.
#[test]
fn hsidiv_divides_the_master_clock() {
    for (ckdivr, time) in [(0x00, 1), (0x08, 2), (0x10, 4), (0x18, 8)] {
        let mut mcu = chip(stm8_asm!("ld a, 0x0000\n ld 0x50C6, a\n jra ."));
        mcu.write(0x0000, Size::Byte, ckdivr).unwrap();
        assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
        assert_eq!(sixteen_cycles(&mcu), Time::from_us(time), "CLK_CKDIVR {ckdivr:#04x}");
        assert_eq!(mcu.read(0x50C6, Size::Byte), Ok(ckdivr));
    }
}

/// RM0016 rev 14 section 9.10, table 19: CLK_CKDIVR resets to 0x18, so a
/// reset brings back HSI/8.
#[test]
fn a_reset_brings_the_master_clock_back_to_hsi_divided_by_8() {
    let mut mcu = chip(stm8_asm!("mov 0x50C6, #0x00\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.read(0x50C6, Size::Byte), Ok(0x18));
    assert_eq!(sixteen_cycles(&mcu), Time::from_us(8));
}

/// RM0016 rev 14 sections 9.1.2 and 9.9.1: the HSI output is released
/// only once HSIRDY is set, and HSIEN "cannot be cleared when HSI is
/// selected as clock master". REGAH and FHWU are bits 5 and 2.
#[test]
fn the_hsi_is_on_and_ready_and_stays_on() {
    let mut mcu = chip(stm8_asm!("mov 0x50C0, #0x24\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.read(0x50C0, Size::Byte), Ok(0x27));
}

/// RM0016 rev 14 sections 9.9.3 and 9.9.4: 0xE1 in CLK_CMSR and CLK_SWR is
/// the HSI, and CLK_CMSR is read-only.
#[test]
fn the_master_clock_is_the_hsi() {
    let mut mcu = chip(stm8_asm!("mov 0x50C3, #0xB4\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.read(0x50C3, Size::Byte), Ok(0xE1));
    assert_eq!(mcu.read(0x50C4, Size::Byte), Ok(0xE1));
}

/// RM0016 rev 14 section 9.9.5: CLK_SWCR resets to 0xXX.
#[test]
fn clk_swcr_is_undefined_until_written() {
    assert_eq!(
        fault(stm8_asm!("ld a, 0x50C5\n jra .")),
        named(
            "CLK",
            PeripheralFault::Undefined {
                what: "CLK_SWCR before it is written, as RM0016 rev 14 resets it to 0xXX"
            }
        )
    );
    let mut mcu = chip(stm8_asm!("clr 0x50C5\n ld a, 0x50C5\n ld 0x0000, a\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x00));
}

/// RM0016 rev 14 section 9.5: "After a device reset, all peripheral clocks
/// are enabled", and sections 9.9.7 and 9.9.8: the gates are set and
/// cleared by software.
#[test]
fn the_peripheral_clock_gates_are_open_after_reset_and_hold_what_is_written() {
    let mut mcu = chip(stm8_asm!("mov 0x50C7, #0x08\n mov 0x50CA, #0x00\n jra ."));
    assert_eq!(mcu.read(0x50C7, Size::Byte), Ok(0xFF));
    assert_eq!(mcu.read(0x50CA, Size::Byte), Ok(0xFF));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.read(0x50C7, Size::Byte), Ok(0x08));
    assert_eq!(mcu.read(0x50CA, Size::Byte), Ok(0x00));
}

/// RM0016 rev 14 sections 9.9.9 to 9.9.12: CSSEN is CLK_CSSR bit 0, HSITRIM
/// CLK_HSITRIMR bits 3:0, and SWIMCLK CLK_SWIMCCR bit 0.
#[test]
fn the_clock_security_system_trimming_and_swim_clock_fault() {
    for (hex, what) in [
        (stm8_asm!("mov 0x50C8, #0x01\n jra ."), "the clock security system (CLK_CSSR.CSSEN)"),
        (stm8_asm!("mov 0x50CC, #0x01\n jra ."), "trimming the HSI (CLK_HSITRIMR)"),
        (stm8_asm!("ld a, 0x50CD\n jra ."), "the SWIM clock (CLK_SWIMCCR)"),
    ] {
        assert_eq!(fault(hex), named("CLK", PeripheralFault::Unmodelled { what }));
    }
}

/// RM0016 rev 14 section 9.9.10: CCOSEL, CLK_CCOR bits 4:1, can be chosen
/// with the output off. Section 9.9.9: CSSDIE is CLK_CSSR bit 2.
#[test]
fn the_clock_output_source_and_css_interrupt_enable_hold_what_is_written() {
    let mut mcu = chip(stm8_asm!("mov 0x50C9, #0x18\n mov 0x50C8, #0x04\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.read(0x50C9, Size::Byte), Ok(0x18));
    assert_eq!(mcu.read(0x50C8, Size::Byte), Ok(0x04));
}

/// RM0016 rev 14 sections 9.9.1, 9.9.6 and 9.9.11: CLK_ICKR bits 7:6,
/// CLK_CKDIVR bits 7:5 and CLK_HSITRIMR bits 7:4 are reserved.
#[test]
fn setting_a_reserved_bit_of_a_clk_register_faults() {
    for hex in [
        stm8_asm!("mov 0x50C0, #0x81\n jra ."),
        stm8_asm!("mov 0x50C6, #0x38\n jra ."),
        stm8_asm!("mov 0x50CC, #0x10\n jra ."),
    ] {
        assert_eq!(
            fault(hex),
            named(
                "CLK",
                PeripheralFault::Unmodelled { what: "setting a reserved bit of a CLK register" }
            )
        );
    }
}

// ---- descriptions ----

#[test]
fn a_part_the_chip_does_not_have_is_refused() {
    let error = stm8s103::part("STM8S103K3T").unwrap_err();
    assert_eq!(error.message, "STM8S103 has no part STM8S103K3T");
}

/// DS6120 rev 15 figure 62: F2 parts have 4 Kbytes of flash.
#[test]
fn a_part_has_the_flash_of_its_size() {
    let part = stm8s103::part("STM8S103F2U").unwrap();
    let flash = part.memory(crate::description::MemoryKind::Flash).unwrap();
    assert_eq!((flash.start, flash.size), (0x8000, 0x1000));
}

/// The STM8S103 with `edit` made to its description.
fn edited(edit: impl FnOnce(&mut microsim_desc::Chip)) -> Result<Description, Error> {
    let mut chip = stm8s::stm8s103().unwrap();
    edit(&mut chip);
    Description::new(&chip, stm8s103::PART)
}

/// tTEMP, the reset release delay, is 1.7 ms at most, and no datasheet
/// gives a minimum or a typical value: DS6120 rev 15 and DS7147 rev 10 table
/// 20, DS5855 rev 16 and DS5839 rev 13 table 19.
#[test]
fn t_temp_is_1700_us_at_most_on_every_chip() {
    let chips = [stm8s::stm8s103(), stm8s::stm8s003(), stm8s::stm8s105(), stm8s::stm8s207()];
    for chip in chips.map(Result::unwrap) {
        let part = &chip.parts.iter().find(|part| part.checked).unwrap().name;
        let t_temp = Description::new(&chip, part).unwrap().t_temp;
        let maximum = Some(Time::from_us(1700));
        assert_eq!(t_temp, Limits { minimum: None, typical: None, maximum }, "{}", chip.name);
    }
}

/// fLSI is 128 kHz typical, and tsu(LSI) 7 µs at most. The limits of fLSI
/// differ: 110 to 150 kHz in DS6120 rev 15 table 35 and DS5855 rev 16 table
/// 34, 110 to 146 kHz in DS5839 rev 13 table 34, and none in DS7147 rev 10
/// table 35.
#[test]
fn the_lsi_is_as_each_chips_datasheet_has_it() {
    let khz = |khz| Some(Frequency::from_khz(khz));
    let chips = [
        (stm8s::stm8s103(), khz(110), khz(150)),
        (stm8s::stm8s003(), None, None),
        (stm8s::stm8s105(), khz(110), khz(150)),
        (stm8s::stm8s207(), khz(110), khz(146)),
    ];
    for (chip, minimum, maximum) in chips {
        let chip = chip.unwrap();
        let part = &chip.parts.iter().find(|part| part.checked).unwrap().name;
        let device = Description::new(&chip, part).unwrap();
        let limits = Limits { minimum, typical: khz(128), maximum };
        assert_eq!(device.lsi_frequency, limits, "{}", chip.name);
        let limits = Limits { minimum: None, typical: None, maximum: Some(Time::from_us(7)) };
        assert_eq!(device.lsi_start_up, limits, "{}", chip.name);
    }
}

/// fHSI is 16 MHz and tsu(HSI) 1 µs at most.
///
/// As calibrated in the factory, the HSI is within 3 % over the whole range of
/// voltage and temperature in DS6120 rev 15 table 34, and DS5855 rev 16 and
/// DS5839 rev 13 table 33. DS7147 rev 10 table 34 has 5 %, at 5 V and up to
/// 85 °C.
#[test]
fn the_hsi_is_as_each_chips_datasheet_has_it() {
    let khz = |khz| Some(Frequency::from_khz(khz));
    let chips = [
        (stm8s::stm8s103(), khz(15_520), khz(16_480)),
        (stm8s::stm8s003(), khz(15_200), khz(16_800)),
        (stm8s::stm8s105(), khz(15_520), khz(16_480)),
        (stm8s::stm8s207(), khz(15_520), khz(16_480)),
    ];
    for (chip, minimum, maximum) in chips {
        let chip = chip.unwrap();
        let part = &chip.parts.iter().find(|part| part.checked).unwrap().name;
        let device = Description::new(&chip, part).unwrap();
        let limits = Limits { minimum, typical: khz(16_000), maximum };
        assert_eq!(device.hsi_frequency, limits, "{}", chip.name);
        let limits = Limits { minimum: None, typical: None, maximum: Some(Time::from_us(1)) };
        assert_eq!(device.hsi_start_up, limits, "{}", chip.name);
    }
}

/// The programming times, which differ in the last digit of their most. DS7147
/// rev 10 and DS6120 rev 15 table 37, DS5855 rev 16 and DS5839 rev 13 table 36.
#[test]
fn the_programming_times_are_as_each_chips_datasheet_has_them() {
    let us = |us| Some(Time::from_us(us));
    for (device, fast) in [
        (stm8s003::device(), 3_300),
        (stm8s103::device(), 3_330),
        (stm8s105::device(), 3_330),
        (stm8s207::device(), 3_300),
    ] {
        for (symbol, typical, maximum) in
            [("tprog", 6_000, 6_600), ("tprog(FPRG=1)", 3_000, fast), ("terase", 3_000, fast)]
        {
            let parameter = device.parameters.iter().find(|parameter| parameter.symbol == symbol);
            let limits = Limits { minimum: None, typical: us(typical), maximum: us(maximum) };
            assert_eq!(parameter.unwrap().time(), Some(limits), "{symbol} of {}", device.name);
        }
    }
}

/// A chip whose description lacks a time that a model needs is not built.
#[test]
fn a_chip_without_a_programming_time_is_refused() {
    let mut device = stm8s103::device().clone();
    device.parameters.retain(|parameter| parameter.symbol != "terase");
    let error = Standalone::new(Config::new(Box::leak(Box::new(device)))).err().unwrap();
    let why = "it needs a checked parameter terase, a time";
    assert!(error.to_string().contains(why), "{error}");
}

#[test]
fn a_chip_needs_its_parameters_checked() {
    for (symbol, is) in [("tTEMP", "time"), ("fHSI", "frequency"), ("tsu(HSI)", "time")]
        .into_iter()
        .chain([("fLSI", "frequency"), ("tsu(LSI)", "time")])
    {
        let needs = format!("STM8S103 needs a checked parameter {symbol}, a {is}");
        let error = edited(|chip| chip.parameters.retain(|parameter| parameter.symbol != symbol));
        assert_eq!(error.unwrap_err().message, needs);
        let error = edited(|chip| {
            let mut parameters = chip.parameters.iter_mut();
            parameters.find(|parameter| parameter.symbol == symbol).unwrap().checked = false;
        });
        assert_eq!(error.unwrap_err().message, needs);
    }
}

#[test]
fn a_peripheral_with_a_model_has_to_be_checked() {
    let error = edited(|chip| {
        chip.peripherals.iter_mut().find(|p| p.name == "ITC").unwrap().checked = false;
    });
    assert_eq!(error.unwrap_err().message, "ITC, which has a model, is not checked");
}

#[test]
fn a_model_and_its_description_have_to_agree() {
    let error = edited(|chip| {
        let itc = chip.peripherals.iter_mut().find(|p| p.name == "ITC").unwrap();
        itc.registers[2].reset.value = 0x00;
    });
    assert_eq!(error.unwrap_err().message, "ITC.SPR3 resets to 0x00, but its model to 0xff");
}

#[test]
fn memories_and_peripherals_may_not_overlap() {
    let error = edited(|chip| {
        let uart = chip.peripherals.iter_mut().find(|p| p.name == "UART1").unwrap();
        for register in &mut uart.registers {
            register.address -= 0x5230 - 0x03F0;
        }
        uart.base = Some(0x03F0);
    });
    assert_eq!(error.unwrap_err().message, "ram and UART1 overlap");
}

/// The models take what a pad is from its description.
#[test]
fn a_pad_on_a_pin_has_to_be_checked() {
    let error = edited(|chip| {
        chip.pads.iter_mut().find(|pad| pad.name == "PD5").unwrap().checked = false;
    });
    assert_eq!(error.unwrap_err().message, "pad PD5 is not checked");
}

/// DS6120 rev 15 tables 6 and 14: a pad carries a function that an AFR bit
/// of OPT2 moves there only with the bit set, and the option bytes are as
/// shipped, with every bit clear. PC3's TLI and TIM1_CH1N need AFR3 and
/// AFR7.
#[test]
fn a_pad_carries_what_it_does_with_the_option_bytes_as_shipped() {
    let device = stm8s103::device();
    let pad = device.pads.iter().find(|pad| pad.name == "PC3").unwrap();
    assert_eq!(pad.functions, ["TIM1.CH3", "EXTI.PC"]);
}

/// DS6120 rev 15 table 6: PB4 and PB5 are true open drain.
#[test]
fn the_description_says_which_pads_are_true_open_drain() {
    let device = stm8s103::device();
    let open_drain: Vec<_> =
        device.pads.iter().filter(|pad| pad.open_drain).map(|pad| &pad.name[..]).collect();
    assert_eq!(open_drain, ["PB5", "PB4"]);
}

/// RM0016 rev 14 section 9.5: the clock gates are the bits of CLK_PCKENR1
/// and CLK_PCKENR2.
#[test]
fn a_gate_has_to_be_a_bit_of_clk_pckenr() {
    let error = edited(|chip| {
        let tim4 = chip.peripherals.iter_mut().find(|p| p.name == "TIM4").unwrap();
        tim4.gate.as_mut().unwrap().register = "CKDIVR".into();
    });
    assert_eq!(
        error.unwrap_err().message,
        "TIM4's gate is in CLK.CKDIVR, not CLK_PCKENR1 or CLK_PCKENR2"
    );
}

/// A pin that the wiring names is on the board's net, and the others on
/// nets of their own. DS6120 rev 15 table 6: the STM8S103F3 has PB5 and
/// NRST, and no PB9.
#[test]
fn a_chip_takes_its_pins_from_the_boards_wiring() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 5.0);
    let (led, reset) = (sim.net_add("LED"), sim.net_add("RESET"));
    let chip = || Mcu::builder("U1", Config::new(stm8s103::device())).rails(rails);
    let id = chip().pad("PB5", led).pad("NRST", reset).build(&mut sim).unwrap();
    let mcu = sim.get(id);
    assert_eq!((mcu.pad("PB5"), mcu.pad("NRST")), (Ok(led), Ok(reset)));
    assert!(mcu.pad("PB4").is_ok_and(|net| net != led && net != reset));

    let Err(BuildError::NoSuchPad(error)) = chip().pad("PB9", led).build(&mut sim) else {
        panic!("the chip was built");
    };
    assert_eq!((&error.chip[..], &error.pad[..]), ("STM8S103F3P", "PB9"));
    assert!(error.pads.contains(&"NRST".to_owned()) && error.pads.contains(&"PB5".to_owned()));
}

/// A chip is built only with its supply and its ground connected, by the
/// wiring or by the rails. DS6120 rev 15 table 6: the TSSOP20 has VSS on pin
/// 7, VCAP on 8 and VDD on 9. VCAP is for the regulator's capacitor, which
/// is not modelled, and may stay open.
#[test]
fn a_chip_with_a_supply_pin_on_no_net_is_not_built() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 5.0);
    let chip = || Mcu::builder("U1", Config::new(stm8s103::device()));
    let error = chip().supply("9", rails.vcc).build(&mut sim).err();
    let why = "its pin 7, VSS, is not connected".to_owned();
    assert_eq!(error, Some(BuildError::Power { reference: "U1".into(), why }));
    let error = chip().supply("7", rails.gnd).build(&mut sim).err();
    let why = "its pin 9, VDD, is not connected".to_owned();
    assert_eq!(error, Some(BuildError::Power { reference: "U1".into(), why }));

    let id = chip().supply("9", rails.vcc).supply("7", rails.gnd).build(&mut sim);
    let id = id.expect("the chip has power");
    assert_eq!(sim.rails(sim.component_of(id.device())), Some(rails));
    assert_eq!(sim.get(id).supply("8"), None);

    let id = chip().rails(rails).build(&mut sim).expect("the chip has power");
    let mcu = sim.get(id);
    assert_eq!((mcu.supply("7"), mcu.supply("9")), (Some(rails.gnd), Some(rails.vcc)));
    assert_eq!(mcu.supply("8"), None);
}

/// Each peripheral of `mcu` and its clock: `"chip"`, `"LSI"`, `"fMASTER"`, or
/// the gate under fMASTER, such as `"PCKENR1.7"`.
fn clocks(mcu: &Standalone) -> Vec<(String, String)> {
    let chip = &mcu.chip;
    let domains = chip.shared::<Shared>().domains;
    let peripherals = &chip.io.peripherals;
    let clock = |domain: DomainId| {
        if domain == DomainId::CHIP {
            return "chip".to_owned();
        }
        if domain == domains.lsi {
            return "LSI".to_owned();
        }
        if Some(domain) == domains.master {
            return "fMASTER".to_owned();
        }
        let gate = (0..2).flat_map(|register| (0..8).map(move |bit| (register, bit)));
        let (register, bit) = gate
            .into_iter()
            .find(|&(register, bit)| domains.gates[register][bit] == Some(domain))
            .unwrap();
        format!("PCKENR{}.{bit}", register + 1)
    };
    peripherals
        .ids()
        .map(|id| (peripherals.name(id).to_owned(), clock(chip.io.domain(id))))
        .collect()
}

/// A program that sets up port D's interrupt on PD3 and UART1's receiver,
/// and halts, as in [`crate::halt`]'s tests.
const HALTS: &str = stm8_asm!(
    "int start\n int start\n int start\n int start\n int start\n int start\n\
     int start\n int start\n int pd\n\
     start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
     mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
     mov 0x5233, #0x00\n mov 0x5232, #0x0D\n mov 0x5235, #0x04\n halt\n loop: jra loop\n\
     pd: bset 0x500F, #2\n inc 0x0000\n iret"
);

/// The clock domain of the peripheral `name` of `mcu`.
fn domain_of(mcu: &Standalone, name: &str) -> DomainId {
    mcu.chip.io.domain(mcu.chip.io.peripherals.find(name).unwrap())
}

/// RM0016 rev 14 section 9.5: CLK_PCKENR1 and CLK_PCKENR2 gate fMASTER to
/// the ADC, the I2C, the SPI, TIM1 to TIM4 and the UARTs, and to the AWU's
/// registers but not its counter. Section 10.2.2: Halt mode stops fMASTER,
/// and "all the peripherals clocked by fMASTER or by derived clocks". The
/// ports, EXTI and the ITC wake the chip from it, CLK starts fMASTER again,
/// and the reset logic needs no fMASTER, so they stay on the chip's clock.
/// Section 9.1.3: the LSI clocks the IWDG, the AWU and the beeper.
#[test]
fn every_peripheral_is_on_the_clock_that_rm0016_gives_it() {
    let mcu =
        Standalone::new(Config::new(stm8s207::device()).params(Param::Typical).skip_start_up())
            .unwrap();
    let expected = [
        ("PA", "chip"),
        ("PB", "chip"),
        ("PC", "chip"),
        ("PD", "chip"),
        ("PE", "chip"),
        ("PF", "chip"),
        ("PG", "chip"),
        ("PH", "chip"),
        ("PI", "chip"),
        ("ADC2", "PCKENR2.3"),
        ("AWU", "LSI"),
        ("BEEP", "LSI"),
        ("CFG", "fMASTER"),
        ("CLK", "chip"),
        ("CPU", "fMASTER"),
        ("DM", "fMASTER"),
        ("EXTI", "chip"),
        ("FLASH", "fMASTER"),
        ("I2C", "PCKENR1.0"),
        ("ITC", "chip"),
        ("IWDG", "LSI"),
        ("RST", "fMASTER"),
        ("SPI", "PCKENR1.1"),
        ("SWIM", "fMASTER"),
        ("TIM1", "PCKENR1.7"),
        ("TIM2", "PCKENR1.5"),
        ("TIM3", "PCKENR1.6"),
        ("TIM4", "PCKENR1.4"),
        ("UART1", "PCKENR1.2"),
        ("UART3", "PCKENR1.3"),
        ("WWDG", "fMASTER"),
        ("RESET", "chip"),
    ];
    let expected: Vec<_> =
        expected.iter().map(|&(name, clock)| (name.to_owned(), clock.to_owned())).collect();
    assert_eq!(clocks(&mcu), expected);
}

/// RM0016 rev 14 section 9.5: clearing a PCKEN bit stops fMASTER to its
/// peripheral, and setting it starts it again. Section 9.9.7, table 17:
/// PCKEN12 is UART1's on the STM8S207.
#[test]
fn a_pcken_bit_stops_and_starts_its_peripherals_clock() {
    let mut mcu =
        Standalone::new(Config::new(stm8s207::device()).params(Param::Typical).skip_start_up())
            .unwrap();
    let (uart1, tim1) = (domain_of(&mcu, "UART1"), domain_of(&mcu, "TIM1"));
    // CLK_PCKENR1.
    mcu.write(0x50C7, Size::Byte, 0xFB).unwrap();
    assert!(!mcu.chip.domains().running(uart1));
    assert!(mcu.chip.domains().running(tim1));
    mcu.write(0x50C7, Size::Byte, 0xFF).unwrap();
    assert!(mcu.chip.domains().running(uart1));
}

/// RM0016 rev 14 section 10.2.2: "In this mode the master clock is
/// stopped", until an external interrupt wakes the chip. fMASTER stops with
/// the peripherals under it, and the chip's clock goes on for EXTI.
#[test]
fn halt_mode_stops_fmaster_until_the_chip_wakes() {
    let mut mcu = chip(HALTS);
    let master = mcu.chip.shared::<Shared>().domains.master.unwrap();
    let uart1 = domain_of(&mcu, "UART1");
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let pin = mcu.pad("PD3").unwrap();
    let pd3 = mcu.nets_mut().driver_add(pin, bench, Electrical::PLACEHOLDER);
    mcu.driver_schedule(pd3, Drive::Low, Time::from_ms(1));
    assert_eq!(mcu.advance_to(Time::from_us(500)), Ok(Stop::Deadline));
    assert!(!mcu.chip.domains().running(master));
    assert!(!mcu.chip.domains().running(uart1));
    assert_eq!(domain_of(&mcu, "EXTI"), DomainId::CHIP);
    assert_eq!(mcu.advance_to(Time::from_ms(2)), Ok(Stop::Deadline));
    assert_eq!(mcu.mem.peek(0x0000), Some(1), "the chip woke");
    assert!(mcu.chip.domains().running(master));
    assert!(mcu.chip.domains().running(uart1));
}

/// CLR reads its operand, but uses nothing of it, so clearing RAM after
/// power-on is not a finding.
#[test]
fn clr_of_ram_nothing_has_written_is_no_finding() {
    let mut mcu = chip(stm8_asm!("clr 0x0010\n sim\n wfi"));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0010), Some(0));
}

/// CLK stops fMASTER in Halt mode, so a chip without one cannot halt.
#[test]
fn halt_on_a_chip_without_a_clk_faults() {
    let device = edited(|chip| {
        let gated = |peripheral: &microsim_desc::Peripheral| peripheral.gate.is_some();
        chip.peripherals.retain(|peripheral| peripheral.kind != "clk" && !gated(peripheral));
    });
    let device = Box::leak(Box::new(device.unwrap()));
    let mut mcu = chip_of(device, stm8_asm!("sim\n halt\n jra ."));
    let what = "HALT on a chip without a CLK, which stops fMASTER";
    let fault = of_u1(mcu.run(MAX_CYCLES).unwrap_err());
    assert_eq!(fault, ComponentFault::Unmodelled { what });
}
