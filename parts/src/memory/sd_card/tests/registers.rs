//! The registers, and the status of CMD6.

use super::*;

/// Table 5-2. The CRC7 is over the 120 bits before it.
#[test]
fn the_cid_has_the_serial_number() {
    let mut rig = Rig::new();
    rig.initialise();
    let cid = rig.command(2, 0).unwrap();
    // Section 4.9.3: R2 starts with 00 and six ones.
    assert_eq!(cid[0], 0x3F);
    assert_eq!(cid[1..4], [0, b'M', b'S']);
    assert_eq!(cid[4..9], *b"MICRO");
    assert_eq!(cid[10..14], [0x12, 0x34, 0x56, 0x78]);
    let bits = cid[1..16].iter().fold(0, |bits, &byte| bits << 8 | u128::from(byte));
    assert_eq!(cid[16], crc7(bits, 120) << 1 | 1);
    rig.address = rig.argument(3, 0) & 0xFFFF_0000;
    assert_eq!(rig.command(10, rig.address), Some(cid));
}

/// The serial number of a card without one of its own is its board's.
#[test]
fn two_cards_have_different_serial_numbers() {
    let mut sim = Sim::new();
    let mut serial_number = |reference: &str| {
        let mut nets = [(); 6].map(|()| sim.net_add("N")).into_iter();
        let mut net = || nets.next().unwrap();
        let pins = Pins { clk: net(), cmd: net(), dat: [net(), net(), net(), net()] };
        let part = sim.component_add(reference, None);
        add(&mut sim.build(part), pins, SDHC_MIN, Timing::TYPICAL, &[]);
        microsim_core::param::Params::default().identifier("PSN", 4, &sim, part).value()
    };
    assert_ne!(serial_number("J1"), serial_number("J2"));
}

/// The field of bits `high` to `low` of a register of 128 bits.
pub(super) fn field(register: &[u8], high: u32, low: u32) -> u32 {
    let bits = u128::from_be_bytes(register.try_into().unwrap());
    (bits >> low & ((1 << (high - low + 1)) - 1)) as u32
}

/// Table 5-16, and section 5.3.3: "memory capacity = (C_SIZE+1) * 512KByte",
/// where the least card has a C_SIZE of 001010h, and the least SDXC card one of
/// 00FFFFh. Section 4.9.3: R2 has the register from its bit 127 on.
#[test]
fn the_csd_has_the_size_of_the_card() {
    for (blocks, c_size) in [(SDHC_MIN, 0x1010), (SDXC_MIN, 0xFFFF)] {
        let mut rig = Rig::cold_with(blocks, Timing::TYPICAL);
        rig.wait(ms(1));
        rig.clocks(74);
        rig.identify();
        let csd = rig.command(9, rig.address).unwrap()[1..].to_vec();
        let fields = [
            (127, 126, 0b01),
            (125, 120, 0),
            (119, 112, 0x0E),
            (111, 104, 0),
            (103, 96, 0x32),
            (95, 84, 0b0101_1011_0101),
            (83, 80, 9),
            (79, 70, 0),
            (69, 48, c_size),
            (47, 47, 0),
            (46, 46, 1),
            (45, 39, 0x7F),
            (38, 29, 0),
            (28, 26, 0b010),
            (25, 22, 9),
            (21, 8, 0),
            (0, 0, 1),
        ];
        for (high, low, value) in fields {
            assert_eq!(field(&csd, high, low), value, "[{high}:{low}]");
        }
        let bits = csd[..15].iter().fold(0, |bits, &byte| bits << 8 | u128::from(byte));
        assert_eq!(csd[15] >> 1, crc7(bits, 120));
    }
}

/// Table 5-17: SD_SPEC is 2 and SD_SPEC3 1 for version 3.0X (table 5-19), and
/// SD_BUS_WIDTHS has the widths 1 and 4.
#[test]
fn the_scr_has_the_version_and_the_widths() {
    let mut rig = Rig::selected();
    assert_eq!(rig.app(51, 0), TRANSFER | APP_CMD);
    let scr = u64::from_be_bytes(rig.block(8).try_into().unwrap());
    assert_eq!(scr >> 60, 0);
    assert_eq!(scr >> 56 & 0xF, 2);
    assert_eq!(scr >> 52 & 0xF, 0);
    assert_eq!(scr >> 48 & 0xF, 0b0101);
    assert_eq!(scr >> 47 & 1, 1);
    assert_eq!(scr & 0x7FFF_FFFF_FFFF, 0);
    assert_eq!(rig.status(), TRANSFER);
}

/// Table 4-44: DAT_BUS_WIDTH, SPEED_CLASS and AU_SIZE.
#[test]
fn the_sd_status_has_the_width_of_the_bus() {
    for (mut rig, width) in [(Rig::selected(), 0), (Rig::wide(), 0b10)] {
        rig.app(13, 0);
        let status = rig.block(64);
        assert_eq!(status[0] >> 6, width);
        assert_eq!(status[1..8], [0; 7]);
        assert_eq!(status[8..11], [1, 1, 0x90]);
        assert_eq!(status[11..], [0; 53]);
    }
}

/// The current, the support bits of group 1 and the functions of groups 6 to 1
/// in the status of CMD6: table 4-13.
fn switch(rig: &mut Rig, argument: u32) -> (u16, u16, u32) {
    assert_eq!(rig.r1(6, argument), TRANSFER);
    let status = rig.block(64);
    let half = |n: usize| u16::from_be_bytes([status[n], status[n + 1]]);
    // "Function 15 and 0 are always enabled."
    for group in 1..6 {
        assert_eq!(half(12 - 2 * group), 0x8001);
    }
    assert_eq!(status[17..], [0; 47]);
    (half(0), half(12), u32::from(status[14]) << 16 | u32::from(half(15)))
}

/// Section 4.3.10.2 and table 4-15: mode 0 only says what would be, and F is
/// the function that is selected. Table 4-17 has the groups without functions.
#[test]
fn cmd6_checks_a_function() {
    let mut rig = Rig::selected();
    assert_eq!(switch(&mut rig, 0x00FF_FFFF), (100, 0x8003, 0));
    assert_eq!(switch(&mut rig, 0x00FF_FFF1), (200, 0x8003, 1));
    assert_eq!(switch(&mut rig, 0x00FF_FFFF), (100, 0x8003, 0));
    assert_eq!(switch(&mut rig, 0x00FF_FFF2), (0, 0x8003, 0xF));
    assert_eq!(switch(&mut rig, 0x00F1_FF11), (0, 0x8003, 0x0F_00F1));
}

/// Section 4.3.10.3: in mode 1, "in case of invalid selection of one function
/// or more, all set values are ignored". Section 5.3.2: TRAN_SPEED is 5Ah in
/// high-speed mode.
#[test]
fn cmd6_switches_to_high_speed_and_back() {
    let mut rig = Rig::wide();
    let speed = |rig: &mut Rig| {
        rig.command(7, 0);
        let csd = rig.command(9, rig.address).unwrap();
        rig.r1(7, rig.address);
        csd[4]
    };
    switch(&mut rig, 0x80FF_FF11);
    assert_eq!(speed(&mut rig), 0x32);
    assert_eq!(switch(&mut rig, 0x80FF_FFF1), (200, 0x8003, 1));
    rig.half = ns(10);
    assert_eq!(switch(&mut rig, 0x00FF_FFFF), (200, 0x8003, 1));
    assert_eq!(speed(&mut rig), 0x5A);
    rig.r1(17, 3);
    assert_eq!(rig.block(512), image_block(3));
    assert_eq!(switch(&mut rig, 0x80FF_FFF0), (100, 0x8003, 0));
    rig.half = ns(20);
    assert_eq!(speed(&mut rig), 0x32);
}

/// Section 4.3.10.5 on CMD12 and CMD6 is blank.
#[test]
fn a_status_of_cmd6_that_is_cut_short_stops_the_run() {
    let mut rig = Rig::selected();
    rig.r1(6, 0x80FF_FFF1);
    rig.command(12, 0);
    assert_eq!(rig.undefined(), "the function of a card after a CMD6 whose data is cut short");
}
