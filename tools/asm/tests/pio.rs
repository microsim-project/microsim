//! `pio_asm!` against the encodings and directives of the RP2040 and RP2350
//! datasheets.

use microsim_asm::pio_asm;

/// SET is 111, then the delay/side-set field, the destination and the data.
/// PINS is destination 000 and PINDIRS 100. JMP is 000, then the field, the
/// condition and the address: always is 000 and X-- is 010.
///
/// RP2040 datasheet 4c5ccacb2c2f, section 3.4.1, table 373, and sections
/// 3.4.2 and 3.4.10.
#[test]
fn pio_asm_gives_the_instructions_of_the_program() {
    let program = pio_asm!(
        "
            set pindirs, 3
        loop:
            set pins, 1 [5]
            jmp x-- loop
            jmp 0
        "
    );
    assert_eq!(program.instructions, [0xE083, 0xE501, 0x0041, 0x0000]);
}

/// A program without `.wrap_target` wraps to its first instruction, and
/// without `.wrap` after its last. Without `.side_set`, the whole field is
/// the delay. Without `.origin`, it goes anywhere.
///
/// RP2040 datasheet 4c5ccacb2c2f, section 3.3.1.
#[test]
fn a_program_without_directives_wraps_from_its_end_to_its_start() {
    let program = pio_asm!(
        "
            set pins, 0
            set pins, 1
            set pins, 0
        "
    );
    assert_eq!((program.wrap_bottom, program.wrap_top), (0, 2));
    assert_eq!(program.sideset_count, 0);
    assert!(!program.side_en && !program.side_pindir);
    assert_eq!(program.origin, None);
}

/// `.wrap_target` names the instruction after it, and `.wrap` the one
/// before it.
///
/// RP2040 datasheet 4c5ccacb2c2f, section 3.3.1.
#[test]
fn wrap_directives_give_the_wrap_bottom_and_top() {
    let program = pio_asm!(
        "
            set pindirs, 1
        .wrap_target
            set pins, 1
            set pins, 0
        .wrap
            jmp 0
        "
    );
    assert_eq!((program.wrap_bottom, program.wrap_top), (1, 2));
}

/// With `.side_set 1`, the field's MSB is the side-set value and its four
/// LSBs the delay.
///
/// RP2040 datasheet 4c5ccacb2c2f, section 3.3.1, and section 3.4.1, table
/// 373.
#[test]
fn side_set_takes_the_msbs_of_the_delay_field() {
    let program = pio_asm!(
        "
        .side_set 1
            set pins, 1 side 1 [2]
        "
    );
    assert_eq!(program.instructions, [0xF201]);
    assert_eq!(program.sideset_count, 1);
    assert!(!program.side_en && !program.side_pindir);
}

/// With `opt`, side-set takes an extra bit, the enable, which is the
/// field's MSB and counts in SIDESET_COUNT.
///
/// RP2040 datasheet 4c5ccacb2c2f, section 3.3.1, and section 3.7, PINCTRL
/// and EXECCTRL.
#[test]
fn optional_side_set_takes_an_enable_bit() {
    let program = pio_asm!(
        "
        .side_set 1 opt
            set pins, 1 side 1 [2]
            set pins, 1 [2]
        "
    );
    assert_eq!(program.instructions, [0xFA01, 0xE201]);
    assert_eq!(program.sideset_count, 2);
    assert!(program.side_en);
}

/// `pindirs` makes side-set drive the pin directions.
///
/// RP2040 datasheet 4c5ccacb2c2f, section 3.3.1, and section 3.7,
/// EXECCTRL.
#[test]
fn side_set_pindirs_sets_side_pindir() {
    let program = pio_asm!(
        "
        .side_set 2 pindirs
            set pins, 1 side 3
        "
    );
    assert!(program.side_pindir);
    assert_eq!(program.sideset_count, 2);
}

/// RP2040 datasheet 4c5ccacb2c2f, section 3.3.1.
#[test]
fn origin_gives_the_address_the_program_loads_at() {
    let program = pio_asm!(
        "
        .origin 4
            set pins, 1
        "
    );
    assert_eq!(program.origin, Some(4));
}

/// WAIT with source 11 waits on the jump pin, on the RP2350 only.
///
/// RP2350 datasheet f6dffdf503a8, section 11.4.3.1, table 1017, and section
/// 11.4.3.2.
#[test]
fn version_1_takes_the_rp2350s_instructions() {
    let program = pio_asm!(
        version = "1",
        "
            wait 1 jmppin
        "
    );
    assert_eq!(program.instructions, [0x20E0]);
}
