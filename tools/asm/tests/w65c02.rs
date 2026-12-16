//! `w65c02_asm!` against the opcode matrix of the W65C02S datasheet.

use microsim_asm::w65c02_asm;
use microsim_loader::{Segment, parse_ihex};

fn segments(hex: &str) -> Vec<Segment> {
    parse_ihex(hex).unwrap()
}

/// The bytes of a program from its first segment, which has to start at
/// `base`.
fn bytes_at(hex: &str, base: u32) -> Vec<u8> {
    let segments = segments(hex);
    assert_eq!(segments[0].addr, base, "the program starts at the base");
    segments.iter().take_while(|s| s.addr < 0xFFFA).flat_map(|s| s.data.clone()).collect()
}

/// LDA # is 0xA9 and STA a is 0x8D, with the address low byte first.
/// W65C02S datasheet of 2022-04-08, table 5-2.
#[test]
fn w65c02_asm_gives_intel_hex_of_the_program() {
    let hex = w65c02_asm!(
        "
            lda #$2A
            sta $6000
        "
    );
    assert_eq!(bytes_at(hex, 0x8000), [0xA9, 0x2A, 0x8D, 0x00, 0x60]);
}

/// WAI is 0xCB, STP 0xDB, RMB3 0x37, SMB0 0x87, BBR7 0x7F and STZ zp
/// 0x64. W65C02S datasheet of 2022-04-08, table 5-2.
#[test]
fn the_instructions_new_to_the_w65c02s_are_assembled() {
    let hex = w65c02_asm!(
        "
        start:
            wai
            stp
            rmb3 $12
            smb0 $12
            bbr7 $12, start
            stz $10
        "
    );
    assert_eq!(
        bytes_at(hex, 0x8000),
        [0xCB, 0xDB, 0x37, 0x12, 0x87, 0x12, 0x7F, 0x12, 0xF7, 0x64, 0x10]
    );
}

/// The vectors of NMIB, RESB and BRK/IRQB are at 0xFFFA, 0xFFFC and
/// 0xFFFE. W65C02S datasheet of 2022-04-08, table 3-1.
#[test]
fn the_vectors_segment_goes_at_0xfffa() {
    let hex = w65c02_asm!(
        r#"
        nmi:
            rti
        reset:
            stp
        .segment "VECTORS"
            .word nmi, reset, nmi
        "#
    );
    let segments = segments(hex);
    let vectors = segments.iter().find(|s| s.addr == 0xFFFA).expect("a segment of vectors");
    assert_eq!(vectors.data, [0x00, 0x80, 0x01, 0x80, 0x00, 0x80]);
}

#[test]
fn the_base_option_moves_the_program() {
    let hex = w65c02_asm!(
        base = "0x0200",
        "
        here:
            jmp here
        "
    );
    assert_eq!(bytes_at(hex, 0x0200), [0x4C, 0x00, 0x02]);
}

/// ca65 takes an address under 0x100 as zero page unless told otherwise:
/// LDA zp is 0xA5 and LDA a 0xAD. W65C02S datasheet of 2022-04-08, table
/// 5-2.
#[test]
fn a_small_address_is_zero_page_unless_marked_absolute() {
    let hex = w65c02_asm!(
        "
            lda $0012
            lda a:$12
        "
    );
    assert_eq!(bytes_at(hex, 0x8000), [0xA5, 0x12, 0xAD, 0x12, 0x00]);
}

#[test]
fn memory_the_program_leaves_alone_has_no_record() {
    let hex = w65c02_asm!("nop");
    assert_eq!(segments(hex), [Segment { addr: 0x8000, data: vec![0xEA] }]);
}
