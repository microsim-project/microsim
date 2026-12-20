//! `microsim run`, as someone at a terminal uses it.

use std::process::{Command, Output};

fn microsim(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_microsim"))
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .args(args)
        .output()
        .unwrap()
}

fn stderr(output: &Output) -> String {
    String::from_utf8_lossy(&output.stderr).into_owned()
}

#[test]
fn what_the_firmware_sends_is_printed() {
    let output =
        microsim(&["run", "--chip", "atmega328p", "tests/firmware/hello.elf", "--uart", "38400"]);
    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(String::from_utf8_lossy(&output.stdout), "Hello from the ATmega328P!\n");
    // The firmware sleeps with interrupts off once it is done, 7.1 ms after
    // it starts. It starts 14 CK and 65 ms after power-on, typical at 5 V
    // (DS40002061B tables 9-2 and 9-6).
    assert!(stderr(&output).starts_with("halted after 72.1 ms"), "{}", stderr(&output));
}

/// The ATmega2560 prints on USART0, PE0 and PE1, and the ATmega32U4 and
/// ATmega16U2 on USART1, PD2 and PD3, their only one.
#[test]
fn the_other_avrs_print_on_their_first_usart() {
    for (chip, name) in
        [("atmega2560", "ATmega2560"), ("atmega32u4", "ATmega32U4"), ("atmega16u2", "ATmega16U2")]
    {
        let firmware = format!("tests/firmware/hello-{chip}.elf");
        let output = microsim(&["run", "--chip", chip, &firmware, "--uart", "38400"]);
        assert!(output.status.success(), "{chip}: {}", stderr(&output));
        let greeting = format!("Hello from the {name}!\n");
        assert_eq!(String::from_utf8_lossy(&output.stdout), greeting);
        assert!(stderr(&output).starts_with("halted after"), "{chip}: {}", stderr(&output));
    }
}

#[test]
fn a_serial_port_at_the_wrong_baud_rate_gets_a_warning() {
    let output =
        microsim(&["run", "--chip", "atmega328p", "tests/firmware/hello.elf", "--uart", "9600"]);
    assert!(output.status.success());
    assert!(stderr(&output).contains("framing errors. Is the baud rate 9600?"));
}

#[test]
fn a_run_ends_at_the_time_limit() {
    let output = microsim(&[
        "run",
        "--chip",
        "atmega328p",
        "../microchip/avr/tests/firmware/blink.elf",
        "--for",
        "20ms",
    ]);
    assert!(output.status.success());
    assert_eq!(stderr(&output), "stopped at the time limit, after 20.0 ms (320000 cycles)\n");
}

#[test]
fn the_pins_are_written_as_a_waveform() {
    let vcd = std::env::temp_dir().join(format!("microsim-cli-{}.vcd", std::process::id()));
    let output = microsim(&[
        "run",
        "--chip",
        "atmega328p",
        "../microchip/avr/tests/firmware/blink-sleep.elf",
        "--for",
        "1s",
        "--vcd",
        vcd.to_str().unwrap(),
        "--trace",
        "PB5,PD1",
    ]);
    assert!(output.status.success(), "{}", stderr(&output));
    let text = std::fs::read_to_string(&vcd).unwrap();
    std::fs::remove_file(&vcd).unwrap();
    assert!(text.contains("$var wire 1 ! PB5 $end\n$var wire 1 \" PD1 $end\n"), "{text}");
    // The run's end is the last timestamp.
    assert!(text.ends_with("#1000000000000\n"), "{text}");
}

#[test]
fn a_fault_ends_the_run_with_its_message() {
    let output = microsim(&[
        "run",
        "--chip",
        "stm32c031",
        "../st/stm32/tests/firmware/echo-no-wait-state.elf",
    ]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("FLASH_ACR LATENCY"), "{}", stderr(&output));
}

#[test]
fn firmware_for_another_architecture_is_refused() {
    let output = microsim(&["run", "--chip", "stm32c031", "tests/firmware/hello.elf"]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("different CPU architecture"), "{}", stderr(&output));
}

#[test]
fn an_unknown_pin_is_named_with_the_pins_there_are() {
    let output = microsim(&[
        "run",
        "--chip",
        "atmega328p",
        "tests/firmware/hello.elf",
        "--vcd",
        "unused.vcd",
        "--trace",
        "PZ9",
    ]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("no pin PZ9. Its pins are PB0, PB1,"), "{}", stderr(&output));
}

#[test]
fn the_w65c02s_board_runs_intel_hex() {
    let vcd = std::env::temp_dir().join(format!("microsim-cli-sbc-{}.vcd", std::process::id()));
    let output = microsim(&[
        "run",
        "--chip",
        "w65c02s-sbc",
        "../wdc/tests/firmware/blink.hex",
        "--for",
        "200ms",
        "--vcd",
        vcd.to_str().unwrap(),
        "--trace",
        "VIA.PB0",
    ]);
    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(stderr(&output), "stopped at the time limit, after 200.0 ms (200000 cycles)\n");
    let text = std::fs::read_to_string(&vcd).unwrap();
    std::fs::remove_file(&vcd).unwrap();
    // The board's clock is 1 MHz: PB0 toggles 50 ms apart.
    assert!(text.contains("#50065000000\n1!\n#100065000000\n0!\n"), "{text}");
}

#[test]
fn the_w65c02s_board_takes_no_elf() {
    let output = microsim(&["run", "--chip", "w65c02s-sbc", "tests/firmware/hello.elf"]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("the chip takes Intel HEX"), "{}", stderr(&output));
}

#[test]
fn what_the_w65c02s_board_sends_is_printed() {
    let output = microsim(&[
        "run",
        "--chip",
        "w65c02s-sbc",
        "../wdc/tests/firmware/echo.hex",
        "--uart",
        "19200",
    ]);
    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(String::from_utf8_lossy(&output.stdout), "Hello from the W65C02S!\n");
    // 24 bytes of about 555 µs each, and then the firmware waits in WAI
    // for a byte that never comes.
    assert_eq!(stderr(&output), "halted after 13.4 ms (13428 cycles): nothing more can happen\n");
}
