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
    let output = microsim(&[
        "run",
        "--chip",
        "ATmega328P-AU",
        "tests/firmware/hello.elf",
        "--uart",
        "38400",
    ]);
    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(String::from_utf8_lossy(&output.stdout), "Hello from the ATmega328P!\n");
    // The firmware sleeps with interrupts off once it is done, 7.1 ms after
    // it starts. It starts 14 CK and 64 ms after power-on, 8K cycles of the
    // watchdog oscillator (DS40002061B tables 9-2 and 9-6).
    assert!(stderr(&output).starts_with("halted after 71.1 ms"), "{}", stderr(&output));
}

/// The ATmega2560 prints on USART0, PE0 and PE1, and the ATmega32U4 and
/// ATmega16U2 on USART1, PD2 and PD3, their only one.
#[test]
fn the_other_avrs_print_on_their_first_usart() {
    for (chip, part, name) in [
        ("atmega2560", "ATmega2560-16AU", "ATmega2560"),
        ("atmega32u4", "ATmega32U4-AU", "ATmega32U4"),
        ("atmega16u2", "ATmega16U2-AU", "ATmega16U2"),
    ] {
        let firmware = format!("tests/firmware/hello-{chip}.elf");
        let output = microsim(&["run", "--chip", part, &firmware, "--uart", "38400"]);
        assert!(output.status.success(), "{chip}: {}", stderr(&output));
        let greeting = format!("Hello from the {name}!\n");
        assert_eq!(String::from_utf8_lossy(&output.stdout), greeting);
        assert!(stderr(&output).starts_with("halted after"), "{chip}: {}", stderr(&output));
    }
}

#[test]
fn a_serial_port_at_the_wrong_baud_rate_gets_a_warning() {
    let output =
        microsim(&["run", "--chip", "ATmega328P-AU", "tests/firmware/hello.elf", "--uart", "9600"]);
    assert!(output.status.success());
    assert!(stderr(&output).contains("framing errors. Is the baud rate 9600?"));
}

#[test]
fn a_run_ends_at_the_time_limit() {
    let output = microsim(&[
        "run",
        "--chip",
        "ATmega328P-AU",
        "../avr/tests/firmware/blink.elf",
        "--for",
        "20ms",
        "--seed",
        "3",
    ]);
    assert!(output.status.success());
    let expected = "stopped at the time limit, after 20.0 ms (320000 cycles, seed 3)\n";
    assert_eq!(stderr(&output), expected);
}

/// The STM32C031's tRSTTEMPO lies anywhere from 270 µs to 500 µs, so when
/// the firmware first runs follows from the seed. A run without one gets a
/// new seed, and shows it.
#[test]
fn a_run_is_the_same_for_the_same_seed_and_shows_its_seed() {
    let vcd = std::env::temp_dir().join(format!("microsim-cli-seed-{}.vcd", std::process::id()));
    let run = |seed: Option<&str>| {
        let mut args = vec!["run", "--chip", "STM32C031C6T", "--trace", "PA5"];
        args.extend(["--vcd", vcd.to_str().unwrap()]);
        args.extend(["../stm32/tests/firmware/blink.elf", "--for", "1ms"]);
        args.extend(seed.map(|seed| ["--seed", seed]).into_iter().flatten());
        let output = microsim(&args);
        assert!(output.status.success(), "{}", stderr(&output));
        let waveform = std::fs::read_to_string(&vcd).unwrap();
        std::fs::remove_file(&vcd).unwrap();
        (waveform, stderr(&output))
    };
    let first = run(Some("11"));
    assert!(first.1.ends_with(", seed 11)\n"), "{}", first.1);
    assert_eq!(run(Some("11")), first);
    assert_ne!(run(Some("12")).0, first.0, "another seed, another start");
    let (_, chosen) = run(None);
    let seed = chosen.rsplit_once("seed ").unwrap().1.trim_end().trim_end_matches(')');
    assert!(seed.parse::<u64>().is_ok(), "{chosen}");
    assert_eq!(run(Some(seed)).1, chosen, "the seed shown repeats the run");
}

#[test]
fn the_pins_are_written_as_a_waveform() {
    let vcd = std::env::temp_dir().join(format!("microsim-cli-{}.vcd", std::process::id()));
    let output = microsim(&[
        "run",
        "--chip",
        "ATmega328P-AU",
        "../avr/tests/firmware/blink-sleep.elf",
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
        "STM32C031C6T",
        "../stm32/tests/firmware/echo-no-wait-state.elf",
    ]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("FLASH_ACR LATENCY"), "{}", stderr(&output));
}

/// ch32fun's printf() writes to the debug module by default, and its example
/// prints how many of SysTick's interrupts a delay of 500 ms took.
#[test]
fn what_ch32fun_prints_through_the_debug_module_is_printed() {
    let firmware = "../ch32/tests/third_party/ch32fun-systick-debugprintf.elf";
    // The program waits 100 ms before it prints, after a power-on reset of 1 to
    // 21 ms, which the seed decides: CH32V003DS0 V1.8 table 3-4. It prints
    // again 500 ms later.
    let run = ["run", "--chip", "CH32V003F4P6", firmware, "--swio", "--for", "300ms"];
    let output = microsim(&run);
    assert!(output.status.success(), "{}", stderr(&output));
    let text = String::from_utf8_lossy(&output.stdout).into_owned();
    let start = "\n\nsystick_irq example\ninitializing systick...done.\nBeginning Loop...\n";
    assert_eq!(text, start, "{}", stderr(&output));
}

#[test]
fn a_part_without_swio_is_refused() {
    let firmware = "../stm32/tests/firmware/blink.elf";
    let output = microsim(&["run", "--chip", "STM32C031C6T", firmware, "--swio"]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("has no SWIO pin"), "{}", stderr(&output));
}

/// ch32fun's blink has PC0 high for 250 ms and then low.
#[test]
fn a_ch32v003_blinks_into_a_vcd_file() {
    let vcd = std::env::temp_dir().join(format!("microsim-cli-ch32-{}.vcd", std::process::id()));
    let blink = "../ch32/tests/third_party/ch32fun-blink.elf";
    let mut args = vec!["run", "--chip", "CH32V003F4P6", blink, "--for", "300ms"];
    args.extend(["--trace", "PC0", "--vcd", vcd.to_str().unwrap()]);
    let output = microsim(&args);
    assert!(output.status.success(), "{}", stderr(&output));
    let waveform = std::fs::read_to_string(&vcd).unwrap();
    std::fs::remove_file(&vcd).unwrap();
    let edges = |level: char| waveform.lines().filter(|line| line.starts_with(level)).count();
    assert_eq!((edges('1'), edges('0')), (1, 2), "{waveform}");
}

#[test]
fn firmware_for_another_architecture_is_refused() {
    let output = microsim(&["run", "--chip", "stm32c031c6t", "tests/firmware/hello.elf"]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("different CPU architecture"), "{}", stderr(&output));
}

#[test]
fn an_unknown_pad_is_named_with_the_pads_there_are() {
    let output = microsim(&[
        "run",
        "--chip",
        "ATmega328P-AU",
        "tests/firmware/hello.elf",
        "--vcd",
        "unused.vcd",
        "--trace",
        "PZ9",
    ]);
    assert_eq!(output.status.code(), Some(1));
    assert!(
        stderr(&output).contains("no pad PZ9. Its pads are ADC6, ADC7, PB0, PB1,"),
        "{}",
        stderr(&output)
    );
}

/// A chip's name alone is not a part, as it does not say which package.
#[test]
fn a_chips_name_is_refused_with_its_parts() {
    let output = microsim(&["run", "--chip", "atmega2560", "tests/firmware/hello.elf"]);
    assert_eq!(output.status.code(), Some(1));
    assert!(
        stderr(&output).contains("no part is called atmega2560. Close to it: ATmega2560-16AU"),
        "{}",
        stderr(&output)
    );
}

/// The STM32C031's USART1 has RX on several pads, so the pins have to be
/// given: PA3 and PA2 carry USART2's RX and TX, DS13867 rev 4 tables 13 to
/// 20.
#[test]
fn a_usart_on_several_pads_needs_its_pins_given() {
    let echo = "../stm32/tests/firmware/echo.elf";
    let output = microsim(&["run", "--chip", "STM32C031C6T", echo, "--uart", "115200"]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("give the pins with --uart-pins"), "{}", stderr(&output));

    let pins = ["--uart-pins", "PA3,PA2", "--for", "10ms"];
    let args = ["run", "--chip", "STM32C031C6T", echo, "--uart", "115200"];
    let output = microsim(&[&args[..], &pins[..]].concat());
    assert!(output.status.success(), "{}", stderr(&output));
}

/// `hello.c` is built with Nordic's nrfx, whose start-up code reads words of
/// the FICR that no document has. It prints once the 32 MHz and the 32.768 kHz
/// crystal oscillate, the latter after 0.25 s (4413_417 v1.11 section 5.4.4.3).
/// UARTE0 is on the pins of the firmware's choice, here TX and RX of a XIAO
/// nRF52840.
#[test]
fn an_nrf52840_runs_firmware_built_with_nrfx() {
    let hello = "../nrf/tests/firmware/hello.elf";
    let args = ["run", "--chip", "nRF52840-QIAA-F", hello, "--uart", "1000000"];
    let output = microsim(&[&args[..], &["--uart-pins", "P1.12,P1.11"]].concat());
    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(String::from_utf8_lossy(&output.stdout), "Hello from the nRF52840!\n");

    let output = microsim(&args);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("give the pins with --uart-pins"), "{}", stderr(&output));
}

/// `hello.c` is built with NXP's MCUXpresso SDK. USART0 is Flexcomm 0, whose
/// lines are on several pins and are other functions' too. The VFBGA59 has no
/// pins for the 32 kHz crystal.
#[test]
fn an_lpc55s69_runs_firmware_built_with_the_sdk() {
    let hello = "../lpc/tests/firmware/hello.elf";
    let args = |chip| ["run", "--chip", chip, hello, "--uart", "115200"];
    let pins = ["--uart-pins", "PIO0_29,PIO0_30", "--for", "10ms"];
    for chip in ["LPC55S69JBD100", "LPC55S69JEV59"] {
        let output = microsim(&[&args(chip)[..], &pins[..]].concat());
        assert!(output.status.success(), "{}", stderr(&output));
        assert_eq!(String::from_utf8_lossy(&output.stdout), "Hello from the LPC55S69\r\n");
    }

    let output = microsim(&args("LPC55S69JBD100"));
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("give the pins with --uart-pins"), "{}", stderr(&output));
}
