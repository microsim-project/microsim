//! The PY32L090's programs, on pins of its own.

use microsim_py32::py32l090;

use super::*;

impl Board {
    fn l090(program: &str) -> Board {
        Board::l090_wired(program, &[])
    }

    fn l090_wired(program: &str, wires: &[[&str; 2]]) -> Board {
        let mut b = Board::wired(py32l090::device(), &format!("py32l090-{program}"), wires);
        b.console = ["PB14", "PB13"];
        b.spi = ["PD0", "PD1", "PD3", "PD2"];
        b.i2c = ["PB4", "PB5"];
        b
    }
}

#[test]
fn gpio_delays_and_external_interrupts() {
    edges_and_delays(Board::l090("gpio"));
}

#[test]
fn the_uart_echoes_polled_by_interrupt_and_by_dma() {
    echo(Board::l090("uart"));
}

#[test]
fn the_spi_works_a_flash() {
    work_a_flash(Board::l090("spi"));
}

#[test]
fn the_i2c_works_an_eeprom() {
    work_an_eeprom(Board::l090("i2c"));
}

#[test]
fn it_answers_on_both_buses() {
    ask_a_target(Board::l090("target"));
}

#[test]
fn the_flash_is_programmed_and_then_protected() {
    program_and_protect(Board::l090("storage"), 64);
}

/// What USART1 sends LPUART1 receives, and the other way round, the LPUART on
/// the LSI's 32.768 kHz.
#[test]
fn the_usart_and_lpuart_work_with_each_other() {
    let mut b = Board::l090_wired("ports", &[["PB12", "PB8"], ["PB9", "PB11"]]);
    // AN1112 V1.1 section 8: writes of LPUART_CR3 need 5 cycles of its clock
    // between them, which HAL_LPUART_Receive_DMA does not leave for EIE and
    // DMAR.
    b.mcu.sim.allow(FindingKind::Busy);
    ports_talk(b);
}

/// TIM1 counts 1000 cycles of 72 MHz, 250 of them high, with a dead time of 72,
/// the PWM timer 1440, 360 of them high, and LPTIM2 32 cycles of the LSI.
/// TIM15 captures a wave of the bench's with a period of 700 µs.
#[test]
fn the_timers_make_and_measure_waves() {
    let mut b = Board::l090("pulses");
    let net = b.pin("PA6");
    let pa6 = b.drive(net, Drive::Low);
    b.run(Time::from_ms(40), move |cx, mut console| async move {
        console.expect("ready").await;
        for _ in 0..4 {
            cx.drive(pa6, Drive::High);
            cx.delay(Time::from_us(300)).await;
            cx.drive(pa6, Drive::Low);
            cx.delay(Time::from_us(400)).await;
        }
        assert!((9..=11).contains(&console.number("updates").await));
        assert!((699..=701).contains(&console.number("period").await));
    });
    let start = Time::from_ms(15);
    let (fast, lsi) = (1_000.0 / 72.0, 1e6 / 32_768.0);
    for (pin, period, width, tolerance) in [
        ("PC12", fast, 250.0 / 72.0 - 1.0, 0.001),
        ("PC10", fast, 750.0 / 72.0 - 1.0, 0.001),
        ("PC1", 20.0, 5.0, 0.001),
        ("PC2", 20.0, 15.0, 0.001),
        ("PD2", 1_000.0, 250.0, 0.1),
        ("PC8", 32.0 * lsi, 16.0 * lsi, 1.0),
    ] {
        let got = period_and_width(&b.changes(pin, start));
        assert_near(got.0, period, tolerance);
        assert_near(got.1, width, tolerance);
    }
}

/// VREFBUF is 2.048 V, and needs 1 µF on PA0: PY32L090 Reference Manual V0.2
/// chapter 34.
#[test]
fn the_analogue_parts_measure_convert_and_amplify() {
    let mut b = Board::l090("senses");
    let (vrefp, gnd) = (b.mcu.nets().find("VREFP").unwrap(), b.mcu.rails.gnd);
    b.mcu.sim.source_add(vrefp, gnd, 3.3);
    b.supply("PA2", 0.825);
    b.supply("PA3", 1.25);
    let wires = [["PC6", "PC2"], ["PC8", "PC1"]].map(|ends| ends.map(|name| b.pin(name)));
    let pa0 = b.pin("PA0");
    let mut bench = b.mcu.sim.build(b.bench);
    for ends in wires {
        bench.element_add(Element::Resistor { ends, resistance: Resistance::from_ohms(100) });
    }
    let capacitance = Capacitance::from_nf(1_000);
    bench.element_add(Element::Capacitor { ends: [pa0, gnd], capacitance });
    let net = b.pin("PD0");
    let pd0 = b.drive(net, Drive::Low);
    b.run(Time::from_ms(90), move |cx, mut console| async move {
        for reference in [3.3, 2.048] {
            for volts in [0.825, 1.25, 1.65, 0.825, 1.25, 1.65] {
                let result = f64::from(console.number("adc").await);
                assert_near(result, 4096.0 * volts / reference, 4.0);
            }
        }
        console.expect("low").await;
        cx.drive(pd0, Drive::High);
        console.expect("high").await;
    });
}

/// LPTIM1 counts to 50 at 32.768 kHz / 32, after 3 cycles to enable it and 3 to
/// start: PY32L090 Reference Manual V0.2 sections 24.3.11 and 24.3.6. The
/// wake-up timer counts 103 cycles of 32.768 kHz / 16, and the alarm comes
/// within two seconds of 3328 cycles.
#[test]
fn it_runs_with_little_power() {
    let mut b = Board::l090("modes");
    let [pa0, pa1] = ["PA0", "PA1"].map(|name| b.pin(name));
    let pa0 = b.drive(pa0, Drive::High);
    let pa1 = b.drive(pa1, Drive::Low);
    let pa5 = b.pin("PA5");
    b.run(Time::from_ms(800), move |cx, mut console| async move {
        console.expect("ready").await;
        cx.delay(Time::from_ms(5)).await;
        assert_eq!(cx.level(pa5), Level::Low, "in Stop mode");
        cx.drive(pa0, Drive::Low);
        for line in ["pin", "lptim", "timer", "alarm", "run", "dog", "watchdog", "standby"] {
            console.expect(line).await;
        }
        cx.delay(Time::from_ms(5)).await;
        cx.drive(pa1, Drive::High);
        console.expect("woken").await;
    });
    let changes = b.changes("PA5", Time::from_ms(4));
    let lows: Vec<_> = changes
        .windows(2)
        .filter(|pair| pair[0].1 == Level::Low && pair[1].1 == Level::High)
        .map(|pair| us(pair[1].0 - pair[0].0) / 1_000.0)
        .collect();
    let [_, lptim, timer, alarm, blinks @ ..] = &lows[..] else { panic!("{changes:?}") };
    assert_near(*lptim, 56.0 / 1.024, 0.5);
    assert_near(*timer, 103.0 / 2.048, 0.5);
    assert!((90.0..210.0).contains(alarm), "{alarm} ms");
    assert_eq!(blinks.len(), 3, "{blinks:?}");
    for blink in blinks {
        assert_near(*blink, 3.0, 0.1);
    }
}

/// A dark dot has a third of the voltage of a lit one: PY32L090 Reference
/// Manual V0.2 section 16.3.5.
#[test]
fn the_lcd_controller_lights_dots() {
    light_dots(Board::l090("panel"), ["PA13", "PA14", "PA15", "PB0"], ["PB5", "PB6"]);
}
