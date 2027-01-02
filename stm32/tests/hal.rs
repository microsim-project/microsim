//! Programs that drive the peripherals of the STM32C031, the STM32G071 and the
//! STM32U5 through ST's HAL.
//!
//! Each checks what the HAL returns and reports on USART2, or on LPUART1 with
//! the STM32U5. The tests work at the pins, with that console among them.
//! They are in `c031`, `g071`, `u535`, `u545`, `u575`, `u5a5` and `u5a9`, by
//! the chip they run on. Rebuild the programs with `tests/hal/build.sh`.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_8};
use std::sync::mpsc;

use microsim_arm::{Cpu, v8m};
use microsim_core::chip::{Core, Standalone};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Quantity, Stop, TaskCx, Time};
use microsim_core::{ComponentId, FindingKind};
use microsim_devices::serial::SerialPort;
use microsim_devices::usb::Host;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::audio::{mp34dt05a, pcm5102a};
use microsim_parts::display::{Rgb, nhd_480272ef};
use microsim_parts::memory::{
    aps512xxn, as6c62256, eeprom_24xx, mt45w4mw16bcgb, sd_card, w25q16jv, w29n01hv,
};
use microsim_parts::usb::keyboard;
use microsim_proto::{spi, usb};
use microsim_stm32::{
    Config, Description, Param, stm32c031, stm32g071, stm32u5a9, stm32u535, stm32u545, stm32u575,
};

use crate::u5a5_firmware::host_and_device;
use crate::u545_firmware::{serial_echo, serial_echo_from};

/// A chip that the programs are built for.
struct Chip<C: Core> {
    name: &'static str,
    new: fn() -> Standalone<C>,
    /// The clock that `start` sets, in MHz.
    mhz: f64,
    /// The pin whose wave `timers` captures.
    captured: &'static str,
}

const C031: Chip<Cpu> =
    Chip { name: "stm32c031", new: || chip(stm32c031::device()), mhz: 48.0, captured: "PA4" };
const G071: Chip<Cpu> =
    Chip { name: "stm32g071", new: || chip(stm32g071::device()), mhz: 64.0, captured: "PA4" };
/// The U545's programs run on it too, as they use nothing that it lacks.
const U535: Chip<v8m::Cpu> =
    Chip { name: "stm32u545", new: || chip(stm32u535::device()), mhz: 160.0, captured: "PA6" };
const U545: Chip<v8m::Cpu> =
    Chip { name: "stm32u545", new: || chip(stm32u545::device()), mhz: 160.0, captured: "PA6" };

/// The one without the SMPS, whose package has PB9, and so all that the DCMI
/// needs.
const U545_LDO: Chip<v8m::Cpu> =
    Chip { new: || chip(Box::leak(Box::new(stm32u545::part("STM32U545RET").unwrap()))), ..U545 };

const U575: Chip<v8m::Cpu> =
    Chip { name: "stm32u575", new: || chip(stm32u575::device()), mhz: 160.0, captured: "PA6" };

const U5A5: Chip<v8m::Cpu> =
    Chip { name: "stm32u5a5", new: crate::u5a5_firmware::board, mhz: 160.0, captured: "PA6" };

const U5A9: Chip<v8m::Cpu> = Chip {
    name: "stm32u5a9",
    new: || crate::u5a5_firmware::board_with(stm32u5a9::device()),
    ..U5A5
};

/// A chip with typical parameters, with the core type that suits it.
fn chip<C: Core>(device: &'static Description) -> Standalone<C>
where
    Config: Into<C::Config>,
{
    Standalone::new(Config::new(device).params(Param::Typical)).unwrap()
}

/// Tests in `module`, each a function of the chip that runs it on `chip`.
macro_rules! tests_on {
    ($module:ident, $chip:ident, $($test:ident),* $(,)?) => {
        mod $module {
            $(#[test]
            fn $test() {
                super::$test(&super::$chip)
            })*
        }
    };
}

tests_on!(
    c031,
    C031,
    gpio_delays_and_external_interrupts,
    a_usart_echoes_polled_by_interrupt_and_by_dma,
    the_spi_reads_a_flash_polled_by_interrupt_by_dma_and_as_a_receiver,
    the_spi_works_on_one_wire_with_nss_pulses_and_in_ti_mode,
    an_spi_target_answers_by_interrupt,
    the_i2c_works_an_eeprom_polled_by_interrupt_and_by_dma,
    the_timers_make_and_measure_waves,
    stop_mode_ends_by_a_pin_and_the_rtc,
    the_rtc_passes_midnight_the_crc_sums_and_the_window_watchdog_resets,
);

// The G071's DMA has no model. Its RTC reports ES0418 rev 6 erratum 2.10.1
// when the calendar program sets the time and then the date, though the HAL
// waits for RSF in between, as the erratum's workaround says.
tests_on!(
    g071,
    G071,
    gpio_delays_and_external_interrupts,
    the_spi_works_on_one_wire_with_nss_pulses_and_in_ti_mode,
    an_spi_target_answers_by_interrupt,
    the_timers_make_and_measure_waves,
    stop_mode_ends_by_a_pin_and_the_rtc,
    the_second_spi_and_i2c_work_polled_and_by_interrupt,
    the_lpuart_echoes_polled_and_by_interrupt,
    the_lptims_make_a_wave_and_count_milliseconds,
    the_rtc_wakes_rings_alarm_b_and_a_tamper_erases_the_backup_registers,
);

tests_on!(
    u535,
    U535,
    gpio_delays_and_external_interrupts,
    a_usart_echoes_polled_by_interrupt_and_by_dma,
    the_spi_reads_a_flash_polled_by_interrupt_by_dma_and_as_a_receiver,
    an_spi_target_answers_by_interrupt,
    the_i2c_works_an_eeprom_polled_by_interrupt_and_by_dma,
    the_timers_make_and_measure_waves,
    stop_mode_ends_by_a_pin_and_the_rtc,
);

tests_on!(
    u545,
    U545,
    gpio_delays_and_external_interrupts,
    a_usart_echoes_polled_by_interrupt_and_by_dma,
    the_spi_reads_a_flash_polled_by_interrupt_by_dma_and_as_a_receiver,
    an_spi_target_answers_by_interrupt,
    the_i2c_works_an_eeprom_polled_by_interrupt_and_by_dma,
    the_timers_make_and_measure_waves,
    stop_mode_ends_by_a_pin_and_the_rtc,
    the_sdmmc_works_a_card_polled_by_dma_and_by_interrupt,
    the_sai_plays_and_the_digital_filters_listen,
    the_usb_is_the_host_of_a_keyboard,
);

tests_on!(u545_ldo, U545_LDO, the_dcmi_captures_frames_and_the_pssi_sends_and_receives);

tests_on!(
    u575,
    U575,
    the_otg_fs_is_a_serial_port,
    the_dma2d_draws_with_an_sram_on_the_fsmc_and_a_flash_through_the_octospim,
    a_psram_on_the_fsmc_is_read_and_written_in_bursts,
    a_nand_flash_on_the_fsmc_keeps_pages,
    the_usb_is_the_host_of_a_keyboard,
);

tests_on!(
    u5a5,
    U5A5,
    the_usart6_echoes_and_the_i2c5_works_an_eeprom,
    the_adcs_convert_together,
    the_otg_hs_is_a_serial_port_at_full_speed,
    the_otg_hs_is_a_serial_port_at_high_speed,
    the_otg_hs_is_the_host_of_another_chip,
    the_usb_is_the_host_of_a_keyboard,
);

tests_on!(u5a9, U5A9, the_ltdc_shows_a_psram_and_the_gfxmmu_on_a_panel);

/// The other end of the console.
struct Console(SerialPort);

impl Console {
    /// The next line. A program that fails says `failed at line` and stops.
    async fn line(&mut self) -> String {
        let mut line = String::new();
        loop {
            match self.0.bytes_receive(1).await[0] {
                b'\n' => return line,
                byte => line.push(char::from(byte)),
            }
        }
    }

    #[track_caller]
    fn expect(&mut self, line: &str) -> impl Future<Output = ()> {
        let caller = std::panic::Location::caller();
        async move {
            let got = self.line().await;
            assert_eq!(got, line, "at {caller}");
        }
    }

    /// The number after `name` in the next line.
    async fn number(&mut self, name: &str) -> u32 {
        let line = self.line().await;
        let number = line.strip_prefix(name).and_then(|rest| rest.trim_start().parse().ok());
        number.unwrap_or_else(|| panic!("{line:?} is not {name:?} and a number"))
    }
}

/// A chip with a program, and what is around it.
struct Board<C: Core> {
    mcu: Standalone<C>,
    bench: ComponentId,
}

impl<C: Core> Board<C> {
    fn new(chip: &Chip<C>, program: &str) -> Board<C> {
        let directory = env!("CARGO_MANIFEST_DIR");
        let path = format!("{directory}/tests/hal/{}-{program}.elf", chip.name);
        let mut mcu = (chip.new)();
        mcu.load(&elf_parse(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        Board { mcu, bench }
    }

    fn pin(&self, name: &str) -> NetId {
        self.mcu.pad(name).unwrap()
    }

    /// Drive `net` from the bench.
    fn drive(&mut self, net: NetId, drive: Drive) -> DriverId {
        let driver = self.mcu.sim.build(self.bench).driver_add(net, Electrical::PLACEHOLDER);
        self.mcu.sim.drive(driver, drive);
        driver
    }

    fn port(&mut self, tx: &str, rx: &str, baud: u64) -> SerialPort {
        let (tx, rx) = (self.pin(tx), self.pin(rx));
        SerialPort::new(&mut self.mcu.sim.build(self.bench), rx, tx, baud)
    }

    /// Run `session` with the console on PA2 and PA3 until it ends, which has
    /// to be before `end`.
    #[track_caller]
    fn run<F>(&mut self, end: Time, session: impl FnOnce(TaskCx, Console) -> F)
    where
        F: Future<Output = ()> + Send + 'static,
    {
        let console = Console(self.port("PA2", "PA3", 115_200));
        let task = self.mcu.sim.build(self.bench).spawn(|cx| session(cx, console));
        assert_eq!(self.mcu.run_until(end), Ok(Stop::Deadline));
        assert!(self.mcu.sim.result_take(&task).is_some(), "the session has not ended by {end}");
    }

    /// Put a W25Q16JV, which holds "Microsim", on the pins of /CS, SCK, MOSI
    /// and MISO. HAL_SPI_Transmit reads SPI_DR at its end, to clear OVR, and
    /// RXFIFO may be empty by then. It ignores the value, so this allows that
    /// finding.
    fn flash_add(&mut self, [cs, clk, di, r#do]: [&str; 4]) {
        self.mcu.sim.allow(FindingKind::UndefinedRegister);
        let [wp, hold] = ["WP", "HOLD"].map(|name| self.mcu.sim.net_add(name));
        self.drive(wp, Drive::High);
        self.drive(hold, Drive::High);
        let [cs, clk, di, r#do] = [cs, clk, di, r#do].map(|name| self.pin(name));
        self.flash_wire([cs, clk, di, r#do, wp, hold]);
    }

    /// Put a W25Q16JV, which holds "Microsim", on the nets of /CS, CLK and IO0
    /// to IO3.
    fn flash_wire(&mut self, [cs, clk, di, r#do, wp, hold]: [NetId; 6]) {
        self.drive(cs, Drive::PullUp);
        let pins = w25q16jv::Pins { cs, clk, di, r#do, wp, hold };
        let u2 = self.mcu.sim.component_add("U2", Some("W25Q16JV"));
        self.mcu.sim.rails_set(u2, self.mcu.rails);
        let (part, timing) = (w25q16jv::Part::Iq, w25q16jv::Timing::MAX_3V0);
        w25q16jv::add(&mut self.mcu.sim.build(u2), pins, part, timing, b"Microsim");
    }

    /// Put an SD card, which starts with "Microsim", with pull-ups on CMD and
    /// DAT0 to DAT3.
    fn card_add(&mut self, clk: &str, cmd: &str, dat: [&str; 4]) -> sd_card::SdCard {
        let (clk, cmd, dat) = (self.pin(clk), self.pin(cmd), dat.map(|name| self.pin(name)));
        for net in [cmd].into_iter().chain(dat) {
            self.drive(net, Drive::PullUp);
        }
        let j1 = self.mcu.sim.component_add("J1", Some("SDHC"));
        self.mcu.sim.rails_set(j1, self.mcu.rails);
        let pins = sd_card::Pins { clk, cmd, dat };
        // Fast, as CK runs meanwhile and that takes long to simulate.
        let [access, program, erase, initialisation] = [20, 100, 1_000, 1_000].map(Time::from_us);
        let timing =
            sd_card::Timing { access, program, erase, initialisation, ..sd_card::Timing::TYPICAL };
        let sim = &mut self.mcu.sim.build(j1);
        sd_card::add(sim, pins, sd_card::SDHC_MIN, timing, b"Microsim")
    }

    /// Put a 24LC256 with pull-ups on SCL and SDA.
    fn add_eeprom(&mut self, scl: &str, sda: &str) -> eeprom_24xx::Eeprom {
        let (scl, sda) = (self.pin(scl), self.pin(sda));
        self.drive(scl, Drive::PullUp);
        self.drive(sda, Drive::PullUp);
        let [a0, a1, a2, wp] = ["A0", "A1", "A2", "EEPROM_WP"].map(|name| {
            let net = self.mcu.sim.net_add(name);
            self.drive(net, Drive::Low);
            net
        });
        let u3 = self.mcu.sim.component_add("U3", Some("24LC256"));
        self.mcu.sim.rails_set(u3, self.mcu.rails);
        let size = eeprom_24xx::Size::Kbit256;
        let pins = eeprom_24xx::Pins { a0, a1, a2, scl, sda, wp };
        let memory = vec![0xFF; size.bytes()];
        let timing = eeprom_24xx::Timing::VCC_2V5;
        eeprom_24xx::add(&mut self.mcu.sim.build(u3), pins, size, timing, memory)
    }

    /// Put an MP34DT05-A that hears a constant pressure of `pascals`, with L/R
    /// at ground.
    fn microphone_add(&mut self, clk: &str, dout: &str, pascals: f64) -> mp34dt05a::Mp34dt05a {
        let (clk, dout) = (self.pin(clk), self.pin(dout));
        let sound = Quantity::new(&self.mcu.sim, pascals);
        let mic = self.mcu.sim.component_add("MIC", Some("MP34DT05-A"));
        self.mcu.sim.rails_set(mic, self.mcu.rails);
        let pins = mp34dt05a::Pins { lr: self.mcu.rails.gnd, clk, dout };
        let sim = &mut self.mcu.sim.build(mic);
        mp34dt05a::add(sim, pins, mp34dt05a::Timing::LONGEST, sound)
    }

    /// Put a PCM5102A, which makes its clock from BCK, and return its outputs.
    fn dac_add(&mut self, [bck, lrck, din]: [&str; 3]) -> [NetId; 2] {
        let [bck, lrck, din] = [bck, lrck, din].map(|name| self.pin(name));
        let [outl, outr] = ["OUTL", "OUTR"].map(|name| self.mcu.sim.net_add(name));
        let rails = self.mcu.rails;
        let u4 = self.mcu.sim.component_add("U4", Some("PCM5102A"));
        self.mcu.sim.rails_set(u4, rails);
        let [high, low] = ["XSMT", "DAC_LOW"].map(|name| self.mcu.sim.net_add(name));
        self.drive(high, Drive::High);
        self.drive(low, Drive::Low);
        let pins = pcm5102a::Pins {
            bck,
            lrck,
            din,
            sck: low,
            fmt: low,
            flt: low,
            demp: low,
            xsmt: high,
            cpvdd: rails.vcc,
            cpgnd: rails.gnd,
            dgnd: rails.gnd,
            outl,
            outr,
        };
        pcm5102a::add(&mut self.mcu.sim.build(u4), pins);
        [outl, outr]
    }

    /// Have `to` follow `from`, as a wire does.
    fn wire_add(&mut self, from: &str, to: &str) {
        let (from, to) = (self.pin(from), self.pin(to));
        let wire = self.drive(to, Drive::Low);
        self.mcu.sim.build(self.bench).spawn(move |cx| async move {
            loop {
                let high = cx.level(from) == Level::High;
                cx.drive(wire, if high { Drive::High } else { Drive::Low });
                cx.changed(from).await;
            }
        });
    }

    /// The changes of a pin's level after `start`.
    fn changes(&self, name: &str, start: Time) -> Vec<(Time, Level)> {
        let history = self.mcu.nets().history(self.pin(name));
        history.iter().copied().filter(|&(at, _)| at > start).collect()
    }
}

fn us(time: Time) -> f64 {
    time.as_ps() as f64 / 1e6
}

/// The period of a pin and how long it is high in it, in µs, from its last
/// three changes.
fn period_and_width(changes: &[(Time, Level)]) -> (f64, f64) {
    let last = changes.iter().rposition(|&(_, level)| level == Level::High).unwrap();
    let [(rise, Level::High), (fall, Level::Low), (next, _)] = changes[last - 2..=last] else {
        panic!("not a square wave: {changes:?}");
    };
    (us(next - rise), us(fall - rise))
}

#[track_caller]
fn assert_near(value: f64, expected: f64, tolerance: f64) {
    assert!((value - expected).abs() <= tolerance, "{value} is not {expected} ± {tolerance}");
}

/// `HAL_Delay` waits for a tick more than it is asked to. EXTI's interrupts
/// call the callback at each edge of a pin.
fn gpio_delays_and_external_interrupts<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "gpio");
    let pins = [b.pin("PB3"), b.pin("PA12")];
    let [pb3, pa12] = pins.map(|net| b.drive(net, Drive::High));
    b.run(Time::from_ms(50), move |cx, mut console| async move {
        console.expect("ready").await;
        for driver in [pb3, pa12] {
            for drive in [Drive::Low, Drive::High] {
                cx.delay(Time::from_ms(1)).await;
                cx.drive(driver, drive);
            }
        }
        console.expect("edges 22").await;
        console.expect("done").await;
    });
    let toggles = b.changes("PA6", Time::ZERO);
    let levels: Vec<_> = toggles.iter().map(|&(_, level)| level).collect();
    let (high, low) = (Level::High, Level::Low);
    // Low as an output, the four edges, and off.
    assert_eq!(levels, [low, high, low, high, low, Level::Floating]);
    let blinks = b.changes("PA5", Time::ZERO);
    for pair in blinks[2..11].windows(2) {
        assert_near(us(pair[1].0 - pair[0].0), 3_000.0, 20.0);
    }
}

fn a_usart_echoes_polled_by_interrupt_and_by_dma<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "uart");
    let mut port = b.port("PA9", "PA10", 1_000_000);
    b.run(Time::from_ms(30), |cx, mut console| async move {
        for (way, text) in [
            ("polled", b"by hand!"),
            ("interrupt", b"by call!"),
            ("dma", b"by wire!"),
            ("fifo", b"by queue"),
        ] {
            console.expect(way).await;
            cx.delay(Time::from_us(100)).await;
            port.send(text).await;
            assert_eq!(port.bytes_receive(8).await, text, "{way}");
        }
        console.expect("done").await;
    });
}

fn the_spi_reads_a_flash_polled_by_interrupt_by_dma_and_as_a_receiver<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "spi");
    b.flash_add(["PA4", "PA5", "PA7", "PA6"]);
    b.run(Time::from_ms(20), |_, mut console| async move {
        // W25Q16JV data sheet revision M section 8.1.1: EFh, and 15h for 16
        // Mbit.
        for line in ["maker 239", "capacity 21", "polled", "interrupt", "dma", "receiver"] {
            console.expect(line).await;
        }
    });
}

/// HAL_SD_Init has the card in four-line mode, and the last read is in
/// high-speed mode. HAL_SD_Init reads the second word of the SCR right after
/// the first, when it is not in the FIFO yet (RM0456 rev 7 section 31.10.11,
/// RXFIFOE). It ignores the value, so this allows that finding.
fn the_sdmmc_works_a_card_polled_by_dma_and_by_interrupt<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "sd");
    let card = b.card_add("PC12", "PD2", ["PC8", "PC9", "PC10", "PC11"]);
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    b.run(Time::from_ms(80), |_, mut console| async move {
        // Speed Class 2 has the code 1.
        for line in ["type 1", "blocks 4211712", "width 2", "class 1", "first 77"] {
            console.expect(line).await;
        }
        for line in ["polled", "dma", "linked", "interrupt", "aborted", "done"] {
            console.expect(line).await;
        }
    });
    let findings: Vec<_> = b.mcu.sim.findings().iter().map(|finding| finding.by).collect();
    assert_eq!(findings, ["SDMMC_FIFOR with an empty FIFO"]);
    let byte = |seed: usize, n: usize| ((n * 7) ^ (n >> 8) ^ seed) as u8;
    for (address, seed) in [(20, 2), (30, 3), (40, 4)] {
        let written: Vec<u8> =
            (address..address + 3).flat_map(|block| card.block(&mut b.mcu.sim, block)).collect();
        assert!(written.iter().enumerate().all(|(n, &have)| have == byte(seed, n)));
    }
    let erased = [10, 11].map(|block| card.block(&mut b.mcu.sim, block));
    assert_eq!(erased, [[0; 512]; 2]);
    assert_ne!(card.block(&mut b.mcu.sim, 12), [0; 512]);
}

/// What is played is half of full scale on the left, and minus a quarter on the
/// right. The samples have the gains of their filters (RM0456 rev 7 sections
/// 39.7 and 40.7): a Sinc4 that decimates by 32 has one of 2^20, and a Sinc3 by
/// 64, with 12 dB, too.
fn the_sai_plays_and_the_digital_filters_listen<C: Core>(chip: &Chip<C>) {
    /// What part of full scale 1 Pa is, for the microphones.
    const PASCAL: f64 = 0.050_118_7 * FRAC_1_SQRT_2;
    let mut b = Board::new(chip, "sound");
    // The DAC needs 3.1 V at least.
    b.mcu.volts_set(3.3);
    let out = b.dac_add(["PA8", "PA9", "PA10"]);
    b.wire_add("PA10", "PB5");
    let voice = b.microphone_add("PB3", "PB4", 2.0);
    let motor = b.microphone_add("PB8", "PB1", -1.0);

    let mut console = Console(b.port("PA2", "PA3", 115_200));
    let task = b.mcu.sim.build(b.bench).spawn(|cx| async move {
        for line in ["polled", "interrupt", "dma"] {
            console.expect(line).await;
        }
        let expected = |pascals: f64| 100_000.0 + pascals * PASCAL * f64::from(1 << 20);
        for (name, pascals) in [("adf", 2.0), ("adf", 4.0)] {
            assert_near(f64::from(console.number(name).await), expected(pascals), 50.0);
        }
        cx.stop();
        console.expect("quiet").await;
        console.expect("ready").await;
        cx.stop();
        console.expect("sound").await;
        assert_near(f64::from(console.number("mdf").await), expected(-1.0), 50.0);
        console.expect("inside").await;
        cx.stop();
        console.expect("outside").await;
        console.expect("done").await;
        cx.stop();
    });
    let end = Time::from_ms(200);
    // The sound of the DAC, at its loudest.
    let mut peaks = [0f64; 2];
    while b.mcu.run_until(b.mcu.now() + Time::from_us(50)).unwrap() != Stop::Requested {
        assert!(b.mcu.now() < end);
        for (peak, net) in peaks.iter_mut().zip(out) {
            let volts = b.mcu.nets().voltage(net, b.mcu.rails.gnd).unwrap();
            *peak = if volts.abs() > peak.abs() { volts } else { *peak };
        }
    }
    assert_near(peaks[0], 2.97 / 2.0, 0.01);
    assert_near(peaks[1], -2.97 / 4.0, 0.01);
    voice.sound().set_now(&mut b.mcu.sim, 0.0);
    assert_eq!(b.mcu.run_until(end), Ok(Stop::Requested));
    // 1 kHz.
    let sine: Vec<f64> = (0..1_600).map(|n| (f64::from(n) * FRAC_PI_8).sin()).collect();
    voice.play(&mut b.mcu.sim, 16_000, &sine);
    assert_eq!(b.mcu.run_until(end), Ok(Stop::Requested));
    motor.sound().set_now(&mut b.mcu.sim, 2.0);
    assert_eq!(b.mcu.run_until(end), Ok(Stop::Requested));
    assert!(b.mcu.sim.result_take(&task).is_some());
}

/// A camera, or the other end of a PSSI, with a clock of 5 MHz.
#[derive(Clone, Copy)]
struct Camera {
    cx: TaskCx,
    data: [(NetId, DriverId); 8],
    clock: DriverId,
    hsync: (NetId, DriverId),
    vsync: (NetId, DriverId),
}

/// The bytes of a line, and its lines.
const WIDTH: u8 = 16;
const HEIGHT: u8 = 4;

impl Camera {
    /// Half a period of the clock.
    const HALF: Time = Time::from_ns(100);

    /// One period, with `byte` on the data lines from its start, and the rising
    /// edge in the middle.
    async fn period(&self, byte: u8) {
        for (bit, (_, line)) in self.data.iter().enumerate() {
            self.cx.drive(*line, if byte >> bit & 1 != 0 { Drive::High } else { Drive::Low });
        }
        self.cx.drive(self.clock, Drive::Low);
        self.cx.delay(Camera::HALF).await;
        self.cx.drive(self.clock, Drive::High);
        self.cx.delay(Camera::HALF).await;
    }

    async fn idle(&self, periods: u32) {
        for _ in 0..periods {
            self.period(0).await;
        }
    }

    /// A frame with both synchronisation signals, high VSYNC and low HSYNC
    /// being the blanking.
    async fn frame(&self, number: u8) {
        self.cx.drive(self.vsync.1, Drive::Low);
        self.idle(4).await;
        for y in 0..HEIGHT {
            self.cx.drive(self.hsync.1, Drive::High);
            for x in 0..WIDTH {
                self.period(0x10 * (y + 1) + x + 0x40 * number).await;
            }
            self.cx.drive(self.hsync.1, Drive::Low);
            self.idle(8).await;
        }
        self.cx.drive(self.vsync.1, Drive::High);
        self.idle(8).await;
    }

    async fn code(&self, code: u8) {
        for byte in [0xFF, 0, 0, code] {
            self.period(byte).await;
        }
    }

    /// A frame with embedded codes.
    async fn frame_coded(&self) {
        for y in 0..HEIGHT {
            self.code(if y == 0 { 0xAB } else { 0x80 }).await;
            for x in 0..WIDTH {
                self.period(0x10 * (y + 1) + x).await;
            }
            self.code(if y == HEIGHT - 1 { 0xB6 } else { 0x9D }).await;
            for _ in 0..8 {
                self.period(0x10).await;
            }
        }
    }

    /// Send bytes to the PSSI, each of them until RDY is high at its edge.
    async fn bytes_send(&self, bytes: &[u8]) {
        let (ready, valid) = (self.vsync.0, self.hsync.1);
        for &byte in bytes {
            self.cx.drive(valid, Drive::High);
            loop {
                // RDY changes half a period after the edge that it is for.
                let taken = self.cx.level(ready) == Level::High;
                self.period(byte).await;
                if taken {
                    break;
                }
            }
        }
        self.cx.drive(valid, Drive::Low);
    }

    /// Take bytes from the PSSI, which changes its outputs at the rising edges.
    async fn bytes_receive(&self, count: usize) -> Vec<u8> {
        let mut bytes = Vec::new();
        self.cx.drive(self.vsync.1, Drive::High);
        while bytes.len() < count {
            self.cx.drive(self.clock, Drive::High);
            self.cx.delay(Camera::HALF).await;
            if self.cx.level(self.hsync.0) == Level::High {
                let bit = |(n, (net, _)): (usize, &(NetId, DriverId))| {
                    u8::from(self.cx.level(*net) == Level::High) << n
                };
                bytes.push(self.data.iter().enumerate().map(bit).sum());
            }
            self.cx.drive(self.clock, Drive::Low);
            self.cx.delay(Camera::HALF).await;
        }
        bytes
    }

    /// Leave the lines that the PSSI drives as it sends.
    fn release(&self) {
        for (_, line) in self.data.into_iter().chain([self.hsync]) {
            self.cx.drive(line, Drive::HighZ);
        }
    }
}

fn the_dcmi_captures_frames_and_the_pssi_sends_and_receives<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "camera");
    let mut line = |name: &str, drive: Drive| {
        let net = b.pin(name);
        (net, b.drive(net, drive))
    };
    let data = ["PC6", "PC7", "PC8", "PC9", "PC11", "PB6", "PB8", "PB9"];
    let data = data.map(|name| line(name, Drive::Low));
    let clock = line("PA6", Drive::Low).1;
    let (hsync, vsync) = (line("PA4", Drive::Low), line("PB7", Drive::High));
    b.run(Time::from_ms(60), move |cx, mut console| async move {
        let camera = Camera { cx, data, clock, hsync, vsync };
        console.expect("snapshot").await;
        camera.idle(8).await;
        camera.frame(0).await;
        console.expect("lines 4").await;
        console.expect("window").await;
        camera.idle(8).await;
        camera.frame(0).await;
        console.expect("two").await;
        camera.idle(8).await;
        camera.frame(0).await;
        camera.frame(1).await;
        console.expect("codes").await;
        camera.idle(8).await;
        // "after the first occurrence of the frame end (FE) code followed by a
        // frame start (FS) code": RM0456 rev 7 section 41.3.6, so the first one
        // is not taken.
        camera.frame_coded().await;
        camera.frame_coded().await;
        cx.drive(vsync.1, Drive::HighZ);

        let bytes = |seed: u8| (0..64).map(|n: u8| n.wrapping_mul(3) + seed).collect::<Vec<u8>>();
        for (line, seed) in [("receive", 1), ("receive by dma", 2)] {
            console.expect(line).await;
            cx.delay(Time::from_us(10)).await;
            camera.bytes_send(&bytes(seed)).await;
        }
        camera.release();
        for (line, seed) in [("send", 3), ("send by dma", 4)] {
            console.expect(line).await;
            cx.delay(Time::from_us(10)).await;
            assert_eq!(camera.bytes_receive(64).await, bytes(seed));
        }
        console.expect("done").await;
    });
}

/// The HAL's driver of USB devices, on the OTG_FS.
fn the_otg_fs_is_a_serial_port(chip: &Chip<v8m::Cpu>) {
    let mut b = Board::new(chip, "usb");
    let (found, back) = serial_echo(&mut b.mcu, Time::from_ms(10));
    assert_eq!((found.device.vendor, found.device.product), (0xCAFE, 0x0576));
    assert_eq!((&*found.strings[&1], &*found.strings[&2]), ("microsim", "HAL PCD"));
    assert_eq!(back, b"HELLO OVER USB! ".repeat(10));
    assert_eq!(b.mcu.sim.findings(), []);
}

/// The same driver, on the OTG_HS. It sets TRDT to 6 at full speed, as on the
/// OTG_FS, which RM0456 rev 7 section 73.14.4 has not for this one.
fn the_otg_hs_is_a_serial_port_at_full_speed(chip: &Chip<v8m::Cpu>) {
    let mut b = Board::new(chip, "usb");
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    let (found, back) = serial_echo(&mut b.mcu, Time::from_ms(15));
    assert_eq!((found.device.vendor, found.device.product), (0xCAFE, 0x0576));
    assert_eq!((&*found.strings[&1], &*found.strings[&2]), ("microsim", "HAL PCD"));
    assert_eq!(back, b"HELLO OVER USB! ".repeat(10));
    let findings = b.mcu.sim.findings();
    assert!(!findings.is_empty() && findings.iter().all(|found| found.by.contains("TRDT")));
}

/// The same at high speed and with the DMA.
fn the_otg_hs_is_a_serial_port_at_high_speed(chip: &Chip<v8m::Cpu>) {
    let mut b = Board::new(chip, "usb_high");
    let start = Time::from_ms(15);
    let (_, back, speed) = serial_echo_from(&mut b.mcu, start, Host::high_speed, 100);
    assert_eq!(speed, usb::Speed::High);
    assert!(back == b"HELLO OVER USB! ".repeat(100));
    assert_eq!(b.mcu.sim.findings(), []);
}

/// The HAL's drivers of USB hosts and devices at high speed, on two chips. The
/// device uses the DMA.
fn the_otg_hs_is_the_host_of_another_chip(chip: &Chip<v8m::Cpu>) {
    let [host, device] =
        ["terminal", "usb_high"].map(|program| format!("hal/{}-{program}.elf", chip.name));
    let expected = "ready\nhigh speed\nvendor 51966\nproduct 1398\nechoed\n";
    assert_eq!(host_and_device((&host, "PA2", 115_200), &device, expected), []);
}

/// The HAL's driver of USB hosts, which reads a keyboard at low speed, and then
/// one at full speed in its place.
fn the_usb_is_the_host_of_a_keyboard(chip: &Chip<v8m::Cpu>) {
    let mut b = Board::new(chip, "keyboard");
    let pins = usb::Pins { dp: b.pin("PA12"), dm: b.pin("PA11") };
    let gnd = b.mcu.rails.gnd;
    let vbus = b.mcu.sim.net_add("VBUS");
    b.mcu.sim.source_add(vbus, gnd, 5.0);
    let mut console = Console(b.port("PA2", "PA3", 115_200));
    let (lines, printed) = mpsc::channel();
    b.mcu.sim.build(b.bench).spawn(move |cx| async move {
        loop {
            lines.send(console.line().await).unwrap();
            cx.stop();
        }
    });
    let expect = |b: &mut Board<v8m::Cpu>, lines: &[&str]| {
        for line in lines {
            let end = b.mcu.sim.now() + Time::from_ms(400);
            assert_eq!(b.mcu.run_until(end), Ok(Stop::Requested), "{line}");
            assert_eq!(printed.try_recv().unwrap(), *line);
        }
    };
    for (name, speed, said) in
        [("J1", usb::Speed::Low, "low speed"), ("J2", usb::Speed::Full, "full speed")]
    {
        expect(&mut b, &["ready"]);
        let mut j = b.mcu.sim.component_build(name, None).on(Rails { vcc: vbus, gnd });
        let keyboard = keyboard::add(&mut j, pins, speed);
        drop(j);
        // FFFFh and 0001h.
        expect(&mut b, &[said, "vendor 65535", "product 1", "keyboard"]);
        assert_eq!(keyboard.leds(&mut b.mcu.sim), 0);
        // By the HID Usage Tables 1.7 section 10, H is 0Bh, Caps Lock is 39h
        // and I is 0Ch.
        for key in [0x0B, 0x39, 0x0C] {
            keyboard.press(&mut b.mcu.sim, 0, key);
        }
        expect(&mut b, &["key 11", "key 12"]);
        assert_eq!(keyboard.leds(&mut b.mcu.sim), 2);
        keyboard.plug(&mut b.mcu.sim, false);
        expect(&mut b, &["gone"]);
    }
    assert_eq!(b.mcu.sim.findings(), []);
}

/// The DMA2D's images are in the RAM, in an AS6C62256 and in a W25Q16JV.
fn the_dma2d_draws_with_an_sram_on_the_fsmc_and_a_flash_through_the_octospim(
    chip: &Chip<v8m::Cpu>,
) {
    let mut b = Board::new(chip, "graphics");
    let address = [
        "PF0", "PF1", "PF2", "PF3", "PF4", "PF5", "PF12", "PF13", "PF14", "PF15", "PG0", "PG1",
        "PG2", "PG3", "PG4",
    ];
    let data = ["PD14", "PD15", "PD0", "PD1", "PE7", "PE8", "PE9", "PE10"];
    let pins = as6c62256::Pins {
        address: address.map(|name| b.pin(name)),
        data: data.map(|name| b.pin(name)),
        ce: b.pin("PD7"),
        oe: b.pin("PD4"),
        we: b.pin("PD5"),
    };
    for net in [pins.ce, pins.oe, pins.we] {
        b.drive(net, Drive::PullUp);
    }
    let rails = b.mcu.rails;
    let mut part = b.mcu.sim.component_build("U5", Some("AS6C62256")).on(rails);
    as6c62256::add(&mut part, pins, as6c62256::Timing::AS6C62256_55);
    drop(part);
    let flash = ["PE11", "PF10", "PE12", "PE13", "PE14", "PE15"].map(|name| b.pin(name));
    b.flash_wire(flash);
    b.run(Time::from_ms(60), move |_, mut console| async move {
        for line in ["fill", "sram", "convert", "sprite", "blend", "done"] {
            console.expect(line).await;
        }
    });
    assert_eq!(b.mcu.sim.findings(), []);
}

/// The FSMC's data lines.
const FSMC_DATA: [&str; 16] = [
    "PD14", "PD15", "PD0", "PD1", "PE7", "PE8", "PE9", "PE10", "PE11", "PE12", "PE13", "PE14",
    "PE15", "PD8", "PD9", "PD10",
];

/// The PSRAM is refreshed in the way of some of the reads, which WAIT puts off.
fn a_psram_on_the_fsmc_is_read_and_written_in_bursts(chip: &Chip<v8m::Cpu>) {
    let mut b = Board::new(chip, "psram");
    let address = [
        "PF0", "PF1", "PF2", "PF3", "PF4", "PF5", "PF12", "PF13", "PF14", "PF15", "PG0", "PG1",
        "PG2", "PG3", "PG4", "PG5", "PD11", "PD12", "PD13", "PE3", "PE4", "PE5",
    ];
    let pins = mt45w4mw16bcgb::Pins {
        address: address.map(|name| b.pin(name)),
        data: FSMC_DATA.map(|name| b.pin(name)),
        clk: b.pin("PD3"),
        adv: b.pin("PB7"),
        cre: b.pin("PE6"),
        ce: b.pin("PD7"),
        oe: b.pin("PD4"),
        we: b.pin("PD5"),
        bytes: ["PE0", "PE1"].map(|name| b.pin(name)),
        wait: b.pin("PD6"),
    };
    for net in [pins.ce, pins.wait] {
        b.drive(net, Drive::PullUp);
    }
    b.drive(pins.cre, Drive::PullDown);
    let rails = b.mcu.rails;
    let mut part = b.mcu.sim.component_build("U6", Some("MT45W4MW16BCGB-7013")).on(rails);
    let timing = mt45w4mw16bcgb::Timing {
        refresh: mt45w4mw16bcgb::Refresh::Random,
        ..mt45w4mw16bcgb::Timing::MT45W4MW16BCGB_7013
    };
    let ram = mt45w4mw16bcgb::add(&mut part, pins, timing);
    drop(part);
    b.run(Time::from_ms(20), move |_, mut console| async move {
        for line in ["register", "bytes", "halfwords", "words", "dma", "done"] {
            console.expect(line).await;
        }
    });
    assert_eq!(b.mcu.sim.findings(), []);
    // FMC_CLK at 80 MHz.
    let clk = b.changes("PD3", Time::from_ms(2));
    let rises: Vec<_> =
        clk.iter().filter(|edge| edge.1 == Level::High).map(|edge| edge.0).collect();
    let periods = rises.windows(2).map(|pair| pair[1] - pair[0]);
    assert_eq!(periods.min(), Some(Time::from_ns(12) + Time::from_ps(500)));
    // The program's bytes, A7h times 1 to 6, and its last halfwords.
    let sim = &mut b.mcu.sim;
    assert_eq!(ram.memory(sim, 0, 3), [Some(0x4EA7), Some(0x9CF5), Some(0xEA43)]);
    assert_eq!(ram.memory(sim, 0x3F_FFFE, 2), [Some(0x89AB), Some(0xCDEF)]);
}

/// The colour of an RGB565 pixel: RM0456 rev 7 section 43.4.2 has the high bits
/// of a channel for the low ones too.
fn rgb565(pixel: u32) -> Rgb {
    let wide = |value: u32, bits: u32| (value << (8 - bits) | value >> (2 * bits - 8)) as u8;
    [wide(pixel >> 11, 5), wide(pixel >> 5 & 0x3F, 6), wide(pixel & 0x1F, 5)]
}

/// The LTDC's background, outside of the windows of its layer.
const BACKGROUND: Rgb = [0x10, 0x30, 0x50];

/// The picture that `display` has in the PSRAM: 128 by 64 pixels.
fn squares(x: usize, y: usize) -> Rgb {
    let (x, y) = (x.wrapping_sub(40), y.wrapping_sub(30));
    if x >= 128 || y >= 64 {
        return BACKGROUND;
    }
    rgb565(((x / 8 * 0x0421) ^ (y / 8 * 0x1803)) as u32 & 0xFFFF)
}

/// The one that it has in the GFXMMU: a disc of 240 pixels in the middle of the
/// panel. Around it there are the colour 0 in its blocks, the GFXMMU's default
/// value beyond, and [`BACKGROUND`] outside of its window.
fn disc(x: usize, y: usize) -> Rgb {
    let (x, y) = (x.wrapping_sub(120), y.wrapping_sub(16));
    if x >= 240 || y >= 240 {
        return BACKGROUND;
    }
    let is_inside = |x: usize| {
        let [dx, dy] = [x, y].map(|at| 2 * at as i32 + 1 - 240);
        dx * dx + dy * dy <= 240 * 240
    };
    let block = x / 16 * 16;
    match (x / 16) ^ (y / 16) {
        _ if !(block..block + 16).any(is_inside) => [0x40, 0x60, 0x80],
        _ if !is_inside(x) => [0x20, 0x40, 0x60],
        square => [
            [0xFF, 0, 0],
            [0, 0xFF, 0],
            [0, 0, 0xFF],
            [0xFF, 0xFF, 0],
            [0xFF, 0, 0xFF],
            [0, 0xFF, 0xFF],
            [0xFF, 0xFF, 0xFF],
            [0x80, 0x80, 0x80],
        ][square & 7],
    }
}

#[track_caller]
fn assert_shown(screen: &nhd_480272ef::Screen, picture: fn(usize, usize) -> Rgb) {
    let image = screen.image().expect("a picture");
    for (y, row) in image.rows().enumerate() {
        for (x, &pixel) in row.iter().enumerate() {
            assert_eq!(pixel, Some(picture(x, y)), "column {x}, row {y}");
        }
    }
}

impl<C: Core> Board<C> {
    fn panel_add(&mut self) -> nhd_480272ef::Screen {
        let pins = nhd_480272ef::Pins {
            red: ["PE2", "PE3", "PE15", "PD8", "PD9", "PD10", "PD11", "PD12"].map(|n| self.pin(n)),
            green: ["PE5", "PE6", "PE9", "PE10", "PE11", "PE12", "PE13", "PE14"]
                .map(|n| self.pin(n)),
            blue: ["PE4", "PB2", "PD14", "PD15", "PD0", "PD1", "PE7", "PE8"].map(|n| self.pin(n)),
            clkin: self.pin("PD3"),
            stbyb: self.pin("PC6"),
            hsd: self.pin("PE0"),
            vsd: self.pin("PE1"),
            den: self.pin("PD6"),
        };
        self.drive(pins.stbyb, Drive::PullDown);
        let rails = self.mcu.rails;
        let mut part = self.mcu.sim.component_build("DS1", Some("NHD-4.3-480272EF-ASXP")).on(rails);
        nhd_480272ef::add(&mut part, pins)
    }
}

/// On a board the APS512XXN-OBR has a supply of 1.8 V. Here it has the chip's.
fn the_ltdc_shows_a_psram_and_the_gfxmmu_on_a_panel(chip: &Chip<v8m::Cpu>) {
    let mut b = Board::new(chip, "display");
    let screen = b.panel_add();
    let adq = [
        "PH10", "PH11", "PH12", "PH13", "PH14", "PH15", "PI0", "PI1", "PI9", "PI10", "PI11",
        "PI12", "PI13", "PI14", "PI15", "PJ0",
    ];
    let pins = aps512xxn::Pins {
        ce: b.pin("PH9"),
        clk: b.pin("PI3"),
        adq: adq.map(|name| b.pin(name)),
        dqs: ["PI2", "PI8"].map(|name| b.pin(name)),
    };
    b.drive(pins.ce, Drive::PullUp);
    let rails = b.mcu.rails;
    let mut part = b.mcu.sim.component_build("U8", Some("APS512XXN-OBR-BG")).on(rails);
    let ram = aps512xxn::add(&mut part, pins, aps512xxn::STANDARD);
    drop(part);
    let panel = screen.clone();
    b.run(Time::from_ms(200), move |_, mut console| async move {
        console.expect("psram").await;
        console.expect("mapped").await;
        console.expect("from the psram").await;
        assert_shown(&panel, squares);
        // Less than the 15 blocks of each of the 240 lines.
        assert!(console.number("blocks").await < 3_600);
        console.expect("through the gfxmmu").await;
        assert_shown(&panel, disc);
        console.expect("done").await;
    });
    assert_eq!(b.mcu.sim.findings(), []);
    assert_eq!(ram.memory(&mut b.mcu.sim, 0x800, 4), [0x78, 0x12, 0x56, 0x34].map(Some));
}

/// Block 2 is bad from the factory and block 6 is worn.
fn a_nand_flash_on_the_fsmc_keeps_pages(chip: &Chip<v8m::Cpu>) {
    let mut b = Board::new(chip, "nand");
    let wp = b.mcu.sim.net_add("FLASH_WP");
    let pins = w29n01hv::Pins {
        io: std::array::from_fn(|bit| b.pin(FSMC_DATA[bit])),
        cle: b.pin("PD11"),
        ale: b.pin("PD12"),
        ce: b.pin("PG9"),
        we: b.pin("PD5"),
        re: b.pin("PD4"),
        wp,
        ready: b.pin("PD6"),
    };
    for net in [pins.ce, pins.we, pins.re, pins.wp, pins.ready] {
        b.drive(net, Drive::PullUp);
    }
    b.wire_add("PD6", "PG7");
    let rails = b.mcu.rails;
    let mut part = b.mcu.sim.component_build("U7", Some("W29N01HV")).on(rails);
    let flash = w29n01hv::add(&mut part, pins, w29n01hv::Timing::MAX, &[]);
    drop(part);
    flash.block_invalidate(&mut b.mcu.sim, 2);
    flash.block_wear(&mut b.mcu.sim, 6);
    b.run(Time::from_ms(100), move |_, mut console| async move {
        // EFh and F1h, by Winbond's datasheet.
        for line in [
            "maker 239",
            "device 241",
            "bad 2",
            "pages",
            "byte 1234",
            "bit 5",
            "interrupt",
            "worn",
            "done",
        ] {
            console.expect(line).await;
        }
    });
    assert_eq!(b.mcu.sim.findings(), []);
    // The spare area of the last page of block 3, which the program erased.
    assert_eq!(flash.page(&mut b.mcu.sim, 3 * 64 + 63)[2048], Some(0xFF));
}

/// NSS goes high between the bytes with NSSP, and before each byte in TI mode.
///
/// RM0490 rev 6 sections 27.5.12 and 27.5.13.
fn the_spi_works_on_one_wire_with_nss_pulses_and_in_ti_mode<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "wires");
    b.flash_add(["PB0", "PB3", "PB5", "PB5"]);
    let [nss, miso, mosi] = ["PA4", "PA6", "PA7"].map(|name| b.pin(name));
    let wire = b.drive(miso, Drive::Low);
    b.mcu.sim.build(b.bench).spawn(move |cx| async move {
        loop {
            let high = cx.level(mosi) == Level::High;
            cx.drive(wire, if high { Drive::High } else { Drive::Low });
            cx.changed(mosi).await;
        }
    });
    b.run(Time::from_ms(20), |_, mut console| async move {
        for line in ["one wire", "pulses", "ti"] {
            console.expect(line).await;
        }
    });
    let highs = b.mcu.nets().history(nss).iter().filter(|(_, level)| *level == Level::High);
    // One from the set-up, and one for each of 4 bytes in both modes.
    assert_eq!(highs.count(), 9);
}

fn an_spi_target_answers_by_interrupt<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "target");
    let [cs, clk, di, r#do] = ["PA4", "PA5", "PA7", "PA6"].map(|name| b.pin(name));
    let mut bench = b.mcu.sim.build(b.bench);
    let spi = spi::testing::Controller::on(&mut bench, spi::Pins { cs, clk, di, r#do });
    b.run(Time::from_ms(20), move |cx, mut console| async move {
        let pause = Time::from_us(100);
        console.expect("spi").await;
        cx.delay(pause).await;
        // Bytes far enough apart for the interrupt.
        spi.select().await;
        for byte in *b"C031" {
            spi.send(&[byte]).await;
            cx.delay(pause).await;
        }
        spi.deselect().await;
        console.expect("next").await;
        cx.delay(pause).await;
        spi.select().await;
        for byte in *b"D142" {
            assert_eq!(spi.receive().await, Some(byte));
            cx.delay(pause).await;
        }
        spi.deselect().await;
        console.expect("done").await;
    });
}

fn the_i2c_works_an_eeprom_polled_by_interrupt_and_by_dma<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "i2c");
    let eeprom = b.add_eeprom("PB6", "PB7");
    b.run(Time::from_ms(60), |_, mut console| async move {
        for line in ["polled", "interrupt", "dma"] {
            console.expect(line).await;
        }
    });
    let memory = eeprom.memory(&mut b.mcu.sim);
    for (address, text) in [(0x100, b"by hand\0"), (0x200, b"by call\0"), (0x300, b"by wire\0")] {
        assert_eq!(&memory[address..address + 8], text);
    }
}

/// The two that the smaller STM32U5s lack.
fn the_usart6_echoes_and_the_i2c5_works_an_eeprom(chip: &Chip<v8m::Cpu>) {
    let mut b = Board::new(chip, "ports");
    let mut port = b.port("PC3", "PC2", 1_000_000);
    let eeprom = b.add_eeprom("PD1", "PD0");
    b.run(Time::from_ms(60), |cx, mut console| async move {
        for (way, text) in [("interrupt", b"by call!"), ("dma", b"by wire!")] {
            console.expect(way).await;
            cx.delay(Time::from_us(100)).await;
            port.send(text).await;
            assert_eq!(port.bytes_receive(8).await, text, "{way}");
        }
        console.expect("done").await;
    });
    let memory = eeprom.memory(&mut b.mcu.sim);
    for (address, text) in [(0x200, b"by call\0"), (0x300, b"by wire\0")] {
        assert_eq!(&memory[address..address + 8], text);
    }
    assert_eq!(b.mcu.sim.findings(), []);
}

/// 14 bits of the 3.3 V of VREF+: 1.1 V is 5461, and 2.2 V is 10923.
fn the_adcs_convert_together(chip: &Chip<v8m::Cpu>) {
    let mut b = Board::new(chip, "dual");
    let gnd = b.mcu.rails.gnd;
    for (name, volts) in [("PC0", 1.1), ("PC1", 2.2), ("VREF+", 3.3)] {
        let pin = b.mcu.nets().find(name).unwrap();
        b.mcu.sim.source_add(pin, gnd, volts);
    }
    b.run(Time::from_ms(60), |_, mut console| async move {
        for (mode, first, second) in
            [("simultaneous", 5461.3, 10922.7), ("interleaved", 5461.3, 5461.3)]
        {
            console.expect(mode).await;
            for _ in 0..4 {
                assert_near(f64::from(console.number("adc1").await), first, 40.0);
                assert_near(f64::from(console.number("adc2").await), second, 40.0);
            }
        }
    });
    assert_eq!(b.mcu.sim.findings(), []);
}

/// TIM1 counts 1000 cycles, 250 of them high, and the complement follows each
/// edge after a dead time of 1 µs. TIM3 makes 1 kHz,
/// and TIM14, or TIM16 on the U545, captures a wave of the bench's with a
/// period of 700 µs.
fn the_timers_make_and_measure_waves<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "timers");
    let net = b.pin(chip.captured);
    let captured = b.drive(net, Drive::Low);
    let wave = move |cx: TaskCx| async move {
        loop {
            for drive in [Drive::Low, Drive::High] {
                cx.drive(captured, drive);
                cx.delay(Time::from_us(350)).await;
            }
        }
    };
    b.mcu.sim.build(b.bench).spawn(wave);
    b.run(Time::from_ms(25), |_, mut console| async move {
        console.expect("ready").await;
        assert!((9..=10).contains(&console.number("updates").await));
        assert!((699..=701).contains(&console.number("period").await));
    });
    let start = Time::from_ms(15);
    let main = b.changes("PA8", start);
    let (period, width) = period_and_width(&main);
    assert_near(period, 1_000.0 / chip.mhz, 0.001);
    // The dead time shortens it.
    assert_near(width, 250.0 / chip.mhz - 1.0, 0.001);
    let (period, width) = period_and_width(&b.changes("PA7", start));
    assert_near(period, 1_000.0 / chip.mhz, 0.001);
    assert_near(width, 750.0 / chip.mhz - 1.0, 0.001);
    let (period, width) = period_and_width(&b.changes("PB4", start));
    assert_near(period, 1_000.0, 0.1);
    assert_near(width, 250.0, 0.1);
}

/// The alarm comes at each "second", a tenth of one.
fn stop_mode_ends_by_a_pin_and_the_rtc<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "stop");
    let net = b.pin("PA0");
    let pa0 = b.drive(net, Drive::High);
    let pa5 = b.pin("PA5");
    b.run(Time::from_ms(400), move |cx, mut console| async move {
        cx.until(Time::from_ms(20)).await;
        assert_eq!(cx.level(pa5), Level::Low, "in Stop mode");
        cx.drive(pa0, Drive::Low);
        for line in ["ready", "pin", "alarm", "alarm", "dog", "watchdog"] {
            console.expect(line).await;
        }
    });
    let wakes: Vec<_> = b
        .changes("PA5", Time::from_ms(21))
        .iter()
        .filter(|&&(_, level)| level == Level::High)
        .map(|&(at, _)| us(at) / 1_000.0)
        .collect();
    let [first, second] = wakes[..] else { panic!("{wakes:?}") };
    assert_near(second - first, 100.0, 0.1);
}

fn the_rtc_passes_midnight_the_crc_sums_and_the_window_watchdog_resets<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "calendar");
    b.run(Time::from_ms(120), |_, mut console| async move {
        console.expect("before 2282359").await;
        console.expect("midnight 2290000").await;
        assert_eq!(console.number("crc").await, crc(0x0101_0101));
        console.expect(&format!("check {}", 0x29B1)).await;
        console.expect("refreshed").await;
        console.expect("calendar 0").await;
    });
}

fn the_second_spi_and_i2c_work_polled_and_by_interrupt<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "second");
    b.flash_add(["PB12", "PB13", "PB15", "PB14"]);
    let eeprom = b.add_eeprom("PB10", "PB11");
    b.run(Time::from_ms(40), |_, mut console| async move {
        for line in ["spi polled", "spi interrupt", "i2c polled", "i2c interrupt"] {
            console.expect(line).await;
        }
    });
    let memory = eeprom.memory(&mut b.mcu.sim);
    for (address, text) in [(0x100, b"by hand\0"), (0x200, b"by call\0")] {
        assert_eq!(&memory[address..address + 8], text);
    }
}

fn the_lpuart_echoes_polled_and_by_interrupt<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "lpuart");
    let mut port = b.port("PC1", "PC0", 115_200);
    b.run(Time::from_ms(30), |cx, mut console| async move {
        for (way, text) in [("polled", b"by hand!"), ("interrupt", b"by call!")] {
            console.expect(way).await;
            cx.delay(Time::from_us(100)).await;
            port.send(text).await;
            assert_eq!(port.bytes_receive(8).await, text, "{way}");
        }
        console.expect("done").await;
    });
}

/// LPTIM1's output is set while the counter is above LPTIM_CMP, 249, up to
/// LPTIM_ARR, 999: RM0444 rev 6 section 26.4.10.
fn the_lptims_make_a_wave_and_count_milliseconds<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "lptim");
    b.run(Time::from_ms(25), |_, mut console| async move {
        console.expect("ready").await;
        assert!((9..=10).contains(&console.number("matches").await));
    });
    let (period, width) = period_and_width(&b.changes("PB2", Time::from_ms(15)));
    assert_near(period, 1_000.0 / chip.mhz, 0.001);
    assert_near(width, 750.0 / chip.mhz, 0.001);
}

/// The wakeup timer counts 20 cycles of the LSI divided by 16, 10 ms, and
/// alarm B comes at each "second", a tenth of one, both for 250 ms. A tamper
/// event erases the backup registers: RM0444 rev 6 section 31.3.2.
fn the_rtc_wakes_rings_alarm_b_and_a_tamper_erases_the_backup_registers<C: Core>(chip: &Chip<C>) {
    let mut b = Board::new(chip, "rtc");
    let net = b.pin("PA0");
    let pa0 = b.drive(net, Drive::High);
    b.run(Time::from_ms(400), move |cx, mut console| async move {
        assert!((24..=25).contains(&console.number("wakeups").await));
        assert!((2..=3).contains(&console.number("alarms").await));
        console.expect(&format!("backup {}", 0xB0B0)).await;
        console.expect("tamper").await;
        cx.drive(pa0, Drive::Low);
        console.expect("erased 0").await;
    });
}

/// The CRC of the 32 multiples of `step` from 0: RM0490 rev 6 chapter 15, with
/// the polynomial 4C11DB7h from FFFF_FFFFh.
fn crc(step: u32) -> u32 {
    (0..32).fold(u32::MAX, |crc, index| {
        (0..32).fold(crc ^ (step * index), |crc, _| {
            (crc << 1) ^ if crc >> 31 != 0 { 0x04C1_1DB7 } else { 0 }
        })
    })
}
