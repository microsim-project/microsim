//! A chip that idles, whose registers a test reads and writes.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{
    Crystal, Drive, DriverId, Electrical, Element, Level, NetId, SourceId,
};
use microsim_core::units::{Frequency, Voltage};
use microsim_core::{Fault, FindingKind};
use microsim_devices::usb::Host;
use microsim_loader::{EM_ARM, Segment, elf_parse};
use microsim_lpc::lpc55s69::{Config, Param, Standalone, Stop, device};
use microsim_proto::usb::Pins;

pub const SYSCON: u32 = 0x4000_0000;
pub const ANACTRL: u32 = 0x4001_3000;
pub const PMC: u32 = 0x4002_0000;
pub const RTC: u32 = 0x4002_C000;

/// An LPC55S69JBD100 with the typical values of its data sheet.
pub fn config() -> Config {
    Config::new(device()).part("LPC55S69JBD100").params(Param::Typical)
}

/// A chip that runs "b .".
pub struct Bench(pub Standalone);

impl Bench {
    pub fn new() -> Bench {
        Bench::with(config())
    }

    /// A chip that runs the ELF file `program`.
    pub fn running(program: &[u8]) -> Bench {
        Bench::running_with(config(), program)
    }

    /// The same for a chip of `config`.
    pub fn running_with(config: Config, program: &[u8]) -> Bench {
        let mut mcu = Standalone::new(config).unwrap();
        mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
        Bench(mcu)
    }

    pub fn with(config: Config) -> Bench {
        Bench::idling(Standalone::new(config).unwrap())
    }

    /// Have `mcu` run "b .".
    pub fn idling(mut mcu: Standalone) -> Bench {
        let mut words = [0xE7FE_E7FE_u32; 0x20];
        (words[0], words[1], words[9]) = (0x2001_0000, 0x41, 0);
        let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        mcu.load(&[Segment { addr: 0, data }]).unwrap();
        Bench(mcu)
    }

    /// A chip that sleeps, which takes less work to simulate for seconds.
    pub fn sleeping() -> Bench {
        let mut b = Bench::running(thumb_asm!(
            cpu = "cortex-m33",
            base = "0x0",
            "
                .word 0x20010000, main
                .fill 62, 4, 0
                .thumb_func
            main:
                wfi
                b main
            "
        ));
        b.wait(Time::from_us(10)).unwrap();
        b
    }

    /// Have the 32 kHz FRO not run for the RTC, by RTC_OSC_PD of its CTRL.
    pub fn rtc_oscillator_off(&mut self) {
        self.write(SYSCON + 0x220, 1 << 23);
        self.write(RTC, 0);
        self.write(RTC, 1 << 8);
    }

    /// A chip with all interrupts enabled that counts them. The handler writes
    /// `value` to `addr` each time, to clear the request.
    pub fn counting(addr: u32, value: u32) -> Bench {
        // It counts by the number of the exception, in words from 0x20000000
        // on, the first two of which are `addr` and `value`.
        let mut b = Bench::running(thumb_asm!(
            cpu = "cortex-m33",
            base = "0x0",
            "
                .word 0x20010000, main
                .fill 14, 4, 0
                .rept 60
                .word handler
                .endr
                .thumb_func
            main:
                ldr r0, =0xE000E100
                mov r1, #-1
                str r1, [r0]
                str r1, [r0, #4]
                b .
                .thumb_func
            handler:
                mrs r0, ipsr
                ldr r1, =0x20000000
                ldr r2, [r1, r0, lsl #2]
                add r2, #1
                str r2, [r1, r0, lsl #2]
                ldr r2, [r1]
                ldr r3, [r1, #4]
                str r3, [r2]
                ldr r3, [r2]
                bx lr
            "
        ));
        b.wait(Time::from_us(10)).unwrap();
        b.write(0x2000_0000, addr);
        b.write(0x2000_0004, value);
        b
    }

    /// How often the handler of a chip that [`Bench::counting`] made ran for
    /// the interrupt `irq`.
    pub fn interrupts(&mut self, irq: u32) -> u32 {
        self.read(0x2000_0000 + 4 * (16 + irq))
    }

    pub fn read(&mut self, addr: u32) -> u32 {
        self.0.read(addr, Size::Word).unwrap()
    }

    pub fn write(&mut self, addr: u32, value: u32) {
        self.0.write(addr, Size::Word, value).unwrap();
    }

    /// What a write stops the run with.
    pub fn refusal(&mut self, addr: u32, value: u32) -> String {
        self.0.write(addr, Size::Word, value).unwrap_err().to_string()
    }

    /// Put a crystal of `hz` alone, which takes `start` to start, between the
    /// pads `XTAL32M` or `XTAL32K` of the chip.
    pub fn crystal_add(&mut self, pads: &str, hz: u64, start: Option<Time>) {
        let ends = ["P", "N"].map(|end| self.0.pad(&format!("{pads}_{end}")).unwrap());
        let crystal = Crystal { start_up: start, ..Crystal::new(Frequency::from_hz(hz)) };
        let mut part = self.0.sim.component_build("Y1", None);
        part.element_add(Element::Crystal { ends, crystal });
    }

    /// A driver of the test bench on `pad`, which leaves it alone at first.
    pub fn driver_add(&mut self, pad: &str) -> DriverId {
        self.net_driver_add(self.0.pad(pad).unwrap())
    }

    /// The same on a net of the board.
    pub fn net_driver_add(&mut self, net: NetId) -> DriverId {
        let rails = self.0.rails;
        let mut part = self.0.sim.component_build("bench", None).on(rails);
        part.driver_add(net, Electrical::PLACEHOLDER)
    }

    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        self.0.sim.drive(driver, drive);
    }

    /// Have `driver` do each of `drives` at its time, which are in order.
    pub fn drive_at(&mut self, driver: DriverId, drives: Vec<(Time, Drive)>) {
        self.0.sim.component_build("schedule", None).spawn(move |cx| async move {
            for (time, drive) in drives {
                cx.until(time).await;
                cx.drive(driver, drive);
            }
        });
    }

    /// Put a host on USB0, which has done nothing yet, and return it with what
    /// drives its supply on PIO0_22, which is on.
    pub fn usb_host(&mut self) -> (Host, DriverId) {
        let host = self.host_on(["USB0_DP", "USB0_DM"]);
        let vbus = self.driver_add("PIO0_22");
        self.drive(vbus, Drive::High);
        (host, vbus)
    }

    /// Put a full-speed host on USB1 and return it with its supply on
    /// USB1_VBUS, of 5 V.
    pub fn usb1_host(&mut self) -> (Host, SourceId) {
        let host = self.host_on(["USB1_DP", "USB1_DM"]);
        let (vbus, gnd) = (self.0.pad("USB1_VBUS").unwrap(), self.0.rails.gnd);
        (host, self.0.sim.source_add(vbus, gnd, Voltage::from_mv(5000)))
    }

    fn host_on(&mut self, pads: [&str; 2]) -> Host {
        let [dp, dm] = pads.map(|pad| self.0.pad(pad).unwrap());
        let rails = self.0.rails;
        let mut part = self.0.sim.component_build("J1", None).on(rails);
        // The levels take no side between two pulls, so the host has only the
        // pull-down of D-.
        let pull_down = part.driver_add(dm, Electrical::PLACEHOLDER);
        part.drive(pull_down, Drive::PullDown);
        Host::new(&mut part, Pins { dp, dm }, "a USB host")
    }

    pub fn level(&self, pad: &str) -> Level {
        self.0.sim.nets().level(self.0.pad(pad).unwrap())
    }

    /// Run on for `time`.
    pub fn wait(&mut self, time: Time) -> Result<Stop, Fault> {
        self.0.advance_to(self.0.now() + time)
    }

    /// Run on for `count` clocks.
    pub fn clocks(&mut self, count: u64) {
        let end = self.0.time_of_cycle(self.0.cycles() + count);
        self.0.advance_to(end).unwrap();
    }

    /// The frequency of the system clock, in hertz.
    pub fn hz(&mut self) -> u64 {
        self.wait(Time::from_us(10)).unwrap();
        let cycle = self.0.cycles() + 1;
        let second = self.0.time_of_cycle(cycle + 1_000_000) - self.0.time_of_cycle(cycle);
        (1_000_000 * 1_000_000_000_000 + u128::from(second.as_ps()) / 2)
            .div_euclid(u128::from(second.as_ps())) as u64
    }

    pub fn findings(&self) -> Vec<(FindingKind, &'static str)> {
        self.0.sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect()
    }
}
