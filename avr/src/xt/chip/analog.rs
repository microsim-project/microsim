//! The analogue peripherals of a chip: the voltage references, the DACs, the
//! comparators and the ADCs, and what is between them.

use microsim_core::ComponentId;
use microsim_core::param::Params;
use microsim_core::sim::net::{Drive, DriverId, NetId, Rails};
use microsim_core::sim::{Builder, Sim, Time};
use microsim_desc::PadDrivers;

use super::super::description::Series;
use super::super::sensor::Sensor;
use super::super::vref::{self, Levels, MOST_LEVELS, Source, Vref};
use super::super::{ac, adc, adc12, dac};
use super::{
    Config, Description, EventNets, INTERNAL, Pads, PeripheralDescription, PeripheralId,
    Peripherals,
};

/// The most DACs that a chip has.
const DACS: usize = 3;

/// What the parameters of the analogue peripherals come to.
pub struct Values {
    /// The references of the ADCs, and those of the DACs and comparators.
    adc: Levels,
    dac: Levels,
    ac: ac::Parameters,
}

impl Values {
    /// Those of `device`, the component `component` of `sim`, as `params`
    /// choose its parameters. Or why its description does not give them.
    pub fn of(
        device: &Description,
        params: &Params,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<Values, String> {
        let time = |symbol: &str| device.parameter(symbol)?.time_in(params, sim, component);
        let volts = |symbol: &str| {
            let voltage = device.parameter(symbol)?.voltage_in(params, sim, component)?;
            Ok::<_, String>(voltage.as_volts())
        };
        let start_up = time("tSTART(VREF)")?;
        let names = vref::levels(device.series);
        let mut supply = [0.0; MOST_LEVELS];
        for (level, least) in names.iter().zip(&mut supply) {
            *least = volts(&format!("VDD{level}"))?;
        }
        let levels = |user: &str| {
            let mut voltages = [0.0; MOST_LEVELS];
            for (level, voltage) in names.iter().zip(&mut voltages) {
                *voltage = volts(&format!("{level}({user})"))?;
            }
            Ok::<_, String>(Levels { volts: voltages, supply, start_up })
        };
        let mut hysteresis = [[0.0; 4]; 2];
        let has_low_power = device.has_low_power_comparator();
        let low_power = if has_low_power { ",LP" } else { "" };
        for (mode, hysteresis) in ["", low_power].into_iter().zip(&mut hysteresis) {
            for (setting, hysteresis) in hysteresis.iter_mut().enumerate() {
                *hysteresis = volts(&format!("VHYS(AC{setting}{mode})"))?;
            }
        }
        let ac = ac::Parameters {
            has_low_power,
            delay: [time("tPD(AC)")?, time(&format!("tPD(AC{low_power})"))?],
            start_up: time("tSTART(AC)")?,
            hysteresis,
        };
        let (adc, dac) = match device.series {
            Series::ZeroAndOne => (levels("ADC")?, levels("DAC")?),
            Series::Two => (levels("ADC")?, levels("AC")?),
        };
        Ok(Values { adc, dac, ac })
    }
}

/// What connects the analogue peripherals.
pub struct Analog<'a> {
    pads: &'a Pads<'a>,
    drivers: &'a PadDrivers,
    values: &'a Values,
    sensor: Sensor,
    /// The outputs of the DACs on nets inside the chip.
    dacs: [Option<(NetId, DriverId)>; DACS],
}

impl<'a> Analog<'a> {
    /// Add the nets between the peripherals of the device that `pads` are of,
    /// a chip of `config`.
    pub fn new(
        config: &Config,
        pads: &'a Pads<'a>,
        drivers: &'a PadDrivers,
        values: &'a Values,
        sim: &mut Builder,
    ) -> Analog<'a> {
        let dacs = std::array::from_fn(|number| {
            let name = format!("DAC{number}");
            pads.device.peripherals.iter().find(|other| other.name == name)?;
            let net = sim.net_add(format!("{name}.OUT"));
            Some((net, sim.driver_add(net, INTERNAL)))
        });
        let sensor = Sensor::new(config.temperature.clone());
        Analog { pads, drivers, values, sensor, dacs }
    }

    /// The net of the pad that has the signal `signal` of `peripheral`.
    fn pin(&self, peripheral: &PeripheralDescription, signal: &str) -> Option<NetId> {
        self.pads.input(&format!("{}.{signal}", peripheral.name)).nets().next()
    }

    /// Add what `peripheral` describes to `peripherals`, if it is an analog
    /// one.
    pub fn peripheral(
        &self,
        peripheral: &PeripheralDescription,
        events: &EventNets,
        peripherals: &mut Peripherals,
        sim: &mut Builder,
    ) -> Result<Option<PeripheralId>, String> {
        let name = &peripheral.name;
        Ok(Some(match &peripheral.kind[..] {
            "vref" => {
                let others = self.pads.device.peripherals.iter();
                let users = others.clone().filter(|other| matches!(&other.kind[..], "dac" | "ac"));
                let users = users.map(|user| user.base).collect();
                let references = others.filter_map(|other| match &other.kind[..] {
                    "adc" => Some(number(other).map(Source::Adc)),
                    // A comparator has that of its DAC, and one of its own on
                    // the chips without a DAC.
                    "dac" | "ac" => Some(number(other).map(Source::Dac)),
                    _ => None,
                });
                let references = references.collect::<Result<_, _>>()?;
                let series = self.pads.device.series;
                peripherals.push(name, Vref::new(peripheral.base, series, references, users))
            }
            "dac" => peripherals.push(name, self.dac(peripheral, sim)?),
            "ac" => peripherals.push(name, self.ac(peripheral, events, sim)?),
            "adc" => match self.pads.device.series {
                Series::ZeroAndOne => peripherals.push(name, self.adc(peripheral, events, sim)?),
                Series::Two => peripherals.push(name, self.adc12(peripheral, events, sim)?),
            },
            _ => return Ok(None),
        }))
    }

    /// The DAC that `peripheral` describes.
    fn dac(
        &self,
        peripheral: &PeripheralDescription,
        sim: &mut Builder,
    ) -> Result<dac::Dac, String> {
        let number = number(peripheral)?;
        let (_, inside) = self.dacs[number].expect("each DAC has a net");
        let signal = format!("{}.OUT", peripheral.name);
        let mut pads = self.pads.device.pads.iter();
        let pad = pads.find(|pad| pad.functions.iter().any(|(name, _)| *name == signal));
        let pin = pad.zip(self.pin(peripheral, "OUT"));
        let pin = pin.map(|(pad, net)| sim.driver_add(net, self.drivers.of(&pad.name)));
        let now = sim.now();
        for driver in pin.into_iter().chain([inside]) {
            sim.nets_mut().drive(driver, Drive::HighZ, now);
        }
        let wires = dac::Wires { inside, pin, rails: rails(sim) };
        Ok(dac::new(peripheral.base, number, wires, self.values.dac))
    }

    /// The comparator that `peripheral` describes.
    fn ac(
        &self,
        peripheral: &PeripheralDescription,
        events: &EventNets,
        sim: &mut Builder,
    ) -> Result<ac::Ac, String> {
        let number = number(peripheral)?;
        let (name, rails) = (&peripheral.name, rails(sim));
        // What never changes, until the comparator aims them.
        let mut crossing =
            || sim.nets_mut().crossing_add_movable(rails.gnd, rails.gnd, 1.0, Time::ZERO);
        let event = format!("{name}_OUT");
        let wires = ac::Wires {
            crossing: crossing(),
            supply: [crossing(), crossing()],
            rails,
            series: self.pads.device.series,
            positive: std::array::from_fn(|pin| self.pin(peripheral, &format!("P{pin}"))),
            negative: std::array::from_fn(|pin| self.pin(peripheral, &format!("N{pin}"))),
            dac: self.dacs[number].map(|(net, _)| net),
            output: self.pads.output(&format!("{name}.OUT")),
            generators: events.generators([&event[..]]),
            waveforms: events.waveform_generators([&format!("{name}.OUT")[..]]),
        };
        let irq = peripheral.interrupt("AC")?;
        let errata = self.pads.errata;
        Ok(ac::new(peripheral.base, irq, number, wires, self.values.dac, self.values.ac, errata))
    }

    /// The ADC of the 2-series that `peripheral` describes.
    fn adc12(
        &self,
        peripheral: &PeripheralDescription,
        events: &EventNets,
        sim: &mut Builder,
    ) -> Result<adc12::Adc, String> {
        let name = &peripheral.name;
        let (event, _) = events.user(name).ok_or_else(|| format!("{name} gets no events"))?;
        let wires = adc12::Wires {
            rails: rails(sim),
            pins: std::array::from_fn(|pin| self.pin(peripheral, &format!("AIN{pin}"))),
            vrefa: self.pin(peripheral, "VREFA"),
            event,
            generators: events.generators(["ADC0_RES", "ADC0_SAMP", "ADC0_WCMP"]),
        };
        let interrupts = adc12::Interrupts {
            error: peripheral.interrupt("ERROR")?,
            result: peripheral.interrupt("RESRDY")?,
            sample: peripheral.interrupt("SAMPRDY")?,
        };
        let Values { adc, dac, .. } = *self.values;
        let sensor = self.sensor.clone();
        Ok(adc12::new(peripheral.base, interrupts, wires, adc, dac, sensor, self.pads.errata))
    }

    /// The ADC of the 0- and 1-series that `peripheral` describes.
    fn adc(
        &self,
        peripheral: &PeripheralDescription,
        events: &EventNets,
        sim: &mut Builder,
    ) -> Result<adc::Adc, String> {
        let name = &peripheral.name;
        let (event, _) = events.user(name).ok_or_else(|| format!("{name} gets no events"))?;
        let wires = adc::Wires {
            rails: rails(sim),
            pins: std::array::from_fn(|pin| self.pin(peripheral, &format!("AIN{pin}"))),
            vrefa: self.pin(peripheral, "VREFA"),
            dacs: self.dacs.map(|dac| dac.map(|(net, _)| net)),
            event,
        };
        let interrupts = adc::Interrupts {
            result: peripheral.interrupt("RESRDY")?,
            window: peripheral.interrupt("WCOMP")?,
        };
        let number = number(peripheral)?;
        let (levels, sensor, errata) = (self.values.adc, self.sensor.clone(), self.pads.errata);
        Ok(adc::new(peripheral.base, number, interrupts, wires, levels, sensor, errata))
    }
}

/// The number that the name of `peripheral` ends with.
fn number(peripheral: &PeripheralDescription) -> Result<usize, String> {
    let number = peripheral.name.chars().last().and_then(|last| last.to_digit(10));
    let number = number.map(|number| number as usize).filter(|&number| number < DACS);
    number.ok_or_else(|| format!("{} has no number below {DACS}", peripheral.name))
}

fn rails(sim: &Builder) -> Rails {
    sim.rails(sim.component()).expect("a chip is built on its rails")
}
