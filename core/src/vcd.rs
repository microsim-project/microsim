//! Waveform output in VCD format, readable by GTKWave and Surfer.

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::fmt::{self, Write};
use std::ops::Bound;

use crate::sim::Time;
use crate::sim::net::{NetId, Nets, Wave};

/// VCD identifier code for the n-th signal: printable ASCII, base 94.
fn identifier(mut index: usize) -> String {
    let mut code = String::new();
    loop {
        code.push(char::from(b'!' + (index % 94) as u8));
        index /= 94;
        if index == 0 {
            return code;
        }
    }
}

/// Write the history of the given nets as a VCD file.
///
/// `end` is the time the simulation was run to. It becomes the last
/// timestamp, so the waveform extends to the end of the run even when
/// nothing changed late on.
///
/// The edges of a clock are written up to `end`, which takes several bytes for
/// each: a second of 16 MHz has 32 million.
pub fn write(out: &mut impl Write, nets: &Nets, selected: &[NetId], end: Time) -> fmt::Result {
    writeln!(out, "$timescale 1ps $end")?;
    writeln!(out, "$scope module board $end")?;
    for (index, &net) in selected.iter().enumerate() {
        // Names with spaces would break the format.
        let name = nets.name(net).replace(char::is_whitespace, "_");
        writeln!(out, "$var wire 1 {} {name} $end", identifier(index))?;
    }
    writeln!(out, "$upscope $end")?;
    writeln!(out, "$enddefinitions $end")?;

    // Merge the changes of the nets by time, and by the order of the nets
    // within a timestamp. They are taken one at a time, as a clock has many.
    let mut changes: Vec<_> = selected.iter().map(|&net| changes(nets, net, end)).collect();
    let mut next: BinaryHeap<_> = changes
        .iter_mut()
        .enumerate()
        .filter_map(|(index, changes)| changes.next().map(|(time, value)| (time, index, value)))
        .map(Reverse)
        .collect();

    let mut current = None;
    while let Some(Reverse((time, index, value))) = next.pop() {
        if let Some((time, value)) = changes[index].next() {
            next.push(Reverse((time, index, value)));
        }
        if current != Some(time) {
            writeln!(out, "#{}", time.as_ps())?;
            current = Some(time);
        }
        writeln!(out, "{value}{}", identifier(index))?;
    }
    if current.is_none_or(|last| last < end) {
        writeln!(out, "#{}", end.as_ps())?;
    }
    Ok(())
}

/// The value that `net` starts with at time zero, and each that it changes to,
/// with its time. The edges of a clock that runs end at `end`.
fn changes(nets: &Nets, net: NetId, end: Time) -> impl Iterator<Item = (Time, char)> {
    let to = match nets.wave(net) {
        Wave::Steady(_) => Bound::Unbounded,
        Wave::Clock { .. } => Bound::Included(end),
    };
    let start = (Time::ZERO, nets.level_at(net, Time::ZERO).vcd());
    let changes = nets.changes_in(net, (Bound::Unbounded, to));
    std::iter::once(start).chain(changes.map(|change| (change.time, change.to.vcd())))
}

/// Write the history of every net.
pub fn write_all(out: &mut impl Write, nets: &Nets, end: Time) -> fmt::Result {
    let all: Vec<NetId> = nets.ids().collect();
    write(out, nets, &all, end)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::net::{Drive, Electrical, Rails, Square};
    use crate::units::Frequency;

    /// The component that the drivers of these tests belong to.
    const BENCH: crate::finding::ComponentId = crate::finding::ComponentId(0);

    #[test]
    fn writes_definitions_then_changes_in_time_order() {
        let mut nets = Nets::new();
        let led = nets.add("LED");
        let button = nets.add("user button");
        let led_driver = nets.add_driver(led, BENCH, Electrical::PLACEHOLDER);
        let button_driver = nets.add_driver(button, BENCH, Electrical::PLACEHOLDER);
        nets.drive(button_driver, Drive::PullUp, Time::ZERO);
        nets.drive(led_driver, Drive::Low, Time::from_ns(100));
        nets.drive(led_driver, Drive::High, Time::from_ns(250));
        nets.drive(button_driver, Drive::Low, Time::from_ns(250));

        let mut text = String::new();
        write_all(&mut text, &nets, Time::from_us(1)).unwrap();
        assert_eq!(
            text,
            "$timescale 1ps $end\n\
             $scope module board $end\n\
             $var wire 1 ! LED $end\n\
             $var wire 1 \" user_button $end\n\
             $upscope $end\n\
             $enddefinitions $end\n\
             #0\n\
             z!\n\
             1\"\n\
             #100000\n\
             0!\n\
             #250000\n\
             1!\n\
             0\"\n\
             #1000000\n"
        );

        // A selection keeps only those nets, and renumbers them.
        let mut text = String::new();
        write(&mut text, &nets, &[button], Time::from_ns(250)).unwrap();
        assert!(text.contains("$var wire 1 ! user_button $end\n"));
        assert!(!text.contains("LED"));
        assert!(text.ends_with("#250000\n0!\n"));
    }

    #[test]
    fn identifiers_are_unique_printable_codes() {
        assert_eq!(identifier(0), "!");
        assert_eq!(identifier(93), "~");
        assert_eq!(identifier(94), "!\"");
        let codes: std::collections::BTreeSet<String> = (0..10_000).map(identifier).collect();
        assert_eq!(codes.len(), 10_000);
        assert!(codes.iter().all(|code| code.bytes().all(|b| (b'!'..=b'~').contains(&b))));
    }

    #[test]
    fn a_clock_is_written_edge_by_edge_up_to_the_end() {
        let mut nets = Nets::new();
        let rails = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
        let clk = nets.add("CLK");
        let d = nets.add("D");
        let clock = nets.add_driver_on(clk, BENCH, rails, Electrical::PLACEHOLDER);
        let data = nets.add_driver_on(d, BENCH, rails, Electrical::PLACEHOLDER);
        let square = Square::new(Frequency::from_mhz(100), Time::ZERO);
        nets.drive(clock, Drive::Clock(square), Time::ZERO);
        nets.drive(data, Drive::High, Time::from_ns(10));

        let mut text = String::new();
        write(&mut text, &nets, &[clk, d], Time::from_ns(16)).unwrap();
        let (_, changes) = text.split_once("$enddefinitions $end\n").unwrap();
        assert_eq!(changes, "#0\n1!\nz\"\n#5000\n0!\n#10000\n1!\n1\"\n#15000\n0!\n#16000\n");
    }
}
