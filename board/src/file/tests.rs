use microsim_core::param::Param;
use microsim_core::units::{Capacitance, Frequency, Ratio, Resistance, Voltage};

use super::{Error, File, Firmware, Kind, On, Source, Supply, Value};

/// The file `text`, with a name.
fn parse(text: &str) -> Result<File, Error> {
    File::parse(&format!("name = \"test\"\n{text}"))
}

/// The key and the message of the error that `text` gives.
fn refused(text: &str) -> (String, String) {
    let error = parse(text).expect_err("the file is refused");
    (error.key, error.message)
}

/// The kind of the component U1 with the keys `keys`.
fn kind(keys: &str) -> Kind {
    let mut file = parse(&format!("[component.U1]\n{keys}")).unwrap();
    file.components.remove("U1").unwrap().kind
}

fn net(name: &str) -> On {
    On::Net(name.into())
}

fn pin(component: &str, pin: &str) -> On {
    On::Pin { component: component.into(), pin: pin.into() }
}

/// The examples of `FORMAT.md` that are whole files.
fn examples() -> Vec<File> {
    let blocks = include_str!("../../FORMAT.md").split("```toml\n").skip(1);
    let blocks = blocks.map(|block| block.split("```").next().unwrap());
    blocks.filter(|block| block.contains("name = ")).map(|block| block.parse().unwrap()).collect()
}

#[test]
fn the_formats_example_of_a_board_reads_as_it_says() {
    let uno = &examples()[0];
    assert_eq!(uno.name, "arduino-uno-r3-sans-usb");
    assert_eq!(uno.firmware, Some(Firmware { component: "ZU4".into(), address: None }));
    let gnd = || "GND".to_owned();
    assert_eq!(uno.supplies["5V"], Supply { voltage: Voltage::from_mv(5000), reference: gnd() });
    assert_eq!(uno.supplies["3V3"], Supply { voltage: Voltage::from_mv(3300), reference: gnd() });
    assert_eq!(uno.pins["D7"], pin("ZU4", "PD7"));
    assert_eq!(uno.pins["RESET"], net("RESET"));
    let zu4 = &uno.components["ZU4"];
    let Kind::Part(part) = &zu4.kind else { panic!("ZU4 is a part") };
    assert_eq!(part.name, "ATmega328P-PU");
    assert_eq!(
        part.fuses.iter().map(|(name, &value)| (&name[..], value)).collect::<Vec<_>>(),
        [("CKDIV8", 1), ("CKSEL", 0b1111)]
    );
    assert_eq!(zu4.pins["PC6"], net("RESET"));
    assert_eq!(
        uno.components["Y2"].kind,
        Kind::Resonator {
            frequency: Frequency::from_mhz(16),
            capacitors: Capacitance::from_pf(15),
        }
    );
}

#[test]
fn the_formats_example_of_a_board_on_another_reads_as_it_says() {
    let file = &examples()[1];
    assert_eq!(
        file.components["UNO"].kind,
        Kind::Board {
            source: Source::Name("arduino-uno-r3-sans-usb".into()),
            firmware: Some("firmware.elf".into()),
        }
    );
    let r1 = &file.components["R1"];
    assert_eq!(
        r1.kind,
        Kind::Resistor {
            resistance: Resistance::from_ohms(10_000),
            tolerance: Some(Ratio::from_percent(5)),
        }
    );
    assert_eq!(r1.pins["1"], pin("UNO", "D7"));
    assert_eq!(r1.pins["2"], pin("UNO", "5V"));
}

#[test]
fn a_part_takes_every_key_of_a_part() {
    let kind = kind(
        r#"part = "RP2040"
           firmware = "app.elf"
           contents = "flash.bin"
           memory = { rom = "bootrom.bin" }
           fuse = { LOW = 3 }
           revision = "B2"
           param = { tA = "minimum", tB = "typical", tC = "maximum", tD = "70 ms" }"#,
    );
    let Kind::Part(part) = kind else { panic!("U1 is a part") };
    assert_eq!(part.firmware.as_deref(), Some("app.elf"));
    assert_eq!(part.contents.as_deref(), Some("flash.bin"));
    assert_eq!(part.memories["rom"], "bootrom.bin");
    assert_eq!(part.fuses["LOW"], 3);
    assert_eq!(part.revision.as_deref(), Some("B2"));
    assert_eq!(part.params["tA"], Value::Preset(Param::Minimum));
    assert_eq!(part.params["tB"], Value::Preset(Param::Typical));
    assert_eq!(part.params["tC"], Value::Preset(Param::Maximum));
    assert_eq!(part.params["tD"], Value::Own("70 ms".into()));
}

#[test]
fn a_passive_component_has_its_value() {
    assert_eq!(kind(r#"capacitor = "100 nF""#), Kind::Capacitor(Capacitance::from_nf(100)));
    let resistance = Resistance::from_ohms(330);
    assert_eq!(kind(r#"resistor = "330 ohm""#), Kind::Resistor { resistance, tolerance: None });
}

#[test]
fn a_board_that_ends_in_toml_is_a_path() {
    let board = |source| Kind::Board { source, firmware: None };
    assert_eq!(kind(r#"board = "pico""#), board(Source::Name("pico".into())));
    let path = "boards/pico.toml";
    assert_eq!(kind(&format!("board = {path:?}")), board(Source::Path(path.into())));
}

#[test]
fn only_the_first_full_stop_separates_a_component_from_its_pin() {
    let file = parse(
        r#"
        [pin]
        A = "U1.P1.3"
        B = "UNO.U1.PD7"
        [component.U1]
        part = "MSP430G2553IN20"
        pin = { "P1.4" = "UNO.D7" }
        [component.UNO]
        board = "uno"
        "#,
    );
    let file = file.unwrap();
    assert_eq!(file.pins["A"], pin("U1", "P1.3"));
    assert_eq!(file.pins["B"], pin("UNO", "U1.PD7"));
    assert_eq!(file.components["U1"].pins["P1.4"], pin("UNO", "D7"));
}

#[test]
fn an_error_shows_its_key() {
    let error = parse(r#"component.U1 = { part = "" }"#).unwrap_err();
    assert_eq!(error.to_string(), "component.U1.part: it is empty");
}

#[test]
fn a_key_that_the_format_does_not_have_is_refused_with_its_line() {
    for text in [
        "colour = \"red\"",
        "[component.U1]\npart = \"X\"\nled = \"red\"",
        "[power.5V]\nvoltage = \"5 V\"\nreference = \"GND\"\ncurrent = \"1 A\"",
        "[firmware]\ncomponent = \"U1\"\nfile = \"a.elf\"",
    ] {
        let (key, message) = refused(text);
        assert_eq!(key, "");
        assert!(message.contains("unknown field"), "{message}");
        assert!(message.contains("line "), "{message}");
    }
}

#[test]
fn a_supply_without_a_voltage_or_a_reference_is_refused() {
    let (_, message) = refused("[power.5V]\nvoltage = \"5 V\"");
    assert!(message.contains("missing field `reference`"), "{message}");
    let (_, message) = refused("[power.5V]\nreference = \"GND\"");
    assert!(message.contains("missing field `voltage`"), "{message}");
}

#[test]
fn a_file_without_a_name_is_refused() {
    let message = File::parse("").unwrap_err().message;
    assert!(message.contains("missing field `name`"), "{message}");
    assert_eq!(File::parse("name = \"\"").unwrap_err().key, "name");
}

#[test]
fn a_component_of_no_kind_or_of_two_is_refused() {
    let (key, message) = refused("[component.U1]\npin = {}");
    assert_eq!(key, "component.U1");
    assert!(message.starts_with("nothing says what it is"), "{message}");
    let two = refused("[component.U1]\npart = \"X\"\nboard = \"uno\"");
    assert_eq!(two, ("component.U1".into(), "it is both a part and a board".into()));
}

#[test]
fn a_key_of_another_kind_is_refused() {
    let part_only =
        ["contents = \"a.bin\"", "memory = {}", "fuse = {}", "revision = \"A\"", "param = {}"];
    let board = part_only.map(|key| ("board = \"uno\"", key));
    let others = [
        ("board = \"uno\"", "tolerance = \"5 %\""),
        ("part = \"X\"", "tolerance = \"5 %\""),
        ("resistor = \"1 kohm\"", "firmware = \"a.elf\""),
        ("capacitor = \"1 nF\"", "tolerance = \"5 %\""),
        ("crystal = \"8 MHz\"", "param = {}"),
        ("crystal = \"8 MHz\"", "capacitors = \"15 pF\""),
    ];
    for (kind, key) in board.into_iter().chain(others) {
        let name = key.split(' ').next().unwrap();
        let (at, message) = refused(&format!("[component.U1]\n{kind}\n{key}"));
        assert_eq!(at, format!("component.U1.{name}"), "{kind}");
        assert_eq!(message, "a component of this kind does not take it");
    }
}

#[test]
fn a_plural_key_is_refused_and_the_error_names_the_singular_one() {
    for (key, singular) in [("pins", "pin"), ("params", "param"), ("fuses", "fuse")] {
        let (_, message) = refused(&format!("[component.U1]\npart = \"X\"\n{key} = {{}}"));
        assert!(message.contains(&format!("unknown field `{key}`")), "{message}");
        assert!(message.contains(&format!("`{singular}`")), "{message}");
    }
    let (_, message) = refused("[pins]\nA = \"A\"");
    assert!(message.contains("unknown field `pins`") && message.contains("`pin`"), "{message}");
}

#[test]
fn a_value_that_is_no_quantity_or_is_zero_is_refused() {
    for (kind, value) in [
        ("resistor", "330"),
        ("resistor", "0 ohm"),
        ("capacitor", "10 ohm"),
        ("capacitor", "0 F"),
        ("crystal", "fast"),
        ("crystal", "0 Hz"),
        ("resonator", "0 Hz"),
    ] {
        let (key, _) = refused(&format!("[component.X1]\n{kind} = {value:?}"));
        assert_eq!(key, format!("component.X1.{kind}"), "{value}");
    }
    let (key, _) = refused("[power.5V]\nvoltage = \"5\"\nreference = \"GND\"");
    assert_eq!(key, "power.5V.voltage");
}

#[test]
fn a_supply_of_no_voltage_or_below_its_reference_is_refused() {
    for voltage in ["0 V", "-12 V"] {
        let text = format!("[power.A]\nvoltage = {voltage:?}\nreference = \"GND\"");
        assert_eq!(refused(&text).0, "power.A.voltage");
    }
}

#[test]
fn a_tolerance_is_below_100_percent() {
    let with =
        |tolerance| format!("[component.R1]\nresistor = \"1 kohm\"\ntolerance = {tolerance:?}");
    assert!(parse(&with("99.9 %")).is_ok());
    assert_eq!(refused(&with("100 %")).0, "component.R1.tolerance");
}

#[test]
fn an_empty_path_is_refused() {
    let part = "[component.U1]\npart = \"X\"\n";
    assert_eq!(refused(&format!("{part}firmware = \"\"")).0, "component.U1.firmware");
    assert_eq!(refused(&format!("{part}contents = \"\"")).0, "component.U1.contents");
    assert_eq!(refused(&format!("{part}memory = {{ rom = \"\" }}")).0, "component.U1.memory.rom");
}

#[test]
fn a_name_with_a_full_stop_or_without_a_letter_is_refused() {
    let supply = "voltage = \"5 V\"\nreference";
    for (text, key) in [
        ("[component.\"U.1\"]\npart = \"X\"".into(), "component.U.1"),
        ("[component.\"\"]\npart = \"X\"".into(), "component."),
        ("[pin]\n\"D.7\" = \"D7\"".into(), "pin.D.7"),
        ("[pin]\n\"\" = \"D7\"".into(), "pin."),
        (format!("[power.\"5.0V\"]\n{supply} = \"GND\""), "power.5.0V"),
        (format!("[power.5V]\n{supply} = \"A.GND\""), "power.5V.reference"),
        (format!("[power.5V]\n{supply} = \"\""), "power.5V.reference"),
    ] {
        assert_eq!(refused(&text).0, key, "{text}");
    }
}

#[test]
fn a_pin_on_an_empty_name_is_refused() {
    for on in ["", ".", "U1.", ".PB5"] {
        let (key, _) = refused(&format!("[component.U1]\npart = \"X\"\npin = {{ 1 = {on:?} }}"));
        assert_eq!(key, "component.U1.pin.1", "{on:?}");
    }
    let (key, _) = refused("[component.U1]\npart = \"X\"\npin = { \"\" = \"A\" }");
    assert_eq!(key, "component.U1.pin");
}

#[test]
fn a_pin_of_a_component_that_the_board_does_not_have_is_refused() {
    let (key, message) = refused("[pin]\nD7 = \"U2.PD7\"");
    assert_eq!((&key[..], &message[..]), ("pin.D7", "the board has no component U2"));
}

#[test]
fn a_pin_on_itself_is_refused() {
    let (key, message) = refused("[component.U1]\npart = \"X\"\npin = { 1 = \"U1.1\" }");
    assert_eq!((&key[..], &message[..]), ("component.U1.pin.1", "the pin is on itself"));
}

#[test]
fn a_resistor_has_the_pins_1_and_2_alone() {
    let r1 = "[component.R1]\nresistor = \"1 kohm\"\n";
    assert_eq!(refused(&format!("{r1}pin = {{ 3 = \"A\" }}")).0, "component.R1.pin.3");
    let (key, message) = refused(&format!("[pin]\nA = \"R1.3\"\n{r1}"));
    assert_eq!(key, "pin.A");
    assert_eq!(message, "R1 has no pin 3: its pins are 1 and 2");
}

#[test]
fn a_resonator_has_three_pins_and_capacitors() {
    let y1 = "[component.Y1]\nresonator = \"8 MHz\"\n";
    let whole = format!("{y1}capacitors = \"15 pF\"\n");
    assert!(parse(&format!("{whole}pin = {{ 1 = \"A\", 3 = \"A\" }}")).is_ok());
    let (key, message) = refused(&format!("{whole}pin = {{ 4 = \"A\" }}"));
    assert_eq!(key, "component.Y1.pin.4");
    assert_eq!(message, "there is no such pin: they are 1, 2 and 3");
    assert_eq!(refused(y1).0, "component.Y1.capacitors");
    assert_eq!(refused(&format!("{y1}capacitors = \"0 F\"")).0, "component.Y1.capacitors");
}

/// SSM3J372R datasheet, revision 8.0, section 3: pins 1 to 3.
#[test]
fn a_transistor_has_three_pins_and_a_part_number() {
    let q1 = "[component.Q1]\ntransistor = \"SSM3J372R\"\n";
    assert!(parse(&format!("{q1}pin = {{ 1 = \"A\", 3 = \"A\" }}")).is_ok());
    assert_eq!(refused(&format!("{q1}pin = {{ 4 = \"A\" }}")).0, "component.Q1.pin.4");
    let (key, message) = refused("[component.Q1]\ntransistor = \"BC547\"");
    assert_eq!(key, "component.Q1.transistor");
    assert_eq!(message, "there is no transistor BC547, only SSM3J372R");
}

#[test]
fn a_net_with_one_connection_is_refused() {
    let r1 = "[component.R1]\nresistor = \"1 kohm\"\npin = { 1 = \"LED\" }\n";
    let (key, message) = refused(r1);
    assert_eq!(key, "component.R1.pin.1");
    assert_eq!(message, "nothing else is on the net LED. Is it misspelt?");
    assert!(parse(&format!("[pin]\nLED = \"LED\"\n{r1}")).is_ok());
}

#[test]
fn each_end_of_a_supply_is_a_connection() {
    let power = "[power.5V]\nvoltage = \"5 V\"\nreference = \"GND\"\n";
    let pins = |pins| format!("{power}[component.R1]\nresistor = \"1 kohm\"\npin = {{ {pins} }}");
    assert!(parse(&pins("1 = \"5V\", 2 = \"GND\"")).is_ok());
    assert_eq!(refused(&pins("1 = \"5V\"")).0, "power.5V.reference");
    assert_eq!(refused(&pins("2 = \"GND\"")).0, "power.5V");
}

/// A file with a supply of 1 V for each net and its reference, and each net on
/// a pin of the board.
fn supplies(supplies: &[(&str, &str)]) -> Result<File, Error> {
    let power = supplies.iter().map(|(net, reference)| {
        format!("[power.{net}]\nvoltage = \"1 V\"\nreference = \"{reference}\"\n")
    });
    let pins = ["A", "B", "C", "D"].map(|net| format!("{net} = \"{net}\"\n{net}2 = \"{net}\"\n"));
    parse(&format!("[pin]\n{}{}", pins.concat(), power.collect::<String>()))
}

#[test]
fn supplies_that_form_a_loop_are_refused() {
    for (loop_, last) in [
        (&[("A", "A")][..], "power.A"),
        (&[("A", "B"), ("B", "A")], "power.B"),
        (&[("A", "B"), ("B", "C"), ("C", "A")], "power.C"),
        (&[("A", "D"), ("B", "C"), ("C", "D"), ("D", "B")], "power.D"),
    ] {
        assert_eq!(supplies(loop_).unwrap_err().key, last);
    }
}

#[test]
fn supplies_on_one_reference_or_on_each_other_are_no_loop() {
    assert!(supplies(&[("A", "D"), ("B", "D"), ("C", "D")]).is_ok());
    assert!(supplies(&[("A", "B"), ("B", "C"), ("C", "D")]).is_ok());
}

#[test]
fn firmware_goes_to_a_part_or_a_board_that_the_board_has() {
    let with = |component: &str, address: &str| {
        parse(&format!(
            "[firmware]\ncomponent = {component:?}\n{address}
             [component.U1]\npart = \"X\"
             [component.UNO]\nboard = \"uno\"
             [component.R1]\nresistor = \"1 kohm\""
        ))
    };
    let address = "address = 0x1000_0000";
    let firmware = with("U1", address).unwrap().firmware.unwrap();
    assert_eq!(firmware.address, Some(0x1000_0000));
    assert!(with("UNO", "").is_ok());
    assert_eq!(with("UNO", address).unwrap_err().key, "firmware.address");
    assert_eq!(with("R1", "").unwrap_err().key, "firmware.component");
    assert_eq!(with("U2", "").unwrap_err().message, "the board has no component U2");
}

#[test]
fn what_the_board_allows_is_on_nets_or_pins_that_it_has() {
    let with = |on: &str| {
        parse(&format!("[component.U1]\npart = \"X\"\n[allow]\nfloating-inputs = [{on:?}]"))
    };
    assert_eq!(with("U1.PB5").unwrap().allowed.floating_inputs, [pin("U1", "PB5")]);
    for on in ["", "U1.", "U2.PB5"] {
        assert_eq!(with(on).unwrap_err().key, "allow.floating-inputs", "{on:?}");
    }
    assert!(parse("[allow]\ncontention = [\"A\"]").is_err());
}
