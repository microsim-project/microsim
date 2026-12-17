//! Tests cite the KiCad 5.0 Eeschema reference manual, revision 5.0.2, by
//! section. Its samples are of the XML form of the netlist, and are written
//! here in the S-expression form that KiCad exports for its board editor.
//! Version E is tested against the KiCad 10.0 Schematic Editor
//! reference manual, revision 10.0.8, which shows it only by example, and
//! against the form in which Eeschema 10.0.8 exports it.

use super::{Component, Error, LibPart, LibPin, Net, Node, Symbol, read_kicad};

/// The manual's sample netlist, section 15.5, as S-expressions: a 74LS74 and a
/// 74LS04 with a connector, a capacitor and a resistor.
///
/// The source's path is written with slashes: the manual's has backslashes,
/// which the reader does not take, as the manual does not say how they are
/// escaped in this form.
const SAMPLE: &str = r#"(export (version D)
  (design
    (source "F:/kicad_aux/netlist_test/netlist_test.sch")
    (date "29/08/2010 21:07:51")
    (tool "eeschema (2010-08-28 BZR 2458)-unstable"))
  (components
    (comp (ref P1)
      (value CONN_4)
      (libsource (lib conn) (part CONN_4))
      (sheetpath (names /) (tstamps /))
      (tstamp 4C6E2141))
    (comp (ref U2)
      (value 74LS74)
      (libsource (lib 74xx) (part 74LS74))
      (sheetpath (names /) (tstamps /))
      (tstamp 4C6E20BA))
    (comp (ref U1)
      (value 74LS04)
      (libsource (lib 74xx) (part 74LS04))
      (sheetpath (names /) (tstamps /))
      (tstamp 4C6E20A6))
    (comp (ref C1)
      (value CP)
      (libsource (lib device) (part CP))
      (sheetpath (names /) (tstamps /))
      (tstamp 4C6E2094))
    (comp (ref R1)
      (value R)
      (libsource (lib device) (part R))
      (sheetpath (names /) (tstamps /))
      (tstamp 4C6E208A)))
  (libparts)
  (libraries)
  (nets
    (net (code 1) (name GND)
      (node (ref U1) (pin 7))
      (node (ref C1) (pin 2))
      (node (ref U2) (pin 7))
      (node (ref P1) (pin 4)))
    (net (code 2) (name VCC)
      (node (ref R1) (pin 1))
      (node (ref U1) (pin 14))
      (node (ref U2) (pin 4))
      (node (ref U2) (pin 1))
      (node (ref U2) (pin 14))
      (node (ref P1) (pin 1)))
    (net (code 3) (name "")
      (node (ref U2) (pin 6)))
    (net (code 4) (name "")
      (node (ref U1) (pin 2))
      (node (ref U2) (pin 3)))
    (net (code 5) (name /SIG_OUT)
      (node (ref P1) (pin 2))
      (node (ref U2) (pin 5))
      (node (ref U2) (pin 2)))
    (net (code 6) (name /CLOCK_IN)
      (node (ref R1) (pin 2))
      (node (ref C1) (pin 1))
      (node (ref U1) (pin 1))
      (node (ref P1) (pin 3)))))
"#;

/// A netlist of `components` and `nets`, each already written as S-expressions.
fn netlist(components: &str, nets: &str) -> String {
    format!("(export (version D) (components {components}) (nets {nets}))")
}

fn node(reference: &str, pin: &str) -> Node {
    Node { reference: reference.into(), pin: pin.into() }
}

fn symbol(library: &str, part: &str) -> Option<Symbol> {
    Some(Symbol { library: library.into(), part: part.into() })
}

fn message(result: Result<impl std::fmt::Debug, Error>) -> String {
    result.expect_err("the netlist is wrong").to_string()
}

/// The components section lists each component with its reference, value and
/// the symbol it was drawn with.
///
/// Section 15.5.3: "This section contains the list of components in your
/// schematic", each a `comp` with `ref`, `value` and `libsource`, whose `lib`
/// is the library and `part` the component's name inside it.
#[test]
fn components_have_a_reference_value_and_symbol() {
    let netlist = read_kicad(SAMPLE).expect("the sample reads");
    let references: Vec<_> = netlist.components.iter().map(|c| c.reference.as_str()).collect();
    assert_eq!(references, ["P1", "U2", "U1", "C1", "R1"]);
    assert_eq!(
        netlist.component("U2"),
        Some(&Component {
            reference: "U2".into(),
            value: "74LS74".into(),
            footprint: None,
            symbol: symbol("74xx", "74LS74"),
        })
    );
    assert_eq!(netlist.component("U3"), None);
}

/// The nets section lists each net with its code, its name and the pins on it.
/// A net may have no name, and a pin connected to nothing else is a net of its
/// own.
///
/// Section 15.5.6: "This section contains the 'connectivity' of the schematic."
/// Section 15.5's sample has nets named "" and a net of one node.
#[test]
fn nets_list_the_pins_they_connect() {
    let netlist = read_kicad(SAMPLE).expect("the sample reads");
    assert_eq!(netlist.nets.len(), 6);
    assert_eq!(
        netlist.nets[4],
        Net {
            code: 5,
            name: "/SIG_OUT".into(),
            nodes: vec![node("P1", "2"), node("U2", "5"), node("U2", "2")],
        }
    );
    assert_eq!(netlist.nets[2].name, "");
    assert_eq!(netlist.nets[2].nodes, [node("U2", "6")]);
    assert_eq!(netlist.net_of("U2", "14").map(|net| net.name.as_str()), Some("VCC"));
    assert_eq!(netlist.net_of("U2", "8"), None);
}

/// The library parts section gives each symbol's pins: their numbers, names and
/// electrical types.
///
/// Section 15.5.4: the libparts section contains "The list of pins delimiter
/// <pins>", each pin with `num`, `name` and `type`.
#[test]
fn library_parts_give_the_pins_of_each_symbol() {
    let text = r#"(export (version D)
      (libparts
        (libpart (lib device) (part CP)
          (description "Condensateur polarise")
          (footprints (fp CP*) (fp SM*))
          (fields (field (name Reference) C) (field (name Valeur) CP))
          (pins
            (pin (num 1) (name 1) (type passive))
            (pin (num 2) (name 2) (type passive))))))"#;
    let netlist = read_kicad(text).expect("the netlist reads");
    let pin = |number: &str| LibPin {
        number: number.into(),
        name: number.into(),
        kind: "passive".into(),
    };
    let part = LibPart { symbol: symbol("device", "CP").unwrap(), pins: vec![pin("1"), pin("2")] };
    assert_eq!(netlist.parts, std::slice::from_ref(&part));
    assert_eq!(netlist.part(&part.symbol), Some(&part));
}

/// A component's footprint is read where the netlist gives one.
///
/// KiCad 5.0 writes it as `(footprint …)` in a `comp`, as the netlist of Ben
/// Eater's computer shows. The manual's sample has none.
#[test]
fn a_component_may_have_a_footprint() {
    let text = netlist("(comp (ref U1) (value 74LS00) (footprint Package_DIP:DIP-14_W7.62mm))", "");
    let netlist = read_kicad(&text).expect("the netlist reads");
    assert_eq!(netlist.components[0].footprint.as_deref(), Some("Package_DIP:DIP-14_W7.62mm"));
}

/// A name with spaces is quoted, and may be empty.
///
/// Section 15.5: the sample's net names include "". KiCad 5.0 quotes a name
/// with a space, such as `"/A register/A_0"`.
#[test]
fn quoted_names_may_have_spaces() {
    let text = netlist(
        r#"(comp (ref U1) (value "")) (comp (ref U2) (value 74LS173))"#,
        r#"(net (code 1) (name "/A register/A_0") (node (ref U1) (pin 1)) (node (ref U2) (pin 3)))"#,
    );
    let netlist = read_kicad(&text).expect("the netlist reads");
    assert_eq!(netlist.components[0].value, "");
    assert_eq!(netlist.nets[0].name, "/A register/A_0");
}

/// Versions D and E are read, and no other.
///
/// Section 15.5.1: "The file content has the delimiter <export>", `<export
/// version ="D">`. The 10.0.8 manual, "Netlist examples", page 151: `(export
/// (version "E")`.
#[test]
fn only_versions_d_and_e_are_read() {
    assert!(read_kicad("(export (version D))").is_ok());
    assert!(read_kicad("(export (version \"E\"))").is_ok());
    let message_f = message(read_kicad("(export (version F))"));
    assert_eq!(message_f, "line 1: netlist version F is neither D nor E");
    let message_c = message(read_kicad("(export (version C))"));
    assert_eq!(message_c, "line 1: netlist version C is neither D nor E");
    assert_eq!(message(read_kicad("(export)")), "line 1: the netlist has no version");
    assert_eq!(message(read_kicad("(kicad_sch)")), "line 1: a KiCad netlist starts with (export");
}

/// A netlist in version E, laid out as Eeschema 10.0.8 exports it: every value
/// quoted, each element on a line of its own, and the elements that version D
/// does not have.
const VERSION_E: &str = r#"(export
	(version "E")
	(design
		(source "netlist_test.kicad_sch")
		(tool "Eeschema 10.0.8"))
	(components
		(comp
			(ref "U1")
			(value "74LS04")
			(footprint "Package_DIP:DIP-14_W7.62mm")
			(fields
				(field
					(name "Footprint") "Package_DIP:DIP-14_W7.62mm")
				(field
					(name "Datasheet")
				)
			)
			(libsource
				(lib "74xx")
				(part "74LS04")
				(description "Hex Inverter")
			)
			(property
				(name "Sheetname")
				(value "Root")
			)
			(property
				(name "Sheetfile")
				(value "netlist_test.kicad_sch")
			)
			(sheetpath
				(names "/")
				(tstamps "/")
			)
			(tstamps "00000000-0000-0000-0000-00004c6e20a6")
			(units
				(unit
					(name "A")
					(pins
						(pin
							(num "1")
						)
						(pin
							(num "2")
						)
					)
				)
			)
		)
		(comp
			(ref "R1")
			(value "10K")
			(libsource
				(lib "Device")
				(part "R")
				(description "")
			)
		)
	)
	(libparts
		(libpart
			(lib "74xx")
			(part "74LS04")
			(fields
				(field
					(name "Reference") "U")
				(field
					(name "Value") "74LS04")
			)
			(pins
				(pin
					(num "1")
					(name "~")
					(type "input")
				)
				(pin
					(num "2")
					(name "~")
					(type "output")
				)
			)
		)
	)
	(nets
		(net
			(code "1")
			(name "/CLOCK_IN")
			(class "Default")
			(node
				(ref "U1")
				(pin "1")
				(pinfunction "1")
				(pintype "input")
			)
			(node
				(ref "R1")
				(pin "2")
				(pintype "passive")
			)
		)
		(net
			(code "2")
			(name "~{CLOCK}")
			(class "Default")
			(node
				(ref "U1")
				(pin "2")
				(pinfunction "2")
				(pintype "output")
			)
		)
	)
)
"#;

/// The same netlist as [`VERSION_E`], in version D as the manual gives it.
const VERSION_D: &str = r#"(export (version D)
  (components
    (comp (ref U1)
      (value 74LS04)
      (footprint Package_DIP:DIP-14_W7.62mm)
      (libsource (lib 74xx) (part 74LS04))
      (sheetpath (names /) (tstamps /))
      (tstamp 4C6E20A6))
    (comp (ref R1)
      (value 10K)
      (libsource (lib Device) (part R))))
  (libparts
    (libpart (lib 74xx) (part 74LS04)
      (pins
        (pin (num 1) (name ~) (type input))
        (pin (num 2) (name ~) (type output)))))
  (nets
    (net (code 1) (name /CLOCK_IN)
      (node (ref U1) (pin 1))
      (node (ref R1) (pin 2)))
    (net (code 2) (name ~{CLOCK})
      (node (ref U1) (pin 2)))))
"#;

/// A netlist in version E reads as the same netlist in version D. What version
/// E adds, the fields, properties and units of a component and the function and
/// type of a node's pin, is skipped.
///
/// Section 15.5 gives version D's components, library parts and nets. The
/// 10.0.8 manual's example of version E, "Netlist examples", page 151, has the
/// same elements in its components, with `fields`, `property` and quoted values
/// added. Its listing stops before the library parts and nets, which are as
/// Eeschema 10.0.8 exports them.
#[test]
fn version_e_reads_as_version_d() {
    let e = read_kicad(VERSION_E).expect("version E reads");
    let d = read_kicad(VERSION_D).expect("version D reads");
    assert_eq!(e, d);
    assert_eq!(e.components[0].footprint.as_deref(), Some("Package_DIP:DIP-14_W7.62mm"));
    assert_eq!(e.nets[1].name, "~{CLOCK}");
    assert_eq!(e.nets[0].nodes, [node("U1", "1"), node("R1", "2")]);
}

/// What the reader cannot be sure of is an error that names its line.
#[test]
fn a_netlist_that_does_not_add_up_is_an_error() {
    let two = "(comp (ref U1) (value 74LS00))\n(comp (ref U1) (value 74LS04))";
    assert_eq!(message(read_kicad(&netlist(two, ""))), "line 2: two components are U1");
    let no_value = "(comp (ref U1))";
    assert_eq!(message(read_kicad(&netlist(no_value, ""))), "line 1: a component has no value");
    let unknown = "(net (code 1) (name A) (node (ref U9) (pin 1)))";
    assert_eq!(
        message(read_kicad(&netlist("(comp (ref U1) (value 74LS00))", unknown))),
        "line 1: net A names no component U9"
    );
    let twice = "(net (code 1) (name A) (node (ref U1) (pin 1)))\n(net (code 2) (name B) (node (ref U1) (pin 1)))";
    assert_eq!(
        message(read_kicad(&netlist("(comp (ref U1) (value 74LS00))", twice))),
        "line 2: pin 1 of U1 is on nets 1 and 2"
    );
    let codes = "(net (code 1) (name A))\n(net (code 1) (name B))";
    assert_eq!(message(read_kicad(&netlist("", codes))), "line 2: two nets have code 1");
    let doubled = "(comp (ref U1) (value 74LS00) (value 74LS04))";
    assert_eq!(message(read_kicad(&netlist(doubled, ""))), "line 1: (value is given twice");
}

/// A string with a backslash is an error, as the manual does not say how
/// strings are escaped.
#[test]
fn escapes_in_strings_are_an_error() {
    let text = netlist(r#"(comp (ref U1) (value "a\"b"))"#, "");
    assert_eq!(message(read_kicad(&text)), "line 1: escapes in strings are not supported");
}

/// Text that is not one list is an error.
#[test]
fn text_that_is_not_one_list_is_an_error() {
    assert_eq!(message(read_kicad("")), "line 1: the netlist is empty");
    assert_eq!(message(read_kicad("(export (version D)\n")), "line 1: a list is not closed");
    assert_eq!(message(read_kicad("(export (version D)))")), "line 1: a ) closes no list");
    assert_eq!(
        message(read_kicad("(export (version D))\n(export)")),
        "line 2: text after the netlist"
    );
    assert_eq!(message(read_kicad("(export (version \"D))")), "line 1: a string is not closed");
}

/// A pin listed twice on one net is one connection.
///
/// KiCad 5.0 lists a pin that the units of a symbol share once for each unit,
/// as the netlist of Ben Eater's computer shows for the supply pins of its
/// gates.
#[test]
fn a_pin_listed_twice_on_one_net_is_one_connection() {
    let nets = "(net (code 1) (name VCC) (node (ref U1) (pin 14)) (node (ref U1) (pin 14)))";
    let netlist = read_kicad(&netlist("(comp (ref U1) (value 74LS00))", nets)).expect("it reads");
    assert_eq!(netlist.nets[0].nodes, [node("U1", "14")]);
}
