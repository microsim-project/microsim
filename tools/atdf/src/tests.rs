use super::*;

/// A cut-down ATDF in the shape of Microchip's: one peripheral whose
/// registers are placed at an offset.
const SAMPLE: &str = r#"<?xml version='1.0' encoding='UTF-8'?>
<avr-tools-device-file schema-version="0.3">
  <variants>
    <variant ordercode="ATtest-AU" pinout="TQFP32" package="TQFP32" speedmax="20000000"/>
  </variants>
  <devices>
    <device name="ATtest" architecture="AVR8" family="megaAVR">
      <address-spaces>
        <address-space endianness="little" name="prog" id="prog" start="0x0000" size="0x8000">
          <memory-segment start="0x0000" size="0x8000" type="flash" name="FLASH" pagesize="0x80"/>
        </address-space>
        <address-space endianness="little" name="data" id="data" start="0" size="2304">
          <memory-segment type="io" size="0x00e0" start="0x0020" name="MAPPED_IO"/>
          <memory-segment type="ram" size="0x0800" start="0x0100" name="IRAM"/>
        </address-space>
      </address-spaces>
      <peripherals>
        <module name="USART">
          <instance name="USART0" caption="USART">
            <register-group name="USART0" name-in-module="USART0" offset="0x10" address-space="data"/>
            <signals>
              <signal group="TXD" function="default" pad="PD1"/>
              <signal group="P" pad="PD0" index="0"/>
            </signals>
          </instance>
        </module>
      </peripherals>
      <interrupts>
        <interrupt index="18" name="USART_RX" caption="USART Rx Complete"/>
        <interrupt index="19" module-instance="USART0" name="UDRE"/>
      </interrupts>
      <property-groups>
        <property-group name="SIGNATURES">
          <property name="SIGNATURE0" value="0x1e"/>
        </property-group>
      </property-groups>
    </device>
  </devices>
  <modules>
    <module caption="USART" name="USART">
      <register-group caption="USART" name="USART0">
        <register caption="Data" name="UDR0" offset="0xB6" size="1" mask="0xFF"/>
        <register name="UBRR0" offset="0xB4" size="2" mask="0x0FFF" initval="0x0000">
          <bitfield caption="Low bits" mask="0x00FF" name="UBRRL" values="ENUM_LOW"/>
        </register>
      </register-group>
      <value-group name="ENUM_LOW">
        <value caption="The lowest" name="LOWEST" value="0x00"/>
      </value-group>
    </module>
  </modules>
  <pinouts>
    <pinout name="TQFP32" caption="TQFP32">
      <pin position="1" pad="PD3"/>
      <pin position="3" pad="GND"/>
    </pinout>
  </pinouts>
</avr-tools-device-file>
"#;

#[test]
fn a_device_is_read_with_its_memories_peripherals_and_interrupts() {
    let device = parse(SAMPLE).unwrap();
    assert_eq!(
        (&device.name[..], &device.architecture[..], &device.family[..]),
        ("ATtest", "AVR8", "megaAVR")
    );
    let data = device.address_space("data").unwrap();
    assert_eq!((data.start, data.size), (0, 2304), "decimal numbers too");
    let ram = data.segment("IRAM").unwrap();
    assert_eq!((&ram.kind[..], ram.start, ram.size), ("ram", 0x100, 0x800));
    assert_eq!(ram.page_size, None);
    let flash = device.address_space("prog").unwrap().segment("FLASH").unwrap();
    assert_eq!(flash.page_size, Some(0x80));

    let usart = device.peripheral("USART0").unwrap();
    assert_eq!(usart.module, "USART");
    assert_eq!(
        usart.signals,
        [
            Signal {
                group: "TXD".into(),
                pad: "PD1".into(),
                index: None,
                function: Some("default".into())
            },
            Signal { group: "P".into(), pad: "PD0".into(), index: Some(0), function: None },
        ]
    );

    let rx = device.interrupt("USART_RX").unwrap();
    assert_eq!((rx.index, rx.module_instance.as_deref()), (18, None));
    let udre = device.interrupt("UDRE").unwrap();
    assert_eq!(
        (udre.index, udre.module_instance.as_deref(), udre.caption.as_deref()),
        (19, Some("USART0"), None)
    );
}

#[test]
fn parts_and_the_pins_of_their_packages_are_read() {
    let device = parse(SAMPLE).unwrap();
    assert_eq!(
        device.variants,
        [Variant {
            ordercode: "ATtest-AU".into(),
            package: "TQFP32".into(),
            pinout: Some("TQFP32".into())
        }]
    );
    assert_eq!(
        device.pinouts,
        [Pinout {
            name: "TQFP32".into(),
            pins: vec![("1".into(), "PD3".into()), ("3".into(), "GND".into())]
        }]
    );
}

#[test]
fn a_file_without_parts_or_pinouts_has_none() {
    let start = SAMPLE.find("  <variants>").unwrap();
    let end = SAMPLE.find("  <devices>").unwrap();
    let without = format!("{}{}", &SAMPLE[..start], &SAMPLE[end..]);
    let start = without.find("  <pinouts>").unwrap();
    let end = without.find("</avr-tools-device-file>").unwrap();
    let without = format!("{}{}", &without[..start], &without[end..]);
    let device = parse(&without).unwrap();
    assert!(device.variants.is_empty() && device.pinouts.is_empty());
}

#[test]
fn registers_are_placed_at_their_group_offset() {
    let device = parse(SAMPLE).unwrap();
    let registers = device.registers("data");
    let placed: Vec<_> = registers
        .iter()
        .map(|r| (&r.peripheral.name[..], &r.register.name[..], r.address))
        .collect();
    assert_eq!(placed, [("USART0", "UDR0", 0xC6), ("USART0", "UBRR0", 0xC4)]);
    let ubrr = registers[1].register;
    assert_eq!((ubrr.size, ubrr.mask, ubrr.initial), (2, Some(0x0FFF), Some(0)));
    assert_eq!(ubrr.bitfields[0].mask, 0xFF);
    assert!(device.registers("io").is_empty(), "nothing is placed in another space");
}

#[test]
fn a_missing_attribute_is_an_error_with_its_line() {
    let xml = SAMPLE.replace(
        r#"<register caption="Data" name="UDR0" offset="0xB6""#,
        r#"<register caption="Data" name="UDR0""#,
    );
    assert_eq!(
        parse(&xml),
        Err(Error::Missing { what: "attribute offset of <register>".into(), line: 42 })
    );
}

#[test]
fn a_number_that_is_not_one_is_an_error() {
    let xml = SAMPLE.replace(r#"mask="0x0FFF""#, r#"mask="0xFFFFFFFFF""#);
    assert_eq!(
        parse(&xml),
        Err(Error::NotANumber { attribute: "mask".into(), value: "0xFFFFFFFFF".into(), line: 43 })
    );
}

#[test]
fn a_placed_group_the_module_lacks_is_an_error() {
    let xml = SAMPLE.replace(r#"name-in-module="USART0""#, r#"name-in-module="USART1""#);
    assert_eq!(
        parse(&xml),
        Err(Error::UnknownGroup {
            peripheral: "USART0".into(),
            module: "USART".into(),
            group: "USART1".into(),
        })
    );
}

#[test]
fn malformed_xml_is_an_error() {
    assert!(matches!(parse("<avr-tools-device-file>"), Err(Error::Xml(_))));
}

#[test]
fn properties_are_read_by_group_and_name() {
    let device = parse(SAMPLE).unwrap();
    assert_eq!(device.property("SIGNATURES", "SIGNATURE0"), Some("0x1e"));
    assert_eq!(device.property("SIGNATURES", "SIGNATURE1"), None);
    assert_eq!(device.property("OCD", "SIGNATURE0"), None);
}

#[test]
fn a_bitfield_names_the_value_group_of_its_values() {
    let device = parse(SAMPLE).unwrap();
    let module = device.module("USART").unwrap();
    let bitfield = &module.register_groups[0].registers[1].bitfields[0];
    assert_eq!(bitfield.values.as_deref(), Some("ENUM_LOW"));
    let group = &module.value_groups[0];
    assert_eq!(group.name, "ENUM_LOW");
    let value = Value { name: "LOWEST".into(), caption: Some("The lowest".into()), value: 0 };
    assert_eq!(group.values, [value]);
}
