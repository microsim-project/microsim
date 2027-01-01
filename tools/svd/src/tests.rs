//! What the parser makes of a small SVD written to the CMSIS-SVD
//! specification (<https://open-cmsis-pack.github.io/svd-spec/main/>).

use super::*;

/// A cut-down device that uses every part of the specification the parser
/// reads.
const SAMPLE: &str = r#"<?xml version="1.0" encoding="utf-8"?>
<device schemaVersion="1.1">
  <name>SAMPLE</name>
  <version>1.4</version>
  <description>A sample device</description>
  <cpu>
    <name>CM0PLUS</name>
    <revision>r0p1</revision>
    <endian>little</endian>
    <mpuPresent>false</mpuPresent>
    <fpuPresent>0</fpuPresent>
    <nvicPrioBits>2</nvicPrioBits>
    <vendorSystickConfig>false</vendorSystickConfig>
  </cpu>
  <addressUnitBits>8</addressUnitBits>
  <width>32</width>
  <size>0x20</size>
  <resetValue>0x0</resetValue>
  <resetMask>0xFFFFFFFF</resetMask>
  <peripherals>
    <peripheral>
      <name>GPIOA</name>
      <description>General-purpose I/Os</description>
      <groupName>GPIO</groupName>
      <baseAddress>0x50000000</baseAddress>
      <addressBlock>
        <offset>0x0</offset>
        <size>0x400</size>
        <usage>registers</usage>
      </addressBlock>
      <registers>
        <register>
          <name>GPIOA_MODER</name>
          <description>GPIO port mode register</description>
          <addressOffset>0x0</addressOffset>
          <resetValue>0xEBFFFFFF</resetValue>
        </register>
        <register>
          <name>GPIOA_IDR</name>
          <addressOffset>0x10</addressOffset>
        </register>
      </registers>
    </peripheral>
    <peripheral>
      <name>TIM14</name>
      <groupName>TIM</groupName>
      <baseAddress>0x40002000</baseAddress>
      <size>16</size>
      <resetValue>0x1234</resetValue>
      <resetMask>0xFFFF</resetMask>
      <registers>
        <register>
          <name>TIM14_CR1</name>
          <addressOffset>0x0</addressOffset>
        </register>
        <register>
          <name>TIM14_CNT</name>
          <addressOffset>0x24</addressOffset>
          <size>32</size>
          <resetValue>0</resetValue>
          <resetMask>0xFFFFFFFF</resetMask>
        </register>
      </registers>
    </peripheral>
    <peripheral>
      <name>USART1</name>
      <description>Universal synchronous asynchronous receiver transmitter</description>
      <groupName>USART</groupName>
      <baseAddress>0x40013800</baseAddress>
      <addressBlock>
        <offset>0x0</offset>
        <size>0x400</size>
        <usage>registers</usage>
      </addressBlock>
      <interrupt>
        <name>USART1</name>
        <value>27</value>
      </interrupt>
      <registers>
        <register>
          <name>USART_CR1_enabled</name>
          <addressOffset>0x0</addressOffset>
        </register>
        <register>
          <name>USART_CR1_disabled</name>
          <alternateRegister>USART_CR1_enabled</alternateRegister>
          <addressOffset>0x0</addressOffset>
        </register>
        <register>
          <name>USART_ISR</name>
          <alternateGroup>enabled</alternateGroup>
          <addressOffset>0x1C</addressOffset>
          <resetValue>0x000000C0</resetValue>
        </register>
      </registers>
    </peripheral>
    <peripheral derivedFrom="USART1">
      <name>USART2</name>
      <baseAddress>0x40004400</baseAddress>
      <interrupt>
        <name>USART2</name>
        <value>28</value>
      </interrupt>
    </peripheral>
    <peripheral derivedFrom="USART1">
      <name>USART4</name>
      <groupName>USART basic</groupName>
      <baseAddress>0x40004C00</baseAddress>
      <resetValue>0x55</resetValue>
    </peripheral>
  </peripherals>
</device>
"#;

/// `text` with `old`, which it has exactly once, replaced by `new`.
fn with(text: &str, old: &str, new: &str) -> String {
    assert_eq!(text.matches(old).count(), 1, "{old:?} is not in the sample once");
    text.replacen(old, new, 1)
}

fn sample() -> Device {
    parse(SAMPLE).unwrap()
}

#[test]
fn the_device_has_its_name_version_and_bus() {
    let device = sample();
    assert_eq!(device.name, "SAMPLE");
    assert_eq!(device.version.as_deref(), Some("1.4"));
    assert_eq!(device.description.as_deref(), Some("A sample device"));
    assert_eq!(device.address_unit_bits, 8);
    assert_eq!(device.width, 32);
}

#[test]
fn the_cpu_is_read_with_booleans_written_either_way() {
    let cpu = sample().cpu.unwrap();
    assert_eq!(
        cpu,
        Cpu {
            name: "CM0PLUS".into(),
            revision: "r0p1".into(),
            endian: "little".into(),
            mpu_present: false,
            fpu_present: false,
            nvic_prio_bits: 2,
            vendor_systick_config: false,
        }
    );
}

#[test]
fn a_device_need_not_describe_its_cpu() {
    let start = SAMPLE.find("  <cpu>").unwrap();
    let end = SAMPLE.find("</cpu>\n").unwrap() + "</cpu>\n".len();
    let xml = format!("{}{}", &SAMPLE[..start], &SAMPLE[end..]);
    assert_eq!(parse(&xml).unwrap().cpu, None);
}

#[test]
fn a_boolean_other_than_true_false_1_or_0_is_an_error() {
    let xml = with(SAMPLE, "<mpuPresent>false</mpuPresent>", "<mpuPresent>no</mpuPresent>");
    assert!(matches!(
        parse(&xml),
        Err(Error::NotABoolean { element, value, .. }) if element == "mpuPresent" && value == "no"
    ));
}

#[test]
fn peripherals_are_in_the_order_of_the_file() {
    let names: Vec<_> = sample().peripherals.iter().map(|p| p.name.clone()).collect();
    assert_eq!(names, ["GPIOA", "TIM14", "USART1", "USART2", "USART4"]);
}

#[test]
fn a_peripheral_has_its_base_address_blocks_and_interrupts() {
    let device = sample();
    let usart = device.peripheral("USART1").unwrap();
    assert_eq!(usart.group_name.as_deref(), Some("USART"));
    assert_eq!(usart.base_address, 0x4001_3800);
    assert_eq!(
        usart.address_blocks,
        [AddressBlock { offset: 0, size: 0x400, usage: "registers".into() }]
    );
    assert_eq!(usart.interrupts, [Interrupt { name: "USART1".into(), value: 27 }]);
    assert_eq!(usart.derived_from, None);
}

#[test]
fn a_register_takes_what_it_does_not_give_from_the_device() {
    let device = sample();
    let gpio = device.peripheral("GPIOA").unwrap();
    let moder = gpio.register("GPIOA_MODER").unwrap();
    assert_eq!((moder.offset, moder.size), (0, 32));
    assert_eq!((moder.reset_value, moder.reset_mask), (0xEBFF_FFFF, 0xFFFF_FFFF));
    assert_eq!(moder.description.as_deref(), Some("GPIO port mode register"));
    let idr = gpio.register("GPIOA_IDR").unwrap();
    assert_eq!((idr.offset, idr.size, idr.reset_value), (0x10, 32, 0));
}

#[test]
fn a_register_takes_what_it_does_not_give_from_its_peripheral_before_the_device() {
    let device = sample();
    let timer = device.peripheral("TIM14").unwrap();
    let cr1 = timer.register("TIM14_CR1").unwrap();
    assert_eq!((cr1.size, cr1.reset_value, cr1.reset_mask), (16, 0x1234, 0xFFFF));
    let cnt = timer.register("TIM14_CNT").unwrap();
    assert_eq!((cnt.size, cnt.reset_value, cnt.reset_mask), (32, 0, 0xFFFF_FFFF));
}

/// "Elements not defined on a more general level, must be defined at
/// <register> level at the latest." The specification, registerPropertiesGroup.
#[test]
fn a_register_property_missing_at_every_level_is_an_error() {
    let xml =
        with(SAMPLE, "  <resetMask>0xFFFFFFFF</resetMask>\n  <peripherals>", "  <peripherals>");
    let error = parse(&xml).unwrap_err();
    assert!(
        matches!(&error, Error::Missing { what, .. } if what.contains("<resetMask> of register GPIOA_MODER")),
        "{error}"
    );
}

/// Raspberry Pi's rp2040.svd, version 0.1, has no `<resetMask>` anywhere.
/// A mask given by the caller stands in where the file gives none, and
/// nowhere else.
#[test]
fn a_reset_mask_the_file_leaves_out_can_be_given() {
    let xml =
        with(SAMPLE, "  <resetMask>0xFFFFFFFF</resetMask>\n  <peripherals>", "  <peripherals>");
    let device = parse_with(&xml, Defaults { reset_mask: Some(0x0000_FFFF) }).unwrap();
    let moder = device.peripheral("GPIOA").unwrap().register("GPIOA_MODER").unwrap();
    assert_eq!(moder.reset_mask, 0x0000_FFFF);
    let given = parse_with(SAMPLE, Defaults { reset_mask: Some(0) }).unwrap();
    assert_eq!(given, sample(), "the file's own masks count first");
}

#[test]
fn alternate_registers_and_groups_are_kept() {
    let device = sample();
    let usart = device.peripheral("USART1").unwrap();
    let disabled = usart.register("USART_CR1_disabled").unwrap();
    assert_eq!(disabled.alternate_register.as_deref(), Some("USART_CR1_enabled"));
    assert_eq!(disabled.offset, 0);
    let isr = usart.register("USART_ISR").unwrap();
    assert_eq!(isr.alternate_group.as_deref(), Some("enabled"));
}

/// "Specify the peripheral name from which to inherit data. Elements
/// specified subsequently override inherited values." The specification,
/// peripheral.
#[test]
fn a_derived_peripheral_takes_what_it_does_not_give_from_its_source() {
    let device = sample();
    let source = device.peripheral("USART1").unwrap();
    let derived = device.peripheral("USART2").unwrap();
    assert_eq!(derived.derived_from.as_deref(), Some("USART1"));
    assert_eq!(derived.base_address, 0x4000_4400);
    assert_eq!(derived.description, source.description);
    assert_eq!(derived.group_name.as_deref(), Some("USART"));
    assert_eq!(derived.address_blocks, source.address_blocks);
    assert_eq!(derived.registers, source.registers);
}

#[test]
fn a_derived_peripheral_has_its_own_interrupts_only() {
    let device = sample();
    let usart2 = device.peripheral("USART2").unwrap();
    assert_eq!(usart2.interrupts, [Interrupt { name: "USART2".into(), value: 28 }]);
    assert_eq!(device.peripheral("USART4").unwrap().interrupts, []);
}

#[test]
fn what_a_derived_peripheral_gives_takes_the_place_of_its_sources() {
    let device = sample();
    let usart4 = device.peripheral("USART4").unwrap();
    assert_eq!(usart4.group_name.as_deref(), Some("USART basic"));
    // Its reset value is for the registers it inherits that give none.
    assert_eq!(usart4.register("USART_CR1_enabled").unwrap().reset_value, 0x55);
    assert_eq!(usart4.register("USART_ISR").unwrap().reset_value, 0xC0);
}

#[test]
fn a_peripheral_may_be_derived_from_one_later_in_the_file() {
    let xml = with(
        SAMPLE,
        r#"<peripheral derivedFrom="USART1">
      <name>USART4</name>"#,
        r#"<peripheral derivedFrom="USART2">
      <name>USART4</name>"#,
    );
    let xml = with(
        &xml,
        "<peripheral>\n      <name>GPIOA</name>",
        r#"<peripheral derivedFrom="USART4">
      <name>GPIOA</name>"#,
    );
    let device = parse(&xml).unwrap();
    let gpio = device.peripheral("GPIOA").unwrap();
    // What it gives itself stays its own.
    assert_eq!(gpio.group_name.as_deref(), Some("GPIO"));
    assert_eq!(gpio.registers.len(), 2);
    let usart4 = device.peripheral("USART4").unwrap();
    assert_eq!(usart4.registers.len(), 3);
}

#[test]
fn a_peripheral_derived_from_one_the_device_lacks_is_an_error() {
    let xml = with(
        SAMPLE,
        r#"<peripheral derivedFrom="USART1">
      <name>USART2</name>"#,
        r#"<peripheral derivedFrom="USART9">
      <name>USART2</name>"#,
    );
    assert_eq!(
        parse(&xml),
        Err(Error::UnknownSource { peripheral: "USART2".into(), source: "USART9".into() })
    );
}

#[test]
fn peripherals_derived_from_each_other_are_an_error() {
    let xml = with(
        SAMPLE,
        "<peripheral>\n      <name>USART1</name>",
        r#"<peripheral derivedFrom="USART2">
      <name>USART1</name>"#,
    );
    assert!(matches!(parse(&xml), Err(Error::Cycle { .. })));
}

#[test]
fn two_peripherals_of_one_name_are_an_error() {
    let xml = with(SAMPLE, "<name>USART4</name>", "<name>USART2</name>");
    assert_eq!(parse(&xml), Err(Error::Duplicate { peripheral: "USART2".into() }));
}

/// The registers of TIM14 as names and offsets, with `extra` after its CR1.
fn timer_with(extra: &str) -> Result<Vec<(String, u32)>, Error> {
    let xml = with(
        SAMPLE,
        "<register>\n          <name>TIM14_CNT</name>",
        &format!("{extra}<register>\n          <name>TIM14_CNT</name>"),
    );
    let device = parse(&xml)?;
    let timer = device.peripheral("TIM14").unwrap();
    Ok(timer.registers.iter().map(|r| (r.name.clone(), r.offset)).collect())
}

fn named(registers: &[(&str, u32)]) -> Vec<(String, u32)> {
    registers.iter().map(|&(name, offset)| (name.to_owned(), offset)).collect()
}

/// The specification, cluster: a cluster's registers count from its own offset,
/// and clusters nest.
#[test]
fn registers_of_a_cluster_are_named_after_it_and_count_from_its_offset() {
    let registers = timer_with(
        "<cluster><name>PSEL</name><addressOffset>0x8</addressOffset>
           <register><name>TXD</name><addressOffset>0x4</addressOffset></register>
           <cluster><name>IN</name><addressOffset>0x8</addressOffset>
             <register><name>RXD</name><addressOffset>0x4</addressOffset></register>
           </cluster>
         </cluster>",
    );
    assert_eq!(
        registers.unwrap(),
        named(&[("TIM14_CR1", 0), ("PSEL_TXD", 0xC), ("PSEL_IN_RXD", 0x14), ("TIM14_CNT", 0x24)])
    );
}

/// The specification, dimElementGroup: `%s` or `[%s]` in the name stands for
/// the index, and each element is `<dimIncrement>` after the one before.
#[test]
fn an_array_of_registers_becomes_a_register_for_each_index() {
    for name in ["CC[%s]", "CC%s"] {
        let registers = timer_with(&format!(
            "<register><dim>3</dim><dimIncrement>4</dimIncrement><name>{name}</name>
             <addressOffset>0x10</addressOffset></register>"
        ));
        assert_eq!(
            registers.unwrap(),
            named(&[
                ("TIM14_CR1", 0),
                ("CC0", 0x10),
                ("CC1", 0x14),
                ("CC2", 0x18),
                ("TIM14_CNT", 0x24)
            ]),
            "{name}"
        );
    }
}

#[test]
fn an_array_takes_the_indices_that_it_lists() {
    let registers = timer_with(
        "<register><dim>2</dim><dimIncrement>4</dimIncrement><dimIndex>A, 7</dimIndex>
           <name>CC%s</name><addressOffset>0x10</addressOffset></register>",
    );
    assert_eq!(
        registers.unwrap(),
        named(&[("TIM14_CR1", 0), ("CCA", 0x10), ("CC7", 0x14), ("TIM14_CNT", 0x24)])
    );
}

/// CMSIS-SVD, `dimIndexType`: a range of numbers.
#[test]
fn an_array_takes_the_indices_of_a_range() {
    let registers = timer_with(
        "<register><dim>2</dim><dimIncrement>4</dimIncrement><dimIndex>2-3</dimIndex>
           <name>CC%s</name><addressOffset>0x10</addressOffset></register>",
    );
    assert_eq!(
        registers.unwrap(),
        named(&[("TIM14_CR1", 0), ("CC2", 0x10), ("CC3", 0x14), ("TIM14_CNT", 0x24)])
    );
}

#[test]
fn an_array_of_clusters_repeats_its_registers_and_arrays() {
    let registers = timer_with(
        "<cluster><dim>2</dim><dimIncrement>0x20</dimIncrement><name>CH[%s]</name>
           <addressOffset>0x100</addressOffset>
           <register><name>EEP</name><addressOffset>0</addressOffset></register>
           <register><dim>0x2</dim><dimIncrement>4</dimIncrement><name>TEP[%s]</name>
             <addressOffset>4</addressOffset></register>
         </cluster>",
    );
    assert_eq!(
        registers.unwrap(),
        named(&[
            ("TIM14_CR1", 0),
            ("CH0_EEP", 0x100),
            ("CH0_TEP0", 0x104),
            ("CH0_TEP1", 0x108),
            ("CH1_EEP", 0x120),
            ("CH1_TEP0", 0x124),
            ("CH1_TEP1", 0x128),
            ("TIM14_CNT", 0x24)
        ])
    );
}

#[test]
fn a_register_takes_what_it_does_not_give_from_its_cluster_before_the_peripheral() {
    let xml = with(
        SAMPLE,
        "<register>\n          <name>TIM14_CNT</name>",
        "<cluster><name>C</name><addressOffset>8</addressOffset><resetValue>7</resetValue>
           <register><name>R</name><addressOffset>0</addressOffset></register>
         </cluster><register>\n          <name>TIM14_CNT</name>",
    );
    let device = parse(&xml).unwrap();
    let register = device.peripheral("TIM14").unwrap().register("C_R").unwrap();
    assert_eq!((register.size, register.reset_value, register.reset_mask), (16, 7, 0xFFFF));
}

#[test]
fn what_cannot_be_flattened_is_refused() {
    let register =
        |inner: &str| format!("<register>{inner}<addressOffset>0x10</addressOffset></register>");
    for (extra, what) in [
        (
            register(
                "<dim>2</dim><dimIncrement>4</dimIncrement><dimIndex>0-2</dimIndex>\
                 <name>R%s</name>",
            ),
            "register R%s, whose <dimIndex> lists no 2",
        ),
        (
            register("<dim>2</dim><dimIncrement>4</dimIncrement><name>R</name>"),
            "register R, an array without %s",
        ),
        (
            register("<dim>2</dim><dimIncrement>0xFFFFFFFF</dimIncrement><name>R%s</name>"),
            "register R%s, at an offset beyond 32 bits",
        ),
        (
            "<register derivedFrom=\"TIM14_CR1\"><name>R</name></register>".into(),
            "a derived register",
        ),
        ("<cluster derivedFrom=\"C\"><name>D</name></cluster>".into(), "a derived cluster"),
        (
            "<cluster><name>D</name><alternateCluster>C</alternateCluster></cluster>".into(),
            "an alternate cluster",
        ),
        (
            format!(
                "<cluster><name>C</name><addressOffset>0</addressOffset>{}</cluster>",
                register("<name>R</name><alternateRegister>S</alternateRegister>")
            ),
            "an alternate register in a cluster",
        ),
    ] {
        let result = timer_with(&extra);
        assert!(
            matches!(&result, Err(Error::Unsupported { what: refused, .. }) if refused.starts_with(what)),
            "{what}: {result:?}"
        );
    }
    let xml = with(SAMPLE, "<name>TIM14</name>", "<dim>2</dim><name>TIM14</name>");
    assert!(matches!(
        parse(&xml),
        Err(Error::Unsupported { what, .. }) if what.starts_with("an array of peripherals")
    ));
}

#[test]
fn numbers_are_decimal_hexadecimal_or_binary() {
    assert_eq!(number("42"), Some(42));
    assert_eq!(number("+42"), Some(42));
    assert_eq!(number("0x2A"), Some(42));
    assert_eq!(number("0X2a"), Some(42));
    assert_eq!(number("#101010"), Some(42));
    assert_eq!(number("0xFFFFFFFF"), Some(u32::MAX));
}

#[test]
fn a_number_that_is_scaled_malformed_or_too_large_is_refused() {
    for text in ["4k", "1M", "", "0x", "#102", "0x1_0", "-1", "0x100000000", "4294967296"] {
        assert_eq!(number(text), None, "{text:?}");
    }
}

#[test]
fn a_malformed_number_is_an_error_at_its_line() {
    let xml = with(
        SAMPLE,
        "<baseAddress>0x40002000</baseAddress>",
        "<baseAddress>0x4000200G</baseAddress>",
    );
    let line = SAMPLE[..SAMPLE.find("<baseAddress>0x40002000").unwrap()].lines().count() as u32;
    assert_eq!(
        parse(&xml),
        Err(Error::NotANumber { element: "baseAddress".into(), value: "0x4000200G".into(), line })
    );
}

#[test]
fn a_document_that_is_not_a_device_is_an_error() {
    assert!(matches!(parse("<chip/>"), Err(Error::Missing { what, .. }) if what == "<device>"));
    assert!(matches!(parse("<device>"), Err(Error::Xml(_))));
}

/// The bits of TIM14_CR1 of the sample with `fields` in it.
fn bits(fields: &str) -> Option<u32> {
    let offset = "<name>TIM14_CR1</name>\n          <addressOffset>0x0</addressOffset>";
    let device = parse(&with(SAMPLE, offset, &format!("{offset}<fields>{fields}</fields>")));
    device.unwrap().peripheral("TIM14").unwrap().registers[0].bits
}

/// The specification's "bitRangeLsbMsbStyle", "bitRangeOffsetWidthStyle" and
/// "bitRangePattern".
#[test]
fn fields_give_their_bits_in_any_of_three_ways() {
    assert_eq!(bits("<field><name>A</name><bitRange>[9:8]</bitRange></field>"), Some(0x300));
    assert_eq!(bits("<field><name>A</name><lsb>4</lsb><msb>6</msb></field>"), Some(0x70));
    let offset = "<field><name>A</name><bitOffset>31</bitOffset><bitWidth>1</bitWidth></field>";
    assert_eq!(bits(offset), Some(1 << 31));
    let whole = "<field><name>A</name><bitOffset>0</bitOffset><bitWidth>32</bitWidth></field>";
    assert_eq!(bits(whole), Some(u32::MAX));
}

#[test]
fn a_registers_bits_are_those_of_all_its_fields() {
    let fields = "<field><name>A</name><bitRange>[0:0]</bitRange></field>
                  <field><name>B</name><bitRange>[7:4]</bitRange></field>";
    assert_eq!(bits(fields), Some(0xF1));
    assert_eq!(sample().peripheral("GPIOA").unwrap().registers[0].bits, Some(0));
}

#[test]
fn a_register_with_a_field_that_is_not_read_has_no_known_bits() {
    let array = "<field><dim>2</dim><dimIncrement>1</dimIncrement><name>A%s</name>
                 <bitRange>[0:0]</bitRange></field>";
    let derived = "<field derivedFrom=\"B\"><name>A</name><bitRange>[0:0]</bitRange></field>";
    let beyond = "<field><name>A</name><bitRange>[32:31]</bitRange></field>";
    let backwards = "<field><name>A</name><bitRange>[3:4]</bitRange></field>";
    for field in [array, derived, beyond, backwards, "<field><name>A</name></field>"] {
        assert_eq!(bits(field), None, "{field}");
    }
}
