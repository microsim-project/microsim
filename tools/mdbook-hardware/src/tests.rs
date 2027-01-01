use microsim_registry::registry::Family;
use serde_json::{Value, json};

use crate::page::Page;
use crate::subject::{Subject, subjects};
use crate::{links, pages_add, tables};

fn subject(name: &str) -> Subject {
    let subject = subjects().into_iter().find(|subject| subject.is_called(name));
    subject.unwrap_or_else(|| panic!("no part is called {name}"))
}

fn page(text: &str) -> Result<String, String> {
    let page = Page::new("page", text.to_owned())?;
    page.render(Family::Parts, &subjects()).map(|(content, _)| content)
}

#[track_caller]
fn assert_has(text: &str, line: &str) {
    assert!(text.lines().any(|one| one == line), "no line {line:?} in:\n{text}");
}

/// DS40002061B figure 1-1 and table 9-1, and sections 29.3 and 29.2.
#[test]
fn a_chip_has_its_codes_pins_parameters_fuses_and_documents() {
    let text = tables::tables(&subject("ATmega328P"), 2);
    assert_has(&text, "| `ATmega328P-PU` | 28P3 |");
    assert_has(&text, "| Pad | 32A | 28M1 | 32M1-A | 28P3 | Functions |");
    assert_has(&text, "| `PB5` | 17 | 15 | 17 | 19 | SPI SCK, EXINT PCINT5 |");
    assert_has(&text, "| `VCC` | supply | 1.8 V |  | 5.5 V | 4, 6 | 3 | 4, 6 | 7 |");
    assert_has(
        &text,
        "| `fRC` | Frequency of the calibrated internal RC oscillator | 7.2 MHz | 8 MHz | 8.8 MHz \
         | VCC = 3 V, 25 C |",
    );
    assert_has(&text, "| `CKSEL` | `LOW` | 3:0 | `0b0010` |");
    assert!(text.contains("DS40002061, revision B"), "{text}");
}

/// DS13867 rev 4 tables 2 and 12.
#[test]
fn a_chip_has_the_memory_of_each_code_and_the_numbers_of_its_functions() {
    let text = tables::tables(&subject("STM32C031"), 2);
    assert_has(&text, "| `STM32C031F4P` | TSSOP20 | 16 KiB |");
    assert!(text.contains("| USART2 CTS (AF1), TIM16 CH1 (AF2),"), "{text}");
}

/// PA10 comes after PA9, and not after PA1.
#[test]
fn pads_are_in_the_order_of_their_numbers() {
    let text = tables::tables(&subject("STM32C031"), 2);
    let at = |pad: &str| text.find(&format!("\n| `{pad}` |")).unwrap();
    assert!(at("PA1") < at("PA2") && at("PA9") < at("PA10"));
}

/// DS40002204A table 36-3: the parts for up to 125 °C need 2.7 V at least.
#[test]
fn a_code_that_differs_from_its_chip_says_so() {
    let text = tables::tables(&subject("ATtiny1614"), 2);
    assert_has(&text, "| `ATtiny1614-SSF` | `VDD` | at least 2.7 V, at most 5.5 V |");
}

/// SCLS041J sections 6.3, 6.7 and 5. What its outputs drive through is the same
/// at every supply.
#[test]
fn a_part_has_its_parameters_by_supply() {
    let text = tables::tables(&subject("SN74HC595N"), 2);
    assert_has(&text, "| `SER` | 14 |");
    assert_has(&text, "| `VCC` | supply | 2 V | 5 V | 6 V | 16 |");
    let what = "Delay from RCLK to the outputs QA to QH";
    assert_has(&text, &format!("| `tpd(RCLK-Q)` | {what} | from 2 V |  | 50 ns | 187 ns |"));
    assert_has(&text, &format!("| `tpd(RCLK-Q)` | {what} | from 4.5 V |  | 17 ns | 37 ns |"));
    assert_eq!(text.matches("| `ROL` |").count(), 1);
    assert!(text.contains("| `ROL` | Resistance of an output that drives low | any |"), "{text}");
}

#[test]
fn every_chip_and_part_has_codes_pins_and_documents() {
    for subject in subjects() {
        let text = tables::tables(&subject, 2);
        for heading in ["## Ordering codes", "## Pins", "## Documents"] {
            assert!(text.contains(heading), "{} has no {heading}", subject.name);
        }
        // Each row of a table has as many cells as its head.
        for table in text.split("\n\n").filter(|block| block.starts_with("| ")) {
            let cells = |line: &str| line.replace("\\|", "").matches('|').count();
            let head = cells(table.lines().next().unwrap());
            assert!(table.lines().all(|line| cells(line) == head), "{}:\n{table}", subject.name);
        }
    }
}

#[test]
fn the_generated_half_is_where_the_line_is() {
    let text = page("# X\n\nBefore.\n\n<!-- hardware: SN74HC595D -->\n\nAfter.\n").unwrap();
    let at = |what: &str| text.find(what).unwrap();
    assert!(at("Before.") < at("## Pins") && at("## Pins") < at("After."));
    assert!(!text.contains("<!--"));
}

#[test]
fn several_parts_on_a_page_have_a_heading_each() {
    let text = page("# X\n\n<!-- hardware: SN74HC00N, SN74HC595N -->\n").unwrap();
    assert!(text.contains("\n## SN74HC595N\n\n### Ordering codes\n"), "{text}");
}

#[test]
fn a_page_without_a_part_or_with_one_of_another_crate_is_refused() {
    assert!(page("# X\n").unwrap_err().contains("names no part"));
    let error = page("# X\n\n<!-- hardware: ATmega328P -->\n").unwrap_err();
    assert_eq!(error, "page.md names ATmega328P, which its crate does not have");
    assert!(Page::new("page", "No heading".into()).is_err());
}

#[test]
fn links_from_a_page_lead_to_the_book() {
    let line = "<!-- hardware: SN74HC595N -->";
    let text = "[a](../../docs/time.md) and [b](../../avr/docs/atmega328p.md)";
    let text = page(&format!("# X\n\n{text}\n\n{line}\n")).unwrap();
    assert_has(&text, "[a](../time.md) and [b](atmega328p.md)");
    let error = page(&format!("# X\n\n[c](../../avr/src/lib.rs)\n\n{line}\n")).unwrap_err();
    assert!(error.contains("a file that the book does not have"), "{error}");
}

fn chapter(path: &str, content: &str, sub_items: &[Value]) -> Value {
    json!({ "Chapter": {
        "name": path, "content": content, "number": [1], "sub_items": sub_items, "path": path,
        "source_path": path, "parent_names": [],
    }})
}

#[test]
fn links_to_a_page_lead_to_the_book_from_any_folder() {
    let inner = chapter("guide/b.md", "[x](../../avr/docs/x.md)", &[]);
    let mut outer = chapter("a.md", "[x](../avr/docs/x.md) [y](../avr/docs/y.md)", &[inner]);
    links(&mut outer, &[("avr/docs/x.md".to_owned(), "x")]);
    let outer = &outer["Chapter"];
    assert_eq!(outer["content"], "[x](hardware/x.md) [y](../avr/docs/y.md)");
    let inner = &outer["sub_items"][0]["Chapter"];
    assert_eq!(inner["content"], "[x](../hardware/x.md)");
}

/// The other items of the book, such as the title of a part, stay as they are.
#[test]
fn the_pages_are_under_supported_hardware_by_family() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let title = json!({ "PartTitle": "Reference" });
    let parent = chapter("hardware.md", "", &[]);
    let mut book = json!({ "items": [title.clone(), "Separator", parent] });
    pages_add(&mut book, &root).unwrap();
    assert_eq!(book["items"][0], title);
    assert_eq!(book["items"][1], "Separator");
    let group = &book["items"][2]["Chapter"]["sub_items"][0]["Chapter"];
    assert_eq!(group["name"], "Microchip AVR");
    assert_eq!(group["number"], json!([1, 1]));
    let children = group["sub_items"].as_array().unwrap();
    let page = children.iter().map(|child| &child["Chapter"]);
    let page = page.into_iter().find(|page| page["name"] == "ATmega328P").unwrap();
    assert_eq!(page["path"], "hardware/atmega328p.md");
    assert_eq!(page["source_path"], "../avr/docs/atmega328p.md");
    assert_eq!(page["parent_names"], json!(["hardware.md", "Microchip AVR"]));

    let error = pages_add(&mut json!({ "items": [] }), &root).unwrap_err();
    assert_eq!(error, "the book has no page hardware.md");
}
