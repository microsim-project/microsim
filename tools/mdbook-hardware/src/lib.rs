//! Adds a page for each chip and part to Microsim's book.
//!
//! A page is a file in the folder `docs` of the part's crate, such as
//! `avr/docs/atmega328p.md`, which is written by hand. Where it has a line such
//! as `<!-- hardware: ATmega328P -->`, the page of the book has what the
//! description of that chip or part says: its ordering codes, its pins, its
//! parameters and its documents. A part around the chips goes by any of its
//! ordering codes. One line may name several, separated by commas, such as the
//! speed grades of a memory.
//!
//! The pages are under "Supported hardware" in the book, by family. A link from
//! another page of the book names the file in the crate, as it has to on
//! GitHub, and leads to the page in the book.

use std::path::Path;

use microsim_registry::registry::Family;
use serde_json::{Value, json};

pub mod page;
pub mod subject;
mod tables;

use page::Page;
use subject::Subject;

/// The page of the book that the others are under.
const PARENT: &str = "hardware.md";

/// The folder of the pages in the book.
const FOLDER: &str = "hardware";

/// Each family of parts, with the folder of its crate and what the book calls
/// it, in the order of the book.
pub const FAMILIES: &[(Family, &str, &str)] = &[
    (Family::Avr, "avr", "Microchip AVR"),
    (Family::Stm32, "stm32", "STMicroelectronics STM32"),
    (Family::Stm8, "stm8", "STMicroelectronics STM8"),
    (Family::Py32, "py32", "Puya PY32"),
    (Family::Msp430, "msp430", "Texas Instruments MSP430"),
    (Family::Rp, "rp", "Raspberry Pi"),
    (Family::Nrf, "nrf", "Nordic nRF"),
    (Family::Lpc, "lpc", "NXP LPC"),
    (Family::Ch32, "ch32", "WCH CH32V"),
    (Family::Esp, "esp", "Espressif"),
    (Family::Parts, "parts", "Parts around the chips"),
];

/// Add the pages to `book`, as mdBook gives it to a preprocessor. `root` is the
/// root of the repository.
pub fn pages_add(book: &mut Value, root: &Path) -> Result<(), String> {
    let subjects = subject::subjects();
    let mut families = Vec::new();
    for &(family, folder, title) in FAMILIES {
        families.push((family, folder, title, page::pages(root, folder)?));
    }
    let files = families.iter().flat_map(|(_, folder, _, pages)| {
        pages.iter().map(move |page| (format!("{folder}/docs/{}.md", page.name), &page.name[..]))
    });
    let files: Vec<_> = files.collect();

    let items = book["items"].as_array_mut().ok_or("mdBook's book has no items")?;
    for item in &mut *items {
        links(item, &files);
    }
    let mut chapters = items.iter_mut().filter_map(|item| item.get_mut("Chapter"));
    let parent = chapters.find(|chapter| chapter["path"] == PARENT);
    let parent = parent.ok_or_else(|| format!("the book has no page {PARENT}"))?;

    let mut groups = Vec::new();
    for (family, folder, title, pages) in &families {
        if !pages.is_empty() {
            let number = groups.len() + 1;
            groups.push(group(parent, number, (folder, title), pages, *family, &subjects)?);
        }
    }
    let children = parent["sub_items"].as_array_mut().ok_or("a page has no list of pages")?;
    children.extend(groups);
    Ok(())
}

/// Have the links in `item` and the pages under it lead to the pages in the
/// book that the `files` of the repository become. Each comes with its page's
/// name.
fn links(item: &mut Value, files: &[(String, &str)]) {
    let Some(chapter) = item.get_mut("Chapter") else { return };
    let (path, content) = (chapter["path"].as_str(), chapter["content"].as_str());
    if let (Some(path), Some(content)) = (path, content) {
        let up = "../".repeat(path.matches('/').count());
        let linked = files.iter().fold(content.to_owned(), |content, (file, page)| {
            content.replace(&format!("{up}../{file}"), &format!("{up}{FOLDER}/{page}.md"))
        });
        chapter["content"] = linked.into();
    }
    for item in chapter["sub_items"].as_array_mut().into_iter().flatten() {
        links(item, files);
    }
}

/// The chapter of a family, the `number`th under `parent`, with its pages.
fn group(
    parent: &Value,
    number: usize,
    (folder, title): (&str, &str),
    pages: &[Page],
    family: Family,
    subjects: &[Subject],
) -> Result<Value, String> {
    let path = format!("{FOLDER}/{folder}.md");
    let mut group = chapter(parent, number, title, &path);
    let mut index = format!("# {title}\n\n| Page | Ordering codes |\n|---|---|\n");
    let mut children = Vec::new();
    for (number, page) in (1..).zip(pages) {
        let (content, codes) = page.render(family, subjects)?;
        let codes: Vec<String> = codes.iter().map(|code| format!("`{code}`")).collect();
        index += &format!("| [{}]({}.md) | {} |\n", page.title, page.name, codes.join(", "));
        let path = format!("{FOLDER}/{}.md", page.name);
        let mut child = chapter(&group, number, &page.title, &path);
        child["content"] = content.into();
        // For the link that edits the page, from the folder of the book.
        child["source_path"] = format!("../{folder}/docs/{}.md", page.name).into();
        children.push(json!({ "Chapter": child }));
    }
    group["content"] = index.into();
    group["sub_items"] = children.into();
    Ok(json!({ "Chapter": group }))
}

/// An empty chapter, the `number`th under `parent`.
fn chapter(parent: &Value, number: usize, title: &str, path: &str) -> Value {
    let with = |list: &Value, last: Value| {
        let mut list = list.as_array().cloned().unwrap_or_default();
        list.push(last);
        list
    };
    json!({
        "name": title,
        "content": "",
        "number": with(&parent["number"], number.into()),
        "sub_items": [],
        "path": path,
        "source_path": null,
        "parent_names": with(&parent["parent_names"], parent["name"].clone()),
    })
}

#[cfg(test)]
mod tests;
