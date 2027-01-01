//! The half of a page that is written by hand.

use std::fs;
use std::path::Path;

use microsim_registry::registry::Family;

use crate::subject::Subject;
use crate::tables;

/// How the line starts that stands for what is generated.
const START: &str = "<!-- hardware:";
/// How it ends.
const END: &str = "-->";

/// A page as it is in the folder `docs` of a crate.
#[derive(Clone, Debug)]
pub struct Page {
    /// The name of its file without `.md`, such as `"atmega328p"`.
    pub name: String,
    /// Its heading.
    pub title: String,
    text: String,
}

/// The pages in the folder `docs` of the crate in `folder`, by title. A crate
/// without that folder has none.
pub fn pages(root: &Path, folder: &str) -> Result<Vec<Page>, String> {
    let path = root.join(folder).join("docs");
    if !path.exists() {
        return Ok(Vec::new());
    }
    let failed = |error| format!("{}: {error}", path.display());
    let mut pages = Vec::new();
    for entry in fs::read_dir(&path).map_err(failed)? {
        let path = entry.map_err(failed)?.path();
        if path.extension().is_some_and(|extension| extension == "md") {
            let text = fs::read_to_string(&path).map_err(failed)?;
            let name = path.file_stem().unwrap_or_default().to_string_lossy();
            pages.push(Page::new(&name, text)?);
        }
    }
    pages.sort_by(|one, next| one.title.cmp(&next.title));
    Ok(pages)
}

impl Page {
    /// The page `name` with the Markdown `text`, which starts with its heading.
    pub fn new(name: &str, text: String) -> Result<Page, String> {
        let title = text.lines().next().and_then(|line| line.strip_prefix("# "));
        let title = title.ok_or_else(|| format!("{name}.md does not start with a heading"))?;
        Ok(Page { name: name.to_owned(), title: title.to_owned(), text })
    }

    /// The chips and parts that the page names, line by line.
    pub fn names(&self) -> impl Iterator<Item = Vec<&str>> {
        self.text.lines().filter_map(names)
    }

    /// The page of the book, and the ordering codes on it.
    ///
    /// An error if it names no chip or part of `family`, or one that is not
    /// among the `subjects`.
    pub fn render(
        &self,
        family: Family,
        subjects: &[Subject],
    ) -> Result<(String, Vec<&'static str>), String> {
        let (mut content, mut codes) = (String::new(), Vec::new());
        for line in self.text.lines() {
            let Some(names) = names(line) else {
                content += &self.links(line)?;
                content.push('\n');
                continue;
            };
            for name in &names {
                let subject =
                    subjects.iter().find(|one| one.family == family && one.is_called(name));
                let subject = subject.ok_or_else(|| {
                    format!("{}.md names {name}, which its crate does not have", self.name)
                })?;
                codes.extend(subject.listings.iter().map(|listing| listing.name()));
                // Several have a heading each.
                let level = if names.len() > 1 { 3 } else { 2 };
                if level > 2 {
                    content += &format!("## {}\n\n", subject.name);
                }
                content += &tables::tables(subject, level);
            }
        }
        if codes.is_empty() {
            return Err(format!("{}.md names no part: it needs a line {START} X {END}", self.name));
        }
        Ok((content, codes))
    }

    /// `line` with its links as they are from the page's place in the book.
    ///
    /// In the repository a page is in `<crate>/docs`, next to the other crates
    /// and the `docs` of the book. In the book, the pages of all crates are in
    /// one folder of that.
    fn links(&self, line: &str) -> Result<String, String> {
        const UP: &str = "../../";
        let mut parts = line.split(UP);
        let mut linked = parts.next().unwrap_or_default().to_owned();
        for target in parts {
            if let Some(page) = target.strip_prefix("docs/") {
                linked += "../";
                linked += page;
            } else if let Some((folder, page)) = target.split_once("/docs/")
                && !folder.contains(['/', ' ', ')'])
            {
                linked += page;
            } else {
                let name = &self.name;
                return Err(format!(
                    "{name}.md links to a file that the book does not have: {line}"
                ));
            }
        }
        Ok(linked)
    }
}

/// The names in `line`, if it stands for what is generated.
fn names(line: &str) -> Option<Vec<&str>> {
    let names = line.trim().strip_prefix(START)?.strip_suffix(END)?;
    Some(names.split(',').map(str::trim).collect())
}
