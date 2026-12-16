//! S-expressions, as KiCad writes them: lists in parentheses of bare or
//! quoted atoms and further lists.

use crate::{Error, error};

/// An atom or a list, with the line it starts on.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Item {
    Atom(String, usize),
    List(Vec<Item>, usize),
}

impl Item {
    pub fn line(&self) -> usize {
        match self {
            Item::Atom(_, line) | Item::List(_, line) => *line,
        }
    }

    /// A list's first item, if it is an atom: `ref` in `(ref U1)`.
    pub fn key(&self) -> Option<&str> {
        match self {
            Item::List(items, _) => match items.first() {
                Some(Item::Atom(key, _)) => Some(key),
                _ => None,
            },
            Item::Atom(..) => None,
        }
    }

    /// The lists in a list whose key is `key`.
    pub fn children<'a>(&'a self, key: &'a str) -> impl Iterator<Item = &'a Item> {
        let items = match self {
            Item::List(items, _) => &items[..],
            Item::Atom(..) => &[],
        };
        items.iter().filter(move |item| item.key() == Some(key))
    }

    /// The one list in a list whose key is `key`, if any. Two are an error.
    pub fn only<'a>(&'a self, key: &'a str) -> Result<Option<&'a Item>, Error> {
        let mut found = self.children(key);
        let first = found.next();
        match found.next() {
            Some(second) => error(second.line(), format!("({key} is given twice")),
            None => Ok(first),
        }
    }

    /// The value of a list of one atom after its key: `U1` in `(ref U1)`.
    pub fn value(&self) -> Result<&str, Error> {
        match self {
            Item::List(items, _) => match &items[..] {
                [Item::Atom(..), Item::Atom(value, _)] => Ok(value),
                _ => error(self.line(), format!("({} is not one value", self.key().unwrap_or(""))),
            },
            Item::Atom(..) => error(self.line(), "an atom where a list was expected"),
        }
    }
}

/// Parse a text of one list.
pub fn parse(text: &str) -> Result<Item, Error> {
    let mut chars = text.chars().peekable();
    let mut line = 1;
    // The lists being read, innermost last, each with its start line.
    let mut open: Vec<(Vec<Item>, usize)> = Vec::new();
    let mut root = None;
    while let Some(c) = chars.next() {
        let item = match c {
            '\n' => {
                line += 1;
                continue;
            }
            c if c.is_whitespace() => continue,
            '(' => {
                open.push((Vec::new(), line));
                continue;
            }
            ')' => match open.pop() {
                Some((items, start)) => Item::List(items, start),
                None => return error(line, "a ) closes no list"),
            },
            '"' => {
                let start = line;
                let mut atom = String::new();
                loop {
                    match chars.next() {
                        Some('"') => break,
                        Some('\\') => return error(line, "escapes in strings are not supported"),
                        Some(c) => {
                            if c == '\n' {
                                line += 1;
                            }
                            atom.push(c);
                        }
                        None => return error(start, "a string is not closed"),
                    }
                }
                Item::Atom(atom, start)
            }
            c => {
                let mut atom = String::from(c);
                while let Some(&c) = chars.peek() {
                    if c.is_whitespace() || matches!(c, '(' | ')' | '"') {
                        break;
                    }
                    atom.push(c);
                    chars.next();
                }
                Item::Atom(atom, line)
            }
        };
        match open.last_mut() {
            Some((items, _)) => items.push(item),
            None if root.is_none() && matches!(item, Item::List(..)) => root = Some(item),
            None => return error(line, "text after the netlist"),
        }
    }
    if let Some((_, start)) = open.last() {
        return error(*start, "a list is not closed");
    }
    match root {
        Some(root) => Ok(root),
        None => error(line, "the netlist is empty"),
    }
}
