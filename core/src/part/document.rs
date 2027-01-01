//! The documents of a part.

use std::borrow::Cow;

/// A document of a part, such as its datasheet, a manual or its errata.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Document {
    /// Its number, or else a short name, such as `"RM0490"`, which comments and
    /// tests cite it by.
    pub id: Cow<'static, str>,
    /// The revision that the model was written from, as the document spells it,
    /// such as `"6"` or `"V1.4"`. One without revisions has its date here, such
    /// as `"1988-03"`.
    pub revision: Cow<'static, str>,
    pub title: Cow<'static, str>,
    /// Where its vendor has it. There may be a later revision by now.
    pub url: Cow<'static, str>,
}

impl Document {
    /// A document that a part's model in Rust names.
    pub const fn new(
        id: &'static str,
        revision: &'static str,
        title: &'static str,
        url: &'static str,
    ) -> Document {
        Document {
            id: Cow::Borrowed(id),
            revision: Cow::Borrowed(revision),
            title: Cow::Borrowed(title),
            url: Cow::Borrowed(url),
        }
    }
}
