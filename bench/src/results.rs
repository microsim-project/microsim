//! Results, and the files that keep them.

use std::fmt::Write;
use std::path::PathBuf;
use std::process::Command;
use std::time::Duration;
use std::{fs, io};

use crate::benchmark::{Unit, Work};

/// What was measured of one benchmark.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Measurement {
    pub name: String,
    pub wall: Duration,
    pub work: Work,
    /// The host instructions, if they were counted.
    pub instructions: Option<u64>,
}

/// What was measured of several benchmarks.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Results(pub Vec<Measurement>);

impl Results {
    /// The results kept for `revision`, which is anything that git takes for
    /// a commit, or `<commit>-dirty`.
    pub fn of_revision(revision: &str) -> Result<Self, String> {
        let (commit, dirty) =
            revision.strip_suffix("-dirty").map_or((revision, ""), |commit| (commit, "-dirty"));
        let path = path(&format!("{}{dirty}", commit_id(commit)?));
        let text = fs::read_to_string(&path).map_err(|error| {
            format!("no results for {revision}, which --save keeps: {}: {error}", path.display())
        })?;
        Self::parse(&text).map_err(|line| format!("{}: not a result: {line}", path.display()))
    }

    /// Keeps the results for the commit that is checked out, beside those of
    /// other benchmarks. With changes that are not committed, they are for
    /// `<commit>-dirty`.
    pub fn save(&self) -> Result<PathBuf, String> {
        let changed = !git(&["status", "--porcelain"])?.is_empty();
        let dirty = if changed { "-dirty" } else { "" };
        let path = path(&format!("{}{dirty}", commit_id("HEAD")?));
        let failed = |error: io::Error| format!("{}: {error}", path.display());

        let mut kept = match fs::read_to_string(&path) {
            Ok(text) => Self::parse(&text)
                .map_err(|line| format!("{}: not a result: {line}", path.display()))?,
            Err(error) if error.kind() == io::ErrorKind::NotFound => Self(Vec::new()),
            Err(error) => return Err(failed(error)),
        };
        kept.merge(self);
        fs::create_dir_all(path.parent().expect("the file is in a directory")).map_err(failed)?;
        fs::write(&path, kept.text()).map_err(failed)?;
        Ok(path)
    }

    /// The result of the benchmark `name`.
    pub fn get(&self, name: &str) -> Option<&Measurement> {
        self.0.iter().find(|result| result.name == name)
    }

    /// Takes over the results of `new`, in place of those of the same
    /// benchmarks.
    fn merge(&mut self, new: &Self) {
        self.0.retain(|result| new.get(&result.name).is_none());
        self.0.extend(new.0.iter().cloned());
    }

    /// The results as a file has them: a line for each, with its name, the
    /// amount and the unit of its work, its wall time in nanoseconds and its
    /// instructions, or `-`, between tabs.
    fn text(&self) -> String {
        let mut text = String::new();
        for Measurement { name, wall, work: Work { amount, unit }, instructions } in &self.0 {
            let instructions = instructions.map_or("-".to_owned(), |count| count.to_string());
            writeln!(text, "{name}\t{amount}\t{unit}\t{}\t{instructions}", wall.as_nanos())
                .expect("a String takes anything");
        }
        text
    }

    /// The results in a file's `text`, or the first line that is none.
    fn parse(text: &str) -> Result<Self, &str> {
        text.lines().map(|line| line_parse(line).ok_or(line)).collect::<Result<_, _>>().map(Self)
    }
}

fn line_parse(line: &str) -> Option<Measurement> {
    let mut fields = line.split('\t');
    let name = fields.next()?.to_owned();
    let amount = fields.next()?.parse().ok()?;
    let unit = fields.next()?;
    let unit = Unit::ALL.into_iter().find(|known| known.to_string() == unit)?;
    let wall = Duration::from_nanos(fields.next()?.parse().ok()?);
    let instructions = match fields.next()? {
        "-" => None,
        count => Some(count.parse().ok()?),
    };
    let work = Work { amount, unit };
    fields.next().is_none().then_some(Measurement { name, wall, work, instructions })
}

/// The file with the results for `commit`.
fn path(commit: &str) -> PathBuf {
    PathBuf::from(format!("{}/results/{commit}.tsv", env!("CARGO_MANIFEST_DIR")))
}

/// The id of the commit that `revision` names.
fn commit_id(revision: &str) -> Result<String, String> {
    git(&["rev-parse", "--verify", "--end-of-options", &format!("{revision}^{{commit}}")])
}

/// What git prints, run in the repository.
fn git(args: &[&str]) -> Result<String, String> {
    let output = Command::new("git")
        .args(["-C", env!("CARGO_MANIFEST_DIR")])
        .args(args)
        .output()
        .map_err(|error| format!("git: {error}"))?;
    if !output.status.success() {
        return Err(format!("git {}: {}", args.join(" "), String::from_utf8_lossy(&output.stderr)));
    }
    Ok(String::from_utf8_lossy(&output.stdout).trim().to_owned())
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::{Measurement, Results};
    use crate::benchmark::Work;

    fn result(name: &str, instructions: Option<u64>) -> Measurement {
        let (wall, work) = (Duration::from_nanos(1500), Work::cycles(300));
        Measurement { name: name.to_owned(), wall, work, instructions }
    }

    #[test]
    fn a_file_gives_back_the_results_it_was_written_from() {
        let results = Results(vec![result("a/b", Some(9000)), result("a/c", None)]);
        assert_eq!(results.text(), "a/b\t300\tcycles\t1500\t9000\na/c\t300\tcycles\t1500\t-\n");
        assert_eq!(Results::parse(&results.text()), Ok(results));
    }

    #[test]
    fn a_line_that_is_no_result_is_named() {
        assert_eq!(Results::parse("a/b\t300\tcycles"), Err("a/b\t300\tcycles"));
        assert_eq!(Results::parse("a/b\t300\tapples\t1\t-"), Err("a/b\t300\tapples\t1\t-"));
    }

    #[test]
    fn saving_some_benchmarks_keeps_the_results_of_the_others() {
        let mut kept = Results(vec![result("a", Some(1)), result("b", Some(2))]);
        kept.merge(&Results(vec![result("a", Some(3))]));
        assert_eq!(kept, Results(vec![result("b", Some(2)), result("a", Some(3))]));
    }
}
