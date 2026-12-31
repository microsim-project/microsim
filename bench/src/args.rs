//! The command line.

pub const USAGE: &str = "\
Usage: just bench [NAME...] [--save] [--against REVISION] [--wall]

Runs the benchmarks whose names contain a NAME, or all of them.

  --save              keep the results for the current commit
  --against REVISION  compare with the results kept for a commit
  --wall              only measure wall time, which needs no valgrind
";

/// What to do.
#[derive(Debug, PartialEq, Eq)]
pub enum Command {
    Help,
    Bench(Args),
    /// Prepare the benchmark `name` and, with `run`, run it once. This is the
    /// process that valgrind counts the instructions of.
    Child {
        name: String,
        run: bool,
    },
}

/// Which benchmarks to run, and what to do with the results.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Args {
    /// Parts of the wanted names. All are wanted if there are none.
    pub names: Vec<String>,
    pub save: bool,
    pub against: Option<String>,
    pub wall: bool,
}

impl Args {
    pub fn parse(args: impl IntoIterator<Item = String>) -> Result<Command, String> {
        let mut args = args.into_iter();
        let mut parsed = Args::default();
        while let Some(arg) = args.next() {
            match &arg[..] {
                "--help" | "-h" => return Ok(Command::Help),
                "--save" => parsed.save = true,
                "--wall" => parsed.wall = true,
                "--against" => {
                    parsed.against = Some(args.next().ok_or("--against needs a revision")?);
                }
                "--child-prepare" | "--child-run" => {
                    let name = args.next().ok_or_else(|| format!("{arg} needs a name"))?;
                    return Ok(Command::Child { name, run: arg == "--child-run" });
                }
                option if option.starts_with('-') => {
                    return Err(format!("there is no option {option}"));
                }
                _ => parsed.names.push(arg),
            }
        }
        Ok(Command::Bench(parsed))
    }

    /// Whether to run the benchmark `name`.
    pub fn wants(&self, name: &str) -> bool {
        self.names.is_empty() || self.names.iter().any(|wanted| name.contains(wanted))
    }
}

#[cfg(test)]
mod tests {
    use super::{Args, Command};

    fn parse(line: &str) -> Result<Command, String> {
        Args::parse(line.split_whitespace().map(str::to_owned))
    }

    #[test]
    fn names_and_options_mix() {
        let args = Args {
            names: vec!["rp2040".into(), "arith".into()],
            save: true,
            against: Some("HEAD~3".into()),
            wall: false,
        };
        assert_eq!(parse("rp2040 --save --against HEAD~3 arith"), Ok(Command::Bench(args)));
    }

    #[test]
    fn an_unknown_option_is_an_error() {
        assert_eq!(parse("--sav"), Err("there is no option --sav".into()));
    }

    #[test]
    fn against_needs_a_revision() {
        assert_eq!(parse("--against"), Err("--against needs a revision".into()));
    }

    #[test]
    fn a_part_of_a_name_selects_a_benchmark() {
        let args = Args { names: vec!["toggle".into()], ..Args::default() };
        assert!(args.wants("rp2040/toggle"));
        assert!(!args.wants("rp2040/uart"));
        assert!(Args::default().wants("rp2040/uart"));
    }
}
