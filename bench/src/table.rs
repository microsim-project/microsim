//! The table of results.

use crate::results::{Measurement, Results};

/// The table's head. `compared` adds the columns for the changes.
pub fn head(compared: bool) -> String {
    line(
        ["benchmark", "wall", "change", "rate", "host instr", "change", "instr per unit"],
        compared,
    )
}

/// The row of `result`, with its change from the one in `before`.
pub fn row(result: &Measurement, before: Option<&Results>) -> String {
    let Measurement { name, wall, work, instructions } = result;
    let seconds = wall.as_secs_f64();
    let old = before.and_then(|before| before.get(name));
    // Work that is not the same makes the totals incomparable.
    let old = old.filter(|old| old.work == *work);

    let amount = work.amount as f64;
    let unit = work.unit.to_string();
    let count = instructions.map(|count| count as f64);
    let old_count = old.and_then(|old| old.instructions).map(|count| count as f64);
    let cells: [&str; 7] = [
        name,
        &format!("{:.2} ms", seconds * 1e3),
        &change(Some(seconds), old.map(|old| old.wall.as_secs_f64()), 1),
        &rate(amount / seconds, &unit),
        &count.map_or("-".into(), |count| format!("{:.2} M", count / 1e6)),
        &change(count, old_count, 2),
        &count.map_or("-".into(), |count| format!("{:.1}", count / amount)),
    ];
    line(cells, before.is_some())
}

/// The cells in columns as wide as any row needs, as the rows are printed one
/// by one.
fn line(cells: [&str; 7], compared: bool) -> String {
    let [name, wall, wall_change, rate, count, count_change, per_unit] = cells;
    if compared {
        format!(
            "{name:<22}{wall:>11}{wall_change:>9}{rate:>20}{count:>12}{count_change:>10}\
             {per_unit:>17}"
        )
    } else {
        format!("{name:<22}{wall:>11}{rate:>20}{count:>12}{per_unit:>17}")
    }
}

/// `rate` per second, with the prefix that suits it.
fn rate(rate: f64, unit: &str) -> String {
    let (value, prefix) = if rate >= 1e6 { (rate / 1e6, "M") } else { (rate / 1e3, "k") };
    format!("{value:.1} {prefix} {unit}/s")
}

/// The change from `old` to `new` in percent, or `-` if either is missing.
fn change(new: Option<f64>, old: Option<f64>, digits: usize) -> String {
    match (new, old) {
        (Some(new), Some(old)) => format!("{:+.digits$}%", (new / old - 1.0) * 100.0),
        _ => "-".into(),
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::{head, row};
    use crate::benchmark::Work;
    use crate::results::{Measurement, Results};

    fn results(wall_ms: u64, cycles: u64, instructions: Option<u64>) -> Results {
        let (wall, work) = (Duration::from_millis(wall_ms), Work::cycles(cycles));
        Results(vec![Measurement { name: "a/b".into(), wall, work, instructions }])
    }

    /// The cells of the only result.
    fn cells(results: &Results, before: Option<&Results>) -> Vec<String> {
        let row = row(&results.0[0], before);
        assert_eq!(row.len(), head(before.is_some()).len(), "{row}");
        row.split("  ").map(str::trim).filter(|cell| !cell.is_empty()).map(str::to_owned).collect()
    }

    #[test]
    fn a_row_has_the_rate_and_the_instructions_per_unit() {
        let results = results(10, 1_000_000, Some(230_000_000));
        let row = ["a/b", "10.00 ms", "100.0 M cycles/s", "230.00 M", "230.0"];
        assert_eq!(cells(&results, None), row);
    }

    #[test]
    fn a_rate_under_a_million_is_in_thousands() {
        assert_eq!(cells(&results(10, 1_000, None), None)[2], "100.0 k cycles/s");
    }

    #[test]
    fn a_change_is_in_percent_of_the_old_value() {
        let old = results(10, 1_000_000, Some(200_000_000));
        let new = results(11, 1_000_000, Some(199_000_000));
        let row = cells(&new, Some(&old));
        assert_eq!((&row[2][..], &row[5][..]), ("+10.0%", "-0.50%"));
    }

    #[test]
    fn different_work_is_not_compared() {
        let old = results(10, 2_000_000, Some(200_000_000));
        let new = results(11, 1_000_000, Some(199_000_000));
        let row = cells(&new, Some(&old));
        assert_eq!((&row[2][..], &row[5][..]), ("-", "-"));
    }
}
