//! Completion recording for A-grade crates.
//!
//! This module handles recording when a crate achieves A-grade status.

use crate::grade;
use anyhow::{bail, Result};
use chrono::Utc;
use owo_colors::OwoColorize;
use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use xshell::Shell;

/// Record A-grade completion for a crate
pub fn run(crate_name: &str, force: bool) -> Result<()> {
    let sh = Shell::new()?;

    println!();
    println!("{}", "Recording A-Grade Completion".bold());
    println!("{}", "============================".bold());
    println!();

    // Use the shared cargo-metadata path lookup (ss5.2)
    let crate_path = grade::find_crate_path(&sh, crate_name)?;

    // ★ Both records this command writes are addressed from here, NOT from the
    // process's working directory. `fs::write` resolves a relative path against
    // the process, and nothing in this command moves that — so run from a
    // subdirectory, `update_completion_log` found no log where it looked, took
    // its "create new" branch, and wrote a fresh one-line log into a stray
    // `<subdir>/docs/archive/` while printing `✓ Created …`. The real log kept
    // every earlier crate and gained nothing; the completion was lost, and the
    // output said it succeeded. Same defect family as the grader's criteria
    // 2–5, and the only one of them that DESTROYS a record rather than
    // mis-reading one.
    let workspace_root = PathBuf::from(grade::find_workspace_root(&sh)?);

    // Run the rebuilt grade tool internally (ss5.1)
    println!("{}", "Step 1: Verifying automated criteria...".cyan());
    let report = grade::evaluate(
        &sh,
        crate_name,
        grade::Verbosity {
            quiet: false,
            verbose: false,
            json: false,
            skip_coverage: false,
        },
    )?;

    // Check automated grade
    let passes = matches!(
        report.automated_grade,
        grade::Grade::A | grade::Grade::APlus
    );
    if !passes {
        println!();
        println!(
            "{}",
            format!(
                "✗ Automated grade: {}. Not all criteria pass.",
                report.automated_grade.as_str()
            )
            .red()
            .bold()
        );
        println!("Run `cargo xtask grade {}` to see details.", crate_name);
        std::process::exit(1);
    }

    // ⚠ A deferred coverage threshold is NOT a passing one, and the automated
    // roll-up cannot tell the difference: report-only returns `NotApplicable`,
    // which `overall_automated` skips, so a crate at 0.0 % coverage reaches
    // this line with an `A`.
    //
    // Refused rather than reported, because a COMPLETION.md is permanent and
    // this one would be actively false: `write_completion` prefixes EVERY
    // criterion row with a green tick, so the record would read
    // "✅ — | 0.0 % … REPORT-ONLY … grade would be F". A waiver laundered into
    // a completion record is exactly the fail-open shape the report-only
    // contract promises never to become — measured, deferred, and never
    // mistaken for a pass.
    if grade::is_coverage_report_only(crate_name) {
        println!();
        println!(
            "{}",
            format!("✗ {crate_name}'s coverage threshold is DEFERRED (report-only), not met.")
                .red()
                .bold()
        );
        // The measurement itself, not just the verdict. `complete` exits before
        // any criteria table is printed, so without this the caller is told the
        // bar was not met and never shown by how much — a refusal they cannot
        // act on. The detail line already carries the percentage, the counts
        // and the grade the crate would have taken.
        if let Some(c) = report.criteria.iter().find(|c| c.name.starts_with("1.")) {
            println!("  {}", c.measured_detail);
        }
        println!("  A completion record asserts the bar was cleared; this crate's was waived.");
        if grade::is_on_report_only_list(crate_name) {
            println!(
                "  Take it over 75 % and delete it from COVERAGE_REPORT_ONLY in \
                 xtask/src/grade.rs, then complete it."
            );
        } else {
            // A crate whose tests need hardware: the bar is enforced, and the
            // completion possible, in a run that declares the hardware.
            println!(
                "  Complete it on a machine with the hardware its tests need, declaring \
                 it as the line above says."
            );
        }
        std::process::exit(1);
    }

    println!(
        "  {} Automated criteria: {}",
        "✓".green(),
        report.automated_grade.as_str()
    );

    // API Review
    println!();
    println!("{}", "Step 2: API Design Review".cyan());

    if force {
        // --force bypass (ss5.4)
        println!("{}", "  ⚠ Bypassing manual API review (--force).".yellow());
        println!(
            "{}",
            "    Criterion 7 will be recorded as 'automated (forced)'.".yellow()
        );
        write_completion(
            &workspace_root,
            &crate_path,
            crate_name,
            "automated (forced)",
            &report,
        )?;
        update_completion_log(&workspace_root, crate_name, "automated (forced)")?;
    } else {
        // Interactive review flow (ss5.5)
        println!();
        println!(
            "{}",
            "The API Design criterion requires manual review.".yellow()
        );
        println!();
        println!("Review checklist (from docs/STANDARDS.md):");
        println!("  □ Follows Rust API Guidelines");
        println!("  □ Naming consistent with stdlib and CortenForge");
        println!("  □ Types appropriately generic or concrete");
        println!("  □ Errors meaningful and actionable");
        println!("  □ #[must_use] on important return values");
        println!("  □ #[non_exhaustive] on extensible enums");
        println!("  □ Builder pattern for complex construction");
        println!("  □ No unnecessary allocations in hot paths");
        println!();

        print!("Have you reviewed the API against this checklist? [y/N]: ");
        io::stdout().flush()?;

        let mut input = String::new();
        io::stdin().read_line(&mut input)?;

        if !input.trim().eq_ignore_ascii_case("y") {
            println!();
            println!(
                "{}",
                "Completion cancelled. Review API and try again.".yellow()
            );
            return Ok(());
        }

        print!("Reviewer name (for the record): ");
        io::stdout().flush()?;

        let mut reviewer = String::new();
        io::stdin().read_line(&mut reviewer)?;
        let reviewer = reviewer.trim();

        if reviewer.is_empty() {
            bail!("Reviewer name required");
        }

        println!("  {} API Design reviewed by: {}", "✓".green(), reviewer);

        write_completion(&workspace_root, &crate_path, crate_name, reviewer, &report)?;
        update_completion_log(&workspace_root, crate_name, reviewer)?;
    }

    println!();
    println!("{}", "═══════════════════════════════════════".green());
    println!(
        "{}",
        format!("  ✓ {} is now A-GRADE", crate_name).green().bold()
    );
    println!("{}", "═══════════════════════════════════════".green());
    println!();

    Ok(())
}

/// Write COMPLETION.md with actual measured values from GradeReport (ss5.3).
fn write_completion(
    workspace_root: &Path,
    crate_path: &str,
    crate_name: &str,
    reviewer: &str,
    report: &grade::GradeReport,
) -> Result<()> {
    let now = Utc::now();
    let date = now.format("%Y-%m-%d").to_string();
    let timestamp = now.format("%Y-%m-%dT%H:%M:%SZ").to_string();

    // Build criteria table rows from actual measured values
    let mut criteria_rows = String::new();
    for c in &report.criteria {
        let status = if c.grade == grade::Grade::Manual {
            format!("✅ A | Reviewed by {}", reviewer)
        } else {
            format!("✅ {} | {}", c.grade.as_str(), c.measured_detail)
        };
        criteria_rows.push_str(&format!("| {} | {} |\n", c.name, status));
    }

    let content = format!(
        r#"# {crate_name} - A-Grade Completion

> This crate meets all seven A-grade criteria as defined in [STANDARDS.md](../../docs/STANDARDS.md).

## Completion Record

| Field | Value |
|-------|-------|
| **Crate** | `{crate_name}` |
| **Date** | {date} |
| **Reviewer** | {reviewer} |
| **Timestamp** | {timestamp} |

## Criteria Status

| Criterion | Status |
|-----------|--------|
{criteria_rows}
## Maintenance

This crate must maintain A-grade status. Any PR that causes a criterion to drop below A will be blocked by CI.

To verify current status:

```bash
cargo xtask grade {crate_name}
```

---

*Generated by `cargo xtask complete {crate_name}`*
"#
    );

    let completion_path = workspace_root.join(crate_path).join("COMPLETION.md");
    fs::write(&completion_path, content).context_msg("Failed to write COMPLETION.md")?;

    println!("  {} Created {}", "✓".green(), completion_path.display());

    Ok(())
}

fn update_completion_log(workspace_root: &Path, crate_name: &str, reviewer: &str) -> Result<()> {
    let log_path = workspace_root.join("docs/archive/COMPLETION_LOG.md");
    let now = Utc::now();
    let date = now.format("%Y-%m-%d").to_string();

    let entry = format!("| {} | {} | {} |\n", date, crate_name, reviewer);

    if log_path.exists() {
        // Append to existing log
        let content = fs::read_to_string(&log_path)?;
        if content.contains(&format!("| {} |", crate_name)) {
            println!(
                "  {} {} already in completion log (updating)",
                "⚠".yellow(),
                crate_name
            );
        } else {
            let mut file = fs::OpenOptions::new().append(true).open(&log_path)?;
            file.write_all(entry.as_bytes())?;
            println!("  {} Updated {}", "✓".green(), log_path.display());
        }
    } else {
        // Create new log
        let content = format!(
            r#"# CortenForge Completion Log

> Record of all crates that have achieved A-grade status.

See [STANDARDS.md](../STANDARDS.md) for the seven criteria.
See [CONTRIBUTING.md](../../CONTRIBUTING.md) for the workflow.

## A-Grade Crates

| Date | Crate | Reviewer |
|------|-------|----------|
{}"#,
            entry
        );

        if let Some(parent) = log_path.parent() {
            fs::create_dir_all(parent)?;
        }
        fs::write(&log_path, content)?;
        println!("  {} Created {}", "✓".green(), log_path.display());
    }

    Ok(())
}

/// Helper trait for adding context to fs errors.
trait ContextMsg<T> {
    fn context_msg(self, msg: &str) -> Result<T>;
}

impl<T> ContextMsg<T> for std::result::Result<T, std::io::Error> {
    fn context_msg(self, msg: &str) -> Result<T> {
        self.map_err(|e| anyhow::anyhow!("{}: {}", msg, e))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// ★★ The data-loss path: `update_completion_log` addressed the log
    /// RELATIVELY, so running `cargo xtask complete` from a subdirectory found
    /// no log where it looked, took its "create new" branch, and wrote a fresh
    /// one-entry log into a stray `<subdir>/docs/archive/` — while printing
    /// `✓ Created …`. Every previously completed crate's record was left
    /// behind in the real log, which never got the new entry either.
    ///
    /// Worse than the grader's cwd bugs it shares a cause with: those
    /// mis-*read* a tree, this one silently *writes the wrong file* and
    /// reports success.
    ///
    /// Pins the property that fixes it — the log is addressed from the
    /// workspace root, so an existing log is APPENDED to rather than replaced.
    #[test]
    fn the_completion_log_is_appended_at_the_workspace_root_not_recreated() {
        let root = std::env::temp_dir().join(format!(
            "cf-complete-log-{}-{:?}",
            std::process::id(),
            std::thread::current().id()
        ));
        let _ = fs::remove_dir_all(&root);
        let archive = root.join("docs/archive");
        fs::create_dir_all(&archive).expect("mkdir archive");
        let log = archive.join("COMPLETION_LOG.md");
        fs::write(&log, "| Date | Crate | Reviewer |\n|---|---|---|\n| 2026-01-01 | earlier-crate | someone |\n")
            .expect("seed log");

        update_completion_log(&root, "new-crate", "me").expect("append");

        let after = fs::read_to_string(&log).expect("read back");
        assert!(
            after.contains("earlier-crate"),
            "the existing record was destroyed:\n{after}"
        );
        assert!(
            after.contains("new-crate"),
            "the new entry is missing:\n{after}"
        );

        let _ = fs::remove_dir_all(&root);
    }
}
