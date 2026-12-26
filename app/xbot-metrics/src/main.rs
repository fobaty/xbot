//! Command-line entry point for offline motion feature extraction.

use std::env;
use std::fs::{self, File};
use std::io::{BufReader, Write};
use std::path::PathBuf;
use std::process::ExitCode;

use xbot_metrics::batch::{self, BatchSummary, DiffReport};
use xbot_metrics::catalog;
use xbot_metrics::{analyze, analyze_findings, candidate_set, read_recording, render_report};

const USAGE: &str = "\
usage: xbot-metrics <motion-run.jsonl> [--format report|json|findings] [--out PATH]
       xbot-metrics --findings-dir DIR [--format report|json] [--out PATH]
       xbot-metrics --compare BASE CANDIDATE [--format report|json] [--out PATH]
       xbot-metrics --catalog [--out PATH]

Reads a 50 Hz motion recording written by xbot-mission and prints a feature
report or diagnostic findings. The extractor is offline: it never edits
robot.toml, firmware or the recording.

  --format report     human-readable output (default)
  --format json       machine-readable JSON (candidate set for a single run,
                      batch summary or diff for directories)
  --format findings   evidence-bearing diagnostic findings JSON
  --findings-dir DIR  summarize findings over every *.jsonl run in DIR
  --compare BASE CANDIDATE
                      diff findings between two directories or run files
  --catalog           print the entity catalog JSON from repository sources
  --out PATH          write the chosen output to PATH instead of stdout
  --help              show this help

Example:
  cargo run -p xbot-metrics --release -- /var/lib/xbot/motion-runs/motion-1.jsonl
  cargo run -p xbot-metrics --release -- motion-1.jsonl --format findings
  cargo run -p xbot-metrics --release -- --findings-dir runs/
  cargo run -p xbot-metrics --release -- --compare runs/before runs/after
  cargo run -p xbot-metrics --release -- --catalog
";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Format {
    Report,
    Json,
    Findings,
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Mode {
    Analyze(PathBuf),
    FindingsDir(PathBuf),
    Compare(PathBuf, PathBuf),
    Catalog,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct Options {
    mode: Mode,
    format: Format,
    out: Option<PathBuf>,
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("xbot-metrics: {message}");
            ExitCode::FAILURE
        }
    }
}

fn encode_pretty<T: serde::Serialize>(value: &T, label: &str) -> Result<String, String> {
    let mut text = serde_json::to_string_pretty(value)
        .map_err(|error| format!("cannot encode {label}: {error}"))?;
    text.push('\n');
    Ok(text)
}

fn run() -> Result<(), String> {
    let arguments: Vec<String> = env::args().skip(1).collect();
    let Some(options) = parse(&arguments)? else {
        print!("{USAGE}");
        return Ok(());
    };
    let text = match &options.mode {
        Mode::Catalog => encode_pretty(&catalog::build(), "catalog")?,
        Mode::Analyze(input) => {
            let file = File::open(input)
                .map_err(|error| format!("cannot open {}: {error}", input.display()))?;
            let run = read_recording(BufReader::new(file))
                .map_err(|error| format!("{}: {error}", input.display()))?;
            let features = analyze(&run);
            match options.format {
                Format::Report => {
                    let mut text = render_report(&run.meta, &features);
                    if !text.ends_with('\n') {
                        text.push('\n');
                    }
                    text
                }
                Format::Json => {
                    let set = candidate_set(&run.meta, &features);
                    encode_pretty(&set, "candidate set")?
                }
                Format::Findings => {
                    let set = analyze_findings(&run);
                    encode_pretty(&set, "finding set")?
                }
            }
        }
        Mode::FindingsDir(directory) => {
            let summary: BatchSummary = batch::analyze_path(directory)?;
            match options.format {
                Format::Report => batch::render_batch(&summary),
                Format::Json => encode_pretty(&summary, "batch summary")?,
                Format::Findings => {
                    return Err("--format findings requires a single motion-run path".to_owned())
                }
            }
        }
        Mode::Compare(base, candidate) => {
            let base_summary = batch::analyze_path(base)?;
            let candidate_summary = batch::analyze_path(candidate)?;
            let report: DiffReport = batch::diff(&base_summary, &candidate_summary);
            match options.format {
                Format::Report => batch::render_diff(&report),
                Format::Json => encode_pretty(&report, "diff report")?,
                Format::Findings => {
                    return Err("--format findings requires a single motion-run path".to_owned())
                }
            }
        }
    };
    if let Some(path) = options.out {
        fs::write(&path, &text)
            .map_err(|error| format!("cannot write {}: {error}", path.display()))?;
    } else {
        std::io::stdout()
            .write_all(text.as_bytes())
            .map_err(|error| format!("cannot write stdout: {error}"))?;
    }
    Ok(())
}

/// Parses the CLI; `None` means `--help` was requested.
fn parse(arguments: &[String]) -> Result<Option<Options>, String> {
    let mut input: Option<PathBuf> = None;
    let mut findings_dir: Option<PathBuf> = None;
    let mut compare: Option<(PathBuf, PathBuf)> = None;
    let mut catalog = false;
    let mut format = Format::Report;
    let mut out: Option<PathBuf> = None;
    let mut index = 0;
    while index < arguments.len() {
        let flag = arguments[index].as_str();
        if flag == "--help" || flag == "-h" {
            return Ok(None);
        }
        match flag {
            "--catalog" => {
                catalog = true;
            }
            "--findings-dir" => {
                index += 1;
                let value = arguments
                    .get(index)
                    .ok_or_else(|| "--findings-dir requires a directory".to_owned())?;
                if value.is_empty() {
                    return Err("--findings-dir requires a non-empty path".to_owned());
                }
                findings_dir = Some(PathBuf::from(value));
            }
            "--compare" => {
                index += 1;
                let base = arguments
                    .get(index)
                    .ok_or_else(|| "--compare requires BASE and CANDIDATE paths".to_owned())?;
                index += 1;
                let candidate = arguments
                    .get(index)
                    .ok_or_else(|| "--compare requires BASE and CANDIDATE paths".to_owned())?;
                if base.is_empty() || candidate.is_empty() {
                    return Err("--compare requires non-empty paths".to_owned());
                }
                compare = Some((PathBuf::from(base), PathBuf::from(candidate)));
            }
            "--format" => {
                index += 1;
                let value = arguments
                    .get(index)
                    .ok_or_else(|| "--format requires a value".to_owned())?;
                format = match value.as_str() {
                    "report" => Format::Report,
                    "json" => Format::Json,
                    "findings" => Format::Findings,
                    other => {
                        return Err(format!(
                            "unknown format '{other}' (expected report, json or findings)"
                        ));
                    }
                };
            }
            "--out" => {
                index += 1;
                let value = arguments
                    .get(index)
                    .ok_or_else(|| "--out requires a value".to_owned())?;
                if value.is_empty() {
                    return Err("--out requires a non-empty path".to_owned());
                }
                out = Some(PathBuf::from(value));
            }
            other if other.starts_with('-') => {
                return Err(format!("unknown flag '{other}'"));
            }
            positional => {
                if input.is_some() {
                    return Err(format!("unexpected argument '{positional}'"));
                }
                input = Some(PathBuf::from(positional));
            }
        }
        index += 1;
    }
    let selected = usize::from(catalog)
        + usize::from(findings_dir.is_some())
        + usize::from(compare.is_some())
        + usize::from(input.is_some());
    if selected == 0 {
        return Err("a motion-run JSONL path, --findings-dir or --compare is required".to_owned());
    }
    if selected > 1 {
        return Err(
            "choose exactly one of a motion-run path, --findings-dir, --compare or --catalog"
                .to_owned(),
        );
    }
    let mode = if catalog {
        Mode::Catalog
    } else if let Some(directory) = findings_dir {
        Mode::FindingsDir(directory)
    } else if let Some((base, candidate)) = compare {
        Mode::Compare(base, candidate)
    } else {
        Mode::Analyze(input.expect("single input selected"))
    };
    if format == Format::Findings && !matches!(mode, Mode::Analyze(_)) {
        return Err("--format findings requires a single motion-run path".to_owned());
    }
    Ok(Some(Options { mode, format, out }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn argv(text: &str) -> Vec<String> {
        text.split_whitespace().map(str::to_owned).collect()
    }

    #[test]
    fn report_is_the_default_and_flags_parse() {
        assert_eq!(
            parse(&argv("run.jsonl")).unwrap(),
            Some(Options {
                mode: Mode::Analyze(PathBuf::from("run.jsonl")),
                format: Format::Report,
                out: None,
            })
        );
        assert_eq!(
            parse(&argv("run.jsonl --format json --out out.json")).unwrap(),
            Some(Options {
                mode: Mode::Analyze(PathBuf::from("run.jsonl")),
                format: Format::Json,
                out: Some(PathBuf::from("out.json")),
            })
        );
        assert_eq!(
            parse(&argv("run.jsonl --format findings")).unwrap(),
            Some(Options {
                mode: Mode::Analyze(PathBuf::from("run.jsonl")),
                format: Format::Findings,
                out: None,
            })
        );
        assert_eq!(
            parse(&argv("--catalog --out catalog.json")).unwrap(),
            Some(Options {
                mode: Mode::Catalog,
                format: Format::Report,
                out: Some(PathBuf::from("catalog.json")),
            })
        );
        assert_eq!(
            parse(&argv("--findings-dir runs --format json")).unwrap(),
            Some(Options {
                mode: Mode::FindingsDir(PathBuf::from("runs")),
                format: Format::Json,
                out: None,
            })
        );
        assert_eq!(
            parse(&argv("--compare before after")).unwrap(),
            Some(Options {
                mode: Mode::Compare(PathBuf::from("before"), PathBuf::from("after")),
                format: Format::Report,
                out: None,
            })
        );
    }

    #[test]
    fn help_wins_and_bad_arguments_are_named() {
        assert_eq!(parse(&argv("--help")), Ok(None));
        assert_eq!(parse(&argv("--help --bogus")), Ok(None));
        assert!(parse(&argv("")).unwrap_err().contains("required"));
        assert!(parse(&argv("run.jsonl extra"))
            .unwrap_err()
            .contains("unexpected argument"));
        assert!(parse(&argv("run.jsonl --format xml"))
            .unwrap_err()
            .contains("unknown format"));
        assert!(parse(&argv("run.jsonl --format"))
            .unwrap_err()
            .contains("requires a value"));
        assert!(parse(&argv("run.jsonl --bogus"))
            .unwrap_err()
            .contains("unknown flag"));
        assert!(parse(&argv("--findings-dir"))
            .unwrap_err()
            .contains("requires"));
        assert!(parse(&argv("--compare only-one"))
            .unwrap_err()
            .contains("requires BASE and CANDIDATE"));
        assert!(parse(&argv("--findings-dir runs run.jsonl"))
            .unwrap_err()
            .contains("exactly one"));
        assert!(parse(&argv("--findings-dir runs --format findings"))
            .unwrap_err()
            .contains("single motion-run"));
        assert!(parse(&argv("--compare a b --format findings"))
            .unwrap_err()
            .contains("single motion-run"));
    }
}
