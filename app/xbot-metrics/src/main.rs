//! Command-line entry point for offline motion feature extraction.

use std::env;
use std::fs::{self, File};
use std::io::{BufReader, Write};
use std::path::PathBuf;
use std::process::ExitCode;

use xbot_metrics::{analyze, candidate_set, read_recording, render_report};

const USAGE: &str = "\
usage: xbot-metrics <motion-run.jsonl> [--format report|json] [--out PATH]

Reads a 50 Hz motion recording written by xbot-mission and prints a feature
report. The extractor is offline: it never edits robot.toml, firmware or the
recording.

  --format report   human-readable feature report (default)
  --format json     machine-readable candidate set JSON
  --out PATH        write the chosen output to PATH instead of stdout
  --help            show this help

Example:
  cargo run -p xbot-metrics --release -- /var/lib/xbot/motion-runs/motion-1.jsonl
  cargo run -p xbot-metrics --release -- motion-1.jsonl --format json --out candidates.json
";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Format {
    Report,
    Json,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct Options {
    input: PathBuf,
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

fn run() -> Result<(), String> {
    let arguments: Vec<String> = env::args().skip(1).collect();
    let Some(options) = parse(&arguments)? else {
        print!("{USAGE}");
        return Ok(());
    };
    let file = File::open(&options.input)
        .map_err(|error| format!("cannot open {}: {error}", options.input.display()))?;
    let run = read_recording(BufReader::new(file))
        .map_err(|error| format!("{}: {error}", options.input.display()))?;
    let features = analyze(&run);
    let text = match options.format {
        Format::Report => {
            let mut text = render_report(&run.meta, &features);
            if !text.ends_with('\n') {
                text.push('\n');
            }
            text
        }
        Format::Json => {
            let set = candidate_set(&run.meta, &features);
            let mut text = serde_json::to_string_pretty(&set)
                .map_err(|error| format!("cannot encode candidate set: {error}"))?;
            text.push('\n');
            text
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
    let mut format = Format::Report;
    let mut out: Option<PathBuf> = None;
    let mut index = 0;
    while index < arguments.len() {
        let flag = arguments[index].as_str();
        if flag == "--help" || flag == "-h" {
            return Ok(None);
        }
        match flag {
            "--format" => {
                index += 1;
                let value = arguments
                    .get(index)
                    .ok_or_else(|| "--format requires a value".to_owned())?;
                format = match value.as_str() {
                    "report" => Format::Report,
                    "json" => Format::Json,
                    other => {
                        return Err(format!(
                            "unknown format '{other}' (expected report or json)"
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
    let input = input.ok_or_else(|| "a motion-run JSONL path is required".to_owned())?;
    Ok(Some(Options { input, format, out }))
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
                input: PathBuf::from("run.jsonl"),
                format: Format::Report,
                out: None,
            })
        );
        assert_eq!(
            parse(&argv("run.jsonl --format json --out out.json")).unwrap(),
            Some(Options {
                input: PathBuf::from("run.jsonl"),
                format: Format::Json,
                out: Some(PathBuf::from("out.json")),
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
    }
}
