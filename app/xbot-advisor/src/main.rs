//! Command-line entry point for the offline condition advisor.

use std::env;
use std::fmt::Write as _;
use std::fs;
use std::io::Write as _;
use std::path::PathBuf;
use std::process::ExitCode;

use xbot_advisor::labels::Condition;
use xbot_advisor::{
    evaluate_directory, load_dataset, load_model, predict_run, save_model, write_label, Evaluation,
    Model, Prediction,
};

const USAGE: &str = "\
usage: xbot-advisor label RUN.jsonl --condition CONDITION [--notes TEXT] [--force]
       xbot-advisor train RUN_DIR --model MODEL.json
       xbot-advisor predict RUN.jsonl --model MODEL.json [--format report|json] [--out PATH]
       xbot-advisor evaluate RUN_DIR --model MODEL.json [--format report|json] [--out PATH]

Offline condition classifier and profile advisor for labeled 50 Hz motion runs.
It labels runs, trains a deterministic softmax model on labeled run directories,
evaluates classification on a labeled hold-out directory and proposes only
profiles already present in the compiled profile set. It never edits robot.toml,
firmware or a recording and has no robot control path.

Conditions: smooth_floor, carpet, uphill, downhill, step, sand, grass

  label RUN.jsonl       write RUN's sidecar <stem>.label.json after checking the
                        run yields the model feature vector
  --condition NAME      condition label for the run
  --notes TEXT          optional operator note stored in the sidecar
  --force               overwrite an existing sidecar

  train RUN_DIR         train MODEL.json from every *.jsonl run in RUN_DIR;
                        each run needs its <stem>.label.json sidecar
  --model MODEL.json    model path for train, predict or evaluate

  predict RUN.jsonl     classify one run and print its condition and profile
                        proposal (advisory only)
  evaluate RUN_DIR      classify every labeled run in RUN_DIR against MODEL.json
                        and print counts, confusion and per-run results; use a
                        directory not used for training to check generalization
  --format report|json  human-readable report (default) or JSON output
  --out PATH            write output to PATH instead of stdout
  --help                show this help

Examples:
  xbot-advisor label runs/motion-1.jsonl --condition carpet --notes \"short hallway\"
  xbot-advisor train runs --model carpet-model.json
  xbot-advisor predict runs/motion-2.jsonl --model carpet-model.json --format json
  xbot-advisor evaluate holdout --model carpet-model.json --format json
";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Format {
    Report,
    Json,
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Mode {
    Label {
        run: PathBuf,
        condition: Condition,
        notes: String,
        force: bool,
    },
    Train {
        directory: PathBuf,
        model: PathBuf,
    },
    Predict {
        run: PathBuf,
        model: PathBuf,
        format: Format,
        out: Option<PathBuf>,
    },
    Evaluate {
        directory: PathBuf,
        model: PathBuf,
        format: Format,
        out: Option<PathBuf>,
    },
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("xbot-advisor: {message}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), String> {
    let arguments: Vec<String> = env::args().skip(1).collect();
    let Some(mode) = parse(&arguments)? else {
        print!("{USAGE}");
        return Ok(());
    };
    match mode {
        Mode::Label {
            run,
            condition,
            notes,
            force,
        } => {
            let path = write_label(&run, condition, &notes, force).map_err(|e| e.to_string())?;
            println!("label: {}", path.display());
        }
        Mode::Train { directory, model } => {
            let dataset = load_dataset(&directory).map_err(|e| e.to_string())?;
            let trained = Model::train(&dataset).map_err(|e| e.to_string())?;
            save_model(&model, &trained).map_err(|e| e.to_string())?;
            println!(
                "model: {} ({} examples, {} conditions)",
                model.display(),
                trained.training.examples,
                trained.conditions.len()
            );
        }
        Mode::Predict {
            run,
            model,
            format,
            out,
        } => {
            let model = load_model(&model).map_err(|e| e.to_string())?;
            let prediction = predict_run(&run, &model).map_err(|e| e.to_string())?;
            let text = match format {
                Format::Report => render_report(&prediction),
                Format::Json => {
                    let mut text = serde_json::to_string_pretty(&prediction)
                        .map_err(|e| format!("cannot encode prediction: {e}"))?;
                    text.push('\n');
                    text
                }
            };
            write_output(&text, out)?;
        }
        Mode::Evaluate {
            directory,
            model,
            format,
            out,
        } => {
            let model = load_model(&model).map_err(|e| e.to_string())?;
            let evaluation = evaluate_directory(&directory, &model).map_err(|e| e.to_string())?;
            let text = match format {
                Format::Report => render_evaluation_report(&evaluation),
                Format::Json => {
                    let mut text = serde_json::to_string_pretty(&evaluation)
                        .map_err(|e| format!("cannot encode evaluation: {e}"))?;
                    text.push('\n');
                    text
                }
            };
            write_output(&text, out)?;
        }
    }
    Ok(())
}

fn write_output(text: &str, out: Option<PathBuf>) -> Result<(), String> {
    if let Some(path) = out {
        fs::write(&path, text).map_err(|error| format!("cannot write {}: {error}", path.display()))
    } else {
        std::io::stdout()
            .write_all(text.as_bytes())
            .map_err(|error| format!("cannot write stdout: {error}"))
    }
}

fn render_report(prediction: &Prediction) -> String {
    let mut text = String::new();
    let _ = writeln!(text, "condition: {}", prediction.condition.as_str());
    let _ = writeln!(text, "confidence: {:.3}", prediction.confidence);
    let _ = writeln!(text, "probabilities:");
    let mut probabilities: Vec<(&String, &f64)> = prediction.probabilities.iter().collect();
    probabilities
        .sort_by(|left, right| right.1.total_cmp(left.1).then_with(|| left.0.cmp(right.0)));
    for (name, probability) in probabilities {
        let _ = writeln!(text, "  {name}: {probability:.3}");
    }
    match &prediction.proposed_profile {
        Some(profile) => {
            let _ = writeln!(text, "proposed profile: {} ({})", profile.name, profile.id);
        }
        None => {
            let _ = writeln!(text, "proposed profile: none");
        }
    }
    let _ = writeln!(text, "note: {}", prediction.note);
    text
}

fn render_evaluation_report(evaluation: &Evaluation) -> String {
    let mut text = String::new();
    let _ = writeln!(text, "examples: {}", evaluation.examples);
    let _ = writeln!(text, "correct: {}", evaluation.correct);
    let _ = writeln!(text, "accuracy: {:.3}", evaluation.accuracy);
    let _ = writeln!(text, "classes: {}", evaluation.classes.join(", "));
    let _ = writeln!(text, "confusion:");
    for cell in &evaluation.confusion {
        if cell.count > 0 {
            let _ = writeln!(
                text,
                "  {} -> {}: {}",
                cell.expected, cell.predicted, cell.count
            );
        }
    }
    let _ = writeln!(text, "runs:");
    for result in &evaluation.results {
        let _ = writeln!(
            text,
            "  {}: expected={} predicted={} confidence={:.3} {}",
            result.run,
            result.expected.as_str(),
            result.predicted.as_str(),
            result.confidence,
            if result.correct { "ok" } else { "mismatch" }
        );
    }
    let _ = writeln!(text, "note: {}", evaluation.note);
    text
}

fn parse(arguments: &[String]) -> Result<Option<Mode>, String> {
    let Some(command) = arguments.first() else {
        return Err("a command is required (label, train, predict or evaluate)".to_owned());
    };
    if command == "--help" || command == "-h" {
        return Ok(None);
    }
    if command != "label" && command != "train" && command != "predict" && command != "evaluate" {
        return Err(format!(
            "unknown command '{command}' (expected label, train, predict or evaluate)"
        ));
    }
    let rest = &arguments[1..];
    if rest.iter().any(|arg| arg == "--help" || arg == "-h") {
        return Ok(None);
    }
    match command.as_str() {
        "label" => parse_label(rest),
        "train" => parse_train(rest),
        "predict" => parse_predict(rest),
        "evaluate" => parse_evaluate(rest),
        _ => unreachable!(),
    }
}

fn take_value<'a>(
    arguments: &'a [String],
    index: &mut usize,
    flag: &str,
) -> Result<&'a str, String> {
    *index += 1;
    let value = arguments
        .get(*index)
        .ok_or_else(|| format!("{flag} requires a value"))?;
    if value.is_empty() {
        return Err(format!("{flag} requires a non-empty value"));
    }
    Ok(value.as_str())
}

fn parse_label(arguments: &[String]) -> Result<Option<Mode>, String> {
    let mut run: Option<PathBuf> = None;
    let mut condition: Option<Condition> = None;
    let mut notes = String::new();
    let mut force = false;
    let mut index = 0;
    while index < arguments.len() {
        let flag = arguments[index].as_str();
        match flag {
            "--condition" => {
                let value = take_value(arguments, &mut index, flag)?;
                let parsed = Condition::parse(value).ok_or_else(|| {
                    format!(
                        "unknown condition '{value}' (expected smooth_floor, carpet, uphill, downhill, step, sand, grass)"
                    )
                })?;
                condition = Some(parsed);
            }
            "--notes" => {
                index += 1;
                let value = arguments
                    .get(index)
                    .ok_or_else(|| "--notes requires a value".to_owned())?;
                notes = value.clone();
            }
            "--force" => force = true,
            value if value.starts_with('-') => {
                return Err(format!("unknown flag '{value}'"));
            }
            value => {
                if run.is_some() {
                    return Err(format!("unexpected argument '{value}'"));
                }
                run = Some(PathBuf::from(value));
            }
        }
        index += 1;
    }
    let run = run.ok_or_else(|| "label requires a .jsonl run path".to_owned())?;
    let condition = condition.ok_or_else(|| "label requires --condition".to_owned())?;
    Ok(Some(Mode::Label {
        run,
        condition,
        notes,
        force,
    }))
}

fn parse_train(arguments: &[String]) -> Result<Option<Mode>, String> {
    let mut directory: Option<PathBuf> = None;
    let mut model: Option<PathBuf> = None;
    let mut index = 0;
    while index < arguments.len() {
        let flag = arguments[index].as_str();
        match flag {
            "--model" => {
                let value = take_value(arguments, &mut index, flag)?;
                model = Some(PathBuf::from(value));
            }
            value if value.starts_with('-') => {
                return Err(format!("unknown flag '{value}'"));
            }
            value => {
                if directory.is_some() {
                    return Err(format!("unexpected argument '{value}'"));
                }
                directory = Some(PathBuf::from(value));
            }
        }
        index += 1;
    }
    let directory = directory.ok_or_else(|| "train requires a RUN_DIR path".to_owned())?;
    let model = model.ok_or_else(|| "train requires --model PATH".to_owned())?;
    Ok(Some(Mode::Train { directory, model }))
}

fn parse_predict(arguments: &[String]) -> Result<Option<Mode>, String> {
    let mut run: Option<PathBuf> = None;
    let mut model: Option<PathBuf> = None;
    let mut format = Format::Report;
    let mut out: Option<PathBuf> = None;
    let mut index = 0;
    while index < arguments.len() {
        let flag = arguments[index].as_str();
        match flag {
            "--model" => {
                let value = take_value(arguments, &mut index, flag)?;
                model = Some(PathBuf::from(value));
            }
            "--format" => {
                format = parse_format(arguments, &mut index, flag)?;
            }
            "--out" => {
                let value = take_value(arguments, &mut index, flag)?;
                out = Some(PathBuf::from(value));
            }
            value if value.starts_with('-') => {
                return Err(format!("unknown flag '{value}'"));
            }
            value => {
                if run.is_some() {
                    return Err(format!("unexpected argument '{value}'"));
                }
                run = Some(PathBuf::from(value));
            }
        }
        index += 1;
    }
    let run = run.ok_or_else(|| "predict requires a .jsonl run path".to_owned())?;
    let model = model.ok_or_else(|| "predict requires --model PATH".to_owned())?;
    Ok(Some(Mode::Predict {
        run,
        model,
        format,
        out,
    }))
}

fn parse_format(arguments: &[String], index: &mut usize, flag: &str) -> Result<Format, String> {
    let value = take_value(arguments, index, flag)?;
    match value {
        "report" => Ok(Format::Report),
        "json" => Ok(Format::Json),
        other => Err(format!(
            "unknown format '{other}' (expected report or json)"
        )),
    }
}

fn parse_evaluate(arguments: &[String]) -> Result<Option<Mode>, String> {
    let mut directory: Option<PathBuf> = None;
    let mut model: Option<PathBuf> = None;
    let mut format = Format::Report;
    let mut out: Option<PathBuf> = None;
    let mut index = 0;
    while index < arguments.len() {
        let flag = arguments[index].as_str();
        match flag {
            "--model" => {
                let value = take_value(arguments, &mut index, flag)?;
                model = Some(PathBuf::from(value));
            }
            "--format" => {
                format = parse_format(arguments, &mut index, flag)?;
            }
            "--out" => {
                let value = take_value(arguments, &mut index, flag)?;
                out = Some(PathBuf::from(value));
            }
            value if value.starts_with('-') => {
                return Err(format!("unknown flag '{value}'"));
            }
            value => {
                if directory.is_some() {
                    return Err(format!("unexpected argument '{value}'"));
                }
                directory = Some(PathBuf::from(value));
            }
        }
        index += 1;
    }
    let directory = directory.ok_or_else(|| "evaluate requires a RUN_DIR path".to_owned())?;
    let model = model.ok_or_else(|| "evaluate requires --model PATH".to_owned())?;
    Ok(Some(Mode::Evaluate {
        directory,
        model,
        format,
        out,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn argv(text: &str) -> Vec<String> {
        text.split_whitespace().map(str::to_owned).collect()
    }

    #[test]
    fn commands_and_flags_parse() {
        assert_eq!(parse(&argv("--help")), Ok(None));
        assert_eq!(
            parse(&argv("train runs --model m.json")).unwrap(),
            Some(Mode::Train {
                directory: PathBuf::from("runs"),
                model: PathBuf::from("m.json"),
            })
        );
        assert_eq!(
            parse(&argv(
                "label run.jsonl --condition carpet --notes quiet --force"
            ))
            .unwrap(),
            Some(Mode::Label {
                run: PathBuf::from("run.jsonl"),
                condition: Condition::Carpet,
                notes: "quiet".to_owned(),
                force: true,
            })
        );
        assert_eq!(
            parse(&argv(
                "predict run.jsonl --model m.json --format json --out p.json"
            ))
            .unwrap(),
            Some(Mode::Predict {
                run: PathBuf::from("run.jsonl"),
                model: PathBuf::from("m.json"),
                format: Format::Json,
                out: Some(PathBuf::from("p.json")),
            })
        );
        assert_eq!(
            parse(&argv(
                "evaluate holdout --model m.json --format json --out e.json"
            ))
            .unwrap(),
            Some(Mode::Evaluate {
                directory: PathBuf::from("holdout"),
                model: PathBuf::from("m.json"),
                format: Format::Json,
                out: Some(PathBuf::from("e.json")),
            })
        );
    }

    #[test]
    fn bad_arguments_are_named() {
        assert!(parse(&argv("")).unwrap_err().contains("command"));
        assert!(parse(&argv("bogus"))
            .unwrap_err()
            .contains("unknown command"));
        assert!(parse(&argv("label run.jsonl"))
            .unwrap_err()
            .contains("--condition"));
        assert!(parse(&argv("label run.jsonl --condition bogus"))
            .unwrap_err()
            .contains("unknown condition"));
        assert!(parse(&argv("train runs")).unwrap_err().contains("--model"));
        assert!(
            parse(&argv("predict run.jsonl --model m.json --format xml"))
                .unwrap_err()
                .contains("unknown format")
        );
        assert!(parse(&argv("train runs --bogus 1"))
            .unwrap_err()
            .contains("unknown flag"));
        assert!(parse(&argv("predict run.jsonl --model"))
            .unwrap_err()
            .contains("requires a value"));
        assert!(parse(&argv("evaluate holdout"))
            .unwrap_err()
            .contains("--model"));
        assert!(parse(&argv("evaluate holdout --model m.json --format xml"))
            .unwrap_err()
            .contains("unknown format"));
        assert!(parse(&argv("evaluate --model m.json"))
            .unwrap_err()
            .contains("RUN_DIR"));
    }
}
