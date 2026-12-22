use downpart::plan::{Body, Style};
use downpart::{decompile, shapekit};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

const USAGE: &str = "\
Turns STEP files of turned parts into Partdown.

usage: downpart [options] PART.step [MORE.step ...]

  -o, --output FILE     where to write (one input only; - prints it)
  -d, --directory DIR   where to write, as DIR/PART.part
      --plan            also write the plan, as PART.plan.json
      --style STYLE     auto (default), features or outline
      --shapekit FILE   check each result with your copy of 3D Builds' cli.mjs
                        (or set SHAPEKIT_CLI)
  -h, --help            show this
  -V, --version         show the version

Without -o or -d, PART.part is written beside each input.
Exit code: 0 all converted (and matched, if checked), 1 any failed, 2 wrong usage.";

struct Options {
    inputs: Vec<PathBuf>,
    output: Option<PathBuf>,
    directory: Option<PathBuf>,
    plan: bool,
    style: Style,
    shapekit: Option<PathBuf>,
}

fn options() -> Result<Option<Options>, String> {
    let mut o = Options {
        inputs: Vec::new(),
        output: None,
        directory: None,
        plan: false,
        style: Style::Auto,
        shapekit: std::env::var_os("SHAPEKIT_CLI").map(PathBuf::from),
    };
    let mut args = std::env::args_os().skip(1);
    while let Some(arg) = args.next() {
        let mut value = || {
            args.next()
                .ok_or(format!("{} needs a value", arg.display()))
        };
        match arg.to_str() {
            Some("-h" | "--help") => {
                println!("{USAGE}");
                return Ok(None);
            }
            Some("-V" | "--version") => {
                println!("downpart {}", env!("CARGO_PKG_VERSION"));
                return Ok(None);
            }
            Some("-o" | "--output") => o.output = Some(value()?.into()),
            Some("-d" | "--directory") => o.directory = Some(value()?.into()),
            Some("--shapekit") => o.shapekit = Some(value()?.into()),
            Some("--plan") => o.plan = true,
            Some("--style") => {
                o.style = match value()?.to_str() {
                    Some("auto") => Style::Auto,
                    Some("features") => Style::Features,
                    Some("outline") => Style::Outline,
                    _ => return Err("--style is auto, features or outline".into()),
                }
            }
            Some(other) if other.starts_with('-') => return Err(format!("unknown option {other}")),
            _ => o.inputs.push(arg.into()),
        }
    }
    if o.inputs.is_empty() {
        return Err("no STEP file given".into());
    }
    if o.output.is_some() && (o.inputs.len() > 1 || o.directory.is_some()) {
        return Err("-o takes one input, and no -d".into());
    }
    Ok(Some(o))
}

fn convert(input: &Path, o: &Options) -> Result<bool, String> {
    let started = Instant::now();
    let done = decompile(input, o.style)?;
    let took = started.elapsed().as_millis();
    if o.output.as_deref() == Some(Path::new("-")) {
        print!("{}", done.source);
        return Ok(true);
    }
    let output = match (&o.output, &o.directory) {
        (Some(file), _) => file.clone(),
        (None, Some(dir)) => {
            let name = input.file_name().ok_or("the input has no file name")?;
            dir.join(name).with_extension("part")
        }
        (None, None) => input.with_extension("part"),
    };
    let write = |path: &Path, text: &str| {
        std::fs::write(path, text).map_err(|e| format!("cannot write {}: {e}", path.display()))
    };
    write(&output, &done.source)?;
    if o.plan {
        let json = serde_json::to_string_pretty(&done.plan).map_err(|e| e.to_string())?;
        write(&output.with_extension("plan.json"), &json)?;
    }
    let how = match &done.plan.body {
        Body::Features(f) => format!(
            "{} steps, {} bores, {} edge treatments; outline within {:.6} mm",
            f.steps.len(),
            f.bores.len(),
            f.edges.len(),
            done.plan.deviation_mm
        ),
        Body::Outline(_) => format!(
            "one turned outline ({})",
            done.plan.outline_because.as_deref().unwrap_or_default()
        ),
    };
    eprintln!("{}: {how}; {took} ms", output.display());
    let Some(cli) = &o.shapekit else {
        return Ok(true);
    };
    let verdict = shapekit::compare(cli, input, &output)?;
    for line in verdict.report.lines().skip(1) {
        eprintln!("  {line}");
    }
    Ok(verdict.matches)
}

fn main() -> ExitCode {
    let o = match options() {
        Ok(Some(o)) => o,
        Ok(None) => return ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("downpart: {e}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    if let Some(dir) = &o.directory
        && let Err(e) = std::fs::create_dir_all(dir)
    {
        eprintln!("downpart: cannot make {}: {e}", dir.display());
        return ExitCode::FAILURE;
    }
    let mut failed = false;
    for input in &o.inputs {
        match convert(input, &o) {
            Ok(true) => {}
            Ok(false) => failed = true,
            Err(e) => {
                eprintln!("{}: {e}", input.display());
                failed = true;
            }
        }
    }
    if failed {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}
