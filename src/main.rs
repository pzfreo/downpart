use downpart::partup;
use downpart::plan::{Body, Check, Plan, Style};
use downpart::shapekit;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

const USAGE: &str = "\
Turns STEP files into editable Partdown.

usage: downpart [options] PART.step [MORE.step ...]

  -o, --output FILE     where to write (one input only; - prints it)
  -d, --directory DIR   where to write, as DIR/PART.part
      --plan            also write the plan, as PART.plan.json
      --style STYLE     auto (default), features or outline
      --shapekit FILE   check each result with your copy of 3D Builds' cli.mjs
                        (or set SHAPEKIT_CLI)
      --partup FILE     check each result with PartUp (or set PARTUP_CLI)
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
    partup: Option<PathBuf>,
}

fn options() -> Result<Option<Options>, String> {
    let mut o = Options {
        inputs: Vec::new(),
        output: None,
        directory: None,
        plan: false,
        style: Style::Auto,
        shapekit: std::env::var_os("SHAPEKIT_CLI").map(PathBuf::from),
        partup: std::env::var_os("PARTUP_CLI").map(PathBuf::from),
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
            Some("--partup") => o.partup = Some(value()?.into()),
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
    let all = downpart::convert(input, o.style)?;
    let took = started.elapsed().as_millis();
    let several = all.parts.len() > 1;
    if o.output.is_some() && several {
        return Err(format!(
            "it has {} solids, so use -d in place of -o",
            all.parts.len()
        ));
    }
    let folder = o
        .directory
        .clone()
        .unwrap_or_else(|| input.parent().map_or_else(PathBuf::new, Path::to_path_buf));
    let write = |path: &Path, text: &str| {
        std::fs::write(path, text).map_err(|e| format!("cannot write {}: {e}", path.display()))
    };
    let mut good = true;
    for (name, done) in &all.parts {
        let done = match done {
            Ok(done) => done,
            Err(e) => {
                eprintln!(
                    "{}: {}{e}",
                    input.display(),
                    if several {
                        format!("{name}: ")
                    } else {
                        String::new()
                    }
                );
                good = false;
                continue;
            }
        };
        if o.output.as_deref() == Some(Path::new("-")) {
            print!("{}", done.source);
            return Ok(true);
        }
        let output = o
            .output
            .clone()
            .unwrap_or_else(|| folder.join(format!("{name}.part")));
        write(&output, &done.source)?;
        if o.plan {
            let json = serde_json::to_string_pretty(&done.plan).map_err(|e| e.to_string())?;
            write(&output.with_extension("plan.json"), &json)?;
        }
        eprintln!("{}: {}", output.display(), summary(&done.plan));
        if let Some(first) = &done.copy_of {
            eprintln!(
                "  it has the shape of {first}, so it's drawn the same and held in its own place"
            );
        } else if done.upright.is_some() {
            eprintln!("  it lay at an angle, so it's drawn square to the axes");
        }
        if (o.shapekit.is_some() || o.partup.is_some()) && !several {
            // A part that was set square is compared with the original set square.
            let square = done.upright.as_ref().map(|u| {
                let path =
                    std::env::temp_dir().join(format!("downpart-{}.step", std::process::id()));
                std::fs::write(&path, &u.bytes).map(|()| path)
            });
            let square = square
                .transpose()
                .map_err(|e| format!("cannot write a file: {e}"))?;
            let step = square.as_deref().unwrap_or(input);
            let run = (|| -> Result<(), String> {
                if let Some(cli) = &o.shapekit {
                    let verdict = shapekit::compare(cli, step, &output)?;
                    for line in verdict.report.lines().skip(1) {
                        eprintln!("  {line}");
                    }
                    good &= verdict.matches;
                }
                if let Some(cli) = &o.partup {
                    let verdict = partup::compare(cli, step, &output)?;
                    for line in verdict.report.lines() {
                        eprintln!("  {line}");
                    }
                    good &= verdict.matches;
                }
                Ok(())
            })();
            if let Some(path) = &square {
                std::fs::remove_file(path).ok();
            }
            run?;
        }
    }
    // With -o, only the part itself is asked for.
    if let (Some(assembly), None) = (&all.assembly, &o.output) {
        let name =
            downpart::emit::identifier(&input.file_stem().unwrap_or_default().to_string_lossy());
        let output = folder.join(format!("{name}.asm"));
        write(&output, assembly)?;
        eprintln!(
            "{}: assembly of {} part{}",
            output.display(),
            all.parts.len(),
            if several { "s" } else { "" }
        );
        if let (Some(cli), true) = (&o.partup, several) {
            let verdict = partup::compare(cli, input, &output)?;
            for line in verdict.report.lines() {
                eprintln!("  {line}");
            }
            good &= verdict.matches;
        }
    }
    eprintln!("{}: {took} ms", input.display());
    Ok(good)
}

fn summary(plan: &Plan) -> String {
    let checked = match plan.check {
        Check::Radius(off) => format!("; outline within {off:.6} mm"),
        Check::Points(n) => format!("; agrees at {n} points"),
        Check::Copied => String::new(),
    };
    let how = match &plan.body {
        Body::Features(f) => format!(
            "turned: {} steps, {} bores, {} edge treatments",
            f.steps.len(),
            f.bores.len(),
            f.edges.len()
        ),
        Body::Block(b) => format!(
            "block: {} extrudes, {} cuts, {} hole sizes, {} edge sizes",
            b.solids.iter().chain(&b.cuts).filter(|s| s.adds).count()
                + b.lofts.len()
                + b.tubes.len()
                + b.mouldings.len()
                + b.slants.len()
                + b.drafted.iter().filter(|d| d.adds).count()
                + b.turned.iter().filter(|t| t.adds).count(),
            b.solids.iter().chain(&b.cuts).filter(|s| !s.adds).count()
                + b.tapered.len()
                + b.trims.len()
                + b.skews.len()
                + b.crowns.len()
                + b.drafted.iter().filter(|d| !d.adds).count()
                + b.turned.iter().filter(|t| !t.adds).count(),
            b.holes.len(),
            b.edges.len()
                + b.cut_edges.len()
                + usize::from(b.rounded.is_some())
                + b.drafted.iter().filter(|d| d.edged()).count()
        ),
        Body::Tube(t) => format!(
            "tube: {} stations, d={}, {}bend={}",
            t.along.len(),
            t.diameter,
            t.wall.map_or(String::new(), |w| format!("wall={w}, ")),
            t.bend
        ),
        Body::Outline(_) => format!(
            "turned: one outline ({})",
            plan.outline_because.as_deref().unwrap_or_default()
        ),
    };
    let threads = match plan.threads.len() {
        0 => String::new(),
        n => format!(", {n} thread grooves"),
    };
    format!("{how}{threads}{checked}")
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
