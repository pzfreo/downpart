//! Keeps docs/partdown.md true: its examples are well formed, what downpart writes is in it,
//! and, with SHAPEKIT_CLI set, each example builds into what the text says.

use downpart::decompile;
use downpart::plan::Style;
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

struct Example {
    file: String,
    source: String,
    bodies: usize,
    volume: f64,
}

fn root() -> &'static Path {
    Path::new(env!("CARGO_MANIFEST_DIR"))
}

fn doc() -> String {
    std::fs::read_to_string(root().join("docs/partdown.md")).unwrap()
}

fn examples() -> Vec<Example> {
    let doc = doc();
    let mut out = Vec::new();
    for block in doc.split("```partdown ").skip(1) {
        let (file, rest) = block.split_once('\n').unwrap();
        let (source, after) = rest.split_once("```").unwrap();
        let says = after
            .trim_start()
            .strip_prefix("<!-- builds: ")
            .unwrap_or_else(|| panic!("{file} doesn't say what it builds"));
        let words: Vec<&str> = says.split_whitespace().take(3).collect();
        out.push(Example {
            file: file.to_string(),
            source: source.to_string(),
            bodies: words[0].parse().unwrap(),
            volume: words[2].parse().unwrap(),
        });
    }
    out
}

/// The word before each bracket, and each argument's name, outside strings and comments.
fn words(source: &str) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    for line in source.lines() {
        let code = line.split("//").next().unwrap();
        let code: String = code.split('"').step_by(2).collect();
        let mut word = String::new();
        let mut depth = 0;
        for c in code.chars() {
            if c.is_ascii_lowercase() || c == '_' || (c.is_ascii_digit() && !word.is_empty()) {
                word.push(c);
                continue;
            }
            if !word.is_empty() && (c == '(' || (c == ':' && depth > 0)) {
                out.insert(format!("{word}{c}"));
            }
            word.clear();
            depth += i32::from("([".contains(c)) - i32::from(")]".contains(c));
        }
    }
    out
}

#[test]
fn examples_are_well_formed() {
    let all = examples();
    assert!(all.len() > 10);
    let files: BTreeSet<&str> = all.iter().map(|e| e.file.as_str()).collect();
    assert_eq!(files.len(), all.len(), "two examples share a name");
    for e in &all {
        assert!(e.source.starts_with("partdown 2\n"), "{}", e.file);
        let count = |c| e.source.matches(c).count();
        for (open, close) in [('(', ')'), ('[', ']'), ('{', '}')] {
            assert_eq!(count(open), count(close), "{}: {open}{close}", e.file);
        }
    }
}

#[test]
fn everything_that_downpart_writes_is_described() {
    let doc = doc();
    let mut missing = BTreeSet::new();
    let mut files: Vec<PathBuf> = std::fs::read_dir(root().join("tests/fixtures"))
        .unwrap()
        .map(|f| f.unwrap().path())
        .filter(|p| p.extension().is_some_and(|e| e == "step"))
        .collect();
    files.sort();
    for f in files {
        let Ok(made) = decompile(&f, Style::Auto) else {
            continue;
        };
        for w in words(&made.source) {
            if !doc.contains(&w) {
                missing.insert(w);
            }
        }
    }
    assert!(missing.is_empty(), "not in docs/partdown.md: {missing:?}");
}

#[test]
fn examples_build_into_what_the_text_says() {
    let Some(cli) = std::env::var_os("SHAPEKIT_CLI") else {
        eprintln!("skipped: SHAPEKIT_CLI is not set");
        return;
    };
    let dir = std::env::temp_dir().join(format!("downpart-doc-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let all = examples();
    for e in &all {
        std::fs::write(dir.join(&e.file), &e.source).unwrap();
    }
    let mut wrong = Vec::new();
    for e in &all {
        let run = std::process::Command::new("node")
            .arg(&cli)
            .arg(&dir)
            .args(["--only", &e.file])
            .output()
            .unwrap();
        let said = String::from_utf8_lossy(&run.stdout);
        // Such as: "Post": about x -5..5, y -5..5, z 0..50 mm, 3927 mm3
        let volumes: Vec<f64> = said
            .lines()
            .filter(|l| l.starts_with('"'))
            .filter_map(|l| l.strip_suffix(" mm3")?.rsplit(' ').next()?.parse().ok())
            .collect();
        let whole: f64 = volumes.iter().sum();
        if volumes.len() != e.bodies || (whole - e.volume).abs() > 1.5 {
            wrong.push(format!("{}: {said}", e.file));
        }
    }
    std::fs::remove_dir_all(&dir).ok();
    assert!(wrong.is_empty(), "{}", wrong.join("\n\n"));
}
