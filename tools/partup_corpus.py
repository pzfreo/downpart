#!/usr/bin/env python3
"""Compile open-licensed Partdown designs with PartUp, convert them with Downpart,
and round-trip verify the resulting Partdown with `partup diff`.

Sources:
  --source reference     PartUp's Apache-2.0 reference examples (examples.zip + examples/)
  --source public-audit  Open-licensed GitHub Partdown designs from PartUp's public-audit.tsv
                         (fetched on demand into a SHA-256-verified local cache; never vendored)
  --source conformance   MIT-licensed Springcraft/Partdown conformance suite
                         (pzfreo/partdown-conformance; shallow-cloned into local cache on demand)
  --source dir           A local directory of .part / .part.txt files

Example:
  python3 tools/partup_corpus.py --source reference
  python3 tools/partup_corpus.py --source public-audit --limit 100 --jobs 4
  python3 tools/partup_corpus.py --source conformance --sample-per-family 2 --limit 200 --jobs 6
"""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
import zipfile
from collections import Counter, defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_PARTUP_REPO = ROOT.parent / "partup"
DEFAULT_CACHE = ROOT / ".cache" / "partup-corpus"

# Only fetch designs from repositories with explicit open licences.
OPEN_LICENCES = frozenset(
    {
        "MIT",
        "Apache-2.0",
        "BSD-2-Clause",
        "BSD-3-Clause",
        "ISC",
        "CC0-1.0",
        "CC-BY-4.0",
        "CC-BY-SA-4.0",
        "CERN-OHL-P-2.0",
        "CERN-OHL-S-2.0",
        "CERN-OHL-W-2.0",
        "GPL-3.0",
        "LGPL-3.0",
        "MPL-2.0",
    }
)

MAX_DEV_MM = 0.05


@dataclass
class Case:
    case_id: str
    name: str
    licence: str
    repo: str
    source_url: str
    staged_part: Path
    sha256: str = ""


@dataclass
class Outcome:
    case_id: str
    name: str
    licence: str
    repo: str
    source_url: str
    stage: str  # fetch_err | partup_build_err | partup_build_timeout | downpart_refused | downpart_timeout | rt_err | rt_diff | rt_match | rt_skipped
    detail: str = ""
    solids: int = 0
    downpart_summary: str = ""
    delta_volume_mm3: float | None = None
    max_bbox_delta_mm: float | None = None
    max_surface_deviation_mm: float | None = None
    elapsed_ms: int = 0


def find_binary(explicit: str | None, env_var: str, candidates: list[Path], name: str) -> Path:
    if explicit:
        p = Path(explicit)
        if p.is_file():
            return p
        sys.exit(f"error: {name} not found at {p}")
    if env_val := os.environ.get(env_var):
        p = Path(env_val)
        if p.is_file():
            return p
    for c in candidates:
        if c.is_file():
            return c
    found = shutil.which(name)
    if found:
        return Path(found)
    sys.exit(f"error: could not find {name}; pass --{name} or set {env_var}")


def github_blob_to_raw(url: str) -> str:
    m = re.match(r"^https://github\.com/([^/]+/[^/]+)/blob/([^/]+)/(.+)$", url)
    if not m:
        raise ValueError(f"not a github blob url: {url}")
    return f"https://raw.githubusercontent.com/{m.group(1)}/{m.group(2)}/{m.group(3)}"


def parse_github_url(url: str) -> tuple[str, str, str]:
    m = re.match(r"^https://github\.com/([^/]+/[^/]+)/blob/([^/]+)/(.+)$", url)
    if not m:
        return ("unknown", "", url)
    return (m.group(1), m.group(2), m.group(3))


def _safe_rel_path(rel: str) -> Path:
    """Validate that a relative POSIX path has no traversal or root components."""
    if not rel or rel.startswith("/") or "\\" in rel:
        raise ValueError(f"unsafe relative path: {rel!r}")
    parts = [p for p in rel.split("/") if p not in ("", ".")]
    if not parts or any(p == ".." for p in parts):
        raise ValueError(f"unsafe relative path: {rel!r}")
    return Path(*parts)


def _copy_tree_no_symlinks(src: Path, dst: Path) -> None:
    """Copy a directory tree without following or copying symlinks."""
    dst.mkdir(parents=True, exist_ok=True)
    src_resolved = src.resolve()
    for root, dirs, files in os.walk(src, followlinks=False):
        root_path = Path(root)
        # Prune symlinked directories so we never descend outside src.
        dirs[:] = [d for d in dirs if not (root_path / d).is_symlink()]
        rel_root = root_path.relative_to(src)
        target_dir = dst / rel_root
        target_dir.mkdir(parents=True, exist_ok=True)
        for fname in files:
            src_file = root_path / fname
            if src_file.is_symlink() or not src_file.is_file():
                continue
            if not src_file.resolve().is_relative_to(src_resolved):
                continue
            shutil.copy2(src_file, target_dir / fname)


def fetch_cached(url: str, expected_sha256: str, cache_dir: Path, offline: bool) -> bytes:
    blobs = cache_dir / "blobs"
    blobs.mkdir(parents=True, exist_ok=True)
    if expected_sha256:
        if not re.fullmatch(r"[0-9a-fA-F]{64}", expected_sha256):
            raise ValueError(f"invalid sha256 digest: {expected_sha256!r}")
        expected_sha256 = expected_sha256.lower()
    key = expected_sha256 or hashlib.sha256(url.encode()).hexdigest()
    path = blobs / key
    if path.is_file():
        data = path.read_bytes()
        if not expected_sha256 or hashlib.sha256(data).hexdigest() == expected_sha256:
            return data
    if offline:
        raise RuntimeError("not in local cache (--offline)")
    raw_url = github_blob_to_raw(url) if url.startswith("https://github.com/") else url
    req = urllib.request.Request(raw_url, headers={"User-Agent": "downpart-corpus/0.1"})
    last_err: Exception | None = None
    for attempt in range(3):
        try:
            with urllib.request.urlopen(req, timeout=20) as resp:
                data = resp.read(2 * 1024 * 1024)
            break
        except (urllib.error.URLError, TimeoutError, OSError) as e:
            last_err = e
            time.sleep(0.5 * (attempt + 1))
    else:
        raise RuntimeError(f"download failed: {last_err}")
    actual = hashlib.sha256(data).hexdigest()
    if expected_sha256 and actual != expected_sha256:
        raise RuntimeError(f"sha256 mismatch: expected {expected_sha256[:12]}, got {actual[:12]}")
    fd, tmp_name = tempfile.mkstemp(dir=blobs, prefix=".tmp-")
    try:
        with os.fdopen(fd, "wb") as fh:
            fh.write(data)
        os.replace(tmp_name, path)
    except Exception:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise
    return data


def normalize_reason(reason: str) -> str:
    """Group similar downpart refusal messages (e.g. varying face counts or coordinates)."""
    s = reason.strip()
    s = re.sub(r"\d+ of \d+ faces", "N of M faces", s)
    s = re.sub(r"at \d+ of \d+ points, such as \[[^\]]+\]", "at N of M points", s)
    s = re.sub(r"at -?\d+\.\d+( and -?\d+\.\d+)?", "at X", s)
    s = re.sub(r"leave it \d+\.\d+ mm off", "leave it X mm off", s)
    s = re.sub(r"has \d+ turned bodies", "has N turned bodies", s)
    return s


def stage_reference(work_dir: Path, partup_repo: Path) -> list[Case]:
    ex_zip = partup_repo / "docs" / "guide" / "partdown-2" / "reference" / "examples.zip"
    if not ex_zip.is_file():
        sys.exit(f"error: reference examples.zip not found at {ex_zip}")
    src_dir = work_dir / "reference"
    src_dir.mkdir(parents=True, exist_ok=True)
    src_resolved = src_dir.resolve()
    with zipfile.ZipFile(ex_zip) as zf:
        for info in zf.infolist():
            if info.is_dir():
                continue
            # Reject symlinks and Zip Slip paths escaping src_dir.
            mode = (info.external_attr >> 16) & 0o170000
            if mode == 0o120000:
                continue
            rel = _safe_rel_path(info.filename)
            dest = (src_dir / rel).resolve()
            if not dest.is_relative_to(src_resolved):
                raise ValueError(f"zip entry escapes target dir: {info.filename!r}")
            dest.parent.mkdir(parents=True, exist_ok=True)
            with zf.open(info) as src_f, dest.open("wb") as dst_f:
                shutil.copyfileobj(src_f, dst_f)
    cases = []
    for p in sorted(src_dir.glob("*.part")):
        cases.append(
            Case(
                case_id=f"ref/{p.stem}",
                name=p.stem,
                licence="Apache-2.0",
                repo="pzfreo/partup (reference)",
                source_url=str(p.name),
                staged_part=p,
            )
        )
    # Also include bundled top-level examples/ if not already covered.
    bundled = partup_repo / "examples"
    if bundled.is_dir():
        b_dir = work_dir / "bundled"
        _copy_tree_no_symlinks(bundled, b_dir)
        for p in sorted(b_dir.glob("*.part")):
            cases.append(
                Case(
                    case_id=f"examples/{p.stem}",
                    name=p.stem,
                    licence="Apache-2.0",
                    repo="pzfreo/partup (examples)",
                    source_url=f"examples/{p.name}",
                    staged_part=p,
                )
            )
    return cases


def pick_conformance_program(programs: list[str]) -> str | None:
    """Pick the most interesting final program in a partdown-conformance case."""
    if not programs:
        return None
    if "edit.part" in programs:
        return "edit.part"
    steps = sorted(
        (p for p in programs if re.fullmatch(r"step-\d+\.part", p)),
        key=lambda p: int(p[5:-5]),
    )
    if steps:
        return steps[-1]
    for pref in ("difference.part", "union.part", "intersection.part", "loft.part", "solid.part", "read.part", "all.part", "base.part", "a.part"):
        if pref in programs:
            return pref
    return sorted(programs)[0]


def stage_conformance(
    conformance_repo: Path,
    family_filter: str | None,
    sample_per_family: int | None,
    limit: int | None,
    offline: bool,
) -> list[Case]:
    if not (conformance_repo / "results" / "provisional.csv").is_file():
        if offline:
            sys.exit(f"error: partdown-conformance not found at {conformance_repo} (--offline)")
        conformance_repo.parent.mkdir(parents=True, exist_ok=True)
        print(f"Shallow-cloning pzfreo/partdown-conformance into {conformance_repo}...", flush=True)
        subprocess.run(
            ["git", "clone", "--depth", "1", "https://github.com/pzfreo/partdown-conformance.git", str(conformance_repo)],
            check=True,
        )
    ledger = conformance_repo / "results" / "provisional.csv"
    cases_dir = conformance_repo / "suite" / "cases"
    per_family: dict[str, int] = Counter()
    cases: list[Case] = []
    with ledger.open(newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r["outcome"] != "pass" or r["result"] != "1e-7":
                continue
            family = r["family"]
            if family_filter and family_filter.lower() not in family.lower():
                continue
            if sample_per_family and per_family[family] >= sample_per_family:
                continue
            case_dir = cases_dir / r["id"]
            idx_path = case_dir / "index.json"
            if not idx_path.is_file():
                continue
            idx = json.loads(idx_path.read_text(encoding="utf-8"))
            if idx.get("external_input") or idx.get("round_trip"):
                continue
            progs = list((idx.get("programs_and_springcraft_alternatives") or {}).keys())
            prog = pick_conformance_program(progs)
            if not prog or not (case_dir / prog).is_file():
                continue
            per_family[family] += 1
            cases.append(
                Case(
                    case_id=f"{r['id']}/{prog}",
                    name=Path(prog).stem,
                    licence="MIT",
                    repo=f"conformance/{family}",
                    source_url=f"suite/cases/{r['id']}/{prog}",
                    staged_part=case_dir / prog,
                )
            )
            if limit and len(cases) >= limit:
                break
    return cases


def stage_local_dir(work_dir: Path, src_root: Path) -> list[Case]:
    if not src_root.is_dir():
        sys.exit(f"error: directory not found: {src_root}")
    staged_root = work_dir / "local"
    _copy_tree_no_symlinks(src_root, staged_root)
    cases = []
    for p in sorted(staged_root.rglob("*")):
        if not p.is_file():
            continue
        if p.name.endswith(".part.txt"):
            target = p.with_name(p.name[:-4])
            if not target.exists():
                p.rename(target)
                p = target
        if p.suffix != ".part":
            continue
        rel = p.relative_to(staged_root)
        cases.append(
            Case(
                case_id=str(rel.with_suffix("")),
                name=p.stem,
                licence="local",
                repo=src_root.name,
                source_url=str(rel),
                staged_part=p,
            )
        )
    return cases


def stage_public_audit(
    work_dir: Path,
    manifest: Path,
    cache_dir: Path,
    licences: set[str],
    repo_filter: str | None,
    only_exported: bool,
    limit: int | None,
    offline: bool,
) -> tuple[list[Case], list[Outcome]]:
    if not manifest.is_file():
        sys.exit(f"error: manifest not found at {manifest}")
    with manifest.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f, delimiter="\t"))

    # Index every file in each (repo, commit, parent_dir) so sibling imports resolve.
    siblings_by_dir: dict[tuple[str, str, str], list[dict[str, str]]] = defaultdict(list)
    for r in rows:
        if r["licence"] not in licences:
            continue
        repo, rev, rel = parse_github_url(r["source"])
        parent = str(Path(rel).parent)
        siblings_by_dir[(repo, rev, parent)].append(r)

    selected = []
    seen_sha: set[str] = set()
    for r in rows:
        if r["licence"] not in licences:
            continue
        if r["parser"] != "parsed":
            continue
        if r["id"] != r["representative"]:
            continue
        if only_exported and r["build"] != "export":
            continue
        repo, rev, rel = parse_github_url(r["source"])
        if repo_filter and repo_filter.lower() not in repo.lower():
            continue
        if r["source_sha256"] in seen_sha:
            continue
        seen_sha.add(r["source_sha256"])
        selected.append((r, repo, rev, rel))
        if limit and len(selected) >= limit:
            break

    # Fetch needed files (selected + siblings in their directories) in parallel.
    needed: dict[str, tuple[str, str]] = {}
    for r, repo, rev, rel in selected:
        parent = str(Path(rel).parent)
        for sib in siblings_by_dir[(repo, rev, parent)]:
            needed[sib["source"]] = (sib["source"], sib["source_sha256"])

    fetched: dict[str, bytes] = {}
    fetch_errs: dict[str, str] = {}

    def _get(item: tuple[str, str]) -> tuple[str, bytes | None, str | None]:
        url, sha = item
        try:
            return (url, fetch_cached(url, sha, cache_dir, offline), None)
        except Exception as e:
            return (url, None, str(e))

    with concurrent.futures.ThreadPoolExecutor(max_workers=12) as pool:
        for url, data, err in pool.map(_get, needed.values()):
            if data is not None:
                fetched[url] = data
            else:
                fetch_errs[url] = err or "fetch failed"

    # Stage each directory once under work_dir/repos/<repo>/<rev>/<dir>
    staged_dirs: set[tuple[str, str, str]] = set()
    cases: list[Case] = []
    early_outcomes: list[Outcome] = []
    work_resolved = work_dir.resolve()
    for r, repo, rev, rel in selected:
        safe_rel = _safe_rel_path(rel)
        safe_repo = re.sub(r"[^A-Za-z0-9._-]+", "__", repo)
        safe_rev = re.sub(r"[^A-Za-z0-9._-]+", "_", rev[:12]) or "rev"
        parent = str(safe_rel.parent)
        key = (repo, rev, parent)
        dir_path = (work_dir / "repos" / safe_repo / safe_rev / safe_rel.parent).resolve()
        if not dir_path.is_relative_to(work_resolved):
            raise ValueError(f"staged path escapes work dir: {rel!r}")
        if key not in staged_dirs:
            dir_path.mkdir(parents=True, exist_ok=True)
            for sib in siblings_by_dir[key]:
                data = fetched.get(sib["source"])
                if data is None:
                    continue
                _, _, sib_rel = parse_github_url(sib["source"])
                fname = _safe_rel_path(sib_rel).name
                if fname.endswith(".txt"):
                    fname = fname[:-4]
                dest = (dir_path / fname).resolve()
                if not dest.is_relative_to(dir_path):
                    raise ValueError(f"sibling path escapes dir: {sib_rel!r}")
                dest.write_bytes(data)
            staged_dirs.add(key)

        if r["source"] in fetch_errs:
            early_outcomes.append(
                Outcome(
                    case_id=f"{repo}/{rel}",
                    name=safe_rel.name,
                    licence=r["licence"],
                    repo=repo,
                    source_url=r["source"],
                    stage="fetch_err",
                    detail=fetch_errs[r["source"]],
                )
            )
            continue

        fname = safe_rel.name
        if fname.endswith(".txt"):
            fname = fname[:-4]
        cases.append(
            Case(
                case_id=f"{repo}/{rel}",
                name=Path(fname).stem,
                licence=r["licence"],
                repo=repo,
                source_url=r["source"],
                staged_part=dir_path / fname,
                sha256=r["source_sha256"],
            )
        )
    return cases, early_outcomes


def _finite_float(v: object) -> float | None:
    if isinstance(v, (int, float)) and not isinstance(v, bool):
        f = float(v)
        if math.isfinite(f):
            return f
    return None


def _bbox_delta(v: object) -> float:
    if not isinstance(v, list) or len(v) != 3:
        return math.inf
    vals = [_finite_float(x) for x in v]
    if any(x is None for x in vals):
        return math.inf
    return max(abs(x) for x in vals if x is not None)


def run_case(
    case: Case,
    out_root: Path,
    partup_bin: Path,
    downpart_bin: Path,
    build_timeout: float,
    downpart_timeout: float,
    diff_timeout: float,
    skip_diff: bool,
    keep_dir: Path | None,
) -> Outcome:
    t0 = time.monotonic()
    digest = hashlib.sha256(case.case_id.encode()).hexdigest()[:10]
    safe_id = f"{re.sub(r'[^A-Za-z0-9._-]+', '_', case.case_id)[:100]}_{digest}"
    case_dir = out_root / safe_id
    case_dir.mkdir(parents=True, exist_ok=True)
    step_path = case_dir / f"{case.name}.step"

    def finish(stage: str, detail: str = "", **kw) -> Outcome:
        ms = int((time.monotonic() - t0) * 1000)
        if keep_dir and stage in ("downpart_refused", "downpart_timeout", "rt_err", "rt_diff"):
            dest = keep_dir / stage / safe_id
            dest.mkdir(parents=True, exist_ok=True)
            for f in case_dir.iterdir():
                if f.is_file():
                    shutil.copy2(f, dest / f.name)
            dp_sub = case_dir / "downpart"
            if dp_sub.is_dir():
                for f in dp_sub.iterdir():
                    if f.is_file():
                        shutil.copy2(f, dest / f.name)
            shutil.copy2(case.staged_part, dest / f"source_{case.staged_part.name}")
        return Outcome(
            case_id=case.case_id,
            name=case.name,
            licence=case.licence,
            repo=case.repo,
            source_url=case.source_url,
            stage=stage,
            detail=detail,
            elapsed_ms=ms,
            **kw,
        )

    # 1. Compile original Partdown to STEP with PartUp.
    try:
        r = subprocess.run(
            [str(partup_bin), "build", str(case.staged_part), "-o", str(step_path), "--force", "--json"],
            capture_output=True,
            text=True,
            timeout=build_timeout,
        )
    except subprocess.TimeoutExpired:
        return finish("partup_build_timeout", f">{build_timeout}s")

    solids = 0
    try:
        bjson = json.loads(r.stdout)
    except Exception:
        bjson = None
    if r.returncode != 0 or not (bjson and bjson.get("ok")):
        msg = ""
        if bjson and bjson.get("errors"):
            msg = bjson["errors"][0].get("message", "")
        if not msg:
            msg = (r.stderr or r.stdout).strip().splitlines()[0] if (r.stderr or r.stdout).strip() else "build failed"
        return finish("partup_build_err", msg)
    solids = int(bjson.get("solids") or 0)

    # 2. Decompile STEP to Partdown with Downpart.
    dp_dir = case_dir / "downpart"
    dp_dir.mkdir(exist_ok=True)
    try:
        r2 = subprocess.run(
            [str(downpart_bin), "-d", str(dp_dir), str(step_path)],
            capture_output=True,
            text=True,
            timeout=downpart_timeout,
        )
    except subprocess.TimeoutExpired:
        return finish("downpart_timeout", f">{downpart_timeout}s", solids=solids)

    stderr_lines = [ln.strip() for ln in r2.stderr.splitlines() if ln.strip()]
    if r2.returncode != 0:
        reason = stderr_lines[0] if stderr_lines else "downpart failed"
        if ": " in reason:
            reason = reason.split(": ", 1)[1]
        return finish("downpart_refused", reason, solids=solids)

    dp_summary = stderr_lines[0].split(": ", 1)[1] if stderr_lines and ": " in stderr_lines[0] else ""

    if skip_diff:
        return finish("rt_skipped", solids=solids, downpart_summary=dp_summary)

    # Choose the root file emitted by Downpart: .asm if present (assembly or upright part), else .part.
    asms = sorted(dp_dir.glob("*.asm"))
    parts = sorted(dp_dir.glob("*.part"))
    target = asms[0] if asms else (parts[0] if parts else None)
    if target is None:
        return finish("rt_err", "downpart produced no .part or .asm file", solids=solids, downpart_summary=dp_summary)

    # 3. Round-trip verify with `partup diff`.
    try:
        r3 = subprocess.run(
            [str(partup_bin), "diff", str(step_path), str(target), "--json"],
            capture_output=True,
            text=True,
            timeout=diff_timeout,
        )
    except subprocess.TimeoutExpired:
        return finish("rt_err", f"partup diff timeout (>{diff_timeout}s)", solids=solids, downpart_summary=dp_summary)

    try:
        d = json.loads(r3.stdout)
    except Exception:
        msg = (r3.stderr or r3.stdout).strip()[:200]
        return finish("rt_err", msg, solids=solids, downpart_summary=dp_summary)

    if not d.get("ok"):
        errs = d.get("errors") or []
        msg = errs[0].get("message", "partup diff error") if errs else (r3.stderr or "").strip()[:200]
        return finish("rt_err", msg, solids=solids, downpart_summary=dp_summary)

    dv_raw = _finite_float(d.get("delta_volume_mm3"))
    dv = abs(dv_raw) if dv_raw is not None else math.inf
    db = max(
        _bbox_delta(d.get("delta_bbox_min_mm")),
        _bbox_delta(d.get("delta_bbox_max_mm")),
    )
    ds_raw = d.get("delta_solids")
    ds = int(ds_raw) if isinstance(ds_raw, int) and not isinstance(ds_raw, bool) else 999
    an = d.get("analysis") if isinstance(d.get("analysis"), dict) else {}
    dev = _finite_float(an.get("max_surface_deviation_mm"))
    unch = bool(d.get("unchanged", False))
    is_match = unch or (
        ds == 0
        and math.isfinite(db)
        and db <= MAX_DEV_MM
        and dev is not None
        and dev <= MAX_DEV_MM
    )
    dv_out = dv if math.isfinite(dv) else None
    db_out = db if math.isfinite(db) else None
    if is_match:
        return finish(
            "rt_match",
            solids=solids,
            downpart_summary=dp_summary,
            delta_volume_mm3=dv_out,
            max_bbox_delta_mm=db_out,
            max_surface_deviation_mm=dev,
        )
    dv_s = f"{dv:.4f}" if math.isfinite(dv) else "nan"
    db_s = f"{db:.4f}" if math.isfinite(db) else "nan"
    dev_s = f"{dev:.4f}" if dev is not None else "none"
    return finish(
        "rt_diff",
        f"ds={ds} dV={dv_s} dB={db_s} dev={dev_s}",
        solids=solids,
        downpart_summary=dp_summary,
        delta_volume_mm3=dv_out,
        max_bbox_delta_mm=db_out,
        max_surface_deviation_mm=dev,
    )


def print_summary(outcomes: list[Outcome]) -> None:
    counts = Counter(o.stage for o in outcomes)
    compiled = sum(
        counts[s]
        for s in ("downpart_refused", "downpart_timeout", "rt_err", "rt_diff", "rt_match", "rt_skipped")
    )
    converted = sum(counts[s] for s in ("rt_err", "rt_diff", "rt_match", "rt_skipped"))
    single = [
        o
        for o in outcomes
        if o.solids == 1
        and o.stage in ("downpart_refused", "downpart_timeout", "rt_err", "rt_diff", "rt_match", "rt_skipped")
    ]
    single_conv = sum(1 for o in single if o.stage in ("rt_err", "rt_diff", "rt_match", "rt_skipped"))

    print("\n=== SUMMARY ===")
    print(f"Total cases:            {len(outcomes)}")
    if counts["fetch_err"]:
        print(f"Fetch errors:           {counts['fetch_err']}")
    print(
        f"Compiled by PartUp:     {compiled}/{len(outcomes) - counts['fetch_err']} "
        f"(errors: {counts['partup_build_err']}, timeouts: {counts['partup_build_timeout']})"
    )
    pct = 100.0 * converted / max(1, compiled)
    spct = 100.0 * single_conv / max(1, len(single))
    print(f"Converted by Downpart:  {converted}/{compiled} ({pct:.1f}%)  [single-solid: {single_conv}/{len(single)} ({spct:.1f}%)]")
    print(f"  Downpart refused:     {counts['downpart_refused']}")
    print(f"  Downpart timeouts:    {counts['downpart_timeout']}")
    if converted and counts["rt_skipped"] != converted:
        checked = converted - counts["rt_skipped"]
        mpct = 100.0 * counts["rt_match"] / max(1, checked)
        print(f"Round-trip MATCH:       {counts['rt_match']}/{checked} ({mpct:.1f}%)")
        print(f"Round-trip DIFF:        {counts['rt_diff']}")
        print(f"Round-trip PartUp ERR:  {counts['rt_err']}")

    # By repo breakdown
    by_repo: dict[str, Counter] = defaultdict(Counter)
    repo_lic: dict[str, str] = {}
    for o in outcomes:
        by_repo[o.repo][o.stage] += 1
        repo_lic[o.repo] = o.licence
    if len(by_repo) > 1:
        print("\nBy repository:")
        for repo, c in sorted(by_repo.items(), key=lambda kv: -sum(kv[1].values())):
            comp = sum(c[s] for s in ("downpart_refused", "downpart_timeout", "rt_err", "rt_diff", "rt_match", "rt_skipped"))
            conv = sum(c[s] for s in ("rt_err", "rt_diff", "rt_match", "rt_skipped"))
            if comp == 0:
                continue
            print(
                f"  {repo_lic[repo]:14s} {repo:45s} "
                f"conv={conv:3d}/{comp:3d}  match={c['rt_match']:3d}  diff={c['rt_diff']:2d}  rt_err={c['rt_err']:2d}"
            )

    diffs = [o for o in outcomes if o.stage == "rt_diff"]
    if diffs:
        print(f"\nRound-trip geometric DIFFs ({len(diffs)}):")
        for o in diffs[:20]:
            print(f"  {o.case_id}: {o.detail}  [{o.downpart_summary}]")

    rt_errs = [o for o in outcomes if o.stage == "rt_err"]
    if rt_errs:
        print(f"\nRound-trip PartUp build errors ({len(rt_errs)}):")
        err_groups = Counter(normalize_reason(o.detail) for o in rt_errs)
        for msg, cnt in err_groups.most_common(12):
            print(f"  {cnt:3d}  {msg[:110]}")

    refusals = Counter(normalize_reason(o.detail) for o in outcomes if o.stage == "downpart_refused")
    if refusals:
        print("\nTop Downpart refusal reasons:")
        for reason, cnt in refusals.most_common(15):
            print(f"  {cnt:3d}  {reason}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", choices=("reference", "public-audit", "conformance", "dir"), default="reference")
    ap.add_argument("--dir", type=Path, help="Local directory of .part files (for --source dir)")
    ap.add_argument("--partup", help="Path to partup binary (or set PARTUP_CLI)")
    ap.add_argument("--downpart", help="Path to downpart binary (or set DOWNPART_CLI)")
    ap.add_argument("--partup-repo", type=Path, default=DEFAULT_PARTUP_REPO, help="Path to local partup repo")
    ap.add_argument("--conformance-repo", type=Path, help="Path to partdown-conformance repo (default: <cache>/partdown-conformance)")
    ap.add_argument("--manifest", type=Path, help="Path to public-audit.tsv (default: <partup-repo>/docs/public-audit.tsv)")
    ap.add_argument("--cache", type=Path, default=DEFAULT_CACHE, help="Cache directory for downloaded GitHub files")
    ap.add_argument("--licences", help="Comma-separated SPDX licences to allow (default: all open licences)")
    ap.add_argument("--repo", help="Filter public-audit repos by substring (e.g. chambermaid, fukuruma)")
    ap.add_argument("--family", help="Filter partdown-conformance families by substring (e.g. fillet, box)")
    ap.add_argument("--sample-per-family", type=int, help="Max cases per family for --source conformance")
    ap.add_argument("--all-parsed", action="store_true", help="Include parsed public-audit rows even if broad screen timed out/errored")
    ap.add_argument("--limit", type=int, help="Maximum number of cases to run")
    ap.add_argument("--jobs", type=int, default=max(1, min(6, os.cpu_count() or 4)), help="Parallel worker threads")
    ap.add_argument("--build-timeout", type=float, default=15.0, help="PartUp build timeout in seconds")
    ap.add_argument("--downpart-timeout", type=float, default=15.0, help="Downpart timeout in seconds")
    ap.add_argument("--diff-timeout", type=float, default=20.0, help="PartUp diff timeout in seconds")
    ap.add_argument("--skip-diff", action="store_true", help="Skip round-trip partup diff")
    ap.add_argument("--offline", action="store_true", help="Use only cached GitHub files")
    ap.add_argument("--json-out", type=Path, help="Write detailed per-case JSON report")
    ap.add_argument("--keep-failures", type=Path, help="Save STEP and Partdown artifacts for failures/diffs here")
    args = ap.parse_args()

    partup_bin = find_binary(
        args.partup,
        "PARTUP_CLI",
        [args.partup_repo / "target" / "release" / "partup", args.partup_repo / "target" / "debug" / "partup"],
        "partup",
    )
    downpart_bin = find_binary(
        args.downpart,
        "DOWNPART_CLI",
        [ROOT / "target" / "release" / "downpart", ROOT / "target" / "debug" / "downpart"],
        "downpart",
    )

    licences = set(args.licences.split(",")) if args.licences else set(OPEN_LICENCES)

    with tempfile.TemporaryDirectory(prefix="downpart-corpus-") as td:
        work = Path(td)
        early: list[Outcome] = []
        if args.source == "reference":
            cases = stage_reference(work, args.partup_repo)
            if args.limit:
                cases = cases[: args.limit]
        elif args.source == "conformance":
            conf_repo = args.conformance_repo or (args.cache / "partdown-conformance")
            cases = stage_conformance(
                conf_repo,
                args.family,
                args.sample_per_family,
                args.limit,
                args.offline,
            )
        elif args.source == "dir":
            if not args.dir:
                sys.exit("error: --dir is required for --source dir")
            cases = stage_local_dir(work, args.dir)
            if args.limit:
                cases = cases[: args.limit]
        else:
            manifest = args.manifest or (args.partup_repo / "docs" / "public-audit.tsv")
            cases, early = stage_public_audit(
                work,
                manifest,
                args.cache,
                licences,
                args.repo,
                only_exported=not args.all_parsed,
                limit=args.limit,
                offline=args.offline,
            )

        print(f"Running {len(cases)} cases with {args.jobs} worker(s) ({partup_bin.name} + {downpart_bin.name})...")
        out_root = work / "runs"
        out_root.mkdir()
        outcomes = list(early)
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            futs = [
                pool.submit(
                    run_case,
                    c,
                    out_root,
                    partup_bin,
                    downpart_bin,
                    args.build_timeout,
                    args.downpart_timeout,
                    args.diff_timeout,
                    args.skip_diff,
                    args.keep_failures,
                )
                for c in cases
            ]
            for i, fut in enumerate(concurrent.futures.as_completed(futs), 1):
                o = fut.result()
                outcomes.append(o)
                if i % 25 == 0 or i == len(cases):
                    print(f"  progress: {i}/{len(cases)}", flush=True)

    outcomes.sort(key=lambda o: o.case_id)
    print_summary(outcomes)

    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps([asdict(o) for o in outcomes], indent=2), encoding="utf-8")
        print(f"\nWrote {args.json_out}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
