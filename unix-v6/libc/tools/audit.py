#!/usr/bin/env python3
"""Grep audit for int/long/pointer assumptions.  Counts are
line hits, a triage aid not a proof; AUDIT.md classifies them."""
import glob, os, re
B = os.path.expanduser("~/workspace/v6-f64-feasibility-20261229/bkunix/src")
PATS = {
 "int": r"\bint\b", "long": r"\blong\b", "short": r"\bshort\b",
 "cast-to-int": r"\(\s*(unsigned\s+)?int\s*\)",
 "cast-to-char*": r"\(\s*char\s*\*\s*\)",
 "sizeof": r"\bsizeof\b",
 "octal>=0100000": r"\b0[0-7]{6,}\b",
 "union": r"\bunion\b", "float/double": r"\b(float|double)\b",
 "K&R-def-line": r"^[a-zA-Z_][\w ]*\([^)]*\)\s*$",
}
for scope in ("bin", "libc", "sys", "etc"):
    files = sorted(glob.glob(f"{B}/{scope}/**/*.c", recursive=True) +
                   glob.glob(f"{B}/{scope}/**/*.h", recursive=True))
    lines = sum(open(f, errors="ignore").read().count("\n") for f in files)
    print(f"{scope}: {len(files)} files, {lines} lines")
    for name, p in PATS.items():
        hits = [f"{os.path.relpath(f, B)}:{i}" for f in files
                for i, l in enumerate(open(f, errors="ignore"), 1)
                if re.search(p, l)]
        if hits:
            print(f"  {name}: {len(hits)}  e.g. {', '.join(hits[:5])}")
