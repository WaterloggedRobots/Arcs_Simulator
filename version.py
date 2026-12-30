#!/usr/bin/env python3
"""Raises the version number that the PC program and the phone app share. Run it before each push, then commit what it changed:

    python version.py BRANCH        BRANCH: the branch the push goes to

A push to a branch that is there already: +0.0.1. The first push of a new branch: +0.1 and the last number 0 (0.x.0).
It counts from what is on GitHub, so running it twice before one push raises the number once. It writes VERSION (the PC program
takes it from there when it is built) and makes phone-app/ArcsPhone.apk again with the same number.
"""
import pathlib
import re
import shutil
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent


def git(*a, check=True):
    r = subprocess.run(["git", *a], cwd=ROOT, capture_output=True, text=True)
    if check and r.returncode:
        sys.exit("git " + " ".join(a) + ": " + r.stderr.strip())
    return r.stdout if r.returncode == 0 else ""


def at(ref):
    m = re.fullmatch(r"(\d+)\.(\d+)\.(\d+)", git("show", ref + ":VERSION", check=False).strip())
    return tuple(map(int, m.groups())) if m else None


def branches(*only):
    # claude/... are Claude's helper copies, not versions of their own
    refs = git("for-each-ref", "--format=%(refname)", *only, "refs/remotes/origin").split()
    return [r for r in refs if not r.startswith("refs/remotes/origin/claude/") and not r.endswith("/HEAD")]


def main():
    if len(sys.argv) != 2 or sys.argv[1].startswith("-"):
        sys.exit(__doc__)
    if not shutil.which("java"):
        sys.exit("No Java here, so the phone app can't be made: see phone-app/README.md. Nothing was changed.")
    git("fetch", "origin", "+refs/heads/*:refs/remotes/origin/*")
    target = "refs/remotes/origin/" + sys.argv[1]
    every = branches()
    if target in every:   # counted from the branch, or from one merged into it when that is further on
        known = [v for v in map(at, {target, *branches("--merged=HEAD")}) if v]
        if not known:
            sys.exit(f"{sys.argv[1]} has no VERSION yet: merge a branch that has one first.")
        a, b, c = max(known)
        new = (a, b, c + 1)
    else:
        a, b, _ = max(v for v in map(at, every) if v)
        new = (a, b + 1, 0)
    file = ROOT / "VERSION"
    old = file.read_text() if file.exists() else None
    file.write_text("%d.%d.%d\n" % new)
    if subprocess.run(["java", "Build.java"], cwd=ROOT / "phone-app").returncode:
        file.unlink() if old is None else file.write_text(old)
        sys.exit("The phone app was not made (see above), so VERSION stays as it was.")
    print("Version %d.%d.%d: commit VERSION and phone-app/ArcsPhone.apk with the push." % new)


main()
