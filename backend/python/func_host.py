"""Keeps one script loaded for the program mode's Python function blocks.

usage: python func_host.py <script.py>
Requests come on stdin as JSON lines, answers go to stdout on lines that start with \\x01:
  {"id": 1, "fn": "name", "args": "1, 'text', [2, 3]"}   ->  {"id": 1, "value": ...} or {"id": 1, "error": "..."}
  {"id": 2, "fn": "name", "check": ["1", "[2, 3]"]}      ->  is the function there, can these arguments be read?
Anything the script prints goes to stdout as it is.
"""
import ast
import importlib.util
import json
import os
import sys
import traceback

_out = sys.stdout


def answer(o):
    _out.write("\n\x01" + json.dumps(o) + "\n")
    _out.flush()


def plain(v):
    """A return value as JSON: numpy arrays and tuples become lists, anything unknown its text."""
    if v is None or isinstance(v, (bool, int, str)):
        return v
    if isinstance(v, float):
        return v if v == v and abs(v) != float("inf") else str(v)
    if isinstance(v, dict):
        return {str(k): plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple, set, frozenset)):
        return [plain(x) for x in v]
    if hasattr(v, "tolist"):
        return plain(v.tolist())
    return str(v)


def why(e):
    return "%s: %s" % (type(e).__name__, e) if str(e) else type(e).__name__


def read_args(text):
    try:
        return ast.literal_eval("(" + text + ",)") if text.strip() else ()
    except (ValueError, SyntaxError, TypeError):
        raise ValueError("can't read the input %s" % text) from None


def load(path):
    sys.path.insert(0, os.path.dirname(path))
    name = os.path.splitext(os.path.basename(path))[0]
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def main():
    for f in (sys.stdin, sys.stdout, sys.stderr):
        f.reconfigure(encoding="utf-8", errors="replace")
    asks = sys.stdin
    sys.stdin = open(os.devnull)
    mod, failed = None, None
    try:
        mod = load(os.path.abspath(sys.argv[1]))
    except (Exception, SystemExit) as e:
        traceback.print_exc()
        failed = "the script can't be loaded: " + why(e)
    for line in asks:
        if not line.strip():
            continue
        q = json.loads(line)
        try:
            if failed:
                raise RuntimeError(failed)
            fn = getattr(mod, q["fn"], None)
            if not callable(fn):
                raise RuntimeError("there is no function of this name")
            if "check" in q:
                for a in q["check"]:
                    read_args(a)
                answer({"id": q["id"], "value": None})
                continue
            args = read_args(q["args"])
        except (RuntimeError, ValueError) as e:
            answer({"id": q["id"], "error": str(e)})
            continue
        try:
            answer({"id": q["id"], "value": plain(fn(*args))})
        except (Exception, SystemExit) as e:
            traceback.print_exception(type(e), e, e.__traceback__.tb_next)   # without this file's own line
            answer({"id": q["id"], "error": why(e)})


if __name__ == "__main__":
    main()
