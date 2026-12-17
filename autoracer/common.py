"""Small, fail-closed input boundary shared by the offline tools."""
import hashlib
import json
import math
import re
from contextvars import ContextVar
from pathlib import Path


class Invalid(ValueError):
    """Only fixed diagnostics from this exception are safe to display."""


cancel_event = ContextVar("cancel_event", default=None)


def checkpoint():
    event = cancel_event.get()
    if event is not None and event.is_set():
        raise Invalid("cancelled")


def require(ok, reason):
    if not ok:
        raise Invalid(reason)


def number(x):
    return type(x) in (float, int) and math.isfinite(x)


def identifier(x):
    return isinstance(x, str) and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_+.\-]{0,99}", x)


def canonical(data):
    return json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def digest(data):
    return hashlib.sha256(data).hexdigest()


def parse(raw):
    def unique(pairs):
        d = dict(pairs)
        require(len(d) == len(pairs), "duplicate JSON key")
        return d

    def bad(_):
        raise Invalid("nonfinite JSON")

    try:
        return json.loads(raw, object_pairs_hook=unique, parse_constant=bad)
    except (UnicodeError, json.JSONDecodeError, RecursionError):
        raise Invalid("invalid JSON") from None


def local(root, relative):
    """Never use a recorded source path, follow a link or open a device."""
    p = Path(root)
    for part in str(relative).split("/"):
        require(part not in ("", ".", ".."), "invalid relative path")
        p = p / part
        require(not p.is_symlink(), "symlink in input")
    require(p.is_file(), "missing regular file")
    return p


def file_hash(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            checkpoint()
            h.update(chunk)
    return h.hexdigest()
