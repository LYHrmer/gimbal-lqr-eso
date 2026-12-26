"""Keep repeated offline runs side by side without overwriting earlier results."""
from itertools import count
import json
from pathlib import Path


PROFILES = Path(__file__).resolve().parents[1] / "profiles"


def _names(path, *, directory=False):
    if not path.name or path.name == ".." or path.resolve().is_relative_to(PROFILES):
        raise ValueError("choose a report name outside profiles")
    path.parent.mkdir(parents=True, exist_ok=True)
    yield path
    stem, suffix = (path.name, "") if directory else (path.stem, path.suffix)
    for i in count(2):
        yield path.with_name(f"{stem}-{i}{suffix}")


def new_directory(path):
    for dest in _names(path, directory=True):
        try:
            dest.mkdir(mode=0o700)
            return dest
        except FileExistsError:
            continue


def save_report(path, report):
    payload = json.dumps(report, indent=2, allow_nan=False) + "\n"
    for dest in _names(path):
        try:
            with dest.open("x", encoding="utf-8") as out:
                out.write(payload)
            return dest
        except FileExistsError:
            continue
