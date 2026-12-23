"""Validate the IEA simulation model and prepare an isolated SITL run directory."""
import hashlib
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src"))
from airframe import iea_files


def stage(root, source=HERE):
    files = iea_files()
    for name, contents in files.items():
        if (source / name).read_text(encoding="ascii") != contents:
            raise ValueError(f"{name} differs from src/airframe.py. Rebuild the IEA profile.")
    digest = hashlib.sha256("\n".join(files.values()).encode("ascii")).hexdigest()[:12]
    folder = root / ("quad-x-" + digest)
    folder.mkdir(parents=True, exist_ok=True)
    for name, contents in files.items():
        destination = folder / name
        if destination.exists():
            if destination.read_text(encoding="ascii") != contents:
                raise ValueError(f"Conflicting SITL model in {folder}. Check {name} before launch.")
        else:
            with destination.open("x", encoding="ascii", newline="\n") as out:
                out.write(contents)
    return folder


if __name__ == "__main__":
    home = Path.home()
    if any(c.isspace() or c in "*?[]," for c in str(home)):
        sys.exit("ArduPilot SITL requires a simple WSL home path.")
    print(stage(home / ".local" / "state" / "iea-gcs"))
