"""Rules that apply to every file in the repository."""

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MAX_FILE_BYTES = 10 * 1024 * 1024


def tracked_files() -> list[Path]:
    out = subprocess.run(
        ["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z"],
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    return [ROOT / name for name in out.split("\0") if name and (ROOT / name).is_file()]


def test_no_file_is_over_the_size_limit() -> None:
    too_big = [p.name for p in tracked_files() if p.stat().st_size >= MAX_FILE_BYTES]
    assert not too_big


def test_no_personal_paths_are_committed() -> None:
    needle = ("/home/" + "architype").encode()
    leaking = [p.name for p in tracked_files() if needle in p.read_bytes()]
    assert not leaking
