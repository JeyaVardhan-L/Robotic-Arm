"""Turn a Claude Code session record into the public command log of the guide.

python tools/guide/commandlog.py SESSION.jsonl...

Only shell commands are kept: their one-line description, their first lines, and
the day and time. Personal paths are replaced, and any command that touches
private files is left out altogether. The session records are not in the repo.
"""

import json
import re
import subprocess
import sys
from pathlib import Path

OUT = Path(__file__).resolve().parents[2] / "site" / "src" / "data" / "commandlog.json"
LINES, WIDTH = 4, 160
PRIVATE = re.compile(
    r"memory|\.claude|shell-snapshot|gmail|@gmail|@yahoo|tvc|PROMPT|CATCHUP|STATE\.md|"
    r"DESIGN|forgeshell|openai|token|password|secret|info/exclude",
    re.IGNORECASE,
)
REPLACE = (
    (re.compile(r"/tmp/claude-\S*?/scratchpad"), "$SCRATCH"),
    (re.compile(r"/tmp/claude-\d+[^\s'\"]*"), "$SESSION_TMP"),
    (re.compile(r"-home-\w+-[\w-]*"), "PROJECT"),
    (re.compile(r"/home/\w+/Downloads/CoppeliaSim\w*"), "$COPPELIASIM_ROOT"),
    (re.compile(r"/home/\w+/Downloads/Robotic_arm"), "."),
    (re.compile(r"/home/\w+"), "~"),
    (re.compile(r"\barchitype\b"), "user"),
)


def clean(text: str) -> str:
    for pattern, replacement in REPLACE:
        text = pattern.sub(replacement, text)
    return text


def commits() -> list[dict[str, str]]:
    """The project's history, oldest first, with the reasons given in each message."""
    log = subprocess.run(
        ["git", "log", "--reverse", "--format=%h%x00%cI%x00%s%x00%b%x01"],
        cwd=OUT.parents[3], capture_output=True, text=True, check=True,
    ).stdout  # fmt: skip
    rows = []
    for record in filter(str.strip, log.split("\x01")):
        short, when, subject, body = record.strip("\n").split("\x00")
        kept = [x for x in body.splitlines() if not x.startswith("Co-Authored-By")]
        rows.append(
            {"hash": short, "at": when, "subject": subject, "body": "\n".join(kept).strip()}
        )
    return rows


def main() -> None:
    entries: list[dict[str, str]] = []
    skipped = 0
    for name in sys.argv[1:]:
        for line in Path(name).read_text().splitlines():
            record = json.loads(line)
            content = (record.get("message") or {}).get("content")
            if record.get("type") != "assistant" or not isinstance(content, list):
                continue
            for block in content:
                if block.get("type") != "tool_use" or block.get("name") != "Bash":
                    continue
                command = block["input"].get("command", "")
                what = block["input"].get("description", "")
                if PRIVATE.search(command) or PRIVATE.search(what):
                    skipped += 1
                    continue
                lines = clean(command).strip().splitlines()
                shown = [x[:WIDTH] for x in lines[:LINES]]
                if len(lines) > LINES:
                    shown.append(f"… {len(lines) - LINES} more lines")
                entries.append(
                    {"at": record["timestamp"], "what": clean(what), "command": "\n".join(shown)}
                )
    entries.sort(key=lambda e: e["at"])
    data = {"left_out": skipped, "entries": entries, "commits": commits()}
    OUT.write_text(json.dumps(data, indent=0) + "\n")
    print(f"{len(entries)} commands kept, {skipped} left out")


if __name__ == "__main__":
    main()
