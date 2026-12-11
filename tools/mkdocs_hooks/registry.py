"""The registry page from the ledger: rows.json for data-ui's stock table, and the same rows as a markdown table
(the page reads without JavaScript, and `mkdocs build --strict` checks it). Never a fact the ledger does not hold.

WHY a hook and not a committed page: the ledger is written by real runs (`robot-drivers status --run`); the page is
regenerated from it on every build, so the two cannot drift.
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LEDGER = ROOT / "docs" / "registry" / "ledger.json"
ROWS = ROOT / "docs" / "registry" / "rows.json"
MARK = "<!-- registry:table -->"
ICON = {"pass": "✅ pass", "fail": "❌ fail", "skip": "⏭ skip", "not declared": "— not declared"}


def _cell(cell: dict) -> str:
    text = ICON.get(cell["status"], cell["status"])
    if cell["status"] in ("skip", "fail") and cell["reasons"]:
        text += f": {cell['reasons'][0]}"
    elif cell["status"] == "pass":
        text += f" ({cell['passed']})"
    return text


def rows(ledger: dict) -> list[dict]:
    out = []
    for row in ledger["drivers"]:
        record = {"driver": row["name"], "part_types": row["part_types"], "backend": row["backend"],
                  "ran_at": row["ran_at"], "commit": row["commit"]}
        for rung in ledger["rungs"]:
            record[rung.replace("-", "_")] = _cell(row["cells"][rung])
        out.append(record)
    return out


def on_pre_build(config):
    if LEDGER.is_file():
        ROWS.write_text(json.dumps(rows(json.loads(LEDGER.read_text(encoding="utf-8"))), indent=1,
                                   ensure_ascii=False) + "\n", encoding="utf-8")


def on_page_markdown(markdown, page, config, files):
    if MARK not in markdown:
        return markdown
    if not LEDGER.is_file():
        return markdown.replace(MARK, "_No ledger yet: run `robot-drivers status --run`._")
    ledger = json.loads(LEDGER.read_text(encoding="utf-8"))
    head = ["Driver", "Part types", "Proven on", *ledger["rungs"], "Ran at (UTC)", "Commit"]
    lines = [f"Ran {ledger['generated_at']} · hardware {ledger['hardware']}.", "",
             "| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for record in rows(ledger):
        cells = [record["driver"], ", ".join(record["part_types"]), record["backend"],
                 *(record[rung.replace("-", "_")] for rung in ledger["rungs"]), record["ran_at"], f"`{record['commit']}`"]
        lines.append("| " + " | ".join(str(c).replace("|", "\\|") for c in cells) + " |")
    lint = [f"- **{row['name']}**: {problem}" for row in ledger["drivers"] for problem in row["lint"]]
    if lint:
        lines += ["", "Declarations that do not check out:", "", *lint]
    return markdown.replace(MARK, "\n".join(lines))
