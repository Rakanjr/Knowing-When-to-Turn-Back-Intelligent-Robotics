#!/usr/bin/env python3
"""Build docs/timeline.html from the Google Sheet export (docs/timeline.csv).

Run by .github/workflows/sync-timeline.yml every hour. You can also run it by hand:
    python docs/build_timeline.py docs/timeline.csv docs/timeline.html
"""
import csv
import datetime as dt
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
HEADERS = ["Phase", "Task", "Who", "Start", "End", "Type"]
DATE_FORMATS = ("%d %b %Y", "%Y-%m-%d", "%d/%m/%Y", "%d %B %Y", "%a %d %b %Y", "%d-%b-%Y")


def parse_date(text, where):
    text = text.strip()
    if not text:
        return None
    for fmt in DATE_FORMATS:
        try:
            return dt.datetime.strptime(text, fmt).date()
        except ValueError:
            pass
    sys.exit(f"Can't read the date '{text}' ({where}). Use a date like 18 Nov 2026.")


def colour(phase):
    for n in ("1", "2", "3"):
        if phase.startswith("Phase " + n):
            return f"var(--p{n})"
    return "var(--red)" if phase == "Deadlines" else "var(--fg)"


def setting(grid, label):
    for row in grid:
        for i, cell in enumerate(row[:-1]):
            if cell.strip() == label:
                return row[i + 1]
    return ""


def build(csv_path, out_path):
    with open(csv_path, encoding="utf-8-sig", newline="") as f:
        grid = list(csv.reader(f))

    head = next((i for i, r in enumerate(grid) if [c.strip() for c in r[:6]] == HEADERS), None)
    if head is None:
        sys.exit("The sheet export has no 'Phase, Task, Who, Start, End, Type' header row. "
                 "Check the sheet is shared as 'Anyone with the link: Viewer' and the columns weren't renamed.")

    tasks = []
    for n, r in enumerate(grid[head + 1:], start=head + 2):
        phase, name, who, start, end, kind = [c.strip() for c in (r + [""] * 6)[:6]]
        if not name:
            continue
        s = parse_date(start, f"row {n}, Start")
        if s is None:
            sys.exit(f"Row {n} ('{name}') has no Start date.")
        e = parse_date(end, f"row {n}, End") or s
        if e < s:
            sys.exit(f"Row {n} ('{name}') ends before it starts.")
        tasks.append(dict(phase=phase or "Other", name=name, who=who, s=s, e=e, kind=(kind or "Task").lower()))
    if not tasks:
        sys.exit("The sheet has no tasks.")

    phases = list(dict.fromkeys(t["phase"] for t in tasks))
    rows = []
    for p in phases:
        group = [t for t in tasks if t["phase"] == p]
        if p != "Kick-off":
            head_row = {"phase": p}
            if p.startswith("Phase"):
                head_row.update(s=min(t["s"] for t in group).isoformat(), e=max(t["e"] for t in group).isoformat())
            rows.append(head_row)
        for t in group:
            if t["kind"] == "milestone":
                rows.append({"ms": t["s"].isoformat(), "name": t["name"], "who": t["who"], "c": colour(p)})
            elif t["kind"] == "buffer":
                rows.append({"name": t["name"], "who": t["who"], "s": t["s"].isoformat(), "e": t["e"].isoformat(), "buffer": True})
            else:
                rows.append({"name": t["name"], "who": t["who"], "s": t["s"].isoformat(), "e": t["e"].isoformat(), "c": colour(p)})

    first = parse_date(setting(grid, "Chart starts on"), "Chart starts on") or min(t["s"] for t in tasks)
    last = max(max(t["e"] for t in tasks), first)
    week6 = parse_date(setting(grid, "Week 6 begins"), "Week 6 begins") or dt.date(2026, 11, 2)

    page = (HERE / "timeline_template.html").read_text(encoding="utf-8")
    js_rows = json.dumps(rows, ensure_ascii=False, indent=1).replace("</", "<\\/")
    page = (page.replace("__ROWS__", js_rows)
                .replace("__FIRST__", first.isoformat())
                .replace("__LAST__", last.isoformat())
                .replace("__WEEK6__", week6.isoformat())
                .replace("__UPDATED__", dt.date.today().strftime("%-d %b %Y")))
    Path(out_path).write_text(page, encoding="utf-8")
    print(f"Built {out_path}: {len(tasks)} rows, {first} to {last}")


if __name__ == "__main__":
    build(sys.argv[1] if len(sys.argv) > 1 else HERE / "timeline.csv",
          sys.argv[2] if len(sys.argv) > 2 else HERE / "timeline.html")
