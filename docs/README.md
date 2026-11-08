# Project timeline

This folder holds the project's Gantt chart. The chart is edited in a Google Sheet and copied here automatically, so you never edit these files by hand.

| File | What it is |
|---|---|
| `timeline.html` | The Gantt chart as a web page. Open it in a browser to see the chart. |
| `timeline.csv` | A copy of the Google Sheet. Click it on GitHub to see the tasks as a table. |
| `build_timeline.py` | Turns the sheet into the web page. Run by the sync workflow. |
| `timeline_template.html` | The design of the web page. |

These files live on the **`main`** branch only.

## How to view the chart

GitHub shows `timeline.html` as code, so to see the actual chart you need to open it in your browser. There are two ways to do that.

### Option 1: Download it from GitHub (easiest)

1. On GitHub, switch to the `main` branch, open the `docs` folder, and click **`timeline.html`**.
2. Click the **Download raw file** button (the downward arrow, top right of the code).
3. Double-click the downloaded file. It opens in your browser.

### Option 2: Copy it from the repo with one command

From the repo folder in your terminal, on any branch:

**Mac:**
```bash
git fetch origin
git show origin/main:docs/timeline.html > ~/Desktop/timeline.html && open ~/Desktop/timeline.html
```

**Windows (Git Bash):**
```bash
git fetch origin
git show origin/main:docs/timeline.html > ~/Desktop/timeline.html && start ~/Desktop/timeline.html
```

`git fetch` gets the latest version from GitHub, and `git show` copies it to your Desktop without switching branches. Run the two lines again whenever you want the newest version.

> **Don't open `docs/timeline.html` and then switch branches.** The `docs` folder only exists on `main`. Switching to your own branch removes it from your folder, and Safari then shows "Safari can't open the page… outside the sandbox". Option 2 avoids this by copying the file to your Desktop.

## How to change the chart

Edit the [Google Sheet](https://docs.google.com/spreadsheets/d/1frFnH4ZUbogk6ilgnl3DNL5MNldKlZ_MNfFQCKDSWUQ/edit), not these files. Anyone with the link can view it; ask Rakan for edit access.

- Change only columns A to F: Phase, Task, Who, Start, End and Type.
- A milestone only needs a Start date.
- The chart in the sheet updates straight away.

## How the sync works

The workflow `.github/workflows/sync-timeline.yml` runs on GitHub:

- **Every hour,** at about 23 minutes past. GitHub sometimes starts scheduled runs 10 to 30 minutes late.
- **On demand:** go to **Actions > Sync timeline from Google Sheet > Run workflow** to update straight away.

Each run downloads the sheet, rebuilds `timeline.html`, and commits to `main`, but only if the sheet changed.

## If something goes wrong

| What you see | What to do |
|---|---|
| A red cross on the Actions tab | Click the failed run and open the step with the red cross. The message says what's wrong, such as a date it can't read or a row that ends before it starts. Fix the sheet and press **Run workflow**. |
| "has no 'Phase, Task, Who, Start, End, Type' header row" | The sheet's sharing was changed, or a column header was renamed. In the sheet, set **Share > General access** to **Anyone with the link: Viewer**, and keep the header names as they are. |
| The chart on GitHub is older than the sheet | Wait for the next hourly run, or press **Run workflow**. |
