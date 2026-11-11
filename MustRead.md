# Must read: how this repo works and why

Read this before you write any code. It takes about 10 minutes, and it explains every choice in how the repo is set up, so nobody overwrites anyone else's work and the parts fit together in week 6.

---

## 1. Why there are two repositories

| Repo | What it's for |
|---|---|
| `Knowing-When-to-Turn-Back-Intelligent-Robotics` (this one) | Where we work. Messy, unfinished code is fine here. |
| `Knowing-When-to-Turn-Back-Intelligent-Robotics-Final` | Only the finished, working version, for the presentation and submission. |

**Why:** at the end we want a clean copy that definitely works and has no half-finished experiments in it. Keeping it separate means nothing we try during development can break what we hand in. When everything works, `main` from this repo is pushed to the final repo and tagged `v1.0`.

---

## 2. Why there are three kinds of branch

| Branch | What it holds | Who pushes to it |
|---|---|---|
| `main` | Code that works. Only updated when everything is ready. | Nobody directly: pull request from `development` only |
| `development` | Everyone's work combined and tested together | Nobody directly: pull requests from personal branches only |
| `dev/<name>` | Your own work in progress | You |

The personal branches are `dev/rakan`, `dev/abdullah`, `dev/bhavan`, `dev/jidnyesh`, `dev/kangbo` and `dev/yuhao`.

**Why personal branches:** you can commit half-finished or broken code without affecting anyone else. Your work only reaches the others when you choose to open a pull request.

**Why `development` sits between your branch and `main`:** combining six people's work always finds problems, such as two parts disagreeing about a format. Those problems get found and fixed on `development`, so `main` always stays working.

**Why pull requests instead of pushing directly:** a pull request shows exactly what changed, lets one other person check it, and keeps a record of who changed what and why. That record is also useful when you write your part of the report.

---

## 3. Your daily workflow

```bash
git checkout dev/yourname          # always work on your own branch
git pull origin development        # pick up everyone else's merged work

# ...write code...

git add .
git commit -m "What you did, in a few words"
git push
```

When a piece of your work runs and is ready to share:
1. On GitHub, open a **pull request** from `dev/yourname` into `development`.
2. Ask one teammate to review it.
3. Once it's approved, merge it, and tell the group chat.

**Why `git pull origin development` often:** the longer your branch drifts from `development`, the bigger and harder the merge is later. Small, frequent updates mean small, easy merges.

---

## 4. Why everyone has their own folder

| Folder | Owner | Part (from the proposal) |
|---|---|---|
| `robot/planning/` | Rakan | Cost map, frontiers and the A* route home |
| `robot/control/` | Jidnyesh | Odometry, pure pursuit and obstacle avoidance |
| `robot/slam/` | Bhavan, Kangbo | SLAM localisation (Bhavan), mapping and uncertainty (Kangbo) |
| `robot/battery/` | Yuhao | Battery model and the turn-back decision |
| `robot/worldgen/`, `worlds/` | Abdullah | World generator, test runs and results graphs |
| `team/<name>/` | Each of us | Your own record of what you did (see section 9) |

**Why:** Git only produces a merge conflict when two people change the same lines of the same file. If everyone only edits files in their own folder, conflicts almost never happen.

**Rule:** only edit files in your own folder. If you need something changed in someone else's folder, ask them.

Bhavan and Kangbo share `robot/slam/`, so agree between you which files each of you edits (for example `localisation.py` and `mapping.py`, combined by `slam.py`).

---

## 5. Why there are three shared files, and the rule for them

| File | What it does |
|---|---|
| `robot/interfaces.py` | Defines exactly what each part takes in and gives out: the map, the pose, the uncertainty, the path, the battery state, the wheel speeds. |
| `robot/config.py` | Every setting and number in one place: robot dimensions, speeds, map size, battery values, office presets. |
| `controllers/explorer/explorer.py` | The main loop. Every timestep it calls odometry, SLAM, the planner, the battery and control, in that order. |

**Why `interfaces.py` exists:** we build our parts separately and join them in week 6. That only works if every part agrees on the format of what it passes on, e.g. "the pose is (x, y, theta) in metres and radians". Writing it down in one file means nobody has to guess, and you can build your part against it from day one.

**Why `config.py` exists:** if numbers like the wheel radius were scattered through everyone's code, changing the robot or tuning the battery would mean editing six people's files. With one config file, it's one edit.

**Why one main loop:** it makes the order of operations fixed and visible, and it's the one place where all the parts meet.

**Rule:** these three files are only changed through a pull request into `development`, and you post in the group chat when you open one. Everyone's code depends on them, so a quiet change here can break everyone else.

---

## 6. Why every module already works (as a dummy)

Each person's folder starts with a simple working version of their part:
- **SLAM** guesses the position from the wheels only, and the map stays empty.
- **Planner** gives a straight line home and no frontiers.
- **Battery** drains and decides to turn back with a fixed reserve.
- **Control** wanders and turns away from walls, or drives straight at the first waypoint.

**Why:** the whole loop runs in Webots from the first day. You replace the inside of your own module with the real version, and you can test it straight away against everyone else's dummies, without waiting for anyone. As each real part replaces its dummy, the robot gets smarter, but the loop never stops working.

**Rule:** you can change anything *inside* your module, but keep the class name and the `update(...)` inputs and outputs exactly as `interfaces.py` defines them.

---

## 7. Why the robot uses its true position for now

`config.py` has `USE_TRUE_POSE = True`. This makes the loop use the robot's exact position from Webots instead of SLAM's estimate.

**Why:** SLAM is the hardest part and will take longest. The proposal's fallback is that everyone else tests with the true position in the meantime, so nobody waits for SLAM. When SLAM works, we switch it to `False`.

It's also one of the three versions we compare at the end:

| Version | `RESERVE_MODE` | `USE_TRUE_POSE` |
|---|---|---|
| Baseline (fixed reserve) | `"fixed"` | `False` |
| Ours (reserve grows with uncertainty) | `"uncertainty"` | `False` |
| Ours with the true position (best possible) | `"uncertainty"` | `True` |

---

## 8. Starting choices, and why

These were picked to get us started. Any of them can be changed: open a pull request on `config.py` or `interfaces.py`, explain why, and tell the group chat.

| Choice | Why |
|---|---|
| **Webots R2025a** | Latest stable release. Everyone must use the same version, because world files from different versions don't always open. |
| **Python 3, 64-bit, same version for everyone** | Webots needs 64-bit Python, and the same version avoids "works on my machine" problems. |
| **TurtleBot3 Burger with the LDS-01 lidar** | Comes with Webots, has wheel encoders and a built-in 360-degree lidar, which is what the proposal needs. Its range is only about 3.5 m, so mapping a large office takes longer, but it works. |
| **Metres, radians, seconds** | Standard units, so nobody has to convert between centimetres and degrees. |
| **Charger at (0, 0), robot starts on it facing +x** | SLAM's starting position then matches the real one, so estimated and true positions can be compared directly. |
| **32 ms timestep, planner every 10 steps** | 32 ms is the Webots default. Planning is slower, so it runs about 3 times a second instead of every step. |
| **Map: 5 cm cells, 64 x 44 m, centred on the charger** | 5 cm is detailed enough for furniture. The size covers the largest office (30 x 20 m) whichever corner the charger is in. |
| **Map values: probability, 0.5 = unknown** | Easy for the planner to read: below 0.5 is likely free, above is likely occupied. |
| **Wheel speeds in rad/s** | That's what Webots motors take, so no conversion is needed in the main loop. |
| **Battery 0-100, drains per metre and per second** | Matches the proposal ("drains with distance driven and with time"). The values are placeholders for Yuhao to tune. |
| **Docked = within 0.25 m of the charger** | Close enough to count as home, without requiring a perfect stop. |
| **Exploration finished early = go home** | The run should always end with the robot docking if it can. |
| **Tuning seeds 100-104, test seeds 0-9** | We tune the reserve on different offices from the ones we report results on, so nobody can say we tuned on the test set. |

---

## 9. Why you keep a README in your team folder

Each of us has `team/<name>/README.md` with headings for what you built, how it works, its inputs and outputs, decisions and why, problems you solved, and a dated log.

**Why:** in the viva, each of us presents our own part. Writing down what you did and why *while you do it* takes a few minutes a week. Trying to remember it all in week 8 takes much longer and misses things. It's also the first draft of your section of the report.

**Rule:** update your log at least once a week, in plain words.

---

## 10. Your first steps after accepting the invite

### Step 1. Install Webots and Python
Install **Webots R2025a** and **64-bit Python 3**.

**Why:** world files from different Webots versions don't always open, and Webots needs 64-bit Python.

### Step 2. Sign in to GitHub on your computer
Install the GitHub CLI (cli.github.com), then run:
```bash
gh auth login
```
Choose **GitHub.com**, then **HTTPS**, then **Yes** to authenticating Git, then **Login with a web browser**.

**Why:** GitHub no longer accepts your password for Git. Without this, `git clone` fails with "Password authentication is not supported".

### Step 3. Clone the repo and switch to your branch
```bash
git clone https://github.com/Rakanjr/Knowing-When-to-Turn-Back-Intelligent-Robotics.git
cd Knowing-When-to-Turn-Back-Intelligent-Robotics
git checkout dev/yourname
```

### Step 4. Make a Python environment for the project
Run this from the repo folder.

**Mac:**
```bash
python3 -m venv ~/venvs/robotics
~/venvs/robotics/bin/pip install -r requirements.txt
```
Your Python path for step 5 is `/Users/<your-username>/venvs/robotics/bin/python`.

**Windows (Git Bash):**
```bash
python -m venv ~/venvs/robotics
~/venvs/robotics/Scripts/pip install -r requirements.txt
```
Your Python path for step 5 is `C:\Users\<your-username>\venvs\robotics\Scripts\python.exe`.

**Why:** our code needs numpy, and Webots runs it with whichever Python you point it at. A separate environment keeps the project's packages in one place.

### Step 5. Point Webots at that Python
In Webots, go to **Tools > Preferences > General > Python command** (on Mac: **Webots > Preferences**). Paste your path from step 4 and click **OK**.

If you skip this, you'll see `No module named 'numpy'` when you press play.

### Step 6. Open the world and press play
1. Go to **File > Open World**, open the repo folder, then `worlds`, and choose `test_office.wbt`.
2. The first time, Webots downloads the robot and room models from GitHub. If the console shows "Cannot download" warnings, use **File > Reload World** once or twice until they stop. They're network hiccups, not errors in our code.
3. Press **play**. The robot should drive around and turn away from walls, and the console should print:
   ```
   [explorer] preset=small seed=0 version=true_pose timestep=32 ms, lidar beams=360
   [explorer] t=    5.1s  state=explore  battery=  99.6  ...
   ```
4. If the robot is hard to see (it's only 14 cm across), select **TurtleBot3Burger** in the scene tree on the left, right-click it, and choose **Move Viewpoint to Object**.

If you see those lines, you're set up.

### Step 7. Give your AI assistant the context file
If you use an AI assistant, give it `AGENTS.md`. Cursor, Copilot, Codex and Claude Code read it automatically. For ChatGPT or Claude in the browser, attach it at the start of the chat and say which member you are.

**Why:** it explains the project, your folder, the conventions and the rules, so the assistant's code fits with everyone else's.

### Step 8. Start on your part
1. Read `robot/interfaces.py` and your own module's file.
2. Start replacing your dummy with the real version.

### Two things to know about Webots
- **Don't save the world after moving things.** If Webots asks to save after you've moved or changed something in a test, click **Don't Save**. To undo an accidental save, run `git checkout worlds/test_office.wbt`.
- **Keep the `https://` links at the top of the world file.** Changing them to `webots://` makes everything disappear on the Mac version of Webots.
4. In Webots, open `worlds/test_office.wbt` and press play. The robot should drive around, and the console should print a status line every 5 seconds.
5. Read `robot/interfaces.py` and your own module's file.
6. Start replacing your dummy with the real version.
7. If you use an AI assistant, give it `AGENTS.md`. It explains the project, your folder, the conventions and the rules, so its suggestions fit with everyone else's code.

---

## The rules, in short

1. Work only on your own branch, `dev/yourname`.
2. Edit only files in your own folder.
3. Change `interfaces.py`, `config.py` or `explorer.py` only by pull request, and tell the group chat.
4. Never push directly to `main` or `development`.
5. Run `git pull origin development` often.
6. Keep your module's inputs and outputs as `interfaces.py` defines them.
7. Update your `team/<name>/README.md` log every week.
