# 🏗️ Phase 1 — Workspace Setup & Project Foundation

> **Mentor note:** This phase is ALL you. I describe what to do and why. You open the terminal, run the commands, create the files. When you're done, say **"Phase 1 done"** and I'll give you Phase 2.

---

## 1. What We Are Trying to Achieve

By the end of this phase you will have:

- A clean, well-organised project folder on your laptop that every future phase will build inside.
- The right tools installed and working: Python (via `uv`), Git, and VS Code.
- A clear mental picture of **why** each tool exists and what job it does.
- The idea of a **Hardware Abstraction Layer (HAL)** understood — this is the single most important design idea in the whole project.
- Your existing **three.js browser simulator** (`index.html`) opened and understood — you can already see the track on screen!
- An **API key** ready for Gemini (free) or Groq (free) — to be used much later in JARVIS mode.
- The three core principles of the project memorised, because they guide every decision from here on.

---

## 2. Why This Phase Is Important

Think of this phase as building the foundation of a house. If the foundation is shaky, everything you build on top will wobble. A messy project folder means you will waste hours later hunting for files. The wrong Python setup means your code won't run on the Raspberry Pi later. Getting this right once saves enormous pain.

The HAL idea is especially important to understand now, before you write a single line of real robot code — because it determines how you structure **everything**.

---

## 3. Step-by-Step Guidance

### Step 1 — Check your tools are installed

Open a terminal (PowerShell on Windows is fine). Check these one by one:

- Type `python --version` → you should see Python 3.11 or newer.
- Type `uv --version` → you should see a version number. If not, go to [https://docs.astral.sh/uv/](https://docs.astral.sh/uv/) and follow the Windows install instructions (one `curl` or `winget` command).
- Type `git --version` → you should see a version number. If not, download Git from [https://git-scm.com](https://git-scm.com).
- Open VS Code and confirm it launches. If not installed, get it from [https://code.visualstudio.com](https://code.visualstudio.com).

> ⚠️ **Watch out:** You already have Python 3.13 installed (seen in your terminal output). That's fine. Just make sure `uv` is the tool you use to manage the project's Python environment — not plain `pip` from now on. `uv` creates an isolated `.venv` inside your project so nothing bleeds into your system Python.

---

### Step 2 — Understand what each tool does (read this, don't skip it)

| Tool | What it does in simple words |
|---|---|
| **Python** | The one language the whole robot uses — perception, planning, safety, the web server, the LLM bridge. Everything. |
| **`uv`** | A fast tool that manages your project's Python version and its packages. Think of it as a smarter, faster replacement for `pip` + `venv`. Run `uv add <package>` to add a dependency. Run `uv run <script>` to run a script inside the project environment. |
| **Git** | Saves a snapshot of your code at every stage. If something breaks badly, you can go back. It also lets the team share code. Every time a phase works, you make a commit. |
| **VS Code** | Your editor. Install the **Python** extension and the **Pylance** extension from the Extensions panel. That gives you autocomplete, error highlighting, and the ability to run and debug Python files. |

---

### Step 3 — Open your project in VS Code

- In VS Code, go to **File → Open Folder** and open `c:\Users\HP\Documents\The Wreckers`.
- In the bottom-left corner of VS Code, click the Python interpreter selector and pick the one inside `.venv` (it will show a path ending in `.venv\Scripts\python.exe`). This tells VS Code to use the project's isolated Python.

---

### Step 4 — Create the project folder structure

This is the most important step of this phase. You are going to create a set of empty folders that represent the **whole robot's brain** — even though they are empty now, their names and arrangement express the architecture.

Here is the exact structure to create. Use VS Code's explorer panel or your terminal — your choice:

```
The Wreckers/
├── README.md               ← already exists, leave it
├── pyproject.toml          ← already exists, leave it
├── phases/                 ← this folder (already created by your mentor 😄)
│
├── config/                 ← one settings file will live here later
│
├── src/                    ← all the robot's Python brain lives here
│   ├── perception/         ← camera, cone detection, pendulum watching
│   ├── planner/            ← decides where to go and how fast
│   ├── controller/         ← turns "go forward" into three wheel speeds
│   ├── safety/             ← limits, watchdog, emergency stop
│   ├── hal/                ← Hardware Abstraction Layer (the big idea — see below)
│   ├── drivers/            ← real motor, IMU, camera code (for the Pi, later)
│   ├── modes/              ← Normal, JARVIS, Remote, Test — one file each
│   ├── api/                ← the FastAPI web server and WebSocket handler
│   └── llm_bridge/         ← talks to Gemini/Groq and validates its reply
│
├── web/                    ← the phone app (HTML + JavaScript)
├── sim/                    ← move index.html here; MuJoCo model goes here later
├── tests/                  ← unit tests, one file per module
├── logs/                   ← run logs go here automatically (never commit these)
└── docs/                   ← your engineering notes and diagrams
```

**How to create empty folders:** A folder with nothing in it is ignored by Git. So inside each empty folder, create a file called `.gitkeep` (just an empty file) to hold the folder's place. Inside each `src/` subfolder, also create a file called `__init__.py` (completely empty) — this tells Python "this folder is a package I can import from."

> ⚠️ **Watch out:** Do NOT put code in these files yet. They are placeholders only. The goal is the structure, not the content.

---

### Step 5 — Move the simulator into its home

Your existing `index.html` (the three.js browser simulator) is sitting loose in the root folder. Move it into `sim/`. That's its permanent home.

After moving, double-click `index.html` from inside `sim/` — it should open in your browser and show the track. 

> 🔍 **What you should see:** A top-down or 3D view of the IIT Bombay Techfest track — cones, ramps, the see-saw, and the pendulum area. This is your ground truth. Everything the robot does in simulation will be tested against this. Take a moment to study it.

---

### Step 6 — Initialise Git

In your terminal (inside `The Wreckers` folder), run:

1. `git init` — starts a Git repository in the folder.
2. Create a file called `.gitignore` in the root. In it, write these lines (one per line): `.venv/`, `logs/`, `__pycache__/`, `*.pyc`, `.env`. This tells Git to ignore generated and secret files.
3. `git add .` — stages everything.
4. `git commit -m "Phase 1: project skeleton"` — saves your first snapshot. 🎉

---

### Step 7 — Get a free API key

For JARVIS mode you'll need an LLM. We're using free tiers for now.

**Option A — Gemini (recommended):**
- Go to [https://aistudio.google.com/apikey](https://aistudio.google.com/apikey)
- Sign in with your Google account.
- Click **"Create API key"**.
- Copy the key somewhere safe (a notepad, NOT inside your code or Git).

**Option B — Groq (backup):**
- Go to [https://console.groq.com](https://console.groq.com)
- Sign up for free.
- Go to **API Keys** and create one.

Create a file called `.env` in the root of your project. Write this inside it:
```
GEMINI_API_KEY=paste_your_key_here
GROQ_API_KEY=paste_your_key_here
```

The `.gitignore` you just created already excludes `.env`, so this secret never gets accidentally committed. 

> ⚠️ **Watch out:** Never paste your API key directly into a `.py` file. Always read it from the environment. We'll set up the proper way to load it in a later phase.

---

### Step 8 — The Hardware Abstraction Layer idea (READ THIS CAREFULLY)

This is the most important concept in the whole project. Read it slowly.

**The problem:** You have no motors, no IMU, no camera, no Raspberry Pi. But you need to write and test robot code *now*. How?

**The solution:** Every single piece of robot code — perception, planner, controller, safety, modes — will NEVER talk to hardware directly. Instead, it will only ever call four simple functions:

- `set_motor_speeds(left, right, back)` — tell the motors what to do
- `read_imu()` — get the current tilt and acceleration
- `get_camera_frame()` — get the current image
- `read_battery()` — get the battery voltage

That's it. That is the **HAL interface** — four functions that everything goes through.

**The magic:** Right now, you will write **fake (simulated) versions** of these four functions. `get_camera_frame()` returns a pre-recorded image. `read_imu()` returns made-up numbers. `set_motor_speeds()` just prints what it would do. The rest of the robot code runs against these fakes and **has no idea it's not talking to real hardware**.

Later, when the Pi arrives, you write **real versions** of the same four functions — real PWM signals, real IMU reads. The robot code doesn't change at all. You just swap which drivers sit behind the HAL.

```
  Robot brain code
       │
       ▼
  [ HAL interface ]     ← the only thing robot code ever touches
       │
  ┌────┴────┐
  │         │
Sim       Real
drivers   drivers
(now)    (later)
```

> 💡 This is why `src/hal/` and `src/drivers/` are two separate folders. `hal/` contains the interface (the four functions as a definition). `drivers/` contains two sets of implementations: one fake set for simulation, one real set for the Pi.

---

## 4. Files and Folders to Create in This Phase

| What | Where |
|---|---|
| All the folders in the structure above | `The Wreckers/` root |
| `__init__.py` (empty) | Inside every `src/` subfolder |
| `.gitkeep` (empty) | Inside `config/`, `web/`, `tests/`, `logs/`, `docs/` |
| `.gitignore` | Root |
| `.env` | Root (with your API keys) |
| Move `index.html` → | `sim/index.html` |

---

## 5. Things to Watch Out For / Common Mistakes

| Mistake | How to avoid it |
|---|---|
| Using `pip install` instead of `uv add` | Always use `uv add` for this project. It updates `pyproject.toml` and the lockfile correctly. |
| Forgetting `__init__.py` in `src/` subfolders | Without it, Python can't import from that folder. Add an empty one to every `src/` subfolder. |
| Putting your API key in a `.py` file | Use `.env` only. It's already in `.gitignore`. |
| Committing the `.env` file | Make sure `.env` is in `.gitignore` BEFORE you do `git add .` |
| Skipping the HAL concept | Seriously, re-read Step 8. Every architectural decision later depends on it. |
| Moving `index.html` and breaking relative paths | Open `sim/index.html` in the browser after moving and check the track still renders. If assets are missing, they may need to move too. |

---

## 6. How You'll Know Phase 1 Is Successful ✅

You should be able to answer **yes** to all of these:

- [ ] `uv --version`, `git --version`, `python --version` all print version numbers in your terminal.
- [ ] VS Code is open on the `The Wreckers` folder and shows the full folder tree in the Explorer panel.
- [ ] The VS Code Python interpreter is set to the `.venv` one.
- [ ] You can see all the folders (`config/`, `src/`, `src/hal/`, etc.) in the Explorer.
- [ ] `sim/index.html` opens in your browser and shows the track. 🏁
- [ ] `git log` shows at least one commit: *"Phase 1: project skeleton"*.
- [ ] `.env` exists with your API key(s), and `.gitignore` contains `.env`.
- [ ] You can explain the HAL idea in one sentence to yourself.

---

## 🎯 Your Goal

When all the checkboxes above are ticked, say **"Phase 1 done"** and I'll give you Phase 2 — where we write the HAL interface and the first fake drivers, and run the very first unit test. 🚀

---

*Remember the three principles:*
1. **Safety before speed** — the kill switch is always first.
2. **No feature without a test** — if it isn't tested, it doesn't exist.
3. **Every run is logged** — so we can learn from every mistake.

