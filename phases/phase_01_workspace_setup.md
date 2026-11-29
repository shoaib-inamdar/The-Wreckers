# 🏗️ Phase 1 — Workspace Setup & Project Foundation

> **Teaching Philosophy**: You will *build* this yourself. I describe every step, explain every concept, and celebrate every win. By the end of this phase you will have a clean project skeleton that every future phase lives inside. 🚀

> **The Rule**: Read the pseudocode carefully, understand it, then type or run the commands yourself. Do NOT blindly copy-paste without reading. Understanding is the whole point!

---

## 🗺️ Project Roadmap (All Phases at a Glance)

> This is a living roadmap. Phases may grow as the project evolves.

| Phase | Name | What You Build | Status |
|-------|------|----------------|--------|
| 1 | 🏗️ Workspace Setup | Tools, folder structure, Git, API keys, HAL concept | 🔄 In Progress |
| 2 | ⚙️ HAL & Fake Drivers | HardwareInterface ABC, SimDriver, first unit tests | ⏳ Planned |
| 3 | 🛡️ Safety Layer | Speed limits, watchdog, emergency stop, mode state machine | ⏳ Planned |
| 4 | 🧠 Perception | Camera frame processing, cone detection with OpenCV | ⏳ Planned |
| 5 | 🧭 Planner & Controller | Steering logic, 3-wheel kinematics, IMU tilt | ⏳ Planned |
| 6 | 🌐 FastAPI + WebSocket | Phone app server, Remote mode | ⏳ Planned |
| 7 | 🗣️ JARVIS Mode | Voice → LLM bridge → safe command list | ⏳ Planned |
| 8 | 🏎️ MuJoCo Simulation | Physics sim of sphere, body, wheels, ramps | ⏳ Planned |
| 9 | 🏁 Full Course Run | Autonomous Normal mode end-to-end in simulation | ⏳ Planned |
| 10 | 🥧 Raspberry Pi Port | Real drivers, pigpio, systemd, competition lock | ⏳ Planned |

---

## 🎯 Goal

By the end of this phase you will have:

- All the right tools installed and working: Python (via `uv`), Git, VS Code.
- A clean, well-organised project folder that every future phase builds inside.
- A clear mental picture of **why** each tool exists.
- The **Hardware Abstraction Layer (HAL)** idea understood — the single most important design concept in the whole project.
- Your existing **three.js browser simulator** (`index.html`) living in its proper home and opening in the browser.
- A free **Gemini or Groq API key** saved safely — ready for JARVIS mode later.
- The three core project principles memorised.

---

## 🤔 Why This Phase Matters

Think of this phase as building the foundation of a house. A messy project folder means you will waste hours later hunting for files. The wrong Python setup means your code won't run on the Raspberry Pi later. The HAL idea shapes the architecture of every file you will ever write in this project.

Getting this right once saves enormous pain later.

---

## 🧠 Four Concepts to Understand First

### 1. What Is `uv`?

`uv` is a fast tool that manages your project's Python version and its packages. Think of it as a smarter, faster replacement for `pip` + `venv` combined.

| Old way | The Wreckers way |
|---------|-----------------|
| `pip install package` | `uv add package` |
| `python script.py` | `uv run script.py` |
| `python -m venv .venv` | `uv init` (already done) |

`uv` creates an isolated `.venv` inside your project folder. This means packages you install here do not affect your system Python or any other project. It also writes everything to `pyproject.toml` so anyone else can reproduce your exact setup.

### 2. What Is Git?

Git saves a snapshot of your code at every stage. The command `git commit` is like pressing Save on a video game — if something breaks badly, you go back to the last save. The command `git log` shows your history of saves.

Rule: **after every phase works, make a commit.**

### 3. What Is the Hardware Abstraction Layer (HAL)?

This is the most important concept in the whole project. Read it slowly.

**The problem:** You have no motors, no IMU, no camera, no Raspberry Pi — but you need to write and test robot code *now*. How?

**The solution:** Every single piece of robot code — perception, planner, controller, safety, modes — will **never** talk to hardware directly. Instead, it only ever calls these four simple functions:

```
set_motor_speeds(left, right, back)   → tell the motors what to do
read_imu()                            → get the current tilt and acceleration
get_camera_frame()                    → get the current image
shutdown()                            → safely stop everything
```

That is the **HAL interface** — four functions that everything goes through.

**The magic:**  
Right now you will write **fake (simulated) versions** of these four functions. The rest of the robot code runs against the fakes and **has no idea it is not talking to real hardware**. Later, when the Pi arrives, you write **real versions** of the same four functions. The robot code does not change at all — you just swap which drivers sit behind the HAL.

```
  Robot brain code
       │
       ▼
  [ HAL interface ]     ← the only thing robot code ever touches
       │
  ┌────┴────┐
  │         │
 Sim      Real
drivers  drivers
(now)   (later)
```

### 4. What Are the Three Project Principles?

Memorise these — they guide every decision from here on:

1. **Safety before speed** — the hardware kill switch works first, in every mode.
2. **No feature without a test** — if it is not tested, it does not exist.
3. **Every run is logged** — so we can learn from every mistake.

---

## 🪜 Step-by-Step Instructions

---

### Step 1 — Check your tools are installed

Open a terminal (PowerShell). Check these one by one:

```
python --version      ← should print Python 3.11 or newer (you have 3.13 ✅)
uv --version          ← should print a version number
git --version         ← should print a version number
code --version        ← should print a VS Code version
```

**If `uv` is missing:**  
Go to https://docs.astral.sh/uv/ and follow the Windows install (one `winget` command).

**If `git` is missing:**  
Download from https://git-scm.com.

**If VS Code is missing:**  
Download from https://code.visualstudio.com.

> ⚠️ From now on, always use `uv add` to install packages — not bare `pip install`. `pip install` skips `pyproject.toml` and breaks your reproducible environment.

---

### Step 2 — Open your project in VS Code

1. In VS Code → **File → Open Folder** → open `The-Wreckers`.
2. Open the Extensions panel (Ctrl+Shift+X). Install: **Python** and **Pylance**.
3. In the bottom-left corner of VS Code, click the Python interpreter selector. Choose the interpreter that ends in `.venv\Scripts\python.exe`.

> This tells VS Code to use your project's isolated Python, not your system one.

---

### Step 3 — Create the project folder structure

This is the most important step of this phase. You are creating a set of folders that represent the **whole robot's brain** — empty now, but their names and layout express the architecture.

Here is the exact structure to create:

```
The-Wreckers/
├── README.md               ← already exists
├── pyproject.toml          ← already exists
├── .env                    ← already exists (fill in keys in Step 5)
├── .gitignore              ← already exists
├── phases/                 ← already exists (you are reading this file from here)
│
├── config/                 ← one settings file will live here later
│   └── .gitkeep
│
├── src/                    ← all robot Python code lives here
│   ├── perception/         ← camera, cone detection, pendulum watching
│   │   └── __init__.py
│   ├── planner/            ← decides where to go and how fast
│   │   └── __init__.py
│   ├── controller/         ← turns "go forward" into 3 wheel speeds
│   │   └── __init__.py
│   ├── safety/             ← limits, watchdog, emergency stop
│   │   └── __init__.py
│   ├── hal/                ← Hardware Abstraction Layer interface
│   │   └── __init__.py
│   ├── drivers/            ← SimDriver now, RealDriver later
│   │   └── __init__.py
│   ├── modes/              ← Normal, JARVIS, Remote, Test
│   │   └── __init__.py
│   ├── api/                ← FastAPI server + WebSocket handler
│   │   └── __init__.py
│   └── llm_bridge/         ← talks to Gemini/Groq, validates reply
│       └── __init__.py
│
├── web/                    ← the phone app (HTML + JS)
│   └── .gitkeep
├── sim/                    ← move index.html here
│   └── index.html          ← your existing three.js track simulator
├── tests/                  ← unit tests (one file per module)
│   └── .gitkeep
├── logs/                   ← run logs (never commit these)
│   └── .gitkeep
└── docs/                   ← engineering notes and diagrams
    └── .gitkeep
```

**Run this in PowerShell** (inside `The-Wreckers` folder):

```
PSEUDOCODE for folder creation — read it, understand it, then run:
(This one is a shell script, not Python — but the idea is the same:
 loop over a list of paths, create each one, add a placeholder file)

--- CREATE src/ SUBFOLDERS ---
For each folder in:
    src\perception, src\planner, src\controller, src\safety,
    src\hal, src\drivers, src\modes, src\api, src\llm_bridge

    Create the directory (if it doesn't exist)
    Create an empty __init__.py inside it

--- CREATE OTHER FOLDERS ---
For each folder in:
    config, web, tests, logs, docs

    Create the directory (if it doesn't exist)
    Create an empty .gitkeep inside it
```

The actual PowerShell commands to run:

```powershell
$src = "src\perception","src\planner","src\controller","src\safety",
       "src\hal","src\drivers","src\modes","src\api","src\llm_bridge"
foreach ($d in $src) {
    New-Item -ItemType Directory -Force $d | Out-Null
    New-Item -ItemType File -Force "$d\__init__.py" | Out-Null
}
foreach ($d in "config","web","tests","logs","docs") {
    New-Item -ItemType Directory -Force $d | Out-Null
    New-Item -ItemType File -Force "$d\.gitkeep" | Out-Null
}
Write-Host "Done! ✅"
```

> ⚠️ **Watch out:** Do NOT put any code in these files yet. They are placeholders only. The goal is the structure, not the content.

> 💡 **Why `__init__.py`?** It tells Python "this folder is a package I can import from." Without it, `from src.hal.interface import HardwareInterface` would fail.

> 💡 **Why `.gitkeep`?** Git ignores empty folders. A `.gitkeep` (empty file) holds the folder's place in Git history.

---

### Step 4 — Move the simulator into its home

Your `index.html` (the three.js browser simulator) is already inside `sim/`. Good.

If it is still in the root, move it to `sim/` now.

Then **double-click `sim/index.html`** — it should open in your browser and show the IIT Bombay Techfest track. 🏁

> 🔍 **What you should see:** A view of the track — cones, ramps, the see-saw, and the pendulum area. This is your ground truth. Everything the robot does in simulation will be tested against this. Take a moment to study it.

---

### Step 5 — Fill in your API key

Open `.env` in VS Code. It currently says `paste_your_key_here`. Replace it with a real key.

**Option A — Gemini (recommended, free):**

```
PSEUDOCODE for getting a Gemini API key:

1. Go to: https://aistudio.google.com/apikey
2. Sign in with your Google account
3. Click "Create API key"
4. Copy the key (starts with "AIza...")
5. Paste it into .env:
   GEMINI_API_KEY=AIzaYourActualKeyHere
```

**Option B — Groq (backup, also free):**

```
PSEUDOCODE for getting a Groq API key:

1. Go to: https://console.groq.com
2. Sign up for free
3. Go to "API Keys" → "Create API key"
4. Paste it into .env:
   GROQ_API_KEY=gsk_YourActualKeyHere
```

> ⚠️ **CRITICAL:** Run `git status` right now. `.env` should appear under "Untracked files" (meaning Git is ignoring it because of `.gitignore`). If you ever see `.env` under "Changes to be committed" — STOP. Do not commit it. Your API key would go public.

---

### Step 6 — Initialise Git and make your first commit

```
PSEUDOCODE for first Git commit:

1. Tell Git who you are (first time only):
       git config --global user.name "Your Name"
       git config --global user.email "your@email.com"

2. Initialise the repository (if not done already):
       git init

3. Stage everything:
       git add .

4. Verify .env is NOT staged:
       git status
       ← look for .env — it must NOT be listed under "Changes to be committed"

5. If .env is not staged, commit:
       git commit -m "Phase 1: project skeleton"

6. Celebrate 🎉
```

> ⚠️ **Watch out:** If `git init` says "Reinitialized existing Git repository" that is fine — it means Git was already set up. Just proceed with `git add` and `git commit`.

---

### Step 7 — Write a one-line README

Open `README.md`. It was empty before but your mentor already added a description. Open it in VS Code and read it. Then add one personal line at the top — something like who your team is and when the competition is. Make it yours.

---

## 📁 Files Created in This Phase

| File | What It Contains |
|------|-----------------|
| `src/*/____init__.py` | Empty — marks each folder as a Python package |
| `config/.gitkeep` | Empty — holds the folder in Git |
| `web/.gitkeep` | Empty — holds the folder in Git |
| `tests/.gitkeep` | Empty — holds the folder in Git |
| `logs/.gitkeep` | Empty — holds the folder in Git |
| `docs/.gitkeep` | Empty — holds the folder in Git |
| `.env` | Your real API key (NEVER commit this!) |
| `README.md` | Updated project description |

---

## ⚠️ Common Mistakes to Watch Out For

| Mistake | Why It's Bad | How to Avoid It |
|---------|-------------|-----------------|
| Using `pip install` instead of `uv add` | Skips `pyproject.toml`, breaks reproducibility | Always use `uv add package-name` |
| Forgetting `__init__.py` in `src/` subfolders | Python can't import from that folder | Add an empty one to every `src/` subfolder |
| Putting your API key directly in a `.py` file | Key leaks to GitHub | Use `.env` only |
| Committing `.env` | Your key goes public — you may get charged | Check `git status` before every `git commit` |
| Skipping the HAL concept | Every architecture decision later depends on it | Re-read Step 3 from the concepts section |

---

## ✅ Phase 1 Success Checklist

You are done when you can check **ALL** of these:

- [ ] 🟢 `uv --version`, `git --version`, `python --version` all print versions
- [ ] 🟢 VS Code is open on `The-Wreckers` with `.venv` Python selected
- [ ] 🟢 All folders from the structure above exist in the VS Code Explorer panel
- [ ] 🟢 `sim/index.html` opens in the browser and shows the track
- [ ] 🟢 `.env` has your real API key — not `paste_your_key_here`
- [ ] 🟢 `git status` shows `.env` is NOT tracked
- [ ] 🟢 `git log` shows at least one commit: *"Phase 1: project skeleton"*
- [ ] 🟢 You can explain the HAL idea in one sentence to yourself

---

## 🎊 Phase 1 Celebration

You just created the skeleton of a real robotics project. Every serious software project — from satellites to game engines — starts with exactly this: clean structure, controlled environment, version control, and a clear architecture idea.

You are not writing "beginner code." You are building a system. That mindset difference matters. 🏆

---

## 🎉 When You Are Done

Say **"Phase 1 done"** and I'll give you **Phase 2 — The HAL Interface & Fake Drivers** ⚡

In Phase 2 you will:
- Write the `HardwareInterface` abstract base class
- Write `SimDriver` — fake motors, fake IMU, fake camera
- Run your **first passing unit test**

This is where the robot brain first comes to life — in simulation, on your laptop, with no hardware needed. 🤖

---

*Phase 1 — last updated: Phase 1*
