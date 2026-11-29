# 🧠 Phase 7 — JARVIS LLM Bridge (Voice + Gemini Flash)

> **Stop after this phase and tell me "Phase 7 done!" when finished!**

---

## 🎯 Goal

Give the robot a **voice and a brain** using Gemini Flash — for free.

By the end of this phase:
- Phone mic → speech-to-text (browser Web Speech API, no install needed)
- Text command → **Gemini Flash** decides what to do (free tier)
- Gemini response → validated against a **safe actions whitelist** (LLM never controls motors directly)
- Action executed → robot moves
- Robot speaks back (browser TTS)
- `COMPETITION_LOCK = True` **completely disables** JARVIS mode

---

## 🤔 What Changes?

| Phase 6 | Phase 7 |
|---|---|
| You drag a joystick | You say "go forward slowly" |
| You pick the action | Gemini picks the action from your words |
| No voice I/O | Phone mic → speech → reply → TTS |
| Controller called directly | LLM → validated action → Controller |

The LLM **never** directly sets motor speeds. It only picks from a list of named, pre-coded actions. Even if Gemini goes rogue, the worst it can do is pick `"stop"`.

---

## 🏗️ Architecture After Phase 7

```
Phone mic
    │  (browser Web Speech API)
    ▼
"go forward slowly"
    │
    ▼
WS /ws/jarvis  (new endpoint in server.py)
    │
    ▼
src/llm_bridge/llm_bridge.py
    │  builds prompt with allowed-actions list
    │  calls Gemini Flash API
    │  parses JSON response: {"action": "drive_forward", "speed": 0.3}
    │  validates action is in whitelist
    ▼
src/llm_bridge/actions.py
    │  ACTIONS registry — maps action names to Controller calls
    ▼
Controller.drive() / safety.emergency_stop() / mode_fsm.request_mode()
    │
    ▼
SafetyLayer → SimDriver / RealDriver
    │
    ▼
WS reply: {"spoken": "Moving forward at 30% speed."}
    │
    ▼
Phone TTS speaks the reply aloud
```

---

## 🛠️ New Files This Phase

```
The-Wreckers/
├── src/
│   └── llm_bridge/
│       ├── __init__.py        ← empty
│       ├── llm_bridge.py      ← Gemini Flash call + JSON parsing
│       └── actions.py         ← safe actions whitelist + registry
└── tests/
    └── test_llm_bridge.py     ← 5 tests (no real API calls)
```

**Modified files:**
- `src/api/server.py` — add `/ws/jarvis` endpoint
- `web/index.html` — add mic button + TTS

---

## 🪜 Step-by-Step Instructions

---

### Step 1 — Install Dependencies

```bash
uv add google-genai python-dotenv
```

- `google-genai` — official Gemini Python SDK (free tier, no credit card)
- `python-dotenv` — loads `GEMINI_API_KEY` from `.env` file

Get your free API key: **https://aistudio.google.com/app/apikey**  
Create `.env` in the project root:
```
GEMINI_API_KEY=your_key_here
```

Add `.env` to `.gitignore` immediately:
```bash
echo ".env" >> .gitignore
```

Verify SDK works:
```bash
uv run python -c "from google import genai; print('Gemini SDK ready')"
```

---

### Step 2 — Create `src/llm_bridge/__init__.py`

Empty file.

---

### Step 3 — Create `src/llm_bridge/actions.py`

This is the **safety wall** between the LLM and the motors. The LLM can only pick from this list.

```python
from dataclasses import dataclass
from typing import Callable


@dataclass
class Action:
    name: str                   # e.g. "drive_forward"
    description: str            # English — Gemini reads this to know when to use it
    func: Callable[..., str]    # the function to call
    params: list[str]           # parameter names the LLM must supply


# ── Action registry ────────────────────────────────────────────────────────────
# Populated by build_action_registry() — called once at server startup.
ACTIONS: dict[str, Action] = {}


def build_action_registry(controller, safety, mode_fsm) -> None:
    """
    Register all allowed JARVIS actions.
    Call this once after the hardware stack is ready.
    """
    global ACTIONS

    def _drive_forward(speed: float = 0.4) -> str:
        speed = max(0.0, min(0.6, float(speed)))   # cap at 60% in JARVIS mode
        controller.drive(vy=speed, steer=0.0, jarvis_mode=True)
        return f"Moving forward at {int(speed * 100)}% speed."

    def _drive_backward(speed: float = 0.3) -> str:
        speed = max(0.0, min(0.6, float(speed)))
        controller.drive(vy=-speed, steer=0.0, jarvis_mode=True)
        return f"Moving backward at {int(speed * 100)}% speed."

    def _turn_left(speed: float = 0.4) -> str:
        speed = max(0.0, min(0.6, float(speed)))
        controller.drive(vy=0.0, steer=-speed, jarvis_mode=True)
        return f"Turning left at {int(speed * 100)}%."

    def _turn_right(speed: float = 0.4) -> str:
        speed = max(0.0, min(0.6, float(speed)))
        controller.drive(vy=0.0, steer=speed, jarvis_mode=True)
        return f"Turning right at {int(speed * 100)}%."

    def _stop() -> str:
        safety.emergency_stop()
        safety.reset()
        return "Stopped. All motors off."

    def _set_mode(mode_name: str = "NORMAL") -> str:
        from src.modes.mode_enum import Mode
        try:
            target = Mode[mode_name.upper()]
        except KeyError:
            return f"Unknown mode '{mode_name}'."
        ok = mode_fsm.request_mode(target)
        return f"Mode set to {target.name}." if ok else f"Cannot switch to {target.name} right now."

    ACTIONS = {
        "drive_forward":  Action("drive_forward",  "Drive the robot forward. Optional: speed 0.1–0.6.", _drive_forward, ["speed"]),
        "drive_backward": Action("drive_backward", "Drive the robot backward. Optional: speed 0.1–0.6.", _drive_backward, ["speed"]),
        "turn_left":      Action("turn_left",      "Rotate the robot left (counter-clockwise). Optional: speed.", _turn_left, ["speed"]),
        "turn_right":     Action("turn_right",     "Rotate the robot right (clockwise). Optional: speed.", _turn_right, ["speed"]),
        "stop":           Action("stop",           "Stop all motors immediately. Use for any stop/halt/freeze request.", _stop, []),
        "set_mode":       Action("set_mode",       "Change operating mode. mode_name: NORMAL, SAFE_PARK, TEST.", _set_mode, ["mode_name"]),
    }


def execute_action(action_name: str, params: dict) -> str:
    """
    Look up and call an action by name.
    Returns a plain-English result string (spoken by TTS).
    """
    action = ACTIONS.get(action_name)
    if action is None:
        return f"I don't know how to do '{action_name}'."
    try:
        # Only pass params that the action declares
        safe_params = {k: v for k, v in params.items() if k in action.params}
        return action.func(**safe_params)
    except Exception as exc:
        return f"Action failed: {exc}"
```

---

### Step 4 — Create `src/llm_bridge/llm_bridge.py`

```python
import json
import logging
import os
from dotenv import load_dotenv
from google import genai
from google.genai import types
from src.llm_bridge.actions import ACTIONS

load_dotenv()
log = logging.getLogger(__name__)

# Gemini model — free tier, fast
MODEL = "gemini-2.0-flash"

# Lazy client — created once on first call
_client: genai.Client | None = None


def _get_client() -> genai.Client:
    global _client
    if _client is None:
        api_key = os.getenv("GEMINI_API_KEY")
        if not api_key:
            raise EnvironmentError("GEMINI_API_KEY not set. Add it to .env")
        _client = genai.Client(api_key=api_key)
    return _client


def _build_system_prompt() -> str:
    """
    Build the system prompt that tells Gemini what it can do.
    Regenerated on each call so it always reflects current ACTIONS.
    """
    action_lines = "\n".join(
        f'  - "{a.name}": {a.description}  params={a.params}'
        for a in ACTIONS.values()
    )
    return f"""You are JARVIS, the AI controller of an autonomous spherical robot called Wrecking Ball.

Your ONLY job is to convert the user's voice command into ONE action from this list:

{action_lines}

RULES:
1. Reply with ONLY valid JSON — no markdown, no explanation, no extra text.
2. Format: {{"action": "<name>", "params": {{<key>: <value>}}, "spoken": "<friendly reply>"}}
3. If the command is unclear, use "stop" and explain in "spoken".
4. Never invent action names not in the list above.
5. "spoken" must be short (1 sentence) — it will be read aloud by text-to-speech.

Example:
User: "go forward slowly"
Reply: {{"action": "drive_forward", "params": {{"speed": 0.2}}, "spoken": "Moving forward slowly."}}
"""


def ask_jarvis(user_text: str) -> dict:
    """
    Send a voice command to Gemini Flash and get back an action dict.

    Returns:
        {
          "action":  str,   # name of the action to execute
          "params":  dict,  # parameters for the action
          "spoken":  str,   # text to speak aloud to the user
        }

    On any error, returns {"action": "stop", "params": {}, "spoken": "<error message>"}
    """
    client = _get_client()

    try:
        response = client.models.generate_content(
            model=MODEL,
            contents=user_text,
            config=types.GenerateContentConfig(
                system_instruction=_build_system_prompt(),
                temperature=0.1,          # low temp = more deterministic
                max_output_tokens=200,
            ),
        )

        raw = response.text.strip()
        log.debug("[JARVIS] Raw LLM response: %s", raw)

        # Strip markdown code fences if Gemini adds them
        if raw.startswith("```"):
            raw = raw.split("```")[1]
            if raw.startswith("json"):
                raw = raw[4:]

        result = json.loads(raw)

        # Validate required keys
        if "action" not in result:
            raise ValueError("Missing 'action' key in response")
        if result["action"] not in ACTIONS:
            raise ValueError(f"Unknown action '{result['action']}'")

        result.setdefault("params", {})
        result.setdefault("spoken", "Done.")
        return result

    except json.JSONDecodeError as exc:
        log.error("[JARVIS] JSON parse error: %s | raw=%s", exc, raw)
        return {"action": "stop", "params": {}, "spoken": "Sorry, I didn't understand that. Stopping for safety."}
    except Exception as exc:
        log.error("[JARVIS] Error: %s", exc)
        return {"action": "stop", "params": {}, "spoken": f"Error: {exc}. Stopping for safety."}
```

---

### Step 5 — Add `/ws/jarvis` to `src/api/server.py`

Add these imports at the top (after existing imports):
```python
from src.llm_bridge.actions import build_action_registry, execute_action
from src.llm_bridge.llm_bridge import ask_jarvis
```

After `_controller = Controller(_hal, _safety)`, add:
```python
# Build the JARVIS action registry (binds actions to the live hardware stack)
build_action_registry(_controller, _safety, _mode_fsm)
```

Add this new endpoint at the bottom (before `def start()`):
```python
@app.websocket("/ws/jarvis")
async def ws_jarvis(websocket: WebSocket):
    """
    Voice command pipeline:
    Phone sends: {"text": "go forward slowly"}
    Server replies: {"spoken": "Moving forward at 20% speed.", "action": "drive_forward"}
    """
    import json as _json
    from fastapi import WebSocketDisconnect

    if COMPETITION_LOCK:
        await websocket.accept()
        await websocket.send_text(_json.dumps({"error": "Competition lock active"}))
        await websocket.close()
        return

    await websocket.accept()
    try:
        while True:
            raw = await websocket.receive_text()
            data = _json.loads(raw)
            user_text = data.get("text", "").strip()

            if not user_text:
                continue

            # Ask Gemini what to do
            decision = ask_jarvis(user_text)

            # Execute the chosen action
            spoken = execute_action(decision["action"], decision.get("params", {}))

            # Override spoken with the action's real output (more accurate than LLM guess)
            decision["spoken"] = spoken

            await websocket.send_text(_json.dumps(decision))

    except WebSocketDisconnect:
        _safety.emergency_stop()
    except Exception as exc:
        logging.error("[WS-JARVIS] %s", exc)
        _safety.emergency_stop()
```

---

### Step 6 — Add Mic Button + TTS to `web/index.html`

Add this HTML **inside `#right-panel`**, after the `#stop-btn`:
```html
<button id="mic-btn" title="Hold to speak">
  🎤 SPEAK
</button>
<div id="transcript-label" style="font-size:0.7rem;color:#9ca3af;text-align:center;max-width:120px;">
  Say a command…
</div>
```

Add this CSS in `<style>`:
```css
#mic-btn {
  width: 100px;
  height: 50px;
  border-radius: 10px;
  background: #1d4ed8;
  border: 2px solid #3b82f6;
  color: #fff;
  font-size: 0.95rem;
  cursor: pointer;
  -webkit-tap-highlight-color: transparent;
}
#mic-btn.listening {
  background: #7c3aed;
  border-color: #a78bfa;
  animation: pulse 0.8s infinite;
}
@keyframes pulse {
  0%, 100% { opacity: 1; }
  50%       { opacity: 0.6; }
}
```

Add this JavaScript (in the `<script>` block, after the joystick code):
```javascript
// ── JARVIS WebSocket ───────────────────────────────────────────────────────
let jarvisWs = null;

function connectJarvis() {
  jarvisWs = new WebSocket(`ws://${WS_HOST}/ws/jarvis`);
  jarvisWs.onclose = () => setTimeout(connectJarvis, 2000);
  jarvisWs.onerror = () => jarvisWs.close();

  jarvisWs.onmessage = (ev) => {
    const data = JSON.parse(ev.data);
    // Speak the reply aloud
    if (data.spoken) {
      const utt = new SpeechSynthesisUtterance(data.spoken);
      utt.rate = 1.1;
      speechSynthesis.speak(utt);
    }
    document.getElementById("transcript-label").textContent =
      data.spoken || "Done.";
  };
}

// ── Mic button — Web Speech API ───────────────────────────────────────────
const micBtn         = document.getElementById("mic-btn");
const transcriptLabel = document.getElementById("transcript-label");

const SpeechRecognition = window.SpeechRecognition || window.webkitSpeechRecognition;

if (SpeechRecognition) {
  const recognition = new SpeechRecognition();
  recognition.lang = "en-US";
  recognition.interimResults = false;
  recognition.maxAlternatives = 1;

  micBtn.addEventListener("click", () => {
    recognition.start();
    micBtn.classList.add("listening");
    transcriptLabel.textContent = "Listening…";
  });

  recognition.onresult = (event) => {
    const text = event.results[0][0].transcript;
    transcriptLabel.textContent = `"${text}"`;
    micBtn.classList.remove("listening");

    // Send to JARVIS
    if (jarvisWs && jarvisWs.readyState === WebSocket.OPEN) {
      jarvisWs.send(JSON.stringify({ text }));
    }
  };

  recognition.onerror = (e) => {
    micBtn.classList.remove("listening");
    transcriptLabel.textContent = "Mic error: " + e.error;
  };

  recognition.onend = () => micBtn.classList.remove("listening");

} else {
  micBtn.textContent = "🎤 N/A";
  micBtn.disabled = true;
  transcriptLabel.textContent = "Speech API not supported in this browser";
}

connectJarvis();
```

---

### Step 7 — Create `tests/test_llm_bridge.py`

```python
import pytest
from unittest.mock import patch, MagicMock


# ── Setup a fake hardware stack for tests ─────────────────────────────────────
@pytest.fixture(autouse=True)
def fake_registry():
    """Build the action registry with mock controller/safety/fsm."""
    from src.llm_bridge.actions import build_action_registry, ACTIONS
    mock_ctrl   = MagicMock()
    mock_safety = MagicMock()
    mock_fsm    = MagicMock()
    build_action_registry(mock_ctrl, mock_safety, mock_fsm)
    yield
    ACTIONS.clear()


# ── 1. execute_action happy path ───────────────────────────────────────────────
def test_execute_drive_forward():
    from src.llm_bridge.actions import execute_action
    result = execute_action("drive_forward", {"speed": 0.3})
    assert "forward" in result.lower()
    assert "30%" in result


# ── 2. execute_action unknown action ──────────────────────────────────────────
def test_execute_unknown_action():
    from src.llm_bridge.actions import execute_action
    result = execute_action("launch_missiles", {})
    assert "don't know" in result.lower()


# ── 3. execute_action clamps speed ────────────────────────────────────────────
def test_execute_drive_clamps_speed():
    from src.llm_bridge.actions import execute_action
    # speed=5.0 should be clamped to 0.6 (60%)
    result = execute_action("drive_forward", {"speed": 5.0})
    assert "60%" in result


# ── 4. ask_jarvis parses valid JSON ───────────────────────────────────────────
def test_ask_jarvis_parses_response():
    from src.llm_bridge.llm_bridge import ask_jarvis
    fake_json = '{"action": "drive_forward", "params": {"speed": 0.2}, "spoken": "Moving forward."}'

    mock_response = MagicMock()
    mock_response.text = fake_json

    with patch("src.llm_bridge.llm_bridge._get_client") as mock_client:
        mock_client.return_value.models.generate_content.return_value = mock_response
        result = ask_jarvis("go forward slowly")

    assert result["action"] == "drive_forward"
    assert result["params"]["speed"] == pytest.approx(0.2)
    assert result["spoken"] == "Moving forward."


# ── 5. ask_jarvis handles bad JSON gracefully ─────────────────────────────────
def test_ask_jarvis_handles_bad_json():
    from src.llm_bridge.llm_bridge import ask_jarvis

    mock_response = MagicMock()
    mock_response.text = "oops I forgot the JSON format"

    with patch("src.llm_bridge.llm_bridge._get_client") as mock_client:
        mock_client.return_value.models.generate_content.return_value = mock_response
        result = ask_jarvis("random command")

    assert result["action"] == "stop"
    assert "spoken" in result
```

Run tests:
```bash
uv run pytest tests/test_llm_bridge.py -v
```

---

## 📁 Files Changed

| File | Action |
|------|--------|
| `src/llm_bridge/__init__.py` | CREATE — empty |
| `src/llm_bridge/actions.py` | CREATE — safe actions whitelist + registry |
| `src/llm_bridge/llm_bridge.py` | CREATE — Gemini Flash call + JSON parsing |
| `src/api/server.py` | EDIT — add `/ws/jarvis` endpoint + `build_action_registry()` call |
| `web/index.html` | EDIT — add mic button, TTS, JARVIS WebSocket |
| `tests/test_llm_bridge.py` | CREATE — 5 tests, no real API calls |
| `.env` | CREATE — `GEMINI_API_KEY=...` |
| `.gitignore` | EDIT — add `.env` |

---

## ⚠️ Common Mistakes

| Mistake | Fix |
|---------|-----|
| `EnvironmentError: GEMINI_API_KEY not set` | Create `.env` with `GEMINI_API_KEY=your_key` and restart server |
| Mic button does nothing | Only works over HTTPS or on `localhost`. On LAN use `http://` — Chrome blocks mic on plain http for non-localhost. Use Firefox or enable Chrome flag `chrome://flags/#unsafely-treat-insecure-origin-as-secure` |
| Gemini returns markdown fences | The code already strips them — but if it still fails, print `response.text` and check the format |
| `build_action_registry` import error | Make sure you added the import AND the call in `server.py` |
| Tests fail with `GEMINI_API_KEY` error | Tests mock `_get_client()` — they never need a real key |
| Speech recognition says "not supported" | Use Chrome or Edge — Firefox has limited support |

---

## ✅ Success Checklist

- [ ] `uv add google-genai python-dotenv` succeeds
- [ ] `.env` file created with your API key
- [ ] `.env` added to `.gitignore`
- [ ] `src/llm_bridge/__init__.py` created (empty)
- [ ] `src/llm_bridge/actions.py` created — 6 actions in `ACTIONS` dict
- [ ] `src/llm_bridge/llm_bridge.py` created — `ask_jarvis()` works
- [ ] `src/api/server.py` updated — `/ws/jarvis` endpoint added
- [ ] `web/index.html` updated — mic button + TTS present
- [ ] `uv run pytest tests/test_llm_bridge.py -v` → 5 tests pass (no API key needed)
- [ ] Server starts with no errors: `uv run python -m src.api.server`
- [ ] Say "stop" into mic → robot stops + phone speaks "Stopped. All motors off."

---

## 🎉 Phase 7 Complete!

Your robot now **understands English!** 🎙️🤖

You said "go forward slowly" → Gemini translated it → robot moved. That's a real AI-controlled robot.

---

## 👀 Next Up — Phase 8: MPU-6050 Real IMU Integration

In Phase 8, we wire up the **MPU-6050 gyroscope/accelerometer** you have:
- `smbus2` + `mpu6050` Python library → real roll/pitch/yaw readings
- Replace `SimDriver.read_imu()` stub with real sensor data
- Calibration routine (zero offset on flat ground)
- Tilt-compensation loop updates `SafetyLayer` with live data
- If tilt > 45° → emergency stop fires for real

