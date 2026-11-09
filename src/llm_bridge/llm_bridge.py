import json
import logging
import os
from dotenv import load_dotenv
from google import genai
from google.genai import types
from src.llm_bridge.actions import ACTIONS

load_dotenv()
log = logging.getLogger(__name__)

# BUG FIX: "gemini-3.5-flash-lite" does not exist — correct model is "gemini-2.0-flash"
MODEL = "gemini-2.0-flash"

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
    raw = ""   # define before try so except can reference it

    try:
        response = client.models.generate_content(
            model=MODEL,
            contents=user_text,
            config=types.GenerateContentConfig(
                system_instruction=_build_system_prompt(),
                temperature=0.1,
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
