import pytest
from unittest.mock import patch, MagicMock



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



def test_execute_drive_forward():
    from src.llm_bridge.actions import execute_action
    result = execute_action("drive_forward", {"speed": 0.3})
    assert "forward" in result.lower()
    assert "30%" in result



def test_execute_unknown_action():
    from src.llm_bridge.actions import execute_action
    result = execute_action("launch_missiles", {})
    assert "don't know" in result.lower()



def test_execute_drive_clamps_speed():
    from src.llm_bridge.actions import execute_action
    # speed=5.0 should be clamped to 0.6 (60%)
    result = execute_action("drive_forward", {"speed": 5.0})
    assert "60%" in result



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



def test_ask_jarvis_handles_bad_json():
    from src.llm_bridge.llm_bridge import ask_jarvis

    mock_response = MagicMock()
    mock_response.text = "oops I forgot the JSON format"

    with patch("src.llm_bridge.llm_bridge._get_client") as mock_client:
        mock_client.return_value.models.generate_content.return_value = mock_response
        result = ask_jarvis("random command")

    assert result["action"] == "stop"
    assert "spoken" in result

