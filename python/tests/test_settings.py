"""Offline: the ini loader and its schema, on the real shipped files."""
from __future__ import annotations

import shutil
from pathlib import Path

import pytest
from pydantic import ValidationError

from gpt_pet.settings import (
    CONFIG_DIR_ENV,
    PROFILE_ENV,
    StdioMcpSettings,
    StreamableHttpMcpSettings,
    default_config_dir,
    load_settings,
    local_override_path,
    save_local_overrides,
)

EXPECTED_TOOLS = [
    "get_current_view",
    "set_nav_goal",
    "get_nav_status",
    "cancel_nav",
    "list_destinations",
    "get_map",
    "do_move",
    "do_rotate",
    "do_look",
]


def test_sim_profile_loads() -> None:
    settings = load_settings("sim")
    assert settings.profile.name == "sim"
    assert isinstance(settings.mcp, StreamableHttpMcpSettings)
    assert str(settings.mcp.url) == "http://localhost:8000/mcp"
    assert settings.mcp.tool_filter == EXPECTED_TOOLS
    assert settings.mcp.read_timeout_s == 300
    assert settings.model.goal_setter.startswith("gemini-")
    assert settings.brain.max_goal_attempts == 4  # room for explore_ticks = 3
    assert settings.brain.failed_guard is True and settings.brain.failure_guidance is True  # fixes study, 2026-10-03
    assert settings.s1.unstuck_rule is True and settings.s1.explore_ticks == 3
    assert settings.brain.max_llm_calls_per_tick == 40
    assert settings.brain.goal_delay_s == 60
    assert settings.brain.tick_delay_s == 0
    assert settings.brain.max_goals_per_run == 10
    assert settings.tool_limits["get_nav_status"] == 1  # the brain waits out drives, not the model
    assert settings.tool_limits["do_rotate"] == 2
    assert settings.tool_limits["do_look"] == 3  # the camera tilt (up 27 degrees or straight), 2026-10-06
    assert set(settings.tool_limits) <= set(EXPECTED_TOOLS)
    assert settings.nav.poll_interval_s == 0.5
    assert settings.nav.max_wait_s == 120
    assert settings.s1.enabled is True and settings.s1.model == "nimble"
    assert str(settings.s1.base_url) == "http://127.0.0.1:11434/"
    assert settings.s1.min_confidence == 0.75 and settings.s1.timeout_s == 30
    assert settings.features.free_camera is True
    assert settings.features.attention is True  # the portal shows the robot's attention (2026-10-06)


def test_real_profile_defines_the_same_tool_contract() -> None:
    settings = load_settings("real")
    assert settings.profile.name == "real"
    assert isinstance(settings.mcp, StreamableHttpMcpSettings)
    assert settings.mcp.url.host == "pj-ubuntu.local"
    assert settings.mcp.tool_filter == load_settings("sim").mcp.tool_filter
    assert settings.nav == load_settings("sim").nav
    assert settings.s1.enabled is False  # System 1 stays off until tried on the robot
    assert settings.features.free_camera is False  # no free camera on the real robot
    assert settings.features.attention is True  # gpt-pet-mcp serves the attention tools (2026-11-26)


def test_stdio_transport_parses_command_line(tmp_path: Path) -> None:
    (tmp_path / "sim.ini").write_text(
        "[profile]\nname = sim\n"
        "[mcp]\ntransport = stdio\ncommand = uv\n"
        "args = run python/ai2thor_mcp/main.py --scene FloorPlan_Train1_3\n"
        "cwd = /tmp/ai2thor-mcp\ntimeout_s = 120\ntool_filter = get_current_view, do_move\n",
        encoding="utf-8",
    )
    settings = load_settings("sim", config_dir=tmp_path)
    assert isinstance(settings.mcp, StdioMcpSettings)
    assert settings.mcp.args == ["run", "python/ai2thor_mcp/main.py", "--scene", "FloorPlan_Train1_3"]
    assert settings.mcp.cwd == Path("/tmp/ai2thor-mcp")
    assert settings.mcp.timeout_s == 120
    assert settings.mcp.tool_filter == ["get_current_view", "do_move"]
    # Sections with defaults may be omitted entirely.
    assert settings.model.executor.startswith("gemini-")
    assert settings.brain.goal_history_limit == 10


def test_unknown_key_is_rejected(tmp_path: Path) -> None:
    (tmp_path / "sim.ini").write_text(
        "[profile]\nname = sim\n[mcp]\ntransport = streamable_http\nurl = http://localhost:8000/mcp\nbogus = 1\n",
        encoding="utf-8",
    )
    with pytest.raises(ValidationError, match="bogus"):
        load_settings("sim", config_dir=tmp_path)


def test_unknown_transport_is_rejected(tmp_path: Path) -> None:
    (tmp_path / "sim.ini").write_text(
        "[profile]\nname = sim\n[mcp]\ntransport = carrier_pigeon\nurl = http://localhost:8000/mcp\n",
        encoding="utf-8",
    )
    with pytest.raises(ValidationError, match="transport"):
        load_settings("sim", config_dir=tmp_path)


def test_profile_and_config_dir_come_from_the_environment(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    shutil.copy(default_config_dir() / "real.ini", tmp_path / "real.ini")
    text = (tmp_path / "real.ini").read_text(encoding="utf-8")
    (tmp_path / "real.ini").write_text(text.replace("pj-ubuntu.local", "robot.example"), encoding="utf-8")
    monkeypatch.setenv(PROFILE_ENV, "real")
    monkeypatch.setenv(CONFIG_DIR_ENV, str(tmp_path))
    settings = load_settings()
    assert settings.profile.name == "real"
    assert settings.mcp.url.host == "robot.example"


def test_missing_profile_file_names_the_path(tmp_path: Path) -> None:
    with pytest.raises(FileNotFoundError, match=str(tmp_path / "real.ini")):
        load_settings("real", config_dir=tmp_path)


def test_drives_need_get_nav_status_to_be_waited_out(tmp_path: Path) -> None:
    base = "[profile]\nname = sim\n[mcp]\ntransport = streamable_http\nurl = http://localhost:8000/mcp\n"
    (tmp_path / "sim.ini").write_text(base + "tool_filter = get_current_view, set_nav_goal\n", encoding="utf-8")
    with pytest.raises(ValidationError, match="get_nav_status"):
        load_settings("sim", config_dir=tmp_path)
    (tmp_path / "sim.ini").write_text(base + "[nav]\nmax_wait_s = 0\n", encoding="utf-8")
    with pytest.raises(ValidationError, match="max_wait_s"):
        load_settings("sim", config_dir=tmp_path)


def test_tool_limits_keep_case_and_must_be_positive(tmp_path: Path) -> None:
    base = "[profile]\nname = sim\n[mcp]\ntransport = streamable_http\nurl = http://localhost:8000/mcp\n"
    (tmp_path / "sim.ini").write_text(base + "[tool_limits]\nGetView = 2\n", encoding="utf-8")
    assert load_settings("sim", config_dir=tmp_path).tool_limits == {"GetView": 2}
    (tmp_path / "sim.ini").write_text(base + "[tool_limits]\nget_nav_status = 0\n", encoding="utf-8")
    with pytest.raises(ValidationError, match="tool_limits"):
        load_settings("sim", config_dir=tmp_path)


def test_local_overrides_are_read_over_the_profile_and_written_by_the_portal(tmp_path: Path) -> None:
    shutil.copy(default_config_dir() / "real.ini", tmp_path / "real.ini")
    base = load_settings("real", config_dir=tmp_path)
    assert local_override_path("real", tmp_path) == tmp_path / "real.local.ini"
    path = save_local_overrides("brain", {"goal_delay_s": 0.0, "tick_delay_s": 2.5}, "real", tmp_path)
    assert path == tmp_path / "real.local.ini"
    merged = load_settings("real", config_dir=tmp_path)
    assert (merged.brain.goal_delay_s, merged.brain.tick_delay_s) == (0.0, 2.5)
    assert merged.brain.max_goals_per_run == base.brain.max_goals_per_run  # the rest still from real.ini
    assert merged.mcp == base.mcp
    save_local_overrides("brain", {"goal_delay_s": 15.0}, "real", tmp_path)  # merges, keeps tick_delay_s
    again = load_settings("real", config_dir=tmp_path)
    assert (again.brain.goal_delay_s, again.brain.tick_delay_s) == (15.0, 2.5)
    assert load_settings("sim", config_dir=default_config_dir()).brain.goal_delay_s >= 0  # other profiles untouched
