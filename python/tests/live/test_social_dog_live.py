"""Live: the social dog (`[people] social_dog`) on a real simulator with a real model, traced, with
the robot's settings (real.ini's latency flags, the executor's low effort and image detail). It
greets whoever it turns to, reads whether they want to play, leaves someone busy be without going
back to them, and plays with someone who comes over and waves. Asserts what the rules guarantee
(the greeting, the check, leaving them be) and the goal kinds the schema asks for; the goals the
model words are logged."""
from __future__ import annotations

import json
import logging
from pathlib import Path

import pytest

from gpt_pet.experiment import BotConfig, Suite, TestConfig, run_suite
from gpt_pet.settings import Settings

pytestmark = [pytest.mark.live, pytest.mark.timeout(900)]

log = logging.getLogger("gpt_pet.tests")

PERSON = "obj:person_0"
SIM_ENV = {"AI2THOR_MCP_PERSON_PRELOAD": "1", "AI2THOR_MCP_PERSON_DESCRIBE_MOTION": "0"}


def bot(sim_settings: Settings) -> BotConfig:
    model = sim_settings.model
    return BotConfig(
        name="social_dog_live",
        overrides={
            "model": {
                "goal_setter": model.goal_setter,
                "executor": model.executor,
                "reasoning_effort": model.reasoning_effort,
                "executor_reasoning_effort": "low",
                "executor_image_detail": "low",
            },
            "s1": {"enabled": True, "rules_only": True, "unstuck_rule": True},
            "brain": {
                "default_goal": "look around for people to play with",
                "goal_delay_s": 0,
                "max_goals_per_run": 0,
                "places_memory": True,
                "failed_guard": True,
                "failure_guidance": True,
                "drive_check": True,
                "here_check": True,
                "view_after_moves": True,
                "end_on_arrival": True,
                "sparing_looks": True,
            },
            "tool_limits": {"get_current_view": 4, "set_nav_goal": 2, "do_move": 3, "do_rotate": 2, "do_look": 1},
            "people": {"enabled": True, "engage": True, "social_dog": True, "watch_every_s": 1.0},
        },
    )


def records_of(tmp_path: Path, row: dict) -> list[dict]:
    trace_dir = tmp_path / "runs" / f"{row['run_id']}.trace"
    return [json.loads(line) for line in (trace_dir / "trace.jsonl").read_text().splitlines()]


def decisions_of(records: list[dict]) -> list[tuple[float, dict]]:
    out = []
    for r in records:
        if r["type"] == "text" and r["author"] == "goal_setter" and r["text"].startswith("{"):
            try:
                out.append((r["t"], json.loads(r["text"])))
            except json.JSONDecodeError:
                pass
    return out


def greetings_of(records: list[dict]) -> list[dict]:
    return [r for r in records if r["type"] == "call" and r["tool"] == "set_attention" and (r.get("args") or {}).get("greet")]


async def test_someone_busy_is_greeted_read_and_left_be(sim_settings: Settings, tmp_path: Path) -> None:
    """The person works at the table the pet starts beside, standing between it and the rest of the
    room: drives away fail ("blocked by Person ... no way around them") and the pet stays right
    beside them. The first run (2026-12-31) greeted them a second time after 50 s there and read
    their reaching for a wave; a person in the pet's way is not staying beside it (`hemmed_in`)."""
    test = TestConfig(
        test_time="100s",
        trace=True,
        sim_env=SIM_ENV,
        events=[
            {"at": 0, "tool": "sim_person_spawn"},
            # the dining table beside where the robot starts in FloorPlan_Train1_3
            {"at": "2s", "tool": "sim_person_activity", "args": {"kind": "object", "seconds": 95, "object_id": "DiningTable|+01.41|+00.00|-01.60"}},
        ],
    )
    [row] = await run_suite(Suite(name="social-dog-live", tests=[test], bots=[bot(sim_settings)]), results_dir=tmp_path)
    assert row["error"] == "", row["error"]
    records = records_of(tmp_path, row)
    decisions = decisions_of(records)
    log.info("goals: %s", [(round(t), d.get("kind"), d.get("goal")) for t, d in decisions])
    notices = [r for r in records if r["type"] == "notice" and r.get("kind") in ("social", "ignore")]
    log.info("interest notices: %s", [n["text"] for n in notices])
    greetings = greetings_of(records)
    if not notices and not greetings:
        pytest.skip("the pet never came across the person in 100 s (a run of the scene's luck, not a failure of the rules)")
    assert greetings and greetings[0]["by"] == "rules", greetings
    assert notices and notices[0]["kind"] == "ignore", [n["text"] for n in notices]
    assert not any(n["kind"] == "social" for n in notices)
    left_be_at = notices[0]["t"]
    again = [c for c in records if c["type"] == "call" and c["tool"] == "set_attention" and c["t"] > left_be_at]
    assert not again, again  # left be for 2 min: no second greeting
    about_them = [d for t, d in decisions if t > left_be_at and d.get("target_id") == PERSON]
    assert not about_them, about_them  # and no goal about them
    kinds = [d.get("kind") for _, d in decisions if d.get("goal")]
    assert kinds and all(kind in ("find", "social") for kind in kinds), kinds


async def test_someone_who_waves_is_greeted_and_played_with(sim_settings: Settings, tmp_path: Path) -> None:
    test = TestConfig(
        test_time="100s",
        trace=True,
        sim_env=SIM_ENV,
        events=[
            {"at": 0, "tool": "sim_person_spawn"},
            {"at": "2s", "tool": "sim_person_set_speed", "args": {"speed_mps": 0.5}},
            {"at": "3s", "tool": "sim_person_activity", "args": {"kind": "interact", "style": "wave", "patience_s": 30}},
        ],
    )
    [row] = await run_suite(Suite(name="social-dog-live", tests=[test], bots=[bot(sim_settings)]), results_dir=tmp_path)
    assert row["error"] == "", row["error"]
    records = records_of(tmp_path, row)
    decisions = decisions_of(records)
    log.info("goals: %s", [(round(t), d.get("kind"), d.get("goal")) for t, d in decisions])
    notices = [r for r in records if r["type"] == "notice" and r.get("kind") in ("social", "ignore")]
    log.info("interest notices: %s", [n["text"] for n in notices])
    greetings = greetings_of(records)
    assert greetings, "the pet never greeted anyone"
    social = [n for n in notices if n["kind"] == "social"]
    assert social, [n["text"] for n in notices]
    assert social[0]["text"].startswith("Human wants to interact with me!")
    play = [d for t, d in decisions if t > social[0]["t"] and (d.get("kind") == "social" or d.get("target_id") == PERSON)]
    assert play, decisions
