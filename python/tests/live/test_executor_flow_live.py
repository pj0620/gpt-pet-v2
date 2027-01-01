"""Live: the executor's latency rules in real ticks (real ai2thor-mcp and Gemini, no mocks).

With `[brain] view_after_moves`, every move and finished drive comes back with the view from where
it left the robot (its image too); with `end_on_arrival`, a drive that arrives ends the stretch
with the brain's report and no further model call; with `here_check`, a new goal whose object the
robot already stands at ends before any model is called."""
from __future__ import annotations

import logging
from typing import Any

import pytest
from google.adk.events.event import Event

from gpt_pet.agents.executor import ALREADY_THERE_MARKER, EXECUTOR_NAME, MOTION_TOOLS, NO_VIEW_OUTCOMES, RULE_TAG
from gpt_pet.brain import build_brain
from gpt_pet.goals import STATE_LAST_REPORT
from gpt_pet.mcp_proxy import McpProxy
from gpt_pet.runtime import PetRuntime, TickResult, is_s1_event
from gpt_pet.settings import Settings

pytestmark = [pytest.mark.live, pytest.mark.timeout(900)]

log = logging.getLogger("gpt_pet.tests")


def quick(settings: Settings, *, s1: bool = False) -> Settings:
    """The places memory with the four latency flags on, no pauses; S1 as asked."""
    brain = settings.brain.model_copy(
        update={
            "places_memory": True,
            "map_for_goals": False,
            "here_check": True,
            "view_after_moves": True,
            "end_on_arrival": True,
            "sparing_looks": True,
            "goal_delay_s": 0,
            "tick_delay_s": 0,
        }
    )
    return settings.model_copy(update={"brain": brain, "s1": settings.s1.model_copy(update={"enabled": s1})})


async def a_target(url: str, here_m: float) -> dict[str, Any]:
    """An object in view that a drive takes the robot to: out of reach (`here_m`) but at most 6 m
    away, not a person; the nearest such. The setup turns the robot (straight through the
    simulator, not the brain) until one is in view."""
    proxy = McpProxy(url)
    seen: list[Any] = []
    try:
        for _ in range(4):
            view = (await proxy.call("get_current_view", {})).data or {}
            seen = view.get("destinations") or []
            objects = [
                d for d in seen
                if d.get("kind") == "object" and here_m + 0.5 <= float(d.get("distance_m") or 0) <= 6.0 and "person" not in str(d.get("label")).lower()
            ]
            if objects:
                return min(objects, key=lambda d: float(d["distance_m"]))
            await proxy.call("do_rotate", {"action": "RotateRight", "degrees": 90})
    finally:
        await proxy.close()
    raise AssertionError(f"nothing to drive to all around: {seen}")


def executor_events(result: TickResult) -> list[Event]:
    return [e for e in result.events if e.author == EXECUTOR_NAME and e.content is not None and not e.partial]


def assert_moves_carry_their_views(result: TickResult) -> None:
    """Every move that ran, and every drive that ended, came back with a marked view and its image."""
    for event in executor_events(result):
        for response in event.get_function_responses():
            body = response.response if isinstance(response.response, dict) else {}
            if response.name not in MOTION_TOOLS or ("error" in body and "result" not in body):
                continue
            drive = body.get("drive") or {}
            if response.name == "set_nav_goal" and (not drive or drive.get("outcome") in NO_VIEW_OUTCOMES):
                assert "view" not in body, body
                continue
            assert isinstance(body.get("view"), dict) and body["view"].get("agent"), f"{response.name} came back without a view: {body}"
            assert response.parts and response.parts[0].inline_data.data, f"{response.name}'s view has no image"


def s1_looks_after_a_view(result: TickResult) -> list[str]:
    """Views S1 asked for right after a move that already came back with one."""
    found, last_had_view = [], False
    for event in executor_events(result):
        for call in event.get_function_calls():
            if call.name == "get_current_view" and last_had_view and is_s1_event(event):
                found.append(call.id or "")
        for response in event.get_function_responses():
            last_had_view = isinstance(response.response, dict) and isinstance(response.response.get("view"), dict)
    return found


async def test_an_arrival_comes_back_with_its_view_and_ends_the_stretch_and_the_same_goal_again_is_already_met(
    mcp_server: str, gemini_key: str, sim_settings: Settings
) -> None:
    settings = quick(sim_settings)
    target = await a_target(mcp_server, settings.brain.here_m)
    goal = f"get a close look at the {target['label']} ({target['id']})"
    brain = build_brain(settings)
    async with PetRuntime(brain, user_id="live-executor-flow") as pet:
        await pet.submit_goal(goal)
        arrival: dict[str, Any] | None = None
        for _ in range(3):  # a drive in the simulator can fail; the next stretch tries again
            result = await pet.run_tick()
            log.info("tick %d: %s", result.number, result.summary())
            assert_moves_carry_their_views(result)
            drives = [
                r.response for e in executor_events(result) for r in e.get_function_responses()
                if r.name == "set_nav_goal" and isinstance(r.response, dict) and "report" in r.response
            ]
            if drives:
                arrival = drives[-1]
                events = executor_events(result)
                last = events[-1]
                assert [r.name for r in last.get_function_responses()] == ["set_nav_goal"], "the arrival is the stretch's last event"
                assert last.actions.skip_summarization
                assert result.state[STATE_LAST_REPORT] == arrival["report"]
                assert arrival["drive"]["outcome"] == "succeeded" and arrival["view"]["destinations"] is not None
                break
        assert arrival is not None, "no drive arrived in three stretches"
        log.info("arrival report: %s", arrival["report"])
        assert arrival["report"].startswith("Saw: ") and "Final nav state: succeeded." in arrival["report"]
        reached = arrival["result"]
        assert brain.places is not None and brain.places.is_here(reached["destination_id"]), reached

        # the owner asks for the place the drive reached: the robot stands there, so no model is asked
        goal = f"get a close look at the {reached['label']} ({reached['destination_id']})"
        executor_calls = pet.stats.snapshot()["llm"]["by_agent"].get("executor", {}).get("calls", 0)
        await pet.submit_goal(goal)
        again = await pet.run_tick()
        log.info("tick %d: %s", again.number, again.summary())
        assert (again.goal or {}).get("goal") == goal and again.goal["created_tick"] == again.number
        events = executor_events(again)
        assert len(events) == 1 and not events[0].get_function_calls(), [e.content for e in events]
        assert (events[0].custom_metadata or {}).get(RULE_TAG) == {"action": "already there"}
        log.info("report: %s", again.state[STATE_LAST_REPORT])
        assert again.state[STATE_LAST_REPORT].startswith(f"{ALREADY_THERE_MARKER}: {reached['label']} ({reached['destination_id']}")
        assert pet.stats.snapshot()["llm"]["by_agent"].get("executor", {}).get("calls", 0) == executor_calls


async def test_system_1_reads_the_view_a_move_came_back_with(mcp_server: str, gemini_key: str, nimble: str, sim_settings: Settings) -> None:
    brain = build_brain(quick(sim_settings, s1=True))
    async with PetRuntime(brain, user_id="live-executor-flow-s1") as pet:
        results = [await pet.run_tick(), await pet.run_tick()]
    for result in results:
        log.info("tick %d: %s", result.number, result.summary())
        assert_moves_carry_their_views(result)
        assert not s1_looks_after_a_view(result), "S1 asked for a view a move had already brought"
