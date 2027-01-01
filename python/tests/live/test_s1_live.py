"""Live: System 1's questions answered by the real nimble on Ollama, about a real simulator view.

These assert structure (an offered option, a certainty in range), never which option: the model
is free to judge. Its answers are logged for tuning `[s1] min_confidence`.
"""
from __future__ import annotations

import logging
from datetime import timedelta

import pytest
from mcp import ClientSession
from mcp.client.streamable_http import streamablehttp_client

from gpt_pet.mcp import mcp_media_callback
from gpt_pet.s1 import (
    GOAL_QUESTIONS,
    DecisionClient,
    Step,
    SystemOne,
    action_options,
    executor_questions,
    executor_state,
    goal_state,
    judge_turn,
)
from gpt_pet.settings import Settings
from gpt_pet.stats import RunStats

pytestmark = [pytest.mark.live, pytest.mark.timeout(600)]

log = logging.getLogger("gpt_pet.tests")

FIRST_CALL_TIMEOUT_S = 600  # the first simulator call may boot Unity


async def real_view(url: str) -> dict:
    async with streamablehttp_client(url, timeout=timedelta(seconds=FIRST_CALL_TIMEOUT_S)) as (read_stream, write_stream, _):
        async with ClientSession(read_stream, write_stream, read_timeout_seconds=timedelta(seconds=FIRST_CALL_TIMEOUT_S)) as session:
            await session.initialize()
            result = await session.call_tool("get_current_view", {})
    return mcp_media_callback(None, {}, None, result.model_dump(mode="json", by_alias=True, exclude_none=True))["result"]


async def test_nimble_picks_an_offered_action_for_a_real_view(mcp_server: str, nimble: str, sim_settings: Settings) -> None:
    view = await real_view(mcp_server)
    goal = {
        "goal": "go through an open doorway and see the next room",
        "success_criteria": "The pet has passed through a doorway",
        "sub_goals": [],
    }
    steps = [Step("get_current_view", {}, {"result": view, "isError": False})]
    options = action_options(view)
    answers = await DecisionClient(sim_settings.s1).decide(
        executor_state(goal, steps), executor_questions(options, ask_met=True)
    )
    step, met = answers["next"], answers["criteria_met"]
    assert step.choice in options
    assert 0.0 <= step.certainty <= 1.0 and 0.0 <= met.certainty <= 1.0
    assert met.choice in {"true", "false"}
    s1 = sim_settings.s1
    turn = judge_turn(answers, options, steps, sim_settings.tool_limits, s1.min_confidence, s1.model)
    assert turn.kind in {"call", "report", "escalate"}
    log.info("nimble: next=%s (%s, certainty %.2f) met p=%.2f -> %s %s", step.choice,
             options[step.choice]["text"], step.certainty, met.probabilities["true"], turn.kind, turn.tool or turn.reason or "")


async def test_nimble_judges_a_goal_from_the_executors_report(nimble: str, sim_settings: Settings) -> None:
    state = {
        "current_goal": {
            "goal": "get a close look at the sofa",
            "success_criteria": "The pet is within 1 m of the sofa",
            "sub_goals": [],
            "status": "active",
            "attempts": 0,
        },
        "last_report": (
            "Saw: Sofa (0.6 m), CoffeeTable (1.4 m).\nDid: drove to Sofa (succeeded after 6.2 s).\n"
            "Final nav state: succeeded.\nThe pet is 0.6 m from the sofa."
        ),
    }
    answers = await DecisionClient(sim_settings.s1).decide(goal_state(state), GOAL_QUESTIONS)
    status = answers["status"]
    assert status.choice in {"continue", "done", "abandoned"}
    assert 0.0 <= status.certainty <= 1.0
    log.info("nimble goal status: %s (certainty %.2f) %s", status.choice, status.certainty, status.probabilities)


async def test_a_go_somewhere_goal_is_not_judged_met_before_an_arrival(nimble: str, sim_settings: Settings) -> None:
    """Robot run 8, tick 15 replayed through the real executor turn and the real nimble: the
    goal's second stretch, one look, nothing in view, no drive yet. Then nimble called it met at
    p=0.97; with `[s1] met_needs_arrival` the question is not asked, so S1 cannot say so."""
    from types import SimpleNamespace

    from google.genai import types

    goal = {
        "id": 10,
        "goal": "look for people in the next room: go through the doorway and look around",
        "success_criteria": "The robot has entered the next room and scanned for people.",
        "sub_goals": ["go through the doorway"],
        "status": "active",
        "kind": "find",
        "created_tick": 14,
        "attempts": 1,
    }
    view = {"agent": {"x": 1.67, "z": -0.17, "yaw": 266.5}, "destinations": []}
    contents = [
        types.Content(role="model", parts=[types.Part(function_call=types.FunctionCall(id="fc-1", name="get_current_view", args={}))]),
        types.Content(
            role="user",
            parts=[types.Part(function_response=types.FunctionResponse(id="fc-1", name="get_current_view", response={"result": view, "isError": False}))],
        ),
    ]
    said = {}
    for held in (False, True):
        update = {"enabled": True, "rules_only": False, "scan_rule": False, "explore_policy": False, "met_needs_arrival": held}
        settings = sim_settings.model_copy(update={"s1": sim_settings.s1.model_copy(update=update)})
        s1 = SystemOne(settings, RunStats())
        response = await s1.executor_turn(SimpleNamespace(invocation_id="tick-15", state={"current_goal": goal}), SimpleNamespace(contents=contents))
        part = response.content.parts[0] if response is not None else None
        said[held] = "escalated" if part is None else part.text or part.function_call.name
    log.info("run 8 tick 15 replay: without met_needs_arrival -> %r; with it -> %r", said[False], said[True])
    assert "Success criteria met" not in said[True]
