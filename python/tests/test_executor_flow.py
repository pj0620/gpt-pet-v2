"""Offline: the executor's latency rules as pure functions, on the shapes its callbacks hand them
(`[brain] here_check`, `view_after_moves`, `end_on_arrival`, `sparing_looks`, and the executor's
own model settings). The callbacks themselves run live (tests/live/test_executor_flow_live.py)."""
from __future__ import annotations

import pytest
from google.adk.events.event import Event
from google.genai import types

from gpt_pet.agents.content import content_config, executor_settings
from gpt_pet.agents.executor import (
    ALREADY_THERE_MARKER,
    RULE_TAG,
    already_there,
    already_there_report,
    arrival_report,
    arrived,
    goal_destination_ids,
    look_up_step,
    wants_view,
)
from gpt_pet.goals import GoalInterrupt
from gpt_pet.places import ALREADY_THERE_NOTE, Places
from gpt_pet.prompts import load_prompt
from gpt_pet.runtime import event_payloads, is_rule_event, model_call_count
from gpt_pet.s1 import Step
from gpt_pet.settings import BrainSettings, ModelSettings

# Destinations as gpt-pet-mcp names them on the robot (run 5) and as ai2thor-mcp does.
BED = {"marker": 1, "id": "obj:bed#3", "kind": "object", "label": "Bed", "description": "Bed, 0.8 m ahead", "distance_m": 0.8}
WARDROBE = {"marker": 2, "id": "obj:wardrobe#1", "kind": "object", "label": "Wardrobe", "description": "Wardrobe, 2.9 m ahead-left", "distance_m": 2.9}
DOOR = {"marker": 3, "id": "psg:3", "kind": "passage", "label": "doorway", "description": "passage: doorway ahead, ~0.9 m wide", "distance_m": 0.5}
PERSON = {"marker": 4, "id": "obj:person#1", "kind": "object", "label": "Person", "description": "Person, 0.9 m ahead", "distance_m": 0.9}
FRIDGE_ID = "obj:Fridge|-01.50|+00.00|-00.70"


def view(*destinations: dict, x: float = 1.0, z: float = 2.0) -> dict:
    return {"result": {"agent": {"x": x, "z": z, "yaw": 90.0}, "destinations": [dict(d) for d in destinations]}, "isError": False}


def seen_from_here(*destinations: dict, people: frozenset[str] = frozenset()) -> Places:
    places = Places(here_m=1.0, people_labels=people)
    places.remember("get_current_view", {}, view(*destinations), tick=5)
    return places


def goal(text: str, tick: int = 6, **extra) -> dict:
    return {"id": 4, "goal": text, "success_criteria": "", "sub_goals": [], "status": "active", "created_tick": tick, "attempts": 0, **extra}


def drive_response(outcome: str = "succeeded", planned_m: float = 2.4, note: str | None = None) -> dict:
    block = {"outcome": outcome, "waited_s": 5.7, "final_status": {"state": outcome, "agent": {"x": 3.0, "z": 2.0, "yaw": 90.0}}}
    if note:
        block["note"] = note
    result = {"goal_id": "g1", "destination_id": WARDROBE["id"], "label": "Wardrobe", "path": {"length_m": planned_m}}
    return {"result": result, "isError": False, "drive": block}


# --- goals already met ---------------------------------------------------------------------


def test_the_ids_a_goal_names_come_from_its_target_and_text_once_each() -> None:
    robot = goal("approach Bed (obj:bed#3) to inspect it up close", sub_goals=["drive toward Bed (obj:bed#3)", "then go through psg:3."])
    assert goal_destination_ids(robot) == ["obj:bed#3", "psg:3"]
    sim = goal(f"get a close look at the fridge ({FRIDGE_ID})", target_id="obj:Sofa|+01.00|+00.00|+02.00")
    assert goal_destination_ids(sim) == ["obj:Sofa|+01.00|+00.00|+02.00", FRIDGE_ID]
    assert goal_destination_ids(goal("explore your surroundings and find something interesting")) == []


def test_a_new_goal_about_objects_within_reach_is_already_met() -> None:
    places = seen_from_here(BED, WARDROBE, DOOR)
    found = already_there(goal("approach Bed (obj:bed#3) to inspect it up close"), places, tick=6)
    assert [p.id for p in found or []] == ["obj:bed#3"]
    report = already_there_report(found or [])
    assert report.startswith(f"{ALREADY_THERE_MARKER}: Bed (obj:bed#3, 0.8 m away when last seen) is within reach")
    assert "Final nav state: no drive." in report and "Choose a goal somewhere else." in report


@pytest.mark.parametrize(
    "why, the_goal",
    [
        ("an older goal's later stretch", goal("approach Bed (obj:bed#3)", tick=5)),
        ("the goal limit's rest", goal("rest", status="limit")),
        ("no destination named", goal("approach the bed")),
        ("a passage named: going through is not standing near", goal("go through doorway psg:3")),
        ("one named object out of reach", goal("drive from the Bed (obj:bed#3) to the Wardrobe (obj:wardrobe#1)")),
        ("an object never seen", goal("approach the Sink (obj:sink#1)")),
    ],
)
def test_other_goals_run_their_stretch(why: str, the_goal: dict) -> None:
    assert already_there(the_goal, seen_from_here(BED, WARDROBE, DOOR), tick=6) is None, why


def test_a_person_is_never_already_there_because_people_move() -> None:
    places = seen_from_here(PERSON, BED, people=frozenset({"person"}))
    assert already_there(goal("approach Person (obj:person#1)"), places, tick=6) is None
    assert [p.id for p in places.here_now()] == ["obj:bed#3"]


def test_the_places_within_reach_are_listed_nearest_first() -> None:
    places = seen_from_here(WARDROBE, {**BED, "distance_m": 0.9}, {**DOOR, "distance_m": 0.4}, {"id": "obj:lamp#2", "kind": "object", "label": "Lamp", "distance_m": 0.6})
    assert [p.id for p in places.here_now()] == ["psg:3", "obj:lamp#2", "obj:bed#3"]
    places.remember("get_current_view", {}, view(WARDROBE, x=4.0), tick=6)  # moved away
    assert [p.id for p in places.here_now()] == []


# --- the view after a move and the end on arrival --------------------------------------------


def test_moves_that_ran_and_drives_that_ended_get_a_view() -> None:
    turned = {"result": "Rotated right 90 degrees", "isError": False}
    blocked = {"result": "Move blocked by Chair: moved 0.12 of 0.50 m", "isError": True}
    assert wants_view("do_rotate", turned) and wants_view("do_move", blocked) and wants_view("do_look", turned)
    assert wants_view("set_nav_goal", drive_response("succeeded")) and wants_view("set_nav_goal", drive_response("failed"))
    assert not wants_view("get_current_view", view(BED)) and not wants_view("list_destinations", turned)
    assert not wants_view("do_rotate", {"error": "budget exhausted: do_rotate was already called 2 times this tick"})
    for outcome in ("timeout", "canceled", "error"):  # still driving, the owner's new goal, or unknown
        assert not wants_view("set_nav_goal", drive_response(outcome)), outcome
    assert not wants_view("set_nav_goal", {"result": "Unknown destination obj:x", "isError": True})  # no drive started
    interrupt = GoalInterrupt()
    interrupt.request("the owner gave a new goal")
    assert not wants_view("do_rotate", turned, interrupt)


def test_only_a_drive_that_took_the_robot_somewhere_arrives() -> None:
    assert arrived("set_nav_goal", drive_response("succeeded", planned_m=2.4))
    assert not arrived("set_nav_goal", drive_response("succeeded", planned_m=0.1))  # a null drive
    assert not arrived("set_nav_goal", drive_response("succeeded", note=ALREADY_THERE_NOTE))
    assert not arrived("set_nav_goal", drive_response("failed")) and not arrived("do_move", drive_response())


def test_the_arrival_report_says_what_was_seen_on_arrival_and_done() -> None:
    first = view(WARDROBE, BED)
    arrival = {**drive_response("succeeded"), "view": view({**WARDROBE, "distance_m": 0.9, "here": True})["result"]}
    steps = [
        Step("get_current_view", {}, first),
        Step("do_rotate", {"action": "RotateLeft", "degrees": 45}, {"result": "Rotated", "isError": False}),
        Step("set_nav_goal", {"destination_id": WARDROBE["id"]}, arrival),
    ]
    report = arrival_report(steps, goal("explore the bedroom"), marks=True)
    assert report.splitlines() == [
        "Saw: Wardrobe (0.9 m) [here].",
        "Did: turned left 45 degrees; drove to Wardrobe (succeeded after 5.7 s).",
        "Final nav state: succeeded.",
        "Success criteria not judged: the drive arrived, which ends the stretch (brain rule); judge them from what was seen.",
    ]
    for named in (goal("approach Wardrobe (obj:wardrobe#1) to inspect it"), goal("get a close look at the wardrobe")):
        assert arrival_report(steps, named, marks=True).splitlines()[-1] == (
            "Success criteria: likely met: the drive to Wardrobe, which the goal names, arrived (brain rule; judge from what was seen)."
        )


# --- prompts and the executor's model ------------------------------------------------------


def test_the_look_up_step_is_reworded_only_with_its_flags() -> None:
    prompt = load_prompt("executor")
    assert look_up_step(prompt, BrainSettings()) == prompt
    sparing = look_up_step(prompt, BrainSettings(sparing_looks=True))
    assert "only to see what a person in view is doing" in sparing and "never to explore or to inspect furniture" in sparing
    assert "then call get_current_view again." in sparing
    both = look_up_step(prompt, BrainSettings(sparing_looks=True, view_after_moves=True))
    assert "its response carries the tilted view." in both and "get_current_view again" not in both
    with pytest.raises(ValueError):
        look_up_step("a prompt without step 5", BrainSettings(sparing_looks=True))


def test_the_executor_takes_its_own_thinking_level_and_image_detail() -> None:
    shared = ModelSettings(goal_setter="gemini-3.5-flash", executor="gemini-3.5-flash")
    assert executor_settings(shared) is shared
    own = executor_settings(shared.model_copy(update={"executor_reasoning_effort": "low", "executor_image_detail": "low"}))
    assert (own.reasoning_effort, own.image_detail) == ("low", "low")
    config = content_config(own, "gemini-3.5-flash")
    assert config.thinking_config.thinking_level == types.ThinkingLevel.LOW
    assert config.media_resolution == types.MediaResolution.MEDIA_RESOLUTION_LOW
    assert content_config(shared, "gemini-3.5-flash").thinking_config is None


def test_a_turn_a_brain_rule_answered_is_no_model_call() -> None:
    rule = Event(
        author="executor",
        invocation_id="inv",
        content=types.Content(role="model", parts=[types.Part(text="Already there: ...")]),
        custom_metadata={RULE_TAG: {"action": "already there"}},
    )
    gemini = Event(author="executor", invocation_id="inv", content=types.Content(role="model", parts=[types.Part(text="Saw: ...")]))
    assert is_rule_event(rule) and not is_rule_event(gemini)
    assert model_call_count([rule, gemini]) == 1
    assert event_payloads(rule, 6)[0][RULE_TAG] == {"action": "already there"}
