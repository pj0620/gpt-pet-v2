"""Offline: what the goal setter reads, with and without `[brain] map_for_goals`."""
from __future__ import annotations

from google.genai import types

from gpt_pet.agents.goal_setter import MAP_CAPTION, render_goal_setter_prompt, with_map
from gpt_pet.goals import STATE_CURRENT_GOAL
from gpt_pet.places import Places
from gpt_pet.settings import load_settings

PNG = b"\x89PNG\r\n\x1a\nnot-really-a-map"


def test_without_the_places_memory_the_prompt_is_as_before() -> None:
    settings = load_settings("sim")
    settings = settings.model_copy(update={"brain": settings.brain.model_copy(update={"failure_guidance": False})})
    prompt = render_goal_setter_prompt({STATE_CURRENT_GOAL: None}, settings)
    assert "What the pet has done so far" not in prompt and "$places_section" not in prompt
    assert "\nnone\n\nDecide:" in prompt  # the queued goals ("none"), then straight on


def test_with_the_places_memory_the_prompt_lists_what_was_done_and_offers_targets() -> None:
    settings = load_settings("sim")
    places = Places(started=0.0)
    view = {"agent": {"x": 0.0, "z": 0.0, "yaw": 0.0}, "destinations": [{"id": "psg:2", "kind": "passage", "label": "doorway", "description": "passage: doorway ahead, ~1.0 m wide", "distance_m": 3.0}]}
    places.remember("get_current_view", {}, {"result": view, "isError": False}, tick=1)
    prompt = render_goal_setter_prompt({STATE_CURRENT_GOAL: None}, settings, places)
    assert "What the pet has done so far, from its memory of places." in prompt
    assert "target_id: the id of\none place listed below" in prompt
    assert "- psg:2: passage: doorway ahead, ~1.0 m wide (3 m)" in prompt
    assert prompt.index("What the pet has done so far") < prompt.index("Decide:")


def test_with_the_drive_check_the_prompt_lists_the_last_stretchs_drives_as_facts() -> None:
    settings = load_settings("real")
    places = Places(started=0.0)
    view = {"agent": {"x": 0.0, "z": 0.0, "yaw": 0.0}, "destinations": [{"id": "obj:sink#1", "kind": "object", "label": "Sink", "description": "Sink, 2.0 m ahead", "distance_m": 2.0}]}
    places.remember("get_current_view", {}, {"result": view, "isError": False}, tick=7)
    final = {"state": "failed", "agent": {"x": 0.0, "z": 0.0, "yaw": 0.0}, "progress": {"distance_traveled_m": 0.01}, "reason": "blocked by an obstacle"}
    response = {"result": {"destination_id": "obj:sink#1", "path": {"length_m": 2.0}}, "isError": False, "drive": {"outcome": "failed", "final_status": final}}
    places.remember("set_nav_goal", {"destination_id": "obj:sink#1"}, response, tick=7)
    before = render_goal_setter_prompt({STATE_CURRENT_GOAL: None}, settings, drives=Places(started=0.0))
    assert "Drives in the last stretch" not in before  # nothing heard yet: no section
    prompt = render_goal_setter_prompt({STATE_CURRENT_GOAL: None}, settings, drives=places)
    assert "Drives in the last stretch, as the robot itself reported them" in prompt
    assert "- to Sink (obj:sink#1): failed after 0.01 m (blocked by an obstacle)" in prompt
    assert prompt.index("Drives in the last stretch") < prompt.index("Decide:")


def test_the_map_joins_the_last_user_turn_without_touching_the_original() -> None:
    tick = types.Content(role="user", parts=[types.Part(text="tick 4")])
    contents = [tick]
    shown = with_map(contents, PNG, "image/png")
    assert contents == [tick] and [p.text for p in tick.parts] == ["tick 4"]  # the session's event is untouched
    [turn] = shown
    assert turn.role == "user" and [p.text for p in turn.parts[:2]] == ["tick 4", MAP_CAPTION]
    assert turn.parts[2].inline_data.data == PNG and turn.parts[2].inline_data.mime_type == "image/png"
    [alone] = with_map([], PNG, "image/png")
    assert alone.role == "user" and alone.parts[0].text == MAP_CAPTION


def test_with_the_here_check_the_prompt_lists_the_objects_within_reach() -> None:
    settings = load_settings("real")
    places = Places(here_m=1.0, started=0.0)
    view = {
        "agent": {"x": 0.0, "z": 0.0, "yaw": 0.0},
        "destinations": [
            {"id": "obj:bed#3", "kind": "object", "label": "Bed", "distance_m": 0.8},
            {"id": "psg:3", "kind": "passage", "label": "doorway", "distance_m": 0.4},
            {"id": "obj:wardrobe#1", "kind": "object", "label": "Wardrobe", "distance_m": 2.9},
        ],
    }
    places.remember("get_current_view", {}, {"result": view, "isError": False}, tick=5)
    assert "Within reach of where the robot stands now" not in render_goal_setter_prompt({STATE_CURRENT_GOAL: None}, settings)
    prompt = render_goal_setter_prompt({STATE_CURRENT_GOAL: None}, settings, here=places)
    assert "Within reach of where the robot stands now (it is already there" in prompt
    assert "- Bed (obj:bed#3), 0.8 m away when last seen" in prompt
    assert "psg:3" not in prompt and "Wardrobe" not in prompt  # going through a doorway is not being near it
    assert prompt.index("Within reach") < prompt.index("Decide:")


def test_with_sparing_looks_sub_goals_leave_camera_tilts_out() -> None:
    settings = load_settings("sim")
    assert "$sub_goal_note" not in render_goal_setter_prompt({STATE_CURRENT_GOAL: None}, settings)
    assert "A camera tilt is not a step" not in render_goal_setter_prompt({STATE_CURRENT_GOAL: None}, settings)
    sparing = settings.model_copy(update={"brain": settings.brain.model_copy(update={"sparing_looks": True})})
    prompt = render_goal_setter_prompt({STATE_CURRENT_GOAL: None}, sparing)
    assert "each a single navigation action. A camera tilt is not a step" in prompt
