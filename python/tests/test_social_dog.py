"""Offline: the social dog (`[people] social_dog`, with `same_person_s` and `standoff_m`): the goal
setter's social prompt, System 1 greeting whoever it turns to, the interest check on goals about
people, one person under the robot's changing ids, and arrivals that start time with people."""
from __future__ import annotations

import asyncio
import json
from types import SimpleNamespace

import pytest
from pydantic import ValidationError

from gpt_pet.agents.executor import (
    LEFT_BE_MARKER,
    SOCIAL_GUIDANCE,
    build_executor,
    is_budget_refusal,
    make_tool_budget_callback,
    meets_people,
)
from gpt_pet.agents.goal_setter import render_goal_setter_prompt
from gpt_pet.brain import build_brain
from gpt_pet.people import EXECUTOR, People, make_attention_wait, near_place
from gpt_pet.places import Places
from gpt_pet.s1 import LOOK, Step, SystemOne, people_turn
from gpt_pet.settings import PeopleSettings, load_settings
from gpt_pet.social import INTERESTED, NOT_INTERESTED, CueReading, SocialMemory, Track, engage
from gpt_pet.stats import RunStats

EXPLORE = {"id": 3, "goal": "look for people in the next room", "success_criteria": "a new room is in view", "status": "active", "kind": "explore"}
HELLO = {"id": 4, "goal": "go to the person by the sofa and say hello", "success_criteria": "the robot faces them", "status": "active", "kind": "social", "target_id": "obj:person#1"}
SEARCH = {"id": 5, "goal": "look around for people to play with", "success_criteria": "someone is in view", "status": "active"}
LIMITS = {"get_current_view": 4, "set_nav_goal": 2, "set_attention": 2, "do_rotate": 2}


class Clock:
    def __init__(self, t: float = 1000.0) -> None:
        self.t = t

    def __call__(self) -> float:
        return self.t


def person(person_id: str = "obj:person#1", distance: float = 1.5, bbox=(150, 20, 350, 374)) -> dict:
    return {"id": person_id, "label": "Person", "kind": "object", "description": f"Person, {distance} m ahead", "distance_m": distance, "bbox": list(bbox)}


SOFA = {"id": "obj:sofa#1", "label": "Sofa", "kind": "object", "description": "Sofa, 2.0 m ahead", "distance_m": 2.0, "bbox": [300, 100, 480, 374]}
CHAIR = {"id": "obj:chair#1", "label": "Chair", "kind": "object", "description": "Chair, 4.0 m ahead", "distance_m": 4.0, "bbox": [0, 100, 60, 374]}


def view(*destinations: dict) -> dict:
    return {"agent": {"x": 0.0, "z": 0.0, "yaw": 0.0}, "destinations": list(destinations)}


def look(v: dict) -> Step:
    return Step(LOOK, {}, {"result": v, "isError": False})


def social_settings(**people) -> object:
    settings = load_settings("sim")
    update = {"enabled": True, "engage": True, "social_dog": True, **people}
    return settings.model_copy(update={"people": settings.people.model_copy(update=update)})


def social_people(clock: Clock | None = None, same_person_s: float = 0.0) -> People:
    clock = clock or Clock()
    return People(["Person"], react_every_s=60.0, clock=clock, social=SocialMemory(clock=clock), same_person_s=same_person_s, social_by_words=False)


# --- settings --------------------------------------------------------------------------------------


def test_the_social_dog_needs_people_on_and_a_sane_standoff() -> None:
    with pytest.raises(ValidationError, match="social_dog needs"):
        PeopleSettings(social_dog=True)
    assert PeopleSettings(enabled=True, social_dog=True, standoff_m="").standoff_m is None  # blank in an ini: unset
    with pytest.raises(ValidationError):
        PeopleSettings(enabled=True, standoff_m=3.0)
    defaults = load_settings("sim").people
    assert (defaults.social_dog, defaults.same_person_s, defaults.standoff_m) == (False, 0.0, None)


# --- the goal setter ---------------------------------------------------------------------------------


def test_the_social_goal_setter_is_a_dog_looking_for_people_not_objects() -> None:
    settings = social_settings()
    memory = social_people()
    places = Places(here_m=1.0, people_labels=frozenset({"person"}))
    places.saw(view(SOFA | {"distance_m": 0.6}), tick=1)  # within reach: the curious pet would list it
    prompt = " ".join(render_goal_setter_prompt({}, settings, None, memory, None, places).split())
    assert "You are a social dog: people are what you live for." in prompt
    assert "Never a goal about an object for its own sake." in prompt
    assert "People the pet has met: nobody yet. Finding someone is what the next goals are for." in prompt
    assert "Within reach of where the robot stands now" not in prompt  # no goals about objects
    assert "$" not in prompt
    # the curious pet's prompt is unchanged
    curious = " ".join(render_goal_setter_prompt({}, load_settings("sim"), None, social_people(), None, places).split())
    assert "You are curious" in curious and "social dog" not in curious and "Within reach of where the robot stands now" in curious


def test_after_someone_the_social_dog_looks_for_someone_else() -> None:
    memory = social_people()
    memory.saw(view(person()), EXECUTOR)
    prompt = " ".join(render_goal_setter_prompt({}, social_settings(), None, memory).split())
    assert "close the goal (\"done\") and look for someone else." in prompt
    assert "go back to exploring" not in prompt
    curious = " ".join(render_goal_setter_prompt({}, social_settings(social_dog=False), None, social_people_seen()).split())
    assert "close the goal (\"done\") and go back to exploring." in curious


def social_people_seen() -> People:
    memory = social_people()
    memory.saw(view(person()), EXECUTOR)
    return memory


# --- System 1 ----------------------------------------------------------------------------------------


def test_the_rules_greet_whoever_they_turn_to_and_stand_off_as_set() -> None:
    settings = social_settings(standoff_m=1.6)
    memory = social_people()
    s1 = SystemOne(settings, RunStats(), None, memory)
    assert s1.attention_args == {"greet": True, "standoff_m": 1.6}
    memory.saw(view(person()), EXECUTOR)
    turn = people_turn(EXPLORE, [look(view(person()))], memory, LIMITS, attention_args=s1.attention_args)
    assert (turn.tool, turn.args) == ("set_attention", {"destination_id": "obj:person#1", "greet": True, "standoff_m": 1.6})
    turn = people_turn(HELLO, [look(view(person()))], social_people_seen(), LIMITS, attention_args=s1.attention_args)
    assert turn.args["greet"] is True  # a goal about them: the same greeting
    assert SystemOne(load_settings("sim"), RunStats(), None, memory).attention_args == {}  # the curious pet: plain calls


def engaged(decision: str, person_id: str = "obj:person#1") -> Step:
    block = {"decision": decision, "evidence": ["crouched down to me (1.2 m)"] if decision == INTERESTED else ["busy with the laptop"]}
    return Step("set_attention", {"destination_id": person_id, "greet": True}, {"result": {"state": "framed"}, "isError": False, "engagement": block})


def test_on_a_goal_about_someone_their_answer_ends_the_stretch_either_way() -> None:
    memory = social_people_seen()
    first = look(view(person()))
    yes = people_turn(HELLO, [first, engaged(INTERESTED)], memory, LIMITS)
    assert yes.kind == "report" and yes.text.endswith("They want to interact: crouched down to me (1.2 m).")
    no = people_turn(HELLO, [first, engaged(NOT_INTERESTED)], memory, LIMITS)
    assert no.kind == "report"
    assert "Success criteria not judged: the person does not want to interact (S1 rules)." in no.text
    assert no.text.endswith("They do not want to interact (busy with the laptop); the pet leaves them be for now.")
    # exploring: someone not interested does not end the stretch
    assert people_turn(EXPLORE, [first, engaged(NOT_INTERESTED)], memory, LIMITS).tool == LOOK


# --- the interest check on goals about people -----------------------------------------------------------


class FakeTool:
    def __init__(self, name: str, answer) -> None:
        self.name, self.answer, self.calls = name, answer, 0

    async def run_async(self, args, tool_context):
        self.calls += 1
        return self.answer(self.calls) if callable(self.answer) else self.answer


def mcp_result(payload: dict, image: bool = False) -> dict:
    content = [{"type": "text", "text": json.dumps(payload)}]
    if image:
        import base64

        content.append({"type": "image", "data": base64.b64encode(b"\xff\xd8jpeg").decode(), "mimeType": "image/jpeg"})
    return {"content": content, "isError": False}


class Reader:
    timeout_s = 1.0

    async def read(self, image, mime, context="", bbox=None):
        return CueReading(person_visible=True, facing="toward_me", posture="standing", gesture="waving", busy_with="", looking_at_me="yes", evidence="waving")


@pytest.mark.parametrize("social_dog", [True, False])
def test_the_social_dog_reads_people_it_set_out_to_greet(social_dog: bool) -> None:
    memory = social_people()
    memory.social.clock = __import__("time").time  # the check's own waits are real here (short window)
    memory.saw(view(person()), EXECUTOR)
    status = FakeTool("get_attention_status", mcp_result({"state": "framed", "target": "obj:person#1"}))
    looks = FakeTool("get_current_view", mcp_result(view(person()), image=True))
    toolset = SimpleNamespace(get_tools=lambda: asyncio.sleep(0, result=[status, looks]))
    settings = PeopleSettings(enabled=True, engage=True, social_dog=social_dog, engage_window_s=0.3, engage_look_every_s=0.1)
    wait = make_attention_wait(toolset, settings, memory, None, Reader())
    started = mcp_result({"state": "framed", "target": "obj:person#1"})
    context = SimpleNamespace(state={"current_goal": HELLO, "tick": 2})
    response = asyncio.run(wait(SimpleNamespace(name="set_attention"), {"destination_id": "obj:person#1", "greet": True}, context, started))
    assert ("engagement" in response) is social_dog  # the curious pet engages people on such goals already
    if social_dog:
        assert response["engagement"]["decision"] == INTERESTED


# --- one person, the robot's many ids ----------------------------------------------------------------------


def test_a_new_id_soon_after_someone_is_that_someone_unless_both_are_in_view() -> None:
    clock = Clock()
    memory = social_people(clock, same_person_s=600)
    [first] = memory.saw(view(person("obj:person#1")), EXECUTOR)
    memory.record_engagement(engagement_of("obj:person#1", NOT_INTERESTED))
    clock.t += 90  # they walked to the kitchen: the detector gives them a new id
    [again] = memory.saw(view(person("obj:person#2", 2.5)), EXECUTOR)
    assert (again.id, again.server_id, again.current_id) == ("obj:person#1", "obj:person#2", "obj:person#2")
    assert memory.key("obj:person#2") == "obj:person#1" and memory.server_id("obj:person#1") == "obj:person#2"
    assert memory.leaving_be("obj:person#2")  # still left be: no second greeting
    assert memory.to_react(EXECUTOR, EXPLORE, [again]) is None
    # two people in one view are two people
    clock.t += 5
    both = memory.saw(view(person("obj:person#2", 2.0), person("obj:person#3", 3.0, bbox=(0, 20, 100, 374))), EXECUTOR)
    assert [s.id for s in both] == ["obj:person#1", "obj:person#3"]
    # long after anyone was seen, a new id is a new person
    clock.t += 700
    [later] = memory.saw(view(person("obj:person#4")), EXECUTOR)
    assert later.id == "obj:person#4"


def test_without_same_person_s_every_id_is_its_own_person() -> None:
    clock = Clock()
    memory = social_people(clock)
    memory.saw(view(person("obj:person#1")), EXECUTOR)
    clock.t += 5
    [other] = memory.saw(view(person("obj:person#2")), EXECUTOR)
    assert other.id == "obj:person#2" and other.current_id == "" and memory.aliases == {}


def test_the_rules_call_the_robot_with_the_id_it_uses_now() -> None:
    clock = Clock()
    memory = social_people(clock, same_person_s=600)
    memory.saw(view(person("obj:person#1")), EXECUTOR)
    clock.t += 100
    memory.saw(view(SOFA), EXECUTOR)  # nobody in view now
    clock.t += 30
    nobody = look(view(SOFA))
    goal = HELLO
    memory.saw(view(person("obj:person#2", 3.0)), EXECUTOR)  # seen again, with a new id
    turn = people_turn(goal, [nobody], memory, LIMITS, attention_args={"greet": True})
    assert turn.args == {"destination_id": "obj:person#2", "greet": True}
    in_view = people_turn(goal, [look(view(person("obj:person#2", 3.0)))], memory, LIMITS)
    assert in_view.args == {"destination_id": "obj:person#2"}  # the target by who they are


def test_the_models_set_attention_goes_to_the_robot_with_the_id_it_uses_now() -> None:
    """Robot run 7: the goal named person#3, whom the robot had since given person#5; the model's
    set_attention on person#3 sent the robot searching for a track it no longer updated."""
    clock = Clock()
    memory = social_people(clock, same_person_s=600)
    memory.saw(view(person("obj:person#3", 2.0)), EXECUTOR)
    clock.t += 2
    memory.saw(view(person("obj:person#5", 1.0)), EXECUTOR)  # the same person, a new id
    clock.t += 20
    memory.saw(view(SOFA), EXECUTOR)  # out of view now
    before_tool = make_tool_budget_callback({"set_attention": 2}, people=memory)
    context = SimpleNamespace(invocation_id="tick-2")
    args = {"destination_id": "obj:person#3", "greet": True, "standoff_m": 0.9}
    assert before_tool(SimpleNamespace(name="set_attention"), args, context) is None
    assert args == {"destination_id": "obj:person#5", "greet": True, "standoff_m": 0.9}
    # an id in view goes as it is; so does one the brain never saw, and other tools' ids
    clock.t += 5
    memory.saw(view(person("obj:person#5", 1.2), person("obj:person#1", 2.0, bbox=(0, 20, 100, 374))), EXECUTOR)
    for asked in ("obj:person#5", "obj:person#1", "obj:person#9"):
        args = {"destination_id": asked}
        assert before_tool(SimpleNamespace(name="set_attention"), args, SimpleNamespace(invocation_id=f"tick-{asked}")) is None
        assert args == {"destination_id": asked}
    drive = {"destination_id": "obj:person#3"}
    assert make_tool_budget_callback({}, people=memory)(SimpleNamespace(name="set_nav_goal"), drive, context) is None
    assert drive == {"destination_id": "obj:person#3"}


def test_the_social_dog_does_not_turn_to_someone_it_leaves_be() -> None:
    """The live busy-person run through OpenRouter (2027-01-01): hemmed in at the table where the
    person worked, the model turned to them again 40 s after the pet decided to leave them be."""
    clock = Clock()
    memory = social_people(clock)
    memory.saw(view(person("obj:person_0", 0.7)), EXECUTOR)
    memory.record_engagement(engagement_of("obj:person_0", NOT_INTERESTED))
    call = SimpleNamespace(name="set_attention")
    before_tool = make_tool_budget_callback({"set_attention": 2}, people=memory, leave_be=True)
    refused = before_tool(call, {"destination_id": "obj:person_0"}, SimpleNamespace(invocation_id="tick-3"))
    assert refused["error"].startswith(f"{LEFT_BE_MARKER}: the pet leaves obj:person_0 be for now (not interested"), refused
    assert "go around them" in refused["error"] and is_budget_refusal(refused)  # the brain's own refusal
    # without the social dog (the step-3 experiments' setting) the model still may
    assert make_tool_budget_callback({"set_attention": 2}, people=memory)(call, {"destination_id": "obj:person_0"}, SimpleNamespace(invocation_id="tick-3")) is None
    # once the leave-be is over, the social dog may turn to them again
    clock.t += memory.social.leave_be_s("obj:person_0") + 1
    assert before_tool(call, {"destination_id": "obj:person_0"}, SimpleNamespace(invocation_id="tick-9")) is None


def engagement_of(person_id: str, decision: str):
    from gpt_pet.social import Engagement

    return Engagement(person_id=person_id, decision=decision, score=-3.0, cues=["busy"], evidence=["busy with a laptop"], watched_s=10.0, looks=5, readings=5, decided_by="window")


def test_the_check_keeps_watching_someone_whose_id_changes_mid_way() -> None:
    clock = Clock()
    ids = iter(["obj:person#1", "obj:person#1", "obj:person#2", "obj:person#2", "obj:person#2", "obj:person#2"])
    memory = social_people(clock, same_person_s=600)
    memory.saw(view(person("obj:person#1")), EXECUTOR)

    async def a_look():
        v = view(person(next(ids, "obj:person#2")))
        memory.saw(v, "engage")
        return v, b"jpeg", "image/jpeg"

    async def sleep(seconds: float) -> None:
        clock.t += seconds
        await asyncio.sleep(0)

    class Quiet:
        timeout_s = 1.0

        async def read(self, image, mime, context="", bbox=None):
            return CueReading(person_visible=True, facing="toward_me", posture="standing", gesture="none", busy_with="", looking_at_me="no", evidence="standing")

    result = asyncio.run(
        engage("obj:person#1", a_look, Quiet(), Track(), memory.social, window_s=6.0, look_every_s=2.0, clock=clock, sleep=sleep,
               same=lambda seen: memory.key(seen) == "obj:person#1")
    )
    assert all(d["visible"] for d in result.details)  # never "lost" because of the new id


# --- where they were -------------------------------------------------------------------------------------


def test_a_sighting_says_what_the_person_was_near() -> None:
    assert near_place(person(distance=1.6, bbox=(300, 20, 480, 374)), [person(distance=1.6, bbox=(300, 20, 480, 374)), SOFA, CHAIR], People().is_person) == "Sofa"
    far = {"id": "obj:tv#1", "label": "Television", "kind": "object", "distance_m": 4.0, "bbox": [400, 50, 480, 200]}
    assert near_place(person(distance=1.0, bbox=(0, 20, 60, 374)), [far], People().is_person) == ""  # nothing within 1.5 m
    [seen] = social_people().saw(view(person(distance=1.6, bbox=(300, 20, 480, 374)), SOFA), EXECUTOR)
    assert seen.near == "Sofa" and seen.words().endswith(", near the Sofa")


# --- arrivals --------------------------------------------------------------------------------------------


def test_an_arrival_with_people_is_a_start_not_the_end_of_the_stretch() -> None:
    memory = social_people_seen()
    to_sofa = {"result": {"destination_id": "obj:sofa#1", "label": "Sofa"}, "drive": {"outcome": "succeeded"}}
    to_person = {"result": {"destination_id": "obj:person#1", "label": "Person"}, "drive": {"outcome": "succeeded"}}
    assert meets_people(memory, HELLO, to_sofa)  # a goal about people: the rules take over
    assert meets_people(memory, EXPLORE, to_person)  # a drive to a person
    assert not meets_people(memory, EXPLORE, to_sofa) and not meets_people(None, HELLO, to_sofa)


def test_the_executor_of_a_social_dog_looks_for_people_through_doorways() -> None:
    settings = social_settings()
    brain = build_brain(settings)
    executor = build_executor(settings, brain.toolset, people=brain.people)
    assert SOCIAL_GUIDANCE.strip() in executor.instruction(None)
    curious = social_settings(social_dog=False)
    assert SOCIAL_GUIDANCE.strip() not in build_executor(curious, brain.toolset, people=brain.people).instruction(None)


# --- looking for people is not being with someone ------------------------------------------------------


def test_looking_for_people_still_reacts_to_whoever_comes_into_view() -> None:
    memory = social_people_seen()
    assert not memory.is_social(SEARCH) and not memory.is_social({**SEARCH, "kind": "find"})  # words alone: a search
    assert memory.is_social(HELLO) and memory.is_social({**SEARCH, "target_id": "obj:person#1"})
    turn = people_turn(SEARCH, [look(view(person()))], memory, LIMITS, attention_args={"greet": True})
    assert (turn.tool, turn.args) == ("set_attention", {"destination_id": "obj:person#1", "greet": True})
    curious = People(["Person"], clock=Clock())
    assert curious.is_social(SEARCH)  # the curious pet still reads the words


def test_on_a_goal_about_someone_the_rules_pass_over_others_left_be() -> None:
    clock = Clock()
    memory = social_people(clock)
    memory.saw(view(person("obj:person#2", 2.0)), EXECUTOR)
    memory.record_engagement(engagement_of("obj:person#2", NOT_INTERESTED))
    memory.saw(view(person("obj:person#1", 3.0)), EXECUTOR)
    only_them = look(view(person("obj:person#2", 2.0)))
    assert people_turn(HELLO, [only_them], memory, LIMITS) is None  # not the one it set out to greet
    both = look(view(person("obj:person#2", 2.0), person("obj:person#1", 3.0, bbox=(0, 20, 100, 374))))
    assert people_turn(HELLO, [both], memory, LIMITS).args == {"destination_id": "obj:person#1"}


def test_the_social_dog_names_the_kind_of_its_goals_and_people_it_met() -> None:
    from gpt_pet.agents.goal_setter import build_goal_setter
    from gpt_pet.goals import GoalDecision, TargetedGoalDecision

    settings = social_settings()
    assert build_goal_setter(settings, people=social_people()).output_schema is TargetedGoalDecision
    assert build_goal_setter(social_settings(social_dog=False), people=social_people()).output_schema is GoalDecision
    prompt = " ".join(render_goal_setter_prompt({}, settings, None, social_people()).split())
    assert 'kind: "find" while looking for people; "social" for a goal about someone the pet has met' in prompt
    brain = build_brain(settings)
    assert not brain.people.social_by_words
