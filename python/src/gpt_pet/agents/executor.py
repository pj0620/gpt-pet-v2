"""The executor: pursues the active goal with the robot's MCP tools and reports back.

Its input is the active goal record (JSON) handed over by the workflow; its output is a short
plain-text report stored in session state under `last_report` for the next goal-setter turn.

Tick latency is bounded deterministically: `ToolBudget` counts tool calls per invocation (one
tick) and refuses calls over the `[tool_limits]` caps with a message telling the model to stop
and report. The prompt asks for restraint; the budget guarantees it.

Drives cost no LLM calls: `set_nav_goal` returns to the model only once the drive has ended
(`gpt_pet.navwait`).

When the owner submits a goal mid-tick (`GoalInterrupt`), every further tool call is refused with
CANCEL_MARKER and a drive being waited out is stopped, so the tick ends within seconds.
"""
from __future__ import annotations

import inspect
import logging
import math
import re
from collections.abc import Callable, Mapping
from typing import TYPE_CHECKING, Any

from google.adk.agents.llm_agent import LlmAgent
from google.adk.models.llm_response import LlmResponse
from google.adk.tools.mcp_tool.mcp_toolset import McpToolset
from google.genai import types

from gpt_pet.agents.content import content_config, executor_settings
from gpt_pet.agents.models import agent_model
from gpt_pet.goals import REST_STATUS, STATE_CURRENT_GOAL, STATE_LAST_REPORT, STATE_TICK, GoalInterrupt
from gpt_pet.frames import FrameStore
from gpt_pet.mcp import make_media_callback
from gpt_pet.navwait import NULL_DRIVE_M, DriveWait, make_nav_wait_callback
from gpt_pet.people import ATTENTION_LIMITS, ATTENTION_TOOL, People, PersonWatch, make_attention_wait
from gpt_pet.places import FAILED_HERE_M
from gpt_pet.prompts import load_prompt
from gpt_pet.settings import BrainSettings, NavSettings, Settings

if TYPE_CHECKING:
    from gpt_pet.places import Place, Places
    from gpt_pet.stats import RunStats

EXECUTOR_NAME = "executor"
BUDGET_MARKER = "budget exhausted"
CANCEL_MARKER = "goal canceled"
HERE_MARKER = "already here"
FAILED_MARKER = "failed from here"
LEFT_BE_MARKER = "leaving them be"
DRIVE_TOOL = "set_nav_goal"
MOVE_TOOL = "do_move"
VIEW_TOOL = "get_current_view"
MOTION_TOOLS = ("do_rotate", "do_move", "do_look", DRIVE_TOOL)
"""`[brain] view_after_moves`: these return the view from where the robot then stands."""
NO_VIEW_OUTCOMES = ("timeout", "canceled", "error")
"""No view after a drive still running (timeout, or its status unknown) or stopped because the
owner replaced the goal."""
LOOK_UP_SENTENCE = re.compile(
    r'Call do_look\(direction="up"\) to see what a\s+person is doing or what is on a table, then get_current_view again\.'
)
"""executor.md's step 5 on looking up, which `[brain] sparing_looks` and `view_after_moves` reword."""
ALREADY_THERE_MARKER = "Already there"
RULE_TAG = "rule"
"""`custom_metadata` tag of a turn a brain rule answered instead of any model (`[brain] here_check`)."""
DESTINATION_ID = re.compile(r"\b(?:obj|psg):[\w#.|+\-]*\w")
"""A destination id in a goal's text: "obj:bed#3" and "psg:3" (the robot), "obj:Fridge|-01.50|+00.00|-00.70"
(the simulator)."""
VIEW_GUIDANCE = """

Every do_rotate, do_move, do_look and finished drive returns the view from where the robot then
stands ("view": its destinations and marks, with the camera image). Read it there; do not call
get_current_view after them."""
ARRIVAL_GUIDANCE = """
A drive that arrives ends your stretch: the brain reports it. Do any turn or look the goal needs
before that drive."""
PLACES_GUIDANCE = """

The pet remembers places. In a view, "here" marks destinations already within reach (a drive
there goes nowhere), "visited" marks ones reached on an earlier drive, and "failed" counts failed
drives there. Prefer destinations with none of these marks, and passages that lead somewhere
new. In your report, name the passages in view and their direction."""
TARGET_GUIDANCE = """
If the goal has a target_id, drive there first with set_nav_goal (the id stays valid even when
the place is out of view), unless a view marks it "here": then the pet is already there."""
FAILED_GUIDANCE = """
"failed_here" marks a destination a drive already failed to reach from this spot; a drive there
from here is refused."""
FAILURE_GUIDANCE = """

When a drive fails, do not drive to the same destination again from the same spot: back up
(do_move MoveBack 0.5) or turn, look again, and pick another destination or route."""

PEOPLE_GUIDANCE = """

People: a destination labeled Person is a person, and people move. To engage someone, call
set_attention with their id: the robot turns to them, tilts its camera for their distance and
walks up to about 1.3 m by itself, and the call returns once they are framed (or lost). Then
call get_current_view and say in your report what the person is doing: standing, walking or
sitting, gestures, what they hold, where they face. Describe only what the image shows clearly;
say "unclear" otherwise. While attention is on, do not call do_look, do_rotate or do_move:
attention aims and tilts the camera itself, and any of those ends it. Never drive to a person
with set_nav_goal; a drive ends attention too. A drive that ends "interrupted" was stopped
because a person came into view: look, and report them."""

ENGAGE_GUIDANCE = """

Whether someone wants to interact: turning to a person whose interest is unknown (set_attention)
also watches them for a few seconds; the set_attention response then has an "engagement" block:
"interested" (with what they did: waved, beckoned, crouched down, came over) or "not_interested"
(attention has ended; leave them be and carry on with the goal). To interact with someone who
wants to: set_attention with standoff_m 0.9 and greet true walks up close, looks up at them and
wiggles hello; with follow true the robot keeps up with them when they walk off (when they beckoned
and walk away, follow them). One set_attention call is enough: the robot keeps at it by itself, and
calling again only changes the options. Then get_current_view (more than once if they move) and
report how they respond: what they do, whether they keep looking at you, crouch, gesture or leave.
If they point at something, you may drive to it with set_nav_goal."""

SOCIAL_GUIDANCE = """

You are a social dog: people are what the pet looks for. When the goal is to look for people,
drive to doorways, openings and open floor that lead where the pet has not looked lately, not to
objects, and turn to look around once there (do_rotate). Never drive to an object just to look at
it. The brain greets people by itself when it turns to them."""
"""`[people] social_dog`."""

log = logging.getLogger("gpt_pet.executor")


class ToolBudget:
    """Per-invocation tool call counter with caps. Pure Python; no ADK state involved."""

    def __init__(self, limits: Mapping[str, int]) -> None:
        self.limits = dict(limits)
        self._invocation_id: str | None = None
        self._counts: dict[str, int] = {}

    def counts_for(self, invocation_id: str) -> dict[str, int]:
        if invocation_id != self._invocation_id:
            self._invocation_id = invocation_id
            self._counts = {}
        return self._counts

    def admit(self, invocation_id: str, tool_name: str) -> str | None:
        """Record one call. Returns None when allowed, otherwise the refusal message."""
        counts = self.counts_for(invocation_id)
        used = counts.get(tool_name, 0)
        limit = self.limits.get(tool_name)
        if limit is not None and used >= limit:
            return (
                f"{BUDGET_MARKER}: {tool_name} was already called {used} times this tick "
                f"(limit {limit}). Do not call it again; finish now and write your report."
            )
        counts[tool_name] = used + 1
        return None


def is_budget_refusal(response: Any) -> bool:
    """A call the brain's own guards refused: over the tool budget, or a drive to a place the
    robot is already at. The executor's caps working, not a tool failure."""
    if not isinstance(response, dict):
        return False
    error = str(response.get("error", ""))
    return any(marker in error for marker in (BUDGET_MARKER, HERE_MARKER, FAILED_MARKER, CANCEL_MARKER, LEFT_BE_MARKER))


def is_cancel_refusal(response: Any) -> bool:
    """A call refused because the owner canceled the goal this tick was working on."""
    return isinstance(response, dict) and CANCEL_MARKER in str(response.get("error", ""))


def cancel_refusal(reason: str) -> str:
    return f"{CANCEL_MARKER}: {reason}. Do not call any more tools; finish now and write your report."


def here_refusal(places: "Places", destination_id: str) -> str | None:
    """Why a drive to `destination_id` is refused: the robot is already there. None to allow."""
    if not places.is_here(destination_id):
        return None
    label = places.destinations[destination_id].label
    return (
        f"{HERE_MARKER}: {label} is within reach, so a drive there would go nowhere. Choose a "
        "destination not marked here, or turn to see more."
    )


def failed_refusal(places: "Places", destination_id: str) -> str | None:
    """Why a drive to `destination_id` is refused: one already failed from here. None to allow."""
    if not places.failed_guard:
        return None
    spot_m = places.failed_spot_m(destination_id)
    if spot_m is None:
        return None
    label = places.destinations[destination_id].label
    return (
        f"{FAILED_MARKER}: a drive to {label} already failed {spot_m:.2f} m from here. Move at least "
        f"{move_away_m(spot_m):.1f} m farther from that spot first (turning in place does not count), "
        "or choose another destination."
    )


def move_away_m(spot_m: float) -> float:
    """Pure: how much farther from a failed spot `spot_m` away the robot must get before a drive
    from there is allowed again, rounded up to 0.1 m with 5 cm to spare."""
    return max(0.1, math.ceil((FAILED_HERE_M - spot_m + 0.05) * 10 - 1e-9) / 10)


def left_be_refusal(people: People, person_id: str) -> str | None:
    """Why the brain refuses a set_attention on `person_id` (`[people] social_dog`): the pet leaves
    them be (the interest check found they do not want to interact, or they just did). None when
    it does not (that ends once they come up to the pet or wave, `People`). The rules never turn
    to them; a model did, in the social dog's live run through OpenRouter (2027-01-01): hemmed in
    at the table where they worked, it turned to them again instead of going around."""
    if not person_id or not people.leaving_be(person_id):
        return None
    why = people.social.person_line(people.key(person_id)) if people.social is not None else ""
    return (
        f"{LEFT_BE_MARKER}: the pet leaves {person_id} be for now{f' ({why})' if why else ''}. Do not turn to them "
        "again; carry on with the goal without them (if they are in the way, go around them or choose another destination)."
    )


def make_tool_budget_callback(
    limits: Mapping[str, int],
    places: "Places | None" = None,
    interrupt: GoalInterrupt | None = None,
    people: People | None = None,
    leave_be: bool = False,
):
    """`before_tool_callback` that enforces the caps and, with the places memory, refuses drives
    to where the robot already is (without spending a drive); a returned dict replaces the call.
    While `interrupt` is requested (the owner replaced the goal), every call is refused. With the
    people memory, a set_attention goes to the robot with the id it gave the person last
    (`People.server_id`): the models name people by the id they know them by, and the detector gives
    someone who moved a new one (robot run 7 turned to person#3 while they stood there as person#5,
    and searched for 5 s). With `leave_be` (`[people] social_dog`), a set_attention on someone the pet
    leaves be is refused (`left_be_refusal`)."""
    budget = ToolBudget(limits)

    def before_tool(tool, args, tool_context) -> dict[str, Any] | None:
        if interrupt is not None and interrupt.requested:
            refusal = cancel_refusal(interrupt.reason or "the owner canceled this goal")
            log.info("refused %s: %s", tool.name, refusal)
            return {"error": refusal}
        refusal = None
        if places is not None and tool.name == DRIVE_TOOL:
            destination_id = str((args or {}).get("destination_id") or "")
            refusal = here_refusal(places, destination_id) or failed_refusal(places, destination_id)
        if leave_be and people is not None and tool.name == ATTENTION_TOOL:
            refusal = left_be_refusal(people, str((args or {}).get("destination_id") or ""))
        refusal = refusal or budget.admit(tool_context.invocation_id, tool.name)
        if refusal is None:
            if people is not None and tool.name == ATTENTION_TOOL and isinstance(args, dict):
                requested = str(args.get("destination_id") or "")
                current = people.server_id(requested)
                if current != requested:  # the tool runs with these args: the model's call stays as it was
                    args["destination_id"] = current
                    log.info("set_attention on %s goes to the robot as %s (its latest id for them)", requested, current)
            return None
        log.info("refused %s: %s", tool.name, refusal)
        return {"error": refusal}

    return before_tool


def look_up_step(prompt: str, brain: BrainSettings) -> str:
    """Pure: executor.md with its look-up sentence reworded for `[brain] sparing_looks` (look up
    only for a person or a tabletop the goal names) and `view_after_moves` (do_look comes back
    with the view); as it is with neither."""
    if not (brain.sparing_looks or brain.view_after_moves):
        return prompt
    what = (
        "only to see what a person in view is doing, or what is on a table or counter the goal names;\n"
        "   never to explore or to inspect furniture"
        if brain.sparing_looks
        else "to see what a person is doing or what is on a table"
    )
    then = "its response carries the tilted view" if brain.view_after_moves else "then call get_current_view again"
    reworded, count = LOOK_UP_SENTENCE.subn(f'Call do_look(direction="up") {what}; {then}.', prompt, count=1)
    if count != 1:
        raise ValueError("executor.md no longer has the look-up sentence that [brain] sparing_looks rewords")
    return reworded


# --- goals already met (`[brain] here_check`) -----------------------------------------------


def goal_destination_ids(goal: Mapping[str, Any]) -> list[str]:
    """Pure: the destination ids a goal names (its target_id, then its text), each once, in order."""
    texts = [str(goal.get("goal") or ""), str(goal.get("success_criteria") or ""), *map(str, goal.get("sub_goals") or [])]
    found = [str(goal["target_id"])] if goal.get("target_id") else []
    for text in texts:
        found += DESTINATION_ID.findall(text)
    return list(dict.fromkeys(found))


def already_there(goal: Mapping[str, Any], places: "Places", tick: int) -> "list[Place] | None":
    """`[brain] here_check`: the places a goal new this tick is about, when the robot already
    stands within reach of every one (run 5 spent ticks 6 and 7 on "approach Bed" and "approach
    Wardrobe" from where they were: 0 m driven). None when the stretch should run: an older goal,
    a rest, no destination named, a passage (going through is not standing near it) or a person
    (people move) named, or anything named not within reach."""
    if goal.get("status") == REST_STATUS or goal.get("created_tick") != tick:
        return None
    ids = goal_destination_ids(goal)
    if not ids or any(not id_.startswith("obj:") for id_ in ids):
        return None
    found = [places.destinations.get(id_) for id_ in ids]
    for place in found:
        if place is None or place.kind == "passage" or place.label.lower() in places.people_labels or not places.is_here(place.id):
            return None
    return [place for place in found if place is not None]


def already_there_report(found: "list[Place]") -> str:
    """The stretch's report when the goal's places are already within reach (`already_there`)."""
    names = ", ".join(
        f"{place.label} ({place.id}" + (f", {place.distance_m:g} m away when last seen" if place.distance_m is not None else "") + ")"
        for place in found
    )
    it = "it" if len(found) == 1 else "them"
    return (
        f"{ALREADY_THERE_MARKER}: {names} {'is' if len(found) == 1 else 'are'} within reach of where the robot stands, "
        "so this stretch did nothing (brain rule: no tool was called).\n"
        "Final nav state: no drive.\n"
        f"Success criteria: met if they ask to reach or approach {it}; the robot neither moved nor looked. "
        "Choose a goal somewhere else."
    )


def _has_tool_calls(llm_request: Any) -> bool:
    return any(part.function_call is not None for content in llm_request.contents or [] for part in content.parts or [])


def make_before_model_callback(places: "Places | None", then: Callable[..., Any] | None = None):
    """The executor's `before_model_callback`: with the places memory, a goal whose places are
    already within reach ends before any model is called (`already_there`, checked on the
    stretch's first turn only); every other turn goes to `then` (System 1, when enabled)."""

    async def before_model(callback_context: Any, llm_request: Any) -> LlmResponse | None:
        if places is not None and not _has_tool_calls(llm_request):
            state = callback_context.state
            found = already_there(state.get(STATE_CURRENT_GOAL) or {}, places, int(state.get(STATE_TICK) or 0))
            if found:
                report = already_there_report(found)
                log.info("%s", report.splitlines()[0])
                return LlmResponse(
                    content=types.Content(role="model", parts=[types.Part(text=report)]),
                    custom_metadata={RULE_TAG: {"action": "already there"}},
                )
        if then is None:
            return None
        result = then(callback_context=callback_context, llm_request=llm_request)
        return await result if inspect.isawaitable(result) else result

    return before_model


# --- the view after a move (`[brain] view_after_moves`) and the end on arrival (`[brain] end_on_arrival`)


def wants_view(tool_name: str, response: Mapping[str, Any], interrupt: GoalInterrupt | None = None) -> bool:
    """Pure: whether the brain takes the view after this call: a move that ran (a failed one too:
    the robot may have moved part of the way) or a drive that ended, unless the owner is
    replacing the goal."""
    if tool_name not in MOTION_TOOLS or (interrupt is not None and interrupt.requested):
        return False
    if "error" in response and "result" not in response:  # refused by the brain, or the call raised
        return False
    if tool_name == DRIVE_TOOL:
        drive = response.get("drive")
        return isinstance(drive, Mapping) and drive.get("outcome") not in NO_VIEW_OUTCOMES
    return True


def arrived(tool_name: str, response: Mapping[str, Any]) -> bool:
    """Pure: a drive that succeeded and took the robot somewhere (not a null drive, whose
    destination was within reach already)."""
    if tool_name != DRIVE_TOOL:
        return False
    drive = response.get("drive")
    if not isinstance(drive, Mapping) or drive.get("outcome") != "succeeded":
        return False
    if str(drive.get("note") or "").startswith(ALREADY_THERE_MARKER):
        return False
    result = response.get("result") if isinstance(response.get("result"), Mapping) else {}
    path = result.get("path") if isinstance(result.get("path"), Mapping) else {}
    planned = path.get("length_m")
    return not (isinstance(planned, (int, float)) and planned < NULL_DRIVE_M)


def meets_people(people: People | None, goal: Any, response: Mapping[str, Any]) -> bool:
    """Whether a drive's arrival starts time with people instead of ending the stretch (`[people]`):
    the goal is about people, or the drive went to a person. The people rules take it from there
    (turn to them, greet, read whether they want to interact)."""
    if people is None:
        return False
    if people.is_social(goal if isinstance(goal, Mapping) else None):
        return True
    result = response.get("result") if isinstance(response.get("result"), Mapping) else {}
    return people.is_person({"label": str(result.get("label") or "")}) or people.key(str(result.get("destination_id") or "")) in people.last


def stretch_steps(tool_context: Any, args: Any, response: dict[str, Any]) -> list[Any]:
    """This stretch's tool calls and their responses (System 1's `Step`s), from the session's
    events of this invocation, with `response` as the answer to the drive still being answered."""
    from gpt_pet.s1 import DRIVE, Step, tool_steps

    session = getattr(tool_context, "session", None)
    invocation = getattr(tool_context, "invocation_id", None)
    contents = [
        event.content
        for event in getattr(session, "events", None) or []
        if event.invocation_id == invocation and event.author == EXECUTOR_NAME and event.content is not None
    ]
    steps = tool_steps(contents)
    pending = next((step for step in reversed(steps) if step.name == DRIVE and step.response is None), None)
    if pending is None:
        steps.append(Step(DRIVE, dict(args or {}), response))
    else:
        pending.response = response
    return steps


def arrival_report(steps: list[Any], goal: Mapping[str, Any] | None = None, *, marks: bool = False) -> str:
    """The report of a stretch that a drive's arrival ended (`[brain] end_on_arrival`), in the
    executor's four lines, written by the brain from the steps and the arrival view. When the
    goal names the place the drive reached (by id or label), the last line says so."""
    from gpt_pet.s1 import DRIVE, LOOK, describe, goal_words, latest_view, named_in_goal, sightings

    in_view = ", ".join(sightings(latest_view(steps), marks=marks)) or "nothing notable"
    did = "; ".join(describe(step) for step in steps if step.name != LOOK) or "drove"
    drive = next((step for step in reversed(steps) if step.name == DRIVE), None)
    result = drive.result if drive is not None and isinstance(drive.result, dict) else {}
    reached = {"id": result.get("destination_id") or (drive.args.get("destination_id") if drive else None), "label": result.get("label")}
    named = bool(goal) and (
        (reached["id"] is not None and str(reached["id"]) in goal_destination_ids(goal or {})) or named_in_goal(reached, goal_words(goal or {}))
    )
    if named:
        verdict = (
            f"Success criteria: likely met: the drive to {reached['label'] or reached['id']}, which the goal names, arrived "
            "(brain rule; judge from what was seen)."
        )
    else:
        verdict = "Success criteria not judged: the drive arrived, which ends the stretch (brain rule); judge them from what was seen."
    return f"Saw: {in_view}.\nDid: {did}.\nFinal nav state: succeeded.\n{verdict}"


def make_after_tool_callback(
    toolset: McpToolset,
    nav: NavSettings,
    frames: FrameStore | None = None,
    places: "Places | None" = None,
    on_drive: Callable[[DriveWait], None] | None = None,
    interrupt: GoalInterrupt | None = None,
    people: People | None = None,
    watch: PersonWatch | None = None,
    attention_wait_s: float = 15.0,
    people_settings: Any = None,
    reader: Any = None,
    brain: BrainSettings | None = None,
):
    """The executor's one `after_tool_callback`: the drive wait (set_nav_goal returns once the
    drive is over), else the media conversion, then the places memory, which learns from the
    shaped response and marks it. One composed callback, because ADK uses the first after-tool
    callback that returns something: a separate observer would never see a waited-out drive.

    With `[brain] view_after_moves`, a move (do_rotate, do_move, do_look, a drive that ended)
    comes back with the view from where it left the robot ("view", and its image), taken by the
    brain: run 5 spent 15 of its 26 views on the model asking for one right after a move. With
    `[brain] end_on_arrival`, a drive that arrives ends the stretch: the brain writes the report
    from the stretch's steps and the arrival view, and no model is called again."""
    wait_out_drive = make_nav_wait_callback(toolset, nav, on_drive, interrupt, watch)
    wait_for_attention = None
    if people is not None:
        from gpt_pet.settings import PeopleSettings

        wait_for_attention = make_attention_wait(
            toolset, people_settings or PeopleSettings(attention_wait_s=attention_wait_s), people, interrupt, reader, watch
        )
    media = make_media_callback(frames)
    view_after = brain is not None and brain.view_after_moves
    end_on_arrival = brain is not None and brain.end_on_arrival

    async def observe(response: Any) -> None:
        """What every view the executor reads goes through besides the places memory: the people
        memory (and the cue reader)."""
        if people is None or not isinstance(response, dict) or response.get("isError"):
            return
        view = response.get("result") if isinstance(response.get("result"), dict) else None
        people.saw(view, "executor")
        if people.reader is not None:
            parts = response.get("media") or []
            blob = getattr(parts[0], "inline_data", None) if parts else None
            if blob is not None and blob.data:
                await people.glance(view, bytes(blob.data), blob.mime_type)

    async def take_view(tool_context: Any, tick: int) -> dict[str, Any] | None:
        """The brain's own get_current_view, shaped like one the model asked for (frame stored,
        people noted, places marked); None when it failed. Outside the flow: no event, no budget."""
        tools = await toolset.get_tools()
        view_tool = next((t for t in tools if t.name == VIEW_TOOL), None)
        if view_tool is None:
            log.warning("%s is not available; the move returns without a view", VIEW_TOOL)
            return None
        try:
            raw = await view_tool.run_async(args={}, tool_context=tool_context)
        except Exception as exc:  # noqa: BLE001 - a missed view never fails the move
            log.warning("the view after the move failed: %s", exc)
            return None
        shaped = media(view_tool, {}, tool_context, raw)
        if not isinstance(shaped, dict) or shaped.get("isError") or not isinstance(shaped.get("result"), dict):
            log.warning("the view after the move failed: %.200r", shaped.get("result") if isinstance(shaped, dict) else raw)
            return None
        await observe(shaped)
        return places.remember(VIEW_TOOL, {}, shaped, tick) if places is not None else shaped

    async def after_tool(tool: Any, args: Any, tool_context: Any, tool_response: Any) -> dict[str, Any] | None:
        name = str(getattr(tool, "name", ""))
        response = await wait_out_drive(tool, args, tool_context, tool_response)
        if response is None and wait_for_attention is not None:
            response = await wait_for_attention(tool, args, tool_context, tool_response)
        if response is None:
            response = media(tool, args, tool_context, tool_response)
        if name == VIEW_TOOL:
            await observe(response)
        if not isinstance(response, dict):
            return response
        tick = int(tool_context.state.get(STATE_TICK) or 0)
        if people is not None and not response.get("isError"):
            drive = response.get("drive")
            if name == DRIVE_TOOL and isinstance(drive, Mapping) and drive.get("outcome") in ("failed", "error"):
                final = drive.get("final_status")
                people.note_blocked(final.get("reason") if isinstance(final, Mapping) else None)
            elif name == MOVE_TOOL:
                people.note_blocked(response.get("result"))
        if places is not None:
            response = places.remember(name, args, response, tick)
        ends = end_on_arrival and arrived(name, response) and not meets_people(people, tool_context.state.get(STATE_CURRENT_GOAL), response)
        if (view_after or ends) and wants_view(name, response, interrupt):
            view = await take_view(tool_context, tick)
            if view is not None:
                response = {**response, "view": view["result"], **({"media": view["media"]} if view.get("media") else {})}
        if ends:
            goal = tool_context.state.get(STATE_CURRENT_GOAL)
            report = arrival_report(stretch_steps(tool_context, args, response), goal if isinstance(goal, Mapping) else None, marks=places is not None)
            tool_context.state[STATE_LAST_REPORT] = report
            tool_context.actions.skip_summarization = True  # the response is the stretch's last event
            log.info("the drive arrived; the stretch ends: %s", report.replace("\n", " | "))
            response = {**response, "report": report}
        return response

    return after_tool


def build_executor(
    settings: Settings,
    toolset: McpToolset,
    frames: FrameStore | None = None,
    stats: "RunStats | None" = None,
    before_model_callback: Callable[..., Any] | None = None,
    on_model_error_callback: Callable[..., Any] | None = None,
    places: "Places | None" = None,
    interrupt: GoalInterrupt | None = None,
    people: People | None = None,
    watch: PersonWatch | None = None,
    reader: Any = None,
) -> LlmAgent:
    """`before_model_callback` is System 1 (`gpt_pet.s1`), when enabled (with `[brain]
    here_check`, behind the already-there rule); `on_model_error_callback` stands in for a failed
    Gemini call (`gpt_pet.agents.fallbacks`); `places` is the pet's memory of places (`[brain]
    places_memory`), which marks every view; `interrupt` ends the tick early when the owner
    replaces the goal. The model takes `[model] executor_reasoning_effort` and
    `executor_image_detail` when they are set."""
    prompt = look_up_step(load_prompt("executor"), settings.brain)
    if places is not None:
        prompt += PLACES_GUIDANCE + (TARGET_GUIDANCE if settings.brain.map_for_goals else "")
        prompt += FAILED_GUIDANCE if settings.brain.failed_guard else ""
    if settings.brain.failure_guidance:
        prompt += FAILURE_GUIDANCE
    if people is not None:
        prompt += PEOPLE_GUIDANCE
        if people.social is not None:
            prompt += ENGAGE_GUIDANCE
        if settings.people.social_dog:
            prompt += SOCIAL_GUIDANCE
    if settings.brain.view_after_moves:
        prompt += VIEW_GUIDANCE + (ARRIVAL_GUIDANCE if settings.brain.end_on_arrival else "")
    elif settings.brain.end_on_arrival:
        prompt += "\n" + ARRIVAL_GUIDANCE
    limits = {**ATTENTION_LIMITS, **settings.tool_limits} if people is not None else dict(settings.tool_limits)
    on_drive = stats.record_drive if stats is not None else None
    model = executor_settings(settings.model)
    if settings.brain.here_check and places is not None:
        before_model_callback = make_before_model_callback(places, before_model_callback)

    def instruction(ctx) -> str:  # callable: bypasses `{key}` state templating
        return prompt

    return LlmAgent(
        name=EXECUTOR_NAME,
        model=agent_model(settings.model.executor, model),
        description="Executes the current goal with the robot's tools and reports what happened.",
        instruction=instruction,
        tools=[toolset],
        before_tool_callback=make_tool_budget_callback(limits, places, interrupt, people, leave_be=settings.people.social_dog),
        after_tool_callback=make_after_tool_callback(
            toolset, settings.nav, frames, places, on_drive, interrupt, people, watch, settings.people.attention_wait_s,
            settings.people, reader, settings.brain,
        ),
        output_key=STATE_LAST_REPORT,
        include_contents="none",
        generate_content_config=content_config(model, settings.model.executor),
        before_model_callback=before_model_callback,
        on_model_error_callback=on_model_error_callback,
    )
