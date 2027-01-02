"""Live: the knowledge-graph memory end to end on a real simulator, through `gpt-pet serve`'s own
service (gptpet-plans: Knowledge Graph Memory 01_01_2027, Step 5).

A person works at the dining table beside where the robot starts (FloorPlan_Train1_3; the humanoid
needs the simulator launched with AI2THOR_MCP_PERSON_PRELOAD=1, so this module launches its own on
a free port). The pet runs the sim profile with the robot's people and latency settings, a real
brain model, `[memory]` on and a throwaway Neo4j: 10 ticks with an extraction every step, then 10
with one every 3 steps, then 10 with the memory off. After each stop and the memory's drain:

- the session folder is complete: every tick is a step, and every view of a step has its frame;
- every step is in exactly one `memory.jsonl` line, in groups of `extract_every`, all synced;
- the graph has the session's steps and observations, a room, something LOCATED_IN a room, and
  every thing the model named is SEEN_IN one of the session's frames;
- the portal's broadcaster sent a `memory` event for every line;
- recording a step and queueing its extraction stays within milliseconds of the tick.

What the model says (the rooms, the things, whether a passageway connects two rooms, the person's
description) and the three runs' tick seconds are logged, never asserted.

Models: GPTPET_TEST_MODEL for the brain (default OpenRouter's Gemini 3.5 Flash), and
GPTPET_MEMORY_MODEL for the extraction (default real.ini's `[memory] model`).
"""
from __future__ import annotations

import asyncio
import json
import logging
import os
import statistics
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import pytest

from gpt_pet.experiment import BotConfig, bot_settings, call_tool, free_port
from gpt_pet.memory.extract import job_views
from gpt_pet.memory.graph import GraphClient
from gpt_pet.memory.session import MEMORY_FILE, STEPS_FILE, read_jsonl
from gpt_pet.server import Broadcaster, PetService
from gpt_pet.settings import Settings, load_settings
from gpt_pet.simlaunch import (
    DEFAULT_SCENE,
    ai2thor_mcp_dir,
    launch_mcp_server,
    stop_mcp_server,
)

pytestmark = [pytest.mark.live, pytest.mark.timeout(2700)]

log = logging.getLogger("gpt_pet.tests")

TICKS = 10
TICK_BUDGET_S = 150.0
"""The most one tick may take before the run counts as stuck."""
TABLE = "DiningTable|+01.41|+00.00|-01.60"
"""The dining table beside where the robot starts in FloorPlan_Train1_3."""
SIM_ENV = {"AI2THOR_MCP_PERSON_PRELOAD": "1", "AI2THOR_MCP_PERSON_DESCRIBE_MOTION": "0"}
BRAIN_MODEL = "openrouter/google/gemini-3.5-flash"
FALLBACK_MEMORY_MODEL = "openrouter/google/gemini-3.5-flash"
HOOK_MEAN_S = 0.05
"""Recording a step and queueing its extraction, per tick, on average (it is file appends)."""

TICK_SECONDS: dict[str, list[float]] = {}
"""Each run's tick seconds, for the comparison the last test logs."""


@pytest.fixture(scope="module")
def person_sim(tmp_path_factory: pytest.TempPathFactory) -> Any:
    """A fresh simulator with the humanoid person in it, on a free port (no other simulator on the
    machine is touched), stopped afterwards."""
    if not (ai2thor_mcp_dir() / "python" / "ai2thor_mcp" / "main.py").is_file():
        pytest.fail(f"the ai2thor-mcp checkout was not found at {ai2thor_mcp_dir()}")
    url = f"http://127.0.0.1:{free_port()}/mcp"
    process = launch_mcp_server(url, scene=DEFAULT_SCENE, log_path=tmp_path_factory.mktemp("person-sim") / "server.log", env=SIM_ENV)
    try:
        asyncio.run(call_tool(url, "get_current_view"))  # boots Unity
        asyncio.run(call_tool(url, "sim_person_spawn"))
        yield url
    finally:
        stop_mcp_server(process)


@pytest.fixture
def graph_env(neo4j: Any, monkeypatch: pytest.MonkeyPatch) -> str:
    """The throwaway Neo4j's URL, its credentials in the environment `GraphClient` reads."""
    url, password = neo4j
    monkeypatch.setenv("NEO4J_USERNAME", "neo4j")
    monkeypatch.setenv("NEO4J_PASSWORD", password)
    monkeypatch.setenv("NEO4J_DATABASE", "neo4j")
    return url


def pet_settings(sim_url: str, graph_url: str, root: Path, every: int, *, memory: bool) -> Settings:
    """The sim profile with the robot's people and latency settings and the memory as asked."""
    brain = os.environ.get("GPTPET_TEST_MODEL") or BRAIN_MODEL
    extraction = os.environ.get("GPTPET_MEMORY_MODEL") or load_settings("real").memory.model or FALLBACK_MEMORY_MODEL
    bot = BotConfig(
        name="memory_sim_live",
        overrides={
            "model": {"goal_setter": brain, "executor": brain, "executor_reasoning_effort": "low", "executor_image_detail": "low"},
            "s1": {"enabled": True, "rules_only": True, "unstuck_rule": True},
            "brain": {
                "default_goal": "look around this room and find out what is in it",
                "goal_delay_s": 0,
                "tick_delay_s": 0,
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
            "people": {"enabled": True, "watch": True, "engage": True, "social_dog": True},
            "memory": {"enabled": memory, "dir": str(root), "extract_every": every, "graph_url": graph_url, "model": extraction, "drain_s": 120},
        },
    )
    return bot_settings(bot, sim_url)


@dataclass
class Run:
    session: str
    directory: Path
    ticks: int
    tick_seconds: list[float]
    events: list[dict[str, Any]] = field(default_factory=list)
    hook_seconds: list[float] = field(default_factory=list)


def time_the_step_hook(recorder: Any, into: list[float]) -> None:
    """Time the recorder's real `tick` (the step record, steps.jsonl, the queued extraction)."""
    tick = recorder.tick

    def timed(result: Any, usage: Any = None) -> None:
        started = time.perf_counter()
        try:
            tick(result, usage=usage)
        finally:
            into.append(time.perf_counter() - started)

    recorder.tick = timed


async def run_pet(settings: Settings, sim_url: str) -> Run:
    """TICKS ticks of the pet through PetService, then a stop (which waits for the memory's drain)."""
    broadcaster = Broadcaster()
    frames = broadcaster.subscribe()
    await call_tool(sim_url, "sim_person_activity", {"kind": "object", "object_id": TABLE, "seconds": 900})
    service = PetService(settings, broadcaster, refresh_map=False)
    hook_seconds: list[float] = []
    await service.start()
    runtime = service.runtime
    assert runtime is not None
    session = runtime.session_id
    directory = service.trace.directory if service.trace is not None else Path()
    if settings.memory.enabled:
        assert service.trace is not None and service.memory_worker is not None
        time_the_step_hook(service.trace, hook_seconds)
    try:
        deadline = time.monotonic() + TICKS * TICK_BUDGET_S
        while runtime.last_tick is None or runtime.last_tick.number < TICKS:
            if runtime.ticks >= TICKS:
                runtime.pause()  # the last tick is running: no more after it
            task = service._task
            if task is not None and task.done():
                pytest.fail(f"the pet loop ended after {runtime.ticks} ticks: {task.exception()!r}")
            if time.monotonic() > deadline:
                pytest.fail(f"{runtime.ticks} ticks in {TICKS * TICK_BUDGET_S:.0f} s")
            await asyncio.sleep(0.5)
        runtime.pause()
        while runtime.running_tick or runtime.last_tick.number < runtime.ticks:
            await asyncio.sleep(0.5)
        ticks = runtime.last_tick.number
    finally:
        await service.stop()
    sent = []
    while not frames.empty():
        sent.append(frames.get_nowait())
    tick_seconds = [json.loads(f.data)["seconds"] for f in sent if f.event == "tick"]
    events = [json.loads(f.data) for f in sent if f.event == "memory"]
    return Run(session, Path(directory), ticks, tick_seconds, events, hook_seconds)


async def graph_facts(graph: GraphClient, session: str) -> dict[str, Any]:
    async def one(statement: str) -> list[dict[str, Any]]:
        return await graph.query(statement, {"s": session})

    return {
        "steps": (await one("MATCH (:Session {key: $s})-[:HAS_STEP]->(st:Step) RETURN count(st) AS n"))[0]["n"],
        "observations": (await one("MATCH (:Session {key: $s})-[:HAS_STEP]->(:Step)-[:SAW]->(o:Observation) RETURN count(DISTINCT o) AS n"))[0]["n"],
        "rooms": await one("MATCH (st:Step)-[:IN_ROOM]->(r:Room) WHERE st.session = $s RETURN DISTINCT r.key AS room, r.kind AS kind"),
        "located": await one(
            "MATCH (e:Entity)-[l:LOCATED_IN]->(r:Room) WHERE $s IN l.sessions "
            "RETURN e.key AS thing, labels(e) AS labels, e.category AS category, r.key AS room ORDER BY thing"
        ),
        "unseen": await one(
            "MATCH (e:Entity) WHERE $s IN e.sessions AND (e:Object OR e:Person) AND NOT EXISTS { (e)-[:SEEN_IN]->(:Observation) } "
            "RETURN e.key AS key"
        ),
        "people": await one(
            "MATCH (p:Person) WHERE $s IN p.sessions RETURN p.key AS key, p.appearance AS appearance, p.posture AS posture, p.activity AS activity"
        ),
        "connects": await one(
            "MATCH (p:Passageway)-[c:CONNECTS]->(r:Room) WHERE $s IN c.sessions RETURN p.key AS passage, collect(r.key) AS rooms"
        ),
        "relations": await one(
            "MATCH (a:Entity)-[x:NEAR|ON|USES]->(b:Entity) WHERE $s IN x.sessions RETURN a.key AS a, type(x) AS relation, b.key AS b"
        ),
    }


def check_session(run: Run, every: int) -> list[dict[str, Any]]:
    """The session folder and its memory lines; returns the lines."""
    steps = read_jsonl(run.directory / STEPS_FILE)
    assert [s["step"] for s in steps] == list(range(1, run.ticks + 1)), [s["step"] for s in steps]
    assert [s["tick"] for s in steps] == list(range(1, run.ticks + 1))
    views = job_views(steps)
    assert views, "ten ticks and not one view with a frame"
    missing = [v["frame"] for v in views if not (run.directory / v["frame"]).is_file()]
    assert not missing, missing
    lines = read_jsonl(run.directory / MEMORY_FILE)
    numbers = [s["step"] for s in steps]
    assert [line["steps"] for line in lines] == [numbers[i : i + every] for i in range(0, len(numbers), every)]
    assert all(line["synced"] for line in lines), [line.get("sync_error") for line in lines]
    answered = [line for line in lines if line["extracted"]]
    assert answered, [line.get("skipped") for line in lines]
    assert [event["n"] for event in run.events] == [line["n"] for line in lines]
    assert all(event["session"] == run.session for event in run.events)
    assert run.hook_seconds and statistics.fmean(run.hook_seconds) < HOOK_MEAN_S, run.hook_seconds
    log.info(
        "%s: %d ticks, %d views, %d extractions (%d answered, %s), $%.4f, tick hook mean %.1f ms max %.1f ms",
        run.session,
        run.ticks,
        len(views),
        len(lines),
        len(answered),
        [line.get("skipped") for line in lines if not line["extracted"]],
        sum(float(line.get("cost_usd") or 0) for line in lines),
        1000 * statistics.fmean(run.hook_seconds),
        1000 * max(run.hook_seconds),
    )
    return lines


async def check_graph(graph_url: str, run: Run, lines: list[dict[str, Any]]) -> None:
    graph = GraphClient(graph_url)
    try:
        facts = await graph_facts(graph, run.session)
    finally:
        await graph.close()
    steps = read_jsonl(run.directory / STEPS_FILE)
    assert facts["steps"] == len(steps)
    assert facts["observations"] == len(job_views(steps))
    assert facts["rooms"], "no step of the session is IN_ROOM a room"
    assert facts["located"], "nothing LOCATED_IN a room"
    assert not facts["unseen"], facts["unseen"]
    log.info("%s rooms: %s", run.session, facts["rooms"])
    log.info("%s located: %s", run.session, [(r["category"], r["room"]) for r in facts["located"]])
    log.info("%s people: %s", run.session, facts["people"])
    log.info("%s passageways connecting: %s", run.session, facts["connects"])
    log.info("%s relations: %s", run.session, facts["relations"])
    log.info("%s robot rooms per extraction: %s", run.session, [line.get("robot_room") for line in lines])


async def forget(graph_url: str, session: str) -> None:
    graph = GraphClient(graph_url)
    try:
        await graph.forget(session)
    finally:
        await graph.close()


@pytest.mark.parametrize("every", [1, 3])
def test_the_pet_records_its_session_and_fills_the_graph_as_it_runs(person_sim: str, graph_env: str, tmp_path: Path, every: int) -> None:
    run = asyncio.run(run_pet(pet_settings(person_sim, graph_env, tmp_path / "sessions", every, memory=True), person_sim))
    try:
        TICK_SECONDS[f"memory, every {every}"] = run.tick_seconds
        lines = check_session(run, every)
        asyncio.run(check_graph(graph_env, run, lines))
    finally:
        asyncio.run(forget(graph_env, run.session))


def test_the_same_ticks_with_the_memory_off(person_sim: str, graph_env: str, tmp_path: Path) -> None:
    """The comparison run: no session folder, no memory events; the three runs' tick seconds."""
    run = asyncio.run(run_pet(pet_settings(person_sim, graph_env, tmp_path / "sessions", 1, memory=False), person_sim))
    TICK_SECONDS["memory off"] = run.tick_seconds
    assert not run.events and not (tmp_path / "sessions").exists()
    for label, seconds in TICK_SECONDS.items():
        log.info("tick seconds, %s: median %.1f, mean %.1f (%d ticks)", label, statistics.median(seconds), statistics.fmean(seconds), len(seconds))
