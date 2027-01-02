"""Live: the knowledge-graph memory against the real extraction model, a real Neo4j and the real
portal routes (gptpet-plans: Knowledge Graph Memory 01_01_2027).

- The model: three frames robot run 8 really saw (python/traces, on the Mac that recorded it)
  come back as ontology-valid facts. Structure only, never which answer.
- Neo4j: a throwaway container (the `neo4j` fixture in tests/live/conftest.py). A real extraction
  of run 8's ticks 10-12 is written, read back (a LOCATED_IN path), synced again with no change,
  and forgotten.
- The portal: /api/memory/sessions, graph, node and frames on that graph; a path out of a
  session's frames/ is a 404.
"""
from __future__ import annotations

import asyncio
import json
import os
import shutil
import time
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient

from gpt_pet.memory.extract import (
    Extractor,
    Job,
    MemoryWorker,
    extraction_model,
    job_views,
    mime_of,
    pick_frames,
    replay,
    request_parts,
    request_text,
)
from gpt_pet.memory.graph import GraphClient
from gpt_pet.memory.ontology import Extraction, allowed, validate
from gpt_pet.memory.resolve import MemoryIndex, markers_for
from gpt_pet.memory.session import (
    MEMORY_FILE,
    STEPS_FILE,
    load_session,
    python_dir,
    read_jsonl,
    steps_from_records,
)
from gpt_pet.settings import Settings, load_settings

pytestmark = [pytest.mark.live, pytest.mark.timeout(600)]

DATA = Path(__file__).parents[1] / "data" / "memory"
RUN8 = python_dir() / "traces" / "run-20270101T034911Z"
DEFAULT_MODEL = "openrouter/google/gemini-3.5-flash-lite"


def memory_settings() -> Settings:
    settings = load_settings("real")
    model = os.environ.get("GPTPET_MEMORY_MODEL") or settings.memory.model or DEFAULT_MODEL
    return settings.model_copy(update={"memory": settings.memory.model_copy(update={"model": model})})


def need_run8() -> None:
    if not (RUN8 / "frames").is_dir():
        pytest.skip(f"robot run 8's frames are not on this machine ({RUN8})")


def test_the_extraction_model_turns_three_run8_frames_into_ontology_facts() -> None:
    need_run8()
    settings = memory_settings()
    session = load_session(RUN8)
    step = next(s for s in session.steps if s["step"] == 11)
    picked = pick_frames(job_views([step]), 3)
    assert len(picked) == 3
    markers = markers_for(picked, session.id)
    text, frames = request_text([step], picked, markers, [], "")
    images = [((RUN8 / v["frame"]).read_bytes(), mime_of(v["frame"])) for v in picked]
    name, model_settings = extraction_model(settings)
    call = asyncio.run(Extractor(name, model_settings, timeout_s=settings.memory.timeout_s).extract(request_parts(text, frames, images)))
    assert call.error is None, call.error
    assert isinstance(call.answer, Extraction) and call.usage["input"] > 0
    facts = validate(call.answer, markers, [], min_confidence=settings.memory.min_confidence)
    assert facts.robot_room is not None
    assert facts.things, "three frames of a living room and a person, and no thing"
    ids = {m.id for m in markers}
    assert all(t.marker is None or t.marker.id in ids for t in facts.things)
    labels = {t.ref: t.label for t in facts.things}
    assert all(allowed(r.relation, labels[r.subject], labels[r.object]) for r in facts.relations)
    print(f"{name}: {call.seconds} s, ${call.cost_usd}, room={facts.robot_room.kind}, {facts.counts()}")


def make_session(directory: Path, session_id: str) -> dict[str, Any]:
    """Run 8's ticks 10-12 as a session folder: its records, its steps, and the frames they name."""
    meta = json.loads((DATA / "meta.json").read_text(encoding="utf-8")) | {"run_id": session_id, "source": "test_memory_live"}
    (directory / "frames").mkdir(parents=True)
    (directory / "meta.json").write_text(json.dumps(meta), encoding="utf-8")
    shutil.copyfile(DATA / "run8-ticks10-12.jsonl", directory / "trace.jsonl")
    steps = steps_from_records(read_jsonl(directory / "trace.jsonl"), started_at=meta["started_at"], session=session_id)
    with (directory / STEPS_FILE).open("w", encoding="utf-8") as handle:
        for step in steps:
            handle.write(json.dumps(step) + "\n")
    for view in job_views(steps):
        shutil.copyfile(RUN8 / view["frame"], directory / view["frame"])
    return meta


async def scoped_count(graph: GraphClient, session: str) -> int:
    rows = await graph.query(
        "MATCH (n) WHERE n.key = $s OR n.session = $s OR $s IN coalesce(n.sessions, []) RETURN count(n) AS n", {"s": session}
    )
    return int(rows[0]["n"])


def test_a_session_goes_into_neo4j_reads_back_syncs_again_unchanged_and_is_forgotten(neo4j: Any, tmp_path: Path) -> None:
    need_run8()
    url, password = neo4j
    settings = memory_settings()
    session_id = f"test-memory-{int(time.time())}"
    directory = tmp_path / session_id
    meta = make_session(directory, session_id)

    async def scenario() -> None:
        graph = GraphClient(url, password=password)
        before = await graph.counts()
        name, model_settings = extraction_model(settings)
        worker = MemoryWorker(
            settings.memory.model_copy(update={"extract_every": 3}),
            directory,
            meta,
            extractor=Extractor(name, model_settings, timeout_s=settings.memory.timeout_s),
            graph=graph,
        )
        worker.known_loaded = True  # a cold memory: nothing the graph knew before may be matched
        line = await worker.process(Job(load_session(directory).steps))
        assert line["extracted"] and line["synced"], line.get("skipped") or line.get("sync_error")
        assert line["steps"] == [1, 2, 3] and len(line["frames"]) <= settings.memory.max_frames
        assert read_jsonl(directory / MEMORY_FILE)[0]["n"] == 1
        located = await graph.query(
            "MATCH (e:Entity)-[l:LOCATED_IN]->(r:Room) WHERE $s IN e.sessions AND $s IN l.sessions "
            "MATCH (e)-[:SEEN_IN]->(o:Observation)<-[:SAW]-(st:Step)<-[:HAS_STEP]-(:Session {key: $s}) "
            "RETURN e.key AS thing, r.key AS room, o.file AS frame, st.tick AS tick LIMIT 5",
            {"s": session_id},
        )
        assert located, "no thing LOCATED_IN a room, seen in one of the session's frames"
        assert all(row["frame"].startswith("frames/") for row in located)
        once = await graph.counts()
        rows, left = replay(load_session(directory), MemoryIndex(), min_confidence=settings.memory.min_confidence)
        assert left == []
        await graph.write(rows)
        assert await graph.counts() == once, "a second sync changed the graph"
        await graph.forget(session_id)
        assert await scoped_count(graph, session_id) == 0
        assert await graph.counts() == before
        await graph.close()

    try:
        asyncio.run(scenario())
    finally:
        asyncio.run(forget(url, password, session_id))


async def forget(url: str, password: str, session_id: str) -> None:
    cleanup = GraphClient(url, password=password)
    await cleanup.forget(session_id)
    await cleanup.close()


def test_the_portal_memory_routes_read_the_graph_and_serve_only_session_frames(neo4j: Any, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    need_run8()
    url, password = neo4j
    settings = memory_settings()
    session_id = f"test-portal-{int(time.time())}"
    root = tmp_path / "sessions"
    meta = make_session(root / session_id, session_id)

    async def write() -> None:
        graph = GraphClient(url, password=password)
        name, model_settings = extraction_model(settings)
        worker = MemoryWorker(settings.memory, root / session_id, meta, extractor=Extractor(name, model_settings, timeout_s=settings.memory.timeout_s), graph=graph)
        worker.known_loaded = True
        line = await worker.process(Job(load_session(root / session_id).steps[1:2]))
        assert line["synced"], line.get("sync_error")
        await graph.close()

    try:
        asyncio.run(write())
        portal_checks(url, password, settings, root, session_id, monkeypatch)
    finally:
        asyncio.run(forget(url, password, session_id))


def portal_checks(url: str, password: str, settings: Settings, root: Path, session_id: str, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("NEO4J_PASSWORD", password)
    monkeypatch.setenv("NEO4J_USERNAME", "neo4j")
    monkeypatch.setenv("NEO4J_DATABASE", "neo4j")
    from gpt_pet.server import create_app

    app_settings = settings.model_copy(update={"memory": settings.memory.model_copy(update={"graph_url": url, "dir": str(root)})})
    client = TestClient(create_app(app_settings, start_paused=True, refresh_map=False))  # no lifespan: no pet loop
    sessions = client.get("/api/memory/sessions").json()
    assert sessions["graph"] is True and [s["id"] for s in sessions["sessions"]] == [session_id] and sessions["current"] is None
    assert sessions["sessions"][0]["steps"] == 3 and sessions["sessions"][0]["answered"] == 1
    graph = client.get("/api/memory/graph", params={"session": session_id}).json()
    assert graph["available"] is True and graph["error"] is None
    labels = {n["label"] for n in graph["nodes"]}
    assert "Room" in labels and "Robot" in labels, labels
    keys = {n["key"] for n in graph["nodes"]}
    assert all(e["from"] in keys and e["to"] in keys for e in graph["edges"])
    thing = next(n for n in graph["nodes"] if n["label"] in ("Object", "Person"))  # the model's, so seen in a frame
    detail = client.get(f"/api/memory/node/{thing['key']}").json()
    assert detail["node"]["key"] == thing["key"] and detail["frames"], detail
    frame = next(f for f in detail["frames"] if f["session"] == session_id)
    image = client.get(f"/api/memory/frames/{frame['session']}/{frame['file']}")
    assert image.status_code == 200 and image.headers["content-type"] == "image/jpeg" and len(image.content) > 1000
    assert client.get(f"/api/memory/frames/{session_id}/meta.json").status_code == 404
    assert client.get(f"/api/memory/frames/{session_id}/frames%2F..%2Fmeta.json").status_code == 404
    assert client.get("/api/memory/node/object:no-such-thing").status_code == 404
    everything = client.get("/api/memory/graph", params={"session": "all"}).json()
    assert everything["available"] and len(everything["nodes"]) >= len(graph["nodes"])
