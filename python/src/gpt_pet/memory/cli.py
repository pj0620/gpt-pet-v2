"""`gpt-pet memory ...`: the knowledge-graph memory from the command line.

    gpt-pet memory import TRACE_DIR...        recorded traces in as sessions (frames, steps)
    gpt-pet memory extract SESSION...|--all   extract the steps no extraction covers yet
    gpt-pet memory sync SESSION...|--all      rebuild the graph from the sessions (no model)
    gpt-pet memory stats                      the graph's counts and the sessions
    gpt-pet memory forget SESSION             take a session out of the graph (the folder stays)

A SESSION is a session folder, or the name of one under `[memory] dir`.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import shutil
import time
from pathlib import Path
from typing import Any

from gpt_pet.memory.extract import (
    Extractor,
    Job,
    MemoryWorker,
    extraction_model,
    replay,
    row_counts,
)
from gpt_pet.memory.graph import GraphClient, GraphError
from gpt_pet.memory.resolve import MemoryIndex
from gpt_pet.memory.session import (
    MEMORY_FILE,
    import_trace,
    load_session,
    memory_root,
    session_dirs,
)
from gpt_pet.settings import Settings, load_settings


def add_parser(commands: Any) -> None:
    memory = commands.add_parser("memory", help="the knowledge-graph memory: import, extract, sync, stats, forget (gpt_pet.memory)")
    memory.add_argument("--profile", choices=["sim", "real"], default="real", help="settings profile for [memory] (default: real)")
    memory.add_argument("--graph", default=None, help="Neo4j URL (default: [memory] graph_url); 'none' for no graph")
    memory.add_argument("--dir", default=None, help="the session folders (default: [memory] dir)")
    sub = memory.add_subparsers(dest="memory_command", required=True)
    imp = sub.add_parser("import", help="copy recorded traces into the memory as sessions")
    imp.add_argument("traces", nargs="+", type=Path)
    ext = sub.add_parser("extract", help="extract the steps of sessions that no extraction covers yet")
    ext.add_argument("sessions", nargs="*")
    ext.add_argument("--all", action="store_true", help="every session, oldest first")
    ext.add_argument("--model", default="", help="the extraction model (default: [memory] model, else the executor's)")
    ext.add_argument("--every", type=int, default=None, help="steps per extraction (default: [memory] extract_every, at least 1)")
    ext.add_argument("--force", action="store_true", help="extract every step again (the old memory.jsonl is kept as a .bak)")
    syn = sub.add_parser("sync", help="write sessions to the graph again from their memory.jsonl (no model)")
    syn.add_argument("sessions", nargs="*")
    syn.add_argument("--all", action="store_true", help="every session, oldest first")
    sub.add_parser("stats", help="the graph's counts and the sessions")
    forget = sub.add_parser("forget", help="take a session out of the graph")
    forget.add_argument("session")


def _graph(settings: Settings, override: str | None) -> GraphClient | None:
    if override is not None:
        return None if override.lower() == "none" else GraphClient(override)
    return GraphClient.from_settings(settings.memory)


def _session_paths(settings: Settings, names: list[str], every: bool) -> list[Path]:
    root = memory_root(settings.memory)
    if every:
        return session_dirs(root)
    paths = []
    for name in names:
        path = Path(name)
        if not path.is_dir():
            path = root / name
        if not path.is_dir():
            raise SystemExit(f"no session {name} (looked in {root})")
        paths.append(path)
    return paths


def _covered(lines: list[dict[str, Any]]) -> set[int]:
    """Steps an extraction already answered for (or that had nothing to look at)."""
    done: set[int] = set()
    for line in lines:
        if line.get("extracted") or line.get("skipped") == "no frames":
            done.update(int(n) for n in line.get("steps") or [])
    return done


def _jobs(steps: list[dict[str, Any]], every: int) -> list[list[dict[str, Any]]]:
    """Consecutive steps in groups of `every` (a gap in the step numbers starts a new group)."""
    jobs: list[list[dict[str, Any]]] = []
    for step in steps:
        if jobs and len(jobs[-1]) < every and int(jobs[-1][-1]["step"]) + 1 == int(step["step"]):
            jobs[-1].append(step)
        else:
            jobs.append([step])
    return jobs


async def _extract(settings: Settings, args: argparse.Namespace) -> int:
    graph = _graph(settings, args.graph)
    name, model_settings = extraction_model(settings, args.model)
    every = max(1, args.every if args.every is not None else settings.memory.extract_every)
    shared = MemoryIndex()
    if graph is not None:
        try:
            shared.learn(await graph.known_entities())
        except GraphError as exc:
            print(f"graph: {exc} (extracting without it)")
            graph = None
    try:
        for path in _session_paths(settings, args.sessions, args.all):
            if args.force and (path / MEMORY_FILE).is_file():
                backup = path / f"{MEMORY_FILE}.{time.strftime('%Y%m%dT%H%M%S')}.bak"
                shutil.move(path / MEMORY_FILE, backup)
                print(f"{path.name}: kept the old extractions as {backup.name}")
            session = load_session(path)
            index = MemoryIndex(entities=dict(shared.entities))
            replay(session, index, min_confidence=settings.memory.min_confidence)
            done = _covered(session.extractions)
            todo = [step for step in session.steps if int(step.get("step") or 0) not in done]
            if not todo:
                print(f"{session.id}: every step is extracted")
                continue
            extractor = Extractor(name, model_settings, timeout_s=settings.memory.timeout_s)
            worker = MemoryWorker(settings.memory, path, session.meta, extractor=extractor, graph=graph, index=index, person_labels=settings.people.labels)
            worker.known_loaded = True
            started = time.monotonic()
            for steps in _jobs(todo, every):
                line = await worker.process(Job(steps))
                counts = line.get("counts") or {}
                print(
                    f"{session.id} steps {line['steps']}: "
                    + (
                        f"{line['seconds']:.1f} s ${line['cost_usd'] or 0:.4f} room={line['robot_room'] or '?'} things={counts.get('things')} "
                        f"relations={counts.get('relations')} nothing={counts.get('nothing')} rejects={counts.get('rejects')}"
                        if line["extracted"]
                        else f"not extracted ({line['skipped']})"
                    )
                    + ("" if line["synced"] or graph is None else f" NOT SYNCED: {line['sync_error']}")
                )
            shared.learn(index.entities.values())
            print(f"{session.id}: {len(todo)} steps in {time.monotonic() - started:.0f} s, ${worker.cost_usd:.3f}, {worker.failed} failed")
    finally:
        if graph is not None:
            await graph.close()
    return 0


async def _sync(settings: Settings, args: argparse.Namespace) -> int:
    graph = _graph(settings, args.graph)
    if graph is None:
        raise SystemExit("no graph: set [memory] graph_url or pass --graph URL")
    shared = MemoryIndex()
    try:
        for path in _session_paths(settings, args.sessions, args.all):
            session = load_session(path)
            index = MemoryIndex(entities=dict(shared.entities))
            rows, left = replay(session, index, min_confidence=settings.memory.min_confidence)
            statements = await graph.write(rows)
            shared.learn(index.entities.values())
            _mark_synced(path)
            print(f"{session.id}: {statements} statements, {row_counts(rows)}" + (f"; {len(left)} steps without an extraction" if left else ""))
    finally:
        await graph.close()
    return 0


def _mark_synced(path: Path) -> None:
    """After a sync: every extraction of the session is in the graph."""
    memory = path / MEMORY_FILE
    if not memory.is_file():
        return
    lines = [json.loads(line) for line in memory.read_text(encoding="utf-8").splitlines() if line.strip()]
    if all(line.get("synced") for line in lines):
        return
    for line in lines:
        line["synced"], line["sync_error"] = True, None
    memory.write_text("".join(json.dumps(line, default=str) + "\n" for line in lines), encoding="utf-8")


async def _stats(settings: Settings, args: argparse.Namespace) -> int:
    graph = _graph(settings, args.graph)
    if graph is not None:
        try:
            counts = await graph.counts()
            print("graph:", json.dumps(counts))
        except GraphError as exc:
            print(f"graph: {exc}")
        finally:
            await graph.close()
    root = memory_root(settings.memory)
    print(f"sessions in {root}:")
    for path in session_dirs(root):
        session = load_session(path)
        lines = session.extractions
        extracted = [line for line in lines if line.get("extracted")]
        cost = sum(float(line.get("cost_usd") or 0) for line in lines)
        unsynced = sum(1 for line in lines if not line.get("synced"))
        print(
            f"  {session.id}: {len(session.steps)} steps, {len(lines)} extractions ({len(extracted)} answered), "
            f"${cost:.3f}" + (f", {unsynced} not synced" if unsynced else "")
        )
    return 0


async def _forget(settings: Settings, args: argparse.Namespace) -> int:
    graph = _graph(settings, args.graph)
    if graph is None:
        raise SystemExit("no graph: set [memory] graph_url or pass --graph URL")
    try:
        await graph.forget(Path(args.session).name)
        print(f"{Path(args.session).name}: out of the graph (its folder is untouched)")
    finally:
        await graph.close()
    return 0


def memory_command(args: argparse.Namespace) -> int:
    settings = load_settings(args.profile)
    if args.dir:
        settings = settings.model_copy(update={"memory": settings.memory.model_copy(update={"dir": str(Path(args.dir).resolve())})})
    if args.memory_command == "import":
        root = memory_root(settings.memory)
        root.mkdir(parents=True, exist_ok=True)
        for trace in args.traces:
            target = import_trace(trace, root)
            print(f"{trace} -> {target} ({len(load_session(target).steps)} steps)")
        return 0
    handlers = {"extract": _extract, "sync": _sync, "stats": _stats, "forget": _forget}
    return asyncio.run(handlers[args.memory_command](settings, args))
