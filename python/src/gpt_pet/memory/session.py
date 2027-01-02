"""A run of the pet as a memory session (gptpet-plans: Knowledge Graph Memory 01_01_2027).

A session folder is a trace (`gpt_pet.trace`: meta.json, trace.jsonl, frames/) plus

    steps.jsonl   one line per step (a tick): the goal and the goal setter's decision, the report,
                  every view with its frame and destinations (marker, id, label, distance, and
                  where it is in this session's map), drives, greetings and interest checks
    memory.jsonl  one line per extraction (`gpt_pet.memory.extract`): the frames it used, the
                  model's answer, the facts that held up, what was turned down, and the graph
                  rows it wrote

Steps are built from the trace's own records (`steps_from_records`), so the live recorder and a
trace recorded before the memory existed (`gpt-pet memory import`) give the same steps. The
folder is the source of truth: the graph is rebuilt from it (`gpt-pet memory sync`).
"""
from __future__ import annotations

import json
import logging
import math
import shutil
from collections.abc import Callable, Iterable, Mapping
from dataclasses import dataclass, field
from datetime import UTC, datetime, timedelta
from pathlib import Path
from typing import TYPE_CHECKING, Any

from gpt_pet.trace import (
    FRAMES_DIR,
    META_FILE,
    SAMPLE_EVERY_S,
    TRACE_FILE,
    TraceRecorder,
    bearing_from_box,
)

if TYPE_CHECKING:
    from gpt_pet.people import People
    from gpt_pet.settings import MemorySettings

log = logging.getLogger("gpt_pet.memory")

STEPS_FILE = "steps.jsonl"
MEMORY_FILE = "memory.jsonl"
TEXT_LIMIT = 1200
DRIVE_TOOL = "set_nav_goal"
ATTENTION_TOOL = "set_attention"


def python_dir() -> Path:
    """gpt-pet-v2/python, where relative memory paths start (src/gpt_pet/memory -> python)."""
    return Path(__file__).resolve().parents[3]


def memory_root(settings: MemorySettings) -> Path:
    root = Path(settings.dir).expanduser()
    return root if root.is_absolute() else python_dir() / root


def iso_at(started_at: str | None, t: Any) -> str | None:
    """The wall-clock time of a record `t` seconds into a trace that started at `started_at`."""
    if not started_at or not isinstance(t, (int, float)):
        return None
    try:
        start = datetime.fromisoformat(started_at)
    except ValueError:
        return None
    if start.tzinfo is None:
        start = start.replace(tzinfo=UTC)
    return (start + timedelta(seconds=float(t))).astimezone(UTC).isoformat(timespec="milliseconds")


def where(agent: Mapping[str, Any] | None, distance_m: Any, bearing_deg: Any) -> tuple[float, float] | None:
    """Pure: the map (x, z) of something `distance_m` away at `bearing_deg` (right +) from the
    robot's pose (yaw 0 faces +z, 90 faces +x, as the robot server reports it)."""
    if not isinstance(agent, Mapping) or not isinstance(distance_m, (int, float)):
        return None
    try:
        x, z, yaw = float(agent["x"]), float(agent["z"]), float(agent.get("yaw") or 0.0)
    except (KeyError, TypeError, ValueError):
        return None
    heading = math.radians(yaw + (float(bearing_deg) if isinstance(bearing_deg, (int, float)) else 0.0))
    return round(x + distance_m * math.sin(heading), 2), round(z + distance_m * math.cos(heading), 2)


def _kind_of(destination_id: str) -> str:
    return "passage" if destination_id.startswith("psg:") else "object"


def compact_destinations(payload: Mapping[str, Any], people: People | None = None) -> list[dict[str, Any]]:
    """Every destination of a view as a session keeps it: marker, id, kind, label, distance,
    description, box (and the bearing it gives), the places memory's marks, and for a person who
    the brain takes them for (`People.key`)."""
    out: list[dict[str, Any]] = []
    for n, d in enumerate(payload.get("destinations") or [], start=1):
        if not isinstance(d, Mapping) or not d.get("id"):
            continue
        destination_id = str(d["id"])
        entry: dict[str, Any] = {
            "marker": d.get("marker") if isinstance(d.get("marker"), int) else n,
            "id": destination_id,
            "kind": str(d.get("kind") or _kind_of(destination_id)),
            "label": d.get("label"),
        }
        if isinstance(d.get("distance_m"), (int, float)):
            entry["distance_m"] = round(float(d["distance_m"]), 2)
        if d.get("description"):
            entry["description"] = str(d["description"])[:160]
        bbox = d.get("bbox")
        if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
            entry["bbox"] = [round(float(v), 1) for v in bbox]
            entry["bearing_deg"] = bearing_from_box(bbox)
        region = d.get("region")
        if isinstance(region, (list, tuple)) and region:
            entry["region"] = list(region)
        for mark in ("here", "visited", "failed_here"):
            if d.get(mark):
                entry[mark] = True
        if people is not None and people.is_person(d):
            entry["person"] = people.key(destination_id)
        out.append(entry)
    return out


def view_entry(record: Mapping[str, Any], started_at: str | None) -> dict[str, Any]:
    """A trace `view` record as a step's view. A trace recorded before memory sessions kept only
    `seen` (no markers or boxes): the robot server numbers markers in its destinations' order, so
    marker n is the n-th destination, and a position without a bearing is taken straight ahead
    (`xz_approx`)."""
    agent = record.get("agent") if isinstance(record.get("agent"), Mapping) else {}
    destinations = record.get("destinations")
    if isinstance(destinations, list):
        found = [dict(d) for d in destinations if isinstance(d, Mapping) and d.get("id")]
    else:
        bearings = {p.get("id"): p.get("bearing_deg") for p in record.get("people") or [] if isinstance(p, Mapping)}
        found = []
        for n, seen in enumerate(record.get("seen") or [], start=1):
            if not isinstance(seen, Mapping) or not seen.get("id"):
                continue
            destination_id = str(seen["id"])
            entry: dict[str, Any] = {"marker": n, "id": destination_id, "kind": str(seen.get("kind") or _kind_of(destination_id)), "label": seen.get("label")}
            if isinstance(seen.get("distance_m"), (int, float)):
                entry["distance_m"] = seen["distance_m"]
            if bearings.get(destination_id) is not None:
                entry["bearing_deg"] = bearings[destination_id]
            found.append(entry)
    for d in found:
        spot = where(agent, d.get("distance_m"), d.get("bearing_deg"))
        if spot is not None:
            d["x"], d["z"] = spot
            if d.get("bearing_deg") is None:
                d["xz_approx"] = True
    return {
        "seq": record.get("seq"),
        "frame": record.get("frame"),
        "tick": record.get("tick"),
        "t": record.get("t"),
        "at": iso_at(started_at, record.get("t")),
        "by": record.get("by"),
        "agent": dict(agent),
        "camera": dict(record.get("camera") or {}),
        "destinations": found,
    }


def step_record(
    records: Iterable[Mapping[str, Any]],
    tick: Mapping[str, Any],
    *,
    index: int,
    started_at: str | None,
    session: str = "",
) -> dict[str, Any]:
    """Pure: one step from the trace records written since the previous `tick` record (views,
    calls, results, texts, notices) and its own `tick` record."""
    views: list[dict[str, Any]] = []
    drives: list[dict[str, Any]] = []
    greetings: list[dict[str, Any]] = []
    engagements: list[dict[str, Any]] = []
    decision = report = ""
    calls: dict[str, dict[str, Any]] = {}
    for record in records:
        kind = record.get("type")
        if kind == "view":
            views.append(view_entry(record, started_at))
        elif kind == "call":
            calls[str(record.get("tool"))] = dict(record.get("args") or {})
        elif kind == "result" and record.get("tool") == DRIVE_TOOL:
            result = record.get("result") if isinstance(record.get("result"), Mapping) else {}
            drive = record.get("drive") if isinstance(record.get("drive"), Mapping) else {}
            destination = result.get("destination_id") or calls.get(DRIVE_TOOL, {}).get("destination_id")
            drives.append(
                {
                    "destination_id": destination,
                    "label": result.get("label"),
                    "outcome": drive.get("outcome") or ("error" if not record.get("ok", True) else "started"),
                    "traveled_m": drive.get("traveled_m"),
                    "waited_s": drive.get("waited_s"),
                    "at": iso_at(started_at, record.get("t")),
                }
            )
        elif kind == "result" and record.get("tool") == ATTENTION_TOOL:
            result = record.get("result") if isinstance(record.get("result"), Mapping) else {}
            if result.get("greeted"):
                target = result.get("target") or calls.get(ATTENTION_TOOL, {}).get("destination_id")
                greetings.append({"server_id": target, "state": result.get("state"), "at": iso_at(started_at, record.get("t"))})
        elif kind == "notice" and isinstance(record.get("engagement"), Mapping):
            engagement = record["engagement"]
            engagements.append(
                {
                    "person": engagement.get("person_id"),
                    "decision": engagement.get("decision"),
                    "cues": list(engagement.get("cues") or []),
                    "at": iso_at(started_at, record.get("t")),
                }
            )
        elif kind == "text":
            text = str(record.get("text") or "")[:TEXT_LIMIT]
            if record.get("author") == "goal_setter":
                decision = text
            else:
                report = text
    goal = {key: tick.get(key) for key in ("goal_id", "goal", "goal_kind", "target_id", "status", "new_goal")}
    usage = tick.get("usage") if isinstance(tick.get("usage"), Mapping) else {}
    return {
        "session": session,
        "step": index,
        "tick": tick.get("number"),
        "t": tick.get("t"),
        "at": iso_at(started_at, tick.get("t")),
        "seconds": tick.get("seconds"),
        "goal": goal,
        "decision": decision,
        "report": report,
        "views": views,
        "drives": drives,
        "greetings": greetings,
        "engagements": engagements,
        "cost_usd": usage.get("cost_usd"),
    }


def steps_from_records(records: Iterable[Mapping[str, Any]], *, started_at: str | None, session: str = "") -> list[dict[str, Any]]:
    """Pure: a trace's records as steps, one per `tick` record (records after the last tick, a
    tick cut short, make no step). Ground-truth samples are not part of a step."""
    steps: list[dict[str, Any]] = []
    pending: list[Mapping[str, Any]] = []
    for record in records:
        if record.get("type") == "sample":
            continue
        pending.append(record)
        if record.get("type") == "tick":
            steps.append(step_record(pending, record, index=len(steps) + 1, started_at=started_at, session=session))
            pending = []
    return steps


def read_jsonl(path: Path) -> list[dict[str, Any]]:
    """Every whole JSON line of a file (a line cut short by a crash is skipped)."""
    if not path.is_file():
        return []
    rows: list[dict[str, Any]] = []
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                continue
            if isinstance(row, dict):
                rows.append(row)
    return rows


@dataclass
class Session:
    directory: Path
    meta: dict[str, Any]
    steps: list[dict[str, Any]]
    extractions: list[dict[str, Any]] = field(default_factory=list)

    @property
    def id(self) -> str:
        return str(self.meta.get("run_id") or self.directory.name)

    @property
    def started_at(self) -> str | None:
        return self.meta.get("started_at")

    def frame_path(self, frame: str) -> Path:
        return self.directory / frame


def load_session(directory: str | Path) -> Session:
    """A session folder (or a plain trace folder) with its steps and extractions."""
    directory = Path(directory)
    meta_path = directory / META_FILE
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {}
    meta.setdefault("run_id", directory.name)
    steps = read_jsonl(directory / STEPS_FILE)
    if not steps:
        steps = steps_from_records(read_jsonl(directory / TRACE_FILE), started_at=meta.get("started_at"), session=str(meta["run_id"]))
    return Session(directory=directory, meta=meta, steps=steps, extractions=read_jsonl(directory / MEMORY_FILE))


def discard_if_empty(directory: str | Path) -> bool:
    """Remove a session folder that recorded no step, no frame and no extraction (the pet was
    started, say paused, and stopped without a tick; nothing of it reached the graph). Returns
    whether it was removed."""
    directory = Path(directory)
    if not (directory / META_FILE).is_file():
        return False
    if read_jsonl(directory / STEPS_FILE) or read_jsonl(directory / MEMORY_FILE):
        return False
    frames = directory / FRAMES_DIR
    if frames.is_dir() and any(frames.iterdir()):
        return False
    shutil.rmtree(directory)
    return True


STALE_EMPTY_S = 3600.0
"""An empty session folder this old (by its meta.json) is left from a pet that was killed."""


def discard_stale_empty(root: str | Path, older_than_s: float = STALE_EMPTY_S, now: float | None = None) -> list[str]:
    """Remove the session folders under `root` that recorded nothing (`discard_if_empty`) and
    were started at least `older_than_s` ago: a pet server that was killed rather than stopped
    leaves its empty folder behind. Returns the names removed."""
    now = datetime.now(UTC).timestamp() if now is None else now
    removed = []
    for directory in session_dirs(Path(root)):
        try:
            started = (directory / META_FILE).stat().st_mtime
        except OSError:
            continue
        if now - started >= older_than_s and discard_if_empty(directory):
            removed.append(directory.name)
    return removed


def session_dirs(root: Path) -> list[Path]:
    """Every session folder under `root`, oldest first."""
    if not root.is_dir():
        return []
    return sorted(p for p in root.iterdir() if p.is_dir() and (p / META_FILE).is_file())


def import_trace(trace_dir: str | Path, root: Path) -> Path:
    """Copy a recorded trace into the memory as a session (meta, trace, frames) and write its
    steps. Returns the session folder; an existing one is left as it is."""
    trace_dir = Path(trace_dir)
    meta = json.loads((trace_dir / META_FILE).read_text(encoding="utf-8"))
    session_id = str(meta.get("run_id") or trace_dir.name)
    target = root / session_id
    if (target / STEPS_FILE).is_file():
        return target
    (target / FRAMES_DIR).mkdir(parents=True, exist_ok=True)
    meta = {**meta, "run_id": session_id, "imported_from": str(trace_dir.resolve())}
    (target / META_FILE).write_text(json.dumps(meta, indent=2, default=str), encoding="utf-8")
    shutil.copyfile(trace_dir / TRACE_FILE, target / TRACE_FILE)
    for frame in (trace_dir / FRAMES_DIR).glob("*"):
        if frame.is_file() and not (target / FRAMES_DIR / frame.name).exists():
            shutil.copyfile(frame, target / FRAMES_DIR / frame.name)
    steps = steps_from_records(read_jsonl(target / TRACE_FILE), started_at=meta.get("started_at"), session=session_id)
    with (target / STEPS_FILE).open("w", encoding="utf-8") as handle:
        for step in steps:
            handle.write(json.dumps(step, default=str) + "\n")
    return target


class SessionRecorder(TraceRecorder):
    """A trace that is also a memory session: each view keeps all its destinations, and each
    `tick` record closes a step, written to `steps.jsonl` and handed to `on_step` (the memory's
    extraction worker). Cheap: file appends only."""

    def __init__(
        self,
        directory: str | Path,
        *,
        url: str | None = None,
        meta: Mapping[str, Any] | None = None,
        people: People | None = None,
        on_step: Callable[[dict[str, Any]], None] | None = None,
        sample_every_s: float = SAMPLE_EVERY_S,
    ) -> None:
        super().__init__(directory, url=url, sample_every_s=sample_every_s, meta=meta)
        self.people = people
        self.on_step = on_step
        self.session_id = str((meta or {}).get("run_id") or self.directory.name)
        self.started_at: str | None = json.loads((self.directory / META_FILE).read_text(encoding="utf-8")).get("started_at")
        self.steps = len(read_jsonl(self.directory / STEPS_FILE))
        self._pending: list[dict[str, Any]] = []
        self._steps_handle = (self.directory / STEPS_FILE).open("a", encoding="utf-8")

    def write(self, kind: str, record: Mapping[str, Any]) -> dict[str, Any] | None:
        line = super().write(kind, record)
        if line is None or kind == "sample":
            return line
        self._pending.append(line)
        if kind == "tick":
            self.steps += 1
            step = step_record(self._pending, line, index=self.steps, started_at=self.started_at, session=self.session_id)
            self._pending = []
            if not self._steps_handle.closed:
                self._steps_handle.write(json.dumps(step, default=str) + "\n")
                self._steps_handle.flush()
            if self.on_step is not None:
                try:
                    self.on_step(step)
                except Exception as exc:  # noqa: BLE001 - the memory must never stop the pet
                    log.warning("memory: could not hand step %d on: %s", step["step"], exc)
        return line

    def view_extra(self, payload: Mapping[str, Any]) -> dict[str, Any]:
        return {"destinations": compact_destinations(payload, self.people)}

    def close(self) -> None:
        super().close()
        self._steps_handle.close()
