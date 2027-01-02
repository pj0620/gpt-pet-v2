"""Entity extraction: what the pet saw, as facts of the memory's ontology (gptpet-plans: Knowledge
Graph Memory 01_01_2027).

Every `[memory] extract_every` steps the session's `MemoryWorker` takes the views of the steps since
the previous extraction, picks a few frames (`pick_frames`: new spots, new headings, people), and
asks a vision model what they show (`Extractor`, on the cue reader's pattern): the room, what
each numbered marker really is (the detector's labels are often wrong), things the detector
missed, and a few relations. The answer is checked against the ontology (`ontology.validate`),
mapped onto the graph's nodes (`resolve`), written to Neo4j when `graph_url` is set, and kept in
the session's `memory.jsonl` with the facts, the rejects, and what it cost.

The worker never holds up a tick: `submit` only queues. It runs one extraction at a time; when it
falls behind, the oldest waiting extraction is dropped (its steps still get the brain's own facts,
and `gpt-pet memory extract` can extract them later). At stop it finishes what waits for up to
`drain_s`.

`replay` rebuilds a session's graph rows from its `memory.jsonl` answers without the model, so a
changed rule or a graph that was down takes a re-sync (`gpt-pet memory sync`), not a new
extraction.
"""
from __future__ import annotations

import asyncio
import json
import logging
import math
import time
from collections import deque
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from datetime import UTC, datetime
from pathlib import Path
from typing import TYPE_CHECKING, Any

from google.genai import types

from gpt_pet.memory.ontology import (
    ONTOLOGY_VERSION,
    Extraction,
    Facts,
    Known,
    Marker,
    facts_json,
    known_lines,
    validate,
)
from gpt_pet.memory.resolve import (
    MemoryIndex,
    brain_rows,
    empty_rows,
    markers_for,
    merge_rows,
    observation_key,
    resolve,
)
from gpt_pet.memory.session import MEMORY_FILE, Session, read_jsonl

if TYPE_CHECKING:
    from gpt_pet.memory.graph import GraphClient
    from gpt_pet.settings import MemorySettings, ModelSettings, Settings
    from gpt_pet.stats import RunStats

log = logging.getLogger("gpt_pet.memory")

MOVED_M = 0.5
TURNED_DEG = 30.0
TILTED_DEG = 10.0
"""A view is a new look when the robot stands this far from, or faces or tilts this differently
to, every frame already picked."""
PERSON_WEIGHT = 3
"""When there are too many new looks: a person not yet covered counts this many new markers."""
MAX_OUTPUT_TOKENS = 4096
STEP_TEXT = 240
PERSON_LABELS = ("person",)


# --- which frames --------------------------------------------------------------------------------


def _pose(view: Mapping[str, Any]) -> tuple[float, float, float, float] | None:
    agent = view.get("agent") or {}
    try:
        tilt = float((view.get("camera") or {}).get("tilt_deg") or 0.0)
        return float(agent["x"]), float(agent["z"]), float(agent.get("yaw") or 0.0), tilt
    except (KeyError, TypeError, ValueError):
        return None


def _turn(a: float, b: float) -> float:
    d = abs(a - b) % 360.0
    return min(d, 360.0 - d)


def view_people(view: Mapping[str, Any], labels: Sequence[str] = PERSON_LABELS) -> set[str]:
    """Who a view shows: the brain's person keys (a live session), else the person markers' ids."""
    return {
        str(d.get("person") or d.get("id"))
        for d in view.get("destinations") or []
        if d.get("person") or str(d.get("label") or "").strip().lower() in labels
    }


def view_ids(view: Mapping[str, Any]) -> set[str]:
    return {str(d.get("id")) for d in view.get("destinations") or [] if d.get("id")}


def _new_look(view: Mapping[str, Any], chosen: Iterable[Mapping[str, Any]]) -> bool:
    pose = _pose(view)
    if pose is None:
        return False
    for other in chosen:
        seen = _pose(other)
        if seen is None:
            continue
        if math.dist(pose[:2], seen[:2]) < MOVED_M and _turn(pose[2], seen[2]) < TURNED_DEG and abs(pose[3] - seen[3]) < TILTED_DEG:
            return False
    return True


def pick_frames(views: Sequence[Mapping[str, Any]], max_frames: int, labels: Sequence[str] = PERSON_LABELS) -> list[Mapping[str, Any]]:
    """Pure: the views an extraction looks at, in time order. The first view; then every view
    that is a new look (moved MOVED_M, turned TURNED_DEG or tilted TILTED_DEG from every view
    picked) or shows a person not yet covered. Over `max_frames`, the first view stays and the
    rest are chosen greedily by what they add (a new person counts PERSON_WEIGHT, a new marker
    one; a tie goes to the later view, the more recent look)."""
    framed = [v for v in views if v.get("frame")]
    if not framed:
        return []
    candidates = [framed[0]]
    covered = set(view_people(framed[0], labels))
    for view in framed[1:]:
        people = view_people(view, labels)
        if _new_look(view, candidates) or people - covered:
            candidates.append(view)
            covered |= people
    if len(candidates) <= max_frames:
        return candidates
    chosen, rest = [candidates[0]], candidates[1:]
    while rest and len(chosen) < max_frames:
        people = set().union(*(view_people(v, labels) for v in chosen))
        ids = set().union(*(view_ids(v) for v in chosen))

        def gain(i: int, people: set[str] = people, ids: set[str] = ids) -> tuple[int, int]:
            return PERSON_WEIGHT * len(view_people(rest[i], labels) - people) + len(view_ids(rest[i]) - ids), i

        chosen.append(rest.pop(max(range(len(rest)), key=gain)))
    order = {id(v): n for n, v in enumerate(framed)}
    return sorted(chosen, key=lambda v: order[id(v)])


def job_views(steps: Iterable[Mapping[str, Any]]) -> list[dict[str, Any]]:
    """Every view of `steps` that kept a frame, in time order."""
    return [view for step in steps for view in step.get("views") or [] if view.get("frame")]


# --- the request ---------------------------------------------------------------------------------

EXTRACT_INSTRUCTION = """You are the memory of a small home robot, a pet. Its camera is 30 cm above the floor, so it sees furniture from low down and people from below.

You get a few camera frames from the robot's last step, in time order, and what the robot was doing. The robot's detector drew numbered markers on each frame: an object has a green box with its number, a passage (a doorway, an opening, a way into another space) a cyan region with its number. Each marker comes with a line: its ref (f<frame>m<marker>), the robot's id for it, the detector's label and the distance. The detector's labels are often wrong (a cushion called "Toilet", a sofa called "Bed", a wall called "Refrigerator"). Look at the image and say what each marked thing really is. The same id in several frames is the same thing: give it once, under the ref of the frame that shows it best. A line that ends "so far <key>" names the known entity that id stood for until now: give that key as known_key when it is still that thing. The robot sometimes moves an id onto something else (a laptop's id onto the TV); then give the right known key, or "".

Say:
- robot_room: the room the robot is in (in the last frame if it drove from one room into another). Judge by what is in it: sofa and TV, a living room; bed, a bedroom; stove, sink or fridge, a kitchen; toilet, bath or basin, a bathroom; a narrow space between doors, a hallway. Use a known room's key as known_key when it is clearly that room. If you cannot tell, kind "unknown", name "" and a low confidence.
- rooms_seen: other rooms the frames show (through a doorway, or the room the robot drove out of), in order: room2, room3... Leave it empty when there are none.
- things: one entry for every marker, and at most 5 more for large, lasting things the detector missed (furniture, appliances, doors; not small clutter), as new1, new2...
  - frame: for a new thing, the frame it shows best in (1, 2...); 0 for a marker.
  - kind: object, person, passageway, or nothing when the marker holds no real thing (a patch of wall or floor, a shadow, a reflection in a mirror, a window or a screen, part of something already listed). A passage marker is a passageway or nothing.
  - category: what it really is, lower case and singular, a common name ("sofa", "coffee table", "laptop", "doorway", "person").
  - detector_label_correct: yes or no for a marker; n/a for a new thing.
  - description: a few words that tell it apart from others of its kind (colour, material, size, where it stands). For a person: clothes and hair only ("dark-blue hoodie, grey trousers, short dark hair"). Never describe a person's skin, or guess their age, gender, ethnicity, name or who they are.
  - known_key: the key of a known entity when this is clearly that same thing (same category, the description fits, same room). The known list starts with what the robot saw earlier in this run: a thing it turns back to, or sees again from another side, is usually in it, under a new marker id. When two markers (different ids) show one thing in your frames, give it in full under one ref and put that ref as known_key of the other. Else "".
  - room: the room it is in. Nearly everything the robot sees is in its own room: room1. Give room2... (or a known room key) only for a thing seen through a passage in another room, and "" only when you really cannot tell.
  - leads_to: for a passageway, the room on its far side when you can see it (room2..., a known room key), else "".
  - posture and activity: for a person ("sitting", "working on a laptop"); n/a and "" for anything else.
- relations: only what the frames plainly show, between your things (their refs) or known keys: NEAR (next to each other, about a metre or less), ON (resting on top of it, or a person sitting or lying on it), USES (a person working at it, watching it, holding it). Give each relation once, in one direction.
- confidence (0 to 1) on every room, thing and relation: how sure you are. Things you are unsure of are better left out or given a low confidence.

Answer with JSON only, in the given schema."""


def _short(text: Any, limit: int = STEP_TEXT) -> str:
    text = " ".join(str(text or "").split())
    return text if len(text) <= limit else text[: limit - 1] + "…"


def step_lines(steps: Iterable[Mapping[str, Any]]) -> list[str]:
    """What the robot did in `steps`, a line or two each."""
    lines = []
    for step in steps:
        goal = step.get("goal") or {}
        text = f"step {step.get('step')} (tick {step.get('tick')}): goal: {_short(goal.get('goal'), 160) or 'none'}"
        if step.get("report"):
            text += f"; report: {_short(step['report'])}"
        drives = [f"{d.get('destination_id')} {d.get('outcome')}" for d in step.get("drives") or [] if d.get("destination_id")]
        if drives:
            text += f"; drives: {', '.join(drives)}"
        lines.append(text)
    return lines


def frame_header(number: int, view: Mapping[str, Any]) -> str:
    agent = view.get("agent") or {}
    tilt = (view.get("camera") or {}).get("tilt_deg")
    text = f"Frame {number} (image {number})"
    if isinstance(agent.get("x"), (int, float)) and isinstance(agent.get("z"), (int, float)):
        text += f": robot at x={float(agent['x']):.1f} z={float(agent['z']):.1f}, facing {float(agent.get('yaw') or 0):.0f}°"
    if isinstance(tilt, (int, float)) and tilt:
        text += f", camera tilted {float(tilt):+.0f}°"
    return text


def marker_line(marker: Marker, so_far: str = "") -> str:
    text = f"{marker.ref} {marker.id} \"{marker.label}\""
    if marker.kind == "passage":
        text += " (passage)"
    if isinstance(marker.distance_m, (int, float)):
        text += f" {float(marker.distance_m):.1f} m"
    if so_far:
        text += f", so far {so_far}"
    return text


def request_text(
    steps: Sequence[Mapping[str, Any]],
    picked: Sequence[Mapping[str, Any]],
    markers: Sequence[Marker],
    known: Sequence[Known],
    last_room: str = "",
    so_far: Mapping[str, str] | None = None,
) -> tuple[str, list[str]]:
    """Pure: the request's opening text and one text per frame (its header and marker lines);
    each frame's image follows its text. `so_far`: marker ref -> the entity its id stood for so
    far in this session."""
    so_far = so_far or {}
    lines = ["What the robot did:", *step_lines(steps), ""]
    lines.append(f"The room the robot was in before: {last_room}" if last_room else "The room the robot was in before: not known yet")
    lines.append("")
    if known:
        lines += ["Known entities (key: category, description, room):", *known_lines(known, limit=len(known))]
    else:
        lines.append("Known entities: none yet")
    frames = []
    for number, view in enumerate(picked, start=1):
        own = [marker_line(m, so_far.get(m.ref, "")) for m in markers if m.frame == number]
        frames.append("\n".join([frame_header(number, view), *(own or ["no markers"])]))
    return "\n".join(lines), frames


def request_parts(text: str, frames: Sequence[str], images: Sequence[tuple[bytes, str]]) -> list[types.Part]:
    parts = [types.Part(text=text)]
    for frame_text, (data, mime_type) in zip(frames, images, strict=True):
        parts.append(types.Part(text=frame_text))
        parts.append(types.Part.from_bytes(data=data, mime_type=mime_type or "image/jpeg"))
    return parts


def mime_of(path: str | Path) -> str:
    return "image/png" if str(path).lower().endswith(".png") else "image/jpeg"


# --- the model call ------------------------------------------------------------------------------


def extraction_model(settings: Settings, name: str = "") -> tuple[str, ModelSettings]:
    """The extraction's model and its settings: `[memory] model` (else the executor's) with the
    memory's image detail, reasoning effort and timeout; room for a long answer."""
    memory = settings.memory
    name = name or memory.model or settings.model.executor
    update: dict[str, Any] = {
        "image_detail": memory.image_detail,
        "reasoning_effort": memory.reasoning_effort,
        "max_output_tokens": max(settings.model.max_output_tokens, MAX_OUTPUT_TOKENS),
        "request_timeout_s": memory.timeout_s,
    }
    if name.startswith("ollama/"):
        update["reasoning_effort"] = ""
        update["ollama_num_predict"] = max(settings.model.ollama_num_predict, MAX_OUTPUT_TOKENS)
    return name, settings.model.model_copy(update=update)


@dataclass
class ExtractCall:
    answer: Extraction | None
    seconds: float
    text: str = ""
    usage: dict[str, int] = field(default_factory=dict)
    cost_usd: float | None = None
    error: str | None = None


def _answer_text(response: Any) -> str:
    parts = (response.content.parts if getattr(response, "content", None) else None) or []
    return "".join(part.text or "" for part in parts if getattr(part, "text", None) and not getattr(part, "thought", False))


def _json_part(text: str) -> str:
    start, end = text.find("{"), text.rfind("}")
    return text[start : end + 1] if start >= 0 and end > start else text


class Extractor:
    """One vision call per extraction: the frames and their markers in, an `Extraction` out. The
    call is recorded in the run's stats as the agent "memory"."""

    def __init__(self, model_name: str, model_settings: ModelSettings, stats: RunStats | None = None, timeout_s: float = 60.0) -> None:
        self.model_name = model_name
        self.model_settings = model_settings
        self.stats = stats
        self.timeout_s = timeout_s
        self._llm: Any = None
        self._prices: dict[str, dict[str, float]] | None = None

    def _model(self) -> Any:
        if self._llm is None:
            from gpt_pet.agents.models import agent_model

            llm = agent_model(self.model_name, self.model_settings)
            if isinstance(llm, str):
                from google.adk.models.registry import LLMRegistry

                llm = LLMRegistry.new_llm(llm)
            self._llm = llm
        return self._llm

    def _cost(self, usage: Mapping[str, int], billing: Mapping[str, Any] | None) -> float | None:
        from gpt_pet.experiment import load_prices, run_cost

        if self.model_name.startswith("ollama/"):
            return 0.0
        if self._prices is None:
            self._prices = load_prices()
        counts = {**{k: float(usage.get(k, 0)) for k in ("input", "cached", "output", "thinking")}, "calls": 1.0}
        counts["cache_write"] = float((billing or {}).get("cache_write_tokens") or 0)
        counts["billed_usd"] = float((billing or {}).get("cost_usd") or 0)
        name = self.model_name.split("/", 1)[1] if self.model_name.startswith(("openrouter/", "openai/", "anthropic/")) else self.model_name
        cost, _ = run_cost({name.split("/")[-1]: counts}, self._prices)
        return cost

    async def extract(self, parts: list[types.Part]) -> ExtractCall:
        """Never raises: a failed or unreadable call comes back with `answer` None and `error`."""
        from google.adk.models.llm_request import LlmRequest

        from gpt_pet.stats import usage_tokens

        config = types.GenerateContentConfig(
            system_instruction=EXTRACT_INSTRUCTION,
            response_schema=Extraction,
            response_mime_type="application/json",
            temperature=0.0,
            max_output_tokens=MAX_OUTPUT_TOKENS,
        )
        request = LlmRequest(model=self.model_name, contents=[types.Content(role="user", parts=parts)], config=config)
        started = time.monotonic()
        try:
            response = await asyncio.wait_for(self._first(self._model().generate_content_async(request, stream=False)), timeout=self.timeout_s)
        except Exception as exc:  # noqa: BLE001 - a missed extraction is not worth stopping for
            seconds = time.monotonic() - started
            if self.stats is not None:
                self.stats.record_llm_error(seconds)
            return ExtractCall(None, round(seconds, 2), error=f"{type(exc).__name__}: {exc}"[:300])
        seconds = time.monotonic() - started
        metadata = getattr(response, "custom_metadata", None) or {}
        billing = metadata.get("billing")
        if self.stats is not None:
            self.stats.record_llm_call("memory", seconds, getattr(response, "usage_metadata", None), metadata.get("ollama"), model=self.model_name, billing=billing)
        usage = usage_tokens(getattr(response, "usage_metadata", None))
        text = _answer_text(response)
        call = ExtractCall(None, round(seconds, 2), text=text, usage=usage, cost_usd=self._cost(usage, billing))
        try:
            call.answer = Extraction.model_validate_json(_json_part(text))
        except Exception as exc:  # noqa: BLE001
            call.error = f"not the schema: {exc}"[:300]
        return call

    @staticmethod
    async def _first(stream: Any) -> Any:
        async for response in stream:
            return response
        raise RuntimeError("no response")


# --- from an answer to graph rows (no model) -----------------------------------------------------


@dataclass
class Derived:
    facts: Facts | None
    rows: dict[str, Any]
    added: dict[str, str]
    robot_room: str
    previous_room: str


def _robot_xz(view: Mapping[str, Any] | None) -> tuple[float, float] | None:
    pose = _pose(view or {})
    return None if pose is None else (pose[0], pose[1])


def derive(
    meta: Mapping[str, Any],
    steps: Sequence[Mapping[str, Any]],
    frames: Sequence[str],
    answer: Extraction | None,
    known: Sequence[Known],
    index: MemoryIndex,
    *,
    number: int,
    min_confidence: float,
) -> Derived:
    """Pure (but for `index`, which it updates): the graph rows of one extraction of `steps`,
    from the model's `answer` about `frames` (None: the brain's own facts only)."""
    session = str(meta.get("run_id") or "")
    by_frame = {str(v["frame"]): v for v in job_views(steps)}
    picked = [by_frame[f] for f in frames if f in by_frame]
    previous_room = index.current_room
    index.learn(known)
    facts = None
    model_rows, added = empty_rows(), {}
    if answer is not None:
        markers = markers_for(picked, session)
        facts = validate(answer, markers, known, min_confidence=min_confidence, frames=len(picked))
        last = picked[-1] if picked else None
        at = (last or {}).get("at") or (steps[-1].get("at") if steps else None)
        shown = [(observation_key(session, str(v["frame"])), v.get("at")) for v in picked]
        model_rows, added = resolve(facts, index, session=session, extraction=number, robot_xz=_robot_xz(last), at=at, frames=shown)
    robot_room = index.current_room if facts is not None and facts.robot_room is not None else ""
    own_rows, own_added = brain_rows(meta, steps, index, robot_room=robot_room, previous_room=previous_room)
    return Derived(facts, merge_rows(own_rows, model_rows), {**added, **own_added}, robot_room, previous_room)


def row_counts(rows: Mapping[str, Any]) -> dict[str, int]:
    out = {key: len(rows.get(key) or []) for key in ("steps", "observations", "seen_in")}
    for key in ("entities", "relations", "step_relations"):
        for name, items in (rows.get(key) or {}).items():
            out[name] = out.get(name, 0) + len(items)
    return out


def effective_lines(lines: Sequence[Mapping[str, Any]]) -> list[Mapping[str, Any]]:
    """The extraction lines that still count, in the order of their first step: a step belongs to
    its last line with an answer (else its last line), so a later `gpt-pet memory extract` of
    steps a dropped or failed extraction covered takes their place."""
    owner: dict[int, int] = {}
    for i, line in enumerate(lines):
        for step in line.get("steps") or []:
            current = owner.get(step)
            if current is None or line.get("answer") is not None or lines[current].get("answer") is None:
                owner[step] = i
    keep = sorted(set(owner.values()), key=lambda i: (min(lines[i]["steps"]), i))
    return [lines[i] for i in keep]


def replay(session: Session, index: MemoryIndex, *, min_confidence: float) -> tuple[dict[str, Any], list[str]]:
    """A session's graph rows rebuilt from its `memory.jsonl` (no model), and the steps no
    extraction covered (they get the brain's own facts only). Updates `index`."""
    steps_by_number = {int(step.get("step") or 0): step for step in session.steps}
    parts: list[dict[str, Any]] = []
    covered: set[int] = set()
    for line in effective_lines(session.extractions):
        numbers = [n for n in line.get("steps") or [] if n in steps_by_number and n not in covered]
        if not numbers:
            continue
        covered.update(numbers)
        answer = None
        if line.get("answer") is not None:
            try:
                answer = Extraction.model_validate(line["answer"])
            except Exception as exc:  # noqa: BLE001 - an answer from an older ontology
                log.warning("memory: %s extraction %s no longer reads: %s", session.id, line.get("n"), exc)
        known = [Known(**k) for k in line.get("known") or []]
        derived = derive(
            session.meta,
            [steps_by_number[n] for n in numbers],
            line.get("frames") or [],
            answer,
            known,
            index,
            number=int(line.get("n") or 0),
            min_confidence=min_confidence,
        )
        parts.append(derived.rows)
    left = [steps_by_number[n] for n in sorted(steps_by_number) if n not in covered]
    if left:
        parts.append(brain_rows(session.meta, left, index, robot_room="", previous_room=index.current_room)[0])
    return merge_rows(*parts), [str(step.get("step")) for step in left]


# --- the worker ----------------------------------------------------------------------------------


@dataclass
class Job:
    steps: list[dict[str, Any]]
    extract: bool = True
    reason: str | None = None
    """Why it is not extracted (extract_every = 0, dropped, stopped), when it is not."""
    written: bool = False
    """Its `memory.jsonl` line is being or has been written (the append runs in a thread, which a
    cancel does not stop), so a drain must not write the steps again."""


def now_iso() -> str:
    return datetime.now(UTC).isoformat(timespec="milliseconds")


class MemoryWorker:
    """A session's extractions, in the background, one at a time."""

    def __init__(
        self,
        settings: MemorySettings,
        directory: str | Path,
        meta: Mapping[str, Any],
        *,
        extractor: Extractor | None = None,
        graph: GraphClient | None = None,
        on_written: Callable[[dict[str, Any]], None] | None = None,
        index: MemoryIndex | None = None,
        person_labels: Sequence[str] = PERSON_LABELS,
    ) -> None:
        self.settings = settings
        self.directory = Path(directory)
        self.meta = dict(meta)
        self.session = str(self.meta.get("run_id") or self.directory.name)
        self.extractor = extractor
        self.graph = graph
        self.on_written = on_written
        self.index = index or MemoryIndex()
        self.person_labels = tuple(label.lower() for label in person_labels)
        self.every = settings.extract_every
        self.number = len(read_jsonl(self.directory / MEMORY_FILE))
        self.dropped = 0
        self.failed = 0
        self.cost_usd = 0.0
        self.closed = False
        self.known_loaded = graph is None
        self._steps: list[dict[str, Any]] = []
        self._jobs: deque[Job] = deque()
        self._current: Job | None = None
        self._task: asyncio.Task[None] | None = None
        self._warned: set[str] = set()

    # --- feeding it (from the tick, so cheap and never raising) ---

    def submit(self, step: dict[str, Any]) -> None:
        if self.closed:
            return
        self._steps.append(step)
        if self.every <= 0:
            self._queue(Job(self._take(), extract=False, reason="extract_every = 0"))
        elif len(self._steps) >= self.every:
            self._queue(Job(self._take()))

    def _take(self) -> list[dict[str, Any]]:
        steps, self._steps = self._steps, []
        return steps

    def _queue(self, job: Job) -> None:
        self._jobs.append(job)
        waiting = [j for j in self._jobs if j.extract]
        while len(waiting) > self.settings.queue_max:
            oldest = waiting.pop(0)
            oldest.extract, oldest.reason = False, "dropped: the worker fell behind"
            self.dropped += 1
            log.warning("memory: dropped the extraction of step(s) %s (the worker fell behind)", [s.get("step") for s in oldest.steps])
        if self._task is None or self._task.done():
            self._task = asyncio.get_running_loop().create_task(self._run(), name="memory-worker")

    async def _run(self) -> None:
        while self._jobs:
            job = self._current = self._jobs.popleft()
            try:
                await self.process(job)
            except Exception as exc:  # noqa: BLE001 - the memory must never stop the pet
                log.warning("memory: extraction of step(s) %s failed: %s", [s.get("step") for s in job.steps], exc)
            finally:
                self._current = None

    async def drain(self, timeout_s: float | None = None) -> None:
        """At stop: the steps not yet in an extraction become one, and the worker gets up to
        `timeout_s` (`drain_s`) to finish; what is left then gets the brain's facts only."""
        self.closed = True
        if self._steps:
            self._jobs.append(Job(self._take(), extract=self.every > 0, reason=None if self.every > 0 else "extract_every = 0"))
            if self._task is None or self._task.done():
                self._task = asyncio.get_running_loop().create_task(self._run(), name="memory-worker")
        if self._task is None:
            return
        timeout_s = self.settings.drain_s if timeout_s is None else timeout_s
        try:
            await asyncio.wait_for(asyncio.shield(self._task), timeout=timeout_s)
            return
        except TimeoutError:
            pass
        left = [job for job in ([self._current] if self._current is not None else []) + list(self._jobs) if not job.written]
        self._jobs.clear()
        self._task.cancel()
        try:
            await self._task
        except (asyncio.CancelledError, Exception) as exc:  # noqa: BLE001
            log.info("memory: stopped the extraction in progress (%s)", type(exc).__name__)
        for job in left:
            job.extract, job.reason = False, "stopped before its turn"
            try:
                await self.process(job)
            except Exception as exc:  # noqa: BLE001
                log.warning("memory: could not write step(s) %s: %s", [s.get("step") for s in job.steps], exc)

    # --- one extraction ---

    async def _load_known(self) -> None:
        if self.known_loaded or self.graph is None:
            return
        self.known_loaded = True
        try:
            self.index.learn(await self.graph.known_entities())
        except Exception as exc:  # noqa: BLE001
            self._warn("known", f"memory: could not read the known entities from the graph: {exc}")

    def _warn(self, key: str, text: str) -> None:
        if key not in self._warned:
            self._warned.add(key)
            log.warning(text)

    def _room_name(self, key: str) -> str:
        entity = self.index.entities.get(key)
        return f"{key} ({entity.category})" if entity is not None and entity.category else key

    async def process(self, job: Job) -> dict[str, Any]:
        """Extract, check, resolve, write the graph and `memory.jsonl`; returns the line written."""
        await self._load_known()
        self.number += 1
        number = self.number
        picked = pick_frames(job_views(job.steps), self.settings.max_frames, self.person_labels) if job.extract else []
        markers = markers_for(picked, self.session)
        so_far = {m.ref: key for m in markers if (key := self.index.key_of(m)) and key in self.index.entities}
        known = self.index.known_for(self.index.current_room, session=self.session, first=so_far.values())
        call: ExtractCall | None = None
        reason = job.reason
        if job.extract and not picked:
            reason = "no frames"
        elif job.extract and self.extractor is None:
            reason = "no model"
        elif job.extract:
            room = self._room_name(self.index.current_room) if self.index.current_room else ""
            text, frames = request_text(job.steps, picked, markers, known, room, so_far)
            images = await asyncio.to_thread(self._images, picked)
            call = await self.extractor.extract(request_parts(text, frames, images))
            if call.error:
                self.failed += 1
                reason = call.error
            self.cost_usd += call.cost_usd or 0.0
        answer = call.answer if call is not None else None
        derived = derive(
            self.meta,
            job.steps,
            [str(v["frame"]) for v in picked] if answer is not None else [],
            answer,
            known,
            self.index,
            number=number,
            min_confidence=self.settings.min_confidence,
        )
        synced, sync_error = False, None
        if self.graph is not None:
            try:
                await self.graph.write(derived.rows)
                synced = True
            except Exception as exc:  # noqa: BLE001 - the session keeps it; `gpt-pet memory sync` later
                sync_error = f"{type(exc).__name__}: {exc}"[:300]
                self._warn("sync", f"memory: could not write to the graph ({sync_error}); the session keeps it for `gpt-pet memory sync`")
        line = {
            "n": number,
            "at": now_iso(),
            "ontology": ONTOLOGY_VERSION,
            "steps": [step.get("step") for step in job.steps],
            "ticks": [step.get("tick") for step in job.steps],
            "frames": [str(v["frame"]) for v in picked],
            "extracted": answer is not None,
            "skipped": reason,
            "model": self.extractor.model_name if call is not None and self.extractor is not None else None,
            "seconds": call.seconds if call is not None else None,
            "usage": call.usage if call is not None else None,
            "cost_usd": call.cost_usd if call is not None else None,
            "known": [vars(k) for k in known],
            "previous_room": derived.previous_room,
            "answer": answer.model_dump() if answer is not None else None,
            "raw": call.text[:4000] if call is not None and answer is None and call.text else None,
            "facts": facts_json(derived.facts) if derived.facts is not None else None,
            "counts": derived.facts.counts() if derived.facts is not None else None,
            "added": derived.added,
            "robot_room": derived.robot_room,
            "rows": row_counts(derived.rows),
            "synced": synced,
            "sync_error": sync_error,
        }
        job.written = True
        await asyncio.to_thread(self._append, line)
        if self.on_written is not None:
            try:
                self.on_written(written_summary(self.session, line))
            except Exception as exc:  # noqa: BLE001
                log.warning("memory: could not announce extraction %d: %s", number, exc)
        return line

    def _images(self, picked: Sequence[Mapping[str, Any]]) -> list[tuple[bytes, str]]:
        return [((self.directory / str(v["frame"])).read_bytes(), mime_of(str(v["frame"]))) for v in picked]

    def _append(self, line: Mapping[str, Any]) -> None:
        with (self.directory / MEMORY_FILE).open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(line, default=str) + "\n")


def written_summary(session: str, line: Mapping[str, Any]) -> dict[str, Any]:
    """The portal's `memory` event: an extraction landed (in the graph when `synced`)."""
    return {
        "session": session,
        "n": line.get("n"),
        "steps": line.get("steps"),
        "extracted": line.get("extracted"),
        "skipped": line.get("skipped"),
        "robot_room": line.get("robot_room"),
        "added": sorted(set((line.get("added") or {}).values())),
        "counts": line.get("counts"),
        "seconds": line.get("seconds"),
        "cost_usd": line.get("cost_usd"),
        "synced": line.get("synced"),
    }
