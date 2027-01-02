"""The memory's fixed ontology (v1): what an extraction may say, and the check before anything is
written (gptpet-plans: Knowledge Graph Memory 01_01_2027).

Entities (Neo4j labels; all four also carry `:Entity`): Room, Object, Passageway, Person.

Relations an extraction gives:
- LOCATED_IN: Object / Person -> Room (from each thing's `room`);
- CONNECTS: Passageway -> Room (the robot's room, and the room a passageway `leads_to`);
- NEAR, ON: Object / Person -> Object; USES: Person -> Object (from `relations`).

The brain adds provenance without a model (see `gpt_pet.memory.graph`): Session -HAS_STEP-> Step
-SAW-> Observation, Entity -SEEN_IN-> Observation, Step -IN_ROOM-> Room, Step -DROVE_TO->
Object / Passageway, Step -GREETED-> Person.

`Extraction` is the model's answer (its response schema; plain types only, because OpenAI's
strict structured outputs take no numeric bounds). `validate` checks an answer against the
frames' markers it was given and the entities the memory already knows, and returns the `Facts`
worth writing together with everything it turned down and why. Pure: no I/O.
"""
from __future__ import annotations

import re
from collections.abc import Iterable
from dataclasses import dataclass, field
from typing import Any, Literal, get_args

from pydantic import BaseModel, Field, model_validator

ONTOLOGY_VERSION = 1

ENTITY_LABELS = ("Room", "Object", "Passageway", "Person")
THING_LABELS = {"object": "Object", "person": "Person", "passageway": "Passageway"}
"""An extraction's thing kinds -> their labels ("nothing" is no entity)."""

RoomKind = Literal["kitchen", "living_room", "dining_room", "bedroom", "bathroom", "hallway", "office", "entrance", "other", "unknown"]
ThingKind = Literal["object", "person", "passageway", "nothing"]
Posture = Literal["standing", "walking", "sitting", "lying", "crouching", "n/a"]
PairRelation = Literal["NEAR", "ON", "USES"]
ROOM_KINDS = get_args(RoomKind)
PAIR_RELATIONS = get_args(PairRelation)

MODEL_RELATIONS: dict[str, tuple[frozenset[str], frozenset[str]]] = {
    "LOCATED_IN": (frozenset({"Object", "Person"}), frozenset({"Room"})),
    "CONNECTS": (frozenset({"Passageway"}), frozenset({"Room"})),
    "NEAR": (frozenset({"Object", "Person"}), frozenset({"Object"})),
    "ON": (frozenset({"Object", "Person"}), frozenset({"Object"})),
    "USES": (frozenset({"Person"}), frozenset({"Object"})),
}
"""Every relation an extraction may produce: (subject labels, object labels)."""
BRAIN_RELATIONS = ("HAS_STEP", "SAW", "SEEN_IN", "IN_ROOM", "DROVE_TO", "GREETED")

ROBOT_ROOM = "room1"
"""How an answer refers to the room the robot is in; rooms seen through a passage are room2, room3..."""
MAX_NEW_THINGS = 5
"""Things without a marker one extraction may add (what the detector missed)."""
ASSUMED_ROOM_M = 4.0
ASSUMED_ROOM_FACTOR = 0.8
"""An object or person the answer gives no room is taken to be in the robot's room when it is this
close (or has no distance), at this much of the thing's confidence: the camera mostly sees the
room it is in, and models often leave the room out (run 8, Gemini Flash-Lite)."""
MARKER_REF = re.compile(r"^f(\d+)m(\d+)$")
NEW_REF = re.compile(r"^new(\d+)$")
ROOM_REF = re.compile(r"^room(\d+)$")


# --- the model's answer (its response schema) ------------------------------------------------


class RoomAnswer(BaseModel):
    known_key: str = Field(description='The key of one of the known rooms if it is clearly that room, else "".')
    name: str = Field(description='A short lower-case name ("kitchen", "living room", "bedroom"); "" if you cannot tell.')
    kind: RoomKind
    evidence: str = Field(description='A few words on what shows it ("sofa, TV and rug").')
    confidence: float = Field(description="0 to 1.")


class ThingAnswer(BaseModel):
    ref: str = Field(description='"f<frame>m<marker>" for a numbered marker (frames count from 1), or "new1", "new2"... for something without a marker.')
    frame: int = Field(description="For something without a marker (new1...): the frame it shows best in (1, 2...); 0 for a marker.")
    kind: ThingKind
    category: str = Field(description='What it really is: lower case, singular, a common name ("sofa", "laptop", "doorway").')
    detector_label_correct: Literal["yes", "no", "n/a"]
    description: str = Field(description="A few words that tell it apart; for a person, clothes and hair only (never skin, age, gender or ethnicity).")
    known_key: str = Field(description='The key of a known entity if this is clearly that same thing; the ref of another of your things if two markers show this one thing; else "".')
    room: str = Field(description='room1 for anything in the robot\'s room (most things), room2... for a room seen through a passage, a known room key, or "" if you really cannot tell.')
    leads_to: str = Field(description='For a passageway: the room it opens into (room2..., a known room key), else "".')
    posture: Posture
    activity: str = Field(description='For a person: what they are doing ("working on a laptop"), else "".')
    confidence: float = Field(description="0 to 1.")

    @model_validator(mode="before")
    @classmethod
    def _older_answers(cls, data: Any) -> Any:
        """Answers kept before `frame` was asked for read as giving none (the schema still requires it)."""
        if isinstance(data, dict) and "frame" not in data:
            return {**data, "frame": 0}
        return data


class RelationAnswer(BaseModel):
    subject: str = Field(description="A thing's ref or a known key.")
    relation: PairRelation
    object: str = Field(description="A thing's ref or a known key.")
    confidence: float = Field(description="0 to 1.")


class Extraction(BaseModel):
    """What a few frames show, in the memory's ontology."""

    robot_room: RoomAnswer
    rooms_seen: list[RoomAnswer] = Field(description="Other rooms visible through a passage, in order: room2, room3...")
    things: list[ThingAnswer]
    relations: list[RelationAnswer]


# --- what the answer is checked against -------------------------------------------------------


@dataclass(frozen=True)
class Marker:
    """One numbered destination in one frame of an extraction."""

    frame: int
    """The frame's number in the request, from 1."""
    marker: int
    id: str
    """The robot server's id (`obj:sofa#1`, `psg:13`): stable within one server run."""
    kind: str
    """The server's kind: "object" or "passage"."""
    label: str
    """The detector's label."""
    distance_m: float | None = None
    x: float | None = None
    z: float | None = None
    """Where it is in this session's map (from the robot's pose, the distance and the bearing)."""
    person: str = ""
    """For a person: who the brain takes them for (`People.key`), else ""."""
    observation: str = ""
    """The frame's observation key (`<session>/<frame file>`)."""
    at: str | None = None
    """When the frame was taken (ISO, UTC)."""
    bbox: tuple[float, float, float, float] | None = None

    @property
    def ref(self) -> str:
        return f"f{self.frame}m{self.marker}"


@dataclass(frozen=True)
class Known:
    """An entity the memory already knows, as the extraction prompt lists it."""

    key: str
    label: str
    category: str
    description: str = ""
    room: str = ""
    last_seen: str = ""
    seen: int = 0
    """How often the memory has seen it (the graph's `times_seen`, plus this session's)."""
    session: str = ""
    """The last session that saw it."""


KNOWN_LIMIT = 40
"""Known entities an extraction prompt lists at most (about 25 tokens a line)."""


# --- what is written ---------------------------------------------------------------------------


@dataclass
class RoomFact:
    ref: str
    """room1 (the robot's room), room2..."""
    known_key: str
    name: str
    kind: str
    evidence: str
    confidence: float


@dataclass
class ThingFact:
    ref: str
    label: str
    category: str
    description: str
    confidence: float
    marker: Marker | None
    """None for a thing the detector missed."""
    detector_label_correct: str = "n/a"
    known_key: str = ""
    room: str = ""
    """A room ref of this answer or a known room key; "" when not known."""
    leads_to: str = ""
    posture: str = "n/a"
    activity: str = ""
    room_assumed: bool = False
    """The answer gave no room; the robot's room is assumed (ASSUMED_ROOM_M)."""
    frame: int = 0
    """For a thing the detector missed: the frame it shows best in (1, 2...); 0 when none fits."""
    same_as: str = ""
    """The ref of another thing of this answer that is the same thing (two ids on one thing)."""


@dataclass
class RelationFact:
    subject: str
    relation: str
    object: str
    """Thing refs of this answer, or known keys."""
    confidence: float


@dataclass
class Facts:
    robot_room: RoomFact | None
    rooms: list[RoomFact]
    """Every room of the answer, the robot's first."""
    things: list[ThingFact]
    relations: list[RelationFact]
    nothing: list[dict[str, Any]] = field(default_factory=list)
    """Markers the model says hold no real thing (the detector's mistakes), with what it saw."""
    rejects: list[dict[str, Any]] = field(default_factory=list)
    """Everything turned down: {"what", "why"}."""

    def counts(self) -> dict[str, int]:
        return {
            "rooms": len(self.rooms),
            "things": len(self.things),
            "relations": len(self.relations),
            "nothing": len(self.nothing),
            "rejects": len(self.rejects),
            "corrected": sum(1 for t in self.things if t.detector_label_correct == "no"),
        }


def _clamp(value: Any) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return 0.0
    return max(0.0, min(1.0, number))


def _clean(text: Any, limit: int = 120) -> str:
    return " ".join(str(text or "").split())[:limit]


def category_name(text: Any) -> str:
    """A category as the memory keeps it: lower case, single spaces, no punctuation at the ends."""
    return _clean(text, 40).lower().strip(" .,:;!?\"'")


def validate(
    answer: Extraction,
    markers: Iterable[Marker],
    known: Iterable[Known] = (),
    *,
    min_confidence: float = 0.5,
    frames: int = 0,
) -> Facts:
    """Pure: the facts of `answer` that hold up. `frames`: how many frames the model saw (0: not
    known, and a new thing's frame is not checked).

    - Rooms and things need `min_confidence`; a room needs a known key, a name or a kind.
    - A thing's ref must be a marker of these frames ("f2m3") or a new thing ("new1", at most
      MAX_NEW_THINGS); a passage marker can only be a passageway (or nothing); a ref counts once.
      An id counts once too: a relation naming its second ref (the model listed one person in two
      frames) goes to the first.
    - A new thing must name the frame it shows in (with one frame shown, that one), so every
      thing the memory keeps is SEEN_IN a frame.
    - A known key must be a known entity with the thing's label; otherwise it is dropped. It may
      instead be the ref of another thing of this answer with that label (one thing with two
      ids), which then gets that thing's entity.
    - A thing's room and a passageway's `leads_to` must name a room of this answer or a known room.
    - A relation must join two things of this answer (or known keys) with labels its type allows.
    """
    by_ref = {m.ref: m for m in markers}
    known_by_key = {k.key: k for k in known}
    rejects: list[dict[str, Any]] = []

    def reject(what: str, why: str) -> None:
        rejects.append({"what": what, "why": why})

    rooms: list[RoomFact] = []
    for index, room in enumerate([answer.robot_room, *answer.rooms_seen]):
        ref = f"room{index + 1}"
        confidence = _clamp(room.confidence)
        known_key = room.known_key.strip()
        if known_key and known_by_key.get(known_key, Known("", "", "")).label != "Room":
            reject(f"{ref} known_key {known_key}", "not a known room")
            known_key = ""
        name = category_name(room.name)
        if confidence < min_confidence:
            reject(ref, f"unsure ({confidence:.2f})")
            continue
        if not known_key and not name and room.kind == "unknown":
            reject(ref, "no room named")
            continue
        rooms.append(RoomFact(ref, known_key, name, room.kind, _clean(room.evidence), confidence))
    room_refs = {room.ref for room in rooms}
    known_rooms = {key for key, k in known_by_key.items() if k.label == "Room"}

    def room_or_blank(value: str, what: str) -> str:
        value = value.strip()
        if not value:
            return ""
        if value in room_refs or value in known_rooms:
            return value
        reject(what, f"no such room {value!r}")
        return ""

    things: list[ThingFact] = []
    nothing: list[dict[str, Any]] = []
    seen_refs: set[str] = set()
    ref_of_id: dict[str, str] = {}
    aliases: dict[str, str] = {}
    """A ref whose id is listed under another ref already -> that ref (its relations go there)."""
    new_count = 0
    for thing in answer.things:
        ref = thing.ref.strip()
        confidence = _clamp(thing.confidence)
        if ref in seen_refs:
            reject(ref, "listed twice")
            continue
        marker = by_ref.get(ref)
        if marker is None and not NEW_REF.match(ref):
            reject(ref, "no such marker")
            continue
        if marker is not None and marker.id in ref_of_id:
            first = ref_of_id[marker.id]
            aliases[ref] = first
            reject(ref, f"{marker.id} is listed under {first} already (its relations go there)")
            continue
        if thing.kind == "nothing":
            seen_refs.add(ref)
            if marker is not None:
                ref_of_id[marker.id] = ref
                nothing.append({"ref": ref, "id": marker.id, "label": marker.label, "saw": category_name(thing.category), "confidence": confidence})
            continue
        if confidence < min_confidence:
            reject(ref, f"unsure ({confidence:.2f})")
            continue
        if marker is not None and marker.kind == "passage" and thing.kind != "passageway":
            reject(ref, f"a passage marker cannot be a {thing.kind}")
            continue
        frame = 0
        if marker is None:
            frame = thing.frame if 1 <= thing.frame <= frames else (1 if frames == 1 else 0)
            if frames and not frame:
                reject(ref, f"no frame {thing.frame} (of {frames})")
                continue
            new_count += 1
            if new_count > MAX_NEW_THINGS:
                reject(ref, "too many new things")
                continue
        label = THING_LABELS[thing.kind]
        category = category_name(thing.category) or (marker.label.lower() if marker is not None else "")
        if not category:
            reject(ref, "no category")
            continue
        known_key, same_as = thing.known_key.strip(), ""
        if MARKER_REF.match(known_key) or NEW_REF.match(known_key):
            same_as, known_key = known_key, ""  # another entry of this answer: checked when all are in
        elif known_key and known_by_key.get(known_key, Known("", "", "")).label != label:
            reject(f"{ref} known_key {known_key}", f"not a known {label}")
            known_key = ""
        seen_refs.add(ref)
        if marker is not None:
            ref_of_id[marker.id] = ref
        room = room_or_blank(thing.room, f"{ref} room")
        near = marker is None or marker.distance_m is None or marker.distance_m <= ASSUMED_ROOM_M
        assumed = not room and ROBOT_ROOM in room_refs and label in ("Object", "Person") and near
        things.append(
            ThingFact(
                ref=ref,
                label=label,
                category=category,
                description=_clean(thing.description),
                confidence=confidence,
                marker=marker,
                detector_label_correct=thing.detector_label_correct if marker is not None else "n/a",
                known_key=known_key,
                room=ROBOT_ROOM if assumed else room,
                leads_to=room_or_blank(thing.leads_to, f"{ref} leads_to") if label == "Passageway" else "",
                posture=thing.posture if label == "Person" else "n/a",
                activity=_clean(thing.activity) if label == "Person" else "",
                room_assumed=assumed,
                frame=frame,
                same_as=same_as,
            )
        )
    by_thing_ref = {t.ref: t for t in things}
    for t in things:
        target = by_thing_ref.get(t.same_as) if t.same_as else None
        if t.same_as and (target is None or target is t or target.label != t.label or target.same_as):
            reject(f"{t.ref} same as {t.same_as}", f"not another {t.label} of this answer")
            t.same_as = ""

    labels = {t.ref: t.label for t in things} | {key: k.label for key, k in known_by_key.items()}
    relations: list[RelationFact] = []
    seen_pairs: set[tuple[str, str, str]] = set()
    for relation in answer.relations:
        subject, obj, kind = relation.subject.strip(), relation.object.strip(), relation.relation
        what = f"{subject} {kind} {obj}"
        subject, obj = aliases.get(subject, subject), aliases.get(obj, obj)
        confidence = _clamp(relation.confidence)
        if confidence < min_confidence:
            reject(what, f"unsure ({confidence:.2f})")
            continue
        if subject not in labels or obj not in labels:
            reject(what, "names something that is not in the answer")
            continue
        if subject == obj:
            reject(what, "a thing and itself")
            continue
        allowed_from, allowed_to = MODEL_RELATIONS[kind]
        if labels[subject] not in allowed_from or labels[obj] not in allowed_to:
            reject(what, f"{kind} does not join a {labels[subject]} to a {labels[obj]}")
            continue
        if (subject, kind, obj) in seen_pairs:
            continue
        seen_pairs.add((subject, kind, obj))
        relations.append(RelationFact(subject, kind, obj, confidence))

    robot_room = next((room for room in rooms if room.ref == ROBOT_ROOM), None)
    return Facts(robot_room=robot_room, rooms=rooms, things=things, relations=relations, nothing=nothing, rejects=rejects)


def allowed(relation: str, subject_label: str, object_label: str) -> bool:
    """Whether the ontology lets `relation` join these labels."""
    pair = MODEL_RELATIONS.get(relation)
    return pair is not None and subject_label in pair[0] and object_label in pair[1]


def facts_json(facts: Facts) -> dict[str, Any]:
    """Facts as plain JSON (for `memory.jsonl`)."""

    def thing(t: ThingFact) -> dict[str, Any]:
        out = {k: v for k, v in vars(t).items() if k != "marker"}
        if t.marker is not None:
            out["marker"] = {"frame": t.marker.frame, "marker": t.marker.marker, "id": t.marker.id, "label": t.marker.label}
        return out

    return {
        "robot_room": vars(facts.robot_room) if facts.robot_room else None,
        "rooms": [vars(r) for r in facts.rooms],
        "things": [thing(t) for t in facts.things],
        "relations": [vars(r) for r in facts.relations],
        "nothing": facts.nothing,
        "rejects": facts.rejects,
    }


def known_lines(known: Iterable[Known], limit: int = KNOWN_LIMIT) -> list[str]:
    """The known entities as the extraction prompt lists them, in the order given
    (`MemoryIndex.known_for` puts what matters most first)."""
    lines = []
    for k in list(known)[:limit]:
        text = f"{k.key}: {k.category}" + (f", {k.description}" if k.description else "")
        if k.room and k.label != "Room":
            text += f" (in {k.room})"
        lines.append(text)
    return lines
