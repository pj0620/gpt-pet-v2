"""Which node of the graph a sighting belongs to, and the rows to write (gptpet-plans: Knowledge
Graph Memory 01_01_2027, "entity resolution").

- Within a session, a robot-server id (`obj:sofa#1`, `psg:13`) keeps the key it got first
  (`MemoryIndex.ids`): the model is not asked twice. A person goes by who the brain takes them
  for (`People.key`).
- A new id gets the known key the model picked for it (from the prompt's known entities, which
  may come from earlier sessions), or a new key. New keys are derived from the session and the
  id (`short_hash`), so extracting a session again gives the same keys and a re-sync the same
  graph.
- Rooms are merged by name; a room of the same name more than ROOM_SPLIT_M from everywhere the
  robot was in it this session is another room ("bedroom-2").
- The brain's own facts need no model: sessions, steps, observations, SEEN_IN for every id
  already resolved, the robot's room per step, drives (DROVE_TO; a passageway is the server's
  own geometry, so a drive to one makes it an entity) and greetings (GREETED; a person is the
  pose detector's, so a greeting makes them an entity). Objects come from the model only: the
  object detector's labels are too often wrong (run 8: a sofa cushion as a "Toilet").

Pure: no I/O. The rows are what `gpt_pet.memory.graph` writes.
"""
from __future__ import annotations

import hashlib
import math
import re
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

from gpt_pet.memory.ontology import (
    ASSUMED_ROOM_FACTOR,
    KNOWN_LIMIT,
    ROBOT_ROOM,
    Facts,
    Known,
    Marker,
    ThingFact,
)

ROOM_SPLIT_M = 4.0
REPORT_LIMIT = 600
RECENT_KNOWN = 8
"""This session's entities seen last, listed first wherever they are (MemoryIndex.known_for)."""


def slug(text: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", str(text).lower()).strip("-")[:40] or "thing"


def short_hash(*parts: Any) -> str:
    return hashlib.sha1("|".join(str(p) for p in parts).encode("utf-8")).hexdigest()[:6]


def observation_key(session: str, frame: str) -> str:
    return f"{session}/{frame}"


def step_key(session: str, step: int) -> str:
    return f"{session}/step-{step}"


def thing_key(label: str, category: str, session: str, basis: str) -> str:
    """A new entity's key: `object:sofa-1a2b3c`, `passage:doorway-4d5e6f`, `person:7a8b9c`."""
    digest = short_hash(session, basis)
    if label == "Person":
        return f"person:{digest}"
    prefix = "passage" if label == "Passageway" else "object"
    return f"{prefix}:{slug(category)}-{digest}"


@dataclass
class MemoryIndex:
    """What the memory knows while it works through a session."""

    ids: dict[str, str] = field(default_factory=dict)
    """Robot-server ids (and the brain's person keys) -> entity keys, this session."""
    entities: dict[str, Known] = field(default_factory=dict)
    """Every entity known (earlier sessions from the graph, and this one), by key."""
    room_spots: dict[str, list[tuple[float, float]]] = field(default_factory=dict)
    """Where the robot was in each room this session (this session's map)."""
    current_room: str = ""
    """The room the robot was in at the last extraction."""

    def rooms(self) -> list[Known]:
        return [k for k in self.entities.values() if k.label == "Room"]

    def key_of(self, marker: Marker) -> str:
        """The entity a marker's id (or the person the brain took it for) stands for so far."""
        return (self.ids.get(marker.person) if marker.person else None) or self.ids.get(marker.id) or ""

    def known_for(self, room: str = "", limit: int = KNOWN_LIMIT, session: str = "", first: Iterable[str] = ()) -> list[Known]:
        """What the extraction prompt lists, `limit` in all: every room; the entities of `first`
        (what the frames' marker ids stood for so far); then what `session` has seen: the
        RECENT_KNOWN seen last wherever they were (so a drive into another room loses none of
        it; run 8 made a second TV when the list followed the room it drove out of), then the
        rest of `room`'s, then the others, each most recently seen first (run 8 made three
        fridges when the kitchen's from twenty ticks before fell off the list); then the rest of
        `room` (every room when not known yet) from earlier sessions, most seen first. This
        session's things take up to two thirds of the places, more when the rest is short."""
        rooms = self.rooms()
        lead = [self.entities[key] for key in dict.fromkeys(first) if key in self.entities and self.entities[key].label != "Room"]
        listed = {k.key for k in lead}
        places = max(0, limit - len(rooms) - len(lead))
        others = [k for k in self.entities.values() if k.label != "Room" and k.key not in listed]
        here = sorted((k for k in others if session and k.session == session), key=lambda k: k.last_seen, reverse=True)
        here = here[:RECENT_KNOWN] + sorted(here[RECENT_KNOWN:], key=lambda k: bool(room) and k.room == room, reverse=True)
        older = sorted(
            (k for k in others if not (session and k.session == session) and (not room or k.room == room)),
            key=lambda k: (k.seen, k.last_seen),
            reverse=True,
        )
        take = min(len(here), max(places * 2 // 3, places - len(older)))
        return rooms + lead + here[:take] + older[: places - take]

    def learn(self, known: Iterable[Known]) -> None:
        for k in known:
            self.entities[k.key] = k


def _room_key(name: str, kind: str, index: MemoryIndex, robot_xz: tuple[float, float] | None, is_robot_room: bool) -> str:
    base = f"room:{slug(name or kind.replace('_', ' '))}"
    if not is_robot_room or robot_xz is None:
        return base
    candidate, n = base, 1
    while True:
        spots = index.room_spots.get(candidate)
        if not spots or min(math.dist(robot_xz, spot) for spot in spots) <= ROOM_SPLIT_M:
            return candidate
        n += 1
        candidate = f"{base}-{n}"


def id_moved(before: Known | None, key: str, thing: ThingFact) -> bool:
    """Whether an object marker's id stands for something else now than the entity `key` it
    stood for so far: the answer takes it for another known entity, or for another kind of thing
    and no known one. The robot server now and then moves an id onto another thing (run 8:
    obj:laptop#1 on the TV at tick 26, which then renamed the laptop "television")."""
    if thing.known_key:
        return thing.known_key != key
    return before is not None and before.category != thing.category


def _edge(rows: dict[str, list[dict[str, Any]]], relation: str, source: str, target: str, confidence: float, observation: str, at: str | None, session: str, **props: Any) -> None:
    rows.setdefault(relation, []).append(
        {"from": source, "to": target, "confidence": round(confidence, 3), "obs": observation, "at": at, "session": session, "props": props}
    )


def empty_rows() -> dict[str, Any]:
    return {"sessions": [], "steps": [], "observations": [], "entities": {}, "seen_in": [], "relations": {}, "step_relations": {}}


def merge_rows(*parts: Mapping[str, Any]) -> dict[str, Any]:
    out = empty_rows()
    for part in parts:
        for key in ("sessions", "steps", "observations", "seen_in"):
            out[key].extend(part.get(key) or [])
        for key in ("entities", "relations", "step_relations"):
            for name, items in (part.get(key) or {}).items():
                out[key].setdefault(name, []).extend(items)
    return out


def resolve(
    facts: Facts,
    index: MemoryIndex,
    *,
    session: str,
    extraction: int,
    robot_xz: tuple[float, float] | None,
    at: str | None,
    frames: Sequence[tuple[str, str | None]] = (),
) -> tuple[dict[str, Any], dict[str, str]]:
    """The graph rows of one extraction's facts, and the ids it mapped to keys for the first
    time. Updates `index` (ids, entities, the robot's rooms, the current room). `frames`: the
    observation key and time of each frame the model saw, in order (a thing the detector missed
    is SEEN_IN the frame its answer names)."""
    rows = empty_rows()
    entities: dict[str, list[dict[str, Any]]] = rows["entities"]
    relations: dict[str, list[dict[str, Any]]] = rows["relations"]
    added: dict[str, str] = {}
    first_obs = frames[0][0] if frames else next((t.marker.observation for t in facts.things if t.marker is not None), "")

    def frame_of(thing: ThingFact) -> tuple[str, str | None] | None:
        """A thing without a marker: the observation (and time) of the frame it was seen in."""
        return frames[thing.frame - 1] if thing.marker is None and 0 < thing.frame <= len(frames) else None

    room_keys: dict[str, str] = {}
    for room in facts.rooms:
        is_robot = room.ref == ROBOT_ROOM
        key = room.known_key or _room_key(room.name, room.kind, index, robot_xz, is_robot)
        room_keys[room.ref] = key
        name = room.name or (index.entities[key].category if key in index.entities else room.kind.replace("_", " "))
        props = {"name": name, "kind": room.kind, "category": name, "description": room.evidence}
        entities.setdefault("Room", []).append({"key": key, "props": props, "at": at, "confidence": room.confidence, "session": session})
        previous_room = index.entities.get(key)
        index.entities[key] = Known(key, "Room", name, room.evidence, last_seen=at or "", seen=(previous_room.seen if previous_room else 0) + 1, session=session)
        if is_robot and robot_xz is not None:
            index.room_spots.setdefault(key, []).append(robot_xz)

    def room_of(value: str) -> str:
        return room_keys.get(value, value if value.startswith("room:") else "")

    thing_keys: dict[str, str] = {}
    # a thing the answer says is another of its entries (two ids on one thing) comes after it
    for thing in sorted(facts.things, key=lambda t: bool(t.same_as)):
        marker = thing.marker
        basis = (marker.person or marker.id) if marker is not None else f"{extraction}/{thing.ref}"
        existing = index.key_of(marker) if marker is not None else ""
        if existing and existing in index.entities and index.entities[existing].label != thing.label:
            facts.rejects.append({"what": thing.ref, "why": f"{marker.id if marker else thing.ref} is already a {index.entities[existing].label}"})
            continue
        moved = bool(existing) and thing.label == "Object" and id_moved(index.entities.get(existing), existing, thing)
        if moved:
            existing = ""
        key = existing or thing_keys.get(thing.same_as, "") or thing.known_key or thing_key(thing.label, thing.category, session, basis)
        thing_keys[thing.ref] = key
        if marker is not None:
            for source in filter(None, (marker.id, marker.person)):
                if source not in index.ids or (moved and source == marker.id):
                    index.ids[source] = key
                    added[source] = key
        shown = frame_of(thing)
        obs_at = (marker.at if marker is not None else (shown[1] if shown else None)) or at
        props: dict[str, Any] = {"category": thing.category, "description": thing.description}
        if marker is not None:
            props["detector_label"] = marker.label
            props["detector_label_correct"] = thing.detector_label_correct
            if thing.label != "Person" and marker.x is not None:
                props["x"], props["z"] = marker.x, marker.z
        if thing.label == "Person":
            props.update({"appearance": thing.description, "posture": thing.posture, "activity": thing.activity})
        entities.setdefault(thing.label, []).append({"key": key, "props": props, "at": obs_at, "confidence": thing.confidence, "session": session})
        room = room_of(thing.room)
        previous = index.entities.get(key)
        index.entities[key] = Known(
            key,
            thing.label,
            thing.category,
            thing.description or (previous.description if previous else ""),
            room=room or (previous.room if previous else ""),
            last_seen=obs_at or "",
            seen=(previous.seen if previous else 0) + 1,
            session=session,
        )
        observation = marker.observation if marker is not None else (shown[0] if shown else first_obs)
        if shown is not None:
            rows["seen_in"].append({"from": key, "observation": shown[0], "props": {"confidence": round(thing.confidence, 3)}, "at": obs_at, "session": session})
        if marker is not None:
            seen: dict[str, Any] = {"marker": marker.marker, "detector_label": marker.label, "confidence": round(thing.confidence, 3)}
            if marker.distance_m is not None:
                seen["distance_m"] = marker.distance_m
            if marker.x is not None:
                seen["x"], seen["z"] = marker.x, marker.z
            if marker.bbox is not None:
                seen["bbox"] = list(marker.bbox)
            rows["seen_in"].append({"from": key, "observation": marker.observation, "props": seen, "at": obs_at, "session": session})
        if room and thing.label in ("Object", "Person"):
            confidence = thing.confidence * (ASSUMED_ROOM_FACTOR if thing.room_assumed else 1.0)
            _edge(relations, "LOCATED_IN", key, room, confidence, observation, obs_at, session)
        if thing.label == "Passageway":
            for target in filter(None, {room_of(thing.room) or room_keys.get(ROBOT_ROOM, ""), room_of(thing.leads_to)}):
                _edge(relations, "CONNECTS", key, target, thing.confidence, observation, obs_at, session)

    for relation in facts.relations:
        source = thing_keys.get(relation.subject, relation.subject if relation.subject in index.entities else "")
        target = thing_keys.get(relation.object, relation.object if relation.object in index.entities else "")
        if not source or not target or source == target:
            continue
        subject = next((t for t in facts.things if t.ref == relation.subject), None)
        if subject is not None and subject.marker is not None:
            observation, seen_at = subject.marker.observation, subject.marker.at
        else:
            shown = frame_of(subject) if subject is not None else None
            observation, seen_at = shown if shown is not None else (first_obs, None)
        _edge(relations, relation.relation, source, target, relation.confidence, observation, seen_at or at, session)

    if facts.robot_room is not None:
        index.current_room = room_keys.get(ROBOT_ROOM, index.current_room)
    return rows, added


def step_person_ids(step: Mapping[str, Any]) -> dict[str, str]:
    """A step's robot-server person ids -> who the brain took them for (from its views)."""
    out: dict[str, str] = {}
    for view in step.get("views") or []:
        for d in view.get("destinations") or []:
            if d.get("person"):
                out[str(d["id"])] = str(d["person"])
    return out


def brain_rows(
    meta: Mapping[str, Any],
    steps: Iterable[Mapping[str, Any]],
    index: MemoryIndex,
    *,
    robot_room: str = "",
    previous_room: str = "",
) -> tuple[dict[str, Any], dict[str, str]]:
    """The rows the brain's own records give, for `steps` (no model): the session, the steps and
    their observations, SEEN_IN for ids already resolved, IN_ROOM (`robot_room`, the extraction's
    room for these steps), DROVE_TO, GREETED, and CONNECTS for a drive through a passageway that
    took the robot from `previous_room` into another room. Returns the rows and the ids it mapped
    to new keys (passageways driven to, people greeted)."""
    rows = empty_rows()
    added: dict[str, str] = {}
    session = str(meta.get("run_id") or "")
    rows["sessions"].append(
        {"key": session, "props": {k: meta.get(k) for k in ("run_id", "profile", "source", "started_at", "url") if meta.get(k) is not None}}
    )

    def person_key(person: str) -> str:
        key = index.ids.get(person)
        if key is None:
            key = thing_key("Person", "person", session, person)
            index.ids[person] = key
            added[person] = key
            rows["entities"].setdefault("Person", []).append({"key": key, "props": {"category": "person"}, "at": None, "confidence": 1.0, "session": session})
            index.entities.setdefault(key, Known(key, "Person", "person", session=session))
        return key

    def passage_key(drive: Mapping[str, Any]) -> str | None:
        """A passageway the robot drove to is an entity (the server's own geometry, no model)."""
        destination = str(drive.get("destination_id") or "")
        target = index.ids.get(destination)
        if target is None and destination.startswith("psg:"):
            label = str(drive.get("label") or "passage")
            target = thing_key("Passageway", label, session, destination)
            index.ids[destination] = target
            added[destination] = target
            rows["entities"].setdefault("Passageway", []).append({"key": target, "props": {"category": label}, "at": drive.get("at"), "confidence": 1.0, "session": session})
            index.entities.setdefault(target, Known(target, "Passageway", label, session=session))
        return target

    for step in steps:
        key = step_key(session, int(step.get("step") or 0))
        goal = step.get("goal") or {}
        targets = [passage_key(drive) for drive in step.get("drives") or []]  # before the views: they saw it too
        props = {
            "session": session,
            "step": step.get("step"),
            "tick": step.get("tick"),
            "at": step.get("at"),
            "seconds": step.get("seconds"),
            "goal": goal.get("goal"),
            "goal_id": goal.get("goal_id"),
            "goal_kind": goal.get("goal_kind"),
            "decision": goal.get("status"),
            "report": str(step.get("report") or "")[:REPORT_LIMIT],
        }
        rows["steps"].append({"key": key, "session": session, "props": {k: v for k, v in props.items() if v is not None}})
        persons = step_person_ids(step)
        decisions = {str(e.get("person")): str(e.get("decision")) for e in step.get("engagements") or [] if e.get("person")}
        greeted: dict[str, dict[str, Any]] = {}
        for greeting in step.get("greetings") or []:
            server_id = str(greeting.get("server_id") or "")
            if server_id:
                person = persons.get(server_id, server_id)
                greeted[person] = {"outcome": decisions.get(person, "unknown"), "at": greeting.get("at")}
        for person, decision in decisions.items():
            greeted.setdefault(person, {"outcome": decision, "at": None})
        greeted_keys = {person: person_key(person) for person in greeted}  # before the views: they were in sight
        for view in step.get("views") or []:
            if not view.get("frame"):
                continue
            obs = observation_key(session, str(view["frame"]))
            agent = view.get("agent") or {}
            camera = view.get("camera") or {}
            obs_props = {
                "session": session,
                "file": view["frame"],
                "tick": view.get("tick"),
                "at": view.get("at"),
                "by": view.get("by"),
                "x": agent.get("x"),
                "z": agent.get("z"),
                "yaw": agent.get("yaw"),
                "tilt_deg": camera.get("tilt_deg"),
            }
            rows["observations"].append({"key": obs, "step": key, "props": {k: v for k, v in obs_props.items() if v is not None}})
            for d in view.get("destinations") or []:
                target = index.ids.get(str(d.get("person") or "")) or index.ids.get(str(d.get("id")))
                if not target:
                    continue
                seen = {"marker": d.get("marker"), "detector_label": d.get("label")}
                for name in ("distance_m", "x", "z", "bbox"):
                    if d.get(name) is not None:
                        seen[name] = d[name]
                rows["seen_in"].append({"from": target, "observation": obs, "props": seen, "at": view.get("at"), "session": session})
        if robot_room:
            rows["step_relations"].setdefault("IN_ROOM", []).append({"step": key, "to": robot_room, "props": {}})
        for drive, target in zip(step.get("drives") or [], targets, strict=True):
            if target is None:
                continue
            props = {k: drive.get(k) for k in ("outcome", "traveled_m", "waited_s", "at") if drive.get(k) is not None}
            rows["step_relations"].setdefault("DROVE_TO", []).append({"step": key, "to": target, "props": props})
            moved_rooms = robot_room and previous_room and robot_room != previous_room
            if moved_rooms and drive.get("outcome") == "succeeded" and target.startswith("passage:"):
                for room in (previous_room, robot_room):
                    _edge(rows["relations"], "CONNECTS", target, room, 1.0, "", drive.get("at"), session, by="drive")
        for person, props in greeted.items():
            rows["step_relations"].setdefault("GREETED", []).append(
                {"step": key, "to": greeted_keys[person], "props": {k: v for k, v in props.items() if v is not None}}
            )
    return rows, added


def markers_for(views: Iterable[Mapping[str, Any]], session: str) -> list[Marker]:
    """The markers of the frames of an extraction, numbered from 1 in the order given."""
    out: list[Marker] = []
    for number, view in enumerate(views, start=1):
        obs = observation_key(session, str(view.get("frame")))
        for d in view.get("destinations") or []:
            if not isinstance(d.get("marker"), int):
                continue
            bbox = d.get("bbox")
            out.append(
                Marker(
                    frame=number,
                    marker=int(d["marker"]),
                    id=str(d["id"]),
                    kind=str(d.get("kind") or "object"),
                    label=str(d.get("label") or ""),
                    distance_m=d.get("distance_m"),
                    x=d.get("x"),
                    z=d.get("z"),
                    person=str(d.get("person") or ""),
                    observation=obs,
                    at=view.get("at"),
                    bbox=tuple(bbox) if isinstance(bbox, (list, tuple)) and len(bbox) == 4 else None,
                )
            )
    return out
