"""Offline: the knowledge-graph memory's pure parts (gpt_pet.memory) on real recorded data: ticks
10-12 of robot run 8 (tests/data/memory; the trace's records, without its frames)."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from gpt_pet.memory.extract import (
    Job,
    MemoryWorker,
    derive,
    effective_lines,
    job_views,
    pick_frames,
    request_text,
)
from gpt_pet.memory.graph import GraphError, clean_props, write_statements
from gpt_pet.memory.ontology import (
    MODEL_RELATIONS,
    Extraction,
    Known,
    allowed,
    known_lines,
    validate,
)
from gpt_pet.memory.resolve import MemoryIndex, brain_rows, markers_for, resolve
from gpt_pet.memory.session import (
    MEMORY_FILE,
    STEPS_FILE,
    SessionRecorder,
    discard_if_empty,
    discard_stale_empty,
    read_jsonl,
    steps_from_records,
)
from gpt_pet.memory.view import MemoryView
from gpt_pet.settings import MemorySettings

DATA = Path(__file__).parent / "data" / "memory"
META = json.loads((DATA / "meta.json").read_text(encoding="utf-8"))
SESSION = META["run_id"]


def run8_steps() -> list[dict[str, Any]]:
    return steps_from_records(read_jsonl(DATA / "run8-ticks10-12.jsonl"), started_at=META["started_at"], session=SESSION)


def thing(ref: str, kind: str, category: str, **extra: Any) -> dict[str, Any]:
    return {
        "ref": ref,
        "kind": kind,
        "category": category,
        "detector_label_correct": extra.pop("correct", "yes"),
        "description": extra.pop("description", ""),
        "known_key": extra.pop("known_key", ""),
        "room": extra.pop("room", "room1"),
        "leads_to": extra.pop("leads_to", ""),
        "posture": extra.pop("posture", "n/a"),
        "activity": extra.pop("activity", ""),
        "confidence": extra.pop("confidence", 0.9),
        **({"frame": extra.pop("frame")} if "frame" in extra else {}),  # left out: an answer kept before `frame`
    }


def room(name: str, kind: str, **extra: Any) -> dict[str, Any]:
    return {"known_key": extra.pop("known_key", ""), "name": name, "kind": kind, "evidence": extra.pop("evidence", ""), "confidence": extra.pop("confidence", 0.9)}


def answer(robot_room: dict[str, Any], things: list[dict[str, Any]], relations: list[dict[str, Any]] = (), rooms_seen: list[dict[str, Any]] = ()) -> Extraction:
    return Extraction.model_validate({"robot_room": robot_room, "rooms_seen": list(rooms_seen), "things": things, "relations": list(relations)})


# --- session steps -------------------------------------------------------------------------------


def test_the_recorded_ticks_become_steps_with_their_views_drives_and_people() -> None:
    steps = run8_steps()
    assert [s["tick"] for s in steps] == [10, 11, 12]
    assert [len(s["views"]) for s in steps] == [8, 15, 19]
    assert all(v["frame"] and v["at"] for s in steps for v in s["views"])
    assert steps[1]["drives"][0] | {"at": None} == {"destination_id": "psg:2", "label": "doorway", "outcome": "interrupted", "traveled_m": 0.37, "waited_s": 5.4, "at": None}
    assert [d["destination_id"] for d in steps[2]["drives"]] == ["psg:3", "psg:7"]
    assert [(g["server_id"], g["state"]) for g in steps[2]["greetings"]] == [("obj:person#11", "off"), ("obj:person#3", "off")]
    assert [(e["person"], e["decision"]) for e in steps[2]["engagements"]] == [("obj:person#4", "not_interested"), ("obj:person#2", "not_interested")]
    assert steps[0]["goal"]["goal"].startswith("look for people in the next room")
    assert steps[0]["cost_usd"] == pytest.approx(0.08566)
    # an old trace has no boxes: markers in the destinations' order, positions straight ahead
    marker = steps[1]["views"][0]["destinations"][0]
    assert marker["marker"] == 1 and marker["xz_approx"] is True


# --- which frames --------------------------------------------------------------------------------


def test_pick_frames_takes_new_looks_and_people_in_time_order() -> None:
    steps = run8_steps()
    picked = pick_frames(job_views([steps[1]]), 4)
    assert [v["frame"] for v in picked] == ["frames/00040-t11.jpg", "frames/00049-t11.jpg", "frames/00050-t11.jpg", "frames/00052-t11.jpg"]
    assert [v["frame"] for v in pick_frames(job_views([steps[1]]), 1)] == ["frames/00040-t11.jpg"]
    # three steps at once: still at most four, the first view first, in time order
    three = pick_frames(job_views(steps), 4)
    assert len(three) == 4 and three[0] is job_views(steps)[0]
    order = [v["seq"] for v in three]
    assert order == sorted(order)
    assert pick_frames([], 4) == [] and pick_frames([{"frame": None}], 4) == []


def test_the_request_lists_what_the_robot_did_each_frame_and_the_known_entities() -> None:
    steps = run8_steps()
    picked = pick_frames(job_views([steps[1]]), 4)
    markers = markers_for(picked, SESSION)
    known = [Known("room:living-room", "Room", "living room"), Known("object:sofa-1a2b3c", "Object", "sofa", "grey sofa", "room:living-room", "2027-01-01T04:00:00")]
    text, frames = request_text([steps[1]], picked, markers, known, "room:living-room (living room)")
    assert "step 2 (tick 11): goal: look for people in the next room" in text and "drives: psg:2 interrupted" in text
    assert "The room the robot was in before: room:living-room (living room)" in text
    assert "object:sofa-1a2b3c: sofa, grey sofa (in room:living-room)" in text
    assert len(frames) == 4 and frames[0].startswith("Frame 1 (image 1): robot at x=")
    assert 'f2m1 obj:cat#2 "Cat"' in frames[1] and "camera tilted +27°" in frames[1]
    assert 'f4m2 psg:3 "opening" (passage)' in frames[3]


# --- the ontology check --------------------------------------------------------------------------


def test_validate_keeps_grounded_facts_and_turns_down_the_rest() -> None:
    steps = run8_steps()
    markers = markers_for(pick_frames(job_views([steps[1]]), 4), SESSION)
    known = [Known("room:kitchen", "Room", "kitchen"), Known("person:abc123", "Person", "person", "grey hoodie")]
    reply = answer(
        room("living room", "living_room"),
        [
            thing("f1m1", "object", "Rug"),
            thing("f2m1", "nothing", "part of the person"),  # the "Cat" box
            thing("f2m2", "person", "person", description="grey hoodie, dark trousers", posture="walking", activity="walking away"),
            thing("f3m1", "object", "cat"),  # obj:cat#2 again, under another ref
            thing("f4m2", "object", "door"),  # a passage marker as an object
            thing("f4m1", "person", "person"),  # obj:person#4 again
            thing("f9m9", "object", "lamp"),  # no such marker
            thing("new1", "object", "tv", correct="yes", room="room2"),  # no room2 in this answer
            thing("new2", "object", "tv stand", confidence=0.2),  # unsure
            thing("new3", "object", "sofa", known_key="person:abc123"),  # known key of another label
        ],
        [
            {"subject": "f2m2", "relation": "NEAR", "object": "f1m1", "confidence": 0.8},
            {"subject": "f1m1", "relation": "USES", "object": "new1", "confidence": 0.8},  # USES needs a person
            {"subject": "f2m2", "relation": "ON", "object": "f9m9", "confidence": 0.8},  # not in the answer
            {"subject": "f2m2", "relation": "NEAR", "object": "f1m1", "confidence": 0.9},  # said twice
            {"subject": "f4m1", "relation": "ON", "object": "f1m1", "confidence": 0.8},  # obj:person#4's second ref: goes to f2m2
        ],
    )
    facts = validate(reply, markers, known, min_confidence=0.5)
    assert facts.robot_room is not None and facts.robot_room.kind == "living_room"
    assert [(t.ref, t.label, t.category) for t in facts.things] == [
        ("f1m1", "Object", "rug"),
        ("f2m2", "Person", "person"),
        ("new1", "Object", "tv"),
        ("new3", "Object", "sofa"),
    ]
    assert facts.things[1].posture == "walking" and facts.things[1].marker is not None and facts.things[1].marker.id == "obj:person#4"
    # new1's room2 is no room of this answer: dropped, and the robot's room assumed instead
    assert (facts.things[2].room, facts.things[2].room_assumed) == ("room1", True) and facts.things[3].known_key == ""
    assert (facts.things[0].room, facts.things[0].room_assumed) == ("room1", False)
    assert facts.nothing == [{"ref": "f2m1", "id": "obj:cat#2", "label": "Cat", "saw": "part of the person", "confidence": 0.9}]
    assert [(r.subject, r.relation, r.object) for r in facts.relations] == [("f2m2", "NEAR", "f1m1"), ("f2m2", "ON", "f1m1")]
    why = {r["what"]: r["why"] for r in facts.rejects}
    assert why["f3m1"].startswith("obj:cat#2 is listed") and why["f4m1"].startswith("obj:person#4 is listed")
    assert why["f4m2"] == "a passage marker cannot be a object" and why["f9m9"] == "no such marker"
    assert why["new2"].startswith("unsure") and why["new1 room"] == "no such room 'room2'"
    assert why["new3 known_key person:abc123"] == "not a known Object"
    assert why["f1m1 USES new1"] == "USES does not join a Object to a Object"
    assert facts.counts()["nothing"] == 1


def test_a_thing_without_a_room_is_in_the_robots_room_only_when_it_is_close() -> None:
    steps = run8_steps()
    markers = markers_for(pick_frames(job_views([steps[1]]), 4), SESSION)
    far = [m.__class__(**{**vars(m), "distance_m": 6.0}) if m.id == "obj:rug#2" else m for m in markers]
    reply = answer(room("living room", "living_room"), [thing("f1m1", "object", "rug", room=""), thing("f2m2", "person", "person", room=""), thing("f4m2", "passageway", "doorway", room="")])
    facts = validate(reply, far)
    assert [(t.ref, t.room, t.room_assumed) for t in facts.things] == [("f1m1", "", False), ("f2m2", "room1", True), ("f4m2", "", False)]
    no_room = validate(answer(room("", "unknown", confidence=0.9), [thing("f2m2", "person", "person", room="")]), markers)
    assert no_room.robot_room is None and no_room.things[0].room == ""


def test_the_ontology_allows_only_its_own_pairs() -> None:
    assert allowed("LOCATED_IN", "Person", "Room") and allowed("LOCATED_IN", "Object", "Room")
    assert allowed("CONNECTS", "Passageway", "Room") and allowed("USES", "Person", "Object")
    assert not allowed("USES", "Object", "Object") and not allowed("LOCATED_IN", "Room", "Room")
    assert not allowed("CONNECTS", "Object", "Room") and not allowed("KNOWS", "Person", "Person")
    assert set(MODEL_RELATIONS) == {"LOCATED_IN", "CONNECTS", "NEAR", "ON", "USES"}


# --- which node a sighting belongs to ------------------------------------------------------------


def test_resolve_keeps_a_robot_id_on_its_first_key_and_gives_the_same_keys_again() -> None:
    steps = run8_steps()

    def one_pass() -> tuple[dict[str, Any], dict[str, Any], MemoryIndex]:
        index = MemoryIndex()
        first_markers = markers_for(pick_frames(job_views([steps[0]]), 4), SESSION)
        first = validate(
            answer(room("living room", "living_room"), [thing("f4m1", "object", "rug"), thing("f3m4", "object", "tv", correct="no"), thing("f2m1", "person", "person")]),
            first_markers,
            min_confidence=0.5,
        )
        rows1, _ = resolve(first, index, session=SESSION, extraction=1, robot_xz=(1.0, 0.0), at="2027-01-01T04:15:21Z")
        second_markers = markers_for(pick_frames(job_views([steps[1]]), 4), SESSION)
        # the rug's line says "so far object:rug-..."; the answer keeps that key, calling it a carpet
        rug = index.ids["obj:rug#2"]
        second = validate(
            answer(
                room("living room", "living_room"),
                [thing("f1m1", "object", "carpet", known_key=rug), thing("f4m2", "passageway", "doorway", leads_to="room2")],
                rooms_seen=[room("kitchen", "kitchen")],
            ),
            second_markers,
            list(index.entities.values()),
            min_confidence=0.5,
        )
        rows2, _ = resolve(second, index, session=SESSION, extraction=2, robot_xz=(1.2, -0.3), at="2027-01-01T04:17:15Z")
        return rows1, rows2, index

    rows1, rows2, index = one_pass()
    rug = index.ids["obj:rug#2"]
    assert rug.startswith("object:rug-")
    assert [e["key"] for e in rows2["entities"]["Object"]] == [rug]  # the same rug, though the model called it a carpet
    assert index.entities[rug].category == "carpet" and index.entities[rug].room == "room:living-room"
    assert index.ids["obj:television#3"].startswith("object:tv-")
    assert {(r["from"], r["to"]) for r in rows2["relations"]["CONNECTS"]} == {(index.ids["psg:3"], "room:living-room"), (index.ids["psg:3"], "room:kitchen")}
    assert index.current_room == "room:living-room"
    again1, again2, again = one_pass()
    assert again.ids == index.ids and again1 == rows1 and again2 == rows2


def test_an_id_the_robot_moved_onto_another_thing_stops_standing_for_the_first() -> None:
    """Run 8: the server's obj:laptop#1 was on the TV at tick 26, and the laptop was renamed
    "television" while the answer had named the TV it knew."""
    steps = run8_steps()
    first_markers = markers_for(pick_frames(job_views([steps[0]]), 4), SESSION)
    second_markers = markers_for(pick_frames(job_views([steps[1]]), 4), SESSION)
    old_sofa = Known("object:sofa-old", "Object", "sofa", "grey sofa", "room:living-room", "2026-12-23T05:00:00Z", 9, "run-old")

    def start() -> tuple[MemoryIndex, str]:
        index = MemoryIndex()
        index.learn([old_sofa])
        facts = validate(answer(room("living room", "living_room"), [thing("f4m1", "object", "rug")]), first_markers, min_confidence=0.5)
        resolve(facts, index, session=SESSION, extraction=1, robot_xz=(1.0, 0.0), at="2027-01-01T04:15:21Z")
        return index, index.ids["obj:rug#2"]

    def then(index: MemoryIndex, category: str, known_key: str = "", extraction: int = 2) -> tuple[str, dict[str, str]]:
        facts = validate(
            answer(room("living room", "living_room"), [thing("f1m1", "object", category, known_key=known_key)]),
            second_markers,
            list(index.entities.values()),
            min_confidence=0.5,
        )
        rows, added = resolve(facts, index, session=SESSION, extraction=extraction, robot_xz=(1.2, -0.3), at="2027-01-01T04:17:15Z")
        return rows["entities"]["Object"][0]["key"], added

    # the prompt says what the id stood for so far, and lists that entity first
    index, rug = start()
    so_far = {m.ref: index.key_of(m) for m in second_markers if index.key_of(m)}
    assert so_far == {"f1m1": rug}
    _, frames = request_text([steps[1]], pick_frames(job_views([steps[1]]), 4), second_markers, index.known_for(session=SESSION, first=so_far.values()), "", so_far)
    assert f", so far {rug}" in frames[0]
    assert [k.key for k in index.known_for(session=SESSION, first=[rug])][:2] == ["room:living-room", rug]  # after the rooms
    # the same kind of thing, no key given: still the rug
    assert then(index, "rug") == (rug, {})
    # another kind of thing that the answer does not know: a new entity, and the id follows it
    index, rug = start()
    ottoman, added = then(index, "ottoman")
    assert ottoman != rug and ottoman.startswith("object:ottoman-") and added == {"obj:rug#2": ottoman}
    assert index.entities[rug].category == "rug" and index.ids["obj:rug#2"] == ottoman
    # ...and back on the rug later: the rug's own key again
    assert then(index, "rug", extraction=3)[0] == rug
    # the answer names another known entity: that one, whatever the id stood for
    index, rug = start()
    assert then(index, "sofa", known_key="object:sofa-old") == ("object:sofa-old", {"obj:rug#2": "object:sofa-old"})
    assert index.entities[rug].category == "rug"


def test_two_markers_the_answer_calls_one_thing_become_one_entity() -> None:
    """Frame 2 of tick 11: the detector's "Cat" and "Person" boxes are both on clothes draped over
    the office chair (labels in experiments/memory)."""
    markers = markers_for(pick_frames(job_views([run8_steps()[1]]), 4), SESSION)
    facts = validate(
        answer(
            room("living room", "living_room"),
            [
                thing("f2m2", "object", "office chair", correct="no", known_key="f2m1"),  # before the entry it names
                thing("f2m1", "object", "office chair", correct="no", description="black mesh office chair, clothes on it"),
                thing("f4m2", "passageway", "opening"),
                thing("f1m1", "object", "rug", known_key="f4m2"),  # a passageway is not this rug
            ],
        ),
        markers,
        min_confidence=0.5,
        frames=4,
    )
    why = {r["what"]: r["why"] for r in facts.rejects}
    assert why == {"f1m1 same as f4m2": "not another Object of this answer"}
    index = MemoryIndex()
    rows, added = resolve(facts, index, session=SESSION, extraction=1, robot_xz=(1.0, 0.0), at="2027-01-01T04:17:15Z")
    chair = index.ids["obj:cat#2"]
    assert chair.startswith("object:office-chair-") and index.ids["obj:person#4"] == chair
    assert added["obj:person#4"] == chair and len([r for r in rows["seen_in"] if r["from"] == chair]) == 2
    assert index.entities[chair].description == "black mesh office chair, clothes on it" and index.entities[chair].seen == 2


def test_the_known_list_leads_with_this_sessions_things_wherever_they_were_seen() -> None:
    index = MemoryIndex()
    index.learn(
        [
            Known("room:kitchen", "Room", "kitchen"),
            Known("room:living-room", "Room", "living room"),
            Known("object:sofa-1", "Object", "sofa", room="room:living-room", last_seen="2026-12-23T05:00:00Z", seen=40, session="run-old"),
            Known("object:lamp-1", "Object", "lamp", room="room:living-room", last_seen="2026-12-23T05:10:00Z", seen=2, session="run-old"),
            Known("object:fridge-1", "Object", "refrigerator", room="room:kitchen", last_seen="2026-12-23T05:20:00Z", seen=30, session="run-old"),
            Known("object:tv-1", "Object", "television", room="room:living-room", last_seen="2027-01-01T04:00:00Z", seen=3, session=SESSION),
            Known("object:oven-1", "Object", "oven", room="room:kitchen", last_seen="2027-01-01T04:10:00Z", seen=1, session=SESSION),
        ]
    )
    # the last extraction was in the kitchen and the robot drove back: this run's TV is listed still
    assert [k.key for k in index.known_for("room:kitchen", session=SESSION)] == [
        "room:kitchen", "room:living-room", "object:oven-1", "object:tv-1", "object:fridge-1"
    ]
    # after this run's things, the room's things from earlier runs, most seen first
    living = index.known_for("room:living-room", session=SESSION)
    assert [k.key for k in living][2:] == ["object:oven-1", "object:tv-1", "object:sofa-1", "object:lamp-1"]
    assert known_lines(living)[2] == "object:oven-1: oven (in room:kitchen)"
    # short of places: this run's things take two thirds of them, the room's most seen the rest
    assert [k.key for k in index.known_for("room:living-room", limit=5, session=SESSION)][2:] == ["object:oven-1", "object:tv-1", "object:sofa-1"]
    # no session yet (the first extraction): the room's things, most seen first
    assert [k.key for k in index.known_for("room:living-room")][2:] == ["object:sofa-1", "object:tv-1", "object:lamp-1"]


def test_after_the_things_seen_last_the_known_list_gives_this_rooms_before_the_rest() -> None:
    """Run 8 made three fridges: by tick 31 the one from tick 12 was behind 26 things seen later."""
    index = MemoryIndex()
    index.learn([Known("room:kitchen", "Room", "kitchen"), Known("room:living-room", "Room", "living room")])
    index.learn([Known("object:fridge-1", "Object", "refrigerator", room="room:kitchen", last_seen="2027-01-01T04:00:00Z", seen=1, session=SESSION)])
    index.learn(
        Known(f"object:chair-{n}", "Object", "chair", room="room:living-room", last_seen=f"2027-01-01T04:{10 + n}:00Z", seen=1, session=SESSION)
        for n in range(12)
    )
    keys = [k.key for k in index.known_for("room:kitchen", limit=12, session=SESSION)]
    # the rooms, the eight seen last, then the kitchen's fridge before the older living-room chairs
    assert keys[:10] == ["room:kitchen", "room:living-room", *(f"object:chair-{n}" for n in range(11, 3, -1))]
    assert keys[10:] == ["object:fridge-1", "object:chair-3"]
    # in the living room the fridge waits its turn
    assert "object:fridge-1" not in [k.key for k in index.known_for("room:living-room", limit=12, session=SESSION)]


def test_a_room_of_the_same_name_far_from_where_the_robot_was_in_it_is_another_room() -> None:
    index = MemoryIndex()
    bedroom = answer(room("bedroom", "bedroom"), [])
    resolve(validate(bedroom, []), index, session=SESSION, extraction=1, robot_xz=(0.0, 0.0), at=None)
    resolve(validate(bedroom, []), index, session=SESSION, extraction=2, robot_xz=(2.0, 1.0), at=None)
    assert index.current_room == "room:bedroom"
    resolve(validate(bedroom, []), index, session=SESSION, extraction=3, robot_xz=(9.0, 0.0), at=None)
    assert index.current_room == "room:bedroom-2"
    known = answer(room("", "unknown", known_key="room:bedroom"), [])
    resolve(validate(known, [], [Known("room:bedroom", "Room", "bedroom")]), index, session=SESSION, extraction=4, robot_xz=(9.0, 0.0), at=None)
    assert index.current_room == "room:bedroom"


def test_the_brain_records_give_steps_observations_drives_and_greetings_without_a_model() -> None:
    steps = run8_steps()
    index = MemoryIndex()
    rows, added = brain_rows(META, steps, index, robot_room="room:living-room", previous_room="room:hallway")
    assert [r["key"] for r in rows["steps"]] == [f"{SESSION}/step-1", f"{SESSION}/step-2", f"{SESSION}/step-3"]
    assert len(rows["observations"]) == 42 and rows["observations"][0]["key"] == f"{SESSION}/frames/00032-t10.jpg"
    drives = rows["step_relations"]["DROVE_TO"]
    assert [d["to"] for d in drives] == [index.ids["psg:2"], index.ids["psg:2"], index.ids["psg:3"], index.ids["psg:7"]]
    assert {d["props"]["outcome"] for d in drives} == {"interrupted"}
    assert "CONNECTS" not in rows["relations"]  # no drive got through
    greeted = {(g["step"], g["to"], g["props"]["outcome"]) for g in rows["step_relations"]["GREETED"]}
    assert (f"{SESSION}/step-2", index.ids["obj:person#4"], "not_interested") in greeted
    assert (f"{SESSION}/step-3", index.ids["obj:person#11"], "unknown") in greeted
    assert set(added) == {"psg:2", "psg:3", "psg:7", "obj:person#4", "obj:person#11", "obj:person#3", "obj:person#2"}
    assert {r["to"] for r in rows["step_relations"]["IN_ROOM"]} == {"room:living-room"}


# --- graph statements ----------------------------------------------------------------------------


def test_write_statements_put_nodes_before_relations_and_keep_to_the_ontology() -> None:
    steps = run8_steps()
    derived = derive(
        META,
        [steps[1]],
        [v["frame"] for v in pick_frames(job_views([steps[1]]), 4)],
        answer(room("living room", "living_room"), [thing("f1m1", "object", "rug"), thing("f2m2", "person", "person", description="grey hoodie")], [{"subject": "f2m2", "relation": "NEAR", "object": "f1m1", "confidence": 0.8}]),
        [],
        MemoryIndex(),
        number=1,
        min_confidence=0.5,
    )
    statements = write_statements(derived.rows)
    kinds = [statement.split("\n")[2].strip() for statement, _ in statements]
    assert kinds[0].startswith("MERGE (s:Session") and kinds[1].startswith("MERGE (s:Session") and kinds[2].startswith("MERGE (st:Step")
    first_relation = next(i for i, (statement, _) in enumerate(statements) if "MERGE (a)-[r:" in statement)
    last_entity = max(i for i, (statement, _) in enumerate(statements) if "MERGE (e:Entity" in statement)
    assert last_entity < first_relation
    near = next(params["rows"] for statement, params in statements if "[r:NEAR]" in statement)
    assert near[0]["evidence"] == f"{SESSION}/frames/00049-t11.jpg" and near[0]["session"] == SESSION
    with pytest.raises(GraphError):
        write_statements({"entities": {"Pet": [{"key": "x"}]}})
    with pytest.raises(GraphError):
        write_statements({"relations": {"OWNS": [{"from": "a", "to": "b"}]}})
    assert clean_props({"a": 1, "b": None, "c": "", "d": {"x": 1}, "e": [1.0, None], "f": []}) == {"a": 1, "e": [1.0]}


def test_a_thing_the_detector_missed_is_seen_in_the_frame_its_answer_names() -> None:
    steps = run8_steps()
    frames = [v["frame"] for v in pick_frames(job_views([steps[1]]), 4)]
    things = [
        thing("f1m1", "object", "rug"),
        thing("new1", "object", "bookshelf", frame=3),
        thing("new2", "object", "floor lamp", frame=9),  # only 4 frames were shown
        thing("new3", "object", "armchair"),  # an answer kept before `frame`: none
    ]
    derived = derive(
        META,
        [steps[1]],
        frames,
        answer(room("living room", "living_room"), things, [{"subject": "new1", "relation": "NEAR", "object": "f1m1", "confidence": 0.8}]),
        [],
        MemoryIndex(),
        number=1,
        min_confidence=0.5,
    )
    assert [(t.ref, t.frame) for t in derived.facts.things] == [("f1m1", 0), ("new1", 3)]
    why = {r["what"]: r["why"] for r in derived.facts.rejects}
    assert why["new2"] == "no frame 9 (of 4)" and why["new3"] == "no frame 0 (of 4)"
    keys = {row["props"]["category"]: row["key"] for row in derived.rows["entities"]["Object"]}
    seen = {row["from"]: row for row in derived.rows["seen_in"]}
    assert seen[keys["bookshelf"]]["observation"] == f"{SESSION}/{frames[2]}" and "marker" not in seen[keys["bookshelf"]]["props"]
    located = {row["from"]: row["obs"] for row in derived.rows["relations"]["LOCATED_IN"]}
    assert located[keys["bookshelf"]] == f"{SESSION}/{frames[2]}"
    [near] = derived.rows["relations"]["NEAR"]
    assert near["from"] == keys["bookshelf"] and near["obs"] == f"{SESSION}/{frames[2]}"
    # one frame shown: that is the frame, whatever the answer says
    one = derive(META, [steps[1]], frames[:1], answer(room("living room", "living_room"), [thing("new1", "object", "armchair")]), [], MemoryIndex(), number=2, min_confidence=0.5)
    [armchair] = one.facts.things
    assert armchair.frame == 1 and [row["observation"] for row in one.rows["seen_in"] if row["from"] == one.rows["entities"]["Object"][0]["key"]] == [f"{SESSION}/{frames[0]}"]


def test_a_later_answered_extraction_takes_over_the_steps_of_a_dropped_one() -> None:
    lines = [
        {"n": 1, "steps": [1], "answer": {"x": 1}},
        {"n": 2, "steps": [2, 3], "answer": None, "skipped": "dropped"},
        {"n": 3, "steps": [4], "answer": None},
        {"n": 4, "steps": [2, 3], "answer": {"x": 2}},
    ]
    assert [line["n"] for line in effective_lines(lines)] == [1, 4, 3]


# --- the worker: which steps each extraction covers ----------------------------------------------


@pytest.mark.parametrize(("every", "expected"), [(1, [[1], [2], [3]]), (3, [[1, 2, 3]]), (2, [[1, 2], [3]]), (0, [[1], [2], [3]])])
async def test_every_step_is_in_exactly_one_extraction_after_the_drain(tmp_path: Path, every: int, expected: list[list[int]]) -> None:
    (tmp_path / "meta.json").write_text(json.dumps(META), encoding="utf-8")
    worker = MemoryWorker(MemorySettings(enabled=True, extract_every=every), tmp_path, META, extractor=None, graph=None)
    for step in run8_steps():
        worker.submit(step)
    await worker.drain(timeout_s=10)
    lines = read_jsonl(tmp_path / MEMORY_FILE)
    assert [line["steps"] for line in lines] == expected
    assert all(not line["extracted"] and not line["synced"] for line in lines)
    assert {line["skipped"] for line in lines} == ({"extract_every = 0"} if every == 0 else {"no model"})
    assert sum(line["rows"]["steps"] for line in lines) == 3 and sum(line["rows"]["observations"] for line in lines) == 42
    worker.submit(run8_steps()[0])  # after the drain nothing more is taken
    assert len(read_jsonl(tmp_path / MEMORY_FILE)) == len(lines) and not (tmp_path / STEPS_FILE).exists()


async def test_the_worker_drops_the_oldest_waiting_extraction_when_it_falls_behind(tmp_path: Path) -> None:
    worker = MemoryWorker(MemorySettings(enabled=True, extract_every=1, queue_max=1), tmp_path, META, extractor=None, graph=None)
    steps = run8_steps()
    for step in steps:  # all three before the worker gets a turn: one may wait, the others are dropped
        worker.submit(step)
    await worker.drain(timeout_s=10)
    lines = read_jsonl(tmp_path / MEMORY_FILE)
    assert worker.dropped == 2 and [line["skipped"] for line in lines].count("dropped: the worker fell behind") == 2
    assert [line["steps"] for line in lines] == [[1], [2], [3]]


def test_process_of_a_job_without_views_needs_no_model(tmp_path: Path) -> None:
    import asyncio

    worker = MemoryWorker(MemorySettings(enabled=True), tmp_path, META)
    step = run8_steps()[0] | {"views": []}
    line = asyncio.run(worker.process(Job([step])))
    assert line["skipped"] == "no frames" and line["rows"]["steps"] == 1 and line["frames"] == []


# --- the Memory view's frames --------------------------------------------------------------------


def test_the_memory_view_serves_only_frames_under_a_sessions_frames_folder(tmp_path: Path) -> None:
    session = tmp_path / "run-x"
    (session / "frames").mkdir(parents=True)
    (session / "frames" / "00001-t1.jpg").write_bytes(b"\xff\xd8\xff")
    (session / "meta.json").write_text("{}", encoding="utf-8")
    (tmp_path / "secret.txt").write_text("no", encoding="utf-8")
    view = MemoryView(None, [tmp_path])
    assert view.frame_path("run-x", "frames/00001-t1.jpg") == (session / "frames" / "00001-t1.jpg").resolve()
    assert view.frame_path("run-x", "frames/../../secret.txt") is None
    assert view.frame_path("run-x", "meta.json") is None
    assert view.frame_path("..", "frames/00001-t1.jpg") is None
    assert view.frame_path("run-x", "/etc/passwd") is None
    assert view.frame_path("run-y", "frames/00001-t1.jpg") is None


def test_a_session_that_recorded_nothing_is_not_kept(tmp_path: Path) -> None:
    empty = SessionRecorder(tmp_path / "run-empty", meta={"run_id": "run-empty"})
    empty.close()
    assert discard_if_empty(tmp_path / "run-empty") and not (tmp_path / "run-empty").exists()
    kept = SessionRecorder(tmp_path / "run-kept", meta={"run_id": "run-kept"})
    kept.close()
    (tmp_path / "run-kept" / STEPS_FILE).write_text(json.dumps({"step": 1, "tick": 1, "views": []}) + "\n", encoding="utf-8")
    assert not discard_if_empty(tmp_path / "run-kept") and (tmp_path / "run-kept").is_dir()
    framed = SessionRecorder(tmp_path / "run-framed", meta={"run_id": "run-framed"})
    framed.view("executor", b"\xff\xd8\xff", "image/jpeg", {"destinations": []}, tick=0)  # a view before any tick ended
    framed.close()
    assert not discard_if_empty(tmp_path / "run-framed")
    assert not discard_if_empty(tmp_path / "not-a-session")


def test_a_killed_pets_empty_session_goes_at_the_next_start_an_hour_on(tmp_path: Path) -> None:
    """A killed `gpt-pet serve` (Playwright stops it so) never reaches `discard_if_empty`."""
    for name in ("run-killed", "run-now"):
        SessionRecorder(tmp_path / name, meta={"run_id": name}).close()
    busy = SessionRecorder(tmp_path / "run-busy", meta={"run_id": "run-busy"})
    busy.close()
    (tmp_path / "run-busy" / STEPS_FILE).write_text(json.dumps({"step": 1, "tick": 1, "views": []}) + "\n", encoding="utf-8")
    started = (tmp_path / "run-killed" / "meta.json").stat().st_mtime
    assert discard_stale_empty(tmp_path, now=started + 60) == []  # a minute on: maybe a pet still starting
    assert discard_stale_empty(tmp_path, now=started + 3601) == ["run-killed", "run-now"]
    assert sorted(p.name for p in tmp_path.iterdir()) == ["run-busy"]
    assert discard_stale_empty(tmp_path / "missing") == []
