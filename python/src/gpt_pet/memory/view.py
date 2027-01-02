"""What the portal's Memory view reads (gptpet-plans: Knowledge Graph Memory 01_01_2027): the
session folders and the graph, behind `/api/memory/*` so the browser never sees the Neo4j
credentials.

    GET /api/memory/sessions                  every session folder: when, steps, extractions, cost
    GET /api/memory/graph?session=&limit=     {available, error, nodes, edges}
    GET /api/memory/node/{key}                a node: properties, relations, frames, steps
    GET /api/memory/frames/{session}/{file}   a frame of a session (only under its frames/)

Graph nodes are the ontology's entities plus one "robot" node whose edges sum up the steps'
DROVE_TO and GREETED (the steps themselves would bury the home under provenance).
"""
from __future__ import annotations

from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import Any

from gpt_pet.memory.graph import GraphClient, GraphError
from gpt_pet.memory.ontology import MODEL_RELATIONS
from gpt_pet.memory.session import load_session, session_dirs
from gpt_pet.trace import FRAMES_DIR

ROBOT_KEY = "robot"
GRAPH_LIMIT = 400
FRAME_LIMIT = 12
STEP_LIMIT = 20
HIDDEN_PROPS = ("sessions", "evidence")

NODES = """
MATCH (e:Entity)
WHERE $session IS NULL OR $session IN coalesce(e.sessions, [])
RETURN e.key AS key, [x IN labels(e) WHERE x <> 'Entity'][0] AS label, properties(e) AS props
ORDER BY e.last_seen DESC
LIMIT $limit
"""

EDGES = """
MATCH (a:Entity)-[r]->(b:Entity)
WHERE a.key IN $keys AND b.key IN $keys AND type(r) IN $types
  AND ($session IS NULL OR $session IN coalesce(r.sessions, []))
RETURN a.key AS from, b.key AS to, type(r) AS type,
       {times: r.times, confidence: r.confidence, first_seen: r.first_seen, last_seen: r.last_seen} AS props
"""

ROBOT_EDGES = """
MATCH (st:Step)-[r:DROVE_TO|GREETED]->(b:Entity)
WHERE b.key IN $keys AND ($session IS NULL OR st.session = $session)
RETURN b.key AS to, type(r) AS type, count(*) AS times, collect(DISTINCT r.outcome) AS outcomes, max(st.at) AS last_seen
"""

NODE = """
MATCH (e:Entity {key: $key})
RETURN e.key AS key, [x IN labels(e) WHERE x <> 'Entity'][0] AS label, properties(e) AS props
"""

NODE_RELATIONS = """
MATCH (e:Entity {key: $key})-[r]-(o:Entity)
RETURN type(r) AS type, startNode(r) = e AS outgoing, o.key AS other, [x IN labels(o) WHERE x <> 'Entity'][0] AS other_label,
       coalesce(o.name, o.category, o.key) AS other_caption, r.times AS times, r.confidence AS confidence,
       r.first_seen AS first_seen, r.last_seen AS last_seen
ORDER BY r.last_seen DESC
"""

NODE_FRAMES = """
MATCH (e:Entity {key: $key})-[s:SEEN_IN]->(o:Observation)
RETURN o.session AS session, o.file AS file, o.tick AS tick, o.at AS at, s.marker AS marker, s.bbox AS bbox,
       s.detector_label AS detector_label, s.confidence AS confidence
ORDER BY o.at DESC
LIMIT $limit
"""

NODE_STEPS = """
MATCH (st:Step)-[r:DROVE_TO|GREETED]->(e:Entity {key: $key})
RETURN type(r) AS type, st.session AS session, st.tick AS tick, st.at AS at, r.outcome AS outcome, st.goal AS goal
ORDER BY st.at DESC
LIMIT $limit
"""


def caption(label: str, props: Mapping[str, Any]) -> str:
    """Pure: a node's name in the view."""
    if label == "Room":
        return str(props.get("name") or props.get("category") or props.get("key") or "room")
    if label == "Person":
        appearance = str(props.get("appearance") or props.get("description") or "")
        return f"person: {appearance}" if appearance else "person"
    return str(props.get("category") or props.get("key") or label.lower())


def node_json(key: str, label: str, props: Mapping[str, Any]) -> dict[str, Any]:
    shown = {k: v for k, v in props.items() if k not in HIDDEN_PROPS}
    return {"key": key, "label": label, "caption": caption(label, props), "props": shown, "sessions": list(props.get("sessions") or [])}


def robot_edges(rows: Iterable[Mapping[str, Any]]) -> list[dict[str, Any]]:
    return [
        {
            "type": str(r["type"]),
            "from": ROBOT_KEY,
            "to": str(r["to"]),
            "props": {"times": int(r.get("times") or 0), "outcomes": [o for o in r.get("outcomes") or [] if o], "last_seen": r.get("last_seen")},
        }
        for r in rows
    ]


class MemoryView:
    """The Memory view's reads; `roots` are where session folders live (`[memory] dir`, and the
    server's `--trace DIR`)."""

    def __init__(self, graph: GraphClient | None, roots: Iterable[Path]) -> None:
        self.graph = graph
        self.roots = [Path(root) for root in roots]

    async def close(self) -> None:
        if self.graph is not None:
            await self.graph.close()

    # --- folders ---

    def session_dir(self, session: str) -> Path | None:
        if not session or "/" in session or "\\" in session or session.startswith("."):
            return None
        for root in self.roots:
            candidate = root / session
            if candidate.is_dir():
                return candidate
        return None

    def sessions(self) -> list[dict[str, Any]]:
        out = []
        seen: set[str] = set()
        for root in self.roots:
            for path in session_dirs(root):
                if path.name in seen:
                    continue
                seen.add(path.name)
                session = load_session(path)
                lines = session.extractions
                if not lines and not (path / "steps.jsonl").is_file():
                    continue
                out.append(
                    {
                        "id": session.id,
                        "started_at": session.started_at,
                        "profile": session.meta.get("profile"),
                        "imported": bool(session.meta.get("imported_from")),
                        "steps": len(session.steps),
                        "extractions": len(lines),
                        "answered": sum(1 for line in lines if line.get("extracted")),
                        "unsynced": sum(1 for line in lines if not line.get("synced")),
                        "cost_usd": round(sum(float(line.get("cost_usd") or 0) for line in lines), 4),
                    }
                )
        return sorted(out, key=lambda s: str(s.get("started_at") or s["id"]), reverse=True)

    def frame_path(self, session: str, file: str) -> Path | None:
        """The frame file, only when it is under the session's frames/ folder."""
        directory = self.session_dir(session)
        if directory is None or not file.startswith(f"{FRAMES_DIR}/") or ".." in Path(file).parts or Path(file).is_absolute():
            return None
        frames = (directory / FRAMES_DIR).resolve()
        path = (directory / file).resolve()
        if frames not in path.parents or not path.is_file():
            return None
        return path

    # --- the graph ---

    def _unavailable(self, error: str) -> dict[str, Any]:
        return {"available": False, "error": error, "nodes": [], "edges": []}

    async def graph_json(self, session: str | None = None, limit: int = GRAPH_LIMIT) -> dict[str, Any]:
        if self.graph is None:
            return self._unavailable("no graph: [memory] graph_url is not set")
        session = None if not session or session == "all" else session
        try:
            nodes = await self.graph.query(NODES, {"session": session, "limit": max(1, min(int(limit), 2000))})
            keys = [str(n["key"]) for n in nodes]
            edges = await self.graph.query(EDGES, {"keys": keys, "types": list(MODEL_RELATIONS), "session": session})
            robot = await self.graph.query(ROBOT_EDGES, {"keys": keys, "session": session})
        except GraphError as exc:
            return self._unavailable(str(exc))
        out_nodes = [node_json(str(n["key"]), str(n["label"]), n.get("props") or {}) for n in nodes if n.get("label")]
        out_edges = [{"type": str(e["type"]), "from": str(e["from"]), "to": str(e["to"]), "props": e.get("props") or {}} for e in edges]
        if robot:
            out_nodes.append({"key": ROBOT_KEY, "label": "Robot", "caption": "GPTPet", "props": {}, "sessions": []})
            out_edges += robot_edges(robot)
        return {"available": True, "error": None, "session": session or "all", "nodes": out_nodes, "edges": out_edges}

    async def node_json(self, key: str) -> dict[str, Any] | None:
        if self.graph is None:
            raise GraphError("no graph: [memory] graph_url is not set")
        found = await self.graph.query(NODE, {"key": key})
        if not found:
            return None
        node = node_json(str(found[0]["key"]), str(found[0]["label"]), found[0].get("props") or {})
        relations = await self.graph.query(NODE_RELATIONS, {"key": key})
        frames = await self.graph.query(NODE_FRAMES, {"key": key, "limit": FRAME_LIMIT})
        steps = await self.graph.query(NODE_STEPS, {"key": key, "limit": STEP_LIMIT})
        return {"node": node, "relations": relations, "frames": frames, "steps": steps}
