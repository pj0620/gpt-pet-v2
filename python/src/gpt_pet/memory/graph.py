"""The memory's graph in Neo4j, through its HTTP Query API (`POST /db/<database>/query/v2`, the
same on Aura and on a self-managed Neo4j 5.25 or later; gptpet-plans: Knowledge Graph Memory
01_01_2027). httpx only: no driver.

Writes are `UNWIND $rows ... MERGE` statements built from the rows of `gpt_pet.memory.resolve`, so
writing the same rows twice changes nothing: a relation keeps a list of its evidence (the
observations, or the drive, that showed it) with `times` its length, `first_seen` / `last_seen`,
the highest `confidence`, and the `sessions` it came from; an entity keeps its `sessions` and
`times_seen` (its SEEN_IN count), and its properties follow its latest sighting.

The user, password and database come from NEO4J_USERNAME, NEO4J_PASSWORD and NEO4J_DATABASE
(`src/gpt_pet/.env`); they are never logged.
"""
from __future__ import annotations

import asyncio
import os
from collections.abc import Iterable, Mapping
from typing import TYPE_CHECKING, Any

import httpx

from gpt_pet.memory.ontology import ENTITY_LABELS, MODEL_RELATIONS, Known

if TYPE_CHECKING:
    from gpt_pet.settings import MemorySettings

CHUNK = 500
STEP_RELATIONS = ("IN_ROOM", "DROVE_TO", "GREETED")
SUPPORT_LABELS = ("Session", "Step", "Observation")


class GraphError(RuntimeError):
    pass


def clean_props(props: Mapping[str, Any] | None) -> dict[str, Any]:
    """Pure: properties Neo4j can keep and that say something (no None, no "", no nested maps)."""
    out: dict[str, Any] = {}
    for key, value in (props or {}).items():
        if value is None or value == "" or isinstance(value, Mapping):
            continue
        if isinstance(value, (list, tuple)):
            value = [v for v in value if v is not None and not isinstance(v, Mapping)]
            if not value:
                continue
        out[key] = value
    return out


def _chunks(rows: list[dict[str, Any]]) -> Iterable[list[dict[str, Any]]]:
    for start in range(0, len(rows), CHUNK):
        yield rows[start : start + CHUNK]


SCHEMA = [
    *(f"CREATE CONSTRAINT {label.lower()}_key IF NOT EXISTS FOR (n:{label}) REQUIRE n.key IS UNIQUE" for label in ("Entity", *ENTITY_LABELS, *SUPPORT_LABELS)),
]

SESSIONS = """
UNWIND $rows AS row
MERGE (s:Session {key: row.key})
SET s += row.props
"""

STEPS = """
UNWIND $rows AS row
MERGE (s:Session {key: row.session})
MERGE (st:Step {key: row.key})
SET st += row.props
MERGE (s)-[:HAS_STEP]->(st)
"""

OBSERVATIONS = """
UNWIND $rows AS row
MERGE (st:Step {key: row.step})
MERGE (o:Observation {key: row.key})
SET o += row.props
MERGE (st)-[:SAW]->(o)
"""

ENTITIES = """
UNWIND $rows AS row
MERGE (e:Entity {{key: row.key}})
SET e:{label}
WITH e, row, (e.last_seen IS NULL OR row.at IS NULL OR row.at >= e.last_seen) AS newer
FOREACH (_ IN CASE WHEN newer THEN [1] ELSE [] END | SET e += row.props)
SET e.first_seen = CASE WHEN row.at IS NULL THEN e.first_seen WHEN e.first_seen IS NULL OR row.at < e.first_seen THEN row.at ELSE e.first_seen END,
    e.last_seen = CASE WHEN row.at IS NULL THEN e.last_seen WHEN e.last_seen IS NULL OR row.at > e.last_seen THEN row.at ELSE e.last_seen END,
    e.confidence = CASE WHEN e.confidence IS NULL OR row.confidence > e.confidence THEN row.confidence ELSE e.confidence END,
    e.sessions = CASE WHEN row.session IS NULL OR row.session IN coalesce(e.sessions, []) THEN e.sessions ELSE coalesce(e.sessions, []) + row.session END
"""

SEEN_IN = """
UNWIND $rows AS row
MATCH (e:Entity {key: row.from})
MATCH (o:Observation {key: row.observation})
MERGE (e)-[r:SEEN_IN]->(o)
SET r += row.props
"""

TIMES_SEEN = """
UNWIND $keys AS key
MATCH (e:Entity {key: key})
SET e.times_seen = COUNT { (e)-[:SEEN_IN]->() }
"""

RELATION = """
UNWIND $rows AS row
MATCH (a:Entity {{key: row.from}})
MATCH (b:Entity {{key: row.to}})
MERGE (a)-[r:{type}]->(b)
WITH r, row, coalesce(r.evidence, []) AS evidence, coalesce(r.sessions, []) AS sessions
SET r.evidence = CASE WHEN row.evidence IN evidence THEN evidence ELSE evidence + row.evidence END,
    r.sessions = CASE WHEN row.session IN sessions THEN sessions ELSE sessions + row.session END,
    r.confidence = CASE WHEN r.confidence IS NULL OR row.confidence > r.confidence THEN row.confidence ELSE r.confidence END,
    r.first_seen = CASE WHEN row.at IS NULL THEN r.first_seen WHEN r.first_seen IS NULL OR row.at < r.first_seen THEN row.at ELSE r.first_seen END,
    r.last_seen = CASE WHEN row.at IS NULL THEN r.last_seen WHEN r.last_seen IS NULL OR row.at > r.last_seen THEN row.at ELSE r.last_seen END
SET r.times = size(r.evidence)
SET r += row.props
"""

STEP_RELATION = """
UNWIND $rows AS row
MATCH (st:Step {{key: row.step}})
MATCH (b:Entity {{key: row.to}})
MERGE (st)-[r:{type}]->(b)
SET r += row.props
"""

IN_ROOM_CLEAR = """
UNWIND $rows AS row
MATCH (st:Step {key: row.step})-[old:IN_ROOM]->(other:Entity)
WHERE other.key <> row.to
DELETE old
"""


def _evidence(row: Mapping[str, Any]) -> str:
    """What showed a relation: its observation, else the brain's record (a drive) and when."""
    return str(row.get("obs") or f"{row.get('session')}/{(row.get('props') or {}).get('by') or 'brain'}/{row.get('at')}")


def write_statements(rows: Mapping[str, Any]) -> list[tuple[str, dict[str, Any]]]:
    """Pure: the statements (and their parameters) that write `rows`, nodes before relations."""
    out: list[tuple[str, dict[str, Any]]] = []

    def add(statement: str, items: list[dict[str, Any]]) -> None:
        for chunk in _chunks(items):
            out.append((statement, {"rows": chunk}))

    add(SESSIONS, [{"key": r["key"], "props": clean_props(r.get("props"))} for r in rows.get("sessions") or [] if r.get("key")])
    add(STEPS, [{"key": r["key"], "session": r["session"], "props": clean_props(r.get("props"))} for r in rows.get("steps") or []])
    add(OBSERVATIONS, [{"key": r["key"], "step": r["step"], "props": clean_props(r.get("props"))} for r in rows.get("observations") or []])
    touched: set[str] = set()
    for label, items in (rows.get("entities") or {}).items():
        if label not in ENTITY_LABELS:
            raise GraphError(f"not an entity label of the ontology: {label}")
        cleaned = [
            {"key": r["key"], "props": clean_props(r.get("props")), "at": r.get("at"), "confidence": float(r.get("confidence") or 0.0), "session": r.get("session")}
            for r in items
        ]
        touched.update(r["key"] for r in cleaned)
        add(ENTITIES.format(label=label), cleaned)
    seen = [{"from": r["from"], "observation": r["observation"], "props": clean_props(r.get("props"))} for r in rows.get("seen_in") or []]
    touched.update(r["from"] for r in seen)
    add(SEEN_IN, seen)
    for relation, items in (rows.get("relations") or {}).items():
        if relation not in MODEL_RELATIONS:
            raise GraphError(f"not a relation of the ontology: {relation}")
        add(
            RELATION.format(type=relation),
            [
                {
                    "from": r["from"],
                    "to": r["to"],
                    "confidence": float(r.get("confidence") or 0.0),
                    "evidence": _evidence(r),
                    "at": r.get("at"),
                    "session": r.get("session"),
                    "props": clean_props(r.get("props")),
                }
                for r in items
            ],
        )
    for relation, items in (rows.get("step_relations") or {}).items():
        if relation not in STEP_RELATIONS:
            raise GraphError(f"not a step relation: {relation}")
        cleaned = [{"step": r["step"], "to": r["to"], "props": clean_props(r.get("props"))} for r in items]
        if relation == "IN_ROOM":
            add(IN_ROOM_CLEAR, cleaned)
        add(STEP_RELATION.format(type=relation), cleaned)
    if touched:
        for chunk in _chunks(sorted(touched)):  # type: ignore[arg-type]
            out.append((TIMES_SEEN, {"keys": chunk}))
    return out


KNOWN = """
MATCH (e:Entity)
OPTIONAL MATCH (e)-[l:LOCATED_IN]->(r:Room)
WITH e, r, l ORDER BY l.last_seen DESC
WITH e, collect(r.key)[0] AS room
RETURN e.key AS key, [x IN labels(e) WHERE x <> 'Entity'][0] AS label, coalesce(e.category, e.name, '') AS category,
       coalesce(e.description, e.appearance, '') AS description, coalesce(room, '') AS room, coalesce(e.last_seen, '') AS last_seen,
       coalesce(e.times_seen, 0) AS seen, coalesce(last(e.sessions), '') AS session
ORDER BY last_seen DESC
LIMIT $limit
"""

FORGET = [
    "MATCH (o:Observation {session: $session}) DETACH DELETE o",
    "MATCH (st:Step {session: $session}) DETACH DELETE st",
    "MATCH (s:Session {key: $session}) DETACH DELETE s",
    """
MATCH ()-[r]->() WHERE $session IN coalesce(r.sessions, [])
SET r.sessions = [x IN r.sessions WHERE x <> $session], r.evidence = [x IN coalesce(r.evidence, []) WHERE NOT x STARTS WITH $prefix]
SET r.times = size(r.evidence)
WITH r WHERE size(r.sessions) = 0
DELETE r
""",
    """
MATCH (e:Entity) WHERE $session IN coalesce(e.sessions, [])
SET e.sessions = [x IN e.sessions WHERE x <> $session]
SET e.times_seen = COUNT { (e)-[:SEEN_IN]->() }
WITH e WHERE size(e.sessions) = 0
DETACH DELETE e
""",
]


class GraphClient:
    """Neo4j over HTTP. One client per process; every call is one statement (its own transaction)."""

    def __init__(self, url: str, *, user: str | None = None, password: str | None = None, database: str | None = None, timeout_s: float = 15.0) -> None:
        self.url = url.rstrip("/")
        self.user = user or os.environ.get("NEO4J_USERNAME") or "neo4j"
        self._password = password if password is not None else os.environ.get("NEO4J_PASSWORD")
        self.database = database or os.environ.get("NEO4J_DATABASE") or "neo4j"
        self.timeout_s = timeout_s
        self._http: httpx.AsyncClient | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self.schema_ready = False

    @classmethod
    def from_settings(cls, settings: MemorySettings) -> GraphClient | None:
        return cls(settings.graph_url) if settings.graph_url else None

    def _client(self) -> httpx.AsyncClient:
        """The connection pool, made again when the event loop changed (each `asyncio.run` of the
        CLI, a test client without a lifespan): a pool belongs to the loop that opened it."""
        loop = asyncio.get_running_loop()
        if self._http is None or self._http.is_closed or self._loop is not loop:
            if not self._password:
                raise GraphError("NEO4J_PASSWORD is not set (put it in python/src/gpt_pet/.env)")
            self._http = httpx.AsyncClient(base_url=self.url, auth=(self.user, self._password), timeout=self.timeout_s)
            self._loop = loop
        return self._http

    async def close(self) -> None:
        if self._http is not None and self._loop is asyncio.get_running_loop():
            await self._http.aclose()
        self._http = None

    async def query(self, statement: str, parameters: Mapping[str, Any] | None = None) -> list[dict[str, Any]]:
        """The statement's records as dicts (field -> value)."""
        try:
            response = await self._client().post(
                f"/db/{self.database}/query/v2",
                json={"statement": statement, "parameters": dict(parameters or {})},
                headers={"Accept": "application/json"},
            )
        except httpx.HTTPError as exc:
            raise GraphError(f"Neo4j at {self.url} did not answer: {type(exc).__name__}") from exc
        try:
            body = response.json()
        except ValueError:
            body = {}
        errors = body.get("errors") if isinstance(body, dict) else None
        if response.status_code >= 400 or errors:
            message = (errors or [{}])[0].get("message") if errors else response.text[:200]
            raise GraphError(f"Neo4j {response.status_code}: {message}")
        data = body.get("data") or {}
        fields = data.get("fields") or []
        return [dict(zip(fields, values)) for values in data.get("values") or []]

    async def ensure_schema(self) -> None:
        if self.schema_ready:
            return
        for statement in SCHEMA:
            await self.query(statement)
        self.schema_ready = True

    async def write(self, rows: Mapping[str, Any]) -> int:
        """Write graph rows (idempotent); returns the statements run."""
        await self.ensure_schema()
        statements = write_statements(rows)
        for statement, parameters in statements:
            await self.query(statement, parameters)
        return len(statements)

    async def known_entities(self, limit: int = 500) -> list[Known]:
        """Every entity the graph knows, most recently seen first, with its latest room."""
        await self.ensure_schema()
        rows = await self.query(KNOWN, {"limit": limit})
        return [
            Known(
                str(r["key"]),
                str(r.get("label") or ""),
                str(r.get("category") or ""),
                str(r.get("description") or ""),
                str(r.get("room") or ""),
                str(r.get("last_seen") or ""),
                seen=int(r.get("seen") or 0),
                session=str(r.get("session") or ""),
            )
            for r in rows
            if r.get("key") and r.get("label")
        ]

    async def forget(self, session: str) -> None:
        """Take one session out of the graph: its session, steps and observations, its evidence on
        every relation, and the entities and relations only it had."""
        for statement in FORGET:
            await self.query(statement, {"session": session, "prefix": f"{session}/"})

    async def counts(self) -> dict[str, dict[str, int]]:
        labels = await self.query("MATCH (n) UNWIND labels(n) AS label RETURN label, count(*) AS n ORDER BY label")
        types = await self.query("MATCH ()-[r]->() RETURN type(r) AS type, count(*) AS n ORDER BY type")
        return {"labels": {r["label"]: int(r["n"]) for r in labels}, "relations": {r["type"]: int(r["n"]) for r in types}}
