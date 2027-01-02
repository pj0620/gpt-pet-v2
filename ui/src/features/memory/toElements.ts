import type { ElementDefinition } from "cytoscape";

import type { MemoryEdge, MemoryGraph, MemoryLabel, MemoryNode } from "@/types/api";

/** What the Memory view shows of the graph. */
export interface MemoryFilters {
  /** Entity types shown (the robot node comes with `robot`). */
  types: ReadonlySet<MemoryLabel>;
  /** Names, categories, descriptions and appearances containing this; the rest is dimmed. */
  search: string;
  /** The rooms a thing was in before its latest, as dashed edges. */
  history: boolean;
  /** The robot node with its DROVE_TO and GREETED edges. */
  robot: boolean;
}

export const ENTITY_TYPES: readonly MemoryLabel[] = ["Room", "Object", "Person", "Passageway"];

export const DEFAULT_FILTERS: MemoryFilters = {
  types: new Set(ENTITY_TYPES),
  search: "",
  history: false,
  robot: false,
};

const IN_A_ROOM: ReadonlySet<MemoryLabel> = new Set(["Object", "Person"]);
const PAIRS = new Set(["NEAR", "ON", "USES"]);
const ROBOT_EDGES = new Set(["DROVE_TO", "GREETED"]);
const ORDER: Record<MemoryLabel, number> = { Room: 0, Passageway: 1, Object: 2, Person: 3, Robot: 4 };

function lastSeen(edge: MemoryEdge): string {
  return typeof edge.props.last_seen === "string" ? edge.props.last_seen : "";
}

function times(edge: MemoryEdge): number {
  return typeof edge.props.times === "number" ? edge.props.times : 0;
}

/** Each object's and person's latest room: its LOCATED_IN seen last (then the one seen most). */
export function latestRooms(graph: MemoryGraph): Map<string, string> {
  const best = new Map<string, MemoryEdge>();
  for (const edge of graph.edges) {
    if (edge.type !== "LOCATED_IN") continue;
    const current = best.get(edge.from);
    if (
      current === undefined ||
      lastSeen(edge) > lastSeen(current) ||
      (lastSeen(edge) === lastSeen(current) && times(edge) > times(current))
    ) {
      best.set(edge.from, edge);
    }
  }
  return new Map([...best].map(([key, edge]) => [key, edge.to]));
}

/** Whether a node's words contain `search` (case ignored); everything matches an empty search. */
export function matches(node: MemoryNode, search: string): boolean {
  const query = search.trim().toLowerCase();
  if (!query) return true;
  const { category, description, appearance, name, activity } = node.props;
  return [node.caption, node.key, category, description, appearance, name, activity]
    .filter((part): part is string => typeof part === "string")
    .join(" ")
    .toLowerCase()
    .includes(query);
}

function shortTime(iso: unknown): string {
  if (typeof iso !== "string" || !iso) return "";
  const at = new Date(iso);
  return Number.isNaN(at.getTime())
    ? ""
    : at.toLocaleString(undefined, { month: "short", day: "numeric", hour: "2-digit", minute: "2-digit" });
}

export function edgeLabel(edge: MemoryEdge): string {
  const count = times(edge);
  switch (edge.type) {
    case "LOCATED_IN":
      return `was here${count > 1 ? ` ×${count}` : ""}${lastSeen(edge) ? ` · ${shortTime(lastSeen(edge))}` : ""}`;
    case "DROVE_TO":
      return `drove${count > 1 ? ` ×${count}` : ""}`;
    case "GREETED": {
      const outcomes = Array.isArray(edge.props.outcomes)
        ? edge.props.outcomes.filter((o): o is string => typeof o === "string" && o !== "unknown")
        : [];
      return `greeted${count > 1 ? ` ×${count}` : ""}${outcomes.length ? ` (${outcomes.join(", ").replaceAll("_", " ")})` : ""}`;
    }
    case "CONNECTS":
      return "";
    default:
      return edge.type.toLowerCase();
  }
}

/**
 * Pure: the API's graph as cytoscape elements. Rooms are boxes holding the objects and people
 * last seen in them (their latest LOCATED_IN); passageways stand between the rooms they connect;
 * NEAR, ON and USES are thin edges; earlier rooms (`history`) and the robot's drives and
 * greetings (`robot`) only when asked. Nodes come first, rooms before what they hold.
 */
export function toElements(
  graph: MemoryGraph,
  filters: MemoryFilters,
  fresh: ReadonlySet<string> = new Set(),
): ElementDefinition[] {
  const shown = new Map(
    graph.nodes
      .filter((node) => (node.label === "Robot" ? filters.robot : filters.types.has(node.label)))
      .map((node) => [node.key, node]),
  );
  const rooms = latestRooms(graph);
  const searching = filters.search.trim() !== "";
  const nodes: ElementDefinition[] = [...shown.values()]
    .sort((a, b) => ORDER[a.label] - ORDER[b.label] || a.caption.localeCompare(b.caption))
    .map((node) => {
      const room = IN_A_ROOM.has(node.label) ? rooms.get(node.key) : undefined;
      const classes = [node.label.toLowerCase()];
      if (searching) classes.push(matches(node, filters.search) ? "match" : "dim");
      if (fresh.has(node.key)) classes.push("fresh");
      return {
        group: "nodes",
        data: {
          id: node.key,
          label: node.caption,
          kind: node.label,
          ...(room && shown.has(room) ? { parent: room } : {}),
        },
        classes: classes.join(" "),
      };
    });
  const edges: ElementDefinition[] = [];
  for (const edge of graph.edges) {
    if (!shown.has(edge.from) || !shown.has(edge.to)) continue;
    let classes: string;
    if (edge.type === "LOCATED_IN") {
      if (!filters.history || rooms.get(edge.from) === edge.to) continue; // its box says it
      classes = "history";
    } else if (edge.type === "CONNECTS") {
      classes = "connects";
    } else if (PAIRS.has(edge.type)) {
      classes = `pair ${edge.type.toLowerCase()}`;
    } else if (ROBOT_EDGES.has(edge.type)) {
      classes = `robot ${edge.type.toLowerCase()}`;
    } else {
      continue;
    }
    edges.push({
      group: "edges",
      data: {
        id: `${edge.type}:${edge.from}->${edge.to}`,
        source: edge.from,
        target: edge.to,
        type: edge.type,
        label: edgeLabel(edge),
      },
      classes,
    });
  }
  return [...nodes, ...edges];
}

export interface RoomRow {
  room: MemoryNode | null;
  things: MemoryNode[];
  passages: MemoryNode[];
}

/** Pure: the table view of the graph (every room with what it holds and its passageways; then
 *  what has no room yet). */
export function roomRows(graph: MemoryGraph, filters: MemoryFilters): RoomRow[] {
  const rooms = latestRooms(graph);
  const byKey = new Map(graph.nodes.map((node) => [node.key, node]));
  const rows = new Map<string, RoomRow>();
  const unplaced: RoomRow = { room: null, things: [], passages: [] };
  for (const node of graph.nodes) {
    if (node.label === "Room") rows.set(node.key, { room: node, things: [], passages: [] });
  }
  for (const node of graph.nodes) {
    if (!filters.types.has(node.label) || !matches(node, filters.search)) continue;
    if (!IN_A_ROOM.has(node.label)) continue;
    const room = rooms.get(node.key);
    const row = room === undefined ? undefined : rows.get(room);
    if (row === undefined) unplaced.things.push(node);
    else row.things.push(node);
  }
  for (const edge of graph.edges) {
    const passage = byKey.get(edge.from);
    if (edge.type !== "CONNECTS" || passage === undefined || !filters.types.has("Passageway")) continue;
    if (!matches(passage, filters.search)) continue;
    rows.get(edge.to)?.passages.push(passage);
  }
  const connected = new Set(graph.edges.filter((e) => e.type === "CONNECTS").map((e) => e.from));
  if (filters.types.has("Passageway")) {
    unplaced.passages = graph.nodes.filter(
      (n) => n.label === "Passageway" && !connected.has(n.key) && matches(n, filters.search),
    );
  }
  const out = [...rows.values()].sort((a, b) => (a.room?.caption ?? "").localeCompare(b.room?.caption ?? ""));
  return unplaced.things.length || unplaced.passages.length ? [...out, unplaced] : out;
}
