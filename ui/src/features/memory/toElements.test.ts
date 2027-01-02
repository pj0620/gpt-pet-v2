import type { ElementDefinition } from "cytoscape";
import { describe, expect, it } from "vitest";

import {
  DEFAULT_FILTERS,
  latestRooms,
  type MemoryFilters,
  matches,
  roomRows,
  toElements,
} from "@/features/memory/toElements";
import graphJson from "@/test/memory-run8-graph.json";
import type { MemoryEdge, MemoryGraph, MemoryLabel } from "@/types/api";

/** The Memory view's graph of robot run 8, as `/api/memory/graph?session=run-20270101T034911Z` gave
 *  it (people's words replaced: the repo is public). */
const RUN8 = graphJson as unknown as MemoryGraph;

function nodesOf(elements: ElementDefinition[]): ElementDefinition[] {
  return elements.filter((element) => element.group === "nodes");
}

function edgesOf(elements: ElementDefinition[], type?: string): ElementDefinition[] {
  return elements.filter((element) => element.group === "edges" && (type === undefined || element.data.type === type));
}

function only(types: MemoryLabel[], extra: Partial<MemoryFilters> = {}): MemoryFilters {
  return { ...DEFAULT_FILTERS, types: new Set(types), ...extra };
}

const sofa = RUN8.nodes.find((node) => node.label === "Object" && node.props.category === "sofa");

describe("toElements on robot run 8's graph", () => {
  it("puts each object and person in the box of the room it was last seen in", () => {
    const elements = toElements(RUN8, DEFAULT_FILTERS);
    const nodes = nodesOf(elements);
    expect(nodes).toHaveLength(RUN8.nodes.filter((node) => node.label !== "Robot").length);
    const rooms = latestRooms(RUN8);
    const things = RUN8.nodes.filter((node) => node.label === "Object" || node.label === "Person");
    expect(things.filter((node) => rooms.has(node.key)).length).toBeGreaterThan(things.length / 2);
    for (const thing of things) {
      expect(nodes.find((element) => element.data.id === thing.key)?.data.parent).toBe(rooms.get(thing.key));
    }
    expect(sofa).toBeDefined();
    expect(nodes.find((element) => element.data.id === sofa?.key)?.data.parent).toBe("room:living-room");
    // rooms first (cytoscape gets the parents before their children), and never inside anything
    const kinds = nodes.map((element) => element.data.kind);
    expect(kinds.lastIndexOf("Room")).toBeLessThan(kinds.findIndex((kind) => kind !== "Room"));
    expect(nodes.filter((element) => element.data.kind === "Room" && element.data.parent)).toEqual([]);
    // the boxes say where things are: no LOCATED_IN edges, and no robot without asking
    expect(edgesOf(elements, "LOCATED_IN")).toEqual([]);
    expect(nodes.some((element) => element.data.kind === "Robot")).toBe(false);
    expect(edgesOf(elements).every((edge) => !["DROVE_TO", "GREETED"].includes(edge.data.type))).toBe(true);
  });

  it("keeps a thing in the room it was seen in last, and draws its earlier rooms only with history", () => {
    const thing = RUN8.nodes.find((node) => node.key === sofa?.key);
    const otherRoom = RUN8.nodes.find((node) => node.label === "Room" && node.key !== "room:living-room");
    expect(thing && otherRoom).toBeTruthy();
    if (!thing || !otherRoom) return;
    const before: MemoryEdge = {
      type: "LOCATED_IN",
      from: thing.key,
      to: otherRoom.key,
      props: { times: 9, last_seen: "2026-12-01T00:00:00+00:00" },
    };
    const graph: MemoryGraph = { ...RUN8, edges: [before, ...RUN8.edges] };
    expect(latestRooms(graph).get(thing.key)).toBe("room:living-room");
    const plain = toElements(graph, DEFAULT_FILTERS);
    expect(nodesOf(plain).find((element) => element.data.id === thing.key)?.data.parent).toBe("room:living-room");
    expect(edgesOf(plain, "LOCATED_IN")).toEqual([]);
    const history = edgesOf(toElements(graph, { ...DEFAULT_FILTERS, history: true }), "LOCATED_IN");
    const earlier = history.find((edge) => edge.data.source === thing.key);
    expect(earlier?.data.target).toBe(otherRoom.key);
    expect(earlier?.classes).toBe("history");
    expect(earlier?.data.label).toMatch(/^was here ×9 · /);
    // every history edge is a room the thing was in before its latest
    const rooms = latestRooms(graph);
    expect(history.every((edge) => rooms.get(edge.data.source) !== edge.data.target)).toBe(true);
  });

  it("joins each passageway to the rooms it connects", () => {
    const connects = RUN8.edges.filter((edge) => edge.type === "CONNECTS");
    expect(connects.length).toBeGreaterThan(0);
    const drawn = edgesOf(toElements(RUN8, DEFAULT_FILTERS), "CONNECTS");
    expect(drawn.map((edge) => [edge.data.source, edge.data.target]).sort()).toEqual(
      connects.map((edge) => [edge.from, edge.to]).sort(),
    );
    const kinds = new Map(RUN8.nodes.map((node) => [node.key, node.label]));
    expect(
      drawn.every((edge) => kinds.get(edge.data.source) === "Passageway" && kinds.get(edge.data.target) === "Room"),
    ).toBe(true);
    expect(drawn.every((edge) => edge.classes === "connects" && edge.data.label === "")).toBe(true);
  });

  it("leaves out the types switched off with their edges, and dims what a search does not match", () => {
    const people = RUN8.nodes.filter((node) => node.label === "Person").map((node) => node.key);
    expect(people.length).toBeGreaterThan(0);
    const withoutPeople = toElements(RUN8, only(["Room", "Object", "Passageway"]));
    expect(nodesOf(withoutPeople).some((element) => element.data.kind === "Person")).toBe(false);
    expect(
      edgesOf(withoutPeople).some((edge) => people.includes(edge.data.source) || people.includes(edge.data.target)),
    ).toBe(false);
    // USES joins a person to an object: gone with the people
    expect(edgesOf(toElements(RUN8, DEFAULT_FILTERS), "USES").length).toBeGreaterThan(0);
    expect(edgesOf(withoutPeople, "USES")).toEqual([]);

    const searched = nodesOf(toElements(RUN8, { ...DEFAULT_FILTERS, search: "  SOFA " }));
    const sofaNode = searched.find((element) => element.data.id === sofa?.key);
    expect(sofaNode?.classes).toContain("match");
    expect(searched.find((element) => element.data.id === "room:kitchen")?.classes).toContain("dim");
    expect(searched.every((element) => /\b(match|dim)\b/.test(String(element.classes)))).toBe(true);
    // the search reads categories and descriptions too, not only captions
    const described = RUN8.nodes.find((node) => typeof node.props.description === "string" && node.props.description);
    const word = String(described?.props.description).split(" ").at(-1) ?? "";
    expect(described && matches(described, word)).toBe(true);
    expect(matches(RUN8.nodes[0], "")).toBe(true);
  });

  it("marks what just came in, and shows the robot's drives and greetings only when asked", () => {
    const fresh = new Set([sofa?.key ?? ""]);
    const elements = toElements(RUN8, DEFAULT_FILTERS, fresh);
    expect(nodesOf(elements).find((element) => element.data.id === sofa?.key)?.classes).toBe("object fresh");
    const robot = RUN8.nodes.find((node) => node.label === "Robot");
    const drives = RUN8.edges.filter((edge) => edge.type === "DROVE_TO" || edge.type === "GREETED");
    expect(robot && drives.length).toBeTruthy();
    const withRobot = toElements(RUN8, { ...DEFAULT_FILTERS, robot: true });
    expect(nodesOf(withRobot).some((element) => element.data.id === robot?.key)).toBe(true);
    const drawn = edgesOf(withRobot).filter((edge) => String(edge.classes).startsWith("robot"));
    expect(drawn.length).toBe(drives.length);
    expect(drawn.find((edge) => edge.data.type === "GREETED")?.data.label).toMatch(/^greeted/);
  });
});

describe("roomRows", () => {
  it("gives every room with what it holds and its passageways, then what has no room yet", () => {
    const rows = roomRows(RUN8, DEFAULT_FILTERS);
    const living = rows.find((row) => row.room?.key === "room:living-room");
    expect(living?.things.map((node) => node.key)).toContain(sofa?.key);
    const rooms = latestRooms(RUN8);
    for (const row of rows) {
      for (const thing of row.things) expect(rooms.get(thing.key) ?? null).toBe(row.room?.key ?? null);
    }
    const listed = rows.flatMap((row) => row.things).length;
    expect(listed).toBe(RUN8.nodes.filter((node) => node.label === "Object" || node.label === "Person").length);
    expect(roomRows(RUN8, only(["Room"])).every((row) => row.things.length === 0 && row.passages.length === 0)).toBe(
      true,
    );
  });
});
