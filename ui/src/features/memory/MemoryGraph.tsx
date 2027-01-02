import cytoscape, { type Core, type ElementDefinition, type StylesheetJson } from "cytoscape";
import fcose from "cytoscape-fcose";
import { useEffect, useRef, useState } from "react";

import { DARK, LIGHT, type MemoryPalette } from "@/features/memory/palette";

let registered = false;
function registerLayout() {
  if (!registered) {
    cytoscape.use(fcose);
    registered = true;
  }
}

export function memoryStyle(palette: MemoryPalette): StylesheetJson {
  return [
    {
      selector: "node",
      style: {
        label: "data(label)",
        color: palette.text,
        "font-size": 10,
        "text-valign": "bottom",
        "text-margin-y": 3,
        "text-wrap": "ellipsis",
        "text-max-width": "110px",
        width: 16,
        height: 16,
        "border-width": 2,
        "border-color": palette.surface,
      },
    },
    { selector: "node.object", style: { "background-color": palette.object, shape: "round-rectangle" } },
    { selector: "node.person", style: { "background-color": palette.person, shape: "ellipse", width: 18, height: 18 } },
    {
      selector: "node.passageway",
      style: { "background-color": palette.passageway, shape: "diamond", width: 18, height: 18 },
    },
    { selector: "node.robot", style: { "background-color": palette.robot, shape: "star", width: 22, height: 22 } },
    {
      selector: "node.room",
      style: {
        "background-color": palette.roomFill,
        "border-color": palette.roomBorder,
        "border-width": 1,
        shape: "round-rectangle",
        width: 40,
        height: 24,
        color: palette.textSecondary,
        "font-weight": 600,
        "font-size": 11,
      },
    },
    {
      selector: "node.room:parent",
      style: { "text-valign": "top", "text-halign": "center", "text-margin-y": -4, padding: "14px" },
    },
    {
      selector: "edge",
      style: {
        width: 1,
        "line-color": palette.edge,
        "curve-style": "bezier",
        label: "data(label)",
        "font-size": 8,
        color: palette.textSecondary,
        "text-rotation": "autorotate",
        "text-background-color": palette.surface,
        "text-background-opacity": 0.85,
        "text-background-padding": "1px",
        "arrow-scale": 0.6,
      },
    },
    { selector: "edge.connects", style: { width: 2, "line-color": palette.edgeStrong } },
    { selector: "edge.near", style: { "line-style": "dashed" } },
    { selector: "edge.on", style: { "target-arrow-shape": "triangle", "target-arrow-color": palette.edge } },
    {
      selector: "edge.uses",
      style: { "line-style": "dotted", "target-arrow-shape": "triangle", "target-arrow-color": palette.edge },
    },
    {
      selector: "edge.history",
      style: {
        "line-style": "dashed",
        "line-dash-pattern": [2, 3],
        "target-arrow-shape": "triangle",
        "target-arrow-color": palette.edge,
      },
    },
    { selector: "edge.robot", style: { "target-arrow-shape": "triangle", "target-arrow-color": palette.edge } },
    { selector: ".dim", style: { opacity: 0.25 } },
    { selector: "node.fresh", style: { "border-color": palette.text, "border-width": 3, "border-style": "double" } },
    { selector: "node.selected", style: { "border-color": palette.text, "border-width": 3 } },
  ];
}

const LAYOUT = {
  name: "fcose",
  animate: false,
  nodeDimensionsIncludeLabels: true,
  packComponents: true,
  nodeRepulsion: 6500,
  idealEdgeLength: 70,
  nestingFactor: 0.5,
  padding: 24,
};

interface MemoryGraphProps {
  elements: ElementDefinition[];
  dark: boolean;
  selected: string | null;
  onSelect: (key: string | null) => void;
}

/**
 * The knowledge graph drawn with cytoscape.js (fcose layout). New elements are added to the
 * existing drawing, so a live update moves the graph a little instead of starting it over.
 */
export function MemoryGraph({ elements, dark, selected, onSelect }: MemoryGraphProps) {
  const container = useRef<HTMLDivElement>(null);
  const cyRef = useRef<Core | null>(null);
  const onSelectRef = useRef(onSelect);
  const [failed, setFailed] = useState<string | null>(null);
  onSelectRef.current = onSelect;

  // The drawing is made once; the effects below apply the theme and the elements to it.
  // biome-ignore lint/correctness/useExhaustiveDependencies: made once, on mount
  useEffect(() => {
    if (container.current === null) return;
    registerLayout();
    let cy: Core;
    try {
      cy = cytoscape({
        container: container.current,
        style: memoryStyle(dark ? DARK : LIGHT),
        minZoom: 0.15,
        maxZoom: 3,
      });
    } catch (error) {
      setFailed(error instanceof Error ? error.message : String(error));
      return;
    }
    cy.on("tap", "node", (event) => onSelectRef.current(event.target.id()));
    cy.on("tap", (event) => {
      if (event.target === cy) onSelectRef.current(null);
    });
    cyRef.current = cy;
    return () => {
      cy.destroy();
      cyRef.current = null;
    };
  }, []);

  useEffect(() => {
    cyRef.current?.style(memoryStyle(dark ? DARK : LIGHT));
  }, [dark]);

  useEffect(() => {
    const cy = cyRef.current;
    if (cy === null) return;
    const next = new Map(elements.map((element) => [String(element.data.id), element]));
    const hadNodes = cy.nodes().length > 0;
    let added = 0;
    cy.batch(() => {
      cy.elements().forEach((element) => {
        if (!next.has(element.id())) element.remove();
      });
      for (const element of elements) {
        const existing = cy.getElementById(String(element.data.id));
        if (existing.nonempty()) {
          if (element.group === "nodes" && (existing.data("parent") ?? null) !== (element.data.parent ?? null)) {
            existing.move({ parent: (element.data.parent as string | undefined) ?? null });
          }
          existing.data(element.data);
          existing.classes(element.classes ?? "");
        } else {
          cy.add(element);
          added += 1;
        }
      }
    });
    if (added > 0 && cy.nodes().length > 0) {
      cy.layout({ ...LAYOUT, randomize: !hadNodes } as cytoscape.LayoutOptions).run();
      if (!hadNodes) cy.fit(undefined, 24);
    }
  }, [elements]);

  // biome-ignore lint/correctness/useExhaustiveDependencies: new elements need the selection again
  useEffect(() => {
    const cy = cyRef.current;
    if (cy === null) return;
    cy.nodes().removeClass("selected");
    if (selected !== null) cy.getElementById(selected).addClass("selected");
  }, [selected, elements]);

  if (failed !== null) {
    return (
      <p className="p-3 text-xs text-muted-foreground">The graph cannot be drawn here ({failed}); the list shows it.</p>
    );
  }
  return <div ref={container} data-testid="memory-graph" className="h-full w-full" />;
}
