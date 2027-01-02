import { TypeMark } from "@/features/memory/TypeMark";
import { type MemoryFilters, roomRows } from "@/features/memory/toElements";
import type { MemoryGraph, MemoryNode } from "@/types/api";

function NodeButton({
  node,
  selected,
  onSelect,
}: {
  node: MemoryNode;
  selected: boolean;
  onSelect: (key: string) => void;
}) {
  return (
    <li>
      <button
        type="button"
        className={`flex w-full items-center gap-1.5 rounded px-1 py-0.5 text-left hover:bg-muted ${selected ? "bg-muted font-medium" : ""}`}
        onClick={() => onSelect(node.key)}
      >
        <TypeMark label={node.label} />
        <span className="truncate">{node.caption}</span>
      </button>
    </li>
  );
}

/** The graph as a list (its table view): every room with what it holds and its passageways. */
export function MemoryList({
  graph,
  filters,
  selected,
  onSelect,
}: {
  graph: MemoryGraph;
  filters: MemoryFilters;
  selected: string | null;
  onSelect: (key: string) => void;
}) {
  const rows = roomRows(graph, filters);
  if (!rows.length) return <p className="p-3 text-xs text-muted-foreground">Nothing remembered here yet.</p>;
  return (
    <div
      className="grid h-full auto-rows-min grid-cols-[repeat(auto-fill,minmax(14rem,1fr))] gap-3 overflow-auto p-3 text-xs"
      data-testid="memory-list"
    >
      {rows.map((row) => (
        <section
          key={row.room?.key ?? "no-room"}
          className="rounded-lg p-2 ring-1 ring-foreground/10"
          aria-label={row.room?.caption ?? "No room yet"}
        >
          <h3 className="mb-1 flex items-center gap-1.5 font-medium">
            {row.room ? (
              <button
                type="button"
                className="flex items-center gap-1.5 hover:underline"
                onClick={() => row.room && onSelect(row.room.key)}
              >
                <TypeMark label="Room" />
                {row.room.caption}
              </button>
            ) : (
              <span className="text-muted-foreground">No room yet</span>
            )}
          </h3>
          <ul className="space-y-0.5">
            {row.things.map((node) => (
              <NodeButton key={node.key} node={node} selected={selected === node.key} onSelect={onSelect} />
            ))}
            {row.passages.map((node) => (
              <NodeButton key={`p-${node.key}`} node={node} selected={selected === node.key} onSelect={onSelect} />
            ))}
          </ul>
        </section>
      ))}
    </div>
  );
}
