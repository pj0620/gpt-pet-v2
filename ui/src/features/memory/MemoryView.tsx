import { History, List, Network, Search } from "lucide-react";
import { useEffect, useMemo, useState } from "react";

import { useMemoryGraph, useMemorySessions } from "@/api/queries";
import { PanelCard } from "@/components/PanelCard";
import { Button } from "@/components/ui/button";
import { Switch } from "@/components/ui/switch";
import { MemoryGraph } from "@/features/memory/MemoryGraph";
import { MemoryList } from "@/features/memory/MemoryList";
import { formatWhen, NodeDetail } from "@/features/memory/NodeDetail";
import { TypeMark, useDark } from "@/features/memory/TypeMark";
import { DEFAULT_FILTERS, ENTITY_TYPES, type MemoryFilters, toElements } from "@/features/memory/toElements";
import { FRESH_MS, usePortalStore } from "@/stores/portalStore";
import type { MemoryLabel } from "@/types/api";

const TYPE_NAMES: Record<MemoryLabel, string> = {
  Room: "Rooms",
  Object: "Objects",
  Person: "People",
  Passageway: "Passageways",
  Robot: "Robot",
};

/** Keys the latest extractions added, for FRESH_MS (then the highlight goes). */
function useFreshKeys(): ReadonlySet<string> {
  const freshKeys = usePortalStore((store) => store.freshKeys);
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    const newest = Math.max(0, ...Object.values(freshKeys));
    const left = newest + FRESH_MS - Date.now();
    setNow(Date.now());
    if (left <= 0) return;
    const timer = setTimeout(() => setNow(Date.now()), left + 50);
    return () => clearTimeout(timer);
  }, [freshKeys]);
  return useMemo(
    () =>
      new Set(
        Object.entries(freshKeys)
          .filter(([, at]) => now - at < FRESH_MS)
          .map(([key]) => key),
      ),
    [freshKeys, now],
  );
}

/**
 * What the pet remembers: the knowledge graph (gpt_pet.memory) of one session or of all of them.
 * Reads only the portal's /api/memory routes, so it works with the loop running, paused or
 * stopped, and without the robot.
 */
export function MemoryView() {
  const sessions = useMemorySessions(true);
  const [session, setSession] = useState<string | null>(null);
  const chosen = session ?? sessions.data?.current ?? "all";
  const graph = useMemoryGraph(chosen, sessions.isSuccess || sessions.isError);
  const [filters, setFilters] = useState<MemoryFilters>(DEFAULT_FILTERS);
  const [mode, setMode] = useState<"graph" | "list">("graph");
  const [selected, setSelected] = useState<string | null>(null);
  const fresh = useFreshKeys();
  const dark = useDark();
  const data = graph.data;
  const elements = useMemo(() => (data?.available ? toElements(data, filters, fresh) : []), [data, filters, fresh]);
  const counts = useMemo(() => {
    const out: Partial<Record<MemoryLabel, number>> = {};
    for (const node of data?.nodes ?? []) out[node.label] = (out[node.label] ?? 0) + 1;
    return out;
  }, [data]);

  const toggleType = (label: MemoryLabel) =>
    setFilters((current) => {
      const types = new Set(current.types);
      if (types.has(label)) types.delete(label);
      else types.add(label);
      return { ...current, types };
    });

  let message: string | null = null;
  if (sessions.isError || graph.isError) message = "The pet server does not answer; the memory shows once it runs.";
  else if (data && !data.available) message = `No graph: ${data.error ?? "unknown reason"}.`;
  else if (data && data.nodes.length === 0) message = "Nothing remembered in this session yet.";

  return (
    <div className="flex h-full min-h-0 gap-3" data-testid="memory-view">
      <PanelCard
        title="Memory"
        icon={<Network className="size-4" />}
        className="min-w-0 flex-1"
        actions={
          <fieldset className="flex items-center gap-1">
            <legend className="sr-only">Memory display</legend>
            <Button
              variant={mode === "graph" ? "secondary" : "ghost"}
              size="sm"
              aria-pressed={mode === "graph"}
              onClick={() => setMode("graph")}
            >
              <Network /> Graph
            </Button>
            <Button
              variant={mode === "list" ? "secondary" : "ghost"}
              size="sm"
              aria-pressed={mode === "list"}
              onClick={() => setMode("list")}
            >
              <List /> List
            </Button>
          </fieldset>
        }
      >
        <div className="flex h-full min-h-0 flex-col">
          <div className="flex flex-wrap items-center gap-x-3 gap-y-2 border-b border-border px-3 py-2 text-xs">
            <label className="flex items-center gap-1.5">
              <span className="text-muted-foreground">Session</span>
              <select
                aria-label="Session"
                className="h-7 max-w-64 rounded-md border border-input bg-background px-1.5 text-xs"
                value={chosen}
                onChange={(event) => {
                  setSession(event.target.value);
                  setSelected(null);
                }}
              >
                <option value="all">All sessions</option>
                {(sessions.data?.sessions ?? []).map((s) => (
                  <option key={s.id} value={s.id}>
                    {s.id === sessions.data?.current ? "This run · " : ""}
                    {formatWhen(s.started_at) || s.id} · {s.steps} steps
                  </option>
                ))}
              </select>
            </label>
            <fieldset className="flex items-center gap-1">
              <legend className="sr-only">Types</legend>
              {ENTITY_TYPES.map((label) => (
                <Button
                  key={label}
                  variant={filters.types.has(label) ? "secondary" : "ghost"}
                  size="xs"
                  aria-pressed={filters.types.has(label)}
                  onClick={() => toggleType(label)}
                >
                  <TypeMark label={label} />
                  {TYPE_NAMES[label]}
                  <span className="text-muted-foreground">{counts[label] ?? 0}</span>
                </Button>
              ))}
            </fieldset>
            <label className="flex items-center gap-1.5">
              <Search className="size-3.5 text-muted-foreground" aria-hidden />
              <input
                type="search"
                aria-label="Search the memory"
                placeholder="sofa, grey hoodie…"
                className="h-7 w-40 rounded-md border border-input bg-background px-2 text-xs"
                value={filters.search}
                onChange={(event) => setFilters((current) => ({ ...current, search: event.target.value }))}
              />
            </label>
            <div className="flex items-center gap-1.5" title="Also draw the rooms a thing was in before (dashed)">
              <Switch
                size="sm"
                checked={filters.history}
                onCheckedChange={(history) => setFilters((current) => ({ ...current, history }))}
                aria-label="History"
              />
              <History className="size-3.5" aria-hidden /> History
            </div>
            <div className="flex items-center gap-1.5" title="The robot's drives and greetings">
              <Switch
                size="sm"
                checked={filters.robot}
                onCheckedChange={(robot) => setFilters((current) => ({ ...current, robot }))}
                aria-label="Drives and greetings"
              />
              <TypeMark label="Robot" /> Drives &amp; greetings
            </div>
          </div>
          <p className="border-b border-border px-3 py-1 text-[11px] text-muted-foreground">
            Boxes are rooms, holding what was last seen in them. Lines: <b className="font-medium">thick</b> a
            passageway into a room, <b className="font-medium">dashed</b> near, <b className="font-medium">arrow</b> on,{" "}
            <b className="font-medium">dotted</b> uses.
          </p>
          <div className="relative min-h-0 flex-1">
            {message ? (
              <p className="p-3 text-xs text-muted-foreground" data-testid="memory-message">
                {message}
              </p>
            ) : null}
            {data?.available && data.nodes.length > 0 ? (
              mode === "graph" ? (
                <MemoryGraph elements={elements} dark={dark} selected={selected} onSelect={setSelected} />
              ) : (
                <MemoryList graph={data} filters={filters} selected={selected} onSelect={setSelected} />
              )
            ) : null}
          </div>
        </div>
      </PanelCard>
      {selected ? (
        <NodeDetail key={selected} nodeKey={selected} onSelect={setSelected} onClose={() => setSelected(null)} />
      ) : null}
    </div>
  );
}
