import { type FormEvent, useEffect, useState } from "react";

import { useSetPacing } from "@/api/queries";
import { Button } from "@/components/ui/button";
import { usePortalStore } from "@/stores/portalStore";
import type { Settings } from "@/types/api";

const MAX_SECONDS = 3600;

interface Pacing {
  goal_delay_s: number;
  tick_delay_s: number;
}

function pacingOf(settings: Settings | undefined): Pacing | null {
  const brain = settings?.brain as Partial<Pacing> | undefined;
  if (typeof brain?.goal_delay_s !== "number" || typeof brain?.tick_delay_s !== "number") return null;
  return { goal_delay_s: brain.goal_delay_s, tick_delay_s: brain.tick_delay_s };
}

function parseSeconds(text: string): number | null {
  if (text.trim() === "") return null;
  const value = Number(text);
  return Number.isFinite(value) && value >= 0 && value <= MAX_SECONDS ? value : null;
}

const FIELDS: { key: keyof Pacing; label: string; hint: string }[] = [
  { key: "goal_delay_s", label: "Rest after a new goal (s)", hint: "goal_delay_s" },
  { key: "tick_delay_s", label: "Rest between other ticks (s)", hint: "tick_delay_s" },
];

/** The rests between ticks, typed in seconds (0 = none). Applied at once, a rest already running
 * included, and kept in the profile's `<profile>.local.ini` for the next start. */
export function PacingForm({ settings }: { settings: Settings | undefined }) {
  const connection = usePortalStore((store) => store.connection);
  const current = pacingOf(settings);
  const [draft, setDraft] = useState<Record<keyof Pacing, string>>({ goal_delay_s: "", tick_delay_s: "" });
  const setPacing = useSetPacing();

  const goalDelay = current?.goal_delay_s;
  const tickDelay = current?.tick_delay_s;
  useEffect(() => {
    // the fields follow the server's values whenever those change (on load and after a save)
    if (goalDelay !== undefined && tickDelay !== undefined) {
      setDraft({ goal_delay_s: String(goalDelay), tick_delay_s: String(tickDelay) });
    }
  }, [goalDelay, tickDelay]);

  const parsed = { goal_delay_s: parseSeconds(draft.goal_delay_s), tick_delay_s: parseSeconds(draft.tick_delay_s) };
  const valid = parsed.goal_delay_s !== null && parsed.tick_delay_s !== null;
  const changed =
    current !== null && (parsed.goal_delay_s !== current.goal_delay_s || parsed.tick_delay_s !== current.tick_delay_s);
  const canSave = connection === "open" && current !== null && valid && changed && !setPacing.isPending;

  const onSubmit = (event: FormEvent<HTMLFormElement>) => {
    event.preventDefault();
    if (!canSave || parsed.goal_delay_s === null || parsed.tick_delay_s === null) return;
    setPacing.mutate({ goal_delay_s: parsed.goal_delay_s, tick_delay_s: parsed.tick_delay_s });
  };

  return (
    <form onSubmit={onSubmit} className="flex flex-col gap-2" aria-label="Pacing">
      <h3 className="text-sm font-medium">Pacing</h3>
      {FIELDS.map(({ key, label, hint }) => (
        <label key={key} className="flex items-center justify-between gap-3 text-xs">
          <span>
            {label} <span className="text-muted-foreground">({hint})</span>
          </span>
          <input
            type="number"
            min={0}
            max={MAX_SECONDS}
            step="any"
            inputMode="decimal"
            aria-label={label}
            value={draft[key]}
            disabled={connection !== "open" || current === null}
            onChange={(event) => setDraft((prev) => ({ ...prev, [key]: event.target.value }))}
            className="h-8 w-24 rounded-md border border-input bg-transparent px-2 text-right text-xs shadow-xs outline-none focus-visible:border-ring focus-visible:ring-[3px] focus-visible:ring-ring/50 aria-invalid:border-destructive disabled:opacity-50"
            aria-invalid={parsed[key] === null}
          />
        </label>
      ))}
      <div className="flex items-center justify-between gap-2">
        <span className="text-xs text-muted-foreground">
          {valid ? "0 = no rest. Applies at once and is kept for the next start." : `0 to ${MAX_SECONDS} seconds.`}
        </span>
        <Button type="submit" size="sm" variant="outline" disabled={!canSave}>
          {setPacing.isPending ? "Saving…" : "Save"}
        </Button>
      </div>
      {setPacing.error ? <p className="text-xs text-destructive">{String(setPacing.error.message)}</p> : null}
    </form>
  );
}
