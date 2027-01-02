import { X } from "lucide-react";
import { useEffect, useState } from "react";

import { memoryFrameUrl } from "@/api/client";
import { useMemoryNode } from "@/api/queries";
import { Badge } from "@/components/ui/badge";
import { Button } from "@/components/ui/button";
import { TypeMark } from "@/features/memory/TypeMark";
import type { MemoryFrame } from "@/types/api";

const PROPERTY_ORDER = [
  "name",
  "kind",
  "category",
  "description",
  "appearance",
  "posture",
  "activity",
  "detector_label",
  "detector_label_correct",
  "times_seen",
  "confidence",
  "first_seen",
  "last_seen",
] as const;

const PROPERTY_NAMES: Record<string, string> = {
  detector_label: "detector said",
  detector_label_correct: "detector right",
  times_seen: "frames",
  first_seen: "first seen",
  last_seen: "last seen",
};

export function formatWhen(iso: unknown): string {
  if (typeof iso !== "string" || !iso) return "";
  const at = new Date(iso);
  if (Number.isNaN(at.getTime())) return iso;
  return at.toLocaleString(undefined, {
    month: "short",
    day: "numeric",
    hour: "2-digit",
    minute: "2-digit",
    second: "2-digit",
  });
}

function formatValue(key: string, value: unknown): string {
  if (key.endsWith("_seen") && key !== "times_seen") return formatWhen(value);
  if (key === "confidence" && typeof value === "number") return value.toFixed(2);
  return Array.isArray(value) ? value.join(", ") : String(value);
}

/** A frame with the thing's box drawn on it (boxes are in the frame's own pixels). */
function FrameWithBox({ frame, className, onClick }: { frame: MemoryFrame; className?: string; onClick?: () => void }) {
  const [natural, setNatural] = useState<{ w: number; h: number } | null>(null);
  const box = frame.bbox && frame.bbox.length === 4 && natural ? frame.bbox : null;
  const image = (
    <>
      <img
        src={memoryFrameUrl(frame.session, frame.file)}
        alt={`Frame ${frame.file} of ${frame.session}`}
        className="block w-full rounded-md"
        data-testid="memory-frame"
        onLoad={(event) => setNatural({ w: event.currentTarget.naturalWidth, h: event.currentTarget.naturalHeight })}
      />
      {box && natural ? (
        <span
          className="pointer-events-none absolute rounded-sm border-2 border-foreground"
          style={{
            left: `${(box[0] / natural.w) * 100}%`,
            top: `${(box[1] / natural.h) * 100}%`,
            width: `${((box[2] - box[0]) / natural.w) * 100}%`,
            height: `${((box[3] - box[1]) / natural.h) * 100}%`,
          }}
        />
      ) : null}
    </>
  );
  return onClick ? (
    <button
      type="button"
      className={`relative block text-left ${className ?? ""}`}
      onClick={onClick}
      title="Open the whole frame"
    >
      {image}
    </button>
  ) : (
    <div className={`relative ${className ?? ""}`}>{image}</div>
  );
}

interface NodeDetailProps {
  nodeKey: string;
  onSelect: (key: string) => void;
  onClose: () => void;
}

/** The selected node: its properties, relations, the robot's drives and greetings, and the frames it was seen in. */
export function NodeDetail({ nodeKey, onSelect, onClose }: NodeDetailProps) {
  const detail = useMemoryNode(nodeKey);
  const [open, setOpen] = useState<MemoryFrame | null>(null);

  useEffect(() => {
    if (open === null) return;
    const close = (event: KeyboardEvent) => {
      if (event.key === "Escape") setOpen(null);
    };
    window.addEventListener("keydown", close);
    return () => window.removeEventListener("keydown", close);
  }, [open]);

  const data = detail.data;
  return (
    <aside
      className="flex h-full w-80 shrink-0 flex-col overflow-hidden rounded-xl bg-card text-sm ring-1 ring-foreground/10"
      aria-label="Memory node"
      data-testid="memory-detail"
    >
      <header className="flex items-center gap-2 border-b border-border px-3 py-2">
        {data ? <TypeMark label={data.node.label} /> : null}
        <h2 className="min-w-0 flex-1 truncate font-heading text-sm font-medium" title={data?.node.caption}>
          {data?.node.caption ?? nodeKey}
        </h2>
        {data ? <Badge variant="outline">{data.node.label}</Badge> : null}
        <Button variant="ghost" size="icon-sm" aria-label="Close" onClick={onClose}>
          <X />
        </Button>
      </header>
      <div className="min-h-0 flex-1 space-y-4 overflow-auto p-3">
        {detail.isError ? (
          <p className="text-xs text-muted-foreground">Could not read this node ({String(detail.error)}).</p>
        ) : null}
        {data ? (
          <>
            <dl className="grid grid-cols-[auto_1fr] gap-x-3 gap-y-1 text-xs">
              {PROPERTY_ORDER.filter((key) => data.node.props[key] !== undefined && data.node.props[key] !== "").map(
                (key) => (
                  <div key={key} className="contents">
                    <dt className="text-muted-foreground">{PROPERTY_NAMES[key] ?? key.replaceAll("_", " ")}</dt>
                    <dd className="break-words">{formatValue(key, data.node.props[key])}</dd>
                  </div>
                ),
              )}
              <div className="contents">
                <dt className="text-muted-foreground">key</dt>
                <dd className="break-all font-mono text-[11px]">{data.node.key}</dd>
              </div>
            </dl>
            {data.relations.length ? (
              <section>
                <h3 className="mb-1 text-xs font-medium">Relations</h3>
                <ul className="space-y-1 text-xs">
                  {data.relations.map((relation) => (
                    <li
                      key={`${relation.type}-${relation.outgoing}-${relation.other}`}
                      className="flex items-center gap-1.5"
                    >
                      <span className="w-24 shrink-0 font-mono text-[11px] text-muted-foreground">
                        {relation.outgoing ? relation.type : `← ${relation.type}`}
                      </span>
                      <TypeMark label={relation.other_label} />
                      <button
                        type="button"
                        className="min-w-0 truncate text-left underline-offset-2 hover:underline"
                        onClick={() => onSelect(relation.other)}
                      >
                        {relation.other_caption}
                      </button>
                      {relation.times ? (
                        <span className="ml-auto shrink-0 text-muted-foreground">×{relation.times}</span>
                      ) : null}
                    </li>
                  ))}
                </ul>
              </section>
            ) : null}
            {data.steps.length ? (
              <section>
                <h3 className="mb-1 text-xs font-medium">What the pet did</h3>
                <ul className="space-y-1 text-xs">
                  {data.steps.map((step) => (
                    <li key={`${step.type}-${step.session}-${step.tick}-${step.at}`} title={step.goal ?? undefined}>
                      <span className="text-muted-foreground">
                        {formatWhen(step.at)} · tick {step.tick}
                      </span>{" "}
                      {step.type === "DROVE_TO" ? "drove here" : "greeted"}
                      {step.outcome ? `: ${step.outcome.replaceAll("_", " ")}` : ""}
                    </li>
                  ))}
                </ul>
              </section>
            ) : null}
            <section>
              <h3 className="mb-1 text-xs font-medium">Seen in</h3>
              {data.frames.length ? (
                <div className="grid grid-cols-2 gap-2">
                  {data.frames.map((frame) => (
                    <figure key={`${frame.session}/${frame.file}`} className="space-y-0.5">
                      <FrameWithBox frame={frame} onClick={() => setOpen(frame)} />
                      <figcaption className="truncate text-[10px] text-muted-foreground">
                        {formatWhen(frame.at)}
                        {frame.detector_label ? ` · “${frame.detector_label}”` : ""}
                      </figcaption>
                    </figure>
                  ))}
                </div>
              ) : (
                <p className="text-xs text-muted-foreground">
                  No frame yet (the brain knows it from a drive or a greeting).
                </p>
              )}
            </section>
          </>
        ) : detail.isPending ? (
          <p className="text-xs text-muted-foreground">Reading…</p>
        ) : null}
      </div>
      {open ? (
        <div
          role="dialog"
          aria-label="Frame"
          className="fixed inset-0 z-50 flex items-center justify-center bg-black/75 p-6"
          onClick={() => setOpen(null)}
          onKeyDown={(event) => event.key === "Escape" && setOpen(null)}
        >
          <FrameWithBox frame={open} className="w-full max-w-3xl" />
        </div>
      ) : null}
    </aside>
  );
}
