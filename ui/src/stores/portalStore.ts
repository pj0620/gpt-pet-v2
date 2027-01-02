import { create } from "zustand";

import { type EventsState, emptyEvents, ingestEvent } from "@/stores/eventsReducer";
import type { AttentionStatus, ImageName, MemoryEvent, PortalEvent, TickEvent } from "@/types/api";

export type ConnectionState = "connecting" | "open" | "closed";
export type CameraMode = "camera" | "depth" | "free";
/** The portal's two views: the running pet, or what it remembers (the knowledge graph). */
export type PortalView = "live" | "memory";

/** How long a node the latest extraction added stays highlighted in the Memory view. */
export const FRESH_MS = 8_000;

export interface PortalStore {
  connection: ConnectionState;
  events: EventsState;
  lastTick: TickEvent | null;
  /** What the robot's attention is doing (null until the server has polled it once). */
  attention: AttentionStatus | null;
  imageVersions: Record<ImageName, number>;
  selectedKey: string | null;
  toolFilter: string | null;
  cameraMode: CameraMode;
  view: PortalView;
  /** The last extraction that landed, and when each key it added arrived (ms since epoch). */
  lastMemory: MemoryEvent | null;
  freshKeys: Record<string, number>;
  ingest: (event: PortalEvent) => void;
  setConnection: (connection: ConnectionState) => void;
  select: (key: string | null) => void;
  setToolFilter: (name: string | null) => void;
  setCameraMode: (mode: CameraMode) => void;
  setView: (view: PortalView) => void;
  setImageVersion: (name: ImageName, version: number) => void;
  clearEvents: () => void;
}

/** Stream-derived data and UI state. Goal/tick/status state lives in the TanStack Query cache. */
export const usePortalStore = create<PortalStore>()((set) => ({
  connection: "closed",
  events: emptyEvents(),
  lastTick: null,
  attention: null,
  imageVersions: { camera: 0, map: 0, depth: 0, free: 0 },
  selectedKey: null,
  toolFilter: null,
  cameraMode: "camera",
  view: "live",
  lastMemory: null,
  freshKeys: {},
  ingest: (event) =>
    set((state) => {
      switch (event.type) {
        case "adk":
        case "notice":
          return { events: ingestEvent(state.events, event) };
        case "tick":
          return { events: ingestEvent(state.events, event), lastTick: event };
        case "image":
          return { imageVersions: { ...state.imageVersions, [event.name]: event.version } };
        case "attention":
          return { attention: event.attention };
        case "memory": {
          const now = Date.now();
          const freshKeys = Object.fromEntries(Object.entries(state.freshKeys).filter(([, at]) => now - at < FRESH_MS));
          for (const key of event.added) freshKeys[key] = now;
          return { lastMemory: event, freshKeys };
        }
        default:
          return {};
      }
    }),
  setConnection: (connection) => set({ connection }),
  select: (selectedKey) => set({ selectedKey }),
  setToolFilter: (toolFilter) => set({ toolFilter }),
  setCameraMode: (cameraMode) => set({ cameraMode }),
  setView: (view) => set({ view }),
  setImageVersion: (name, version) =>
    set((state) =>
      version > state.imageVersions[name] ? { imageVersions: { ...state.imageVersions, [name]: version } } : {},
    ),
  clearEvents: () => set({ events: emptyEvents(), selectedKey: null }),
}));
