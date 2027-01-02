import { Activity, Menu, Network } from "lucide-react";
import { useState } from "react";

import { Button } from "@/components/ui/button";
import { StatusBar } from "@/features/status/StatusBar";
import { SettingsSheet } from "@/layout/SettingsSheet";
import { usePortalStore } from "@/stores/portalStore";

export function Header() {
  const [settingsOpen, setSettingsOpen] = useState(false);
  const view = usePortalStore((store) => store.view);
  const setView = usePortalStore((store) => store.setView);
  return (
    <header className="flex shrink-0 items-center gap-3 px-3 py-2">
      <Button variant="ghost" size="icon" aria-label="Open menu" onClick={() => setSettingsOpen(true)}>
        <Menu />
      </Button>
      <h1 className="font-heading text-base font-medium tracking-tight">GPTPet Management Portal</h1>
      <fieldset className="flex items-center gap-1 rounded-lg p-0.5 ring-1 ring-foreground/10">
        <legend className="sr-only">View</legend>
        <Button
          variant={view === "live" ? "secondary" : "ghost"}
          size="sm"
          aria-pressed={view === "live"}
          onClick={() => setView("live")}
        >
          <Activity /> Live
        </Button>
        <Button
          variant={view === "memory" ? "secondary" : "ghost"}
          size="sm"
          aria-pressed={view === "memory"}
          onClick={() => setView("memory")}
        >
          <Network /> Memory
        </Button>
      </fieldset>
      <div className="ml-auto">
        <StatusBar />
      </div>
      <SettingsSheet open={settingsOpen} onOpenChange={setSettingsOpen} />
    </header>
  );
}
