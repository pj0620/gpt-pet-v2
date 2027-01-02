import { useTheme } from "@/components/theme-provider";
import { DARK, LIGHT } from "@/features/memory/palette";
import type { MemoryLabel } from "@/types/api";

/** Whether the portal is in its dark theme right now. */
export function useDark(): boolean {
  const { theme } = useTheme();
  if (theme === "system")
    return typeof window !== "undefined" && (window.matchMedia?.("(prefers-color-scheme: dark)").matches ?? true);
  return theme === "dark";
}

/** The mark a type has in the graph (its colour and shape), for legends and lists. */
export function TypeMark({ label, className }: { label: MemoryLabel; className?: string }) {
  const palette = useDark() ? DARK : LIGHT;
  const size = 10;
  const common = { width: size, height: size, viewBox: "0 0 10 10", className } as const;
  switch (label) {
    case "Object":
      return (
        <svg {...common} aria-hidden="true">
          <rect x="0.5" y="0.5" width="9" height="9" rx="2" fill={palette.object} />
        </svg>
      );
    case "Person":
      return (
        <svg {...common} aria-hidden="true">
          <circle cx="5" cy="5" r="4.5" fill={palette.person} />
        </svg>
      );
    case "Passageway":
      return (
        <svg {...common} aria-hidden="true">
          <path d="M5 0.3 9.7 5 5 9.7 0.3 5Z" fill={palette.passageway} />
        </svg>
      );
    case "Robot":
      return (
        <svg {...common} aria-hidden="true">
          <path
            d="M5 0.4 6.2 3.6 9.6 3.7 6.9 5.8 7.9 9.2 5 7.2 2.1 9.2 3.1 5.8 0.4 3.7 3.8 3.6Z"
            fill={palette.robot}
          />
        </svg>
      );
    default:
      return (
        <svg {...common} aria-hidden="true">
          <rect x="0.5" y="1.5" width="9" height="7" rx="1.5" fill={palette.roomFill} stroke={palette.roomBorder} />
        </svg>
      );
  }
}
