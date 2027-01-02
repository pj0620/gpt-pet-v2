/**
 * The Memory view's colours. Object, person and passageway take the first three categorical
 * slots of the reference palette, the most that stay apart when every type is on screen at once
 * (validate_palette.js --pairs all: worst CVD ΔE 12.6 light / 12.8 dark, normal vision 23.0 /
 * 19.4). The robot (one node) wears the text ink and a star; rooms are neutral boxes. Orange and
 * aqua sit below 3:1 on the light card, so every node keeps its label and its own shape, and the
 * list view is the table view.
 */
export interface MemoryPalette {
  surface: string;
  text: string;
  textSecondary: string;
  object: string;
  person: string;
  passageway: string;
  robot: string;
  roomFill: string;
  roomBorder: string;
  edge: string;
  edgeStrong: string;
}

export const LIGHT: MemoryPalette = {
  surface: "#ffffff",
  text: "#191919",
  textSecondary: "#666666",
  object: "#257de0",
  person: "#f47230",
  passageway: "#00b894",
  robot: "#191919",
  roomFill: "#f4f4f4",
  roomBorder: "#d4d4d4",
  edge: "#b3b3b3",
  edgeStrong: "#808080",
};

export const DARK: MemoryPalette = {
  surface: "#171717",
  text: "#efefef",
  textSecondary: "#9c9c9c",
  object: "#338ced",
  person: "#e76624",
  passageway: "#00a888",
  robot: "#efefef",
  roomFill: "#212121",
  roomBorder: "#3d3d3d",
  edge: "#5c5c5c",
  edgeStrong: "#858585",
};
