import { QueryClient, QueryClientProvider } from "@tanstack/react-query";
import { fireEvent, render, screen, within } from "@testing-library/react";
import { describe, expect, it, vi } from "vitest";

import { memoryFrameUrl } from "@/api/client";
import { queryKeys } from "@/api/queries";
import { MemoryList } from "@/features/memory/MemoryList";
import { NodeDetail } from "@/features/memory/NodeDetail";
import { DEFAULT_FILTERS } from "@/features/memory/toElements";
import graphJson from "@/test/memory-run8-graph.json";
import nodeJson from "@/test/memory-run8-node.json";
import type { MemoryGraph, MemoryNodeDetail } from "@/types/api";

/** Robot run 8 as the Memory view's API gave it, and the detail of its most-seen object. */
const RUN8 = graphJson as unknown as MemoryGraph;
const DETAIL = nodeJson as unknown as MemoryNodeDetail;

function renderDetail(onSelect = vi.fn(), onClose = vi.fn()) {
  const client = new QueryClient({ defaultOptions: { queries: { retry: false } } });
  client.setQueryData(queryKeys.memoryNode(DETAIL.node.key), DETAIL);
  render(
    <QueryClientProvider client={client}>
      <NodeDetail nodeKey={DETAIL.node.key} onSelect={onSelect} onClose={onClose} />
    </QueryClientProvider>,
  );
  return { onSelect, onClose };
}

describe("MemoryList", () => {
  it("shows each room with what it holds, and selecting a thing passes its key", () => {
    const onSelect = vi.fn();
    render(<MemoryList graph={RUN8} filters={DEFAULT_FILTERS} selected={null} onSelect={onSelect} />);
    const living = screen.getByRole("region", { name: "living room" });
    const sofa = RUN8.nodes.find((node) => node.label === "Object" && node.props.category === "sofa");
    expect(sofa).toBeDefined();
    fireEvent.click(within(living).getAllByRole("button", { name: sofa?.caption })[0]);
    expect(onSelect).toHaveBeenCalledWith(expect.stringMatching(/^object:sofa-/));
    fireEvent.click(within(living).getByRole("button", { name: "living room" }));
    expect(onSelect).toHaveBeenLastCalledWith("room:living-room");
    const rooms = RUN8.nodes.filter((node) => node.label === "Room");
    for (const room of rooms) expect(screen.getByRole("region", { name: room.caption })).toBeInTheDocument();
  });

  it("says so when nothing is remembered", () => {
    render(
      <MemoryList
        graph={{ available: true, error: null, nodes: [], edges: [] }}
        filters={DEFAULT_FILTERS}
        selected={null}
        onSelect={vi.fn()}
      />,
    );
    expect(screen.getByText("Nothing remembered here yet.")).toBeInTheDocument();
  });
});

describe("NodeDetail", () => {
  it("shows the node's properties and relations, and a relation selects the other node", () => {
    const { onSelect, onClose } = renderDetail();
    const panel = screen.getByTestId("memory-detail");
    expect(within(panel).getByRole("heading", { level: 2 })).toHaveTextContent(DETAIL.node.caption);
    expect(within(panel).getByText(DETAIL.node.label, { selector: "[data-slot=badge]" })).toBeInTheDocument();
    expect(within(panel).getByText(DETAIL.node.key)).toBeInTheDocument();
    expect(within(panel).getByText("category").nextSibling).toHaveTextContent(String(DETAIL.node.props.category));
    expect(within(panel).getByText("frames").nextSibling).toHaveTextContent(String(DETAIL.node.props.times_seen));
    expect(DETAIL.relations.length).toBeGreaterThan(0);
    const relation = DETAIL.relations[0];
    fireEvent.click(within(panel).getAllByRole("button", { name: relation.other_caption })[0]);
    expect(onSelect).toHaveBeenCalledWith(relation.other);
    fireEvent.click(within(panel).getByRole("button", { name: "Close" }));
    expect(onClose).toHaveBeenCalled();
  });

  it("shows the frames it was seen in, newest first, and opens one until Escape", () => {
    renderDetail();
    const frames = screen.getAllByTestId("memory-frame");
    expect(frames).toHaveLength(DETAIL.frames.length);
    expect(frames.length).toBeGreaterThan(1);
    expect(frames.map((frame) => frame.getAttribute("src"))).toEqual(
      DETAIL.frames.map((frame) => memoryFrameUrl(frame.session, frame.file)),
    );
    const times = DETAIL.frames.map((frame) => frame.at ?? "");
    expect([...times].sort().reverse()).toEqual(times);
    expect(screen.queryByRole("dialog")).toBeNull();
    fireEvent.click(screen.getAllByTitle("Open the whole frame")[0]);
    const dialog = screen.getByRole("dialog", { name: "Frame" });
    expect(within(dialog).getByTestId("memory-frame")).toHaveAttribute("src", frames[0].getAttribute("src"));
    fireEvent.keyDown(window, { key: "Escape" });
    expect(screen.queryByRole("dialog")).toBeNull();
  });
});
