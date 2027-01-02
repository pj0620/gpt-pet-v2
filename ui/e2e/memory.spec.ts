import { expect, test } from "@playwright/test";

const RUN8 = "run-20270101T034911Z";

test.describe("memory view @memory", () => {
  test.skip(
    process.env.PORTAL_MEMORY !== "1",
    "needs `gpt-pet serve --profile real --paused` with robot run 8 in the graph (PORTAL_MEMORY=1)",
  );

  test("shows what run 8 remembers: rooms with their things, and a thing's frames", async ({ page }) => {
    await page.goto("/");
    await page.getByRole("button", { name: "Memory" }).click();
    await expect(page.getByTestId("memory-view")).toBeVisible();
    await page.getByLabel("Session").selectOption(RUN8);

    // the graph draws (cytoscape's canvas) and the legend's types count what it holds
    await expect(page.getByTestId("memory-graph").locator("canvas").first()).toBeVisible({ timeout: 30_000 });
    await expect(page.getByRole("button", { name: /Rooms [1-9]/ })).toBeVisible();

    // the list view: the living room holds the sofa
    await page.getByRole("button", { name: "List" }).click();
    const livingRoom = page.getByRole("region", { name: /living room/i }).first();
    await expect(livingRoom).toBeVisible();
    await livingRoom
      .getByRole("button", { name: /sofa|couch/i })
      .first()
      .click();

    // the sofa's detail: its frames load from the session folder
    const detail = page.getByTestId("memory-detail");
    await expect(detail).toBeVisible();
    const frame = detail.getByTestId("memory-frame").first();
    await expect
      .poll(async () => frame.evaluate((img: HTMLImageElement) => img.naturalWidth), { timeout: 15_000 })
      .toBeGreaterThan(0);
    await frame.click();
    await expect(page.getByRole("dialog", { name: "Frame" })).toBeVisible();
    await page.keyboard.press("Escape");
    await expect(page.getByRole("dialog", { name: "Frame" })).toHaveCount(0);

    // searching dims what does not match, in the list too
    await page.getByLabel("Search the memory").fill("sofa");
    await expect(
      page
        .getByTestId("memory-list")
        .getByRole("button", { name: /sofa|couch/i })
        .first(),
    ).toBeVisible();
  });
});
