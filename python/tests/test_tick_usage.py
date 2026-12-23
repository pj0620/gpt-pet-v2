"""Offline: each tick's tokens and cost reach the trace and the tick's log line (robot runs 1-3,
2026-12-21..23, had none). The counts are RunStats' per-model ones as Gemini's usage metadata fills
them; the prices are experiments/pricing.json as it ships."""
from __future__ import annotations

from types import SimpleNamespace

import pytest
from google.genai import types

from gpt_pet.experiment import load_prices, usage_record, usage_since, usage_text
from gpt_pet.stats import RunStats
from gpt_pet.trace import TraceRecorder
from gpt_pet.trace_report import load, run_usage, timeline

FLASH = "gemini-3.5-flash"


def usage(prompt: int, cached: int, output: int, thinking: int) -> types.GenerateContentResponseUsageMetadata:
    return types.GenerateContentResponseUsageMetadata(
        prompt_token_count=prompt,
        cached_content_token_count=cached,
        candidates_token_count=output,
        thoughts_token_count=thinking,
        total_token_count=prompt + output + thinking,
    )


def snapshot(stats: RunStats) -> dict[str, dict[str, float]]:
    return {model: dict(counts) for model, counts in stats.by_model.items()}


def test_a_tick_costs_what_its_own_calls_used_and_the_run_adds_up() -> None:
    prices = load_prices()
    flash = prices[FLASH]
    stats = RunStats()
    stats.record_llm_call("goal_setter", 2.0, usage(10_000, 4_000, 300, 700), model=FLASH)
    first = snapshot(stats)
    tick1 = usage_record(usage_since(None, first), first, prices)
    assert (tick1["calls"], tick1["input"], tick1["cached"], tick1["output"], tick1["thinking"]) == (1, 10_000, 4_000, 300, 700)
    expected1 = (6_000 * flash["input"] + 4_000 * flash["cached_input"] + 1_000 * flash["output"]) / 1e6
    assert tick1["cost_usd"] == pytest.approx(expected1, abs=1e-5) and tick1["run_cost_usd"] == tick1["cost_usd"]

    stats.record_llm_call("executor", 1.0, usage(20_000, 0, 100, 0), model=FLASH)
    stats.record_llm_call("executor", 1.0, usage(21_000, 0, 120, 0), model=FLASH)
    second = snapshot(stats)
    tick2 = usage_record(usage_since(first, second), second, prices)
    assert (tick2["calls"], tick2["input"], tick2["output"]) == (2, 41_000, 220)
    assert tick2["cost_usd"] == pytest.approx((41_000 * flash["input"] + 220 * flash["output"]) / 1e6, abs=1e-5)
    assert tick2["run_cost_usd"] == pytest.approx(tick1["cost_usd"] + tick2["cost_usd"], abs=1e-5)
    assert tick2["unpriced"] == []

    line = usage_text(tick2)
    assert "tokens_in=41000 tokens_cached=0 tokens_out=220 tokens_thinking=0" in line and "run_cost_usd=" in line


def test_a_reset_of_the_stats_starts_the_counts_over() -> None:
    before = {FLASH: {"calls": 9, "input": 90_000.0, "output": 900.0}}
    after = {FLASH: {"calls": 1, "input": 5_000.0, "output": 50.0}}  # /api/stats/reset in between
    assert usage_since(before, after) == {FLASH: {"calls": 1.0, "input": 5_000.0, "output": 50.0}}
    assert usage_since(after, after) == {}  # nothing new: no model listed


def test_an_unpriced_model_is_named_and_left_out() -> None:
    record = usage_record({"some-local-model": {"calls": 1, "input": 100, "output": 10}}, {}, load_prices())
    assert record["unpriced"] == ["some-local-model"] and record["cost_usd"] is None
    assert "cost_usd=?" in usage_text(record)


def test_the_trace_keeps_each_ticks_usage_and_the_report_shows_it(tmp_path) -> None:
    trace = TraceRecorder(tmp_path / "run", url=None, meta={"run_id": "r1"})
    tick = SimpleNamespace(summary_dict=lambda: {"number": 1, "seconds": 30.0, "tools": ["get_current_view"], "llm_calls": 3})
    trace.tick(tick, usage={"calls": 3, "input": 31_000, "cached": 8_000, "output": 400, "thinking": 600, "cost_usd": 0.0476, "run_cost_usd": 0.0476, "unpriced": []})
    trace.tick(SimpleNamespace(summary_dict=lambda: {"number": 2, "seconds": 5.0, "tools": [], "llm_calls": 0}))  # no usage: as before
    trace.close()
    _, records = load(tmp_path / "run")
    assert records[0]["usage"]["input"] == 31_000 and "usage" not in records[1]
    text = timeline(records)
    assert "tick 1 done: 30.0 s, 1 tools, 3 model calls, 31,000 tokens in (8,000 cached), 1,000 out, $0.0476" in text
    assert "tick 2 done: 5.0 s, 0 tools, 0 model calls" in text
    assert run_usage(records) == " 31,000 tokens in, 1,000 out, $0.0476."
