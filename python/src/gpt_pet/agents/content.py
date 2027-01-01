"""What every agent's Gemini calls share: sampling, a thinking level and an image resolution when
they are set, and a request timeout so a hung call fails (and an agent's fallback stands in for it)
instead of stalling the pet. Other providers' adapters read the same settings themselves."""
from __future__ import annotations

from google.genai import types

from gpt_pet.settings import ModelSettings

THINKING_LEVELS = {"minimal": types.ThinkingLevel.MINIMAL, "low": types.ThinkingLevel.LOW, "medium": types.ThinkingLevel.MEDIUM, "high": types.ThinkingLevel.HIGH}
MEDIA_RESOLUTIONS = {
    "low": types.MediaResolution.MEDIA_RESOLUTION_LOW,
    "medium": types.MediaResolution.MEDIA_RESOLUTION_MEDIUM,
    "high": types.MediaResolution.MEDIA_RESOLUTION_HIGH,
}


RETRY_INITIAL_DELAY_S = 1.0
RETRY_MAX_DELAY_S = 4.0


def http_options(model: ModelSettings) -> types.HttpOptions | None:
    """Each Gemini request's timeout and retries (`[model] request_timeout_s`, `retry_attempts`):
    google-genai retries a 408, 429, 5xx or a timed-out request per these options, each try with
    the full timeout. None when neither is set (the client's defaults: wait, never retry)."""
    timeout = int(model.request_timeout_s * 1000) if model.request_timeout_s > 0 else None
    retry = (
        types.HttpRetryOptions(attempts=model.retry_attempts, initial_delay=RETRY_INITIAL_DELAY_S, max_delay=RETRY_MAX_DELAY_S)
        if model.retry_attempts > 1
        else None
    )
    if timeout is None and retry is None:
        return None
    return types.HttpOptions(timeout=timeout, retry_options=retry)


def executor_settings(model: ModelSettings) -> ModelSettings:
    """The model settings the executor runs with: the shared ones, with `executor_reasoning_effort`
    and `executor_image_detail` in place of `reasoning_effort` and `image_detail` when they are set."""
    update = {
        key: value
        for key, value in (("reasoning_effort", model.executor_reasoning_effort), ("image_detail", model.executor_image_detail))
        if value
    }
    return model.model_copy(update=update) if update else model


def content_config(model: ModelSettings, name: str = "") -> types.GenerateContentConfig:
    """The config for the agent whose model is `name`; Gemini models get `[model] reasoning_effort`
    as their thinking level and `image_detail` as their media resolution (which also covers the
    images inside tool results)."""
    timeout = http_options(model)
    gemini = name.startswith("gemini")
    level = THINKING_LEVELS.get(model.reasoning_effort) if gemini else None
    thinking = types.ThinkingConfig(thinking_level=level) if level is not None else None
    resolution = MEDIA_RESOLUTIONS.get(model.image_detail) if gemini else None
    return types.GenerateContentConfig(temperature=model.temperature, http_options=timeout, thinking_config=thinking, media_resolution=resolution)
