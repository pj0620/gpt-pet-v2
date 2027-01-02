"""Profile settings: .ini files validated into pydantic models.

Two profiles ship inside the package (`gpt_pet/config/sim.ini` and `real.ini`).

Profile selection order: explicit argument, then the `GPTPET_PROFILE` environment variable,
then `sim`. Directory order: explicit argument, then `GPTPET_CONFIG_DIR`, then the package's
`config` directory. Every model forbids unknown keys, so a typo in an ini file fails loudly.
"""
from __future__ import annotations

import configparser
import os
import shlex
from importlib import resources
from pathlib import Path
from typing import Annotated, Any, Literal

from pydantic import BaseModel, ConfigDict, Field, HttpUrl, field_validator, model_validator

DEFAULT_PROFILE = "sim"
PROFILE_ENV = "GPTPET_PROFILE"
CONFIG_DIR_ENV = "GPTPET_CONFIG_DIR"


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid")


class ProfileSettings(_Strict):
    name: Literal["sim", "real"]


class ModelSettings(_Strict):
    goal_setter: str = "gemini-3.5-flash"
    executor: str = "gemini-3.5-flash"
    temperature: float = Field(0.2, ge=0, le=2)
    request_timeout_s: float = Field(20, ge=0)
    """Give up on a Gemini call after this long (0 = never). A timed-out call costs one turn, not the
    run: the agents' fallbacks stand in for it (`gpt_pet.agents.fallbacks`). The other providers'
    models (`gpt_pet.agents.models`) are bounded by it too."""
    retry_attempts: int = Field(2, ge=1)
    """Tries per Gemini call (1 = never retry): one that fails with a 408, 429 or 5xx is sent again
    after about 1 s, each try with its own `request_timeout_s`. A slow call is one of these: the
    request carries its timeout to the server, which answers 504 DEADLINE_EXCEEDED when it runs
    out (checked live 2026-12-23: a forced 504 took 9.6 s with 1 try and 20.6 s with 2). On the
    robot every run's first call got that 504 and lost tick 1 (runs 1-3, 2026-12-21..23); the next
    call went through. A connection that hangs without an answer is not retried (genai's aiohttp
    transport raises a plain TimeoutError). Gemini models only."""
    reasoning_effort: Literal["", "none", "minimal", "low", "medium", "high"] = ""
    """How hard a reasoning model thinks before it answers; empty keeps each API's default. Gemini
    takes it as its thinking level (`minimal` .. `high`), OpenAI's reasoning models as
    `reasoning_effort` (and then get no temperature, which they reject)."""
    image_detail: Literal["", "low", "medium", "high"] = ""
    """How finely the model sees each image (camera frames, the map); empty keeps each API's
    default. Gemini takes it as its media resolution (a 640x480 frame: ~1,100 tokens by default,
    ~300 at low), OpenAI as each image's `detail` (`medium` sends `auto`); Claude and local
    models ignore it."""
    executor_reasoning_effort: Literal["", "none", "minimal", "low", "medium", "high"] = ""
    """The executor's own `reasoning_effort`; empty uses the shared one. Its turns mostly pick a
    destination id from the view, so it needs less thought than the goal setter."""
    executor_image_detail: Literal["", "low", "medium", "high"] = ""
    """The executor's own `image_detail`; empty uses the shared one. The destinations it picks
    from reach it as text (labels, distances, marks); the image is a cross-check."""
    max_output_tokens: int = Field(2048, ge=16)
    """The most tokens an OpenAI-compatible or Anthropic model may write per call (reasoning
    included); Gemini keeps its own default."""
    ollama_url: HttpUrl = Field(default=HttpUrl("http://127.0.0.1:11434"))
    """Serves the models named `ollama/<tag>` in `goal_setter` / `executor` (`gpt_pet.agents.ollama`)."""
    ollama_num_ctx: int = Field(16384, ge=2048)
    """A local model's context window. Ollama silently drops the start of a longer prompt, so it
    must hold the executor's largest turn (instructions, tools, up to four camera frames)."""
    ollama_num_predict: int = Field(1024, ge=16)
    """The most tokens a local model may write per call, so a model stuck repeating itself stops."""
    ollama_keep_alive: str = "30m"
    """How long Ollama keeps a local model loaded after its last call."""
    ollama_think: bool = False
    """Let a local model that can think do so before it answers (slower). Ignored by the others."""


def _split_csv(value: Any) -> Any:
    if isinstance(value, str):
        return [item.strip() for item in value.split(",") if item.strip()]
    return value


class _McpBase(_Strict):
    tool_filter: list[str] = Field(default_factory=list)
    """MCP tool names the agents may see. Empty means every tool the server exposes."""
    tool_list_cache_ttl_s: float | None = 600
    """How long ADK caches the server's tool list; None re-lists on every LLM turn."""

    @field_validator("tool_filter", mode="before")
    @classmethod
    def _parse_tool_filter(cls, value: Any) -> Any:
        return _split_csv(value)


class StdioMcpSettings(_McpBase):
    """Spawn the MCP server as a child process and talk over stdio."""

    transport: Literal["stdio"]
    command: str
    args: list[str] = Field(default_factory=list)
    cwd: Path | None = None
    timeout_s: float = 300
    """Connect timeout AND per-tool-call timeout (ADK uses one value for both over stdio)."""

    @field_validator("args", mode="before")
    @classmethod
    def _parse_args(cls, value: Any) -> Any:
        if isinstance(value, str):
            return shlex.split(value)
        return value


class _HttpMcpBase(_McpBase):
    url: HttpUrl
    connect_timeout_s: float = 30
    read_timeout_s: float = 300
    """Per-tool-call timeout. The simulator's first call boots Unity, so keep this generous."""


class StreamableHttpMcpSettings(_HttpMcpBase):
    transport: Literal["streamable_http"]


class SseMcpSettings(_HttpMcpBase):
    transport: Literal["sse"]


McpSettings = Annotated[
    StdioMcpSettings | StreamableHttpMcpSettings | SseMcpSettings,
    Field(discriminator="transport"),
]


class BrainSettings(_Strict):
    default_goal: str = "explore your surroundings and find something interesting"
    max_llm_calls_per_tick: int = Field(20, ge=2)
    goal_history_limit: int = Field(10, ge=1)
    max_goal_attempts: int = Field(3, ge=1)
    """Executor stretches a goal may consume before it is abandoned automatically."""
    goal_delay_s: float = Field(0, ge=0)
    """Pause after any tick that started a new goal (rate-limits goals while testing)."""
    tick_delay_s: float = Field(0, ge=0)
    """Pause after every other tick."""
    max_goals_per_run: int = Field(0, ge=0)
    """Goals the loop may start per run before pausing itself; 0 means unlimited. Resuming
    from the portal grants another window of the same size."""
    places_memory: bool = False
    """Remember places across ticks and mark every view the executor reads: destinations already
    within reach (`here`), reached before (`visited`), or failed (`gpt_pet.places`). With S1 on,
    it also skips and ranks its options by those marks."""
    here_m: float = Field(1.5, gt=0)
    """With `places_memory`: an object at most this far away (its `distance_m`) counts as within
    reach, so a drive there would go nowhere, until drives teach a longer reach. The simulator
    measures to an object's centre, where its planner already counts most objects within 2 m as
    reached (sim.ini: 2.0); a depth camera measures to the nearest surface."""
    map_for_goals: bool = False
    """Show the goal setter the robot's top-down map (`get_map`) whenever Gemini decides a goal,
    and, with `places_memory`, a summary of what the pet has done and the places it has seen but
    not visited, any of which a new goal may name as its `target_id`."""
    failed_guard: bool = False
    """With `places_memory`: refuse a drive to a destination a drive already failed to reach from
    about where the robot stands (views mark it `failed_here`), and tell the goal setter which
    places drives failed to reach (those go last in its list)."""
    failure_guidance: bool = False
    """Tell the executor not to retry a failed drive from the same spot (back up or turn first),
    and the goal setter that one failed drive is no reason to abandon a goal."""
    drive_check: bool = False
    """With `places_memory`: show the goal setter the drives of the last stretch as the robot
    reported them, next to the executor's report, and do not let it close a goal as done when every
    one of those drives failed and none of their destinations is within reach: the goal goes on
    (or is abandoned, when a social goal or a queued one takes over). The executor's report can
    claim success after a failed drive; the drive's outcome is the robot's own."""
    here_check: bool = False
    """With `places_memory`: tell the goal setter what is within reach of where the robot stands
    now (it is already there), and end a new goal's first stretch at once, with a report and no
    tool call, when every object the goal names by id is within reach. Robot run 5 (2026-12-31):
    two goals went to "approach" a bed and a wardrobe the robot stood next to, 34 s for 0 m."""
    view_after_moves: bool = False
    """Every do_rotate, do_move, do_look and finished drive returns the view from where the robot
    then stands (the brain calls get_current_view itself), so the executor does not spend a model
    call asking for it. Run 5: 15 of 26 views were such a call, ~1.3 s each."""
    end_on_arrival: bool = False
    """A drive that arrives ends the stretch: the brain writes the report from the drive and the
    view on arrival, and the goal setter judges the goal on the next tick. Run 5: after each
    arrival the executor spent ~7 s looking up, looking again and writing its report."""
    sparing_looks: bool = False
    """The executor tilts the camera up only for a person in view or a tabletop the goal names,
    and the goal setter's sub-goals leave camera tilts out. On the robot a look up and the level
    again before the next drive take 3-8 s; run 5 spent 45 s (12%) on them, most on furniture."""


class NavSettings(_Strict):
    """How the brain waits out a drive. `set_nav_goal` returns to the model only once the drive
    has ended, so no LLM calls are spent while the robot drives (see `gpt_pet.navwait`)."""

    poll_interval_s: float = Field(0.5, gt=0)
    """How often the brain itself checks get_nav_status during a drive."""
    max_wait_s: float = Field(120, gt=0)
    """Stop waiting after this long; the drive continues and the executor reports it as ongoing."""


class S1Settings(_Strict):
    """System 1: a local decision model (nimble on Ollama, or any endpoint speaking TypeSafe's
    System One API) takes the turns it can decide with confidence; Gemini takes the rest and
    still writes every new goal (see `gpt_pet.s1`)."""

    enabled: bool = False
    base_url: HttpUrl = Field(default=HttpUrl("http://127.0.0.1:11434"))
    """Serves `POST /v1/systemone` (Ollama >= 0.35)."""
    model: str = "nimble"
    min_confidence: float = Field(0.75, ge=0, le=1)
    """Certainty an answer needs before S1 acts on it: the API's confidence for a choice (1 -
    normalized entropy), the margin |p(yes) - p(no)| for a yes/no answer, so at 0.75 "the
    success criteria are met" needs p >= 0.875. Tune it with the portal's stats."""
    timeout_s: float = Field(30, gt=0)
    """Per decision. The first call after the model unloads includes loading it (~9 s here)."""
    scan_rule: bool = False
    """Turn by rule when a view offers nothing new to drive to, and write the report by rule when
    the tick's looks run out (instead of handing the turn to Gemini)."""
    explore_policy: bool = False
    """Carry out Gemini's direction by rule: drive to a goal's `target_id` first, and on an
    explore goal pick unvisited passages first, then the farthest unvisited objects (needs
    `[brain] places_memory`). S1 still never sets a goal."""
    unstuck_rule: bool = False
    """With `[brain] places_memory`: after drives failed twice in a row without the robot moving,
    back up and turn around (by rule) before anything else."""
    explore_ticks: int = Field(0, ge=0)
    """With the places memory: keep an explore goal by rule, without asking anyone, for up to this
    many stretches while unvisited places remain and the robot is not stuck (0: off). Fewer goal
    decisions, so less time waiting for Gemini; `[brain] max_goal_attempts` must leave room."""
    met_needs_arrival: bool = False
    """On a goal that sends the pet somewhere ("go to the kitchen", "go through the doorway"),
    ask the decision model whether the success criteria are met only once a drive during the
    goal arrived where it says (or such a place is within reach). Robot run 8 (2026-12-31): S1
    called 8 such goals met at p >= 0.98 after only looking around on a later stretch."""
    rules_only: bool = False
    """S1 without its decision model: the rules (look first, look again after moving, the scan
    rule, the explore policy) still take their turns, and whatever the model would decide goes to
    Gemini (or the local model in its place). For a machine that cannot hold the decision model
    (nimble needs 9.5 GB) next to a local System 2."""


class PeopleSettings(_Strict):
    """`[people]`: the pet notices people and engages them (`gpt_pet.people`; gptpet-plans: People
    Interaction, step 2). Off by default: then none of it runs and the attention tools stay hidden."""

    enabled: bool = False
    labels: list[str] = Field(default_factory=lambda: ["Person"])
    """Destination labels that are people (the simulator's person; a detector's class on the robot)."""
    watch: bool = True
    """Look for people while the robot drives (a person coming into view stops a drive that is not
    about them) and while it rests between ticks (a person wakes it up). No model calls."""
    watch_every_s: float = Field(1.5, gt=0)
    react_every_s: float = Field(60.0, ge=0)
    """After reacting to someone (stopping a drive, waking up, turning to them, asking the goal
    setter) the pet does not do it again for them for this long, unless its goal is about them."""
    attention_wait_s: float = Field(15.0, gt=0)
    """`set_attention` returns once the person is framed or lost, or after this long."""
    engage: bool = False
    """Interest check (`gpt_pet.social`; gptpet-plans: People Step 3): turning to someone whose
    interest is unknown goes on into watching them for `engage_window_s` and deciding whether they
    want to interact, from their body language (a vision call per look, `cue_model`) and their
    track. Interested: "Human wants to interact with me!" and the goal setter picks an interaction.
    Not interested: the pet leaves them be for `ignore_for_s` (doubling for each disinterest in a
    row, up to `ignore_max_s`)."""
    engage_window_s: float = Field(10.0, gt=0)
    engage_look_every_s: float = Field(2.0, gt=0)
    ignore_for_s: float = Field(120.0, ge=0)
    ignore_max_s: float = Field(900.0, ge=0)
    cue_model: str = ""
    """The vision model reading body language; empty: the executor's model."""
    memory_file: str = ""
    """Keep what the pet learns about people (who to leave be, which cues meant interest) in this
    JSON file across sessions; empty: in memory only. Relative paths are from the config dir."""
    social_dog: bool = False
    """A social dog, not a cataloguer of rooms (the user, 2026-12-31: "it spends a lot of time
    seeing objects then going to get a closer look at them"): the goal setter's prompt is
    `goal_setter_social.md`: look for people room by room, greet whoever it finds, play with those
    who want to, leave the others be and come back to them later; objects are never goals. The
    brain's own turn to a person greets them (`set_attention` with `greet`), and the interest check
    also runs on goals about people whose interest is unknown. Best with `engage`."""
    same_person_s: float = Field(0.0, ge=0)
    """A person id first seen within this many seconds of another person's last sighting, and not
    in the same view, is taken for that person. The robot's detector gives someone who moved more
    than 1 m a new id (gpt-pet-mcp PERSON_REID_M; run 6 logged four person ids in six minutes, one
    of them a reflection in a mirror), which would make the pet greet the same person again and
    again. 0: every id is its own person (the simulator's person keeps one id)."""
    standoff_m: float | None = Field(None, ge=0.7, le=2.0)
    """How far from a person the brain's own `set_attention` calls stand; unset: the server's
    1.3 m. The robot's head tilts up only 18 degrees, so at 1.3 m its frame ends at chest height."""

    @field_validator("labels", mode="before")
    @classmethod
    def _parse_labels(cls, value: Any) -> Any:
        return _split_csv(value)

    @field_validator("standoff_m", mode="before")
    @classmethod
    def _blank_is_unset(cls, value: Any) -> Any:
        return None if isinstance(value, str) and not value.strip() else value

    @model_validator(mode="after")
    def _social_dog_needs_people(self) -> "PeopleSettings":
        if self.social_dog and not self.enabled:
            raise ValueError("[people] social_dog needs [people] enabled")
        return self


class MemorySettings(_Strict):
    """`[memory]`: the pet's knowledge-graph memory (`gpt_pet.memory`; gptpet-plans: Knowledge
    Graph Memory 01_01_2027). Each run is recorded as a session folder (the trace's frames plus
    `steps.jsonl`); every `extract_every` steps a vision call turns what the pet saw into facts of
    a fixed ontology (`gpt_pet.memory.ontology`), kept in `memory.jsonl` and written to Neo4j at
    `graph_url`. Off by default; the portal's Memory view reads the graph whenever `graph_url` is
    set."""

    enabled: bool = False
    dir: str = "memory/sessions"
    """The session folders; relative paths are from the `python/` folder (where `gpt-pet` runs)."""
    extract_every: int = Field(1, ge=0)
    """Steps (ticks) per extraction, run in the background; each covers the views of every step
    since the previous one. 0: none during the run, only afterwards (`gpt-pet memory extract`)."""
    model: str = ""
    """The extraction model; empty: the executor's."""
    reasoning_effort: Literal["", "none", "minimal", "low", "medium", "high"] = "low"
    """The extraction model's thinking: it reads a few frames and fills in a schema."""
    image_detail: Literal["", "low", "medium", "high"] = "low"
    max_frames: int = Field(4, ge=1, le=8)
    """Frames per extraction at most (new spots, new headings and people first)."""
    min_confidence: float = Field(0.5, ge=0, le=1)
    """Things, rooms and relations the model is less sure of than this are not written."""
    queue_max: int = Field(3, ge=1)
    """Extractions waiting at most; when the worker falls behind, the oldest waiting is dropped
    (its steps stay in `steps.jsonl` for `gpt-pet memory extract`)."""
    drain_s: float = Field(30.0, ge=0)
    """At stop, finish the waiting extractions for up to this long."""
    timeout_s: float = Field(60.0, gt=0)
    """Per extraction call."""
    graph_url: str = ""
    """Neo4j's HTTP address (its Query API, e.g. http://127.0.0.1:7474); empty: no graph, only the
    session folders. The user, password and database come from NEO4J_USERNAME, NEO4J_PASSWORD and
    NEO4J_DATABASE in `src/gpt_pet/.env`."""


class FeatureSettings(_Strict):
    free_camera: bool = False
    """Simulator only: a portal-controlled camera that flies around the room. Needs the
    `sim_camera_*` tools of ai2thor-mcp; the real robot has no such thing."""
    attention: bool = False
    """The robot can keep a person framed on its own (the set_attention tools of ai2thor-mcp and
    of gpt-pet-mcp on the real robot): the portal polls get_attention_status and shows what the
    robot is doing when it turns, tilts or walks up."""


class Settings(_Strict):
    profile: ProfileSettings
    model: ModelSettings = Field(default_factory=ModelSettings)
    mcp: McpSettings
    brain: BrainSettings = Field(default_factory=BrainSettings)
    tool_limits: dict[str, int] = Field(default_factory=dict)
    """Per-tick call cap per tool name (ini section [tool_limits]). Unlisted tools are uncapped."""
    nav: NavSettings = Field(default_factory=NavSettings)
    s1: S1Settings = Field(default_factory=S1Settings)
    people: PeopleSettings = Field(default_factory=PeopleSettings)
    features: FeatureSettings = Field(default_factory=FeatureSettings)
    memory: MemorySettings = Field(default_factory=MemorySettings)

    @field_validator("tool_limits")
    @classmethod
    def _limits_are_positive(cls, value: dict[str, int]) -> dict[str, int]:
        bad = {name: limit for name, limit in value.items() if limit < 1}
        if bad:
            raise ValueError(f"tool_limits must be >= 1: {bad}")
        return value

    @model_validator(mode="after")
    def _drives_can_be_waited_out(self) -> "Settings":
        tools = self.mcp.tool_filter  # empty means every tool the server exposes
        if tools and "set_nav_goal" in tools and "get_nav_status" not in tools:
            raise ValueError("[mcp] tool_filter lists set_nav_goal without get_nav_status, which the brain waits out drives with")
        return self


def default_config_dir() -> Path:
    return Path(str(resources.files("gpt_pet.config")))


def resolve_profile(profile: str | None = None) -> str:
    return profile or os.environ.get(PROFILE_ENV) or DEFAULT_PROFILE


def resolve_config_path(profile: str | None = None, config_dir: Path | None = None) -> Path:
    if config_dir is None:
        env_dir = os.environ.get(CONFIG_DIR_ENV)
        config_dir = Path(env_dir) if env_dir else default_config_dir()
    return Path(config_dir) / f"{resolve_profile(profile)}.ini"


def read_ini(path: Path) -> dict[str, dict[str, str]]:
    """Read an ini file into {section: {key: value}} without interpolation."""
    if not path.is_file():
        raise FileNotFoundError(f"settings file not found: {path}")
    parser = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=(";", "#"))
    parser.optionxform = str  # keep key case: tool names are case-sensitive
    parser.read(path, encoding="utf-8")
    return {section: dict(parser.items(section)) for section in parser.sections()}


def local_override_path(profile: str | None = None, config_dir: Path | None = None) -> Path:
    """`<profile>.local.ini` next to the profile's ini: values changed from the portal (gitignored),
    read over the profile's own values."""
    base = resolve_config_path(profile, config_dir)
    return base.with_name(f"{resolve_profile(profile)}.local.ini")


def load_settings(profile: str | None = None, config_dir: Path | None = None) -> Settings:
    """Load and validate the ini file for a profile (see module docstring for the lookup order),
    with `<profile>.local.ini` from the same folder on top when it exists."""
    name = resolve_profile(profile)
    path = resolve_config_path(name, config_dir)
    if not path.is_file():
        raise FileNotFoundError(f"no settings file for profile {name!r}: {path}")
    data = read_ini(path)
    local = local_override_path(name, config_dir)
    if local.is_file():
        for section, values in read_ini(local).items():
            data.setdefault(section, {}).update(values)
    return Settings.model_validate(data)


def save_local_overrides(section: str, values: dict[str, Any], profile: str | None = None, config_dir: Path | None = None) -> Path:
    """Merge `values` into `[section]` of the profile's `<profile>.local.ini` and write it."""
    path = local_override_path(profile, config_dir)
    parser = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=(";", "#"))
    parser.optionxform = str
    if path.is_file():
        parser.read(path, encoding="utf-8")
    if not parser.has_section(section):
        parser.add_section(section)
    for key, value in values.items():
        parser.set(section, key, f"{value:g}" if isinstance(value, float) else str(value))
    with path.open("w", encoding="utf-8") as handle:
        handle.write(f"; Set from the portal; read over {resolve_profile(profile)}.ini. Delete a line to go back to that file's value.\n")
        parser.write(handle)
    return path
