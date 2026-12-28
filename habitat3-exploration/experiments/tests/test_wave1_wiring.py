"""Wave 1 wiring: passthrough, blacklist YAML, random_frontier profile."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

_ROOT = Path(__file__).resolve().parents[2]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

from experiments.antistuck import antistuck_params_yaml  # noqa: E402
from experiments.orchestrator import (  # noqa: E402
    EPISODE_ENV_PASSTHROUGH,
    build_tmux_episode_start_cmd,
    docker_exec_argv,
    episode_env_lines,
    openai_compat_key_passthrough,
)
from experiments.profiles import (  # noqa: E402
    normalize_brain_id,
    resolve_algorithm_profile,
)

SECRET = "super-secret-openai-compat-key-not-real"


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


def test_passthrough_list_contains_wave1_names_positive():
    for name in (
        "VLM_CHOICE_HISTORY_TURNS",
        "VLM_CHOICE_HISTORY_IMAGES",
        "VLM_CHOICE_INCLUDE_MAP",
        "VLM_CHOICE_INCLUDE_VIEWS",
        "VLM_OPENAI_BASE_URL",
        "VLM_OPENAI_MODEL",
        "VLM_OPENAI_API_KEY_ENV",
        "VLM_OPENAI_TIMEOUT_S",
        "VLM_OPENAI_MAX_TRIES",
        "VLM_OPENAI_BACKOFF_S",
        "VLM_OPENAI_MAX_TOKENS",
        "VLM_OPENAI_TEMPERATURE",
    ):
        assert name in EPISODE_ENV_PASSTHROUGH
    assert "OPENROUTER_API_KEY" not in EPISODE_ENV_PASSTHROUGH
    assert "GEMINI_API_KEY" not in EPISODE_ENV_PASSTHROUGH


def test_passthrough_list_contains_spawn_gt_env_positive():
    for name in (
        "HABITAT_SPAWN_LARGEST_GROUND_ISLAND",
        "HABITAT_GT_REACHABLE_ONLY",
        "HABITAT_GROUND_ISLAND_BAND_M",
        "HABITAT_GROUND_MIN_ISLAND_AREA",
    ):
        assert name in EPISODE_ENV_PASSTHROUGH


def test_episode_env_forwards_spawn_gt_overrides_positive(monkeypatch):
    monkeypatch.setenv("HABITAT_SPAWN_LARGEST_GROUND_ISLAND", "0")
    monkeypatch.setenv("HABITAT_GT_REACHABLE_ONLY", "0")
    monkeypatch.setenv("HABITAT_GROUND_ISLAND_BAND_M", "1.0")
    monkeypatch.setenv("HABITAT_GROUND_MIN_ISLAND_AREA", "5.0")
    lines = episode_env_lines()
    assert "HABITAT_SPAWN_LARGEST_GROUND_ISLAND=0" in lines
    assert "HABITAT_GT_REACHABLE_ONLY=0" in lines
    assert "HABITAT_GROUND_ISLAND_BAND_M=1.0" in lines
    assert "HABITAT_GROUND_MIN_ISLAND_AREA=5.0" in lines


def test_episode_env_skips_unset_spawn_gt_vars_negative(monkeypatch):
    for name in (
        "HABITAT_SPAWN_LARGEST_GROUND_ISLAND",
        "HABITAT_GT_REACHABLE_ONLY",
        "HABITAT_GROUND_ISLAND_BAND_M",
        "HABITAT_GROUND_MIN_ISLAND_AREA",
    ):
        monkeypatch.delenv(name, raising=False)
    text = "\n".join(episode_env_lines())
    assert "HABITAT_SPAWN_LARGEST_GROUND_ISLAND" not in text
    assert "HABITAT_GT_REACHABLE_ONLY" not in text



def test_episode_env_forwards_zero_string_positive(monkeypatch):
    monkeypatch.setenv("VLM_CHOICE_HISTORY_TURNS", "0")
    monkeypatch.setenv("VLM_CHOICE_INCLUDE_MAP", "0")
    monkeypatch.setenv("VLM_CHOICE_INCLUDE_VIEWS", "0")
    lines = episode_env_lines()
    assert "VLM_CHOICE_HISTORY_TURNS=0" in lines
    assert "VLM_CHOICE_INCLUDE_MAP=0" in lines
    assert "VLM_CHOICE_INCLUDE_VIEWS=0" in lines


def test_episode_env_skips_unset_wave1_vars_negative(monkeypatch):
    for name in (
        "VLM_CHOICE_HISTORY_TURNS",
        "VLM_CHOICE_INCLUDE_MAP",
        "VLM_CHOICE_INCLUDE_VIEWS",
        "VLM_OPENAI_MODEL",
    ):
        monkeypatch.delenv(name, raising=False)
    text = "\n".join(episode_env_lines())
    assert "VLM_CHOICE_HISTORY_TURNS" not in text
    assert "VLM_OPENAI_MODEL" not in text


def test_openai_compat_passthrough_name_only_positive(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "openai_compat")
    monkeypatch.setenv("OPENROUTER_API_KEY", SECRET)
    monkeypatch.delenv("VLM_OPENAI_API_KEY_ENV", raising=False)
    argv = docker_exec_argv("habitat3-sim", "true")
    assert "-e" in argv
    assert "OPENROUTER_API_KEY" in argv
    assert SECRET not in argv
    assert "=".join(["OPENROUTER_API_KEY", SECRET]) not in " ".join(argv)
    assert openai_compat_key_passthrough() is True
    cmd = build_tmux_episode_start_cmd("/tmp/.env")
    assert "tmux kill-server" in cmd
    assert SECRET not in cmd


def test_openai_alias_passthrough_custom_key_env_positive(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "openai")
    monkeypatch.setenv("VLM_OPENAI_API_KEY_ENV", "MY_COMPAT_KEY")
    monkeypatch.setenv("MY_COMPAT_KEY", SECRET)
    argv = docker_exec_argv("habitat3-sim", "true")
    assert "MY_COMPAT_KEY" in argv
    assert SECRET not in argv


def test_openai_compat_omits_key_when_backend_local_negative(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "local")
    monkeypatch.setenv("OPENROUTER_API_KEY", SECRET)
    argv = docker_exec_argv("habitat3-sim", "true")
    assert "OPENROUTER_API_KEY" not in argv
    assert SECRET not in argv
    assert openai_compat_key_passthrough() is False


def test_gemini_passthrough_unchanged_when_openai_key_also_set_positive(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini")
    monkeypatch.setenv("GEMINI_API_KEY", "gemini-secret")
    monkeypatch.setenv("OPENROUTER_API_KEY", SECRET)
    argv = docker_exec_argv("habitat3-sim", "true")
    assert argv[:4] == ["docker", "exec", "-e", "GEMINI_API_KEY"]
    assert "OPENROUTER_API_KEY" not in argv
    assert SECRET not in argv
    assert "gemini-secret" not in argv


def test_random_frontier_profile_positive():
    assert normalize_brain_id("random_frontier") == "random_frontier"
    profile = resolve_algorithm_profile({"id": "random_frontier", "brain": "random_frontier"})
    assert profile.brain_id == "random_frontier"


def test_unknown_brain_still_rejected_negative():
    with pytest.raises(KeyError, match="Unknown brain"):
        normalize_brain_id("not_a_brain")


def test_blacklist_yaml_overlay_emits_only_when_set_positive():
    default = resolve_algorithm_profile({"id": "vlm_aitha_norad", "brain": "vlm_frontier_choice_norad"})
    default_yaml = antistuck_params_yaml(default)
    assert "choice_blacklist_radius_m" not in default_yaml
    assert "choice_max_frontiers" not in default_yaml
    cell = resolve_algorithm_profile(
        {
            "id": "vlm_aitha_norad_noblacklist",
            "brain": "vlm_frontier_choice_norad",
            "choice_blacklist_radius_m": 0,
        }
    )
    assert cell.choice_blacklist_radius_m == 0.0
    text = antistuck_params_yaml(cell)
    assert "    choice_blacklist_radius_m: 0.0\n" in text


def test_default_params_yaml_unchanged_without_choice_keys_negative():
    profile = resolve_algorithm_profile({"id": "greedy_nearest", "brain": "greedy_nearest"})
    text = antistuck_params_yaml(profile)
    assert "choice_blacklist_radius_m" not in text
    assert profile.choice_blacklist_radius_m is None
