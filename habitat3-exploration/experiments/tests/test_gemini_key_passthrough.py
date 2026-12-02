"""GEMINI_API_KEY reaches docker exec by name only, never in argv or the episode .env."""

from __future__ import annotations

import pytest

from experiments.orchestrator import (
    EPISODE_ENV_PASSTHROUGH,
    build_tmux_episode_start_cmd,
    docker_exec_argv,
    episode_env_lines,
    gemini_key_passthrough,
)

SECRET = "super-secret-value-not-a-real-key"


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


def test_docker_exec_passes_key_name_only_positive(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini")
    monkeypatch.setenv("GEMINI_API_KEY", SECRET)
    argv = docker_exec_argv("habitat3-sim", "true")
    assert argv[:4] == ["docker", "exec", "-e", "GEMINI_API_KEY"]
    assert argv[4:] == ["habitat3-sim", "bash", "-lc", "true"]
    assert SECRET not in argv
    assert "=".join(["GEMINI_API_KEY", SECRET]) not in " ".join(argv)


def test_docker_exec_omits_key_when_backend_is_not_gemini_negative(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "local")
    monkeypatch.setenv("GEMINI_API_KEY", SECRET)
    argv = docker_exec_argv("habitat3-sim", "true")
    assert "-e" not in argv
    assert "GEMINI_API_KEY" not in argv
    assert SECRET not in argv


def test_docker_exec_omits_key_for_legacy_rest_backend_negative(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini_rest")
    monkeypatch.setenv("GEMINI_API_KEY", SECRET)
    argv = docker_exec_argv("habitat3-sim", "echo")
    assert "GEMINI_API_KEY" not in argv
    assert SECRET not in argv


def test_docker_exec_omits_key_when_unset_negative(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini")
    monkeypatch.delenv("GEMINI_API_KEY", raising=False)
    argv = docker_exec_argv("habitat3-sim", "true")
    assert "GEMINI_API_KEY" not in argv
    assert gemini_key_passthrough() is False


def test_docker_exec_omits_key_when_blank_negative(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini")
    monkeypatch.setenv("GEMINI_API_KEY", "   ")
    argv = docker_exec_argv("habitat3-sim", "true")
    assert "GEMINI_API_KEY" not in argv
    assert gemini_key_passthrough() is False


def test_episode_env_includes_gemini_settings_not_the_key_positive(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini")
    monkeypatch.setenv("VLM_GEMINI_MODEL", "gemini-4-hydrogen")
    monkeypatch.setenv("VLM_GEMINI_THINKING_LEVEL", "LOW")
    monkeypatch.setenv("VLM_CHOICE_LOG", "/data/vlm_choices_gemini.jsonl")
    monkeypatch.setenv("GEMINI_API_KEY", SECRET)
    lines = episode_env_lines()
    text = "\n".join(lines)
    assert "VLM_BACKEND=gemini" in lines
    assert "VLM_GEMINI_MODEL=gemini-4-hydrogen" in lines
    assert "VLM_GEMINI_THINKING_LEVEL=LOW" in lines
    assert "VLM_CHOICE_LOG=/data/vlm_choices_gemini.jsonl" in lines
    assert "GEMINI_API_KEY" not in text
    assert SECRET not in text
    assert "GEMINI_API_KEY" not in EPISODE_ENV_PASSTHROUGH
    for name in (
        "VLM_BACKEND",
        "VLM_GEMINI_MODEL",
        "VLM_GEMINI_THINKING_LEVEL",
        "VLM_GEMINI_MAX_OUTPUT_TOKENS",
        "VLM_GEMINI_TIMEOUT_S",
        "VLM_GEMINI_MAX_TRIES",
        "VLM_GEMINI_STRUCTURED",
        "VLM_GEMINI_DECISION_MODEL",
        "VLM_GEMINI_DECISION_TIMEOUT_S",
        "VLM_GEMINI_DECISION_MAX_RETRY_S",
        "VLM_GEMINI_DECISION_BACKOFF_S",
        "VLM_GEMINI_DECISION_MAX_TRIES",
    ):
        assert name in EPISODE_ENV_PASSTHROUGH


def test_docker_exec_passes_key_for_decision_backend_positive(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini_decision")
    monkeypatch.setenv("GEMINI_API_KEY", SECRET)
    argv = docker_exec_argv("habitat3-sim", "true")
    assert argv[:4] == ["docker", "exec", "-e", "GEMINI_API_KEY"]
    assert argv[4:] == ["habitat3-sim", "bash", "-lc", "true"]
    assert SECRET not in argv
    assert "=".join(["GEMINI_API_KEY", SECRET]) not in " ".join(argv)
    assert gemini_key_passthrough() is True


def test_docker_exec_omits_key_for_decision_backend_when_blank_negative(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini_decision")
    monkeypatch.setenv("GEMINI_API_KEY", "   ")
    argv = docker_exec_argv("habitat3-sim", "true")
    assert "GEMINI_API_KEY" not in argv
    assert gemini_key_passthrough() is False


def test_episode_env_includes_decision_settings_not_the_key_positive(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini_decision")
    monkeypatch.setenv("VLM_GEMINI_DECISION_MODEL", "gemini-decision-1")
    monkeypatch.setenv("VLM_GEMINI_DECISION_TIMEOUT_S", "60")
    monkeypatch.setenv("VLM_GEMINI_DECISION_MAX_RETRY_S", "300")
    monkeypatch.setenv("VLM_GEMINI_DECISION_BACKOFF_S", "2")
    monkeypatch.setenv("VLM_GEMINI_DECISION_MAX_TRIES", "0")
    monkeypatch.setenv("VLM_CHOICE_LOG", "/data/vlm_choices_gemini_decision.jsonl")
    monkeypatch.setenv("GEMINI_API_KEY", SECRET)
    lines = episode_env_lines()
    text = "\n".join(lines)
    assert "VLM_BACKEND=gemini_decision" in lines
    assert "VLM_GEMINI_DECISION_MODEL=gemini-decision-1" in lines
    assert "VLM_GEMINI_DECISION_TIMEOUT_S=60" in lines
    assert "VLM_GEMINI_DECISION_MAX_RETRY_S=300" in lines
    assert "VLM_GEMINI_DECISION_BACKOFF_S=2" in lines
    assert "VLM_GEMINI_DECISION_MAX_TRIES=0" in lines
    assert "GEMINI_API_KEY" not in text
    assert SECRET not in text
    assert "GEMINI_API_KEY" not in EPISODE_ENV_PASSTHROUGH


def test_tmux_recreates_server_for_decision_backend_positive(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini_decision")
    monkeypatch.setenv("GEMINI_API_KEY", SECRET)
    cmd = build_tmux_episode_start_cmd("/data/experiments/exp/run/.env")
    assert "tmux kill-server" in cmd
    assert cmd.index("kill-server") < cmd.index("start-server") < cmd.index("new-session")
    assert SECRET not in cmd
    assert "GEMINI_API_KEY" not in cmd


def test_episode_env_skips_unset_gemini_settings_negative(monkeypatch):
    for name in EPISODE_ENV_PASSTHROUGH:
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setenv("GEMINI_API_KEY", SECRET)
    assert episode_env_lines() == []


def test_tmux_recreates_server_when_key_is_passed_positive(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini")
    monkeypatch.setenv("GEMINI_API_KEY", SECRET)
    cmd = build_tmux_episode_start_cmd("/data/experiments/exp/run/.env")
    assert "tmux kill-server" in cmd
    assert cmd.index("kill-server") < cmd.index("start-server") < cmd.index("new-session")
    assert SECRET not in cmd
    assert "GEMINI_API_KEY" not in cmd


def test_tmux_leaves_existing_server_when_key_is_not_passed_negative(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "local")
    monkeypatch.setenv("GEMINI_API_KEY", SECRET)
    cmd = build_tmux_episode_start_cmd("/tmp/.env")
    assert "kill-server" not in cmd
    assert SECRET not in cmd
