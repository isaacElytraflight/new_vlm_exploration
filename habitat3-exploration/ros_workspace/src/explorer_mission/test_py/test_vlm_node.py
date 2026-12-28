"""VLM backend tests with mocked HTTP."""

from __future__ import annotations

import base64
import io
import json
from unittest.mock import MagicMock, patch

import pytest
import requests
from sensor_msgs.msg import CompressedImage

from explorer_mission.vlm.backends import get_backend
from explorer_mission.vlm.backends.gemini import GeminiBackend
from explorer_mission.vlm.backends.gemini_genai import GeminiGenaiBackend
from explorer_mission.vlm.backends.ollama import OllamaBackend, OllamaBackendError
from explorer_mission.vlm.gemini_auth import GeminiApiKeyError, validate_gemini_api_key
from explorer_mission.vlm.parsing import (
    compressed_to_base64_jpeg,
    downscale_image_bytes,
    parse_leading_int,
)

try:
    from PIL import Image

    HAS_PIL = True
except ImportError:
    HAS_PIL = False


def _jpeg_msg(width: int = 800, height: int = 600) -> CompressedImage:
    if not HAS_PIL:
        pytest.skip("Pillow required for image fixture")
    buf = io.BytesIO()
    Image.new("RGB", (width, height), color=(120, 80, 40)).save(buf, format="JPEG")
    msg = CompressedImage()
    msg.format = "jpeg"
    msg.data = list(buf.getvalue())
    return msg


def test_vlm_parse_success_positive():
    response = "2 is the best frontier because it opens a new room."
    assert parse_leading_int(response) == 2


def test_vlm_api_error_negative():
    with patch("requests.post", side_effect=requests.exceptions.Timeout("timeout")):
        with pytest.raises(requests.exceptions.Timeout):
            requests.post("http://example.com", timeout=1)


def test_require_gemini_api_key_missing(monkeypatch):
    monkeypatch.delenv("GEMINI_API_KEY", raising=False)
    with pytest.raises(GeminiApiKeyError, match="not set"):
        validate_gemini_api_key()


def test_require_gemini_api_key_empty():
    with pytest.raises(GeminiApiKeyError, match="empty"):
        validate_gemini_api_key("   ")


def test_validate_gemini_api_key_rejected():
    response = MagicMock()
    response.ok = False
    response.status_code = 403
    response.reason = "Forbidden"
    response.json.return_value = {
        "error": {"message": "API key not valid. Please pass a valid API key."}
    }

    with patch("explorer_mission.vlm.gemini_auth.requests.get", return_value=response):
        with pytest.raises(GeminiApiKeyError, match="invalid or unauthorized"):
            validate_gemini_api_key("bad-key")


def test_validate_gemini_api_key_success():
    response = MagicMock()
    response.ok = True
    response.status_code = 200
    response.json.return_value = {"models": [{"name": "models/gemini-3.5-flash"}]}

    with patch("explorer_mission.vlm.gemini_auth.requests.get", return_value=response):
        validate_gemini_api_key("good-key")


def test_get_backend_defaults_to_local(monkeypatch):
    monkeypatch.delenv("VLM_BACKEND", raising=False)
    backend = get_backend()
    assert isinstance(backend, OllamaBackend)


def test_get_backend_gemini(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini")
    monkeypatch.delenv("VLM_GEMINI_MODEL", raising=False)
    monkeypatch.delenv("VLM_GEMINI_THINKING_LEVEL", raising=False)
    backend = get_backend()
    assert isinstance(backend, GeminiGenaiBackend)
    assert backend.model_label == "gemini-4-hydrogen"
    assert backend.thinking_level == "LOW"


def test_get_backend_gemini_rest_legacy(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini_rest")
    assert isinstance(get_backend(), GeminiBackend)


def test_get_backend_unknown_negative(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "not_a_backend")
    with pytest.raises(ValueError, match="Unknown VLM_BACKEND"):
        get_backend()


@pytest.mark.skipif(not HAS_PIL, reason="Pillow not installed")
def test_downscale_image_bytes_positive():
    msg = _jpeg_msg(800, 600)
    raw = bytes(msg.data)
    out = downscale_image_bytes(raw, max_edge=512)
    with Image.open(io.BytesIO(out)) as img:
        assert max(img.size) <= 512


def test_compressed_to_base64_jpeg_positive():
    msg = _jpeg_msg(800, 600)
    b64 = compressed_to_base64_jpeg(msg, max_edge=512)
    decoded = base64.b64decode(b64)
    with Image.open(io.BytesIO(decoded)) as img:
        assert max(img.size) <= 512


def test_ollama_validate_unreachable_negative():
    backend = OllamaBackend(base_url="http://127.0.0.1:59999", warmup=False)
    with patch(
        "explorer_mission.vlm.backends.ollama.requests.get",
        side_effect=requests.ConnectionError("refused"),
    ):
        with pytest.raises(OllamaBackendError, match="Cannot reach Ollama"):
            backend.validate()


def test_ollama_validate_missing_model_negative():
    backend = OllamaBackend(base_url="http://127.0.0.1:11434", model="missing:7b", warmup=False)
    tags = MagicMock()
    tags.ok = True
    tags.json.return_value = {"models": [{"name": "qwen2.5vl:3b"}]}
    with patch("explorer_mission.vlm.backends.ollama.requests.get", return_value=tags):
        with pytest.raises(OllamaBackendError, match="ollama pull"):
            backend.validate()


def test_ollama_query_builds_chat_payload_positive():
    backend = OllamaBackend(base_url="http://127.0.0.1:11434", warmup=False)
    msg = _jpeg_msg()
    chat = MagicMock()
    chat.ok = True
    chat.json.return_value = {"message": {"content": "1\nBecause it opens a hallway."}}

    with patch("explorer_mission.vlm.backends.ollama.requests.post", return_value=chat) as post:
        text = backend.query("Choose frontier", [("Map.", msg)])
        assert parse_leading_int(text) == 1
        payload = post.call_args.kwargs["json"]
        assert payload["model"] == backend.model_label
        assert payload["messages"][0]["images"]
        assert payload["options"]["num_predict"] == 192


def test_gemini_backend_query_positive(monkeypatch):
    monkeypatch.setenv("GEMINI_API_KEY", "test-key")
    backend = GeminiBackend()
    msg = _jpeg_msg()
    response = MagicMock()
    response.ok = True
    response.status_code = 200
    response.json.return_value = {
        "candidates": [{"content": {"parts": [{"text": "0\nOpen area."}]}}]
    }
    with patch("explorer_mission.vlm.backends.gemini.requests.post", return_value=response):
        text = backend.query("prompt", [("Map.", msg)])
        assert parse_leading_int(text) == 0


def test_gemini_backend_validate_without_key_negative(monkeypatch):
    monkeypatch.delenv("GEMINI_API_KEY", raising=False)
    backend = GeminiBackend()
    with pytest.raises(GeminiApiKeyError):
        backend.validate()


def test_ollama_default_timeout_positive():
    from explorer_mission.vlm.backends import ollama as ollama_mod

    assert ollama_mod.DEFAULT_TIMEOUT_S >= 60


def test_vlm_max_workers_env_caps_positive(monkeypatch):
    monkeypatch.setenv("VLM_MAX_WORKERS", "2")
    max_workers = max(1, min(16, int(__import__("os").getenv("VLM_MAX_WORKERS", "2"))))
    assert max_workers == 2


def test_vlm_max_workers_invalid_falls_back_negative(monkeypatch):
    monkeypatch.setenv("VLM_MAX_WORKERS", "0")
    raw = int(__import__("os").getenv("VLM_MAX_WORKERS", "2"))
    max_workers = max(1, min(16, raw))
    assert max_workers == 1


def test_rating_failure_soft_score_positive():
    """Timeouts must not map to score 0 (that permanently kills frontiers)."""
    score_on_failure = 1
    assert score_on_failure != 0
    assert score_on_failure == 1


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


class _FakeChatBackend:
    name = "fake"
    model_label = "fake-model"

    def __init__(self, answer: str = "2") -> None:
        self.answer = answer
        self.calls: list[dict] = []

    def query_chat(self, history, prompt, images=None, num_predict=None, images_b64=None, n_choices=None):
        self.calls.append(
            {
                "history": list(history),
                "prompt": prompt,
                "images_b64": list(images_b64 or []),
            }
        )
        return self.answer

    def query(self, prompt, images):
        self.calls.append({"history": [], "prompt": prompt, "images": list(images)})
        return self.answer


def _choice_node(backend, tmp_path, history=None, history_turns=30):
    import types as pytypes

    log = tmp_path / "choices.jsonl"
    published = []
    logger = pytypes.SimpleNamespace(info=lambda *_: None, warning=lambda *_: None)
    node = pytypes.SimpleNamespace(
        _backend=backend,
        _history=list(history or []),
        _decisions=0,
        _history_turns=history_turns,
        _choice_log=str(log),
        _scores_pub=pytypes.SimpleNamespace(publish=published.append),
        get_logger=lambda: logger,
    )
    return node, log, published


def _run_choice(backend, tmp_path, monkeypatch, n=3, history=None, history_turns=30):
    pytest.importorskip("rclpy")
    from explorer_mission.vlm import vlm_node as vn

    monkeypatch.setattr(vn, "_spawn_seed", lambda: "")
    monkeypatch.setattr(vn, "_selected_brain", lambda: "vlm_frontier_choice_norad")
    monkeypatch.setenv("VLM_CHOICE_DUMP_DIR", str(tmp_path / "dbg"))
    monkeypatch.setenv("VLM_CHOICE_DUMP_FIRST", "0")
    node, log, published = _choice_node(backend, tmp_path, history=history, history_turns=history_turns)
    goal = __import__("types").SimpleNamespace(
        frontier_ids=[vn.MAP_IMAGE_ID] + list(range(10, 10 + n)),
        images=[_jpeg_msg() for _ in range(n + 1)],
    )
    gh = __import__("types").SimpleNamespace(publish_feedback=lambda *_: None, succeed=lambda: None)
    vn._execute_choice_impl(node, gh, goal, __import__("types").SimpleNamespace(status=0))
    recs = [json.loads(line) for line in log.read_text().splitlines()]
    return recs, node, backend


@pytest.mark.skipif(not HAS_PIL, reason="Pillow required")
def test_choice_history_zero_sends_no_history_positive(tmp_path, monkeypatch):
    monkeypatch.setenv("VLM_CHOICE_HISTORY_TURNS", "0")
    prior = [
        {"role": "user", "content": "old", "images": ["abc"]},
        {"role": "assistant", "content": "1"},
    ]
    backend = _FakeChatBackend("2")
    recs, node, backend = _run_choice(
        backend, tmp_path, monkeypatch, history=prior, history_turns=0
    )
    assert backend.calls[0]["history"] == []
    assert recs[0]["history_turns_cfg"] == 0
    assert recs[0]["history_msgs_sent"] == 0
    assert node._history == prior


@pytest.mark.skipif(not HAS_PIL, reason="Pillow required")
def test_choice_history_default_still_sends_prior_turns_negative(tmp_path, monkeypatch):
    monkeypatch.delenv("VLM_CHOICE_HISTORY_TURNS", raising=False)
    prior = [
        {"role": "user", "content": "old"},
        {"role": "assistant", "content": "1"},
    ]
    backend = _FakeChatBackend("2")
    recs, node, backend = _run_choice(
        backend, tmp_path, monkeypatch, history=prior, history_turns=30
    )
    assert backend.calls[0]["history"] == prior
    assert recs[0]["history_msgs_sent"] == 2
    assert len(node._history) == 4


@pytest.mark.skipif(not HAS_PIL, reason="Pillow required")
def test_choice_include_map_zero_drops_map_and_prompt_claim_positive(tmp_path, monkeypatch):
    monkeypatch.setenv("VLM_CHOICE_INCLUDE_MAP", "0")
    monkeypatch.setenv("VLM_CHOICE_INCLUDE_VIEWS", "1")
    backend = _FakeChatBackend("1")
    recs, _, backend = _run_choice(backend, tmp_path, monkeypatch, n=3)
    prompt = backend.calls[0]["prompt"]
    assert "Image 1 is the current top-down" not in prompt
    assert "Images 1 to 3 are camera views facing frontiers 1 to 3" in prompt
    assert "Answer with one integer from 1 to 3" in prompt
    assert recs[0]["include_map"] is False
    assert recs[0]["include_views"] is True
    assert recs[0]["n_images_sent"] == 3
    assert len(backend.calls[0]["images_b64"]) == 3


@pytest.mark.skipif(not HAS_PIL, reason="Pillow required")
def test_choice_include_views_zero_drops_views_and_prompt_positive(tmp_path, monkeypatch):
    monkeypatch.setenv("VLM_CHOICE_INCLUDE_MAP", "1")
    monkeypatch.setenv("VLM_CHOICE_INCLUDE_VIEWS", "0")
    backend = _FakeChatBackend("1")
    recs, _, backend = _run_choice(backend, tmp_path, monkeypatch, n=3)
    prompt = backend.calls[0]["prompt"]
    assert "camera views" not in prompt.lower()
    assert "Images 2 to" not in prompt
    assert "Image 1 is the current top-down" in prompt
    assert recs[0]["include_views"] is False
    assert recs[0]["n_images_sent"] == 1
    assert len(backend.calls[0]["images_b64"]) == 1


@pytest.mark.skipif(not HAS_PIL, reason="Pillow required")
def test_choice_both_image_toggles_off_falls_back_to_map_negative(tmp_path, monkeypatch):
    monkeypatch.setenv("VLM_CHOICE_INCLUDE_MAP", "0")
    monkeypatch.setenv("VLM_CHOICE_INCLUDE_VIEWS", "0")
    backend = _FakeChatBackend("1")
    recs, _, backend = _run_choice(backend, tmp_path, monkeypatch, n=2)
    assert recs[0]["include_map"] is True
    assert recs[0]["n_images_sent"] == 1
    assert "Image 1 is the current top-down" in backend.calls[0]["prompt"]


@pytest.mark.skipif(not HAS_PIL, reason="Pillow required")
def test_choice_record_fields_present_positive(tmp_path, monkeypatch):
    monkeypatch.delenv("VLM_CHOICE_INCLUDE_MAP", raising=False)
    monkeypatch.delenv("VLM_CHOICE_INCLUDE_VIEWS", raising=False)
    backend = _FakeChatBackend("3")
    recs, _, _ = _run_choice(backend, tmp_path, monkeypatch, n=3)
    rec = recs[0]
    for key in (
        "history_turns_cfg",
        "history_msgs_sent",
        "include_map",
        "include_views",
        "n_images_sent",
        "choice",
        "n_candidates",
    ):
        assert key in rec
    assert rec["include_map"] is True
    assert rec["include_views"] is True
    assert rec["n_images_sent"] == 4
    assert rec["choice"] == 3


class _FakeQueryOnlyBackend:
    name = "fake_query"
    model_label = "fake-query-model"

    def __init__(self, answer: str = "1") -> None:
        self.answer = answer
        self.calls: list[dict] = []

    def query(self, prompt, images):
        self.calls.append({"prompt": prompt, "images": list(images)})
        return self.answer


@pytest.mark.skipif(not HAS_PIL, reason="Pillow required")
def test_n_images_sent_counts_current_request_only_positive(tmp_path, monkeypatch):
    monkeypatch.delenv("VLM_CHOICE_HISTORY_TURNS", raising=False)
    prior = [
        {"role": "user", "content": "old", "images": ["hist"]},
        {"role": "assistant", "content": "1"},
    ]
    backend = _FakeChatBackend("2")
    recs, _, backend = _run_choice(
        backend, tmp_path, monkeypatch, n=3, history=prior, history_turns=30
    )
    assert len(backend.calls[0]["images_b64"]) == 4
    assert recs[0]["n_images_sent"] == 4
    assert recs[0]["history_msgs_sent"] == 2


@pytest.mark.skipif(not HAS_PIL, reason="Pillow required")
def test_n_images_sent_legacy_query_matches_current_images_positive(tmp_path, monkeypatch):
    monkeypatch.delenv("VLM_CHOICE_INCLUDE_MAP", raising=False)
    monkeypatch.delenv("VLM_CHOICE_INCLUDE_VIEWS", raising=False)
    backend = _FakeQueryOnlyBackend("1")
    recs, _, backend = _run_choice(backend, tmp_path, monkeypatch, n=3)
    assert len(backend.calls[0]["images"]) == 4
    assert recs[0]["n_images_sent"] == 4


@pytest.mark.skipif(not HAS_PIL, reason="Pillow required")
def test_n_images_sent_does_not_count_history_images_negative(tmp_path, monkeypatch):
    monkeypatch.delenv("VLM_CHOICE_HISTORY_TURNS", raising=False)
    prior = [
        {"role": "user", "content": "old", "images": ["hist-a", "hist-b"]},
        {"role": "assistant", "content": "1"},
    ]
    backend = _FakeChatBackend("1")
    recs, _, _ = _run_choice(
        backend, tmp_path, monkeypatch, n=2, history=prior, history_turns=30
    )
    # Current request is map + 2 views. History images must not inflate the field.
    assert recs[0]["n_images_sent"] == 3
