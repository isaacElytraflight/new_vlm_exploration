"""OpenAI-compatible backend tests with mocked HTTP. No network."""

from __future__ import annotations

import io
from unittest.mock import MagicMock

import pytest
import requests

from explorer_mission.vlm.backends import get_backend
from explorer_mission.vlm.backends.openai_compat import (
    OpenAICompatBackend,
    OpenAICompatBackendError,
)

try:
    from PIL import Image
    from sensor_msgs.msg import CompressedImage

    HAS_PIL = True
except ImportError:
    HAS_PIL = False
    CompressedImage = None  # type: ignore[misc,assignment]


FAKE_KEY = "test-openai-compat-key-not-real"


def _jpeg_msg():
    if not HAS_PIL:
        pytest.skip("Pillow required for image fixture")
    buf = io.BytesIO()
    Image.new("RGB", (64, 48), color=(10, 20, 30)).save(buf, format="JPEG")
    msg = CompressedImage()
    msg.format = "jpeg"
    msg.data = list(buf.getvalue())
    return msg


def _ok_response(text="2", usage=None, cost=None, top_cost=None):
    response = MagicMock()
    response.status_code = 200
    response.ok = True
    payload = {
        "choices": [{"message": {"content": text}}],
        "usage": usage
        or {"prompt_tokens": 11, "completion_tokens": 3, "thinking_tokens": 4},
    }
    if cost is not None:
        payload["usage"]["cost"] = cost
    if top_cost is not None:
        payload["cost"] = top_cost
    response.json.return_value = payload
    response.text = text
    return response


def _backend(monkeypatch, session, **kwargs):
    monkeypatch.setenv("OPENROUTER_API_KEY", FAKE_KEY)
    monkeypatch.setenv("VLM_OPENAI_MODEL", "openai/gpt-test")
    monkeypatch.setenv("VLM_OPENAI_BASE_URL", "https://example.test/api/v1")
    monkeypatch.setenv("VLM_OPENAI_MAX_TRIES", "3")
    monkeypatch.setenv("VLM_OPENAI_BACKOFF_S", "0")
    return OpenAICompatBackend(session=session, sleep=lambda _s: None, **kwargs)


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


def test_query_chat_posts_to_chat_completions_positive(monkeypatch):
    session = MagicMock()
    session.post.return_value = _ok_response("1")
    backend = _backend(monkeypatch, session)
    text = backend.query_chat([], "pick one", images_b64=["aaa"])
    assert text == "1"
    args, kwargs = session.post.call_args
    assert args[0] == "https://example.test/api/v1/chat/completions"
    headers = kwargs["headers"]
    assert "Authorization" in headers
    assert headers["Authorization"] == f"Bearer {FAKE_KEY}"
    assert kwargs["json"]["model"] == "openai/gpt-test"


def test_query_chat_history_then_current_images_positive(monkeypatch):
    session = MagicMock()
    session.post.return_value = _ok_response("2")
    backend = _backend(monkeypatch, session)
    history = [
        {"role": "user", "content": "earlier", "images": ["histimg"]},
        {"role": "assistant", "content": "1"},
    ]
    backend.query_chat(history, "now", images_b64=["curimg"])
    messages = session.post.call_args.kwargs["json"]["messages"]
    assert messages[0]["role"] == "user"
    assert messages[0]["content"][0]["text"] == "earlier"
    assert messages[0]["content"][1]["image_url"]["url"].endswith("histimg")
    assert messages[1] == {"role": "assistant", "content": "1"}
    assert messages[2]["role"] == "user"
    assert messages[2]["content"][0]["text"] == "now"
    assert messages[2]["content"][1]["type"] == "image_url"
    assert "curimg" in messages[2]["content"][1]["image_url"]["url"]


@pytest.mark.skipif(not HAS_PIL, reason="Pillow required")
def test_query_includes_image_labels_positive(monkeypatch):
    session = MagicMock()
    session.post.return_value = _ok_response("1")
    backend = _backend(monkeypatch, session)
    backend.query("Choose", [("Image 1: map.", _jpeg_msg())])
    content = session.post.call_args.kwargs["json"]["messages"][0]["content"]
    assert "Image 1: map." in content[0]["text"]
    assert content[1]["type"] == "image_url"


def test_usage_cost_latency_captured_positive(monkeypatch):
    session = MagicMock()
    session.post.return_value = _ok_response("1", cost=0.012)
    backend = _backend(monkeypatch, session)
    backend.query_chat([], "x", images_b64=[])
    assert backend.last_usage["input_tokens"] == 11
    assert backend.last_usage["output_tokens"] == 3
    assert backend.last_usage["thinking_tokens"] == 4
    assert backend.last_cost == pytest.approx(0.012)
    assert backend.last_prompt_tokens == 11
    assert backend.last_latency_s is not None
    assert backend.last_retries == 0


def test_retries_on_429_then_success_positive(monkeypatch):
    session = MagicMock()
    fail = MagicMock()
    fail.status_code = 429
    fail.text = "rate limited"
    session.post.side_effect = [fail, _ok_response("3")]
    backend = _backend(monkeypatch, session)
    assert backend.query_chat([], "x", images_b64=[]) == "3"
    assert backend.last_retries == 1
    assert session.post.call_count == 2


def test_no_retry_on_401_negative(monkeypatch):
    session = MagicMock()
    fail = MagicMock()
    fail.status_code = 401
    fail.text = f"unauthorized key={FAKE_KEY}"
    session.post.return_value = fail
    backend = _backend(monkeypatch, session)
    with pytest.raises(OpenAICompatBackendError, match="OpenAI-compat call failed"):
        backend.query_chat([], "x", images_b64=[])
    assert session.post.call_count == 1


def test_error_strings_redact_key_and_bearer_negative(monkeypatch):
    session = MagicMock()
    fail = MagicMock()
    fail.status_code = 400
    fail.text = f"bad Authorization: Bearer {FAKE_KEY} sk-abc123XYZ"
    session.post.return_value = fail
    backend = _backend(monkeypatch, session)
    with pytest.raises(OpenAICompatBackendError) as err:
        backend.query_chat([], "x", images_b64=[])
    text = str(err.value)
    assert FAKE_KEY not in text
    assert "sk-abc123XYZ" not in text
    assert "Bearer test-openai" not in text


def test_validate_missing_key_negative(monkeypatch):
    monkeypatch.delenv("OPENROUTER_API_KEY", raising=False)
    monkeypatch.setenv("VLM_OPENAI_MODEL", "openai/gpt-test")
    with pytest.raises(OpenAICompatBackendError, match="OPENROUTER_API_KEY"):
        OpenAICompatBackend().validate()


def test_validate_missing_model_negative(monkeypatch):
    monkeypatch.setenv("OPENROUTER_API_KEY", FAKE_KEY)
    monkeypatch.delenv("VLM_OPENAI_MODEL", raising=False)
    with pytest.raises(OpenAICompatBackendError, match="VLM_OPENAI_MODEL"):
        OpenAICompatBackend().validate()


def test_validate_does_not_call_network_positive(monkeypatch):
    monkeypatch.setenv("OPENROUTER_API_KEY", FAKE_KEY)
    monkeypatch.setenv("VLM_OPENAI_MODEL", "openai/gpt-test")
    session = MagicMock()
    OpenAICompatBackend(session=session).validate()
    session.post.assert_not_called()


def test_get_backend_selects_openai_compat_aliases_positive(monkeypatch):
    monkeypatch.setenv("VLM_OPENAI_MODEL", "openai/gpt-test")
    for name in ("openai_compat", "openrouter", "openai"):
        monkeypatch.setenv("VLM_BACKEND", name)
        backend = get_backend()
        assert isinstance(backend, OpenAICompatBackend)
        assert backend.name == "openai_compat"


def test_empty_answer_is_failure_negative(monkeypatch):
    session = MagicMock()
    session.post.return_value = _ok_response("   ")
    backend = _backend(monkeypatch, session)
    with pytest.raises(OpenAICompatBackendError):
        backend.query_chat([], "x", images_b64=[])


def test_timeout_is_retried_positive(monkeypatch):
    session = MagicMock()
    session.post.side_effect = [requests.Timeout("slow"), _ok_response("1")]
    backend = _backend(monkeypatch, session)
    assert backend.query_chat([], "x", images_b64=[]) == "1"
    assert session.post.call_count == 2


def test_num_predict_does_not_set_max_tokens_positive(monkeypatch):
    monkeypatch.delenv("VLM_OPENAI_MAX_TOKENS", raising=False)
    session = MagicMock()
    session.post.return_value = _ok_response("1")
    backend = _backend(monkeypatch, session)
    backend.query_chat([], "x", images_b64=[], num_predict=24)
    body = session.post.call_args.kwargs["json"]
    assert "max_tokens" not in body


def test_vlm_openai_max_tokens_sets_max_tokens_positive(monkeypatch):
    monkeypatch.setenv("VLM_OPENAI_MAX_TOKENS", "512")
    session = MagicMock()
    session.post.return_value = _ok_response("1")
    backend = _backend(monkeypatch, session)
    backend.query_chat([], "x", images_b64=[], num_predict=24)
    body = session.post.call_args.kwargs["json"]
    assert body["max_tokens"] == 512


def _error_response(code, message, text=None):
    response = MagicMock()
    response.status_code = 200
    response.ok = True
    payload = {"error": {"code": code, "message": message}}
    if text is not None:
        payload["choices"] = [{"message": {"content": text}}]
    response.json.return_value = payload
    response.text = message
    return response


def test_http_200_error_object_is_failure_negative(monkeypatch):
    session = MagicMock()
    session.post.return_value = _error_response(401, f"unauthorized key={FAKE_KEY}")
    backend = _backend(monkeypatch, session)
    with pytest.raises(OpenAICompatBackendError, match="OpenAI-compat call failed") as err:
        backend.query_chat([], "x", images_b64=[])
    assert session.post.call_count == 1
    assert FAKE_KEY not in str(err.value)


def test_http_200_retryable_error_is_retried_positive(monkeypatch):
    session = MagicMock()
    session.post.side_effect = [
        _error_response(429, "rate limited", text="9"),
        _ok_response("2"),
    ]
    backend = _backend(monkeypatch, session)
    assert backend.query_chat([], "x", images_b64=[]) == "2"
    assert session.post.call_count == 2
    assert backend.last_retries == 1
