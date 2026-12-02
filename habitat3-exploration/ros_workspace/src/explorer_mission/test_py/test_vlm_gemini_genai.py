"""Gemini (google-genai) backend + choice-logging tests with a mocked client.

Run with the SDK dir first on the path (typing_extensions must come from it):
  PYTHONPATH=/opt/vlm_genai_libs:$PYTHONPATH pytest test_py/test_vlm_gemini_genai.py
Without it the tests skip.
"""

from __future__ import annotations

import base64
import io
import json
import types as pytypes

import pytest

from explorer_mission.vlm.backends.gemini_genai import GeminiBackendError, GeminiGenaiBackend

try:
    from PIL import Image
except ImportError:  # pragma: no cover
    Image = None

try:
    GeminiGenaiBackend._sdk()
    from google.genai import errors as genai_errors
    HAS_SDK = True
except Exception:  # noqa: BLE001
    HAS_SDK = False

pytestmark = pytest.mark.skipif(not HAS_SDK, reason="google-genai not installed")

SECRET = "FAKE-KEY-for-tests-0000"


class FakeResp:
    def __init__(self, text='{"choice": 2}', pt=1500, ct=4, tt=60):
        self.text = text
        self.candidates = [pytypes.SimpleNamespace(finish_reason="STOP")]
        self.usage_metadata = pytypes.SimpleNamespace(
            prompt_token_count=pt, candidates_token_count=ct,
            thoughts_token_count=tt, total_token_count=pt + ct + tt)


class FakeClient:
    def __init__(self, script):
        self.script = list(script)
        self.calls = []
        self.models = pytypes.SimpleNamespace(generate_content=self._gen)

    def _gen(self, model, contents, config):
        self.calls.append({"model": model, "contents": contents, "config": config})
        item = self.script.pop(0)
        if isinstance(item, BaseException):
            raise item
        return item


def api_err(code, msg="boom"):
    cls = genai_errors.ClientError if code < 500 else genai_errors.ServerError
    return cls(code, {"error": {"code": code, "message": msg, "status": "X"}}, None)


class ReadTimeout(Exception):
    pass


@pytest.fixture(autouse=True)
def _env(monkeypatch):
    for k in ("VLM_GEMINI_MODEL", "VLM_GEMINI_THINKING_LEVEL", "VLM_GEMINI_MAX_TRIES",
              "VLM_GEMINI_STRUCTURED", "VLM_GEMINI_MAX_OUTPUT_TOKENS"):
        monkeypatch.delenv(k, raising=False)
    monkeypatch.setenv("GEMINI_API_KEY", SECRET)


def make(script, **kw):
    sleeps = []
    client = FakeClient(script)
    b = GeminiGenaiBackend(client=client, sleep=sleeps.append, rng=lambda: 0.0, **kw)
    return b, client, sleeps


B64 = base64.b64encode(b"\xff\xd8fakejpeg").decode()
PROMPT = "Decision point 3. ... Answer with one integer from 1 to 4."
HIST = [
    {"role": "user", "content": "Decision point 1: 3 candidate frontiers (map shown;", "images": [B64]},
    {"role": "assistant", "content": "2"},
]


def test_defaults_and_config():
    b, client, _ = make([FakeResp()])
    assert b.model_label == "gemini-4-hydrogen" and b.thinking_level == "LOW"
    raw = b.query_chat(HIST, PROMPT, images_b64=[B64, B64, B64])
    assert json.loads(raw) == {"choice": 2}
    call = client.calls[0]
    cfg = call["config"]
    assert call["model"] == "gemini-4-hydrogen"
    assert str(cfg.thinking_config.thinking_level.value) == "LOW"
    assert cfg.response_mime_type == "application/json"
    assert cfg.response_json_schema["properties"]["choice"]["enum"] == [1, 2, 3, 4]
    assert cfg.temperature is None and cfg.top_p is None and cfg.top_k is None
    roles = [c.role for c in call["contents"]]
    assert roles == ["user", "model", "user"]
    first = call["contents"][0].parts
    assert first[0].inline_data.mime_type == "image/jpeg" and first[-1].text.startswith("Decision point 1")
    last = call["contents"][-1].parts
    assert [bool(p.inline_data) for p in last] == [True, True, True, False] and last[-1].text == PROMPT


def test_usage_and_zero_retries():
    b, _, sleeps = make([FakeResp(pt=1000, ct=3, tt=40)])
    b.query_chat([], PROMPT, images_b64=[B64])
    assert b.last_usage == {"input_tokens": 1000, "output_tokens": 3, "thinking_tokens": 40, "total_tokens": 1043}
    assert b.last_retries == 0 and sleeps == [] and b.last_prompt_tokens == 1000


def test_retry_429_then_success_with_backoff():
    b, client, sleeps = make([api_err(429), api_err(503), FakeResp()])
    assert json.loads(b.query_chat([], PROMPT, images_b64=[B64])) == {"choice": 2}
    assert len(client.calls) == 3 and b.last_retries == 2
    assert sleeps == [2.0, 4.0]


def test_exhausted_after_four_tries_raises_scrubbed():
    b, client, sleeps = make([api_err(503, f"overloaded key={SECRET}")] * 4)
    with pytest.raises(GeminiBackendError) as ei:
        b.query_chat([], PROMPT, images_b64=[B64])
    assert len(client.calls) == 4 and b.last_retries == 3 and sleeps == [2.0, 4.0, 8.0]
    assert "after 4 tries" in str(ei.value) and SECRET not in str(ei.value)


def test_non_retryable_400_fails_immediately():
    b, client, sleeps = make([api_err(400, "bad thinking level")])
    with pytest.raises(GeminiBackendError, match="after 1 tries"):
        b.query_chat([], PROMPT, images_b64=[B64])
    assert len(client.calls) == 1 and sleeps == []


def test_timeout_and_empty_are_retried():
    b, client, _ = make([ReadTimeout("read timed out"), FakeResp(text=""), FakeResp()])
    b.query_chat([], PROMPT, images_b64=[B64])
    assert len(client.calls) == 3 and b.last_retries == 2


def test_bad_thinking_level_rejected():
    with pytest.raises(ValueError, match="MINIMAL"):
        GeminiGenaiBackend(thinking_level="minimal", client=FakeClient([]))


def test_thinking_level_env_and_unstructured(monkeypatch):
    monkeypatch.setenv("VLM_GEMINI_THINKING_LEVEL", "medium")
    monkeypatch.setenv("VLM_GEMINI_STRUCTURED", "0")
    b, client, _ = make([FakeResp(text="3")])
    b.query_chat([], PROMPT, images_b64=[B64])
    cfg = client.calls[0]["config"]
    assert str(cfg.thinking_config.thinking_level.value) == "MEDIUM" and cfg.response_json_schema is None


def test_validate_missing_key(monkeypatch):
    monkeypatch.delenv("GEMINI_API_KEY", raising=False)
    with pytest.raises(GeminiBackendError, match="GEMINI_API_KEY"):
        GeminiGenaiBackend().validate()


# ---- end to end through vlm_node's choice path (parsing, fallback, JSONL) ----
def _jpeg_msg():
    from sensor_msgs.msg import CompressedImage
    buf = io.BytesIO()
    Image.new("RGB", (640, 480), (90, 90, 90)).save(buf, format="JPEG")
    m = CompressedImage()
    m.format = "jpeg"
    m.data = list(buf.getvalue())
    return m


def _run_choice(backend, tmp_path, monkeypatch, n=3, decisions=0):
    pytest.importorskip("rclpy")
    from explorer_mission.vlm import vlm_node as vn

    log = tmp_path / "choices.jsonl"
    monkeypatch.setattr(vn, "_spawn_seed", lambda: "")
    monkeypatch.setattr(vn, "_selected_brain", lambda: "gemini")
    monkeypatch.setenv("VLM_CHOICE_DUMP_DIR", str(tmp_path / "dbg"))
    monkeypatch.setenv("VLM_CHOICE_DUMP_FIRST", "1")
    published = []
    node = pytypes.SimpleNamespace(
        _backend=backend, _history=[], _decisions=decisions, _history_turns=30,
        _choice_log=str(log),
        _scores_pub=pytypes.SimpleNamespace(publish=published.append),
        get_logger=lambda: pytypes.SimpleNamespace(info=lambda *_: None),
    )
    goal = pytypes.SimpleNamespace(
        frontier_ids=[vn.MAP_IMAGE_ID] + list(range(10, 10 + n)),
        images=[_jpeg_msg() for _ in range(n + 1)],
    )
    gh = pytypes.SimpleNamespace(publish_feedback=lambda *_: None, succeed=lambda: None)
    vn._execute_choice_impl(node, gh, goal, pytypes.SimpleNamespace(status=0))
    recs = [json.loads(line) for line in log.read_text().splitlines()]
    return recs, node, published


@pytest.mark.skipif(Image is None, reason="Pillow required")
def test_choice_path_logs_tokens_and_parses_json(tmp_path, monkeypatch):
    b, client, _ = make([api_err(429), FakeResp(text='{"choice": 3}', pt=2100, ct=5, tt=70)])
    recs, node, pub = _run_choice(b, tmp_path, monkeypatch)
    r = recs[0]
    assert r["choice"] == 3 and r["chosen_id"] == 12 and r["fallback"] is False and r["error"] == ""
    assert r["model"] == "gemini-4-hydrogen" and r["backend"] == "gemini"
    assert (r["input_tokens"], r["output_tokens"], r["thinking_tokens"], r["retries"]) == (2100, 5, 70, 1)
    assert node._history[-1] == {"role": "assistant", "content": "3"}
    # map + 3 views + prompt text were sent; schema enum matched n=3
    last = client.calls[-1]["contents"][-1].parts
    assert len(last) == 5 and client.calls[-1]["config"].response_json_schema["properties"]["choice"]["enum"] == [1, 2, 3]
    assert list(pub[0].scores) == [1, 1, 5]
    assert (tmp_path / "dbg" / "seedx_d1_map.jpg").exists()


def test_client_disables_sdk_retries(monkeypatch):
    monkeypatch.setenv("VLM_GEMINI_TIMEOUT_S", "12")
    captured = {}
    genai_mod, _types = GeminiGenaiBackend._sdk()

    class _CapturingClient:
        def __init__(self, **kwargs):
            captured.update(kwargs)

    monkeypatch.setattr(genai_mod, "Client", _CapturingClient)
    GeminiGenaiBackend()._get_client()
    options = captured["http_options"]
    assert options.timeout == 12000
    assert options.retry_options.attempts == 1
    assert captured.get("api_key") == SECRET


@pytest.mark.skipif(Image is None, reason="Pillow required")
def test_choice_path_fallback_after_retries_exhausted(tmp_path, monkeypatch):
    b, client, _ = make([api_err(503, f"unavailable key={SECRET}")] * 4)
    recs, node, _ = _run_choice(b, tmp_path, monkeypatch)
    r = recs[0]
    assert r["fallback"] is True and r["choice"] == 1 and r["chosen_id"] == 10
    assert "after 4 tries" in r["error"] and r["error"] and r["retries"] == 3 and r["input_tokens"] == 0
    assert SECRET not in r["error"] and SECRET not in r["raw"]


@pytest.mark.skipif(Image is None, reason="Pillow required")
def test_choice_path_out_of_range_answer_is_fallback(tmp_path, monkeypatch):
    b, _, _ = make([FakeResp(text='{"choice": 9}')])
    recs, _, _ = _run_choice(b, tmp_path, monkeypatch)
    assert recs[0]["fallback"] is True and recs[0]["error"] == ""
