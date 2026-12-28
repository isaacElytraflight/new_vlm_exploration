"""Gemini Decision 1 backend tests with a mocked Decisions client.

No API key is required beyond a fake env value, and nothing here calls the network.
Run inside the sim container (system Python, SDK on PYTHONPATH):

  PYTHONPATH=/opt/vlm_genai_libs:$PYTHONPATH python3 -m pytest test_py/test_vlm_gemini_decision.py
"""

from __future__ import annotations

import base64
import io
import json
import re
import types as pytypes

import pytest

from explorer_mission.vlm.backends import get_backend
from explorer_mission.vlm.backends.gemini_decision import (
    QUESTION_ID,
    GeminiDecisionBackend,
)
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
    genai_errors = None

pytestmark = pytest.mark.skipif(not HAS_SDK, reason="google-genai not installed")

SECRET = "FAKE-KEY-for-tests-0000"
B64 = base64.b64encode(b"\xff\xd8fakejpeg").decode()
_FKEY = re.compile(r"\bf\d{2,}\b")


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


class FakeClient:
    def __init__(self, script):
        self.script = list(script)
        self.calls = []
        self.decisions = pytypes.SimpleNamespace(create=self._create)

    def _create(self, **kwargs):
        self.calls.append(kwargs)
        item = self.script.pop(0)
        if isinstance(item, BaseException):
            raise item
        return item


def api_err(code, msg="boom", retry_after=None):
    cls = genai_errors.ClientError if code < 500 else genai_errors.ServerError
    err = cls(code, {"error": {"code": code, "message": msg, "status": "X"}}, None)
    if retry_after is not None:
        err.headers = {"Retry-After": str(retry_after)}
    return err


class ReadTimeout(Exception):
    """Name matches the network-error heuristic (httpx timeouts look like this)."""


class GaosStatus(Exception):
    """Duck-typed _gaos HTTP error: status_code, no google.genai.errors .code."""

    def __init__(self, status_code, msg="down", retry_after=None):
        super().__init__(f"Status {status_code} {msg}")
        self.status_code = status_code
        self.headers = {}
        if retry_after is not None:
            self.headers["Retry-After"] = str(retry_after)


def decision(choice="f02", probs=None, confidence=0.7, tokens=100, block_reason=None):
    if probs is None:
        probs = {choice: 1.0}
    feedback = None
    if block_reason:
        feedback = pytypes.SimpleNamespace(block_reason=block_reason, block_reason_message="blocked")
    return pytypes.SimpleNamespace(
        answers=None if block_reason else {QUESTION_ID: pytypes.SimpleNamespace(
            choice=choice, confidence=confidence, probabilities=probs,
        )},
        usage=pytypes.SimpleNamespace(total_input_tokens=tokens),
        prompt_feedback=feedback,
    )


@pytest.fixture(autouse=True)
def _env(monkeypatch):
    for name in (
        "VLM_GEMINI_DECISION_MODEL",
        "VLM_GEMINI_DECISION_TIMEOUT_S",
        "VLM_GEMINI_DECISION_MAX_RETRY_S",
        "VLM_GEMINI_DECISION_BACKOFF_S",
        "VLM_GEMINI_DECISION_MAX_TRIES",
    ):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setenv("GEMINI_API_KEY", SECRET)


def make(script, rng=None):
    sleeps = []
    state = {"t": 0.0}

    def sleep(delay):
        sleeps.append(delay)
        state["t"] += delay

    client = FakeClient(script)
    backend = GeminiDecisionBackend(
        client=client,
        sleep=sleep,
        rng=(lambda: 0.0) if rng is None else rng,
        clock=lambda: state["t"],
    )
    return backend, client, sleeps


def prompt_for(n: int) -> str:
    return (
        f"Decision point 4. Image 1 is the current top-down 2D occupancy map: white = free, "
        f"black = obstacle, gray = unknown. Purple circles labeled 1 to {n} are the candidate "
        "frontiers. You are an autonomous exploration robot. Your goal is to map the environment "
        "efficiently and completely. Based on the provided map, which labeled frontier "
        "should you explore next to best achieve this goal? Please provide only the "
        f"number of your chosen frontier. Answer with one integer from 1 to {n}."
    )


def stripped(prompt: str) -> str:
    return re.sub(r"\s*Answer with one integer from 1 to \d+\.?\s*$", "", prompt).rstrip()


def test_request_shape_history_labels_and_padding():
    """n=3 criteria are f01..f03; history images precede their text; no f-keys in instructions."""
    prompt = prompt_for(3)
    history = [
        {"role": "user", "content": "Decision point 1: 2 candidate frontiers (map shown;", "images": [B64]},
        {"role": "assistant", "content": "2"},
    ]
    backend, client, _ = make([decision("f02", {"f01": 0.2, "f02": 0.5, "f03": 0.3}, confidence=0.5, tokens=80)])
    assert backend.query_chat(history, prompt, images_b64=[B64, B64, B64, B64]) == "2"
    call = client.calls[0]
    assert call["model"] == "gemini-decision-1"
    assert call["timeout"] == 60.0
    question = call["questions"][QUESTION_ID]
    assert question["type"] == "choice"
    assert list(question["criteria"]) == ["f01", "f02", "f03"]
    assert question["criteria"]["f01"] == (
        "Frontier 1: the purple circle labelled 1 on the map (camera view 1)"
    )
    assert question["criteria"]["f03"].startswith("Frontier 3:")
    instructions = question["instructions"]
    assert instructions == stripped(prompt)
    assert "Answer with one integer" not in instructions
    assert _FKEY.search(instructions) is None
    for key in question["criteria"]:
        assert key not in instructions
    blocks = call["input"]
    assert [b["type"] for b in blocks] == [
        "text", "image", "text", "text",
        "text", "image", "text", "image", "text", "image", "text", "image", "text",
    ]
    texts = [b["text"] for b in blocks if b["type"] == "text"]
    assert texts[0] == "Earlier map:"
    assert texts[1].startswith("Decision point 1")
    assert texts[2] == "Your answer was: 2"
    assert texts[3] == "Image 1 (map):"
    assert texts[4] == "Image 2 (camera view facing frontier 1):"
    assert texts[5] == "Image 3 (camera view facing frontier 2):"
    assert texts[6] == "Image 4 (camera view facing frontier 3):"
    assert texts[7] == instructions
    images = [b for b in blocks if b["type"] == "image"]
    assert all(b["mime_type"] == "image/jpeg" and b["data"] == B64 for b in images)
    assert len(images) == 5  # one history map + current map + 3 views
    assert backend.last_decision["chosen"] == 2
    assert backend.last_decision["probabilities"] == {1: 0.2, 2: 0.5, 3: 0.3}
    assert backend.last_decision["confidence"] == 0.5
    assert backend.last_usage == {"input_tokens": 80, "output_tokens": 0, "thinking_tokens": 0}
    assert backend.last_retries == 0


def prompt_for_map_off(n: int) -> str:
    return (
        f"Decision point 4. Images 1 to {n} are camera views facing frontiers 1 to {n}, "
        f"in order. The frontiers are numbered 1 to {n} in the order of the camera views, "
        "nearest first.\n\n"
        "You are an autonomous exploration robot. Your goal is to map the environment "
        "efficiently and completely. Which labeled frontier should you explore next to "
        f"best achieve this goal? Please provide only the number of your chosen frontier. "
        f"Answer with one integer from 1 to {n}."
    )


def test_map_off_labels_camera_views_not_map_positive():
    """INCLUDE_MAP=0: first image is a camera view, not the occupancy map."""
    prompt = prompt_for_map_off(3)
    backend, client, _ = make([decision("f02", {"f01": 0.2, "f02": 0.5, "f03": 0.3})])
    # vlm_node does not pass n_choices; n is inferred from the prompt.
    assert backend.query_chat([], prompt, images_b64=[B64, B64, B64]) == "2"
    call = client.calls[0]
    texts = [b["text"] for b in call["input"] if b["type"] == "text"]
    assert "Image 1 (map):" not in texts
    assert texts[0] == "Image 1 (camera view facing frontier 1):"
    assert texts[1] == "Image 2 (camera view facing frontier 2):"
    assert texts[2] == "Image 3 (camera view facing frontier 3):"
    instructions = call["questions"][QUESTION_ID]["instructions"]
    assert "top-down" not in instructions.lower()
    assert "on the map" not in instructions.lower()
    for desc in call["questions"][QUESTION_ID]["criteria"].values():
        assert "on the map" not in desc
        assert "camera view" in desc


def test_map_on_labels_stay_byte_identical_negative():
    """Default map-included labeling is unchanged."""
    prompt = prompt_for(2)
    backend, client, _ = make([decision("f01")])
    backend.query_chat([], prompt, images_b64=[B64, B64, B64], n_choices=2)
    texts = [b["text"] for b in client.calls[0]["input"] if b["type"] == "text"]
    assert texts[0] == "Image 1 (map):"
    assert texts[1] == "Image 2 (camera view facing frontier 1):"
    assert texts[2] == "Image 3 (camera view facing frontier 2):"
    assert client.calls[0]["questions"][QUESTION_ID]["criteria"]["f01"] == (
        "Frontier 1: the purple circle labelled 1 on the map (camera view 1)"
    )


def test_criteria_padding_for_12_and_105():
    wide = prompt_for(12)
    backend, client, _ = make([decision("f12", {"f01": 0.1, "f12": 0.9}, tokens=10)])
    assert backend.query_chat([], wide, images_b64=[B64], n_choices=12) == "12"
    criteria = client.calls[0]["questions"][QUESTION_ID]["criteria"]
    assert list(criteria)[0] == "f01" and list(criteria)[-1] == "f12"
    assert len(criteria) == 12
    assert "f001" not in criteria
    assert _FKEY.search(client.calls[0]["questions"][QUESTION_ID]["instructions"]) is None

    backend, client, _ = make([decision("f001", {"f001": 0.8, "f105": 0.2}, tokens=10)])
    assert backend.query_chat([], prompt_for(105), images_b64=[B64], n_choices=105) == "1"
    criteria = client.calls[0]["questions"][QUESTION_ID]["criteria"]
    assert list(criteria)[0] == "f001" and "f105" in criteria and "f099" in criteria
    assert len(criteria) == 105
    assert "f01" not in criteria and "f12" not in criteria
    instructions = client.calls[0]["questions"][QUESTION_ID]["instructions"]
    assert "Answer with one integer" not in instructions
    assert "f001" not in instructions and "f105" not in instructions


def test_tie_takes_first_key_and_rekeys_probabilities():
    probs = {"f01": 0.4, "f02": 0.4, "f03": 0.2}
    backend, _, _ = make([decision("f02", probs, confidence=0.4, tokens=15)])
    assert backend.query_chat([], prompt_for(3), images_b64=[B64] * 4) == "1"
    assert backend.last_decision["chosen"] == 1
    assert backend.last_decision["probabilities"] == {1: 0.4, 2: 0.4, 3: 0.2}
    assert backend.last_decision["confidence"] == 0.4


def test_single_candidate_is_local_shortcut_positive():
    backend, client, sleeps = make([decision()])
    assert backend.query_chat([], prompt_for(1), images_b64=[B64, B64]) == "1"
    assert client.calls == [] and sleeps == []
    assert backend.last_retries == 0
    assert backend.last_decision == {"probabilities": {1: 1.0}, "confidence": 1.0, "chosen": 1}
    assert backend.last_usage["input_tokens"] == 0


def test_retry_503_429_and_timeout_positive(monkeypatch):
    monkeypatch.setenv("VLM_GEMINI_DECISION_MAX_RETRY_S", "300")
    backend, client, sleeps = make([api_err(503), api_err(429), ReadTimeout("read timed out"), decision("f01")])
    assert backend.query_chat([], prompt_for(2), images_b64=[B64, B64, B64]) == "1"
    assert len(client.calls) == 4 and backend.last_retries == 3
    assert sleeps == [2.0, 4.0, 8.0]


def test_retry_after_header_raises_the_wait_positive():
    backend, client, sleeps = make([api_err(429, retry_after=9), decision("f01")])
    assert backend.query_chat([], prompt_for(2), images_b64=[B64] * 3) == "1"
    assert len(client.calls) == 2 and sleeps == [9.0]


def test_gaos_status_503_retries_400_does_not():
    backend, client, sleeps = make([GaosStatus(503, retry_after=5), decision("f02", {"f02": 1.0})])
    assert backend.query_chat([], prompt_for(2), images_b64=[B64] * 3) == "2"
    assert len(client.calls) == 2 and sleeps == [5.0]

    backend, client, sleeps = make([GaosStatus(400, msg=f"bad key={SECRET}")])
    with pytest.raises(GeminiBackendError, match="after 1 tries") as ei:
        backend.query_chat([], prompt_for(2), images_b64=[B64] * 3)
    assert len(client.calls) == 1 and sleeps == []
    assert SECRET not in str(ei.value)


@pytest.mark.parametrize("code", [400, 403])
def test_non_retryable_4xx_fails_immediately_negative(code):
    backend, client, sleeps = make([api_err(code, f"rejected key={SECRET}")])
    with pytest.raises(GeminiBackendError, match="after 1 tries") as ei:
        backend.query_chat([], prompt_for(2), images_b64=[B64] * 3)
    assert len(client.calls) == 1 and sleeps == [] and backend.last_retries == 0
    assert SECRET not in str(ei.value)


def test_backoff_caps_at_30s_positive(monkeypatch):
    monkeypatch.setenv("VLM_GEMINI_DECISION_MAX_RETRY_S", "1000")
    monkeypatch.setenv("VLM_GEMINI_DECISION_MAX_TRIES", "6")
    backend, client, sleeps = make([api_err(503)] * 6)
    with pytest.raises(GeminiBackendError):
        backend.query_chat([], prompt_for(2), images_b64=[B64] * 3)
    assert len(client.calls) == 6
    assert sleeps == [2.0, 4.0, 8.0, 16.0, 30.0]


def test_jitter_scales_first_backoff_positive():
    backend, client, sleeps = make([api_err(503), decision("f01")], rng=lambda: 1.0)
    assert backend.query_chat([], prompt_for(2), images_b64=[B64] * 3) == "1"
    assert sleeps == [2.5]
    assert len(client.calls) == 2


def test_retry_budget_stops_before_the_next_sleep_negative(monkeypatch):
    monkeypatch.setenv("VLM_GEMINI_DECISION_MAX_RETRY_S", "5")
    backend, client, sleeps = make([api_err(503, f"overloaded key={SECRET}")] * 8)
    with pytest.raises(GeminiBackendError, match="after 2 tries") as ei:
        backend.query_chat([], prompt_for(2), images_b64=[B64] * 3)
    assert len(client.calls) == 2 and sleeps == [2.0] and backend.last_retries == 1
    assert SECRET not in str(ei.value)


def test_empty_answer_is_retried_positive():
    empty = pytypes.SimpleNamespace(
        answers={}, usage=pytypes.SimpleNamespace(total_input_tokens=10), prompt_feedback=None,
    )
    backend, client, sleeps = make([empty, decision("f01", tokens=20)])
    assert backend.query_chat([], prompt_for(2), images_b64=[B64] * 3) == "1"
    assert len(client.calls) == 2 and sleeps == [2.0]
    assert backend.last_usage["input_tokens"] == 30
    assert backend.last_prompt_tokens == 20


def test_prompt_filter_is_not_retried_negative():
    blocked = decision(block_reason="safety", tokens=4)
    backend, client, sleeps = make([blocked])
    with pytest.raises(GeminiBackendError, match="after 1 tries"):
        backend.query_chat([], prompt_for(2), images_b64=[B64] * 3)
    assert len(client.calls) == 1 and sleeps == []


def test_validate_missing_key_negative(monkeypatch):
    monkeypatch.delenv("GEMINI_API_KEY", raising=False)
    with pytest.raises(GeminiBackendError, match="GEMINI_API_KEY"):
        GeminiDecisionBackend().validate()


def test_validate_with_key_does_not_construct_a_client(monkeypatch):
    genai_mod, _types = GeminiGenaiBackend._sdk()

    def boom(**_kwargs):
        raise AssertionError("client constructed during validate")

    monkeypatch.setattr(genai_mod, "Client", boom)
    GeminiDecisionBackend().validate()


def test_client_disables_sdk_retries(monkeypatch):
    monkeypatch.setenv("VLM_GEMINI_DECISION_TIMEOUT_S", "12")
    captured = {}
    genai_mod, _types = GeminiGenaiBackend._sdk()

    class _CapturingClient:
        def __init__(self, **kwargs):
            captured.update(kwargs)

    monkeypatch.setattr(genai_mod, "Client", _CapturingClient)
    GeminiDecisionBackend()._get_client()
    options = captured["http_options"]
    assert options.api_version == "v1beta"
    assert options.timeout == 12000
    assert options.retry_options.attempts == 1
    assert captured.get("api_key") == SECRET


def test_get_backend_selects_gemini_decision_positive(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "gemini_decision")
    monkeypatch.delenv("VLM_GEMINI_DECISION_MODEL", raising=False)
    backend = get_backend()
    assert isinstance(backend, GeminiDecisionBackend)
    assert backend.name == "gemini_decision"
    assert backend.model_label == "gemini-decision-1"


def test_get_backend_unknown_still_rejected_negative(monkeypatch):
    monkeypatch.setenv("VLM_BACKEND", "not_a_backend")
    with pytest.raises(ValueError, match="Unknown VLM_BACKEND"):
        get_backend()


def _jpeg_msg():
    from sensor_msgs.msg import CompressedImage
    buf = io.BytesIO()
    Image.new("RGB", (640, 480), (90, 90, 90)).save(buf, format="JPEG")
    msg = CompressedImage()
    msg.format = "jpeg"
    msg.data = list(buf.getvalue())
    return msg


def _run_choice(backend, tmp_path, monkeypatch, n=3):
    pytest.importorskip("rclpy")
    from explorer_mission.vlm import vlm_node as vn

    log = tmp_path / "choices.jsonl"
    monkeypatch.setattr(vn, "_spawn_seed", lambda: "7")
    monkeypatch.setattr(vn, "_selected_brain", lambda: "gemini_decision")
    monkeypatch.setenv("VLM_CHOICE_DUMP_DIR", str(tmp_path / "dbg"))
    monkeypatch.setenv("VLM_CHOICE_DUMP_FIRST", "0")
    node = pytypes.SimpleNamespace(
        _backend=backend, _history=[], _decisions=0, _history_turns=30,
        _choice_log=str(log),
        _scores_pub=pytypes.SimpleNamespace(publish=lambda *_: None),
        get_logger=lambda: pytypes.SimpleNamespace(info=lambda *_: None),
    )
    goal = pytypes.SimpleNamespace(
        frontier_ids=[vn.MAP_IMAGE_ID] + list(range(10, 10 + n)),
        images=[_jpeg_msg() for _ in range(n + 1)],
    )
    gh = pytypes.SimpleNamespace(publish_feedback=lambda *_: None, succeed=lambda: None)
    vn._execute_choice_impl(node, gh, goal, pytypes.SimpleNamespace(status=0))
    recs = [json.loads(line) for line in log.read_text().splitlines()]
    return recs, node


@pytest.mark.skipif(Image is None, reason="Pillow required")
def test_choice_record_includes_probabilities_positive(tmp_path, monkeypatch):
    backend, _, _ = make([decision(
        "f02", {"f01": 0.1, "f02": 0.7, "f03": 0.2}, confidence=0.7, tokens=210,
    )])
    recs, node = _run_choice(backend, tmp_path, monkeypatch)
    record = recs[0]
    assert record["choice"] == 2 and record["chosen_id"] == 11 and record["fallback"] is False
    assert record["error"] == ""
    assert record["backend"] == "gemini_decision"
    assert record["model"] == "gemini-decision-1"
    assert (record["input_tokens"], record["output_tokens"], record["thinking_tokens"], record["retries"]) == (210, 0, 0, 0)
    assert record["probabilities"] == [0.1, 0.7, 0.2]
    assert record["confidence"] == 0.7
    assert record["prompt_tokens"] == 210
    assert node._history[-1] == {"role": "assistant", "content": "2"}


@pytest.mark.skipif(Image is None, reason="Pillow required")
def test_choice_record_fallback_scrubs_key_negative(tmp_path, monkeypatch):
    monkeypatch.setenv("VLM_GEMINI_DECISION_MAX_RETRY_S", "5")
    backend, _, _ = make([api_err(503, f"unavailable key={SECRET}")] * 6)
    recs, _node = _run_choice(backend, tmp_path, monkeypatch)
    record = recs[0]
    assert record["fallback"] is True and record["choice"] == 1 and record["chosen_id"] == 10
    assert record["error"] and "after 2 tries" in record["error"]
    assert record["retries"] == 1
    assert SECRET not in record["error"] and SECRET not in record["raw"]
    assert "probabilities" not in record and "confidence" not in record


@pytest.mark.skipif(Image is None, reason="Pillow required")
def test_other_backend_record_has_no_probability_fields_negative(tmp_path, monkeypatch):
    """Hydrogen-shaped backend: token fields stay, decision fields are not added."""

    class _HydrogenStub:
        name = "gemini"
        model_label = "gemini-4-hydrogen"
        last_usage = {"input_tokens": 5, "output_tokens": 1, "thinking_tokens": 2}
        last_retries = 0
        last_prompt_tokens = 5

        def reset_usage(self):
            return None

        def query_chat(self, *_args, **_kwargs):
            return "2"

    recs, _node = _run_choice(_HydrogenStub(), tmp_path, monkeypatch)
    record = recs[0]
    assert record["choice"] == 2 and record["fallback"] is False
    assert record["backend"] == "gemini"
    assert (record["input_tokens"], record["output_tokens"], record["thinking_tokens"], record["retries"]) == (5, 1, 2, 0)
    assert "probabilities" not in record and "confidence" not in record
