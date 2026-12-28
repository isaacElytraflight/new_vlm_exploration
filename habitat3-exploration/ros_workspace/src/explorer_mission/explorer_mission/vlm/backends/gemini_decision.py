"""Gemini Decision 1 backend (Decisions API, ``google-genai``).

Selected with ``VLM_BACKEND=gemini_decision``. Same ``query_chat`` seam as
Ollama and Gemini 4: the frontier-choice prompt, labelled map and camera
images, and session history are unchanged. Transport differs. Decision 1 is a
calibrated classifier (one forward pass, no reasoning text, no thinking
tokens). It returns the chosen frontier as a bare integer string so
``parse_choice`` is unchanged.

Env (all optional except the key):
  GEMINI_API_KEY                    required; never logged
  VLM_GEMINI_DECISION_MODEL         default gemini-decision-1
  VLM_GEMINI_DECISION_TIMEOUT_S     per-request timeout, default 60
  VLM_GEMINI_DECISION_MAX_RETRY_S   total retry budget in seconds, default 300
  VLM_GEMINI_DECISION_BACKOFF_S     first backoff, doubles, capped at 30, default 2
  VLM_GEMINI_DECISION_MAX_TRIES     optional hard cap on tries, default 0
                                    (0 = limited only by the retry budget)
  VLM_GENAI_LIBS                    extra site dir, default /opt/vlm_genai_libs
"""

from __future__ import annotations

import logging
import os
import random
import re
import time
from typing import Any, Callable, Optional, Sequence

from explorer_mission.vlm.backends.gemini_genai import (
    RETRYABLE_HTTP,
    GeminiBackendError,
    GeminiGenaiBackend,
    _EmptyResponse,
    _is_retryable,
)

LOG = logging.getLogger(__name__)

DEFAULT_MODEL = "gemini-decision-1"
QUESTION_ID = "frontier"
_BACKOFF_CAP_S = 30.0
_ANSWER_TAIL = re.compile(r"\s*Answer with one integer from 1 to \d+\.?\s*$")
_N_IN_PROMPT = re.compile(r"Answer with one integer from 1 to (\d+)")


class _Blocked(GeminiBackendError):
    """Input filter blocked the decision. Not retried."""


def _choice_instructions(prompt: str) -> str:
    """Prompt text used as decision instructions, without the integer-answer tail.

    Criteria keys define the options, so the trailing "Answer with one integer
    from 1 to N" is dropped. The same string is the last input text block.
    """
    return _ANSWER_TAIL.sub("", prompt or "").rstrip()


def _option_width(n: int) -> int:
    return max(2, len(str(n)))


def _option_key(index: int, n: int) -> str:
    """Zero-padded ``f01``..``fNN``. Alphabetical order matches numeric order.

    The Decisions API breaks exact probability ties by the first key after
    sorting option ids. Padding keeps frontier 1 before frontier 10.
    """
    return f"f{index:0{_option_width(n)}d}"


def _key_to_choice(key: str, n: int) -> Optional[int]:
    width = _option_width(n)
    match = re.fullmatch(rf"f(\d{{{width}}})", str(key).strip())
    if match is None:
        return None
    value = int(match.group(1))
    if 1 <= value <= n:
        return value
    return None


def _criteria(n: int, include_map: bool = True) -> dict[str, str]:
    if include_map:
        return {
            _option_key(k, n): (
                f"Frontier {k}: the purple circle labelled {k} on the map (camera view {k})"
            )
            for k in range(1, n + 1)
        }
    return {
        _option_key(k, n): f"Frontier {k}: camera view {k}"
        for k in range(1, n + 1)
    }


def _n_from_prompt(prompt: str) -> Optional[int]:
    match = _N_IN_PROMPT.search(prompt or "")
    if match is None:
        return None
    return int(match.group(1))


def _include_map(prompt: str, n: Optional[int], n_images: Optional[int]) -> bool:
    """True when Image 1 is the occupancy map (default). False for the map-off ablation."""
    text = prompt or ""
    if "Image 1 is the current top-down" in text or "top-down 2D occupancy map" in text:
        return True
    # Map-off choice prompt: camera views are Images 1..n, with no map claim.
    if "are camera views facing frontiers" in text and "top-down" not in text:
        return False
    inferred = n if n is not None else _n_from_prompt(text)
    if inferred is not None and n_images is not None and n_images == inferred and n_images > 0:
        return False
    return True


def _infer_n(
    prompt: str,
    n_choices: Optional[int],
    n_images: Optional[int],
    include_map: bool = True,
) -> Optional[int]:
    if n_choices is not None:
        return int(n_choices)
    match = _N_IN_PROMPT.search(prompt or "")
    if match is not None:
        return int(match.group(1))
    if n_images is not None and include_map and n_images >= 2:
        return n_images - 1
    if n_images is not None and not include_map and n_images >= 1:
        return n_images
    return None


def _text_block(text: str) -> dict[str, str]:
    return {"type": "text", "text": text}


def _image_block(data_b64: str) -> dict[str, str]:
    return {"type": "image", "data": data_b64, "mime_type": "image/jpeg"}


def _build_input(
    history: Sequence[dict],
    instructions: str,
    images_b64: Sequence[str],
    include_map: bool = True,
) -> list[dict]:
    """Flatten chat history into ordered content blocks (the API has no roles)."""
    blocks: list[dict] = []
    for msg in history:
        if msg.get("role") == "assistant":
            blocks.append(_text_block(f"Your answer was: {msg.get('content', '')}"))
            continue
        for image in msg.get("images") or []:
            blocks.append(_text_block("Earlier map:" if include_map else "Earlier image:"))
            blocks.append(_image_block(image))
        blocks.append(_text_block(str(msg.get("content", ""))))
    if images_b64:
        if include_map:
            blocks.append(_text_block("Image 1 (map):"))
            blocks.append(_image_block(images_b64[0]))
            for index, image in enumerate(images_b64[1:], start=1):
                blocks.append(_text_block(f"Image {index + 1} (camera view facing frontier {index}):"))
                blocks.append(_image_block(image))
        else:
            for index, image in enumerate(images_b64, start=1):
                blocks.append(_text_block(f"Image {index} (camera view facing frontier {index}):"))
                blocks.append(_image_block(image))
    blocks.append(_text_block(instructions))
    return blocks


def _http_code(exc: BaseException) -> Optional[int]:
    """Status from google.genai.errors (.code) or a gaos HTTP error (.status_code)."""
    code = getattr(exc, "code", None)
    if isinstance(code, int):
        return code
    code = getattr(exc, "status_code", None)
    if isinstance(code, int):
        return code
    response = getattr(exc, "response", None)
    code = getattr(response, "status_code", None) if response is not None else None
    if isinstance(code, int):
        return code
    return None


def _decision_retryable(exc: BaseException) -> bool:
    """Retry 408/429/5xx, timeouts, connection errors, and empty answers.

    Non-retryable 4xx (400/401/403/404 and the rest of 4xx except 408/429)
    and a prompt-filter block fail immediately. Handles both
    ``google.genai.errors`` (``.code``) and ``_gaos`` errors (``.status_code``);
    network failures surface as httpx exceptions and match by type name.
    """
    if isinstance(exc, GeminiBackendError):
        return False
    code = _http_code(exc)
    if code is not None:
        return code in RETRYABLE_HTTP or 500 <= code < 600
    return _is_retryable(exc)


def _header_get(headers: Any, name: str) -> Optional[str]:
    getter = getattr(headers, "get", None)
    if getter is None:
        return None
    value = getter(name)
    if value is None:
        value = getter(name.title())
    if value is None:
        return None
    return str(value)


def _retry_after_s(exc: BaseException) -> Optional[float]:
    """Seconds from a Retry-After header, when the SDK attached one."""
    headers = getattr(exc, "headers", None)
    if headers is None:
        response = getattr(exc, "response", None)
        headers = getattr(response, "headers", None) if response is not None else None
    if headers is None:
        return None
    raw = _header_get(headers, "retry-after")
    if raw is None:
        raw = _header_get(headers, "Retry-After")
    if raw is None:
        return None
    try:
        value = float(raw.strip())
    except ValueError:
        return None
    if value < 0:
        return None
    return value


def _usage_input_tokens(response: Any) -> int:
    usage = getattr(response, "usage", None)
    if usage is None:
        return 0
    if isinstance(usage, dict):
        raw = usage.get("total_input_tokens", 0)
    else:
        raw = getattr(usage, "total_input_tokens", 0)
    try:
        return int(raw or 0)
    except (TypeError, ValueError):
        return 0


def _parse_decision(response: Any, n: int) -> tuple[int, dict[int, float], float]:
    feedback = getattr(response, "prompt_feedback", None)
    if feedback is not None and getattr(feedback, "block_reason", None):
        reason = feedback.block_reason
        detail = getattr(feedback, "block_reason_message", None) or reason
        raise _Blocked(f"input filtered ({reason}): {detail}")
    answers = getattr(response, "answers", None) or {}
    answer = answers.get(QUESTION_ID) if hasattr(answers, "get") else None
    if answer is None:
        raise _EmptyResponse("decision response has no frontier answer")
    raw_probs = getattr(answer, "probabilities", None) or {}
    by_int: dict[int, float] = {}
    for key, prob in dict(raw_probs).items():
        index = _key_to_choice(str(key), n)
        if index is None:
            continue
        by_int[index] = float(prob)
    if not by_int:
        index = _key_to_choice(str(getattr(answer, "choice", "")), n)
        if index is None:
            raise _EmptyResponse(
                f"unparseable decision choice {getattr(answer, 'choice', None)!r}"
            )
        by_int[index] = float(getattr(answer, "confidence", 0.0) or 0.0)
    best = max(by_int.values())
    # Exact ties take the first key. Zero-padded ids sort in frontier order.
    chosen = min(index for index, prob in by_int.items() if prob == best)
    full = {index: by_int.get(index, 0.0) for index in range(1, n + 1)}
    confidence = getattr(answer, "confidence", None)
    try:
        confidence_f = float(confidence)
    except (TypeError, ValueError):
        confidence_f = float(full[chosen])
    return chosen, full, confidence_f


class GeminiDecisionBackend:
    name = "gemini_decision"

    def __init__(
        self,
        model: str | None = None,
        *,
        client: Any = None,
        sleep: Callable[[float], None] = time.sleep,
        rng: Callable[[], float] = random.random,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._model = model or os.getenv("VLM_GEMINI_DECISION_MODEL", "").strip() or DEFAULT_MODEL
        self._timeout_s = float(os.getenv("VLM_GEMINI_DECISION_TIMEOUT_S", "60"))
        self._max_retry_s = float(os.getenv("VLM_GEMINI_DECISION_MAX_RETRY_S", "300"))
        self._backoff_s = float(os.getenv("VLM_GEMINI_DECISION_BACKOFF_S", "2"))
        self._max_tries = int(os.getenv("VLM_GEMINI_DECISION_MAX_TRIES", "0"))
        self._client = client
        self._sleep = sleep
        self._rng = rng
        self._clock = clock
        self.last_prompt_tokens: Optional[int] = None
        self.last_usage: Optional[dict] = None
        self.last_retries = 0
        self.last_decision: Optional[dict] = None

    @property
    def model_label(self) -> str:
        return self._model

    def validate(self) -> None:
        """Fail fast on a missing key or SDK. Does not call the network."""
        if not os.getenv("GEMINI_API_KEY", "").strip() and self._client is None:
            raise GeminiBackendError(
                "GEMINI_API_KEY is not set in the VLM node environment. Put "
                "GEMINI_API_KEY=... in ~/.config/gemini.env on the host; the driver passes it "
                "into the container at run time."
            )
        GeminiGenaiBackend._sdk()

    def reset_usage(self) -> None:
        self.last_prompt_tokens = None
        self.last_usage = None
        self.last_retries = 0
        self.last_decision = None

    def _get_client(self) -> Any:
        if self._client is None:
            genai, types = GeminiGenaiBackend._sdk()
            key = os.getenv("GEMINI_API_KEY", "").strip()
            if not key:
                raise GeminiBackendError("GEMINI_API_KEY is not set")
            # timeout is milliseconds. attempts=1 disables the SDK's own 408/429/5xx
            # retry so the budget in query_chat is the only retry policy.
            self._client = genai.Client(
                api_key=key,
                http_options=types.HttpOptions(
                    api_version="v1beta",
                    timeout=int(self._timeout_s * 1000),
                    retry_options=types.HttpRetryOptions(attempts=1),
                ),
            )
        return self._client

    def _scrub(self, text: str) -> str:
        key = os.getenv("GEMINI_API_KEY", "").strip()
        if key:
            text = text.replace(key, "<redacted>")
        return text

    def _delay_s(self, attempt: int, exc: BaseException) -> float:
        growth = self._backoff_s * (2 ** (attempt - 1)) * (1.0 + 0.25 * self._rng())
        delay = min(_BACKOFF_CAP_S, growth)
        retry_after = _retry_after_s(exc)
        if retry_after is not None:
            delay = min(_BACKOFF_CAP_S, max(delay, retry_after))
        return delay

    def _encode(self, images: Sequence[Any]) -> list[str]:
        from explorer_mission.vlm.parsing import compressed_to_base64_jpeg

        edge = int(os.getenv("VLM_LOCAL_MAX_EDGE", "512"))
        return [compressed_to_base64_jpeg(img, max_edge=edge) for img in images]

    def _local_shortcut(self) -> str:
        LOG.info("gemini_decision local shortcut: n_candidates=1, choice=1, no API call")
        self.last_retries = 0
        self.last_usage = {"input_tokens": 0, "output_tokens": 0, "thinking_tokens": 0}
        self.last_prompt_tokens = None
        self.last_decision = {"probabilities": {1: 1.0}, "confidence": 1.0, "chosen": 1}
        return "1"

    def query_chat(
        self,
        history: Sequence[dict],
        prompt: str,
        images: Sequence[Any] | None = None,
        num_predict: int | None = None,  # unused: Decision 1 emits no output tokens
        images_b64: Sequence[str] | None = None,
        n_choices: Optional[int] = None,
    ) -> str:
        self.reset_usage()
        del num_predict  # seam parity with Ollama / Gemini 4; the API has no decode budget
        n_images = None if images_b64 is None else len(images_b64)
        include_map = _include_map(prompt, n_choices, n_images)
        n = _infer_n(prompt, n_choices, n_images, include_map=include_map)
        if n != 1 and images_b64 is None:
            images_b64 = self._encode(images or [])
            n_images = len(images_b64)
            include_map = _include_map(prompt, n, n_images)
            if n is None:
                n = _infer_n(prompt, None, n_images, include_map=include_map)
        if n == 1:
            return self._local_shortcut()
        if n is None or n < 2 or n > 255:
            raise GeminiBackendError(
                f"gemini_decision choice needs 2..255 options (or 1 local shortcut), got {n}"
            )
        images_b64 = list(images_b64 or [])
        include_map = _include_map(prompt, n, len(images_b64))
        instructions = _choice_instructions(prompt)
        blocks = _build_input(history, instructions, images_b64, include_map=include_map)
        questions = {
            QUESTION_ID: {
                "type": "choice",
                "criteria": _criteria(n, include_map=include_map),
                "instructions": instructions,
            }
        }
        client = self._get_client()
        start = self._clock()
        last_exc: BaseException | None = None
        totals = {"input_tokens": 0, "output_tokens": 0, "thinking_tokens": 0}
        attempt = 0
        while True:
            attempt += 1
            self.last_retries = attempt - 1
            try:
                response = client.decisions.create(
                    model=self._model,
                    input=blocks,
                    questions=questions,
                    timeout=self._timeout_s,
                )
                totals["input_tokens"] += _usage_input_tokens(response)
                self.last_usage = dict(totals)
                self.last_prompt_tokens = _usage_input_tokens(response) or None
                chosen, probs, confidence = _parse_decision(response, n)
                self.last_decision = {
                    "probabilities": probs,
                    "confidence": confidence,
                    "chosen": chosen,
                }
                return str(chosen)
            except Exception as exc:  # noqa: BLE001
                last_exc = exc
                retryable = _decision_retryable(exc)
                LOG.warning(
                    "Gemini decision call failed (attempt %d, retryable=%s): %s",
                    attempt, retryable, self._scrub(str(exc))[:200],
                )
                if not retryable:
                    break
                if self._max_tries and attempt >= self._max_tries:
                    break
                delay = self._delay_s(attempt, exc)
                elapsed = self._clock() - start
                if elapsed >= self._max_retry_s or elapsed + delay > self._max_retry_s:
                    break
                self._sleep(delay)
        self.last_usage = dict(totals)
        desc = self._scrub(f"{type(last_exc).__name__}: {last_exc}")[:240]
        raise GeminiBackendError(
            f"Gemini decision call failed after {self.last_retries + 1} tries: {desc}"
        ) from last_exc

    def query(self, prompt: str, images: Sequence[tuple[str, Any]]) -> str:
        from explorer_mission.vlm.parsing import compressed_to_base64_jpeg

        edge = int(os.getenv("VLM_LOCAL_MAX_EDGE", "512"))
        caption_lines = [prompt, ""] + [caption for caption, _ in images]
        return self.query_chat(
            [],
            "\n".join(caption_lines),
            images_b64=[compressed_to_base64_jpeg(image, max_edge=edge) for _, image in images],
        )
