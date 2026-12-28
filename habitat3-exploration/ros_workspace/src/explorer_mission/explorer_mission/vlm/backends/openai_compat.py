"""OpenAI-compatible chat-completions VLM backend.

Selected with ``VLM_BACKEND=openai_compat`` (aliases ``openrouter``, ``openai``).
Uses HTTP via ``requests``. The API key is read from the env var named by
``VLM_OPENAI_API_KEY_ENV`` (default ``OPENROUTER_API_KEY``) and is never logged.

Env:
  VLM_OPENAI_BASE_URL     default https://openrouter.ai/api/v1
  VLM_OPENAI_MODEL        required
  VLM_OPENAI_API_KEY_ENV  default OPENROUTER_API_KEY
  VLM_OPENAI_TIMEOUT_S    default 90
  VLM_OPENAI_MAX_TRIES    default 4
  VLM_OPENAI_BACKOFF_S    default 2
  VLM_OPENAI_MAX_TOKENS   optional
  VLM_OPENAI_TEMPERATURE  optional
"""

from __future__ import annotations

import logging
import os
import re
import time
from typing import Any, Callable, Optional, Sequence

import requests

LOG = logging.getLogger(__name__)

DEFAULT_BASE_URL = "https://openrouter.ai/api/v1"
DEFAULT_KEY_ENV = "OPENROUTER_API_KEY"
RETRYABLE_HTTP = frozenset({408, 429})
_SK_RE = re.compile(r"sk-[A-Za-z0-9_\-]+")
_BEARER_RE = re.compile(r"Bearer\s+\S+", re.IGNORECASE)


class OpenAICompatBackendError(RuntimeError):
    """Raised on missing key/model, a non-retryable API error, or exhausted retries."""


def _scrub(text: str, key: str = "") -> str:
    if not text:
        return text
    if key:
        text = text.replace(key, "<redacted>")
    text = _SK_RE.sub("<redacted>", text)
    text = _BEARER_RE.sub("Bearer <redacted>", text)
    return text


class _EmptyResponse(RuntimeError):
    pass


class _HttpStatusError(RuntimeError):
    def __init__(self, status: int, detail: str) -> None:
        super().__init__(f"HTTP {status}: {detail}")
        self.status = status


class OpenAICompatBackend:
    name = "openai_compat"

    def __init__(
        self,
        *,
        base_url: str | None = None,
        model: str | None = None,
        key_env: str | None = None,
        session: Any = None,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self._base_url = (
            base_url or os.getenv("VLM_OPENAI_BASE_URL", "").strip() or DEFAULT_BASE_URL
        ).rstrip("/")
        self._model = model if model is not None else os.getenv("VLM_OPENAI_MODEL", "").strip()
        self._key_env = (
            key_env or os.getenv("VLM_OPENAI_API_KEY_ENV", "").strip() or DEFAULT_KEY_ENV
        )
        self._timeout_s = float(os.getenv("VLM_OPENAI_TIMEOUT_S", "90"))
        self._max_tries = max(1, int(os.getenv("VLM_OPENAI_MAX_TRIES", "4")))
        self._backoff_s = float(os.getenv("VLM_OPENAI_BACKOFF_S", "2"))
        self._max_tokens = os.getenv("VLM_OPENAI_MAX_TOKENS", "").strip()
        self._temperature = os.getenv("VLM_OPENAI_TEMPERATURE", "").strip()
        self._session = session
        self._sleep = sleep
        self.last_prompt_tokens: Optional[int] = None
        self.last_usage: Optional[dict] = None
        self.last_retries = 0
        self.last_cost: Optional[float] = None
        self.last_latency_s: Optional[float] = None

    @property
    def model_label(self) -> str:
        return self._model

    def _api_key(self) -> str:
        return os.getenv(self._key_env, "").strip()

    def validate(self) -> None:
        """Fail fast if the key env var is empty or the model is missing. No network."""
        if not self._model:
            raise OpenAICompatBackendError(
                "VLM_OPENAI_MODEL is not set. Set it to the OpenAI-compatible model id."
            )
        if not self._api_key():
            raise OpenAICompatBackendError(
                f"{self._key_env} is not set in the VLM node environment."
            )

    def reset_usage(self) -> None:
        self.last_prompt_tokens = None
        self.last_usage = None
        self.last_retries = 0
        self.last_cost = None
        self.last_latency_s = None

    def _http(self) -> Any:
        return self._session if self._session is not None else requests

    def _headers(self) -> dict[str, str]:
        return {
            "Authorization": f"Bearer {self._api_key()}",
            "Content-Type": "application/json",
        }

    @staticmethod
    def _image_part(b64: str) -> dict:
        return {
            "type": "image_url",
            "image_url": {"url": f"data:image/jpeg;base64,{b64}"},
        }

    def _user_content(self, text: str, images: Sequence[str]) -> Any:
        if not images:
            return str(text)
        parts: list[dict] = [{"type": "text", "text": str(text)}]
        parts.extend(self._image_part(b64) for b64 in images)
        return parts

    def _build_messages(
        self,
        history: Sequence[dict],
        prompt: str,
        images_b64: Sequence[str],
    ) -> list[dict]:
        messages: list[dict] = []
        for msg in history:
            role = "assistant" if msg.get("role") == "assistant" else "user"
            images = list(msg.get("images") or [])
            content = msg.get("content", "")
            if role == "assistant" or not images:
                messages.append({"role": role, "content": str(content)})
            else:
                messages.append({"role": role, "content": self._user_content(content, images)})
        messages.append({"role": "user", "content": self._user_content(prompt, images_b64)})
        return messages

    def _payload(self, messages: list[dict]) -> dict:
        body: dict[str, Any] = {"model": self._model, "messages": messages}
        # num_predict is an Ollama-only knob (vlm_node default 24). Ignore it here;
        # send max_tokens only when VLM_OPENAI_MAX_TOKENS is set.
        if self._max_tokens:
            body["max_tokens"] = int(self._max_tokens)
        if self._temperature:
            body["temperature"] = float(self._temperature)
        return body

    @staticmethod
    def _usage_from(payload: dict) -> tuple[dict, Optional[float]]:
        usage = payload.get("usage") if isinstance(payload, dict) else None
        usage = usage if isinstance(usage, dict) else {}
        thinking = usage.get("thinking_tokens", usage.get("reasoning_tokens"))
        out = {
            "input_tokens": int(usage.get("prompt_tokens") or 0),
            "output_tokens": int(usage.get("completion_tokens") or 0),
        }
        if thinking is not None:
            out["thinking_tokens"] = int(thinking or 0)
        cost = usage.get("cost", payload.get("cost") if isinstance(payload, dict) else None)
        try:
            cost_f = float(cost) if cost is not None else None
        except (TypeError, ValueError):
            cost_f = None
        return out, cost_f

    @staticmethod
    def _answer_text(payload: dict) -> str:
        choices = payload.get("choices") if isinstance(payload, dict) else None
        if not choices:
            return ""
        message = choices[0].get("message") if isinstance(choices[0], dict) else None
        if not isinstance(message, dict):
            return ""
        content = message.get("content", "")
        if isinstance(content, list):
            texts = [
                str(part.get("text", ""))
                for part in content
                if isinstance(part, dict) and part.get("type") in {None, "text"}
            ]
            return "".join(texts)
        return str(content or "")

    @staticmethod
    def _error_status_and_detail(payload: dict, key: str) -> tuple[int, str]:
        err = payload.get("error")
        code: Optional[int] = None
        message = ""
        if isinstance(err, dict):
            raw_code = err.get("code", err.get("status"))
            message = str(err.get("message") or err.get("msg") or err)
            try:
                code = int(raw_code)
            except (TypeError, ValueError):
                code = None
        elif err is not None:
            message = str(err)
        status = code if isinstance(code, int) and code > 0 else 200
        return status, _scrub(message[:240], key)

    def _is_retryable(self, exc: BaseException) -> bool:
        if isinstance(exc, _EmptyResponse):
            return True
        if isinstance(exc, _HttpStatusError):
            if exc.status in {400, 401, 403, 404}:
                return False
            return exc.status in RETRYABLE_HTTP or 500 <= exc.status < 600
        if isinstance(exc, (TimeoutError, ConnectionError, requests.Timeout, requests.ConnectionError)):
            return True
        if isinstance(exc, requests.RequestException):
            return True
        return False

    def query_chat(
        self,
        history: Sequence[dict],
        prompt: str,
        images: Sequence[Any] | None = None,
        num_predict: int | None = None,  # Ollama-only knob; ignored here
        images_b64: Sequence[str] | None = None,
        n_choices: Optional[int] = None,  # unused; kept for the gemini/ollama seam
    ) -> str:
        del n_choices
        del num_predict
        self.reset_usage()
        if images_b64 is None:
            from explorer_mission.vlm.parsing import compressed_to_base64_jpeg

            images_b64 = [
                compressed_to_base64_jpeg(m, max_edge=int(os.getenv("VLM_LOCAL_MAX_EDGE", "512")))
                for m in (images or [])
            ]
        messages = self._build_messages(history, prompt, images_b64)
        url = f"{self._base_url}/chat/completions"
        key = self._api_key()
        last_exc: BaseException | None = None
        started = time.perf_counter()
        for attempt in range(1, self._max_tries + 1):
            self.last_retries = attempt - 1
            try:
                response = self._http().post(
                    url,
                    headers=self._headers(),
                    json=self._payload(messages),
                    timeout=self._timeout_s,
                )
                status = int(getattr(response, "status_code", 0) or 0)
                if status >= 400:
                    detail = _scrub(str(getattr(response, "text", "") or "")[:240], key)
                    raise _HttpStatusError(status, detail)
                payload = response.json()
                if isinstance(payload, dict) and payload.get("error"):
                    err_status, detail = self._error_status_and_detail(payload, key)
                    raise _HttpStatusError(err_status, detail)
                usage, cost = self._usage_from(payload if isinstance(payload, dict) else {})
                self.last_usage = usage
                self.last_prompt_tokens = usage.get("input_tokens") or None
                self.last_cost = cost
                text = self._answer_text(payload if isinstance(payload, dict) else {})
                if not str(text).strip():
                    raise _EmptyResponse("empty response")
                self.last_latency_s = time.perf_counter() - started
                return str(text)
            except Exception as exc:  # noqa: BLE001
                last_exc = exc
                retryable = self._is_retryable(exc)
                LOG.warning(
                    "OpenAI-compat call failed (attempt %d/%d, retryable=%s): %s",
                    attempt,
                    self._max_tries,
                    retryable,
                    _scrub(str(exc), key)[:200],
                )
                if not retryable or attempt == self._max_tries:
                    break
                self._sleep(self._backoff_s * (2 ** (attempt - 1)))
        self.last_latency_s = time.perf_counter() - started
        desc = _scrub(f"{type(last_exc).__name__}: {last_exc}", key)[:240]
        raise OpenAICompatBackendError(
            f"OpenAI-compat call failed after {self.last_retries + 1} tries: {desc}"
        ) from last_exc

    def query(self, prompt: str, images: Sequence[tuple[str, Any]]) -> str:
        from explorer_mission.vlm.parsing import compressed_to_base64_jpeg

        edge = int(os.getenv("VLM_LOCAL_MAX_EDGE", "512"))
        caption_lines = [prompt, ""] + [c for c, _ in images]
        return self.query_chat(
            [],
            "\n".join(caption_lines),
            images_b64=[compressed_to_base64_jpeg(m, max_edge=edge) for _, m in images],
        )
