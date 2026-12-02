"""Gemini 4 VLM backend on the official ``google-genai`` SDK.

Selected with ``VLM_BACKEND=gemini``. It plugs into the same ``query_chat`` seam
the Ollama backend uses for the frontier-choice brain, so the prompt text, the
labelled map/camera images (same downscale), the session history and the answer
parsing in ``vlm_node`` are untouched; only transport and model change.

Env (all optional except the key):
  GEMINI_API_KEY              required; never logged
  VLM_GEMINI_MODEL            default gemini-4-hydrogen
  VLM_GEMINI_THINKING_LEVEL   LOW (default) | MEDIUM | HIGH | XHIGH
  VLM_GEMINI_MAX_OUTPUT_TOKENS default 4096 (thinking tokens count toward it)
  VLM_GEMINI_TIMEOUT_S        per-request timeout, default 60
  VLM_GEMINI_MAX_TRIES        default 4 (1 try + 3 retries)
  VLM_GEMINI_BACKOFF_S        first backoff, doubles each retry, default 2
  VLM_GEMINI_STRUCTURED       1 (default) = JSON schema {"choice": <1..n>}
  VLM_GENAI_LIBS              extra site dir with google-genai, default
                              /opt/vlm_genai_libs (prepended only when this
                              backend is used, so other ROS nodes keep the
                              system packages).

Gemini 4 ignores temperature/top_p/top_k, so none are sent.
"""

from __future__ import annotations

import base64
import logging
import os
import random
import re
import sys
import time
from typing import Any, Callable, Optional, Sequence

LOG = logging.getLogger(__name__)

DEFAULT_MODEL = "gemini-4-hydrogen"
DEFAULT_THINKING_LEVEL = "LOW"
DEFAULT_LIBS_DIR = "/opt/vlm_genai_libs"
RETRYABLE_HTTP = frozenset({408, 429, 500, 502, 503, 504})
VALID_THINKING_LEVELS = ("LOW", "MEDIUM", "HIGH", "XHIGH")
_NETWORK_NAME = re.compile(
    r"Timeout|Connect|Transport|Network|Protocol|RemoteDisconnected|ReadError|WriteError|PoolError|SSL",
    re.IGNORECASE,
)


class GeminiBackendError(RuntimeError):
    """Raised on missing key/SDK, a non-retryable API error, or exhausted retries."""


def _bool_env(name: str, default: bool) -> bool:
    raw = os.getenv(name, "").strip().lower()
    if not raw:
        return default
    return raw not in {"0", "false", "no", "off"}


def _is_retryable(exc: BaseException) -> bool:
    code = getattr(exc, "code", None)
    if isinstance(code, int) and type(exc).__name__ in {"APIError", "ClientError", "ServerError"}:
        return code in RETRYABLE_HTTP or 500 <= code < 600
    if isinstance(exc, _EmptyResponse):
        return True
    if isinstance(exc, (TimeoutError, ConnectionError, OSError)):
        return True
    return bool(_NETWORK_NAME.search(type(exc).__name__))


class _EmptyResponse(RuntimeError):
    pass


class GeminiGenaiBackend:
    name = "gemini"

    def __init__(
        self,
        model: str | None = None,
        thinking_level: str | None = None,
        *,
        client: Any = None,
        sleep: Callable[[float], None] = time.sleep,
        rng: Callable[[], float] = random.random,
    ) -> None:
        self._model = model or os.getenv("VLM_GEMINI_MODEL", "").strip() or DEFAULT_MODEL
        level = (thinking_level or os.getenv("VLM_GEMINI_THINKING_LEVEL", "").strip()
                 or DEFAULT_THINKING_LEVEL).upper()
        if level not in VALID_THINKING_LEVELS:
            raise ValueError(
                f"VLM_GEMINI_THINKING_LEVEL={level!r}; Gemini 4 accepts {VALID_THINKING_LEVELS} "
                "(MINIMAL and thinking_budget are rejected with HTTP 400)."
            )
        self._thinking_level = level
        self._max_output_tokens = int(os.getenv("VLM_GEMINI_MAX_OUTPUT_TOKENS", "4096"))
        self._timeout_s = float(os.getenv("VLM_GEMINI_TIMEOUT_S", "60"))
        self._max_tries = max(1, int(os.getenv("VLM_GEMINI_MAX_TRIES", "4")))
        self._backoff_s = float(os.getenv("VLM_GEMINI_BACKOFF_S", "2"))
        self._structured = _bool_env("VLM_GEMINI_STRUCTURED", True)
        self._client = client
        self._sleep = sleep
        self._rng = rng
        self.last_prompt_tokens: Optional[int] = None
        self.last_usage: Optional[dict] = None
        self.last_retries = 0

    # -- VlmBackend protocol -------------------------------------------------
    @property
    def model_label(self) -> str:
        return self._model

    @property
    def thinking_level(self) -> str:
        return self._thinking_level

    def validate(self) -> None:
        """Fail fast on a missing key or SDK; no network call (a call costs tokens)."""
        if not os.getenv("GEMINI_API_KEY", "").strip() and self._client is None:
            raise GeminiBackendError(
                "GEMINI_API_KEY is not set in the VLM node environment. Put "
                "GEMINI_API_KEY=... in ~/.config/gemini.env on the host; the driver passes it "
                "into the container at run time."
            )
        self._sdk()

    def reset_usage(self) -> None:
        self.last_prompt_tokens = None
        self.last_usage = None
        self.last_retries = 0

    # -- SDK plumbing --------------------------------------------------------
    @staticmethod
    def _sdk() -> tuple[Any, Any]:
        libs = os.getenv("VLM_GENAI_LIBS", DEFAULT_LIBS_DIR)
        if libs and os.path.isdir(libs) and libs not in sys.path:
            sys.path.insert(0, libs)
        try:
            from google import genai  # type: ignore
            from google.genai import types  # type: ignore
        except ImportError as exc:
            raise GeminiBackendError(
                "google-genai is not importable. Install it in the container with: "
                "python3 -m pip install --break-system-packages --target /opt/vlm_genai_libs "
                f"'google-genai>=2.34.0' ({exc})"
            ) from exc
        return genai, types

    def _get_client(self) -> Any:
        if self._client is None:
            genai, types = self._sdk()
            key = os.getenv("GEMINI_API_KEY", "").strip()
            if not key:
                raise GeminiBackendError("GEMINI_API_KEY is not set")
            self._client = genai.Client(
                api_key=key,
                http_options=types.HttpOptions(
                    timeout=int(self._timeout_s * 1000),
                    # The SDK otherwise retries 5 times on its own (408/429/5xx).
                    # attempts=1 leaves the 4-try policy in query_chat as the only one.
                    retry_options=types.HttpRetryOptions(attempts=1),
                ),
            )
        return self._client

    def _scrub(self, text: str) -> str:
        key = os.getenv("GEMINI_API_KEY", "").strip()
        if key:
            text = text.replace(key, "<redacted>")
        return text

    def _build_contents(self, history: Sequence[dict], prompt: str, images_b64: Sequence[str]) -> list:
        _, types = self._sdk()

        def parts_for(content: str, images: Sequence[str]) -> list:
            parts = [
                types.Part.from_bytes(data=base64.b64decode(b64), mime_type="image/jpeg")
                for b64 in images
            ]
            parts.append(types.Part.from_text(text=str(content)))
            return parts

        contents = []
        for msg in history:
            role = "model" if msg.get("role") == "assistant" else "user"
            contents.append(types.Content(role=role, parts=parts_for(msg.get("content", ""), msg.get("images") or [])))
        contents.append(types.Content(role="user", parts=parts_for(prompt, images_b64)))
        return contents

    def _build_config(self, n_choices: Optional[int]) -> Any:
        _, types = self._sdk()
        kwargs: dict = {
            "thinking_config": types.ThinkingConfig(thinking_level=self._thinking_level),
            "max_output_tokens": self._max_output_tokens,
        }
        if self._structured and n_choices and n_choices >= 1:
            kwargs["response_mime_type"] = "application/json"
            kwargs["response_json_schema"] = {
                "type": "object",
                "properties": {"choice": {"type": "integer", "enum": list(range(1, n_choices + 1))}},
                "required": ["choice"],
            }
        return types.GenerateContentConfig(**kwargs)

    @staticmethod
    def _usage_from(response: Any) -> dict:
        um = getattr(response, "usage_metadata", None)

        def g(name: str) -> int:
            return int(getattr(um, name, 0) or 0) if um is not None else 0

        return {
            "input_tokens": g("prompt_token_count"),
            "output_tokens": g("candidates_token_count"),
            "thinking_tokens": g("thoughts_token_count"),
            "total_tokens": g("total_token_count"),
        }

    # -- the choice seam used by vlm_node -----------------------------------
    def query_chat(
        self,
        history: Sequence[dict],
        prompt: str,
        images: Sequence[Any] | None = None,
        num_predict: int | None = None,  # Ollama-only knob; thinking tokens share the budget here
        images_b64: Sequence[str] | None = None,
        n_choices: Optional[int] = None,
    ) -> str:
        self.reset_usage()
        if images_b64 is None:
            from explorer_mission.vlm.parsing import compressed_to_base64_jpeg

            images_b64 = [compressed_to_base64_jpeg(m, max_edge=int(os.getenv("VLM_LOCAL_MAX_EDGE", "512")))
                          for m in (images or [])]
        if n_choices is None:
            m = re.search(r"Answer with one integer from 1 to (\d+)", prompt)
            n_choices = int(m.group(1)) if m else None
        contents = self._build_contents(history, prompt, images_b64)
        config = self._build_config(n_choices)
        client = self._get_client()

        last_exc: BaseException | None = None
        totals = {"input_tokens": 0, "output_tokens": 0, "thinking_tokens": 0, "total_tokens": 0}
        for attempt in range(1, self._max_tries + 1):
            self.last_retries = attempt - 1
            try:
                response = client.models.generate_content(
                    model=self._model, contents=contents, config=config
                )
                usage = self._usage_from(response)
                for k, v in usage.items():
                    totals[k] += v  # failed-then-retried calls that billed tokens still count
                self.last_usage = dict(totals)
                self.last_prompt_tokens = usage["input_tokens"] or None
                text = getattr(response, "text", None)
                if not text or not str(text).strip():
                    cands = getattr(response, "candidates", None) or []
                    reason = getattr(cands[0], "finish_reason", None) if cands else None
                    raise _EmptyResponse(f"empty response (finish_reason={reason})")
                return str(text)
            except Exception as exc:  # noqa: BLE001
                last_exc = exc
                retryable = _is_retryable(exc)
                LOG.warning("Gemini call failed (attempt %d/%d, retryable=%s): %s",
                            attempt, self._max_tries, retryable, self._scrub(str(exc))[:200])
                if not retryable or attempt == self._max_tries:
                    break
                delay = self._backoff_s * (2 ** (attempt - 1)) * (1.0 + 0.25 * self._rng())
                self._sleep(delay)
        self.last_usage = dict(totals)
        desc = self._scrub(f"{type(last_exc).__name__}: {last_exc}")[:240]
        raise GeminiBackendError(f"Gemini call failed after {self.last_retries + 1} tries: {desc}") from last_exc

    def query(self, prompt: str, images: Sequence[tuple[str, Any]]) -> str:
        from explorer_mission.vlm.parsing import compressed_to_base64_jpeg

        edge = int(os.getenv("VLM_LOCAL_MAX_EDGE", "512"))
        caption_lines = [prompt, ""] + [c for c, _ in images]
        return self.query_chat(
            [], "\n".join(caption_lines),
            images_b64=[compressed_to_base64_jpeg(m, max_edge=edge) for _, m in images],
        )
