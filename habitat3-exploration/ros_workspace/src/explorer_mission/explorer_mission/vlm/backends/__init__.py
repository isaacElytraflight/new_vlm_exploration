"""VLM backend factory."""

from __future__ import annotations

import os

from explorer_mission.vlm.backends.base import VlmBackend
from explorer_mission.vlm.backends.gemini import GeminiBackend
from explorer_mission.vlm.backends.gemini_decision import GeminiDecisionBackend
from explorer_mission.vlm.backends.gemini_genai import GeminiGenaiBackend
from explorer_mission.vlm.backends.ollama import OllamaBackend
from explorer_mission.vlm.backends.openai_compat import OpenAICompatBackend

DEFAULT_BACKEND = "local"


def get_backend() -> VlmBackend:
    backend = os.getenv("VLM_BACKEND", DEFAULT_BACKEND).strip().lower() or DEFAULT_BACKEND
    if backend in {"local", "ollama"}:
        return OllamaBackend()
    if backend == "gemini":
        # google-genai SDK, Gemini 4 (VLM_GEMINI_MODEL, default gemini-4-hydrogen).
        return GeminiGenaiBackend()
    if backend == "gemini_decision":
        # Decisions API, Gemini Decision 1 (calibrated choice, no generated text).
        return GeminiDecisionBackend()
    if backend in {"gemini_rest", "gemini-rest"}:
        return GeminiBackend()  # legacy REST backend (no session history)
    if backend in {"openai_compat", "openrouter", "openai"}:
        return OpenAICompatBackend()
    raise ValueError(
        f"Unknown VLM_BACKEND={backend!r}. Expected 'local' (default), 'gemini', "
        "'gemini_decision', 'gemini_rest', 'openai_compat', 'openrouter' or 'openai'."
    )
