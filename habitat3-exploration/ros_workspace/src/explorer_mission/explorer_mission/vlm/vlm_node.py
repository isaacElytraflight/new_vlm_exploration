#!/usr/bin/env python3
"""VLM frontier openness rating action server."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import os
import re
import sys
import time

# google-genai needs newer typing_extensions/pydantic than the ROS system python
# ships; they live in an isolated dir that is put first on sys.path only when the
# Gemini or Gemini Decision backend is selected, before anything imports typing_extensions.
if os.getenv("VLM_BACKEND", "").strip().lower() in {"gemini", "gemini_decision"}:
    _libs = os.getenv("VLM_GENAI_LIBS", "/opt/vlm_genai_libs")
    if os.path.isdir(_libs) and _libs not in sys.path:
        sys.path.insert(0, _libs)

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node

from explorer_msgs.action import RateFrontierOpenness
from explorer_msgs.msg import FrontierOpennessScores

from explorer_mission.vlm.backends import get_backend
from explorer_mission.vlm.backends.gemini_genai import GeminiBackendError
from explorer_mission.vlm.backends.ollama import OllamaBackendError
from explorer_mission.vlm.gemini_auth import GeminiApiKeyError
from explorer_mission.vlm.parsing import compressed_to_base64_jpeg, parse_openness_result

OPENNESS_PROMPT = (
    "You are a small, ground-based exploration robot mapping the inside of a building. "
    "You cannot open doors, climb over objects, or use stairs.\n\n"
    "Analyze the provided image of a \"frontier\" (an unmapped direction) and rate how "
    "OPEN or EXPANSIVE the space ahead is on a scale from 0 to 5. Use the strict criteria below:\n\n"
    "### RATING SCALE:\n\n"
    "* **0: Blocked / Dead End**\n"
    "    * *Criteria:* The path is physically blocked, or it is a definitive dead end.\n"
    "    * *Visual Cues:* Closed doors, stairs, furniture/clutter blocking the floor, "
    "or a wall directly ahead with no turns.\n"
    "* **1: Shallow / Minor Space**\n"
    "    * *Criteria:* Accessible, but clearly ends very soon. Exploring it requires immediate backtracking.\n"
    "    * *Visual Cues:* The visible end of a short hallway a few feet away, or a very small closet/nook.\n"
    "* **2: Transitional Path**\n"
    "    * *Criteria:* A narrow path that leads deeper into the building or around a corner.\n"
    "    * *Visual Cues:* A long hallway, a doorway leading into a standard-sized room, "
    "or a hallway that turns out of sight.\n"
    "* **3: Large Finite Room**\n"
    "    * *Criteria:* A wide, open, but clearly bounded indoor area.\n"
    "    * *Visual Cues:* Large living rooms, laboratories, classrooms, foyers, or lobbies.\n"
    "* **4: Major Hub Area**\n"
    "    * *Criteria:* A massive open indoor space that itself branches off into multiple other rooms or hallways.\n"
    "    * *Visual Cues:* A central atrium, a main intersection of multiple hallways, "
    "or a large open-plan office grid.\n"
    "* **5: Unbounded / Outdoors**\n"
    "    * *Criteria:* The space is theoretically infinite or exits the building framework entirely.\n"
    "    * *Visual Cues:* An open exit leading outdoors, a loading dock opening to the outside, "
    "or a massive warehouse-scale environment.\n\n"
    "### OUTPUT FORMAT:\n"
    "Reply with a single JSON object. Put the integer score FIRST so short replies "
    "still parse if truncated. No markdown fences, no other text.\n\n"
    "{\n"
    "  \"score\": <integer 0-5>,\n"
    "  \"reasoning\": \"one short sentence\"\n"
    "}"
)


# Aitha 2025, Sec. 3.3 (verbatim task prompt), plus a legend for our renderer.
MAP_IMAGE_ID = 0xFFFFFFFF
CHOICE_TASK_PROMPT = (
    "You are an autonomous exploration robot. Your goal is to map the environment "
    "efficiently and completely. Based on the provided map, which labeled frontier "
    "should you explore next to best achieve this goal? Please provide only the "
    "number of your chosen frontier."
)


def _env_flag(name: str, default: bool = True) -> bool:
    raw = os.getenv(name, "").strip().lower()
    if not raw:
        return default
    return raw not in {"0", "false", "no", "off"}


def _history_turns_cfg(node: "VlmNode") -> int:
    raw = os.getenv("VLM_CHOICE_HISTORY_TURNS")
    if raw is not None and str(raw).strip() != "":
        return int(raw)
    return int(getattr(node, "_history_turns", 30))


def build_choice_prompt(
    n: int,
    decision_index: int,
    *,
    include_map: bool = True,
    include_views: bool = True,
) -> str:
    parts = [f"Decision point {decision_index}. "]
    if include_map:
        parts.append(
            "Image 1 is the current top-down 2D occupancy map: white = free, black = "
            "obstacle, gray = unknown. The blue line is your path so far, green dots are "
            "places where you did a 360-degree scan, the red dot is you and the orange "
            f"arrow is your heading. Purple circles labeled 1 to {n} are the candidate "
            "frontiers (boundaries between known free space and unknown space). "
        )
        if include_views:
            parts.append(
                f"Images 2 to {n + 1} are camera views facing frontiers 1 to {n}, in order.\n\n"
            )
        else:
            parts.append(
                f"The frontiers are numbered 1 to {n} on the map, nearest first.\n\n"
            )
        task = CHOICE_TASK_PROMPT
    else:
        parts.append(
            f"Images 1 to {n} are camera views facing frontiers 1 to {n}, in order. "
            f"The frontiers are numbered 1 to {n} in the order of the camera views, "
            "nearest first.\n\n"
        )
        task = (
            "You are an autonomous exploration robot. Your goal is to map the environment "
            "efficiently and completely. Which labeled frontier should you explore next to "
            "best achieve this goal? Please provide only the number of your chosen frontier."
        )
    return "".join(parts) + task + f" Answer with one integer from 1 to {n}."


def parse_choice(text: str, n: int) -> int | None:
    for match in re.finditer(r"\d+", text or ""):
        value = int(match.group(0))
        if 1 <= value <= n:
            return value
    return None


class VlmNode(Node):
    def __init__(self) -> None:
        super().__init__("vlm_server")
        self._backend = get_backend()
        self._backend.validate()
        self._scores_pub = self.create_publisher(
            FrontierOpennessScores, "exploration/vlm/scores", 10
        )
        self._server = ActionServer(
            self,
            RateFrontierOpenness,
            "vlm/rate_frontiers",
            execute_callback=self.execute,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
        )
        self._history: list[dict] = []
        self._decisions = 0
        self._history_turns = int(os.getenv("VLM_CHOICE_HISTORY_TURNS", "30"))
        self._choice_log = os.getenv("VLM_CHOICE_LOG", "/data/vlm_choices.jsonl")
        self.get_logger().info(
            f"VLM openness server ready (backend={self._backend.name}, model={self._backend.model_label})"
        )

    def goal_callback(self, _goal_request: RateFrontierOpenness.Goal) -> GoalResponse:
        return GoalResponse.ACCEPT

    def cancel_callback(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _rate_one(self, frontier_id: int, image) -> tuple[int, int, str]:
        reasoning = ""
        try:
            response = self._backend.query(
                OPENNESS_PROMPT,
                [(f"Frontier {frontier_id}.", image)],
            )
            result = parse_openness_result(response)
            score = result.score
            reasoning = result.reasoning
        except Exception as exc:
            # Do NOT use score 0 — that marks the frontier fully_explored and
            # permanently drops it. Soft-fail to 1 so DFS can still try it.
            self.get_logger().error(
                f"Frontier {frontier_id} rating failed ({exc}); soft-fail score=1"
            )
            score = 1
            reasoning = f"rating failed: {exc}"
        self.get_logger().info(
            f"Frontier {frontier_id} openness score={score}"
            + (f" ({reasoning})" if reasoning else "")
        )
        return frontier_id, score, reasoning

    def execute(self, goal_handle):
        goal = goal_handle.request
        feedback = RateFrontierOpenness.Feedback()
        feedback.status = 0
        goal_handle.publish_feedback(feedback)

        if len(goal.images) != len(goal.frontier_ids):
            self.get_logger().error("RateFrontierOpenness goal size mismatch")
            goal_handle.abort()
            return RateFrontierOpenness.Result()

        feedback.status = 1
        goal_handle.publish_feedback(feedback)

        if MAP_IMAGE_ID in [int(f) for f in goal.frontier_ids]:
            return self._execute_choice(goal_handle, goal, feedback)

        scores_by_id: dict[int, int] = {}
        reasonings_by_id: dict[int, str] = {}
        # Ollama on a laptop cannot sustain 8 concurrent VL requests — that caused
        # mass Read timed out → fake score 0 → frontiers permanently dropped.
        max_workers = max(
            1,
            min(len(goal.images), int(os.getenv("VLM_MAX_WORKERS", "2"))),
        )
        with ThreadPoolExecutor(max_workers=max_workers) as pool:
            futures = [
                pool.submit(self._rate_one, int(fid), image)
                for fid, image in zip(goal.frontier_ids, goal.images)
            ]
            for future in as_completed(futures):
                frontier_id, score, reasoning = future.result()
                scores_by_id[frontier_id] = score
                reasonings_by_id[frontier_id] = reasoning
                # Stream partial scores so explore can early-nav on score >= 3.
                partial = FrontierOpennessScores()
                partial.frontier_ids = [int(frontier_id)]
                partial.scores = [int(score)]
                partial.reasonings = [str(reasoning)]
                self._scores_pub.publish(partial)

        feedback.status = 2
        goal_handle.publish_feedback(feedback)

        result = RateFrontierOpenness.Result()
        for fid in goal.frontier_ids:
            result.frontier_ids.append(int(fid))
            result.scores.append(int(scores_by_id[int(fid)]))
            result.reasonings.append(str(reasonings_by_id.get(int(fid), "")))
        goal_handle.succeed()
        return result


def _spawn_seed() -> str:
    try:
        with open("/data/spawn_seed.txt", encoding="utf-8") as fh:
            return fh.read().strip()
    except OSError:
        return ""


def _selected_brain() -> str:
    try:
        with open("/data/selected_brain.id", encoding="utf-8") as fh:
            return fh.read().strip()
    except OSError:
        return ""


def _redact_api_key(text: str) -> str:
    """Drop API keys from anything that might be logged. Never log the key."""
    if not text:
        return text
    names = ["GEMINI_API_KEY"]
    key_env = os.getenv("VLM_OPENAI_API_KEY_ENV", "OPENROUTER_API_KEY").strip() or "OPENROUTER_API_KEY"
    names.append(key_env)
    for name in names:
        key = os.getenv(name, "").strip()
        if key:
            text = text.replace(key, "<redacted>")
    text = re.sub(r"sk-[A-Za-z0-9_\-]+", "<redacted>", text)
    text = re.sub(r"Bearer\s+\S+", "Bearer <redacted>", text, flags=re.IGNORECASE)
    return text


def _execute_choice_impl(node: "VlmNode", goal_handle, goal, feedback):
    """One VLM choice per decision point (Aitha 2025, Sec. 3.3)."""
    ids = [int(f) for f in goal.frontier_ids]
    map_img = goal.images[ids.index(MAP_IMAGE_ID)]
    views = [(fid, img) for fid, img in zip(ids, goal.images) if fid != MAP_IMAGE_ID]
    n = len(views)
    node._decisions += 1
    include_map = _env_flag("VLM_CHOICE_INCLUDE_MAP", True)
    include_views = _env_flag("VLM_CHOICE_INCLUDE_VIEWS", True)
    if not include_map and not include_views:
        include_map = True
        node.get_logger().warning(
            "VLM_CHOICE_INCLUDE_MAP=0 and VLM_CHOICE_INCLUDE_VIEWS=0; sending the map"
        )
    prompt = build_choice_prompt(
        n, node._decisions, include_map=include_map, include_views=include_views
    )
    started = time.perf_counter()
    raw = ""
    error = ""
    choice = None
    query_chat = getattr(node._backend, "query_chat", None)
    getattr(node._backend, "reset_usage", lambda: None)()
    map_b64 = ""
    history_turns = _history_turns_cfg(node)
    history_to_send: list[dict] = [] if history_turns <= 0 else list(node._history)
    n_images_sent = 0
    try:
        if query_chat is not None:
            max_edge = int(os.getenv("VLM_LOCAL_MAX_EDGE", "512"))
            map_b64 = compressed_to_base64_jpeg(map_img, max_edge=max_edge)
            imgs: list[str] = []
            if include_map:
                imgs.append(map_b64)
            if include_views:
                imgs.extend(
                    compressed_to_base64_jpeg(img, max_edge=max_edge) for _, img in views
                )
            n_images_sent = len(imgs)
            raw = query_chat(history_to_send, prompt, images_b64=imgs,
                             num_predict=int(os.getenv("VLM_CHOICE_NUM_PREDICT", "24")))
        else:
            labeled: list = []
            image_no = 1
            if include_map:
                labeled.append((f"Image {image_no}: map.", map_img))
                image_no += 1
            if include_views:
                for i, (_, img) in enumerate(views):
                    labeled.append((f"Image {image_no}: frontier {i + 1}.", img))
                    image_no += 1
            n_images_sent = len(labeled)
            raw = node._backend.query(prompt, labeled)
        choice = parse_choice(raw, n)
    except Exception as exc:  # noqa: BLE001
        error = _redact_api_key(str(exc))
    raw = _redact_api_key(raw)
    latency = time.perf_counter() - started
    fallback = choice is None
    if fallback:
        choice = 1  # nearest (views are sorted nearest-first)
    chosen_id = views[choice - 1][0]
    # Persistent session memory: text of earlier turns (images not resent).
    # Session memory (thesis: persistent chat). The last VLM_CHOICE_HISTORY_IMAGES
    # turns keep their map image; older turns and all camera views are text only,
    # so the session fits num_ctx on a 6 GB laptop GPU.
    # VLM_CHOICE_HISTORY_TURNS=0 means no history is stored or sent.
    keep_imgs = int(os.getenv("VLM_CHOICE_HISTORY_IMAGES", "2"))
    if history_turns > 0:
        shown_map = include_map and keep_imgs > 0 and map_b64
        turn = {"role": "user", "content": (
            f"Decision point {node._decisions}: {n} candidate frontiers"
            + (" (map shown; camera views omitted from memory)." if shown_map
               else " (map and camera views omitted from memory).")
        )}
        if shown_map:
            turn["images"] = [map_b64]
        node._history.append(turn)
        node._history.append({"role": "assistant", "content": str(choice)})
        node._history = node._history[-2 * history_turns:]
        user_turns = [m for m in node._history if m["role"] == "user"]
        for m in user_turns[:-keep_imgs] if keep_imgs > 0 else user_turns:
            if m.pop("images", None) is not None:
                m["content"] = m["content"].replace("(map shown;", "(map and").replace(
                    "camera views omitted", "camera views omitted")
        if not include_map:
            for m in node._history:
                m.pop("images", None)
    record = {
        "t": time.time(), "seed": _spawn_seed(), "brain": _selected_brain(),
        "decision": node._decisions,
        "n_candidates": n, "choice": choice, "chosen_id": chosen_id,
        "fallback": fallback, "latency_s": round(latency, 3), "raw": raw[:200],
        "error": error[:200], "model": node._backend.model_label,
        "prompt_tokens": getattr(node._backend, "last_prompt_tokens", None),
        "history_turns_cfg": history_turns,
        "history_msgs_sent": len(history_to_send),
        "include_map": include_map,
        "include_views": include_views,
        "n_images_sent": n_images_sent,
    }
    usage = getattr(node._backend, "last_usage", None)
    if usage is not None or hasattr(node._backend, "last_retries"):
        # Cloud backends: token counts from usage metadata (thinking tokens bill as
        # output) and how many retries the call needed.
        usage = usage or {}
        record.update({
            "backend": node._backend.name,
            "input_tokens": usage.get("input_tokens", 0),
            "output_tokens": usage.get("output_tokens", 0),
            "thinking_tokens": usage.get("thinking_tokens", 0),
            "retries": getattr(node._backend, "last_retries", 0),
        })
    if hasattr(node._backend, "last_cost") and node._backend.last_cost is not None:
        record["cost"] = node._backend.last_cost
    if hasattr(node._backend, "last_latency_s") and node._backend.last_latency_s is not None:
        record["backend_latency_s"] = node._backend.last_latency_s
    decision = getattr(node._backend, "last_decision", None)
    if isinstance(decision, dict) and "probabilities" in decision and "confidence" in decision:
        # Decision 1 only. Other backends have no last_decision, so their records
        # stay as they were (no probabilities / confidence keys).
        probs = decision.get("probabilities") or {}
        record["probabilities"] = [round(float(probs.get(i, 0.0)), 4) for i in range(1, n + 1)]
        record["confidence"] = float(decision["confidence"])
    dump_n = int(os.getenv("VLM_CHOICE_DUMP_FIRST", "3"))
    if node._decisions <= dump_n:
        try:
            dump_dir = os.getenv("VLM_CHOICE_DUMP_DIR", "/data/vlm_debug")
            os.makedirs(dump_dir, exist_ok=True)
            stem = f"{dump_dir}/seed{record['seed'] or 'x'}_d{node._decisions}"
            with open(f"{stem}_map.jpg", "wb") as fh:
                fh.write(bytes(map_img.data))
            for i, (_, img) in enumerate(views):
                with open(f"{stem}_view{i + 1}.jpg", "wb") as fh:
                    fh.write(bytes(img.data))
        except OSError:
            pass
    try:
        with open(node._choice_log, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(record) + "\n")
    except OSError:
        pass
    node.get_logger().info(
        f"VLM_CHOICE decision={node._decisions} n={n} choice={choice} "
        f"id={chosen_id} fallback={fallback} latency_s={latency:.2f} raw={raw[:80]!r}"
    )
    result = RateFrontierOpenness.Result()
    partial = FrontierOpennessScores()
    for fid, _ in views:
        score = 5 if fid == chosen_id else 1
        reasoning = "vlm choice" if fid == chosen_id else ""
        result.frontier_ids.append(fid)
        result.scores.append(score)
        result.reasonings.append(reasoning)
        partial.frontier_ids.append(fid)
        partial.scores.append(score)
        partial.reasonings.append(reasoning)
    node._scores_pub.publish(partial)
    feedback.status = 2
    goal_handle.publish_feedback(feedback)
    goal_handle.succeed()
    return result


VlmNode._execute_choice = _execute_choice_impl


def main(args=None) -> None:
    rclpy.init(args=args)
    logger = rclpy.logging.get_logger("vlm_server")
    try:
        node = VlmNode()
    except (GeminiApiKeyError, GeminiBackendError, OllamaBackendError, RuntimeError, ValueError) as exc:
        logger.fatal(_redact_api_key(str(exc)))
        rclpy.shutdown()
        raise SystemExit(1) from exc
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
