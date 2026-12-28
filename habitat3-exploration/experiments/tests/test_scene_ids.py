"""Human-readable scene IDs map S01–S14 onto MP3D hashes."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
import yaml

_ROOT = Path(__file__).resolve().parents[2]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

from experiments.scene_ids import (  # noqa: E402
    SCENES,
    campaign_ids,
    campaign_scenes,
    scene_hash,
    scene_id,
    scene_label,
)

_EXPERIMENTS = Path(__file__).resolve().parents[1]
_YAML_PATH = _EXPERIMENTS / "scenes.yaml"
_MD_PATH = _EXPERIMENTS / "scenes.md"
_WAVE1_PATH = _EXPERIMENTS / "configs" / "wave1_icra.yaml"

SWAP_NOTE = (
    "swapped out 2026-12-27: largest-island spawn lands on a porch/terrace, "
    "not the indoor floor"
)

CAMPAIGN_ORDER = [
    ("S01", "twostory-family", "JmbYfDe2QKZ"),
    ("S02", "small-gym", "17DRP5sb8fy"),
    ("S04", "gym-threebed", "8WUmhLawc2A"),
    ("S06", "fourbed-baths", "sT4fr6TAbpF"),
    ("S07", "porch-lounge", "q9vSo1VnCiC"),
    ("S08", "fourbed-lounge", "JeFG25nYj2p"),
    ("S09", "fourbed-junk", "zsNo4HB9uLZ"),
    ("S10", "gym-halls", "mJXqzFtmKg4"),
    ("S11", "twostory-gameroom", "2azQ1b91cZZ"),
    ("S13", "utility-fivebed", "ac26ZMwG7aT"),
]
SWAPPED_OUT = [
    ("S03", "porch-duplex", "jh4fc5c5qoQ"),
    ("S05", "porch-ranch", "ARNzJeq3xxb"),
]
ALTERNATE_ORDER = [
    ("S12", "twostory-upgym", "ULsKaCPVFJR"),
    ("S14", "balcony-garage", "Vvot9Ly1tCj"),
]
ALL_SCENES = [
    ("S01", "twostory-family", "JmbYfDe2QKZ"),
    ("S02", "small-gym", "17DRP5sb8fy"),
    ("S03", "porch-duplex", "jh4fc5c5qoQ"),
    ("S04", "gym-threebed", "8WUmhLawc2A"),
    ("S05", "porch-ranch", "ARNzJeq3xxb"),
    ("S06", "fourbed-baths", "sT4fr6TAbpF"),
    ("S07", "porch-lounge", "q9vSo1VnCiC"),
    ("S08", "fourbed-lounge", "JeFG25nYj2p"),
    ("S09", "fourbed-junk", "zsNo4HB9uLZ"),
    ("S10", "gym-halls", "mJXqzFtmKg4"),
    ("S11", "twostory-gameroom", "2azQ1b91cZZ"),
    ("S12", "twostory-upgym", "ULsKaCPVFJR"),
    ("S13", "utility-fivebed", "ac26ZMwG7aT"),
    ("S14", "balcony-garage", "Vvot9Ly1tCj"),
]
CAMPAIGN_HASHES = [hash_ for _id, _nick, hash_ in CAMPAIGN_ORDER]
CAMPAIGN_IDS = [scene_id_key for scene_id_key, _nick, _hash in CAMPAIGN_ORDER]


def test_harness_positive_control():
    assert 1 + 1 == 2


def test_harness_negative_control():
    with pytest.raises(AssertionError):
        assert 1 == 2


def test_scenes_has_fourteen_entries_positive():
    assert len(SCENES) == 14


def test_scene_ids_hashes_nicknames_are_unique_positive():
    ids = [row["id"] for row in SCENES.values()]
    hashes = [row["hash"] for row in SCENES.values()]
    nicknames = [row["nickname"] for row in SCENES.values()]
    assert len(ids) == len(set(ids))
    assert len(hashes) == len(set(hashes))
    assert len(nicknames) == len(set(nicknames))


def test_scene_ids_and_nicknames_unchanged_positive():
    assert list(SCENES) == [scene_id_key for scene_id_key, _n, _h in ALL_SCENES]
    for scene_id_key, nickname, hash_ in ALL_SCENES:
        row = SCENES[scene_id_key]
        assert row["id"] == scene_id_key
        assert row["nickname"] == nickname
        assert row["hash"] == hash_
        assert row["label"] == f"{scene_id_key}-{nickname}"


def test_campaign_scenes_ten_in_campaign_order_positive():
    assert len(CAMPAIGN_ORDER) == 10
    for order, (scene_id_key, nickname, hash_) in enumerate(CAMPAIGN_ORDER, start=1):
        row = SCENES[scene_id_key]
        assert row["id"] == scene_id_key
        assert row["nickname"] == nickname
        assert row["hash"] == hash_
        assert row["label"] == f"{scene_id_key}-{nickname}"
        assert row["role"] == "campaign"
        assert row["campaign_order"] == order


def test_campaign_helpers_return_ten_hashes_and_ids_positive():
    assert campaign_scenes() == CAMPAIGN_HASHES
    assert campaign_ids() == CAMPAIGN_IDS
    assert len(campaign_scenes()) == 10
    assert len(campaign_ids()) == 10


def test_campaign_helpers_exclude_swapped_and_alternate_negative():
    hashes = set(campaign_scenes())
    ids = set(campaign_ids())
    for scene_id_key, _nickname, hash_ in SWAPPED_OUT + ALTERNATE_ORDER:
        assert hash_ not in hashes
        assert scene_id_key not in ids


def test_swapped_out_scenes_have_note_positive():
    swapped = [row for row in SCENES.values() if row["role"] == "swapped_out"]
    assert len(swapped) == 2
    for scene_id_key, nickname, hash_ in SWAPPED_OUT:
        row = SCENES[scene_id_key]
        assert row["nickname"] == nickname
        assert row["hash"] == hash_
        assert row["role"] == "swapped_out"
        assert row["note"] == SWAP_NOTE
        assert row.get("campaign_order") in (None,)


def test_alternate_scenes_s12_and_s14_positive():
    alternates = [row for row in SCENES.values() if row["role"] == "alternate"]
    assert len(alternates) == 2
    for scene_id_key, nickname, hash_ in ALTERNATE_ORDER:
        row = SCENES[scene_id_key]
        assert row["id"] == scene_id_key
        assert row["nickname"] == nickname
        assert row["hash"] == hash_
        assert row["label"] == f"{scene_id_key}-{nickname}"
        assert row["role"] == "alternate"
        assert row.get("campaign_order") in (None,)


def test_role_counts_are_ten_two_two_positive():
    roles = [row["role"] for row in SCENES.values()]
    assert roles.count("campaign") == 10
    assert roles.count("swapped_out") == 2
    assert roles.count("alternate") == 2


def test_s02_notable_rooms_says_smallest_of_campaign_positive():
    text = SCENES["S02"]["notable_rooms"]
    assert text.startswith("smallest of the 10 campaign scenes;")
    assert "smallest scene;" not in text


def test_s03_is_not_campaign_negative():
    assert SCENES["S03"]["role"] != "campaign"
    assert SCENES["S05"]["role"] != "campaign"
    assert "jh4fc5c5qoQ" not in campaign_scenes()
    assert "ARNzJeq3xxb" not in campaign_scenes()


def test_scene_hash_accepts_id_nickname_label_and_hash_positive():
    expected = "jh4fc5c5qoQ"
    assert scene_hash("S03") == expected
    assert scene_hash("s03") == expected
    assert scene_hash("S03-porch-duplex") == expected
    assert scene_hash("porch-duplex") == expected
    assert scene_hash("jh4fc5c5qoQ") == expected


def test_scene_hash_unknown_raises_keyerror_negative():
    with pytest.raises(KeyError):
        scene_hash("not-a-scene")
    with pytest.raises(KeyError):
        scene_hash("S99")
    with pytest.raises(KeyError):
        scene_hash("")


def test_scene_id_and_label_round_trip_positive():
    for scene_id_key, nickname, hash_ in ALL_SCENES:
        assert scene_id(hash_) == scene_id_key
        assert scene_label(hash_) == f"{scene_id_key}-{nickname}"
        assert scene_hash(scene_id(hash_)) == hash_
        assert scene_hash(scene_label(hash_)) == hash_
        assert scene_id(scene_hash(nickname)) == scene_id_key


def test_unknown_hash_returned_unchanged_negative():
    unknown = "zzzzUnknownHash"
    assert scene_id(unknown) == unknown
    assert scene_label(unknown) == unknown


def test_yaml_matches_python_dict_positive():
    payload = yaml.safe_load(_YAML_PATH.read_text(encoding="utf-8"))
    rows = payload["scenes"] if isinstance(payload, dict) else payload
    assert len(rows) == 14
    by_id = {row["id"]: row for row in rows}
    assert set(by_id) == set(SCENES)
    for scene_id_key, py_row in SCENES.items():
        yaml_row = by_id[scene_id_key]
        for field in (
            "id",
            "nickname",
            "label",
            "hash",
            "floors",
            "reachable_m2",
            "notable_rooms",
            "role",
        ):
            assert yaml_row[field] == py_row[field]
        assert yaml_row.get("campaign_order") == py_row.get("campaign_order")
        assert yaml_row.get("note") == py_row.get("note")


def test_scenes_md_contains_every_id_hash_role_and_order_positive():
    text = _MD_PATH.read_text(encoding="utf-8")
    for scene_id_key, _nickname, hash_ in ALL_SCENES:
        assert scene_id_key in text
        assert hash_ in text
        assert SCENES[scene_id_key]["role"] in text
    assert "smallest of the 10 campaign scenes;" in text
    assert "smallest scene;" not in text
    assert "role" in text.lower()
    assert "campaign order" in text.lower()
    for order, (scene_id_key, _nickname, hash_) in enumerate(CAMPAIGN_ORDER, start=1):
        assert f"| {scene_id_key} |" in text
        row_line = next(
            line for line in text.splitlines() if line.startswith(f"| {scene_id_key} |")
        )
        assert hash_ in row_line
        assert "campaign" in row_line
        assert f"| {order} |" in row_line or row_line.rstrip().endswith(f"| {order} |")


def test_scenes_md_explains_swap_positive():
    text = _MD_PATH.read_text(encoding="utf-8")
    assert "jh4fc5c5qoQ" in text
    assert "ARNzJeq3xxb" in text
    assert "2azQ1b91cZZ" in text
    assert "ac26ZMwG7aT" in text
    lowered = text.lower()
    assert "swap" in lowered
    assert "porch" in lowered or "terrace" in lowered


def test_campaign_scenes_match_wave1_icra_yaml_positive():
    payload = yaml.safe_load(_WAVE1_PATH.read_text(encoding="utf-8"))
    assert payload["scenes"] == campaign_scenes()
    assert payload["scenes"] == CAMPAIGN_HASHES


def test_wave1_icra_yaml_omits_swapped_out_hashes_negative():
    payload = yaml.safe_load(_WAVE1_PATH.read_text(encoding="utf-8"))
    scenes = payload["scenes"]
    assert "jh4fc5c5qoQ" not in scenes
    assert "ARNzJeq3xxb" not in scenes
    assert "ULsKaCPVFJR" not in scenes
    assert "Vvot9Ly1tCj" not in scenes
    assert len(scenes) == 10
