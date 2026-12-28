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
    scene_hash,
    scene_id,
    scene_label,
)

_EXPERIMENTS = Path(__file__).resolve().parents[1]
_YAML_PATH = _EXPERIMENTS / "scenes.yaml"
_MD_PATH = _EXPERIMENTS / "scenes.md"

CAMPAIGN_ORDER = [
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
]
ALTERNATE_ORDER = [
    ("S11", "twostory-gameroom", "2azQ1b91cZZ"),
    ("S12", "twostory-upgym", "ULsKaCPVFJR"),
    ("S13", "utility-fivebed", "ac26ZMwG7aT"),
    ("S14", "balcony-garage", "Vvot9Ly1tCj"),
]
ALL_SCENES = CAMPAIGN_ORDER + ALTERNATE_ORDER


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


def test_campaign_scenes_s01_to_s10_in_order_positive():
    campaign_ids = [f"S{i:02d}" for i in range(1, 11)]
    assert list(SCENES)[:10] == campaign_ids
    for scene_id_key, nickname, hash_ in CAMPAIGN_ORDER:
        row = SCENES[scene_id_key]
        assert row["id"] == scene_id_key
        assert row["nickname"] == nickname
        assert row["hash"] == hash_
        assert row["label"] == f"{scene_id_key}-{nickname}"
        assert row["role"] == "campaign"


def test_alternate_scenes_s11_to_s14_positive():
    alternate_ids = [f"S{i:02d}" for i in range(11, 15)]
    assert list(SCENES)[10:] == alternate_ids
    for scene_id_key, nickname, hash_ in ALTERNATE_ORDER:
        row = SCENES[scene_id_key]
        assert row["id"] == scene_id_key
        assert row["nickname"] == nickname
        assert row["hash"] == hash_
        assert row["label"] == f"{scene_id_key}-{nickname}"
        assert row["role"] == "alternate"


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


def test_scenes_md_contains_every_id_and_hash_positive():
    text = _MD_PATH.read_text(encoding="utf-8")
    for scene_id_key, _nickname, hash_ in ALL_SCENES:
        assert scene_id_key in text
        assert hash_ in text
