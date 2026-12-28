"""Human-readable IDs for the JR-11 Matterport3D benchmark scenes.

The final campaign is 10 scenes (S01, S02, S04, S06–S11, S13) in
``campaign_order``. S03 and S05 were swapped out on 2026-12-27 because the
largest-island spawn lands on a porch/terrace. S12 and S14 remain alternates.
``reachable_m2`` is spawn-reachable navigable area from the offline navmesh
check after commit 0201f01. Room counts come from MP3D ``.house`` L/R records.
"""

from __future__ import annotations

from typing import Any

SWAP_NOTE = (
    "swapped out 2026-12-27: largest-island spawn lands on a porch/terrace, "
    "not the indoor floor"
)

SCENES: dict[str, dict[str, Any]] = {
    "S01": {
        "id": "S01",
        "nickname": "twostory-family",
        "label": "S01-twostory-family",
        "hash": "JmbYfDe2QKZ",
        "floors": 2,
        "reachable_m2": 65.9,
        "notable_rooms": (
            "ground floor: familyroom×2, dining×2, living, lounge, office, "
            "kitchen; upstairs bedrooms×3"
        ),
        "role": "campaign",
        "campaign_order": 1,
    },
    "S02": {
        "id": "S02",
        "nickname": "small-gym",
        "label": "S02-small-gym",
        "hash": "17DRP5sb8fy",
        "floors": 1,
        "reachable_m2": 50.6,
        "notable_rooms": (
            "smallest of the 10 campaign scenes; 1 bedroom, gym, living, "
            "familyroom, dining, kitchen"
        ),
        "role": "campaign",
        "campaign_order": 2,
    },
    "S03": {
        "id": "S03",
        "nickname": "porch-duplex",
        "label": "S03-porch-duplex",
        "hash": "jh4fc5c5qoQ",
        "floors": 1,
        "reachable_m2": 36.4,
        "notable_rooms": (
            "porch×3; kitchen×2, living×2, bedroom×2, entryway×2, laundry×2, office"
        ),
        "role": "swapped_out",
        "campaign_order": None,
        "note": SWAP_NOTE,
    },
    "S04": {
        "id": "S04",
        "nickname": "gym-threebed",
        "label": "S04-gym-threebed",
        "hash": "8WUmhLawc2A",
        "floors": 1,
        "reachable_m2": 128.5,
        "notable_rooms": "bedroom×3, bathroom×4, gym, dining×2, office",
        "role": "campaign",
        "campaign_order": 3,
    },
    "S05": {
        "id": "S05",
        "nickname": "porch-ranch",
        "label": "S05-porch-ranch",
        "hash": "ARNzJeq3xxb",
        "floors": 1,
        "reachable_m2": 101.5,
        "notable_rooms": "porch×6, bedroom×3, familyroom, office",
        "role": "swapped_out",
        "campaign_order": None,
        "note": SWAP_NOTE,
    },
    "S06": {
        "id": "S06",
        "nickname": "fourbed-baths",
        "label": "S06-fourbed-baths",
        "hash": "sT4fr6TAbpF",
        "floors": 1,
        "reachable_m2": 129.4,
        "notable_rooms": "bedroom×4, bathroom×5, toilet×2, hallway×4",
        "role": "campaign",
        "campaign_order": 4,
    },
    "S07": {
        "id": "S07",
        "nickname": "porch-lounge",
        "label": "S07-porch-lounge",
        "hash": "q9vSo1VnCiC",
        "floors": 1,
        "reachable_m2": 195.7,
        "notable_rooms": "porch×4, hallway×5, bedroom×3, lounge",
        "role": "campaign",
        "campaign_order": 5,
    },
    "S08": {
        "id": "S08",
        "nickname": "fourbed-lounge",
        "label": "S08-fourbed-lounge",
        "hash": "JeFG25nYj2p",
        "floors": 1,
        "reachable_m2": 152.6,
        "notable_rooms": "bedroom×4, hallway×5, lounge, office, familyroom",
        "role": "campaign",
        "campaign_order": 6,
    },
    "S09": {
        "id": "S09",
        "nickname": "fourbed-junk",
        "label": "S09-fourbed-junk",
        "hash": "zsNo4HB9uLZ",
        "floors": 1,
        "reachable_m2": 110.4,
        "notable_rooms": "bedroom×4, bathroom×3, junk×3, office",
        "role": "campaign",
        "campaign_order": 7,
    },
    "S10": {
        "id": "S10",
        "nickname": "gym-halls",
        "label": "S10-gym-halls",
        "hash": "mJXqzFtmKg4",
        "floors": 1,
        "reachable_m2": 120.9,
        "notable_rooms": "hallway×5, bathroom×5, gym, bedroom×3, dining×2",
        "role": "campaign",
        "campaign_order": 8,
    },
    "S11": {
        "id": "S11",
        "nickname": "twostory-gameroom",
        "label": "S11-twostory-gameroom",
        "hash": "2azQ1b91cZZ",
        "floors": 2,
        "reachable_m2": 228.6,
        "notable_rooms": (
            "rec/game room, familyroom×2, dining×2; upstairs bedroom, office"
        ),
        "role": "campaign",
        "campaign_order": 9,
    },
    "S12": {
        "id": "S12",
        "nickname": "twostory-upgym",
        "label": "S12-twostory-upgym",
        "hash": "ULsKaCPVFJR",
        "floors": 2,
        "reachable_m2": 93.7,
        "notable_rooms": (
            "ground floor bedroom×2, closet×3; upstairs gym, office, bedroom"
        ),
        "role": "alternate",
        "campaign_order": None,
    },
    "S13": {
        "id": "S13",
        "nickname": "utility-fivebed",
        "label": "S13-utility-fivebed",
        "hash": "ac26ZMwG7aT",
        "floors": 1,
        "reachable_m2": 302.4,
        "notable_rooms": "bedroom×5, bathroom×7, utility×3, familyroom×2",
        "role": "campaign",
        "campaign_order": 10,
    },
    "S14": {
        "id": "S14",
        "nickname": "balcony-garage",
        "label": "S14-balcony-garage",
        "hash": "Vvot9Ly1tCj",
        "floors": 1,
        "reachable_m2": 6.1,
        "notable_rooms": (
            "balcony×5, garage×2, bedroom×3 (spawn lands on a small island "
            "with the default 1.0 m band)"
        ),
        "role": "alternate",
        "campaign_order": None,
    },
}

_BY_HASH = {row["hash"]: row for row in SCENES.values()}
_BY_NICKNAME = {row["nickname"]: row for row in SCENES.values()}
_BY_LABEL = {row["label"]: row for row in SCENES.values()}
_BY_ID_LOWER = {row["id"].lower(): row for row in SCENES.values()}
_BY_LABEL_LOWER = {row["label"].lower(): row for row in SCENES.values()}


def scene_hash(id_or_nickname_or_hash: str) -> str:
    """Return the MP3D hash for an ID, nickname, label, or raw hash.

    Accepts ``S03``, ``s03``, ``S03-porch-duplex``, ``porch-duplex``, or the
    raw hash. Raises ``KeyError`` for anything else.
    """
    key = id_or_nickname_or_hash.strip()
    if key in _BY_HASH:
        return key
    row = (
        _BY_ID_LOWER.get(key.lower())
        or _BY_LABEL.get(key)
        or _BY_LABEL_LOWER.get(key.lower())
        or _BY_NICKNAME.get(key)
    )
    if row is None:
        raise KeyError(id_or_nickname_or_hash)
    return row["hash"]


def scene_id(hash: str) -> str:
    """Return ``S03`` for a known hash, or the hash unchanged."""
    row = _BY_HASH.get(hash)
    if row is None:
        return hash
    return row["id"]


def scene_label(hash: str) -> str:
    """Return ``S03-porch-duplex`` for a known hash, or the hash unchanged."""
    row = _BY_HASH.get(hash)
    if row is None:
        return hash
    return row["label"]


def _campaign_rows() -> list[dict[str, Any]]:
    rows = [row for row in SCENES.values() if row["role"] == "campaign"]
    rows.sort(key=lambda row: row["campaign_order"])
    return rows


def campaign_scenes() -> list[str]:
    """Return the 10 campaign hashes in campaign_order."""
    return [row["hash"] for row in _campaign_rows()]


def campaign_ids() -> list[str]:
    """Return the 10 campaign IDs in campaign_order."""
    return [row["id"] for row in _campaign_rows()]


def markdown_table() -> str:
    """Markdown table of every scene, matching ``scenes.md``."""
    lines = [
        "| ID | nickname | hash | floors | reachable m² | notable rooms | role | campaign order |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for row in SCENES.values():
        order = row.get("campaign_order")
        order_cell = "" if order is None else str(order)
        lines.append(
            f"| {row['id']} | {row['nickname']} | {row['hash']} | "
            f"{row['floors']} | {row['reachable_m2']} | {row['notable_rooms']} | "
            f"{row['role']} | {order_cell} |"
        )
    return "\n".join(lines)


def main() -> None:
    print(markdown_table())


if __name__ == "__main__":
    main()
