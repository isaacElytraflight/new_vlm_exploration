# Benchmark scene IDs

Matterport3D scene hashes are hard to remember, so each JR-11 benchmark house has a short ID (`S01` … `S14`) and a nickname. The final campaign is 10 scenes in campaign order: `S01`, `S02`, `S04`, `S06`, `S07`, `S08`, `S09`, `S10`, `S11`, `S13`. On 2026-12-27, `S03` (`jh4fc5c5qoQ`) and `S05` (`ARNzJeq3xxb`) were swapped out because the largest-island spawn lands on a porch/terrace rather than the indoor floor; they were replaced by indoor scenes `S11` (`2azQ1b91cZZ`) and `S13` (`ac26ZMwG7aT`). `S12` and `S14` remain alternates.

Helpers live in `experiments/scene_ids.py`: `scene_hash` accepts an ID, nickname, label (`S03-porch-duplex`), or raw hash; `scene_id` and `scene_label` map a hash back. `campaign_scenes()` returns the 10 campaign hashes in campaign order, and `campaign_ids()` returns the matching IDs. Print this table with `python3 -m experiments.scene_ids` from `habitat3-exploration/`.

Room notes come from MP3D `.house` L/R records. `reachable m²` is spawn-reachable navigable area from the offline navmesh check after commit 0201f01.

| ID | nickname | hash | floors | reachable m² | notable rooms | role | campaign order |
|---|---|---|---|---|---|---|---|
| S01 | twostory-family | JmbYfDe2QKZ | 2 | 65.9 | ground floor: familyroom×2, dining×2, living, lounge, office, kitchen; upstairs bedrooms×3 | campaign | 1 |
| S02 | small-gym | 17DRP5sb8fy | 1 | 50.6 | smallest of the 10 campaign scenes; 1 bedroom, gym, living, familyroom, dining, kitchen | campaign | 2 |
| S03 | porch-duplex | jh4fc5c5qoQ | 1 | 36.4 | porch×3; kitchen×2, living×2, bedroom×2, entryway×2, laundry×2, office | swapped_out |  |
| S04 | gym-threebed | 8WUmhLawc2A | 1 | 128.5 | bedroom×3, bathroom×4, gym, dining×2, office | campaign | 3 |
| S05 | porch-ranch | ARNzJeq3xxb | 1 | 101.5 | porch×6, bedroom×3, familyroom, office | swapped_out |  |
| S06 | fourbed-baths | sT4fr6TAbpF | 1 | 129.4 | bedroom×4, bathroom×5, toilet×2, hallway×4 | campaign | 4 |
| S07 | porch-lounge | q9vSo1VnCiC | 1 | 195.7 | porch×4, hallway×5, bedroom×3, lounge | campaign | 5 |
| S08 | fourbed-lounge | JeFG25nYj2p | 1 | 152.6 | bedroom×4, hallway×5, lounge, office, familyroom | campaign | 6 |
| S09 | fourbed-junk | zsNo4HB9uLZ | 1 | 110.4 | bedroom×4, bathroom×3, junk×3, office | campaign | 7 |
| S10 | gym-halls | mJXqzFtmKg4 | 1 | 120.9 | hallway×5, bathroom×5, gym, bedroom×3, dining×2 | campaign | 8 |
| S11 | twostory-gameroom | 2azQ1b91cZZ | 2 | 228.6 | rec/game room, familyroom×2, dining×2; upstairs bedroom, office | campaign | 9 |
| S12 | twostory-upgym | ULsKaCPVFJR | 2 | 93.7 | ground floor bedroom×2, closet×3; upstairs gym, office, bedroom | alternate |  |
| S13 | utility-fivebed | ac26ZMwG7aT | 1 | 302.4 | bedroom×5, bathroom×7, utility×3, familyroom×2 | campaign | 10 |
| S14 | balcony-garage | Vvot9Ly1tCj | 1 | 6.1 | balcony×5, garage×2, bedroom×3 (spawn lands on a small island with the default 1.0 m band) | alternate |  |
