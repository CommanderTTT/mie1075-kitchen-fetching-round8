# Round 8 recorded results

Run this command from the repository root with Python 3.8 or later.

```sh
python3 team_results/verify.py
```

The script checks all three CSV files against SHA256SUMS, checks the attempt and pair identifiers and recomputes the recorded outcomes. It runs offline and does not start ROS or Gazebo.

| Measure | Recorded value |
| --- | --- |
| Core missions passing strict physical acceptance | 17 of 18 (94.44%) |
| Repeat missions passing strict physical acceptance | 6 of 6 |
| Pairs passing with matching seed and settled fixture | 6 of 6 |
| Failed core mission and stage | OBJ01, PLAN_KITCHEN_GRASP |

The six repeats reuse selected test conditions. Keep them separate from the 18 core cases. In OBJ01 the planner could not find a connected grasp, lift and transport path. Blank object measurements are unavailable values.

For the 17 successful core missions, mean placement errors were 4.94 mm for the salt jar, 7.89 mm for the mustard bottle and 2.68 mm for the tea box. Each mean uses 17 accepted placements. The calculation converts metres to millimetres before rounding.

## Data sources

The three extracts use selected fields from MISSION_RESULTS.csv, OBJECT_RESULTS.csv and REPEAT_PAIRS.csv under the Round 8 report's tables directory. The 24 recorded outcomes were checked against the full_continuous_strict_success field of each attempt's physical_acceptance_final_v1.json when these extracts were prepared. Each receipt_sha256 is the digest of that original JSON file. The receipts are kept in the original report archive. The local script checks the extracts and cannot independently reassess the original physical traces.

The recorded control source was `a3a3d1433ba981b808213a211960741adcc1fa6b`. The independent evaluator SHA-256 was `13eb5f9147be8a094ca892f0175de390e4ae2bc4863586ec9bcab443cfa915fc`. These identifiers describe the recorded experiment. A new demonstration has its own run ID and result.
