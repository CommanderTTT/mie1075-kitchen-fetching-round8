# Native Ubuntu host experiments: questions and answers

This is a summary of experiment results. It is not a conversation record. Each question is the question that one step of the experiments had to answer. The numbers come from the experiment records of the F3 code line, branch `integration/native-all` (`docs/EXPERIMENTS.md`, `docs/PIPELINE_STAGE_AUDIT.md`, `docker/native/RUNS.md`, `docs/benchmark/`). The experiments ran on 2026-12-09, 12-10 and 12-22. They are not part of the 18 formal Round 8 missions.

---

## 1. Why the unmodified system did not run

**Q1: With unmodified F3 on this host, grasp planning for the salt jar fails IK on all 10 seeds. What is the cause?**

A: The base camera point cloud is stamped with the wrist camera frame. `realsense_d435.xacro` hard-codes `gz_frame_id` as `wrist_camera_link` for every camera instance. MoveIt therefore places the base camera points at the wrist camera pose. Only 13% of the occupied octomap voxels lie on real geometry. The rest are below the floor, above the walls, or in the approach corridor of the arm.

**Q2: How was it shown that the octomap is the cause, and not something else?**

A: Four other causes were ruled out first, and then the IK was replayed offline.

- Package versions: with exactly the ROS packages that F3 recorded, the result is the same.
- Rendering: the depth images of the two rendering paths are bit-identical. The lidar ranges differ from the true geometry by a median of −1.3 mm.
- Perception: the salt jar position is accurate to about 3 mm.
- Docking offset: the base stops about 2 cm short of its goal. This is by design.
- Offline replay of the grasp IK on the saved scene: 0 of 10 seeds have a solution with the octomap, and 10 of 10 without it.

**Q3: Does correcting the camera frame solve the problem?**

A: Not completely. With the corrected frame, the salt jar and the mustard bottle were delivered. But the octomap is now real, and the tea box release was blocked by a real voxel 2.6 cm away. The tuned place clearances hold only when the octomap does not constrain planning.

**Q4: What was used in the end?**

A: The move_group octomap gets no input topic. The robot description stays byte-identical to F3. The result is 2 passes in 3 runs (one on layout A, one on layout B). This avoids the defect. It does not fix it.

**Q5: Then why does F3 pass on WSL?**

A: Most likely because the octomap there was empty in practice. This is an inference and has not been confirmed. A scene snapshot from WSL would confirm it.

---

## 2. Why perception timed out

**Q6: After the branches were merged, missions failed at the mustard bottle or the tea box with "invalid detection". Why?**

A: Perception acquisition took longer than its 12 s limit. The perception node looks up the transform `base_link → wrist camera` with a zero timeout and reports `TF_UNAVAILABLE` when the transform is not there yet. On this host's GPU, camera frames arrive before the joint-state TF: 980 of 1168 wrist camera messages had a stamp newer than the newest joint state at that moment (4.6 ms ahead on average, 231 ms at most).

**Q7: What was changed, and what was the effect?**

A: A frame that is blocked by a missing transform is retried and is not dropped. Acquisition time per object went from a mean of 5.3 s (12.6 s at most) back to 2.4–3.1 s. This matches the 2.6–3.8 s on WSL.

**Q8: What is the success rate with both fixes?**

A: 2 passes in 4 runs (A 1 of 2, B 1 of 2). Both failures stopped at laser/map localization checks: one AMCL drift of about 0.5 m, and one under-constrained dock fit. Perception and planning caused no more failures.

---

## 3. Localization

**Q9: Why was AMCL off by 0.4 m?**

A: The main cause is the map. `stage3_localization.pgm` drew furniture as filled blocks. A laser beam that ends inside a block costs nothing in the likelihood field, so the pose estimate slides towards the counters. In addition, the sensor model used `sigma_hit` 0.2 for a lidar with 0.01 m accuracy on a map with 0.025 m cells.

**Q10: Is tuning the AMCL parameters enough?**

A: No. One recorded bag with 16 Nav2 arrivals was replayed offline and compared with Gazebo truth:

| AMCL setup | Arrival error, mean / max (m) |
|---|---|
| Mission setup | 0.419 / 0.531 |
| Filled map, tuned parameters | 0.368 / 0.516 |
| Surface map, stock parameters | 0.095 / 0.218 |
| Surface map + sensor model | 0.045 / 0.101 |
| Same + 0.05 update thresholds (chosen) | 0.028 / 0.039 |

Tuning alone changes the mean from 0.419 to 0.368. A map that contains only the surfaces gives 0.095.

**Q11: What is the effect in the full simulation?**

A: The Nav2 arrival error went from 0.39–0.44 m to 0.07–0.08 m. Mission time went from 976–1130 s to 785–810 s (simulation time, 17–31% less). All 3 completed missions pass. Navigation and docking get faster. The time of the arm and perception steps does not change.

**Q12: Are the new map and parameters enough?**

A: No. The behaviour tree must change too. With an accurate pose, the parking leg of Nav2 drives to within 1–7 cm of the counter. Nav2 now stops at the approach pose 0.35 m away, and laser docking does the rest. Laser docking and its safety checks are unchanged.

**Q13: Should the other stages be optimized as well?**

A: Each stage was measured, and each was kept.

| Stage | Measurement | Reason to keep it |
|---|---|---|
| Docking | 54–137 s per dock | A better start pose makes it faster with no code change. Continuous-motion docking would change a safety design |
| Base placement | Fixed poses, no search time | No time to gain |
| Grasp and place planning | 3.1–9.9 s per object | At most about 2% of the mission time |
| Arm motion | About 235 s per mission | The velocity scale is set by payload limits |
| Orchestration | Fixed holds of 10 s × 3 + 20 s | The holds are acceptance windows |

---

## 4. Perception benchmark

**Q14: Is YOLO better than the classical HSV method?**

A: YOLO alone is worse (120 scenes, paired comparison). The success rate is lower by 0.33 for the salt jar and by 0.31 for the mustard bottle. The 2-D detection is not the problem: the box hits the mustard bottle in 59 of 60 scenes. The whole box includes counter pixels, and the geometry checks then reject the depth fit.

**Q15: How does YOLO perform under conditions it has not seen?**

A: The 2-D hit rate for the salt jar drops from 52 of 60 to 33 of 60. The old weights were trained on 40 images (32 for training, 8 for validation).

**Q16: What is the weakness of the classical method?**

A: Colour collision. On the red counter the mustard bottle is found in 0 of 10 scenes, because the orange hue range covers the counter.

**Q17: Which combination is best?**

A: The cascade: the classical method runs first, and the HSV pixels inside the YOLO box are used only when it returns no valid pose. The cascade lost no scene that the classical method solved. For the mustard bottle under novel conditions, the success rate rises by 0.22 (95% interval +0.12 to +0.33, McNemar p = 2e-4). Both branches already existed in F3, so no new code was needed.

**Q18: Did any method report success with a wrong position?**

A: No. The count is 0 for every method. When the geometry checks fail, the result is a rejection and not a wrong position.

**Q19: How much does a retrained model add?**

A: A YOLO11n-seg model with three classes was trained on 800 domain-randomized Gazebo scenes (2800 training images, labels from the instance-segmentation sensor, 33 minutes of training). Correct poses (familiar / novel, 60 scenes each):

| Object | F3 classical | Old YOLO | `cascade_seg` |
|---|---|---|---|
| Salt jar | 52 / 54 | 41 / 25 | 59 / 60 |
| Mustard bottle | 56 / 46 | 32 / 33 | 59 / 60 |

**Q20: Does this hold on frames from real missions?**

A: Yes. The wrist camera frames saved in earlier missions were replayed. For the far view of the salt jar, the route used in the mission was correct in 46 of 242 frames, the classical method in 177 of 242, and `cascade_seg` in 240 of 242. All methods gave 0 wrong poses.

---

## 5. Tea box

**Q21: Why was the tea box correct in only about 50% of scenes?**

A: The problem is the cuboid fit, not detection. The original fit accepts only a head-on view of the 50 mm wide face, which is about half of all yaw angles.

**Q22: What was changed?**

A: An L-shape fit: it uses all visible side faces and the known 50 × 40 mm footprint. Along each axis, the centre comes only from a visible edge. The tea box goes from 32 / 29 to 56 / 52, and to 58 / 54 with the cascade.

**Q23: Was the first set of results wrong?**

A: Yes. The first version scored the tea box by XY only. With yaw scoring, 14 of its 109 "correct" poses had a yaw error of 90°, because the two yaw hypotheses had equal scores. The fit now decides such a tie only on clear face-length evidence. Otherwise it reports `BOX_YAW_AMBIGUOUS`. The numbers above are from the re-run after this correction.

**Q24: Did the new fit cause problems in the mission?**

A: Once. The first version took 130–180 ms. The scene guard runs the localizer every 0.25 s on the same single-threaded executor, and the planning-scene acknowledgement then aged past its 0.5 s limit. After the yaw search was made faster (about 9 ms), the problem was gone. No later mission failure came from a perception error.

---

## 6. Base path planner

**Q25: Is Smac Hybrid A\* better than NavFn A\*?**

A: Not on this map. All three planners (Smac 2D is the third) solved all 60 start-goal pairs. Hybrid A\* paths are longer by a median of 0.30 m on the mission legs and 0.22 m on the random pairs. On the mission legs its mean heading change is 4.90 rad, against 0.67 rad for NavFn.

**Q26: Why?**

A: The MiR base is a differential drive and can turn in place. It does not need the minimum turning radius that Hybrid A\* enforces. On this map the constraint adds path length and turning, and it finds no path that NavFn misses. The missions keep NavFn A\*.

**Q27: What are the limits of this comparison?**

A: Only the planned paths were compared; no path was driven. There is one map with wide aisles and no dynamic obstacles. Hybrid A\* was tried with one motion model and one turning radius and was not tuned.

---

## 7. Integrated version

**Q28: What is the mission success rate with the new AMCL setup and `cascade_seg` together?**

A: 15 strict passes in 20 valid missions.

| Setup | Layout A | Layout B |
|---|---|---|
| Default perception | 4 / 5 | 3 / 5 |
| `cascade_seg` | 5 / 5 | 3 / 5 |

The 18 completed missions took 810–857 s (simulation time).

**Q29: What caused the 5 failures?**

A: In 3 of them all three objects were placed, and the mission failed only the order check `loaded_profile_precedes_Nav2_goal`. The other 2 stopped during the third transfer. Their cause was not analysed.

**Q30: Does `cascade_seg` raise the mission success rate?**

A: This cannot be said. Each cell has only 5 runs. The runs show that the route works in the mission, and that the accepted poses agree with the baseline within 4 mm.

---

## 8. Platform and experiment practice

**Q31: Why did the simulation stall for 0.3–1.8 s at whole simulated seconds?**

A: A timing plugin appended to a file on an NTFS disk (FUSE mount) from the simulation thread. The stalls disappeared when the evidence directory was moved to tmpfs.

**Q32: Why is the simulation paced?**

A: Without pacing the real-time factor is 1.32. F3 was validated at 0.66–0.69. At the higher rate the laser/map fit reports an uncertain result, so the simulation is paced to 0.68.

**Q33: Why is only one simulation run at a time?**

A: 12 of the first 35 runs were lost or made unclean by a second simulation, by host memory, or by a start-up timeout. One Gazebo crash and one stop by the memory guard happened while another job was running.

**Q34: How are start-up failures handled?**

A: On the first cold start of a new image, the ROS domain probe or a Nav2 lifecycle response sometimes times out. Such a run is not counted as a sample and is started again.

---

## 9. Open questions

**Q35: What is not finished?**

A:
- The correct fix for the camera frame (correct the frame and re-tune the place clearances) was not done.
- The cause of the two failures during the third transfer (`ics_b5`, `int_b7`) was not examined.
- For the 3 failures on the order check, it was not examined whether the check is too strict or the timing is really wrong.
- Only 2 layouts and 1 start pose were used.
- The perception benchmark tests only the far, first view and has no sensor noise. The randomization ranges of the new training set cover the "novel" conditions, so that split is not unseen for the new model.
- The AMCL replay used one bag from layout A.
