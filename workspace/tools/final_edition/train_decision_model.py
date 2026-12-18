#!/usr/bin/env python3
"""Fit and evaluate one grouped, versioned decision model on recorded observations."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import time
import sys

import numpy as np
import sklearn
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/perception_stage2"))
from perception_stage2.localization_features import FIELDS as LOCALIZATION_FIELDS
from sklearn.ensemble import RandomForestClassifier
from sklearn.linear_model import LogisticRegression
from sklearn.metrics import confusion_matrix, roc_auc_score
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.svm import SVC

SPLITS = ("train", "validation", "test")
FEATURES = {
    "localization_reliability_v1": LOCALIZATION_FIELDS,
    "connected_grasp_feasibility_v1": (
        "target_forward_m", "target_left_m", "target_height_m", "approach_relative_yaw_rad",
        "is_salt", "is_mustard", "is_tea", "seed_joint_travel_rad",
        "seed_wrist_1_rad", "seed_wrist_2_rad", "seed_elbow_rad",
    ),
    "manipulation_base_pose_v1": (
        "target_forward_m", "target_left_m", "target_height_m", "heading_error_rad",
        "footprint_clearance_m", "approach_displacement_m",
        "is_salt", "is_mustard", "is_tea",
    ),
}


def read_records(path, features):
    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    groups, samples = {}, set()
    for row in rows:
        group = row["group_id"]
        sample = row["sample_id"]
        split = row["split"]
        if not group or not sample or sample in samples or split not in SPLITS:
            raise ValueError("Invalid group, repeated sample or unknown split")
        samples.add(sample)
        if groups.setdefault(group, split) != split:
            raise ValueError(f"Split leakage for group {group}")
        if row["label"] not in ("0", "1"):
            raise ValueError(f"Binary outcome missing for sample {sample}")
        if not all(np.isfinite(float(row[name])) for name in features):
            raise ValueError(f"Missing or non-finite input for sample {sample}")
    return {split: [row for row in rows if row["split"] == split] for split in SPLITS}


def arrays(rows, features):
    return (np.array([[float(row[name]) for name in features] for row in rows]),
            np.array([int(row["label"]) for row in rows]))


def candidates(schema, seed):
    if schema == "localization_reliability_v1":
        for c in (.25, 1., 4.):
            yield {"C": c}, make_pipeline(
                StandardScaler(), SVC(C=c, gamma="scale", class_weight="balanced"))
    elif schema == "connected_grasp_feasibility_v1":
        for c in (.25, 1., 4.):
            yield {"C": c}, make_pipeline(
                StandardScaler(), LogisticRegression(C=c, class_weight="balanced"))
    else:
        for depth in (2, 4, 6):
            yield {"max_depth": depth}, RandomForestClassifier(
                n_estimators=48, max_depth=depth, min_samples_leaf=5,
                class_weight="balanced", random_state=seed, n_jobs=2)


def score(model, x):
    if hasattr(model, "decision_function"):
        return model.decision_function(x)
    return model.predict_proba(x)[:, 1]


def serialize(model):
    if isinstance(model, RandomForestClassifier):
        trees = []
        for estimator in model.estimators_:
            tree = estimator.tree_
            probs = tree.value[:, 0, :]
            trees.append(dict(left=tree.children_left.tolist(), right=tree.children_right.tolist(),
                              feature=tree.feature.tolist(), threshold=tree.threshold.tolist(),
                              positive_fraction=(probs[:, 1] / probs.sum(axis=1)).tolist()))
        return dict(algorithm="random_forest", trees=trees, score_kind="forest_mean_leaf_fraction")
    scale, classifier = [step[1] for step in model.steps]
    result = dict(mean=scale.mean_.tolist(), scale=scale.scale_.tolist(),
                  intercept=float(classifier.intercept_[0]), score_kind="decision_score")
    if isinstance(classifier, SVC):
        result.update(algorithm="rbf_svm", support_vectors=classifier.support_vectors_.tolist(),
                      dual_coefficients=classifier.dual_coef_[0].tolist(),
                      gamma=float(classifier._gamma))
    else:
        result.update(algorithm="logistic_linear_score", coefficients=classifier.coef_[0].tolist())
    return result


def describe(rows, target, scores, threshold):
    decision = scores >= threshold
    tn, fp, fn, tp = confusion_matrix(target, decision, labels=[0, 1]).ravel()
    return dict(
        groups=len({row["group_id"] for row in rows}), rows=len(rows),
        class_counts={int(key): int(value) for key, value in Counter(target).items()},
        confusion=dict(true_negative=int(tn), false_positive=int(fp),
                       false_negative=int(fn), true_positive=int(tp)),
        accepted=int(decision.sum()),
        roc_auc=float(roc_auc_score(target, scores)) if len(set(target)) == 2 else None,
    )


def fit(data, schema, output, seed, excluded_groups=(), localization_bad_accept_cap=None):
    started = time.monotonic()
    features = FEATURES[schema]
    records = read_records(data, features)
    records = {split: [row for row in rows if row['group_id'] not in excluded_groups]
               for split, rows in records.items()}
    x_train, y_train = arrays(records["train"], features)
    x_validation, y_validation = arrays(records["validation"], features)
    for name, y in (("train", y_train), ("validation", y_validation)):
        if len({row["group_id"] for row in records[name]}) < 2 or set(y) != {0, 1}:
            raise ValueError(f"{name} needs multiple groups and both independently labelled outcomes")
    selection = []
    best = None
    for parameters, model in candidates(schema, seed):
        model.fit(x_train, y_train)
        validation = score(model, x_validation)
        auc = roc_auc_score(y_validation, validation)
        selection.append(dict(parameters=parameters, validation_auc=float(auc)))
        if best is None or auc > best[0]:
            best = (auc, model, parameters)
    _, model, parameters = best
    payload = serialize(model)
    threshold = .5 if payload["algorithm"] == "random_forest" else 0.
    if schema == "localization_reliability_v1":
        values = score(model, x_validation)
        # Prefer a low bad-state acceptance rate while maximizing good-state coverage.
        possibilities = np.unique(np.r_[0., values, np.nextafter(values.max(), np.inf)])
        def recovery_cost(value):
            accepted = values >= value
            return (3. * np.mean(accepted[y_validation == 0])
                    + np.mean(~accepted[y_validation == 1]), -np.mean(accepted))
        if localization_bad_accept_cap is not None:
            possibilities = [value for value in possibilities
                             if np.count_nonzero((values >= value) & (y_validation == 0))
                             <= localization_bad_accept_cap]
        threshold = float(min(possibilities, key=recovery_cost))
    if localization_bad_accept_cap is not None:
        payload["validation_bad_accept_cap"] = localization_bad_accept_cap
    payload.update(schema=schema, ordered_features=list(features), selected_parameters=parameters,
                   score_threshold=threshold, sklearn_version=sklearn.__version__,
                   training_data_sha256=hashlib.sha256(data.read_bytes()).hexdigest(),
                   excluded_groups=sorted(excluded_groups))
    output.mkdir(parents=True)
    model_path = output / "model.json"
    model_path.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n")

    summaries = {}
    with (output / "predictions.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("sample_id", "group_id", "split", "label", "score", "accepted"))
        for split in SPLITS:
            rows = records[split]
            if not rows:
                summaries[split] = dict(groups=0, rows=0, status="no observations")
                continue
            x, y = arrays(rows, features)
            values = score(model, x)
            summaries[split] = describe(rows, y, values, threshold)
            for row, value in zip(rows, values):
                writer.writerow((row["sample_id"], row["group_id"], split, row["label"],
                                 float(value), int(value >= threshold)))
    metrics = dict(schema=schema, models_compared=selection, seed=seed, splits=summaries,
                   model_sha256=hashlib.sha256(model_path.read_bytes()).hexdigest(),
                   elapsed_wall_s=time.monotonic() - started,
                   training_label_definition=sorted({row["label_definition"]
                          for rows in records.values() for row in rows}))
    (output / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--records", type=Path, required=True)
    parser.add_argument("--schema", choices=FEATURES, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=1075)
    parser.add_argument("--exclude-group", action="append", default=[])
    args = parser.parse_args()
    fit(args.records, args.schema, args.output, args.seed, args.exclude_group)
