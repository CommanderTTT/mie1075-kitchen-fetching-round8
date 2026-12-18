"""Read-only numerical inference for the versioned JSON decision models."""
import hashlib
import json
from pathlib import Path

import numpy as np


class DecisionModel:
    def __init__(self, checkpoint, expected_schema, expected_features):
        content = Path(checkpoint).read_bytes()
        self.sha256 = hashlib.sha256(content).hexdigest()
        self.spec = json.loads(content)
        if self.spec["schema"] != expected_schema or self.spec["ordered_features"] != list(expected_features):
            raise ValueError("Checkpoint and feature extraction schemas differ")
        self.fields = tuple(expected_features)
        self.threshold = float(self.spec["score_threshold"])
        self.algorithm = self.spec["algorithm"]
        if self.algorithm in ("rbf_svm", "logistic_linear_score"):
            self.center = np.asarray(self.spec["mean"], dtype=float)
            self.scale = np.asarray(self.spec["scale"], dtype=float)
            if self.center.shape != (len(self.fields),) or self.scale.shape != self.center.shape:
                raise ValueError("Checkpoint preprocessing dimensions do not match")
            if not np.isfinite(self.center).all() or not (self.scale > 0).all():
                raise ValueError("Invalid preprocessing values")
        if self.algorithm == "rbf_svm":
            self.vectors = np.asarray(self.spec["support_vectors"], dtype=float)
            self.coefficients = np.asarray(self.spec["dual_coefficients"], dtype=float)
        elif self.algorithm == "logistic_linear_score":
            self.coefficients = np.asarray(self.spec["coefficients"], dtype=float)
        elif self.algorithm != "random_forest":
            raise ValueError("Unsupported decision model")

    def score(self, features):
        vector = np.array([features[name] for name in self.fields], dtype=float)
        if not np.isfinite(vector).all():
            raise ValueError("Non-finite runtime features")
        if self.algorithm == "random_forest":
            values = []
            # scikit-learn trees cast their features to float32 before branching.
            vector = vector.astype(np.float32)
            for tree in self.spec["trees"]:
                node = 0
                while tree["left"][node] >= 0:
                    next_branch = ("left" if vector[tree["feature"][node]] <= tree["threshold"][node]
                                   else "right")
                    node = tree[next_branch][node]
                values.append(tree["positive_fraction"][node])
            result = np.mean(values)
        else:
            scaled = (vector - self.center) / self.scale
            if self.algorithm == "rbf_svm":
                deltas = self.vectors - scaled
                values = np.exp(-self.spec["gamma"] * np.einsum("ij,ij->i", deltas, deltas))
                result = self.spec["intercept"] + np.dot(values, self.coefficients)
            else:
                result = self.spec["intercept"] + np.dot(scaled, self.coefficients)
        if not np.isfinite(result):
            raise ValueError("Non-finite model score")
        return float(result)
