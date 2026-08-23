import unittest
import tempfile
from pathlib import Path

import cv2
import numpy as np

from build_road_sem_dataset import select_rows
from build_road_sim2real_dataset import materialize_real, relative_lines
from pseudo_label_real_road import triage
from register_road_sem_model import REQUIRED_GATES, gates_pass
from evaluate_road_sem import paired_mask_path


def row(session, frame, progress, lateral=0.0, heading=0.0):
    return {
        "stem": f"{session}_{frame:06d}",
        "session": session,
        "frame_index": frame,
        "route_progress_m": progress,
        "lateral_offset_m": lateral,
        "heading_error_rad": heading,
    }


class SelectionTest(unittest.TestCase):
    def test_entire_holdout_session_stays_in_validation(self):
        rows = [row("train", 1, 0.0), row("train", 2, 0.01)] + [
            row("hold", index, index * 0.01) for index in range(1, 6)
        ]
        train, val = select_rows(rows, "hold", "stationary", 50)
        self.assertEqual(len(val), 5)
        self.assertEqual({item["session"] for item in train}, {"train"})
        self.assertEqual(len(train), 1, "same pose bin should be de-duplicated")

    def test_stationary_session_is_capped_before_diversity(self):
        rows = [row("hold", 1, 0.0)] + [
            row("stationary", index, index * 0.1, lateral=index * 0.05)
            for index in range(1, 101)
        ]
        train, _val = select_rows(rows, "hold", "stationary", 10)
        self.assertLessEqual(len(train), 10)

    def test_missing_holdout_is_rejected(self):
        with self.assertRaises(ValueError):
            select_rows([row("train", 1, 0.0)], "missing", "stationary", 10)

    def test_sim2real_train_list_is_resolved_relative_to_list_file(self):
        root = Path("/tmp/road-dataset")
        self.assertEqual(
            relative_lines([root / "images" / "train" / "a.png"], root),
            ["./images/train/a.png"],
        )
        self.assertEqual(
            paired_mask_path(root, root / "images" / "val_real" / "a.jpg", "masks"),
            root / "masks" / "val_real" / "a.png",
        )

    def test_real_triage_never_claims_ground_truth(self):
        self.assertEqual(triage(False, None, 0.15)[0], "reject")
        self.assertEqual(triage(True, 0.20, 0.15)[0], "review")
        self.assertEqual(triage(True, 0.10, 0.15), ("accept", "automatic_candidate_only"))

    def test_model_registration_requires_every_gate(self):
        passed, failed = gates_pass({"gates": {name: True for name in REQUIRED_GATES}})
        self.assertTrue(passed)
        self.assertEqual(failed, [])
        passed, failed = gates_pass({"gates": {"empty_zero": True}})
        self.assertFalse(passed)
        self.assertIn("pt_ncnn_iou_ge_099", failed)

    def test_reviewed_real_mask_is_compiled_and_cropped(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            layers = root / "road_layers"
            (root / "images").mkdir()
            (layers / "road_full").mkdir(parents=True)
            (layers / "ignore").mkdir()
            frame = np.full((360, 480, 3), 80, np.uint8)
            road = np.zeros((360, 480), np.uint8)
            road[100:, 80:400] = 255
            ignore = np.zeros_like(road)
            ignore[200:220, 220:240] = 255
            cv2.imwrite(str(root / "images" / "frame.png"), frame)
            cv2.imwrite(str(layers / "road_full" / "frame.png"), road)
            cv2.imwrite(str(layers / "ignore" / "frame.png"), ignore)
            output = root / "compiled"
            images = materialize_real(
                layers, [{"stem": "frame"}], output, "train", 72, "real1"
            )
            compiled_image = cv2.imread(str(images[0]), cv2.IMREAD_COLOR)
            compiled_mask = cv2.imread(
                str(output / "masks" / "train" / "real1__frame.png"),
                cv2.IMREAD_GRAYSCALE,
            )
            evaluation_mask = cv2.imread(
                str(output / "evaluation_masks" / "train" / "real1__frame.png"),
                cv2.IMREAD_GRAYSCALE,
            )
            self.assertEqual(compiled_image.shape[:2], (288, 480))
            self.assertEqual(set(np.unique(compiled_mask)), {0, 1, 255})
            self.assertEqual(int(evaluation_mask[138, 228]), 1)


if __name__ == "__main__":
    unittest.main()
