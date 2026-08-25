"""Guards for the road label generator's module-level wiring.

Both failures below were live on ``main`` and no test caught either, because
every existing test imports ``road_label_geometry`` directly and never touches
``generate_road_labels``:

* the module imported four names that ``road_label_geometry`` no longer
  defines, so it raised ImportError before running a single line
* it read ``config/sim/system.yaml``, which the settings consolidation removed

Neither is deep logic.  Both stop the whole C2 label pipeline dead, and a broken
import is exactly the kind of thing a cheap smoke test is for.
"""

import importlib
import pathlib
import unittest


class ModuleWiringTest(unittest.TestCase):
    def setUp(self):
        self.module = importlib.import_module("generate_road_labels")

    def test_module_imports(self):
        """Every name pulled from road_label_geometry must actually exist."""
        self.assertTrue(hasattr(self.module, "generate"))

    def test_camera_settings_are_readable(self):
        """The commanded tilt has to be findable wherever the config now lives."""
        pitch = self.module.configured_sim_pitch_down_deg()
        self.assertIsInstance(pitch, float)
        # The project commands a downward tilt; a negative or absurd value means
        # the wrong key was read, not merely a different setting.
        self.assertTrue(0.0 < pitch < 45.0, f"implausible commanded pitch: {pitch}")

    def test_label_and_runtime_bev_share_one_angle(self):
        """Labels and the BEV the planner reads must sit in the same frame.

        ``opencv/bev.py`` owns the runtime number and belongs to the lane
        detection area, so this asserts that the label side matches it rather
        than the other way round.  Three different values were live at once:
        labels at 17, evaluate_road_sem hard-coded to 15, road_label_geometry
        carrying a row offset instead.
        """
        import re
        geometry = importlib.import_module("road_label_geometry")
        bev = (pathlib.Path(__file__).resolve().parents[3]
               / "src/amet_perception/amet_perception/opencv/bev.py")
        match = re.search(r"^CAMERA_PITCH_DOWN_DEG\s*=\s*([0-9.]+)", bev.read_text(encoding="utf-8"), re.M)
        self.assertIsNotNone(match, "runtime BEV pitch not found in opencv/bev.py")
        self.assertAlmostEqual(
            geometry.ROAD_EFFECTIVE_PITCH_DOWN_DEG, float(match.group(1)), places=3,
            msg="label projection angle drifted from the runtime BEV angle",
        )

    def test_projection_uses_one_alignment_convention(self):
        """A row offset and an effective-pitch fudge must not both be live.

        They correct the same residual, so applying both doubles it.  The module
        used to import an effective angle while the geometry module applied a
        row offset -- contradictory, and only harmless because it crashed first.
        """
        source = importlib.import_module("road_label_geometry")
        self.assertTrue(hasattr(source, "ROAD_PROJECTION_ROW_OFFSET_PX"))
        both_live = (getattr(source, "ROAD_EFFECTIVE_PITCH_DOWN_DEG", 0.0) != 0.0
                     and getattr(source, "ROAD_PROJECTION_ROW_OFFSET_PX", 0.0) != 0.0)
        self.assertFalse(both_live, "row offset and effective pitch are both live; pick one")


if __name__ == "__main__":
    unittest.main()
