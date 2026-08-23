"""cpu_budget 테스트. 파일 경로를 갈아끼워 cgroup 환경을 흉내낸다."""
import pathlib
import tempfile
import unittest

from amet_perception import cpu_budget as cb


class CgroupTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.dir = pathlib.Path(self._tmp.name)
        self._saved = (cb.CGROUP_V2, cb.CGROUP_V1_QUOTA, cb.CGROUP_V1_PERIOD)
        self.addCleanup(self._restore)
        self.addCleanup(self._tmp.cleanup)

    def _restore(self):
        cb.CGROUP_V2, cb.CGROUP_V1_QUOTA, cb.CGROUP_V1_PERIOD = self._saved

    def _v2(self, text):
        p = self.dir / "cpu.max"
        p.write_text(text)
        cb.CGROUP_V2 = p
        cb.CGROUP_V1_QUOTA = self.dir / "absent"

    def test_v2_quota(self):
        self._v2("200000 100000")           # 2 코어
        self.assertAlmostEqual(cb.cgroup_cpu_limit(), 2.0)

    def test_v2_fractional_quota(self):
        self._v2("150000 100000")           # 1.5 코어
        self.assertAlmostEqual(cb.cgroup_cpu_limit(), 1.5)

    def test_v2_unlimited(self):
        self._v2("max 100000")
        self.assertIsNone(cb.cgroup_cpu_limit())

    def test_v1_quota(self):
        cb.CGROUP_V2 = self.dir / "absent"
        (self.dir / "q").write_text("400000")
        (self.dir / "p").write_text("100000")
        cb.CGROUP_V1_QUOTA, cb.CGROUP_V1_PERIOD = self.dir / "q", self.dir / "p"
        self.assertAlmostEqual(cb.cgroup_cpu_limit(), 4.0)

    def test_v1_unlimited_is_negative_quota(self):
        cb.CGROUP_V2 = self.dir / "absent"
        (self.dir / "q").write_text("-1")
        (self.dir / "p").write_text("100000")
        cb.CGROUP_V1_QUOTA, cb.CGROUP_V1_PERIOD = self.dir / "q", self.dir / "p"
        self.assertIsNone(cb.cgroup_cpu_limit())

    def test_missing_files_are_safe(self):
        cb.CGROUP_V2 = self.dir / "none"
        cb.CGROUP_V1_QUOTA = self.dir / "none"
        self.assertIsNone(cb.cgroup_cpu_limit())


class EffectiveCpusTest(unittest.TestCase):
    def test_returns_at_least_one(self):
        n, detail = cb.effective_cpus()
        self.assertGreaterEqual(n, 1)
        self.assertEqual(detail["chosen"], n)

    def test_takes_the_smallest_limit(self):
        saved = cb.cgroup_cpu_limit
        cb.cgroup_cpu_limit = lambda: 1.0
        try:
            n, detail = cb.effective_cpus()
        finally:
            cb.cgroup_cpu_limit = saved
        self.assertEqual(n, 1, "cgroup 이 가장 작으면 그걸 따른다")

    def test_fractional_limit_rounds_up(self):
        """1.5 코어를 내림해 1 로 쓰면 코어를 놀린다. 올림이 손해가 작다."""
        saved = cb.cgroup_cpu_limit
        cb.cgroup_cpu_limit = lambda: 1.5
        try:
            n, _ = cb.effective_cpus()
        finally:
            cb.cgroup_cpu_limit = saved
        self.assertEqual(n, 2)

    def test_detail_reports_all_sources(self):
        _, detail = cb.effective_cpus()
        for key in ("os_cpu_count", "affinity", "cgroup_limit", "chosen"):
            self.assertIn(key, detail)
