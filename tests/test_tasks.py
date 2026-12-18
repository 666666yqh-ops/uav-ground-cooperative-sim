import unittest

from sim.session import SimSession


def run(task="throw", controller="baseline", perception="ideal", seed=2026):
    sess = SimSession(task=task, controller=controller, perception=perception, seed=seed)
    sess.start()
    while not sess.finished:
        sess.step()
    return sess


class TestBaselineFullScore(unittest.TestCase):
    def _assert_all_full(self, sess, max_score):
        sc = sess.snapshot()["score"]
        self.assertTrue(sess.finished)
        self.assertEqual(sess.finish_reason, "complete")
        self.assertAlmostEqual(sc["total"], float(max_score), places=2)
        for it in sc["items"]:
            self.assertEqual(it["level"], "full", msg="%s: %s (%s)" % (it["id"], it["points"], it["detail"]))
        self.assertEqual(sc["penalties"], [])

    def test_throw_ideal(self):
        sess = run("throw", "baseline", "ideal", 2026)
        self._assert_all_full(sess, 60)
        e = sess.snapshot()["extra"]
        # 关键时序约束：B 点前形成伴飞、D 点前抛投
        self.assertLess(e["t_rel"], e["t_D"])
        self.assertLess(e["t_B"], 15.0)
        self.assertLessEqual(e["t_lap"], 90.0)

    def test_throw_sensor(self):
        for seed in (2026, 7):
            sess = run("throw", "baseline", "sensor", seed)
            self._assert_all_full(sess, 60)

    def test_land_ideal(self):
        sess = run("land", "baseline", "ideal", 2026)
        self._assert_all_full(sess, 20)
        e = sess.snapshot()["extra"]
        self.assertLessEqual(e["t_B"], 15.0)
        self.assertLess(e["t_land_car"], e["t_D"])

    def test_land_sensor(self):
        for seed in (2026, 7):
            sess = run("land", "baseline", "sensor", seed)
            self._assert_all_full(sess, 20)

    def test_reset_switches_task(self):
        sess = run("throw", "baseline", "ideal", 2026)
        sess.reset(task="land")
        self.assertEqual(sess.task, "land")
        self.assertEqual(sess.snapshot()["t"], 0.0)
        self.assertFalse(sess.snapshot()["started"])
        sess.start()
        while not sess.finished:
            sess.step()
        self.assertAlmostEqual(sess.snapshot()["score"]["total"], 20.0, places=2)


class TestIdleController(unittest.TestCase):
    def test_throw_timeout_zero(self):
        sess = run("throw", "idle", "ideal", 2026)
        snap = sess.snapshot()
        self.assertEqual(sess.finish_reason, "timeout")
        self.assertAlmostEqual(snap["score"]["total"], 0.0, places=2)
        self.assertGreater(snap["t"], 90.0)

    def test_land_timeout_zero(self):
        sess = run("land", "idle", "ideal", 2026)
        snap = sess.snapshot()
        self.assertEqual(sess.finish_reason, "timeout")
        self.assertAlmostEqual(snap["score"]["total"], 0.0, places=2)


class TestSnapshotMeta(unittest.TestCase):
    def test_meta_structure(self):
        sess = SimSession(task="throw", controller="baseline", perception="ideal")
        m = sess.meta()
        self.assertEqual(m["task"], "throw")
        self.assertEqual(m["arena"]["height"], 500.0)
        self.assertEqual(m["arena"]["H"], [112.5, 112.5])
        self.assertEqual(len(m["arena"]["track"]) > 150, True)
        snap = sess.snapshot()
        for key in ("t", "started", "status", "drone", "car", "payload", "score", "events", "extra"):
            self.assertIn(key, snap)
        # JSON 可序列化
        import json
        json.dumps(m, ensure_ascii=False)
        json.dumps(snap, ensure_ascii=False)

    def test_report_text(self):
        sess = run("throw", "baseline", "ideal", 2026)
        txt = sess.report_text()
        self.assertIn("总分: 60.00 / 60", txt)
        self.assertIn("抛投", txt)


if __name__ == "__main__":
    unittest.main()
