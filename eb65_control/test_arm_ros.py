import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as Msg

from arm_ros import NAMES, Planner, calibration, exchange


def point(ms, q):
    return Msg(positions=q, velocities=[], accelerations=[], effort=[],
               time_from_start=Msg(sec=ms//1000, nanosec=ms%1000*1000000))


def trajectory(points):
    return Msg(header=Msg(stamp=Msg(sec=0,nanosec=0),frame_id=""),
               joint_names=list(reversed(NAMES)), points=points)


class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name)/"fixture.json"
        self.config = json.loads(Path(__file__).with_name("profile.template.json").read_text())

    def profile(self, only=None):
        self.config["deadman_button"] = 0
        for i,name in enumerate(NAMES):
            if only is None or name == only:
                self.config["axes"][name].update(
                    pulses_per_rad=100, min_rad=-1., max_rad=1., max_rad_s=.8,
                    max_rad_s2=20., joy_axis=i, joy_sign=1, dir_sign=1, mate_sign=-1)
        self.path.write_text(json.dumps(self.config))
        data, ref = calibration(self.path, [0.]*(1 if only else 6), only)
        return Planner(data, ref)

    def test_empty_template(self):
        self.path.write_text(json.dumps(self.config))
        with self.assertRaises(ValueError):
            calibration(self.path, [0.]*6)

    def test_single_joint_and_fractional_jog(self):
        p=self.profile("tool_roll")
        self.assertEqual(list(p.setup_commands()),["CFG 6 -100 0 100 80 1 0"])
        ds=[p.jog([0.]*5+[.25]) for _ in range(10)]
        self.assertTrue(all(d[:5] == [0]*5 for d in ds))
        self.assertEqual(sum(d[5] for d in ds),10)

    def test_preflight_reordering_and_reverse(self):
        p=self.profile()
        self.assertIn("CFG 2 -100 0 100 80 1 -1",list(p.setup_commands()))
        q=[.005*(i+1) for i in range(6)]
        p.trajectory(trajectory([point(100,q),point(200,[0.]*6)]))
        self.assertEqual(p.steps,[0]*6)
        p.next_point();p.next_point()
        self.assertEqual(p.steps,[round(x*100) for x in reversed(q)])
        for _ in range(3):
            p.next_point()
        self.assertEqual(p.steps,[0]*6)
        self.assertFalse(p.path)

    def test_invalid_late_waypoint_is_atomic(self):
        p=self.profile()
        for pts in ([point(50,[0.]*6),point(100,[2.]*6)],
                    [point(51,[0.]*6)], [point(50,[float("nan")]*6)]):
            with self.assertRaises(ValueError):
                p.trajectory(trajectory(pts))
            self.assertEqual(p.steps,[0]*6)
            self.assertEqual(p.pos,[0.]*6)
            self.assertFalse(p.path)

    def test_incomplete_reply_is_not_retried(self):
        writes=[]
        port=Msg(write=writes.append, read_until=lambda *_: b"OK")
        with self.assertRaises(RuntimeError):
            exchange(port,"SEG 1 0 0 0 0 0 0")
        self.assertEqual(len(writes),1)


if __name__ == "__main__":
    unittest.main()
