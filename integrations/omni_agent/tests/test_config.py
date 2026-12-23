"""启动器拆来的配置：默认值、不认识的项、取值范围；测试模式开不了。--check 的启动前检查。"""

import importlib
import tempfile
import unittest
from unittest import mock

from go2_runtime import app
from go2_runtime.config import PCT_ARRIVE_M, parse


class ConfigTest(unittest.TestCase):
    def test_defaults(self):
        c = parse({"socket": "/run/omni-agent/body.sock"})
        self.assertEqual((c.lease_ttl_s, c.operator_uids, c.ros_domain_id), (2.0, (0,), None))
        self.assertEqual(str(c.latch_file), "/var/lib/unitree-go2-agent/latch.json")
        self.assertEqual((c.skills_off, c.arm_default_s), ({}, 600.0))
        c = parse({"socket": "s", "skills_off": {"heart": "运控暂时禁用了比心"}, "arm_default_s": 300})
        self.assertEqual((c.skills_off, c.arm_default_s), ({"heart": "运控暂时禁用了比心"}, 300))

    def test_rejections(self):
        for raw, words in (({}, "socket"),
                           ({"socket": "s", "test_mode": True}, "不认识的配置项：test_mode"),
                           ({"socket": "s", "ros_domain_id": 300}, "ros_domain_id"),
                           ({"socket": "s", "lease_ttl_s": 0}, "lease_ttl_s"),
                           ({"socket": "s", "limits": {"linear_m_s": 3}}, "linear_m_s"),
                           ({"socket": "s", "limits": {"warp": 1}}, "不认识"),
                           ({"socket": "s", "operator_uids": []}, "operator_uids"),
                           ({"socket": "s", "skills_off": {"moonwalk": "不会"}}, "不认识的技能：moonwalk"),
                           ({"socket": "s", "skills_off": {"heart": " "}}, "原因"),
                           ({"socket": "s", "skills_off": ["heart"]}, "skills_off"),
                           ({"socket": "s", "follow": {"risk_class": "high"}}, "follow.risk_class"),
                           ({"socket": "s", "follow": {"max_duration_s": 0}}, "max_duration_s"),
                           ({"socket": "s", "follow": {"distance_m": 1}}, "follow"),
                           ({"socket": "s", "arm_default_s": 7200}, "arm_default_s")):
            with self.subTest(raw=raw), self.assertRaisesRegex(ValueError, words):
                parse(raw)

    def test_navigation(self):
        self.assertEqual(parse({"socket": "s"}).navigation.backend, "none", "默认不提供 navigate_place，和以前一样")
        n = parse({"socket": "s", "navigation": {"backend": "fake", "places": [{"name": "门口", "x": 1, "y": 0}],
                                                 "tolerance_m": 0.3, "max_duration_s": 120}}).navigation
        self.assertEqual((n.places[0].name, n.places[0].x, n.tolerance_m, n.max_duration_s, n.risk_class),
                         ("门口", 1.0, 0.3, 120.0, "normal"))
        place = {"name": "门口", "x": 1, "y": 0}
        for raw, words in (
            ({"backend": "nav2"}, "navigation.backend"),
            ({"backend": "fake"}, "要写 navigation.places"),
            ({"places": [place]}, "只给假导航"),
            ({"backend": "fake", "places": [place, place]}, "重复"),
            ({"backend": "fake", "places": [{"name": "门口", "x": None, "y": 0}]}, "x 要是数"),
            ({"backend": "fake", "places": [{"name": "", "x": 0, "y": 0}]}, "name"),
            ({"tolerance_m": 0}, "tolerance_m"),
            ({"max_duration_s": 5000}, "max_duration_s"),
            ({"risk_class": "high"}, "risk_class"),
            ({"speed": 1}, "不认识的项：speed"),
            ({"backend": "pct"}, "要写 navigation.map"),
            (
                {"backend": "fake", "places": [{"name": "门口", "x": 1, "y": 0}], "face_on_arrival": 1},
                "navigation.face_on_arrival 要是 true / false",
            ),
            ({"backend": "fake", "places": [{"name": "门口", "x": 1, "y": 0}], "face_on_arrival": []}, "或者一组地名"),
            (
                {"backend": "fake", "places": [{"name": "门口", "x": 1, "y": 0}], "face_on_arrival": [""]},
                "或者一组地名",
            ),
            ({"backend": "pct", "map": "m", "places": [place]}, "只给假导航"),
            ({"backend": "pct", "map": "m", "topics": {"cmd": "/x"}}, "navigation.topics 里有不认识的项"),
            ({"backend": "pct", "map": "m", "topics": {"goal": "not a topic"}}, "ROS 话题名"),
            ({"backend": "pct", "map": "m", "topics": {"velocity": "/cmd_vel_ai"}}, "自己转发自己"),
        ):
            with self.subTest(raw=raw), self.assertRaisesRegex(ValueError, words):
                parse({"socket": "s", "navigation": raw})

    def test_pct_tolerance_must_exceed_the_adapters_arrival_radius(self):
        """适配器停在 0.4 m 内就报到点，随后按 tolerance_m 核验：容差不比它大，停在两者之间的先判到点再判 off_goal。"""
        from go2_runtime.navigation.pct import ARRIVE_M
        self.assertEqual(PCT_ARRIVE_M, ARRIVE_M, "配置查的和适配器用的是同一个数")
        nav = {"backend": "pct", "map": "m"}
        self.assertEqual(parse({"socket": "s", "navigation": nav}).navigation.tolerance_m, 0.5, "默认值过得去")
        for bad in (0.3, PCT_ARRIVE_M):
            with self.subTest(tolerance_m=bad), self.assertRaisesRegex(ValueError, "到点半径"):
                parse({"socket": "s", "navigation": {**nav, "tolerance_m": bad}})
        self.assertEqual(parse({"socket": "s", "navigation": {"backend": "fake", "tolerance_m": 0.3, "places": [
            {"name": "门口", "x": 1.0, "y": 0.0}]}}).navigation.tolerance_m, 0.3, "只管 pct")

    def test_pct_navigation(self):
        c = parse({"socket": "s", "state_dir": "/var/lib/omni-agent/go2",
                   "navigation": {"backend": "pct", "map": "demo_office_map", "tolerance_m": 0.6}})
        n = c.navigation
        self.assertEqual((n.backend, n.map), ("pct", "demo_office_map"))
        self.assertEqual((n.topics.velocity, n.topics.goal), ("/navigation/cmd_vel", "/move_base_simple/goal"))
        self.assertEqual(str(c.places_file), "/var/lib/omni-agent/go2/places.json", "地名表默认在 state_dir")
        moved = parse({"socket": "s", "topics": {"ai_agent_velocity": "/cmd_vel_brain"},
                       "navigation": {"backend": "pct", "map": "m", "topics": {"velocity": "/cmd_vel_nav"}}})
        self.assertEqual(moved.navigation.topics.velocity, "/cmd_vel_nav")

    def test_site_fields(self):
        c = parse({"socket": "s", "ros_domain_id": 1, "go2_robot": "go2-demo", "limits": {"linear_m_s": 0.3},
                   "operator_uids": [0, 1000]})
        self.assertEqual((c.ros_domain_id, c.go2_robot, c.limits.linear_m_s, c.operator_uids),
                         (1, "go2-demo", 0.3, (0, 1000)))


class CheckTest(unittest.TestCase):
    def test_ros_modules_are_really_imported(self):
        """找得到 unitree_go2 但它的消息缺系统的 numpy：import 时才报，--check 要报出来（ke 上虚拟环境里的情形）。"""
        real = importlib.import_module

        def fake(name, *a, **kw):
            if name == "unitree_go2.srv":
                raise ModuleNotFoundError("No module named 'numpy'")
            return real("json") if name in dict(app.ROS_MODULES) else real(name, *a, **kw)

        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(app.importlib, "import_module", fake):
            config = parse({"socket": "s", "state_dir": f"{tmp}/go2", "go2_robot": "demo", "ros_domain_id": 1})
            problems = app.check(config, test_mode=False)
            self.assertEqual(len(problems), 1)
            self.assertIn("unitree_go2.srv", problems[0])
            self.assertIn("numpy", problems[0])
            self.assertEqual(app.check(config, test_mode=True), [])

    def test_fake_navigation_only_in_test_mode(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = parse({"socket": "s", "state_dir": f"{tmp}/go2", "ros_domain_id": 1,
                            "go2_robot": "demo", "navigation": {
                "backend": "fake", "places": [{"name": "门口", "x": 1, "y": 0}]}})
            self.assertEqual(app.check(config, test_mode=True), [])
            with mock.patch.object(app.importlib, "import_module"):
                problems = app.check(config, test_mode=False)
            self.assertEqual(len(problems), 1)
            self.assertIn("--test-mode", problems[0])
            with self.assertRaisesRegex(ValueError, "生产模式"):
                app.build(config, test_mode=False)


if __name__ == "__main__":
    unittest.main()
