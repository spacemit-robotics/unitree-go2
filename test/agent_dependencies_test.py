# SPDX-License-Identifier: Apache-2.0
"""Check the package graph that colcon sees before CMake runs."""

import unittest
from pathlib import Path

from catkin_pkg.package import parse_package


class AgentDependencies(unittest.TestCase):
    def test_optional_vision_dependencies(self):
        for env in ({}, {"GO2_INSTALL_AGENT": "OFF"}, {"GO2_INSTALL_AGENT": "ON"},
                    {"GO2_BUILD_PERSON_FOLLOW": "ON"}):
            with self.subTest(env=env):
                package = parse_package(str(Path(__file__).resolve().parents[1] / "package.xml"))
                package.evaluate_conditions(env)
                for deps in (package.build_depends, package.exec_depends):
                    names = {dep.name for dep in deps if dep.evaluated_condition}
                    follow = env.get("GO2_BUILD_PERSON_FOLLOW") == "ON"
                    self.assertEqual("mpp_msgs" in names, env.get("GO2_INSTALL_AGENT") == "ON" or follow)
                    self.assertEqual("common" in names, follow)
                runtime = {dep.name for dep in package.exec_depends if dep.evaluated_condition}
                for name in ("camera_io", "las2", "rtsp_preview", "navigation_bridge", "bringup"):
                    self.assertEqual(name in runtime, follow)


if __name__ == "__main__":
    unittest.main()
