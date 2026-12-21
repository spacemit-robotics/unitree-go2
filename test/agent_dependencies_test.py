# SPDX-License-Identifier: Apache-2.0
"""Check the package graph that colcon sees before CMake runs."""

import unittest
from pathlib import Path

from catkin_pkg.package import parse_package


class AgentDependencies(unittest.TestCase):
    def test_mpp_messages_are_only_required_for_agent_builds(self):
        for env in ({}, {"GO2_INSTALL_AGENT": "OFF"}, {"GO2_INSTALL_AGENT": "ON"}):
            with self.subTest(env=env):
                package = parse_package(str(Path(__file__).resolve().parents[1] / "package.xml"))
                package.evaluate_conditions(env)
                for deps in (package.build_depends, package.exec_depends):
                    names = {dep.name for dep in deps if dep.evaluated_condition}
                    self.assertEqual("mpp_msgs" in names, env.get("GO2_INSTALL_AGENT") == "ON")


if __name__ == "__main__":
    unittest.main()
