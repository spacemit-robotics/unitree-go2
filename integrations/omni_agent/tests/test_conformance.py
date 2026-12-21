"""用 Omni Agent 的公开命令对假 Go2、假导航和假相机运行完整的严格契约测试。"""

import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent


class ConformanceTest(unittest.TestCase):
    def test_body_contract(self):
        with tempfile.TemporaryDirectory(dir="/tmp") as directory:
            base = Path(directory)
            shutil.copytree(HERE / "conformance", base, dirs_exist_ok=True)
            profile = base / "profile.toml"
            profile.write_text(profile.read_text().replace('"python3"', json.dumps(sys.executable)))
            paths = [HERE.parent / "src", *(Path(p) for p in os.getenv("PYTHONPATH", "").split(os.pathsep) if p)]
            env = dict(os.environ, PYTHONPATH=os.pathsep.join(str(p.resolve()) for p in paths))
            proc = subprocess.run(
                [sys.executable, "-m", "omni_agent", "conformance", "body", "--strict",
                 "--profile", str(profile), "--log-dir", "logs", "--json", "report.json"],
                env=env, cwd=base, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=420,
            )
            self.assertEqual(proc.returncode, 0, proc.stdout)
            results = json.loads((base / "report.json").read_text())
            self.assertEqual(len(results), 33)
            self.assertEqual([r for r in results if r["outcome"] != "pass"], [])


if __name__ == "__main__":
    unittest.main()
