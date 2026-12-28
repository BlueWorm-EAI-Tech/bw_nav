"""使用临时工作空间测试步骤 4，无需 ROS、硬件或 sudo。"""
import contextlib
import io
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "installer"))
import lidar_files as files

SOURCE = Path("src/communication/livox_ros_driver2/config")
INSTALLED = Path("install/livox_ros_driver2/share/livox_ros_driver2/config")
HOST = "192.168.110.1"
LIDAR = "192.168.110.145"


class ConfigTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        (self.root / SOURCE).mkdir(parents=True)
        (self.root / INSTALLED).mkdir(parents=True)
        for model in files.MODELS.values():
            name = f"{model}_config.json"
            shutil.copyfile(ROOT / SOURCE / name, self.root / SOURCE / name)
        self.config = self.root / SOURCE / "MID360s_config.json"
        self.installed = self.root / INSTALLED / self.config.name
        self.launches = [self.root / "nav.py", self.root / "mapping.py"]
        for path in self.launches:
            path.write_bytes(b'# "msg_MID360l_launch.py"\ndriver = "msg_MID360_launch.py"\n')

    def sync(self, model="MID360s", host=HOST, lidar=LIDAR, dry=False):
        log = io.StringIO()
        with contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
            files.sync(self.root, model, host, lidar, self.launches, dry)
        return log.getvalue()

    def snapshot(self):
        return {p: (p.read_bytes(), p.stat().st_mtime_ns) for p in self.root.rglob("*") if p.is_file()}

    def test_all_models_and_repeat(self):
        for model in files.MODELS.values():
            with self.subTest(model=model):
                self.sync(model)
                data = json.loads((self.root / SOURCE / f"{model}_config.json").read_bytes())
                self.assertEqual(data["lidar_configs"][0]["ip"], LIDAR)
                block = next(v for k, v in data.items() if k.lower() == model.lower())
                network = block["host_net_info"]
                if isinstance(network, list):
                    self.assertEqual(network[0]["host_ip"], HOST)
                else:
                    for key in files.HOST_KEYS:
                        self.assertEqual(network[key], HOST)
                for path in self.launches:
                    self.assertIn(f'driver = "msg_{model}_launch.py"', path.read_text())
                    self.assertTrue(path.read_text().startswith('# "msg_MID360l_launch.py"'))
                before = self.snapshot()
                self.assertIn("SAME", self.sync(model))
                self.assertEqual(before, self.snapshot())

    def test_previous_backup_and_install_copy(self):
        original = self.config.read_bytes()
        shutil.copyfile(self.config, self.installed)
        backup = Path(str(self.config) + ".bak")
        backup.write_bytes(b"previous")
        self.sync()
        self.assertEqual(backup.read_bytes(), b"previous")
        self.assertEqual(next(self.config.parent.glob("*.bak-*")).read_bytes(), original)
        self.assertEqual(self.config.read_bytes(), self.installed.read_bytes())
        self.assertEqual(Path(str(self.installed) + ".bak").read_bytes(), original)
        self.assertFalse((self.root / SOURCE / "MID360_config.json.bak").exists())

    def test_multiple_launch_references(self):
        original = '导航 = ("msg_MID360_launch.py", "dir/msg_MID360l_launch.py")\r\n'.encode()
        expected = '导航 = ("msg_MID360s_launch.py", "dir/msg_MID360s_launch.py")\r\n'.encode()
        self.assertEqual(files.update_launch(original, "MID360s"), expected)

    def test_symlink_or_directory_junction(self):
        try:
            self.installed.symlink_to(self.config)
        except OSError:
            if sys.platform != "win32":
                raise
            # 未开启开发者模式的 Windows 可以用目录联接测试路径去重。
            import _winapi
            self.installed.parent.rmdir()
            _winapi.CreateJunction(str(self.config.parent), str(self.installed.parent))
        self.assertEqual(self.sync().count("JSON\t"), 1)
        self.assertTrue(self.installed.samefile(self.config))
        self.assertEqual(len(list(self.config.parent.glob("*.bak*"))), 1)

    def test_dry_run_and_unknown_addresses(self):
        before = self.snapshot()
        self.assertIn("PLAN", self.sync(dry=True))
        self.assertEqual(before, self.snapshot())
        self.sync(lidar="")
        self.assertEqual(before[self.config][0], self.config.read_bytes())
        self.sync(host="")
        data = json.loads(self.config.read_bytes())
        prior = json.loads(before[self.config][0])
        self.assertEqual(data["Mid360s"], prior["Mid360s"])

    def test_invalid_input_writes_nothing(self):
        self.launches[-1].write_bytes(b'# "msg_MID360_launch.py"\n')
        before = self.snapshot()
        with self.assertRaises(ValueError):
            self.sync()
        self.assertEqual(before, self.snapshot())
        self.config.write_bytes(b'{"lidar_configs":[]}')
        before = self.snapshot()
        with self.assertRaisesRegex(ValueError, "lidar_configs"):
            self.sync()
        self.assertEqual(before, self.snapshot())

    def test_readback_failure_restores_all_written_files(self):
        before = self.snapshot()
        replace = files.replace_file
        failed = False

        def corrupt_once(path, contents):
            nonlocal failed
            replace(path, contents)
            if not failed and path == self.launches[0]:
                failed = True
                path.write_bytes(b"unexpected")

        with patch.object(files, "replace_file", corrupt_once):
            with self.assertRaisesRegex(OSError, "回读校验失败"):
                self.sync()
        for path, (contents, _) in before.items():
            self.assertEqual(path.read_bytes(), contents)


if __name__ == "__main__":
    unittest.main(verbosity=2)
