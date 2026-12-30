"""离线测试，所有服务命令均被替换，不访问系统总线或 ROS。"""
from contextlib import ExitStack, redirect_stdout
from io import StringIO
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'installer'))
import nav_services as nav


CONFIG = nav.ROOT / 'src/system/bw_bt/config'
FILES = {name: (CONFIG / name).read_bytes() for name in (*nav.UNITS, 'bw_bt_v2.yaml')}


class AutostartTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.enter = stack.enter_context
        self.enter(redirect_stdout(StringIO()))
        if os.name == 'nt':
            # Windows 普通用户可能没有创建软链接的权限。
            from pyfakefs.fake_filesystem import OSType
            from pyfakefs.fake_filesystem_unittest import Patcher
            self.enter(Patcher()).fs.os = OSType.LINUX
            self.enter(patch.object(nav, 'BT', Path('install/bw_bt/share/bw_bt')))
            self.home = Path('/home/test')
        else:
            self.home = Path(self.enter(tempfile.TemporaryDirectory()))
        self.root = self.home / 'bw_nav'
        self.units = self.home / '.config/systemd/user'
        self.wants = self.units / 'default.target.wants'
        self.config = self.root / nav.BT / 'config'
        self.config.mkdir(parents=True)
        for name, data in FILES.items():
            (self.config / name).write_bytes(data)
        self.yaml_path = self.config / 'bw_bt_v2.yaml'
        self.settings = yaml.safe_load(self.yaml_path.read_text(encoding='utf-8'))
        self.settings['map_root'] = str(self.home / 'maps')
        self.yaml_path.write_text(yaml.safe_dump(self.settings))
        for path in [
            self.root / 'install/setup.bash',
            self.root / nav.BT / 'launch/patrol_v2.launch.py',
            self.root / 'install/bw_fastlio_nav2/share/bw_fastlio_nav2/launch/mid360_nav2_localization.launch.py',
        ]:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.touch()
        lib = self.root / 'install/bw_bt/lib/bw_bt'
        lib.mkdir(parents=True)
        for name in ('patrol_host', 'patrol_maps', 'navigation_health', 'route_engine', 'publish_map_snapshot'):
            (lib / f'{name}.py').touch(mode=0o755)
        self.enter(patch.object(nav.os, 'getuid', create=True, return_value=1000))
        self.commands = self.enter(patch.object(nav, 'run', side_effect=self.command))
        self.linger = 'yes'
        self.load_state = 'loaded'

    def command(self, *args, **kwargs):
        if args[0] == 'loginctl':
            return self.linger
        if args == ('sudo', 'loginctl', 'enable-linger', '1000'):
            return
        if args[0] in ('systemd-analyze', '/bin/bash'):
            return
        self.assertEqual(args[:2], ('systemctl', '--user'))
        if args[2] == 'daemon-reload':
            return
        if args[2] == 'list-unit-files':
            return '\n'.join(f'{name} {"enabled" if (self.wants / name).exists() else "linked"}'
                             for name in nav.UNITS if (self.units / name).exists())
        if args[2:4] == ('show', 'default.target'):
            return ' '.join(name for name in nav.UNITS if (self.wants / name).exists())
        if args[2] == 'show' and 'LoadState' in args:
            return self.load_state
        self.fail(f'管理自启时不应调用 {args}')

    def enable(self):
        nav.enable(self.root, self.units)

    def test_menu(self):
        for choice, action in [('10', 'autostart-enable'), ('11', 'autostart-disable')]:
            with patch.object(sys, 'argv', ['nav_services.py', 'menu']), \
                    patch('builtins.input', return_value=choice), patch.object(nav, 'dispatch') as dispatch:
                nav.main()
                dispatch.assert_called_once_with(action)

    def test_first_install_then_repeat_and_remove(self):
        with patch.object(nav, 'linger', side_effect=['no', 'yes']):
            self.enable()
        self.commands.assert_any_call('sudo', 'loginctl', 'enable-linger', '1000')
        self.enable()
        self.assertEqual(list(self.wants.iterdir()), [self.wants / nav.HOST])
        self.assertEqual((self.wants / nav.HOST).resolve(), self.config / nav.HOST)
        for _ in range(2):
            nav.disable(self.root, self.units)
            self.assertFalse((self.wants / nav.HOST).is_symlink())
            for name in nav.UNITS:
                self.assertEqual((self.units / name).readlink(), self.config / name)

    def test_agent_registration_and_independent_mapping(self):
        self.wants.mkdir(parents=True)
        for name in nav.UNITS:
            (self.units / name).symlink_to(self.config / name)
        mapping = self.wants / 'bw-map-build.service'
        mapping.symlink_to(self.root / mapping.name)
        self.enable()
        nav.disable(self.root, self.units)
        self.assertTrue(mapping.is_symlink())
        self.assertTrue((self.units / nav.HOST).is_symlink())

    def test_custom_unit_protected_in_both_directions(self):
        self.wants.mkdir(parents=True)
        host = self.units / nav.HOST
        host.write_text('custom')
        (self.wants / nav.HOST).symlink_to(host)
        for operation in (nav.enable, nav.disable):
            with self.assertRaisesRegex(ValueError, '合并配置'):
                operation(self.root, self.units)
            self.assertEqual(host.read_text(), 'custom')
            self.assertTrue((self.wants / nav.HOST).is_symlink())

    def test_do_not_enable_over_wrong_link_or_autostarted_nav2(self):
        self.wants.mkdir(parents=True)
        unit = self.units / nav.NAV
        unit.symlink_to(self.home / 'other')
        with self.assertRaisesRegex(ValueError, '其他服务'):
            self.enable()
        unit.unlink()
        unit.symlink_to(self.config / nav.NAV)
        (self.wants / nav.NAV).symlink_to(unit)
        with self.assertRaisesRegex(ValueError, '占用雷达'):
            self.enable()
        self.assertFalse((self.units / nav.HOST).is_symlink())

    def test_preflight(self):
        for config in ('[', 'null', 'server_domain_id: 42\nnav_domain_id: 42'):
            (self.config / 'bw_bt_v2.yaml').write_text(config)
            with self.assertRaises(ValueError):
                self.enable()
        (self.root / 'install/setup.bash').unlink()
        with self.assertRaisesRegex(ValueError, 'build-only'):
            self.enable()
        self.commands.assert_not_called()

    def test_load_failure_keeps_preexisting_link(self):
        self.units.mkdir(parents=True)
        (self.units / nav.NAV).symlink_to(self.config / nav.NAV)
        self.load_state = 'error'
        with self.assertRaisesRegex(ValueError, '加载失败'):
            self.enable()
        self.assertTrue((self.units / nav.NAV).is_symlink())
        self.assertFalse((self.units / nav.HOST).is_symlink())
        self.assertFalse((self.wants / nav.HOST).is_symlink())

    def test_linger_failure_rolls_back_registration(self):
        self.linger = 'no'
        with self.assertRaisesRegex(ValueError, 'Linger'):
            self.enable()
        self.assertFalse(any(self.units.rglob('*.service')))

    def test_disable_failure_restores_original_link(self):
        self.enable()
        link = self.wants / nav.HOST
        original = link.readlink()
        with patch.object(nav, 'default_services', return_value=[nav.HOST]):
            with self.assertRaisesRegex(ValueError, 'default.target'):
                nav.disable(self.root, self.units)
        self.assertEqual(link.readlink(), original)

    def test_nodes_use_configured_domains(self):
        self.settings.update(server_domain_id=5, nav_domain_id=44)
        self.yaml_path.write_text(yaml.safe_dump(self.settings))
        nav.show_nodes(self.root)
        self.assertEqual([c.kwargs['env']['ROS_DOMAIN_ID'] for c in self.commands.call_args_list], ['5', '44'])
        for call in self.commands.call_args_list:
            self.assertIn('ros2 node list --no-daemon', call.args[2])
        control, navigation = self.commands.call_args_list
        self.assertIn('bw_utils.dds_scope --control ros2', control.args[2])
        self.assertIn('bw_utils.dds_scope ros2', navigation.args[2])

    def test_pending_switch_warns_without_changing_journal(self):
        journal = self.home / 'maps/switch.json'
        journal.parent.mkdir()
        journal.write_text('pending')
        with redirect_stdout(StringIO()) as output:
            self.enable()
        self.assertIn('未完成的切图事务', output.getvalue())
        self.assertEqual(journal.read_text(), 'pending')

    def test_service_defaults(self):
        self.assertIn(b'Restart=always', FILES[nav.HOST])
        self.assertIn(b'patrol_v2.launch.py', FILES[nav.HOST])
        self.assertNotIn(b'dds_scope', FILES[nav.HOST])
        for flag in (b'BW_ENABLE_MOTION=false', b'start_bw_bt:=false', b'patrol_guard:=true',
                     b'python3 -m bw_utils.dds_scope ros2 launch'):
            self.assertIn(flag, FILES[nav.NAV])


if __name__ == '__main__':
    unittest.main()
