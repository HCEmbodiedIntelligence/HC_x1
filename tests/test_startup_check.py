import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest

from hc_x1.startup_check import (
    Readiness,
    controls_motion,
    expected_joints,
    inspect_log,
    wait_for_startup,
)

ROOT = Path(__file__).resolve().parents[1]
FAULT = '[ERROR] 控制模式验证失败：A(ERR=6, State=100, ImpType=1)，B(ERR=0, State=3, ImpType=1)\n'


class StartupCheckTests(unittest.TestCase):
    def test_actual_fault_is_reported_before_any_ready_decision(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / 'upper_body.log'
            log.write_text(FAULT + '[ERROR] Marvin 机器人连接失败，节点将继续运行\n')
            lines = []
            result = wait_for_startup(log, [os.getpid()], Readiness(set()),
                                      lambda _: self.fail('failure should be immediate'), 3, False,
                                      output=lines.append)
            self.assertEqual(result, 1)
            self.assertIn('A(ERR=6, State=100', '\n'.join(lines))
            self.assertIn(str(log), '\n'.join(lines))
            # The CLI also reports this without importing rclpy or accessing SDK.
            result = subprocess.run([sys.executable, str(ROOT / 'hc_x1/startup_check.py'),
                                     '--log', str(log)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 1)
            self.assertIn('ERR=6', result.stdout)

    def test_mode_specific_joint_names(self):
        config = {'left_arm': {'arm_joints': [f'L{i}' for i in range(7)]},
                  'right_arm': {'arm_joints': [f'R{i}' for i in range(7)]},
                  'waist': {'joints': ['w1', 'w2', 'w3']}}
        self.assertEqual(len(expected_joints(config, [])), 17)
        self.assertEqual(expected_joints(config, ['arms:=false']), {'w1', 'w2', 'w3'})
        self.assertEqual(len(expected_joints(config, ['waist:=false'])), 14)
        self.assertEqual(len(expected_joints(config, ['arms:=false', 'arms:=true'])), 17)
        config['waist']['enabled'] = False
        self.assertEqual(len(expected_joints(config, [])), 14)

    def test_feedback_requires_complete_finite_unique_and_fresh_samples(self):
        state = Readiness({'L', 'R'})
        state.ready_message(SimpleNamespace(data=True), 10.)
        for names, positions in [(['L'], [0.]), (['L', 'L'], [0., 0.]),
                                 (['L', 'R'], [0., math.nan]), (['L', 'R'], [0.])]:
            state.joint_message(SimpleNamespace(name=names, position=positions), 10.)
            self.assertFalse(state.available(10.1))
        state.joint_message(SimpleNamespace(name=['L', 'R'], position=[.1, .2]), 10.)
        self.assertTrue(state.available(10.1))
        self.assertFalse(state.available(11.1))
        state.ready_message(SimpleNamespace(data=False), 10.2)
        self.assertFalse(state.available(10.2))

    def test_read_only_modes_do_not_require_startup_motion(self):
        config = {
            'left_arm': {'arm_joints': [f'L{i}' for i in range(7)]},
            'right_arm': {'arm_joints': [f'R{i}' for i in range(7)]},
            'waist': {'joints': ['w1', 'w2', 'w3']},
        }
        self.assertTrue(controls_motion(config, []))
        self.assertTrue(controls_motion(
            config, ['left_arm_control:=false', 'waist_control:=false']))
        self.assertFalse(controls_motion(
            config, ['arms_control:=false', 'waist_control:=false']))
        self.assertFalse(controls_motion(
            config, ['arms:=false', 'waist_control:=false']))
        self.assertTrue(controls_motion(
            config, ['arms_control:=false', 'waist_control:=true']))

    def test_waist_home_message_is_not_whole_robot_home_completion(self):
        self.assertFalse(inspect_log('[node]: 腰部回零完成')[1])
        self.assertTrue(inspect_log('[node]: 回零完成')[1])
        self.assertTrue(inspect_log('[node]: 回零完成（双臂未连接，仅腰部）')[1])
        self.assertTrue(inspect_log('[node]: 回零完成: A(ERR=0, State=3, max_err=0.46°), B(ERR=0, State=3, max_err=0.42°)')[1])
        self.assertFalse(inspect_log('[node]: 回零已中止: A(ERR=6, State=100, max_err=10.0°), B(ERR=0, State=3, max_err=0.42°)')[1])

    def test_timeout_never_announces_success(self):
        with tempfile.TemporaryDirectory() as tmp:
            clock = [0.]
            lines = []
            def spin(duration):
                clock[0] += duration
            result = wait_for_startup(Path(tmp) / 'missing.log', [os.getpid()], Readiness({'L'}),
                                      spin, .5, True, clock=lambda: clock[0], output=lines.append)
            self.assertEqual(result, 1)
            self.assertIn('joint_states', '\n'.join(lines))
            self.assertIn('回零完成', '\n'.join(lines))
            self.assertNotIn('检查通过', '\n'.join(lines))

    def test_transient_ready_before_homing_is_not_success(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / 'upper_body.log'
            log.write_text('启动后自动回零至 rest_j_pos\n')
            clock, lines = [0.], []
            state = Readiness({'L'})
            def spin(duration):
                clock[0] += duration
                state.ready_message(SimpleNamespace(data=clock[0] < .3 or clock[0] > 1.), clock[0])
                state.joint_message(SimpleNamespace(name=['L'], position=[0.]), clock[0])
                if clock[0] > 1.:
                    log.write_text('启动后自动回零至 rest_j_pos\n[node]: 回零完成\n')
            result = wait_for_startup(log, [os.getpid()], state, spin, 5, True,
                                      clock=lambda: clock[0], output=lines.append)
            self.assertEqual(result, 0)
            self.assertGreaterEqual(clock[0], 3.)

    @staticmethod
    def _prepare_stub_launcher(root, pgrep_script='#!/bin/sh\nexit 1\n'):
        for name in (
            'install',
            'hc_x1',
            'scripts',
            'src/hc_tj',
            'src/omnihand_o10_rs485_bridge',
            'bin',
            'home',
        ):
            (root / name).mkdir(parents=True, exist_ok=True)
        script = (ROOT / 'start.sh').read_text().replace('/tmp/hc_x1_hardware.lock', str(root / 'lock'))
        script = script.replace('source /opt/ros/humble/setup.bash', ': # test ROS environment')
        (root / 'start.sh').write_text(script)
        (root / 'install/setup.bash').write_text('')
        for helper in ('scripts/x1l_ros_env.sh', 'hc_x1/__init__.py',
                       'hc_x1/launch_config.py', 'hc_x1/yaml_loader.py',
                       'hc_x1/process_group_guard.py', 'hc_x1/supervisor_model.py',
                       'hc_x1/supervisor_cli.py', 'hc_x1/supervisor.py'):
            shutil.copyfile(ROOT / helper, root / helper)
        config = root / 'install/hc_tj_marvin_bridge_cpp/share/hc_tj_marvin_bridge_cpp/config'
        config.mkdir(parents=True)
        for filename in ('hardware.yaml', 'hardware_x1l.yaml', 'common_hardware.yaml'):
            shutil.copyfile(ROOT / 'src/hc_tj/config' / filename, config / filename)
        shutil.copytree(ROOT / 'config', root / 'config')
        (root / 'bin/pgrep').write_text(pgrep_script)
        (root / 'bin/pgrep').chmod(0o755)
        driver = root / 'src/hc_tj/run_hc_tj.sh'
        driver.write_text('#!/bin/bash\nmkdir -p "$HC_X1_LOG_DIR/drivers"\n'
                          'echo "$$" > "$HC_X1_LOG_DIR/drivers/driver.pid"\n'
                          "echo '" + FAULT.strip() + "'\n"
                          'sleep 60 &\nwait\n')
        for name in ('control_adapter.py', 'joint_command_smoother.py'):
            (root / 'hc_x1' / name).write_text('import time\ntime.sleep(60)\n')
        # Run the real read-only checker loop without ROS subscriptions, while
        # the shell owns only stub hardware processes in this temporary tree.
        (root / 'hc_x1/startup_check.py').write_text(
            'import sys,time,argparse\n'
            f'sys.path.insert(0,{str(ROOT)!r})\n'
            'from hc_x1.startup_check import Readiness,wait_for_startup\n'
            'from pathlib import Path\n'
            'p=argparse.ArgumentParser();p.add_argument("--log",type=Path);p.add_argument("--pid",type=int,action="append");a,_=p.parse_known_args()\n'
            'sys.exit(wait_for_startup(a.log,a.pid,Readiness(set()),time.sleep,5,False))\n')

    @staticmethod
    def _run_stub_launcher(root, args, extra_env=None):
        env = dict(
            os.environ,
            HOME=str(root / 'home'),
            PATH=str(root / 'bin') + ':' + os.environ['PATH'],
            HC_X1_LOG_DIR=str(root / 'runtime'),
            HC_X1_STARTUP_TIMEOUT_SEC='5',
            HC_X1_PROFILE='x1l',
        )
        for key in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
                    'ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'CYCLONEDDS_URI',
                    'HC_X1_ROS_DOMAIN_ID', 'HC_X1_RMW_IMPLEMENTATION', 'OMNIHAND_SDK_ROOT',
                    'HC_X1_FORCE_PYTHON_SMOOTHER'):
            env.pop(key, None)
        if extra_env:
            env.update(extra_env)
        process = subprocess.Popen(
            ['bash', str(root / 'start.sh'), *args],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        try:
            output, _ = process.communicate(timeout=10)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        return process.returncode, output

    def test_launcher_exits_and_cleans_fake_drivers_on_initialization_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._prepare_stub_launcher(root)
            returncode, output = self._run_stub_launcher(
                root, ['--no-camera', '--no-hands', '--no-chassis'])
            self.assertNotEqual(returncode, 0, output)
            self.assertIn('ERR=6', output)
            self.assertIn('HC_X1L 启动失败', output)
            self.assertNotIn('HC_X1L 已启动；', output)
            child = int((root / 'runtime/drivers/driver.pid').read_text())
            self.assertFalse(Path(f'/proc/{child}').exists(), output)

    def test_x1l_launcher_starts_hands_with_shared_dds_profile_and_cleans_up(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._prepare_stub_launcher(root)
            shm = root / 'home/shm_profile.xml'
            shm.write_text('<profiles/>\n')
            hand_script = root / 'src/omnihand_o10_rs485_bridge/run_omnihand_rs485.sh'
            hand_script.write_text(
                '#!/bin/bash\n'
                f'echo "$*" >> "{root}/hand_calls.txt"\n'
                'if [[ "$*" == *"--prepare-only"* ]]; then exit 0; fi\n'
                f'echo "$$" > "{root}/hand.pid"\n'
                f'env > "{root}/hand.env"\n'
                'sleep 60 &\nwait\n'
            )
            returncode, output = self._run_stub_launcher(root, ['--no-camera', '--no-chassis'])
            self.assertNotEqual(returncode, 0, output)
            calls = (root / 'hand_calls.txt').read_text().splitlines()
            self.assertEqual(calls, ['--prepare-only', '--skip-uart-config enable_control:=true'])
            hand_env = dict(
                line.split('=', 1)
                for line in (root / 'hand.env').read_text().splitlines()
                if '=' in line
            )
            self.assertEqual(hand_env.get('ROS_DOMAIN_ID'), '0')
            self.assertEqual(hand_env.get('FASTRTPS_DEFAULT_PROFILES_FILE'), str(shm))
            self.assertEqual(hand_env.get('FASTDDS_DEFAULT_PROFILES_FILE'), str(shm))
            self.assertEqual(hand_env.get('OMNIHAND_SDK_ROOT'), str(root / 'vendor/omnihand'))
            hand_pid = int((root / 'hand.pid').read_text())
            self.assertFalse(Path(f'/proc/{hand_pid}').exists(), output)

    def test_x1l_launcher_blocks_stray_hand_bridge_unless_hands_disabled(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            pgrep_script = (
                '#!/bin/sh\n'
                'case "$*" in *omnihand_o10_rs485_bridge_node*) exit 0;; *) exit 1;; esac\n'
            )
            self._prepare_stub_launcher(root, pgrep_script=pgrep_script)
            hand_script = root / 'src/omnihand_o10_rs485_bridge/run_omnihand_rs485.sh'
            hand_script.write_text(f'#!/bin/bash\ntouch "{root}/hand.invoked"\nexit 0\n')

            returncode, output = self._run_stub_launcher(root, ['--no-camera', '--no-chassis'])
            self.assertEqual(returncode, 2, output)
            self.assertIn('omnihand_o10_rs485_bridge_node', output)
            self.assertFalse((root / 'hand.invoked').exists())

            for flag in ('--no-hands', 'hands:=false'):
                with self.subTest(flag=flag):
                    returncode, output = self._run_stub_launcher(
                        root, ['--no-camera', '--no-chassis', flag])
                    self.assertNotEqual(returncode, 0, output)
                    self.assertNotEqual(returncode, 2, output)
                    self.assertFalse((root / 'hand.invoked').exists())

    def test_x1l_launcher_isolates_inherited_cyclonedds_camera_env(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._prepare_stub_launcher(root)
            hand_script = root / 'src/omnihand_o10_rs485_bridge/run_omnihand_rs485.sh'
            hand_script.write_text(
                '#!/bin/bash\n'
                'if [[ "$*" == *"--prepare-only"* ]]; then exit 0; fi\n'
                f'env > "{root}/hand.env"\n'
                'sleep 60 &\nwait\n'
            )
            returncode, output = self._run_stub_launcher(
                root,
                ['--no-camera', '--no-chassis'],
                extra_env={
                    'ROS_DOMAIN_ID': '21',
                    'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
                    'CYCLONEDDS_URI': 'file:///home/niic/cyclonedds/cyclonedds.xml',
                },
            )
            self.assertNotEqual(returncode, 0, output)
            self.assertIn('忽略当前 Shell 继承的 ROS_DOMAIN_ID=21', output)
            self.assertIn('忽略当前 Shell 继承的 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp', output)
            hand_env = dict(
                line.split('=', 1)
                for line in (root / 'hand.env').read_text().splitlines()
                if '=' in line
            )
            self.assertEqual(hand_env.get('ROS_DOMAIN_ID'), '0')
            self.assertEqual(hand_env.get('RMW_IMPLEMENTATION'), 'rmw_fastrtps_cpp')
            self.assertNotIn('CYCLONEDDS_URI', hand_env)

    def test_x1l_launcher_allows_explicit_domain_override_and_blocks_camera_domain_collision(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._prepare_stub_launcher(root)
            hand_script = root / 'src/omnihand_o10_rs485_bridge/run_omnihand_rs485.sh'
            hand_script.write_text(
                '#!/bin/bash\n'
                'if [[ "$*" == *"--prepare-only"* ]]; then exit 0; fi\n'
                f'env > "{root}/hand.env"\n'
                'sleep 60 &\nwait\n'
            )
            returncode, output = self._run_stub_launcher(
                root,
                ['--no-camera', '--no-chassis'],
                extra_env={'HC_X1_ROS_DOMAIN_ID': '5'},
            )
            self.assertNotEqual(returncode, 0, output)
            hand_env = dict(
                line.split('=', 1)
                for line in (root / 'hand.env').read_text().splitlines()
                if '=' in line
            )
            self.assertEqual(hand_env.get('ROS_DOMAIN_ID'), '5')

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._prepare_stub_launcher(root)
            returncode, output = self._run_stub_launcher(
                root,
                ['--no-chassis', '--no-hands'],
                extra_env={'HC_X1_ROS_DOMAIN_ID': '21'},
            )
            self.assertEqual(returncode, 2, output)
            self.assertIn('不能与相机域', output)
            self.assertFalse((root / 'runtime/drivers/driver.pid').exists())

    def test_x1_default_launcher_uses_domain_13_and_cleans_up(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._prepare_stub_launcher(root)
            hand_script = root / 'src/omnihand_o10_rs485_bridge/run_omnihand_rs485.sh'
            hand_script.write_text(
                '#!/bin/bash\n'
                'if [[ "$*" == *"--prepare-only"* ]]; then exit 0; fi\n'
                f'env > "{root}/hand.env"\n'
                'sleep 60 &\nwait\n'
            )
            env = dict(
                os.environ,
                HOME=str(root / 'home'),
                PATH=str(root / 'bin') + ':' + os.environ['PATH'],
                HC_X1_LOG_DIR=str(root / 'runtime'),
                HC_X1_STARTUP_TIMEOUT_SEC='5',
            )
            for key in ('HC_X1_PROFILE', 'ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'CYCLONEDDS_URI'):
                env.pop(key, None)
            process = subprocess.Popen(
                ['bash', str(root / 'start.sh'), '--no-camera', '--no-chassis'],
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                start_new_session=True,
            )
            try:
                output, _ = process.communicate(timeout=10)
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            self.assertNotEqual(process.returncode, 0, output)
            self.assertIn('HC_X1 启动失败', output)
            hand_env = dict(
                line.split('=', 1)
                for line in (root / 'hand.env').read_text().splitlines()
                if '=' in line
            )
            self.assertEqual(hand_env.get('ROS_DOMAIN_ID'), '13')
            self.assertEqual(hand_env.get('RMW_IMPLEMENTATION'), 'rmw_fastrtps_cpp')


if __name__ == '__main__':
    unittest.main()
