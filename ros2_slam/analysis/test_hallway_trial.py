import ast
import contextlib
import importlib.util
import io
import json
from pathlib import Path
import sys
import tarfile
import tempfile
import types
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


guard = load("motion_guard", ROOT / "local_nodes/motion_freshness.py")
runner = load("trial_runner", ROOT / "run_hallway_trial.py")


def session_method(name, namespace):
    tree = ast.parse((ROOT / "local_nodes/mapping_session.py").read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef))
    fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)
    exec(compile(ast.fix_missing_locations(ast.Module(body=[fn], type_ignores=[])),
                 "session_method", "exec"), namespace)
    return namespace[name]


class HallwayTrialTest(unittest.TestCase):
    def test_wall_measurements_are_complete_bounded_and_parallel(self):
        self.assertEqual(
            runner.validate_wall_measurements(
                'wall_stop_scan', 'left', .75, .78),
            {'side': 'left', 'distance_start_m': .75,
             'distance_end_m': .78})
        self.assertIsNone(runner.validate_wall_measurements(
            'generic', None, None, None))
        for values in (
                ('wall_stop_scan', None, .75, .75),
                ('wall_stop_scan', 'left', .75, None),
                ('wall_stop_scan', 'left', .10, .10),
                ('wall_stop_scan', 'left', .75, .81),
                ('generic', 'left', .75, .75)):
            with self.assertRaises(ValueError):
                runner.validate_wall_measurements(*values)

    def test_named_process_uses_session_pair_list_and_requires_one_match(self):
        imu = object()
        rf2o = object()
        processes = [('imu', imu), ('rf2o', rf2o)]
        self.assertIs(runner.named_process(processes, 'rf2o'), rf2o)
        with self.assertRaisesRegex(RuntimeError, 'found 0'):
            runner.named_process(processes, 'missing')
        with self.assertRaisesRegex(RuntimeError, 'found 2'):
            runner.named_process(processes + [('rf2o', object())], 'rf2o')

    def test_replay_topic_set_command_and_readiness(self):
        topics = runner.replay_topics('imu_yaw')
        self.assertIn('/scan', topics)
        self.assertIn('/scan_slam', topics)
        self.assertIn('/odom_rf2o_raw', topics)
        self.assertNotIn('/odom_rf2o_raw', runner.replay_topics('rf2o'))
        wheel_topics = runner.replay_topics('wheel_imu_yaw')
        self.assertIn('/odom_wheel_raw', wheel_topics)
        self.assertIn('/odom_rf2o_raw', wheel_topics)
        wall_topics = runner.replay_topics(
            'wheel_imu_yaw', include_raw_rf2o=False)
        self.assertIn('/odom_wheel_raw', wall_topics)
        self.assertIn('/imu/data_raw', wall_topics)
        self.assertNotIn('/odom_rf2o_raw', wall_topics)
        self.assertIn('/imu/data_raw', wheel_topics)
        command = runner.replay_recorder_command(
            Path('/tmp/replay recorder.py'), Path('/dev/shm/a b'), 'imu_yaw')
        self.assertIn("python3 -u ", command)
        self.assertIn("replay recorder.py", command)
        self.assertIn("--output ", command)
        self.assertIn("a b", command)
        log = "REPLAY_RECORDER_READY version=1\n" + "\n".join(
            'REPLAY_TOPIC_FIRST topic=' + topic for topic in topics)
        runner.require_replay_ready(log, topics)
        with self.assertRaises(RuntimeError):
            runner.require_replay_ready(log.replace('/scan_slam', '/missing'), topics)
        with tempfile.TemporaryDirectory() as directory:
            log_path = Path(directory) / 'recorder.log'
            log_path.write_text(log)
            process = types.SimpleNamespace(poll=lambda: None)
            runner.wait_for_replay_ready(log_path, topics, process, timeout=.1)
            log_path.write_text('recorder failed')
            process = types.SimpleNamespace(poll=lambda: 1)
            with self.assertRaisesRegex(RuntimeError, 'exited before readiness'):
                runner.wait_for_replay_ready(log_path, topics, process, timeout=.1)
        with self.assertRaises(ValueError):
            runner.replay_topics('invalid')

    def test_raw_rf2o_comparison_is_disabled_only_for_wall_wheel_protocol(self):
        self.assertFalse(runner.raw_rf2o_comparison_enabled(
            'wall_stop_scan', 'wheel_imu_yaw'))
        self.assertTrue(runner.raw_rf2o_comparison_enabled(
            'generic', 'wheel_imu_yaw'))
        self.assertTrue(runner.raw_rf2o_comparison_enabled(
            'wall_stop_scan', 'imu_yaw'))

    def test_rf2o_policy_wait_handles_slow_start_and_early_exit(self):
        marker_log = (
            'RF2O_PYRAMID_POLICY version=1 '
            'skip_rank_deficient_coarse=true require_finest=true\n'
            'RF2O_ESTIMATE_POLICY version=1 '
            'reference_max_s=0.35 deadband=off\n')
        with tempfile.TemporaryDirectory() as directory:
            log_path = Path(directory) / 'rf2o.log'
            log_path.write_text('')
            polls = []

            def delayed_poll():
                polls.append(True)
                if len(polls) == 2:
                    log_path.write_text(marker_log)
                return None

            runner.wait_for_rf2o_policies(
                log_path, types.SimpleNamespace(poll=delayed_poll),
                'off', timeout=1.0)
            self.assertGreaterEqual(len(polls), 2)

            log_path.write_text('startup failed\n')
            exited = types.SimpleNamespace(poll=lambda: 1)
            with self.assertRaisesRegex(RuntimeError, 'exited before policy'):
                runner.wait_for_rf2o_policies(
                    log_path, exited, 'off', timeout=0.1)

    def test_replay_capture_is_validated_and_archived_in_ram(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            bag = base / 'trial_replay_bag'; bag.mkdir()
            database = bag / 'capture.sqlite3'
            connection = runner.sqlite3.connect(str(database))
            connection.execute('CREATE TABLE messages (topic TEXT, payload TEXT)')
            topics = runner.replay_topics('imu_yaw')
            for topic in topics:
                connection.execute('INSERT INTO messages VALUES (?, ?)', (topic, '{}'))
            connection.commit(); connection.close()
            runner.write_json(bag / 'summary.json', {
                'version': 1, 'drops': 0, 'writer_errors': []})
            archive = base / 'trial_replay_bag.tar.gz'
            info_path = base / 'replay_capture_info.json'
            result = runner.finalize_replay_capture(bag, archive, info_path, topics)
            self.assertEqual(result['status'], 'complete')
            self.assertGreater(result['database_bytes'], 0)
            self.assertEqual(result['archive_sha256'], runner.sha256_file(archive))
            self.assertEqual(json.loads(info_path.read_text())['integrity_check'], 'ok')
            with tarfile.open(archive) as saved:
                self.assertTrue(any(member.name.endswith('capture.sqlite3') for member in saved))

    def test_source_commit_can_be_pinned_for_exported_snapshot(self):
        commit = 'A' * 40
        self.assertEqual(runner.resolve_source_git_head(ROOT, commit),
                         ('a' * 40, 'argument'))
        with self.assertRaises(ValueError):
            runner.resolve_source_git_head(ROOT, 'not-a-commit')

    def test_karto_guard_decision_summary_is_bounded_and_complete(self):
        log = "\n".join([
            "[slam] KARTO_SEQ_DECISION accepted=1 reason=accepted response=0.52 "
            "translation_correction=0.03 rotation_correction=0.04 accepted_count=1 rejected_count=0",
            "[slam] KARTO_SEQ_DECISION accepted=0 reason=low_response response=0.17 "
            "translation_correction=0.18 rotation_correction=0.25 accepted_count=1 rejected_count=1",
        ])
        summary = runner.parse_karto_decisions(log)
        self.assertTrue(summary['complete'])
        self.assertEqual(summary['accepted'], 1)
        self.assertEqual(summary['rejected'], 1)
        self.assertEqual(summary['rejection_reasons'], {'low_response': 1})
        self.assertEqual(summary['minimum_accepted_response'], .52)
        self.assertEqual(summary['maximum_rejected_response'], .17)
        self.assertEqual(summary['maximum_accepted_translation_correction'], .03)
        self.assertFalse(runner.parse_karto_decisions(
            'KARTO_SEQ_DECISION accepted=bad')['complete'])

    def test_karto_graph_diagnostics_separate_near_loop_and_optimization(self):
        log = "\n".join([
            "KARTO_NEAR_DECISION state_id=7 chain_size=10 accepted=1 response=0.42 "
            "translation_correction=0.03 rotation_correction=0.01",
            "KARTO_NEAR_DECISION state_id=8 chain_size=12 accepted=0 response=0.08 "
            "translation_correction=0.14 rotation_correction=0.20",
            "KARTO_LOOP_DECISION stage=coarse state_id=20 chain_size=15 accepted=1 "
            "response=0.51 translation_correction=0.07 rotation_correction=0.03 "
            "variance_x=0.1 variance_y=0.2",
            "KARTO_LOOP_DECISION stage=fine state_id=20 chain_size=15 accepted=0 "
            "response=0.41 translation_correction=0.08 rotation_correction=0.04 "
            "variance_x=0.1 variance_y=0.2",
            "KARTO_OPTIMIZATION_SUMMARY correction_count=20 applied_count=19 "
            "maximum_translation=0.11 maximum_rotation=0.05",
        ])
        summary = runner.parse_karto_graph_diagnostics(log)
        self.assertTrue(summary['complete'])
        self.assertEqual(summary['near_chain']['attempted'], 2)
        self.assertEqual(summary['near_chain']['accepted'], 1)
        self.assertEqual(summary['loop']['coarse']['accepted'], 1)
        self.assertEqual(summary['loop']['fine']['rejected'], 1)
        self.assertEqual(summary['optimization_count'], 1)
        self.assertEqual(summary['maximum_optimization_translation'], .11)
        self.assertFalse(runner.parse_karto_graph_diagnostics(
            'KARTO_NEAR_DECISION accepted=bad')['complete'])

    def test_lidar_mode_marker_and_summary(self):
        for mode, size in (('blocking', 5), ('batched', 200)):
            self.assertEqual(runner.lidar_reader_command('python3 bridge.py', mode),
                             'env JETBOT_LIDAR_READER='+mode+' python3 bridge.py')
            marker = 'LIDAR_ACQUISITION version=1 mode={} batch_bytes={} max_buffer_bytes=3000'.format(mode,size)
            runner.require_lidar_reader(marker+'\n', mode)
            with self.assertRaises(RuntimeError): runner.require_lidar_reader('', mode)
            with self.assertRaises(RuntimeError): runner.require_lidar_reader(marker.replace('3000','6000'), mode)
            result = runner.parse_lidar_acquisition(marker+'\nLIDAR_TIMING_SUMMARY {"recovery_count":0}\n')
            self.assertTrue(result['complete'])
            self.assertEqual(result['summaries'][0]['recovery_count'], 0)
        self.assertFalse(runner.parse_lidar_acquisition('LIDAR_TIMING_SUMMARY broken')['complete'])

    def test_lidar_resampling_is_explicit_and_verified(self):
        for mode in ('legacy', 'cartesian'):
            command = runner.lidar_resampling_command('python3 bridge.py', mode)
            self.assertEqual(command,
                             'env JETBOT_LIDAR_RESAMPLING='+mode+' python3 bridge.py')
            marker = 'LIDAR_RESAMPLING version=1 mode='+mode
            runner.require_lidar_resampling(marker+'\n', mode)
            with self.assertRaises(RuntimeError):
                runner.require_lidar_resampling('', mode)
        with self.assertRaises(ValueError):
            runner.lidar_resampling_command('python3 bridge.py', 'invalid')

    def test_lidar_stamp_model_is_explicit_and_verified(self):
        for mode in ('publish', 'boundary_end'):
            command = runner.lidar_stamp_command('python3 bridge.py', mode)
            self.assertEqual(command,
                             'env JETBOT_LIDAR_STAMP_MODEL='+mode+' python3 bridge.py')
            marker = 'LIDAR_STAMP_MODEL version=1 mode='+mode
            runner.require_lidar_stamp(marker+'\n', mode)
            with self.assertRaises(RuntimeError):
                runner.require_lidar_stamp('', mode)
        with self.assertRaises(ValueError):
            runner.lidar_stamp_command('python3 bridge.py', 'invalid')
        with mock.patch.object(
                sys, 'argv',
                ['trial', 'bad_stamp_pair', '--lidar-stamp-model',
                 'boundary_end']):
            with self.assertRaises(SystemExit):
                runner.main()

    def test_scan_deskew_is_explicit_bounded_and_verified(self):
        marker = (
            'SCAN_DESKEW_RELAY_READY version=1 '
            'mode=measured_boundary_zero_offset_se2 '
            'pose_source=wheel_translation_plus_phidget_yaw delay_s=0.300')
        runner.require_scan_deskew(marker + '\n', True)
        runner.require_scan_deskew('', False)
        with self.assertRaises(RuntimeError):
            runner.require_scan_deskew('', True)
        with self.assertRaises(RuntimeError):
            runner.require_scan_deskew(marker + '\n', False)
        invalid = [
            ['trial', 'bad_odom', '--deskew-scans'],
            ['trial', 'bad_stamp', '--deskew-scans', '--odom',
             'wheel_imu_yaw'],
            ['trial', 'bad_resampling', '--deskew-scans', '--odom',
             'wheel_imu_yaw', '--lidar-stamp-model', 'boundary_end',
             '--lidar-reader', 'batched'],
        ]
        for arguments in invalid:
            with mock.patch.object(sys, 'argv', arguments):
                with self.assertRaises(SystemExit):
                    runner.main()

    def test_lidar_contract_failure_prevents_any_process_start(self):
        with mock.patch.object(runner.subprocess, 'check_call',
                side_effect=runner.subprocess.CalledProcessError(1,'driver contract')), \
             mock.patch.object(runner.subprocess, 'Popen') as spawn, \
             mock.patch.object(runner.tempfile, 'mkdtemp') as make_trial, \
             mock.patch.object(sys, 'argv', ['trial','test','--lidar-reader','batched']):
            with self.assertRaises(runner.subprocess.CalledProcessError): runner.main()
            spawn.assert_not_called()
            make_trial.assert_not_called()
    def test_estimate_policy_and_deadband_are_verified(self):
        base = 'ros2 run rf2o_laser_odometry rf2o_laser_odometry_node --ros-args -p publish_tf:=false'
        self.assertEqual(runner.rf2o_deadband_command(base, None), base)
        command = runner.rf2o_deadband_command(base, 'off')
        self.assertEqual(command.count('--ros-args'), 1)
        self.assertTrue(command.endswith('-p suppress_small_motion:=false'))
        self.assertIn('publish_tf:=false', command)
        marker = 'RF2O_ESTIMATE_POLICY version=1 reference_max_s=0.35 deadband=off'
        runner.require_estimate_policy(marker+'\n', 'off')
        for bad in ('', marker.replace('off','legacy'), marker.replace('version=1','version=0')):
            with self.assertRaises(RuntimeError): runner.require_estimate_policy(bad, 'off')
        log = marker+'\nRF2O_VALIDITY_SUMMARY {"version":1,"accepted":100,"rejected":2}\n'
        self.assertTrue(runner.parse_rf2o_validity(log)['complete'])
        self.assertEqual(runner.parse_rf2o_validity(log)['summaries'][0]['rejected'], 2)
        self.assertFalse(runner.parse_rf2o_validity(marker)['complete'])
        self.assertFalse(runner.parse_rf2o_validity(log+'RF2O_REJECT_INPUT bad\n')['complete'])

    def test_logging_control_preserves_parameters_and_info_baseline(self):
        import shlex
        for command in ('ros2 run rf2o_laser_odometry rf2o_laser_odometry_node',
                        'ros2 run rf2o_laser_odometry rf2o_laser_odometry_node '
                        '--ros-args -p odom_topic:=/odom_rf2o_raw -p publish_tf:=false'):
            self.assertEqual(runner.rf2o_logging_command(command, 'info'), command)
            args = shlex.split(runner.rf2o_logging_command(command, 'warn'))
            self.assertEqual(args.count('--ros-args'), 1)
            self.assertEqual(args[-2:], ['--log-level', 'warn'])
            self.assertEqual(args[:len(shlex.split(command))], shlex.split(command))
        with self.assertRaises(ValueError):
            runner.rf2o_logging_command('ros2 run example node', 'invalid')

    def test_logging_parser_failure_prevents_starting_trial(self):
        with mock.patch.object(runner.subprocess, 'check_call',
                side_effect=runner.subprocess.CalledProcessError(1, 'rcl probe')), \
             mock.patch.object(runner.subprocess, 'Popen') as spawn, \
             mock.patch.object(runner.tempfile, 'mkdtemp') as make_trial, \
             mock.patch.object(sys, 'argv', ['trial', 'test', '--rf2o-log-level', 'warn']):
            with self.assertRaises(runner.subprocess.CalledProcessError):
                runner.main()
            spawn.assert_not_called()
            make_trial.assert_not_called()

    def test_logging_parser_probe_uses_shared_rcl_without_creating_node(self):
        with mock.patch.object(runner.subprocess, 'check_call') as call:
            runner.check_rcl_logging('info')
            call.assert_not_called()
            runner.check_rcl_logging('warn')
            command = call.call_args[0][0]
            contexts = []
            fake = types.SimpleNamespace(init=lambda **kw:contexts.append(kw['args']),
                shutdown=lambda:contexts.append('shutdown'))
            with mock.patch.dict(sys.modules, {'rclpy':fake}):
                exec(command[2], {})
            self.assertEqual(contexts, [['rf2o_logging_check', '--ros-args', '--log-level', 'warn'], 'shutdown'])

    def test_motion_rejects_old_future_missing_and_nonfinite_data(self):
        fresh = {"stamp_s": 9.9, "receipt_mono": 19.9}
        guard.require_fresh_motion(fresh, fresh, 10., 20.)
        for bad in (None, {"stamp_s": 9., "receipt_mono": 20.},
                    {"stamp_s": 10., "receipt_mono": 19.},
                    {"stamp_s": 11., "receipt_mono": 20.},
                    {"stamp_s": float("nan"), "receipt_mono": 20.}):
            for pair in ((bad, fresh), (fresh, bad)):
                with self.assertRaises(RuntimeError):
                    guard.require_fresh_motion(*pair, 10., 20.)

    def test_stale_drive_rejected_but_zero_command_always_allowed(self):
        commands = []
        def reject(): raise guard.MotionDataStaleError("stale")
        node = types.SimpleNamespace(motion_guard_enabled=True, require_motion_data=reject,
            robot=types.SimpleNamespace(set_motors=lambda a, b: commands.append((a, b))))
        drive = session_method("drive", dict(clamp=lambda x: x, MOTOR_DIR_L=1,
            MOTOR_DIR_R=1, BIAS_L=1, BIAS_R=1,
            MotionDataStaleError=guard.MotionDataStaleError,
            MOTION_STALE_RECOVERY_ENABLED=False))
        with self.assertRaises(RuntimeError): drive(node, .2, .2)
        self.assertEqual(commands, [])
        drive(node, 0., 0.)
        self.assertEqual(commands, [(0., 0.)])

    def test_stationary_phase_rejects_motion(self):
        node = types.SimpleNamespace(stationary_only=True)
        check = session_method("require_motion_data", {})
        with self.assertRaisesRegex(RuntimeError, "disabled"): check(node)

    def test_turn_speed_adjustment_stops_and_is_bounded(self):
        stopped = []
        node = types.SimpleNamespace(
            turn_speed=.18,
            turn_speed_changes=[],
            stop_robot=lambda: stopped.append(True),
        )
        adjust = session_method("adjust_turn_speed", dict(
            MIN_TURN_SPEED=.08,
            MAX_TURN_SPEED=.30,
            time=types.SimpleNamespace(time=lambda: 123.),
        ))
        adjust(node, -.02)
        self.assertEqual(node.turn_speed, .16)
        self.assertEqual(node.turn_speed_changes[-1], {
            "time_unix": 123., "turn_speed": .16})
        for unused in range(10):
            adjust(node, -.02)
        self.assertEqual(node.turn_speed, .08)
        for unused in range(20):
            adjust(node, .02)
        self.assertEqual(node.turn_speed, .30)
        self.assertEqual(len(stopped), 31)

    def test_drive_speed_adjustment_is_bounded_and_visible(self):
        node = types.SimpleNamespace(speed=.25)
        adjust = session_method("adjust_drive_speed", dict(
            MIN_DRIVE_SPEED=.15,
            MAX_DRIVE_SPEED=.60,
        ))
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            adjust(node, -.05)
            adjust(node, -.05)
            adjust(node, -.05)
        self.assertEqual(node.speed, .15)
        self.assertIn("Drive speed: 0.15", output.getvalue())
        with contextlib.redirect_stdout(output):
            for unused in range(20):
                adjust(node, .05)
        self.assertEqual(node.speed, .60)

    def test_p_key_is_drive_speed_decrease_alias(self):
        keys = iter(["p", "q"])
        adjustments = []
        stopped = []
        node = types.SimpleNamespace(
            moving=False,
            motion_guard_enabled=False,
            odom_mode="imu_yaw",
            require_processes_alive=lambda: None,
            print_controls=lambda: None,
            adjust_drive_speed=lambda delta: adjustments.append(delta),
            update_watchdog=lambda: None,
            stop_robot=lambda: stopped.append(True),
        )
        ns = dict(
            DRIVE_SPEED_STEP=.05,
            rclpy=types.SimpleNamespace(
                ok=lambda: True,
                spin_once=lambda *args, **kwargs: None),
            sys=types.SimpleNamespace(stdin=types.SimpleNamespace(
                fileno=lambda: 0,
                read=lambda unused_count: next(keys))),
            select=types.SimpleNamespace(
                select=lambda *args: ([object()], [], [])),
            termios=types.SimpleNamespace(
                tcgetattr=lambda unused_fd: "saved",
                TCSADRAIN=1,
                tcsetattr=lambda *args: None),
            tty=types.SimpleNamespace(setcbreak=lambda unused_fd: None),
        )
        with contextlib.redirect_stdout(io.StringIO()):
            session_method("teleop_loop", ns)(node)
        self.assertEqual(adjustments, [-.05])
        self.assertTrue(stopped)

    def test_slam_settles_before_rf2o_and_scan_relay_follows(self):
        import shlex
        started = []
        node = types.SimpleNamespace(
            odom_mode='imu_yaw',
            scan_distance_gate_mode='motion_aware',
            slam_params_file='/tmp/profile.yaml',
            start_process=lambda name, command: started.append(name),
        )
        namespace = dict(
            time=types.SimpleNamespace(sleep=lambda seconds: None),
            shlex=shlex,
            LOCAL_NODES='/snapshot',
            LASER_X=0.,
            LASER_Y=0.,
            LASER_Z=.12,
            LASER_YAW=0.,
            BASE_FRAME='base_link',
            LASER_FRAME='laser',
            SCAN_DESKEW_ENABLED=False,
        )
        session_method('start_stack', namespace)(node)
        self.assertEqual(started, [
            'imu', 'lidar', 'static_tf', 'imu_yaw_odom',
            'slam', 'rf2o', 'scan_delay'])
        self.assertLess(started.index('slam'), started.index('rf2o'))
        self.assertLess(started.index('rf2o'), started.index('scan_delay'))

    def test_wheel_imu_mode_is_explicit_receive_only_source_with_rf2o_comparator(self):
        import shlex
        started = []
        commands = {}
        node = types.SimpleNamespace(
            odom_mode='wheel_imu_yaw',
            scan_distance_gate_mode='motion_aware',
            slam_params_file='/tmp/profile.yaml',
            start_process=lambda name, command: (
                started.append(name), commands.__setitem__(name, command)),
        )
        namespace = dict(
            time=types.SimpleNamespace(sleep=lambda seconds: None),
            shlex=shlex,
            LOCAL_NODES='/snapshot',
            LASER_X=0., LASER_Y=0., LASER_Z=.12, LASER_YAW=0.,
            BASE_FRAME='base_link', LASER_FRAME='laser',
            WHEEL_SERIAL_PORT='/dev/wheel',
            WHEEL_VELOCITY_SCALE=-0.0076,
            WHEEL_MAXIMUM_GAP=.1,
            WHEEL_PUBLISH_RATE=20.0,
            SCAN_DESKEW_ENABLED=False,
            RAW_RF2O_COMPARISON_ENABLED=True,
        )
        session_method('start_stack', namespace)(node)
        self.assertEqual(started, [
            'imu', 'lidar', 'static_tf', 'wheel_odom', 'imu_yaw_odom',
            'slam', 'rf2o', 'scan_delay'])
        self.assertIn('--port /dev/wheel', commands['wheel_odom'])
        self.assertIn('--velocity-scale -0.0076', commands['wheel_odom'])
        self.assertIn('--publish-rate 20.0', commands['wheel_odom'])
        self.assertIn('--raw-odom-topic /odom_wheel_raw',
                      commands['imu_yaw_odom'])
        self.assertIn('odom_topic:=/odom_rf2o_raw', commands['rf2o'])
        self.assertIn('publish_tf:=false', commands['rf2o'])

    def test_wheel_imu_deskew_replaces_only_the_scan_relay(self):
        import shlex
        started = []
        commands = {}
        node = types.SimpleNamespace(
            odom_mode='wheel_imu_yaw',
            scan_distance_gate_mode='motion_aware',
            slam_params_file='/tmp/profile.yaml',
            start_process=lambda name, command: (
                started.append(name), commands.__setitem__(name, command)),
        )
        namespace = dict(
            time=types.SimpleNamespace(sleep=lambda seconds: None),
            shlex=shlex, LOCAL_NODES='/snapshot',
            LASER_X=.01, LASER_Y=-.02, LASER_Z=.12, LASER_YAW=3.14,
            BASE_FRAME='base_link', LASER_FRAME='laser',
            WHEEL_SERIAL_PORT='/dev/wheel', WHEEL_VELOCITY_SCALE=-.0076,
            WHEEL_MAXIMUM_GAP=.1, WHEEL_PUBLISH_RATE=20.,
            SCAN_DESKEW_ENABLED=True,
            RAW_RF2O_COMPARISON_ENABLED=True,
        )
        session_method('start_stack', namespace)(node)
        self.assertEqual(started[-1], 'scan_delay')
        self.assertIn('scan_deskew_relay.py', commands['scan_delay'])
        self.assertIn('--laser-x 0.01', commands['scan_delay'])
        self.assertNotIn('scan_delay_node.py', commands['scan_delay'])

    def test_wall_wheel_mode_omits_optional_rf2o_comparator(self):
        import shlex
        started = []
        node = types.SimpleNamespace(
            odom_mode='wheel_imu_yaw',
            scan_distance_gate_mode='motion_aware',
            slam_params_file='/tmp/profile.yaml',
            start_process=lambda name, command: started.append(name),
        )
        namespace = dict(
            time=types.SimpleNamespace(sleep=lambda seconds: None),
            shlex=shlex, LOCAL_NODES='/snapshot',
            LASER_X=0., LASER_Y=0., LASER_Z=.12, LASER_YAW=3.14,
            BASE_FRAME='base_link', LASER_FRAME='laser',
            WHEEL_SERIAL_PORT='/dev/wheel', WHEEL_VELOCITY_SCALE=-.0076,
            WHEEL_MAXIMUM_GAP=.1, WHEEL_PUBLISH_RATE=20.,
            SCAN_DESKEW_ENABLED=True,
            RAW_RF2O_COMPARISON_ENABLED=False,
        )
        session_method('start_stack', namespace)(node)
        self.assertNotIn('rf2o', started)
        self.assertIn('wheel_odom', started)
        self.assertIn('imu_yaw_odom', started)
        self.assertIn('scan_delay', started)

    def test_mapping_guard_detects_standalone_encoder_capture(self):
        text = (ROOT / 'local_nodes' / 'mapping_session.py').read_text()
        self.assertIn('"capture_waveshare_encoder.py"', text)

    def test_stale_during_motion_stops_and_restores_terminal(self):
        stopped, restored = [], []
        def reject(): raise guard.MotionDataStaleError('MOTION_DATA_STALE scan')
        node = types.SimpleNamespace(moving=True, motion_guard_enabled=True,
            odom_mode='imu_yaw', require_motion_data=reject,
            require_processes_alive=lambda:None, print_controls=lambda:None,
            stop_robot=lambda:stopped.append(True))
        ns = dict(rclpy=types.SimpleNamespace(ok=lambda:True, spin_once=lambda *a, **kw:None),
            sys=types.SimpleNamespace(stdin=types.SimpleNamespace(fileno=lambda:0)),
            termios=types.SimpleNamespace(tcgetattr=lambda fd:'saved', TCSADRAIN=1,
                tcsetattr=lambda *a:restored.append(True)),
            tty=types.SimpleNamespace(setcbreak=lambda fd:None),
            MotionDataStaleError=guard.MotionDataStaleError,
            MOTION_STALE_RECOVERY_ENABLED=False)
        with self.assertRaisesRegex(RuntimeError, 'MOTION_DATA_STALE'):
            session_method('teleop_loop', ns)(node)
        self.assertTrue(stopped)
        self.assertTrue(restored)

    def test_wall_stale_motion_is_stopped_and_command_is_rejected(self):
        motor_commands = []
        handled = []
        node = types.SimpleNamespace(
            motion_guard_enabled=True,
            motion_stale_latched=False,
            require_motion_data=lambda: (_ for _ in ()).throw(
                guard.MotionDataStaleError('MOTION_DATA_STALE scan')),
            handle_motion_data_stale=lambda error: handled.append(str(error)),
            robot=types.SimpleNamespace(
                set_motors=lambda left, right: motor_commands.append(
                    (left, right))),
        )
        namespace = dict(
            MotionDataStaleError=guard.MotionDataStaleError,
            MOTION_STALE_RECOVERY_ENABLED=True,
            clamp=lambda value: value,
            MOTOR_DIR_L=1.0, MOTOR_DIR_R=1.0,
            BIAS_L=1.0, BIAS_R=1.0,
        )

        accepted = session_method('drive', namespace)(node, .15, .15)

        self.assertFalse(accepted)
        self.assertEqual(handled, ['MOTION_DATA_STALE scan'])
        self.assertEqual(motor_commands, [])

        node.require_motion_data = lambda: None
        node.motion_stale_latched = True
        with contextlib.redirect_stdout(io.StringIO()) as output:
            accepted = session_method('drive', namespace)(node, .15, .15)

        self.assertTrue(accepted)
        self.assertFalse(node.motion_stale_latched)
        self.assertEqual(motor_commands, [(.15, .15)])
        self.assertIn('MOTION DATA RECOVERED', output.getvalue())

    def test_rejected_forward_command_does_not_mark_robot_moving(self):
        node = types.SimpleNamespace(
            speed=.15, moving=False, last_motor_command=None,
            drive=lambda left, right: False)

        session_method('forward', {'time': types.SimpleNamespace(
            monotonic=lambda: 12.0)})(node)

        self.assertFalse(node.moving)
        self.assertIsNone(node.last_motor_command)

    def test_wall_stale_handler_stops_and_records_safety_pause(self):
        stopped = []
        node = types.SimpleNamespace(
            stop_robot=lambda: stopped.append(True),
            motion_stale_events=[], motion_stale_latched=False)
        with contextlib.redirect_stdout(io.StringIO()) as output:
            session_method('handle_motion_data_stale', {
                'time': types.SimpleNamespace(time=lambda: 123.0),
            })(node, guard.MotionDataStaleError('MOTION_DATA_STALE scan'))

        self.assertEqual(stopped, [True])
        self.assertTrue(node.motion_stale_latched)
        self.assertEqual(node.motion_stale_events, [{
            'time_unix': 123.0, 'message': 'MOTION_DATA_STALE scan'}])
        self.assertIn('Motion will never resume automatically',
                      output.getvalue())

    def test_archive_snapshots_sources_and_preserves_failure_evidence(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory); root = base / "ram_trial"; root.mkdir()
            source = base / "installed"; source.mkdir()
            original = b"# preserved installed source\n"
            (source / "node.py").write_bytes(original)
            hashes = runner.snapshot_sources(source, root / "sources")
            self.assertIn("node.py", hashes)
            runner.write_json(root / "trial_manifest.json", {"status": "failed"})
            (root / "observer.jsonl").write_text('{"kind":"stop"}\n')
            target = base / "trial.tar.gz"
            runner.archive_trial(root, target)
            self.assertEqual((source / "node.py").read_bytes(), original)
            with tarfile.open(target) as bundle:
                self.assertEqual(json.load(bundle.extractfile("ram_trial/trial_manifest.json"))["status"], "failed")
                self.assertEqual(bundle.extractfile("ram_trial/sources/node.py").read(), original)
            saved = target.read_bytes()
            with self.assertRaises(FileExistsError): runner.archive_trial(root, target)
            self.assertEqual(target.read_bytes(), saved)
            self.assertTrue(root.exists())

    def test_full_runner_archives_on_session_failure_and_stops_observer(self):
        self.exercise_runner(failed=True)

    def test_full_runner_preserves_normal_completion(self):
        self.exercise_runner(failed=False)

    def exercise_runner(self, failed):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory); ram = base / "ram"; ram.mkdir()
            observer = types.SimpleNamespace(returncode=None)
            def send(sig): observer.returncode = 0
            observer.poll = lambda: observer.returncode
            observer.send_signal = send
            observer.wait = lambda timeout: observer.returncode
            def spawn(command, **kwargs):
                self.assertTrue(kwargs['start_new_session'])
                kwargs['stdout'].write('Passive observer ready\n'); kwargs['stdout'].flush()
                Path(command[2]).write_text('{"kind":"stop"}\n')
                return observer
            class Session:
                def __init__(self, *args): self.processes=[]; self.process_log_paths={}
                def start_process(self, name, command):
                    return name, command
                def stop_stack(self):
                    self.stopped_processes = list(self.processes)
            fake = types.SimpleNamespace(MappingSession=Session)
            def fail():
                node = fake.MappingSession()
                self.assertEqual(node.processes, [("observer", observer)])
                self.assertEqual(node.turn_speed, .12)
                self.assertEqual(node.speed, .25)
                self.assertEqual(fake.LOCAL_NODES, str(ram / "sources"))
                self.assertEqual(node.start_process('lidar', 'unchanged'),
                                 ('lidar', runner.lidar_input_command(
                                     'env JETBOT_LIDAR_STAMP_MODEL=publish '
                                     'env JETBOT_LIDAR_RESAMPLING=legacy '
                                     'env JETBOT_LIDAR_READER=blocking unchanged',
                                     0,ram/'lidar_input.jsonl')))
                self.assertEqual(node.start_process('rf2o', 'ros2 run example node'),
                    ('rf2o', 'ros2 run example node --ros-args --log-level warn'))
                node.stop_stack()
                self.assertEqual(node.stopped_processes, [])
                self.assertIsNone(observer.returncode)
                if failed:
                    raise RuntimeError('simulated process failure')
                raise SystemExit(0)
            fake.main = fail
            import os
            old_path = list(sys.path)
            try:
                with mock.patch.object(runner.Path, 'home', return_value=base), \
                     mock.patch.object(runner.shutil, 'disk_usage', return_value=types.SimpleNamespace(free=10**9)), \
                     mock.patch.object(runner.tempfile, 'mkdtemp', return_value=str(ram)), \
                     mock.patch.object(runner.subprocess, 'Popen', side_effect=spawn), \
                     mock.patch.object(runner.subprocess, 'check_output', return_value='testcommit\n'), \
                     mock.patch.object(runner.subprocess, 'check_call'), \
                     mock.patch.object(runner, 'summarize', return_value={'passed':False}), \
                     mock.patch.dict(sys.modules, {'mapping_session':fake}), \
                     mock.patch.dict(os.environ, {}, clear=False), \
                     mock.patch.object(sys, 'argv', ['trial', 'test_failure',
                         '--rf2o-log-level', 'warn', '--turn-speed', '.12']):
                    self.assertEqual(runner.main(), 1 if failed else 0)
            finally:
                sys.path[:] = old_path
            self.assertEqual(observer.returncode, 0)
            target = base / 'autochair_ros2_ws/experiments/test_failure_bundle.tar.gz'
            self.assertTrue(target.exists())
            manifest = json.loads((ram / 'trial_manifest.json').read_text())
            self.assertEqual(manifest['status'], 'failed' if failed else 'complete')
            self.assertEqual(manifest['rf2o_log_level'], 'warn')
            self.assertEqual(manifest['lidar_input_scans'],0)
            self.assertEqual(manifest['lidar_resampling'],'legacy')
            self.assertFalse(manifest['deskew_scans'])
            self.assertEqual(manifest['matcher_profile'],'narrow')
            self.assertEqual(manifest['laser_transform'], {
                'x_m': 0.0, 'y_m': 0.0, 'z_m': 0.1778,
                'yaw_rad': runner.math.pi})
            self.assertEqual(manifest['initial_turn_speed'],.12)
            self.assertEqual(manifest['initial_drive_speed'],.25)
            self.assertEqual(manifest['protocol'],'generic')
            self.assertIsNone(manifest['measured_wall'])
            self.assertTrue(manifest['raw_rf2o_comparison_enabled'])
            self.assertFalse(manifest['motion_stale_recovery_enabled'])
            self.assertGreater(manifest['observer_saved_bytes'],0)
            self.assertTrue(manifest['rf2o_command'].endswith('--log-level warn'))
            self.assertEqual(manifest['rf2o_log_scope'], 'process_default')
            if failed:
                self.assertIn('simulated process failure', manifest['error'])

    def test_python36_syntax(self):
        for path in [ROOT / 'run_hallway_trial.py', ROOT / 'local_nodes/motion_freshness.py',
                     ROOT / 'local_nodes/mapping_session.py', ROOT / 'local_nodes/observe_imu_timing.py',
                     ROOT / 'local_nodes/replay_recorder.py',
                     ROOT / 'local_nodes/scan_deskew_relay_core.py',
                     ROOT / 'local_nodes/scan_deskew_relay.py',
                     ROOT / 'analysis/analyze_map_navigation.py',
                     ROOT / 'analysis/analyze_stop_scan_protocol.py']:
            source = path.read_text(encoding='utf8')
            if sys.version_info >= (3, 8):
                ast.parse(source, feature_version=(3, 6))
            else:
                # Running this test on Python 3.6 is itself the syntax check;
                # feature_version was added to ast.parse in later Python.
                compile(source, str(path), 'exec')

    def test_percentile_pass_does_not_hide_runtime_gap_from_transport_check(self):
        import csv
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); session = root / 'sessions/run'; session.mkdir(parents=True)
            result = {'run_status':'complete', 'configuration':{'odom_mode':'imu_yaw'},
                'checkpoints':[{'label':'start','time_unix':1}, {'label':'final','time_unix':30}]}
            runner.write_json(session / 'results.json', result)
            rows = [{'kind':'start','quiet_memory':True,'include_odom':True}]
            trajectory=[]
            for i in range(150):
                stamp=7+i*.1; receipt=stamp+.08
                for kind,topic in [('imu','/imu/data_raw'),('scan','/scan'),
                                   ('odom','/odom_rf2o_raw'),('odom','/odom_rf2o')]:
                    rows.append({'kind':kind,'topic':topic,'stamp_ns':round(stamp*1e9),
                                 'unix_s':receipt, 'ros_age_s':.08,
                                 'receipt_gap_s':.1,'stamp_gap_s':.1})
                trajectory.append({'time_unix':receipt+.02,'rf2o_stamp_s':stamp,'rf2o_age_s':.1})
            with (session / 'trajectory.csv').open('w',newline='') as stream:
                writer=csv.DictWriter(stream,fieldnames=list(trajectory[0]));writer.writeheader();writer.writerows(trajectory)
            capture=root / 'observer.jsonl'
            capture.write_text('\n'.join(json.dumps(r) for r in rows))
            report=runner.summarize(root,ROOT / 'analysis/check_session_timing.py')
            self.assertTrue(report['transport_ready_for_supervised_turns'])
            # A single old result has little effect on the p95 recorder statistic.
            late=next(r for r in rows if r.get('topic')=='/odom_rf2o_raw')
            late['receipt_gap_s']=.8;late['ros_age_s']=.8
            capture.write_text('\n'.join(json.dumps(r) for r in rows))
            report=runner.summarize(root,ROOT / 'analysis/check_session_timing.py')
            self.assertTrue(report['passed'])
            self.assertFalse(report['transport_ready_for_supervised_turns'])

    def test_wall_timing_report_does_not_require_disabled_rf2o_comparator(self):
        import csv
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            session = root / 'sessions/run'
            session.mkdir(parents=True)
            result = {
                'run_status': 'complete',
                'configuration': {
                    'odom_mode': 'wheel_imu_yaw',
                    'raw_rf2o_comparison_enabled': False,
                },
                'checkpoints': [
                    {'label': 'start', 'time_unix': 1},
                    {'label': 'final', 'time_unix': 30},
                ],
            }
            runner.write_json(session / 'results.json', result)
            rows = [{'kind': 'start', 'quiet_memory': True,
                     'include_odom': True}]
            trajectory = []
            for index in range(150):
                stamp = 7 + index * .1
                receipt = stamp + .08
                for kind, topic in [
                        ('imu', '/imu/data_raw'), ('scan', '/scan'),
                        ('odom', '/odom_wheel_raw'),
                        ('odom', '/odom_rf2o')]:
                    rows.append({
                        'kind': kind, 'topic': topic,
                        'stamp_ns': round(stamp * 1e9),
                        'unix_s': receipt, 'ros_age_s': .08,
                        'receipt_gap_s': .1, 'stamp_gap_s': .1,
                    })
                trajectory.append({
                    'time_unix': receipt + .02,
                    'rf2o_stamp_s': stamp,
                    'rf2o_age_s': .1,
                })
            with (session / 'trajectory.csv').open('w', newline='') as stream:
                writer = csv.DictWriter(
                    stream, fieldnames=list(trajectory[0]))
                writer.writeheader()
                writer.writerows(trajectory)
            (root / 'observer.jsonl').write_text(
                '\n'.join(json.dumps(row) for row in rows))

            report = runner.summarize(
                root, ROOT / 'analysis/check_session_timing.py')

            self.assertEqual(
                report['streams']['/odom_rf2o_raw']['active_count'], 0)
            self.assertTrue(report['transport_ready_for_supervised_turns'])
