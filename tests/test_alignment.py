import unittest
from unittest import mock

import alignment
from toollock import ToolLock


class CommandError(RuntimeError):
    pass


class FakeGcmd:
    def __init__(self, params):
        self.params = {key.upper(): value for key, value in params.items()}

    def get(self, name, default=None):
        return self.params.get(name.upper(), default)

    def get_int(self, name, default=None, minval=None, maxval=None):
        value = self.get(name, default)
        if value is None:
            return value
        value = int(value)
        if minval is not None and value < minval:
            raise self.error(f'{name} below minimum')
        return value

    def get_float(self, name, default=None, minval=None, maxval=None):
        value = self.get(name, default)
        if value is None:
            return value
        value = float(value)
        if minval is not None and value < minval:
            raise self.error(f'{name} below minimum')
        return value

    def error(self, message):
        return CommandError(message)


class FakeGcode:
    def __init__(self):
        self.messages = []
        self.scripts = []

    def respond_info(self, message):
        self.messages.append(message)

    def run_script_from_command(self, script):
        self.scripts.append(script)

    def error(self, message):
        return CommandError(message)


class FakeTool:
    def __init__(self, offsets=(0.0, 0.0, 0.0)):
        self.config_offset = list(offsets)


class FakeKinematics:
    def get_status(self, eventtime):
        return {'homed_axes': 'xyz'}


class FakeToolhead:
    def get_kinematics(self):
        return FakeKinematics()


class NullContext:
    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False


class FakeKtcclog:
    def info(self, message):
        pass

    def disable_save(self):
        return NullContext()


class FakePrinter:
    def __init__(self, objects):
        self.objects = objects
        self.shutdowns = []

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def get_reactor(self):
        return mock.Mock(monotonic=lambda: 0.0)

    def invoke_shutdown(self, message):
        self.shutdowns.append(message)


class FakeLog:
    def info(self, message):
        pass


def make_toollock():
    toollock = ToolLock.__new__(ToolLock)
    toollock.log = FakeLog()
    toollock.tool_current = str(ToolLock.TOOL_UNLOCKED)
    toollock.changer_mode = ToolLock.CHANGER_IDLE
    toollock._changer_depth = 0
    toollock._changer_previous_mode = ToolLock.CHANGER_IDLE
    toollock._changer_operation = None
    toollock._changer_risk_started = False
    toollock._changer_failed = False
    toollock._changer_failure = None
    return toollock


def make_alignment(*, z_readings=None, xy_readings=None, probe_failure=False):
    gcode = FakeGcode()
    toollock = make_toollock()
    printer = FakePrinter({
        'tool 0': FakeTool(),
        'toolhead': FakeToolhead(),
        'ktcclog': FakeKtcclog(),
        'toollock': toollock,
    })
    toollock.printer = printer
    instance = alignment.Alignment.__new__(alignment.Alignment)
    instance.printer = printer
    instance.gcode = gcode
    instance.probes = object()
    instance.steppers = {}

    class FakeHelper:
        calls = mock.Mock()

        def __init__(self, tool_id, probe_point, probes, helper_printer):
            self.tool_id = tool_id
            self.probe_point = probe_point

        def prepare(self):
            self.calls.prepare(self.tool_id)

        def probe_z(self, n_samples):
            self.calls.probe_z(n_samples)
            if probe_failure:
                raise RuntimeError('probe failed')
            if z_readings is not None:
                return z_readings
            return [1.0] * n_samples

        def probe_xy(self, z_offset, n_samples):
            self.calls.probe_xy(z_offset, n_samples)
            if xy_readings is not None:
                return xy_readings
            x, y = self.probe_point
            return {
                'left': [x - 0.5] * n_samples,
                'front': [y - 1.25] * n_samples,
                'right': [x + 1.5] * n_samples,
                'back': [y + 0.75] * n_samples,
            }

        def finish(self):
            self.calls.finish(self.tool_id)

    return instance, gcode, toollock, FakeHelper


class AlignmentTransactionTests(unittest.TestCase):
    def test_default_samples_share_one_setup_and_current_cycle_per_tool(self):
        instance, gcode, toollock, helper = make_alignment()
        instance.printer.objects['tool 1'] = FakeTool()
        instance.steppers = {'stepper_x': mock.Mock(get_status=lambda: {'run_current': 1.0})}
        gcmd = FakeGcmd({'TOOLS': '0,1', 'PROBE_POINT': '10,20', 'SAVE': '1'})

        with mock.patch.object(alignment, 'AlignemntHelper', helper), \
             mock.patch.object(gcode, 'run_script_from_command',
                               wraps=gcode.run_script_from_command) as run_script:
            helper.calls.attach_mock(run_script, 'run_script')
            instance.cmd_KTCC_ALIGN_TOOLS(gcmd)

        expected_calls = []
        for tool_id in (0, 1):
            expected_calls.extend([
                mock.call.prepare(tool_id),
                mock.call.run_script('SET_TMC_CURRENT STEPPER=stepper_x CURRENT=0.85\nG4 P600\n'),
                mock.call.probe_z(3),
                mock.call.probe_xy(1.0, 3),
                mock.call.run_script('SET_TMC_CURRENT STEPPER=stepper_x CURRENT=1.0\nG4 P600\n'),
                mock.call.finish(tool_id),
                mock.call.run_script(f'SET_TOOL_OFFSET TOOL={tool_id} X=0.5000 Y=-0.2500 Z=1.0000'),
                mock.call.run_script(f'KTCC_SAVE_TOOL_OFFSET TOOL={tool_id}'),
            ])
        self.assertEqual(expected_calls, helper.calls.mock_calls)
        self.assertEqual(ToolLock.CHANGER_IDLE, toollock.changer_mode)

    def test_validation_failure_is_before_transaction(self):
        instance, _, toollock, helper = make_alignment()
        gcmd = FakeGcmd({'TOOLS': '1', 'PROBE_POINT': '0,0'})
        with mock.patch.object(alignment, 'AlignemntHelper', helper):
            with self.assertRaisesRegex(CommandError, 'No tool with id 1'):
                instance.cmd_KTCC_ALIGN_TOOLS(gcmd)
        self.assertEqual(ToolLock.CHANGER_IDLE, toollock.changer_mode)
        self.assertEqual(0, toollock._changer_depth)

    def test_nonfinite_inputs_fail_before_starting_motion(self):
        for params in ({'PROBE_POINT': 'nan,0'}, {'PROBE_POINT': '0,inf'},
                       {'TOLERANCE': 'nan'}, {'TOLERANCE': 'inf'}):
            with self.subTest(params=params):
                instance, gcode, toollock, helper = make_alignment()
                gcmd = FakeGcmd({'TOOLS': '0', 'PROBE_POINT': '0,0', **params})
                with mock.patch.object(alignment, 'AlignemntHelper', helper):
                    with self.assertRaises(CommandError):
                        instance.cmd_KTCC_ALIGN_TOOLS(gcmd)
                self.assertEqual([], helper.calls.mock_calls)
                self.assertEqual([], gcode.scripts)
                self.assertEqual(ToolLock.CHANGER_IDLE, toollock.changer_mode)
                self.assertEqual([], toollock.printer.shutdowns)

    def test_motion_failure_after_risk_shuts_down_klippy(self):
        instance, _, toollock, helper = make_alignment(probe_failure=True)
        gcmd = FakeGcmd({'TOOLS': '0', 'PROBE_POINT': '0,0', 'SAMPLES': '1'})
        with mock.patch.object(alignment, 'AlignemntHelper', helper):
            with self.assertRaisesRegex(RuntimeError, 'probe failed'):
                instance.cmd_KTCC_ALIGN_TOOLS(gcmd)
        self.assertEqual(ToolLock.CHANGER_CHANGING, toollock.changer_mode)
        self.assertEqual(1, len(toollock.printer.shutdowns))
        self.assertEqual(0, toollock._changer_depth)

    def test_noisy_z_skips_xy_on_each_retry_and_shuts_down_after_exhaustion(self):
        instance, gcode, toollock, helper = make_alignment(z_readings=[1.0, 1.0, 1.04])
        gcmd = FakeGcmd({
            'TOOLS': '0',
            'PROBE_POINT': '0,0',
            'SAMPLES': '1',
            'RETRIES': '2',
        })
        with mock.patch.object(alignment, 'AlignemntHelper', helper):
            with self.assertRaisesRegex(CommandError, 'tool 0: alignment failed'):
                instance.cmd_KTCC_ALIGN_TOOLS(gcmd)
        self.assertEqual(helper.calls.mock_calls, [
            mock.call.prepare(0), mock.call.probe_z(3), mock.call.finish(0),
        ] * 2)
        self.assertEqual([], gcode.scripts)
        self.assertEqual(ToolLock.CHANGER_CHANGING, toollock.changer_mode)
        self.assertEqual(1, len(toollock.printer.shutdowns))
        self.assertEqual(0, toollock._changer_depth)

    def test_opposing_face_errors_cannot_cancel_in_tolerance_check(self):
        instance, gcode, toollock, helper = make_alignment(xy_readings={
            'left': [9.0, 9.0, 9.04],
            'front': [19.0, 19.0, 19.0],
            'right': [11.0, 11.0, 10.96],
            'back': [21.0, 21.0, 21.0],
        })
        gcmd = FakeGcmd({'TOOLS': '0', 'PROBE_POINT': '10,20', 'RETRIES': '1', 'SAVE': '1'})
        with mock.patch.object(alignment, 'AlignemntHelper', helper):
            with self.assertRaisesRegex(CommandError, r'left=0\.040000.*right=0\.040000'):
                instance.cmd_KTCC_ALIGN_TOOLS(gcmd)
        self.assertEqual([], gcode.scripts)
        self.assertEqual(1, len(toollock.printer.shutdowns))


class AlignmentMotionTests(unittest.TestCase):
    def test_batched_probing_preserves_path_and_discards_fast_readings(self):
        motion = mock.Mock()
        motion.toolhead.get_position.return_value = [10.0, 20.0, 10.0, 42.0]
        motion.homing.probing_move.side_effect = (
            [[10.0, 20.0, 4.875, 42.0]] + [[10.0, 20.0, 5.0, 42.0]] * 3
            + [[9.125, 20.0, 4.0, 42.0]] + [[9.0, 20.0, 4.0, 42.0]] * 3
            + [[10.0, 19.125, 4.0, 42.0]] + [[10.0, 19.0, 4.0, 42.0]] * 3
            + [[10.875, 20.0, 4.0, 42.0]] + [[11.0, 20.0, 4.0, 42.0]] * 3
            + [[10.0, 20.875, 4.0, 42.0]] + [[10.0, 21.0, 4.0, 42.0]] * 3
        )
        tool = FakeTool(offsets=(1.0, -2.0, 5.0))
        tool.offset = tool.config_offset
        printer = FakePrinter({
            'tool 0': tool,
            'gcode': FakeGcode(),
            'toolhead': motion.toolhead,
            'homing': motion.homing,
        })
        probes = alignment.Probes(object(), object(), object())
        helper = alignment.AlignemntHelper(0, (9.0, 22.0), probes, printer)
        self.assertEqual([5.0] * 3, helper.probe_z(3))
        motions_before_xy = list(motion.mock_calls)
        self.assertEqual(motions_before_xy[-2:], [
            mock.call.toolhead.manual_move([None, None, 6.0], alignment.FAST_MOVE_SPEED_Z),
            mock.call.toolhead.wait_moves(),
        ])

        self.assertEqual(helper.probe_xy(5.0, 3), {
            'left': [9.0] * 3, 'front': [19.0] * 3,
            'right': [11.0] * 3, 'back': [21.0] * 3,
        })

        xy_target = [10.0, 20.0, 4.0, 42.0]
        approaches = [
            (probes.z, [10.0, 20.0, -6.0, 42.0]),
            (probes.x, xy_target), (probes.y, xy_target),
            (probes.x, xy_target), (probes.y, xy_target),
        ]
        expected_probes = []
        for probe, target in approaches:
            expected_probes.append(mock.call(probe, target, alignment.FAST_PROBE_SPEED))
            expected_probes.extend([mock.call(probe, target, alignment.PROBE_SPEED)] * 3)
        self.assertEqual(expected_probes, motion.homing.probing_move.call_args_list)
        xy_motion = motion.mock_calls[len(motions_before_xy):]
        probe_indices = [index for index, call in enumerate(xy_motion)
                         if call[0] == 'homing.probing_move']
        self.assertEqual(16, len(probe_indices))
        for index in probe_indices:
            self.assertEqual([
                mock.call.toolhead.wait_moves(),
                mock.call.toolhead.dwell(1.0),
            ], xy_motion[index - 2:index])
        self.assertEqual([
            [10.0, 20.0], [None, None, 5.375], *[[None, None, 5.5]] * 2, [None, None, 6.0],
            [0.0, 20.0], [None, None, 4.0], [8.625, None], *[[8.5, None]] * 2,
            [0.0, 20.0], [0.0, 10.0], [10.0, 10.0], [None, 18.625], *[[None, 18.5]] * 2,
            [10.0, 10.0], [20.0, 10.0], [20.0, 20.0], [11.375, None], *[[11.5, None]] * 2,
            [20.0, 20.0], [20.0, 30.0], [10.0, 30.0], [None, 21.375], *[[None, 21.5]] * 3,
        ], [call.args[0] for call in motion.toolhead.manual_move.call_args_list])


if __name__ == '__main__':
    unittest.main()
