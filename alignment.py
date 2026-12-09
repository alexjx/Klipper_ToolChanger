import logging
import math
import re

from contextlib import contextmanager
from collections import namedtuple
from statistics import fmean

DEFAULT_X_OFFSET = 0.0
DEFAULT_Y_OFFSET = -39.0
DEFAULT_Z_OFFSET = 10.0

PROBE_SPEED = 0.1
FAST_PROBE_SPEED = 3.0

FAST_MOVE_SPEED_XY = 300.0
FAST_MOVE_SPEED_Z = 10.0

PROBE_BACKOFF = 0.5
MIN_Z_SAMPLES = 3
XY_PROBE_DEPTH = 1.0
XY_PROBE_CLEARANCE = 1.0
XY_PROBE_OFFSET = 10.0
# Klipper can report a probe trigger without movement if probing starts
# immediately after an XY approach or backoff.
XY_PROBE_DWELL = 1.0

Probes = namedtuple('Probes', ['x', 'y', 'z'])

class AlignemntHelper:
    def __init__(self, tool_id: int, probe_point: tuple[float, float], probes: Probes, printer) -> None:
        self.printer = printer
        self.tool_id = tool_id
        self.tool = self.printer.lookup_object(f'tool {tool_id}', None)
        if self.tool is None:
            raise Exception(f'No tool with id {tool_id} found')
        self.toollock = self.printer.lookup_object(f'toollock')
        self.probe_point = probe_point
        self.probes = probes
        self.gcode = self.printer.lookup_object('gcode')
        self.phoming = self.printer.lookup_object('homing')
        self.toolhead = self.printer.lookup_object('toolhead')
        self.reactor = self.printer.get_reactor()

        # set default offsets
        default_offsets = [float(e) for e in self.tool.config_offset]
        self._default_x_offset = default_offsets[0]
        self._default_y_offset = default_offsets[1]
        self._default_z_offset = default_offsets[2]

    def tranform_to_machine_position(self, user_pos):
        return [p + o for p, o in zip(user_pos, self.tool.offset)]

    def prepare(self):
        self.gcode.respond_info(f'preparing alignment for tool {self.tool_id}: X={self._default_x_offset:.6f} Y={self._default_y_offset:.6f} Z={self._default_z_offset:.6f}')
        self.toollock.saved_position = None # remove saved position
        self.gcode.run_script_from_command(
            'SAVE_GCODE_STATE NAME=alignment_state\n'
            'KTCC_TOOL_DROPOFF_ALL\n'
            'SAVE_POSITION\n' # remove saved position
            'BED_MESH_CLEAR\n'
            'G90\n'
            'G28 Z\n'
            f'SET_TOOL_OFFSET TOOL={self.tool_id} X={self._default_x_offset:.6f} Y={self._default_y_offset:.6f} Z={self._default_z_offset:.6f}\n'
            f'KTCC_T{self.tool_id}\n'
            f'G0 X{self.probe_point[0]} Y{self.probe_point[1]} F12000\n'
            'M400\n'
        )

    def finish(self):
        self.gcode.run_script_from_command(
            'KTCC_TOOL_DROPOFF_ALL\n'
        )

    def move_in_user_pos(self, pos, speed, wait=True):
        transformed_pos = self.tranform_to_machine_position(pos)
        self.toolhead.manual_move(transformed_pos, speed)
        if wait:
            self.toolhead.wait_moves()

    def probe_xy(self, z_offset, n_samples):
        probe_x, probe_y = self.tranform_to_machine_position(self.probe_point)
        probe_z = z_offset - XY_PROBE_DEPTH
        probe_center = [probe_x, probe_y, probe_z, self.toolhead.get_position()[3]]

        left = [probe_x - XY_PROBE_OFFSET, probe_y]
        front = [probe_x, probe_y - XY_PROBE_OFFSET]
        right = [probe_x + XY_PROBE_OFFSET, probe_y]
        back = [probe_x, probe_y + XY_PROBE_OFFSET]

        # Enter the perimeter above the probe, then stay at probing depth.
        # Between faces, retreat along the approach and go around the corner.
        self.toolhead.manual_move(left, FAST_MOVE_SPEED_XY)
        self.toolhead.manual_move([None, None, probe_z], FAST_MOVE_SPEED_Z)
        faces = (
            ('left', self.probes.x, 0, -PROBE_BACKOFF, ()),
            ('front', self.probes.y, 1, -PROBE_BACKOFF,
             (left, [left[0], front[1]], front)),
            ('right', self.probes.x, 0, PROBE_BACKOFF,
             (front, [right[0], front[1]], right)),
            ('back', self.probes.y, 1, PROBE_BACKOFF,
             (right, [right[0], back[1]], back)),
        )
        results = {}
        for face, probe, axis, backoff, approach in faces:
            for waypoint in approach:
                self.toolhead.manual_move(waypoint, FAST_MOVE_SPEED_XY)
            self.toolhead.wait_moves()
            self.toolhead.dwell(XY_PROBE_DWELL)
            trigger = self.phoming.probing_move(probe, probe_center, FAST_PROBE_SPEED)

            samples = []
            for sample in range(1, n_samples + 1):
                retract = [None, None]
                retract[axis] = trigger[axis] + backoff
                self.toolhead.manual_move(retract, FAST_MOVE_SPEED_XY)
                self.toolhead.wait_moves()
                self.toolhead.dwell(XY_PROBE_DWELL)
                trigger = self.phoming.probing_move(probe, probe_center, PROBE_SPEED)
                samples.append(trigger[axis])
                self.gcode.respond_info(
                    f'tool {self.tool_id}: {face} sample {sample}/{n_samples} '
                    f'triggered at {trigger[axis]:.4f}')
            results[face] = samples

        # Release the final contact before restoring current and docking.
        self.toolhead.manual_move(
            [None, results['back'][-1] + PROBE_BACKOFF], FAST_MOVE_SPEED_XY)
        self.toolhead.wait_moves()
        return results

    def probe_z(self, n_samples):
        # toolhead position is the machine position in RRF
        probe_tgt = self.tranform_to_machine_position([self.probe_point[0], self.probe_point[1], -DEFAULT_Z_OFFSET - 1.0])
        logging.info(f'tool {self.tool_id}: probing z from location {probe_tgt}')

        pos = self.toolhead.get_position()
        probe_tgt.append(pos[3]) # probing_move requires 4th axis

        def lift_to(z):
            self.toolhead.manual_move([None, None, z], FAST_MOVE_SPEED_Z)
            self.toolhead.wait_moves()

        # move to probe point fast
        self.toolhead.manual_move([probe_tgt[0], probe_tgt[1]], FAST_MOVE_SPEED_XY)

        # establish z axis position
        self.gcode.respond_info(f'tool {self.tool_id}: establishing z axis position')
        trigger = self.phoming.probing_move(self.probes.z, probe_tgt, FAST_PROBE_SPEED)
        lift_to(trigger[2] + PROBE_BACKOFF)

        samples = []
        for sample in range(1, n_samples + 1):
            trigger = self.phoming.probing_move(self.probes.z, probe_tgt, PROBE_SPEED)
            samples.append(trigger[2])
            self.gcode.respond_info(
                f'tool {self.tool_id}: Z sample {sample}/{n_samples} '
                f'triggered at {trigger[2]:.4f}')
            if sample < n_samples:
                lift_to(trigger[2] + PROBE_BACKOFF)
        # The next move may travel laterally to the first XY face or to the dock.
        lift_to(max(samples) + XY_PROBE_CLEARANCE)
        return samples

class Alignment:
    TMC_STEPPERS = re.compile(r'tmc[0-9]+ (stepper_[xyz](?:\d+)?)$')

    def __init__(self, config):
        self.config = config
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')

        # steppers
        self.steppers = {}
        for name, obj in self.printer.lookup_objects():
            match = self.TMC_STEPPERS.match(name)
            if match:
                self.steppers[match.group(1)] = obj

        # Create an "endstop" object to handle the probe pin
        ppins = self.printer.lookup_object('pins')
        pin = config.get('pin')
        logging.info(f'alignment: using pin {pin}')
        pin_params = ppins.lookup_pin(pin, can_invert=True, can_pullup=True)
        mcu = pin_params['chip']

        mcu_endstop_x = mcu.setup_pin('endstop', pin_params)
        mcu_endstop_y = mcu.setup_pin('endstop', pin_params)
        mcu_endstop_z = mcu.setup_pin('endstop', pin_params)

        query_endstops = self.printer.load_object(config, 'query_endstops')
        query_endstops.register_endstop(mcu_endstop_x, 'alignment_probe_x')
        query_endstops.register_endstop(mcu_endstop_y, 'alignment_probe_y')
        query_endstops.register_endstop(mcu_endstop_z, 'alignment_probe_z')

        self.probes = Probes(mcu_endstop_x, mcu_endstop_y, mcu_endstop_z)

        self.printer.register_event_handler('klippy:mcu_identify',
                                            self._handle_mcu_identify)

        self.gcode.register_command(
            'KTCC_ALIGN_TOOLS',
            self.cmd_KTCC_ALIGN_TOOLS,
            False,
            self.cmd_KTCC_ALIGN_TOOLS_help,
        )

    def _handle_mcu_identify(self):
        # since we are doing alignment, we will register all 3 axes
        kin = self.printer.lookup_object('toolhead').get_kinematics()
        for stepper in kin.get_steppers():
            if stepper.is_active_axis('x'):
                self.probes.x.add_stepper(stepper)
            if stepper.is_active_axis('y'):
                self.probes.y.add_stepper(stepper)
            if stepper.is_active_axis('z'):
                self.probes.z.add_stepper(stepper)

    @contextmanager
    def lower_stepper_current(self):
        # lower stepper current
        run_current = {}
        try:
            for stepper_name, stepper in self.steppers.items():
                self.gcode.respond_info(
                    f'lowering stepper current for {stepper_name}')
                current = stepper.get_status()['run_current']
                run_current[stepper_name] = current
                self.gcode.run_script_from_command(
                    f'SET_TMC_CURRENT STEPPER={stepper_name} '
                    f'CURRENT={current * 0.85:.2f}\n'
                    'G4 P600\n'
                )

            yield
        finally:
            # Restore every stepper that was successfully lowered.
            for stepper_name, current in run_current.items():
                self.gcode.respond_info(
                    f'restoring stepper current for {stepper_name}')
                self.gcode.run_script_from_command(
                    f'SET_TMC_CURRENT STEPPER={stepper_name} '
                    f'CURRENT={current}\n'
                    'G4 P600\n'
                )

    cmd_KTCC_ALIGN_TOOLS_help = "Align tool offsets using the alignment probe"
    def cmd_KTCC_ALIGN_TOOLS(self, gcmd):
        tools_to_probe_str = gcmd.get('TOOLS', None)
        if tools_to_probe_str is not None:
            tools_to_probe = [int(t) for t in tools_to_probe_str.split(',')]
        else:
            tools_to_probe = []
            for i in range(99):
                if self.printer.lookup_object(f'tool {i}', None) is not None:
                    tools_to_probe.append(i)
        n_samples = gcmd.get_int('SAMPLES', 3, minval=1)
        n_retries = gcmd.get_int('RETRIES', 3, minval=1)
        probe_point_str = gcmd.get('PROBE_POINT', None)
        if probe_point_str is None:
            raise gcmd.error("missing probe point")
        try:
            probe_point = tuple(float(p) for p in probe_point_str.split(','))
        except ValueError:
            raise gcmd.error("invalid probe point")
        if len(probe_point) != 2 or not all(map(math.isfinite, probe_point)):
            raise gcmd.error("invalid probe point")
        tolerance = gcmd.get_float('TOLERANCE', 0.02, minval=0.0)
        if not math.isfinite(tolerance):
            raise gcmd.error("TOLERANCE must be finite")
        save_it = gcmd.get_int('SAVE', 0)

        # check if we have homed all axes
        toolhead = self.printer.lookup_object('toolhead')
        curtime = self.printer.get_reactor().monotonic()
        kin = toolhead.get_kinematics()
        if kin.get_status(curtime)['homed_axes'] != 'xyz':
            raise self.gcode.error("all axes must be homed before align")

        # Resolve and validate every requested tool before entering the
        # mechanical transaction.  A malformed tool configuration is a
        # command validation failure, not an indication that the printer's
        # physical state became uncertain.
        for tool_id in tools_to_probe:
            tool = self.printer.lookup_object(f'tool {tool_id}', None)
            if tool is None:
                raise gcmd.error(f'No tool with id {tool_id} found')
            try:
                offsets = [float(value) for value in tool.config_offset]
            except (AttributeError, TypeError, ValueError, OverflowError):
                raise gcmd.error(
                    f'tool {tool_id} has invalid alignment config offsets')
            if len(offsets) < 3 or not all(math.isfinite(value)
                                           for value in offsets[:3]):
                raise gcmd.error(
                    f'tool {tool_id} has invalid alignment config offsets')

        self.gcode.respond_info(f'aligning tools {tools_to_probe} at probe point {probe_point} with {n_samples} samples and {n_retries} retries')

        ktcclog = self.printer.lookup_object('ktcclog')

        # Keep one visible transaction across every tool, retry, and sample;
        # nested ToolChanger operations must not publish intermediate IDLE.
        toollock = self.printer.lookup_object('toollock')
        with toollock.changer_operation("alignment"):
            toollock.mark_changer_risk()
            for tool_id in tools_to_probe:
                for t in range(n_retries):
                    ktcclog.info(f'aligning tool {tool_id} for {t+1}/{n_retries}')
                    helper = AlignemntHelper(
                        tool_id, probe_point, self.probes, self.printer)
                    helper.prepare()
                    xy_samples = {}
                    # Suspend statistics saves while probing to avoid timing interference.
                    with self.lower_stepper_current(), ktcclog.disable_save():
                        z_samples = helper.probe_z(max(n_samples, MIN_Z_SAMPLES))
                        z_avg = fmean(z_samples)
                        spreads = {'Z': max(z_samples) - min(z_samples)}
                        if spreads['Z'] <= tolerance:
                            xy_samples = helper.probe_xy(z_avg, n_samples)
                    helper.finish()

                    spreads.update({
                        face: max(samples) - min(samples)
                        for face, samples in xy_samples.items()
                    })
                    spread_report = ', '.join(
                        f'{face}={spread:.6f}' for face, spread in spreads.items())
                    self.gcode.respond_info(
                        f'tool {tool_id}: probe spread in mm ({spread_report})')
                    if any(spread > tolerance for spread in spreads.values()):
                        if t + 1 < n_retries:
                            self.gcode.respond_info(
                                f'tool {tool_id}: probe spread exceeded tolerance, retrying')
                        continue

                    # Convert the machine-coordinate center to a tool offset.
                    x_avg = fmean((fmean(xy_samples['left']),
                                   fmean(xy_samples['right']))) - probe_point[0]
                    y_avg = fmean((fmean(xy_samples['front']),
                                   fmean(xy_samples['back']))) - probe_point[1]
                    self.gcode.respond_info(
                        f'tool {tool_id}: alignment successful '
                        f'X={x_avg:.4f} Y={y_avg:.4f} Z={z_avg:.4f}')
                    self.gcode.run_script_from_command(
                        f'SET_TOOL_OFFSET TOOL={tool_id} '
                        f'X={x_avg:.4f} Y={y_avg:.4f} Z={z_avg:.4f}')
                    if save_it:
                        self.gcode.run_script_from_command(f'KTCC_SAVE_TOOL_OFFSET TOOL={tool_id}')
                    break
                else:
                    raise gcmd.error(
                        f'tool {tool_id}: alignment failed, probe spread exceeded '
                        f'{tolerance:.6f} mm ({spread_report})')


def load_config(config):
    return Alignment(config)
