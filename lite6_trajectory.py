"""Record a fixed Lite 6 pick-and-place execution as timestamped CSV data."""
import argparse
import csv
from datetime import datetime
from pathlib import Path
import threading
import time
import uuid

PICK = (129.7, 288.7, 17.0, 174.8, -0.4, 22.1)
ABOVE_PICK = (129.7, 288.7, 109.1, 174.8, -0.4, 22.1)
PLACE = (-131.1, 235.5, 12.1, 175.1, -1.2, 72.7)
ABOVE_PLACE = (-131.1, 235.5, 76.7, 175.1, -1.2, 72.7)
SAMPLE_PERIOD = 0.1
FIELDS = ['run_id', 'timestamp_local', 'elapsed_s', 'event_type', 'phase',
          'gripper_command', 'x_mm', 'y_mm', 'z_mm', 'roll_deg', 'pitch_deg',
          'yaw_deg', *[f'joint{i}_deg' for i in range(1, 7)],
          'robot_state', 'event_detail']


def check(code, operation):
    if code != 0:
        raise RuntimeError(f'{operation}: SDK return code {code}')


def close_to(actual, target, tolerance=2.0):
    return (len(actual) == len(target) == 6
            and all(abs(a-b) <= tolerance for a, b in zip(actual[:3], target[:3]))
            and all(abs((a-b+180) % 360-180) <= tolerance
                    for a, b in zip(actual[3:], target[3:])))


def reported(arm, attribute):
    try:
        values = list(getattr(arm, attribute))
        if len(values) == 6:
            return values
    except Exception:
        pass
    return [''] * 6


class Recorder:
    def __init__(self, directory, arm):
        self.arm = arm
        self.run_id = datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '_' + uuid.uuid4().hex[:8]
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / f'duck_demo_{self.run_id}.csv'
        self.file = self.path.open('x', newline='', encoding='utf-8')
        self.writer = csv.DictWriter(self.file, fieldnames=FIELDS)
        self.writer.writeheader()
        self.file.flush()
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.error = None
        self.phase = 'START'
        self.command = 'unknown'
        self.start = time.monotonic()
        self.thread = None

    def record(self, event='sample', detail='', phase=None, command=None):
        with self.lock:
            if phase is not None:
                self.phase = phase
            if command is not None:
                self.command = command
            p = reported(self.arm, 'position')
            j = reported(self.arm, 'angles')
            try:
                state = self.arm.state
            except Exception:
                state = ''
            values = [self.run_id, datetime.now().astimezone().isoformat(timespec='milliseconds'),
                      round(time.monotonic()-self.start, 4), event, self.phase,
                      self.command, *p, *j, state, detail]
            self.writer.writerow(dict(zip(FIELDS, values)))
            self.file.flush()

    def sample(self):
        while not self.stop.is_set():
            try:
                self.record()
            except Exception as exc:
                self.error = exc
                self.stop.set()
                break
            self.stop.wait(SAMPLE_PERIOD)

    def start_sampling(self):
        self.thread = threading.Thread(target=self.sample, daemon=True)
        self.thread.start()

    def check(self):
        if self.error is not None:
            raise RuntimeError(f'CSV recorder failed: {self.error}')

    def close(self):
        self.stop.set()
        if self.thread is not None:
            self.thread.join()
        self.file.close()


class Experiment:
    def __init__(self, arm, recorder):
        self.arm = arm
        self.log = recorder
        self.motion_authorized = False

    def health(self):
        self.log.check()
        if not self.arm.connected:
            raise RuntimeError('Robot disconnected')
        rc, state = self.arm.get_state()
        check(rc, 'get_state')
        rc, errors = self.arm.get_err_warn_code()
        check(rc, 'get_err_warn_code')
        if state != 2 or any(errors) or self.arm.mode != 0:
            raise RuntimeError(f'Expected standby, position mode, no errors/warnings; state={state}, errors={errors}, mode={self.arm.mode}')

    def pose(self):
        rc, value = self.arm.get_position(is_radian=False)
        check(rc, 'get_position')
        return value

    def move(self, target, label, speed=10):
        self.health()
        self.log.record('phase_start', f'target={target}; speed_mm_s={speed}; acceleration_mm_s2=30', phase=label)
        check(self.arm.set_position(*target, speed=speed, mvacc=30,
                                    is_radian=False, wait=True, timeout=45), label)
        actual = self.pose()
        if not close_to(actual, target):
            raise RuntimeError(f'{label}: unexpected pose {actual}')
        self.log.record('phase_done', f'Waypoint verified: {actual}')
        self.log.check()

    def grip(self, action, label, command):
        self.health()
        self.log.record('phase_start', phase=label)
        check(action(), label)
        self.log.record('gripper_command_ok', command, command=command)
        time.sleep(1.5)
        self.log.check()

    def run(self):
        self.health()
        start = self.pose()
        if not (close_to(start, ABOVE_PICK) or close_to(start, ABOVE_PLACE)):
            raise RuntimeError('Start must match a reviewed elevated waypoint. Reposition manually under lab procedure.')
        self.log.record('run_start', 'Operator confirmed path review and initial setup')
        self.log.start_sampling()
        self.motion_authorized = True
        if not close_to(start, ABOVE_PICK):
            self.move(ABOVE_PICK, 'ABOVE_PICK (start)', 15)
        self.grip(self.arm.open_lite6_gripper, 'Open gripper', 'open')
        self.move(PICK, 'PICK')
        self.grip(self.arm.close_lite6_gripper, 'Close gripper', 'closed')
        self.move(ABOVE_PICK, 'LIFT')
        self.move(ABOVE_PLACE, 'ABOVE_PLACE (transfer)', 15)
        self.move(PLACE, 'PLACE')
        self.grip(self.arm.open_lite6_gripper, 'Release duck', 'open')
        self.move(ABOVE_PLACE, 'ABOVE_PLACE (finish)')
        self.grip(self.arm.stop_lite6_gripper, 'Stop gripper motor', 'stopped')
        self.log.check()
        self.log.record('run_success', 'Commands completed; physical grasp and placement unverified', phase='COMPLETE')
        self.motion_authorized = False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-ip', required=True, help='Controller IP address')
    parser.add_argument('--execute', action='store_true', help='Authorize real motion after local commissioning')
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent / 'demonstrations')
    args = parser.parse_args()
    if not args.execute:
        parser.error('Real motion requires --execute; review README and validate paths first.')
    if input('All routes validated, correct tool/payload, duck positioned, workspace clear, E-stop accessible? Type YES: ').strip() != 'YES':
        print('Cancelled. No connection or motion.')
        return 1
    from xarm.wrapper import XArmAPI
    arm = recorder = experiment = None
    try:
        arm = XArmAPI(args.robot_ip, is_radian=False)
        recorder = Recorder(args.output, arm)
        experiment = Experiment(arm, recorder)
        experiment.run()
        print('Commands completed. Independently verify physical outcome.')
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        if experiment is not None and experiment.motion_authorized:
            try:
                rc = arm.set_state(4)
                print(f'Best-effort software stop return code: {rc}')
            except Exception as stop_exc:
                print(f'Software stop failed: {stop_exc}')
        print(f'HALTED: {exc or "KeyboardInterrupt"}. Inspect and recover manually.')
        if recorder is not None:
            try:
                recorder.record('run_error', str(exc) or 'KeyboardInterrupt', phase='HALTED')
            except Exception as log_exc:
                print(f'Could not record error: {log_exc}')
        return 1
    finally:
        try:
            if recorder is not None:
                recorder.close()
                print(f'CSV: {recorder.path}')
        finally:
            if arm is not None:
                arm.disconnect()


if __name__ == '__main__':
    raise SystemExit(main())
