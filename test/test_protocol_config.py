"""Run without ROS graph or CAN:
python3 test_protocol_config.py CHECK_CONFIG CONFIG_DIR [ZERO_CALIB_BIN [SCRIPTS_DIR]].
"""
import copy
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
import yaml

binary = str(Path(sys.argv[1]).resolve())
source = Path(sys.argv[2]).resolve()
zero_bin = str(Path(sys.argv[3]).resolve()) if len(sys.argv) > 3 else None
scripts_dir = Path(sys.argv[4]).resolve() if len(sys.argv) > 4 else None

original = yaml.safe_load((source / 'telearm_params.yaml').read_text())

with tempfile.TemporaryDirectory() as temp:
    target = Path(temp)

    def check(*, motors=original, success=True):
        (target / 'telearm_params.yaml').write_text(yaml.safe_dump(motors))
        result = subprocess.run([binary, str(target)], capture_output=True, text=True)
        assert (result.returncode == 0) == success, result.stdout + result.stderr
        return result.stdout

    output = check()
    assert 'head_arm_j2 codec=12.5,30,10,500,5' in output, output
    assert 'head_arm_j3 codec=12.566,50,5,500,5' in output, output
    assert 'SAFETY max_command_age_ms=100 hold_feedback_timeout_s=0.05' in output, output

    # Default auto_zero policy: base rotation (j1) and grippers stay false; j2/j3/j4 default true
    for arm in ('head_arm', 'tail_arm'):
        for joint, expected in (('j1', 'false'), ('j2', 'true'), ('j3', 'true'),
                                ('j4', 'true'), ('gripper', 'false')):
            motor_id = f'{arm}_{joint}'
            matching = [line for line in output.splitlines() if line.startswith(motor_id + ' bus=')]
            assert len(matching) == 1 and f'auto_zero={expected}' in matching[0], (motor_id, matching)

    # protocol_limits validation
    for invalid in (0, -1, float('nan'), float('inf')):
        document = copy.deepcopy(original)
        document['head_arm']['j2']['protocol_limits']['v_max'] = invalid
        check(motors=document, success=False)
    document = copy.deepcopy(original)
    del document['head_arm']['j2']['protocol_limits']['kd_max']
    check(motors=document, success=False)
    document = copy.deepcopy(original)
    document['head_arm']['j2']['protocol_limits']['unexpected'] = 1
    check(motors=document, success=False)
    document = copy.deepcopy(original)
    for motor in document['head_arm'].values():
        motor.pop('protocol_limits', None)
    check(motors=document)

    # safety.hold_feedback_timeout_s validation and default fallback
    for invalid in (0, -0.01, float('nan'), float('inf')):
        document = copy.deepcopy(original)
        document['safety']['hold_feedback_timeout_s'] = invalid
        check(motors=document, success=False)
    document = copy.deepcopy(original)
    document['safety']['hold_feedback_timeout_s'] = 0.08
    output = check(motors=document)
    assert 'hold_feedback_timeout_s=0.08' in output, output
    document = copy.deepcopy(original)
    document['safety'].pop('hold_feedback_timeout_s', None)
    output = check(motors=document)
    assert 'hold_feedback_timeout_s=0.05' in output, output

    # zero_calibration_node --check respects custom --config-dir/zero_calibration.yaml
    if zero_bin:
        (target / 'telearm_params.yaml').write_text(yaml.safe_dump(original))
        shutil.copy2(source / 'zero_calibration.yaml', target / 'zero_calibration.yaml')
        res = subprocess.run([zero_bin, '--config-dir', str(target), '--check'],
                             capture_output=True, text=True)
        assert res.returncode == 0 and 'ZERO_CONFIG_OK' in res.stdout, res.stdout + res.stderr
        # Every motor enabled for startup auto_zero must have a valid step in zero_calibration.yaml
        # and follow the expected order: head_arm j2->j3->j4, then tail_arm j2->j3->j4.
        steps_doc = yaml.safe_load((target / 'zero_calibration.yaml').read_text())
        selected_auto_zero = [
            step['motor_id'] for step in steps_doc['zero_calibration']['steps']
            if original[step['motor_id'].rsplit('_', 1)[0]][step['motor_id'].rsplit('_', 1)[1]].get('auto_zero')
        ]
        assert selected_auto_zero == [
            'head_arm_j2', 'head_arm_j3', 'head_arm_j4',
            'tail_arm_j2', 'tail_arm_j3', 'tail_arm_j4',
        ], selected_auto_zero
        for motor_id in selected_auto_zero:
            res_one = subprocess.run(
                [zero_bin, '--config-dir', str(target), '--motor-id', motor_id, '--check'],
                capture_output=True, text=True)
            assert res_one.returncode == 0 and 'ZERO_CONFIG_OK' in res_one.stdout, res_one.stdout + res_one.stderr
        # Corrupting custom dir's zero_calibration.yaml must cause --config-dir check to fail
        # (proving it does not silently fall back to source tree).
        bad_steps = yaml.safe_load((target / 'zero_calibration.yaml').read_text())
        bad_steps['zero_calibration']['steps'][0]['velocity'] = -1.0
        (target / 'zero_calibration.yaml').write_text(yaml.safe_dump(bad_steps))
        res_bad = subprocess.run([zero_bin, '--config-dir', str(target), '--check'],
                                 capture_output=True, text=True)
        assert res_bad.returncode != 0, res_bad.stdout + res_bad.stderr

# Offline syntax and config-loader check for tele_arm_control_gui.py (no X11 needed)
if scripts_dir and (scripts_dir / 'tele_arm_control_gui.py').is_file():
    sys.path.insert(0, str(scripts_dir))
    import tele_arm_control_gui as gui_mod
    motors, ros_cfg, _ = gui_mod.load_gui_config(str(source))
    assert len(motors) == 10, len(motors)
    for arm in ('head_arm', 'tail_arm'):
        for joint in ('j1', 'j2', 'j3', 'j4', 'gripper'):
            spec = motors[f'{arm}_{joint}']
            assert '逻辑正' in spec['hint'], spec
            assert spec['min_pos'] < spec['max_pos'], spec
    p_max, v_max, t_max, kp_max, kd_max = gui_mod.resolve_protocol_limits(motors['head_arm_j2'])
    assert (v_max, t_max, kp_max, kd_max) == (30.0, 10.0, 500.0, 5.0), (p_max, v_max, t_max, kp_max, kd_max)
    assert 'motor_command' not in ros_cfg.get('topics', {})
