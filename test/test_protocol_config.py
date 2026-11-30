"""Run without ROS or CAN: python3 test_protocol_config.py CHECK_CONFIG CONFIG_DIR."""
import copy
import subprocess
import sys
import tempfile
from pathlib import Path
import yaml

binary = str(Path(sys.argv[1]).resolve())
source = Path(sys.argv[2])
original = yaml.safe_load((source / 'telearm_params.yaml').read_text())
motion_original = yaml.safe_load((source / 'motion_interface_params.yaml').read_text())
with tempfile.TemporaryDirectory() as temp:
    target = Path(temp)

    def check(*, motors=original, motion=motion_original, success=True):
        (target / 'telearm_params.yaml').write_text(yaml.safe_dump(motors))
        (target / 'motion_interface_params.yaml').write_text(yaml.safe_dump(motion))
        result = subprocess.run([binary, str(target)], capture_output=True, text=True)
        assert (result.returncode == 0) == success, result.stdout + result.stderr
        return result.stdout

    output = check()
    assert 'head_arm_j2 codec=12.5,30,10,500,5' in output, output
    assert 'head_arm_j3 codec=12.566,50,5,500,5' in output, output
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

    # Exercise both switch states independently of the deployed settings.
    disabled = copy.deepcopy(motion_original)
    for arm in disabled['motion_interface']['arms'].values():
        arm['enabled'] = False
    output = check(motion=disabled)
    assert 'MOTION arms=0 feedback_timeout_s=0.05' in output, output
    assert 'MOTION arm=' not in output, output

    enabled = copy.deepcopy(motion_original)
    for arm in enabled['motion_interface']['arms'].values():
        arm['enabled'] = True
    output = check(motion=enabled)
    assert 'MOTION arms=2' in output, output
    assert 'MOTION arm=head_arm namespace=/head_arm' in output, output
    assert 'MOTION arm=tail_arm namespace=/tail_arm' in output, output
    # Enabled arms must not share a namespace, including trailing-slash spellings.
    for collision in ('/head_arm', '/head_arm/'):
        document = copy.deepcopy(enabled)
        document['motion_interface']['arms']['tail_arm']['namespace'] = collision
        check(motion=document, success=False)
    # A disabled arm may reuse the namespace because it registers no topic.
    document = copy.deepcopy(disabled)
    document['motion_interface']['arms']['head_arm']['enabled'] = True
    document['motion_interface']['arms']['tail_arm']['namespace'] = '/head_arm'
    output = check(motion=document)
    assert 'MOTION arms=1' in output, output
    # Residual single-arm keys must fail instead of silently half-migrating.
    for legacy in ('motion_interface_enabled', 'motion_namespace', 'motion_arm_group',
                   'motion_gripper_velocity_limit', 'motion_gripper_current_limit'):
        document = copy.deepcopy(motion_original)
        document['motion_interface'][legacy] = 'head_arm'
        check(motion=document, success=False)
    # Unknown arm groups and unknown per-arm keys are configuration errors.
    document = copy.deepcopy(motion_original)
    document['motion_interface']['arms']['left_arm'] = copy.deepcopy(
        motion_original['motion_interface']['arms']['head_arm'])
    check(motion=document, success=False)
    document = copy.deepcopy(motion_original)
    document['motion_interface']['arms']['head_arm']['unexpected'] = 1
    check(motion=document, success=False)
    # Namespaces must be absolute.
    document = copy.deepcopy(motion_original)
    document['motion_interface']['arms']['head_arm']['namespace'] = 'head_arm'
    check(motion=document, success=False)
    # Shared timeout and both gripper limits keep their validated ranges.
    for invalid in (0, -1, float('nan'), float('inf')):
        document = copy.deepcopy(motion_original)
        document['motion_interface']['motion_feedback_timeout_s'] = invalid
        check(motion=document, success=False)
        document = copy.deepcopy(motion_original)
        document['motion_interface']['arms']['head_arm']['gripper_velocity_limit'] = invalid
        check(motion=document, success=False)
    for invalid in (0, -1, 1.5, float('nan')):
        document = copy.deepcopy(motion_original)
        document['motion_interface']['arms']['head_arm']['gripper_current_limit'] = invalid
        check(motion=document, success=False)
    # The arms mapping itself is required.
    document = copy.deepcopy(motion_original)
    del document['motion_interface']['arms']
    check(motion=document, success=False)
    document = copy.deepcopy(motion_original)
    del document['motion_interface']['motion_feedback_timeout_s']
    check(motion=document, success=False)
    # Boundary: a full-scale normalized current limit is accepted.
    # The enabled-arm vs enabled_buses mismatch is NOT checked here; it is a
    # cross-file condition raised by ControlInterface::Initialize at startup,
    # and check_driver_config never constructs that interface.
    document = copy.deepcopy(motion_original)
    document['motion_interface']['arms']['head_arm']['gripper_current_limit'] = 1.0
    check(motion=document)
print('Protocol and motion configuration checks passed; no ROS/CAN opened')
