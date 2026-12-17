#!/usr/bin/env python3
"""Validate the portable package or the operator's local configuration, without hardware."""
import argparse
import json
import hashlib
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[1]


def check(local=False):
    filename = ROOT / ('robonix_manifest.local.yaml' if local else 'robonix_manifest.yaml')
    manifest = yaml.safe_load(filename.read_text())
    assert manifest['catalog']['name'] == 'robonix.robot.agilex.piper_rk3588'
    packages = {entry['name']: entry for group in ('primitive', 'service', 'skill') for entry in manifest[group]}
    expected = dict(object_detect_for_arm='services/service-object-detect-for-arm-rbnx',
                    grasp_planning='services/service-grasp-planning-rbnx',
                    arm_manipulation='services/service-arm-manipulation-rbnx', pick='skills/skill-pick-rbnx')
    for name, path in expected.items():
        assert packages[name]['path'] == path, f'Wrong dependency: {name}'
        pin = json.loads((ROOT / 'catalog/upstream-lock.json').read_text())[Path(path).name]
        for filename, digest in pin['files'].items():
            assert hashlib.sha256((ROOT / path / filename).read_bytes()).hexdigest() == digest, f'Changed upstream source: {path}/{filename}'
    for entry in packages.values():
        assert (ROOT / entry['path'] / 'package_manifest.yaml').is_file(), entry['path']
    assert not {'llm_detect', 'grasp_pose', 'roboarm_ik'} & packages.keys()
    assert not (ROOT / 'skills/skill-pick-vertical-grasp-piper-rbnx').exists()
    pick = packages['pick']['config']
    assert not {'auto_place', 'auto_home', 'auto_enable_arm'} & pick.keys()
    assert pick['gripper_feedback_transport'] == 'grpc'
    profiles = yaml.safe_load((ROOT / 'config/manipulation/grasp_profiles.yaml').read_text())['profiles']
    for profile in profiles.values():
        assert profile['observation_poses'] == ['ready']
        assert 'approach_height_candidates_m' not in profile
    if local:
        arm = packages['piper_ctl']['config']
        camera = packages['orbbec_camera']['config']
        for value in (arm['can_usb_serial'], camera['serial_number']):
            assert value and '<' not in value, 'Configure the physical device serials first'
        config = ROOT / 'config/manipulation'
        calibration = json.loads((config / 'calibration.local.json').read_text())
        assert calibration['accepted'] is True, 'Local calibration must pass validation first'
        assert calibration['image_size'] == [camera['color_width'], camera['color_height']]
        assert calibration['camera_matrix'] and calibration['dist_coeffs']
        pose = json.loads((config / 'observation_pose.local.json').read_text())
        assert len(pose['joints_rad']) == 6 and len(set(pose['joint_names'])) == 6, 'Teach the local ready joint target'
        assert (config / 'place_locations.local.json').is_file()
    print('PASS: standard-pick configuration' + (' and local hardware bindings' if local else ' (portable template)'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--local', action='store_true')
    args = parser.parse_args()
    check(args.local)
