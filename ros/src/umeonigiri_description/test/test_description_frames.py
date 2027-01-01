from pathlib import Path
import xml.etree.ElementTree as ET

import xacro


URDF_DIR = Path(__file__).resolve().parents[1] / 'urdf'
ROBOT_XACRO = URDF_DIR / 'robot.urdf.xacro'


def expand_robot(with_arm: bool, use_gazebo: bool = False) -> ET.Element:
    mappings = {
        'with_arm': 'true' if with_arm else 'false',
        'attach_to_chassis': 'true' if with_arm else 'false',
        'use_gazebo': 'true' if use_gazebo else 'false',
    }
    doc = xacro.process_file(str(ROBOT_XACRO), mappings=mappings)
    return ET.fromstring(doc.toxml())


def assert_optical_frame(root: ET.Element, frame: str, sensor_name: str) -> None:
    links = {link.get('name') for link in root.findall('link')}
    assert frame in links
    joint = root.find(f"joint[@name='{frame.replace('_frame', '_joint')}']")
    assert joint is not None
    assert joint.find('origin').get('rpy') == '-1.57079632679 0 -1.57079632679'
    sensor = root.find(f".//sensor[@name='{sensor_name}']")
    assert sensor is not None
    assert sensor.findtext('gz_frame_id') == frame
    # Gazebo cameras look along +X with +Z up; mount on the physical camera link,
    # not the REP-103 optical frame, while keeping gz_frame_id on the optical frame.
    parent_link = joint.find('parent').get('link')
    gazebo = next(
        (g for g in root.findall('gazebo') if g.find(f"sensor[@name='{sensor_name}']") is not None),
        None,
    )
    assert gazebo is not None
    assert gazebo.get('reference') == parent_link


def test_real_rockers_are_independent_and_camera_frames_are_optical() -> None:
    root = expand_robot(with_arm=False)
    right_rocker = root.find("joint[@name='rocker_right_joint']")
    assert right_rocker is not None
    assert right_rocker.find('mimic') is None
    assert_optical_frame(root, 'camera_optical_frame', 'camera')
    assert_optical_frame(root, 'arm_camera_optical_frame', 'arm_camera')


def test_virtual_eye_in_hand_camera_uses_declared_optical_frame() -> None:
    root = expand_robot(with_arm=True, use_gazebo=True)
    assert_optical_frame(root, 'virtual_arm_camera_optical_frame', 'arm_camera')
