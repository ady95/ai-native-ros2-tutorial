import os
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
XACRO = os.path.join(PKG, 'urdf', 'my_diffbot.urdf.xacro')
WORLD = os.path.join(PKG, 'worlds', 'my_world.sdf')
LAUNCH = os.path.join(PKG, 'launch', 'sim.launch.py')
BRIDGE = os.path.join(PKG, 'config', 'bridge.yaml')


@pytest.fixture(scope='module')
def urdf_text():
    out = subprocess.run(['xacro', XACRO], capture_output=True, text=True, check=True)
    return out.stdout


def test_urdf_passes_check_urdf(urdf_text):
    if shutil.which('check_urdf') is None:
        pytest.skip('check_urdf not available')
    with tempfile.TemporaryDirectory(dir=os.getcwd()) as tmp:
        path = os.path.join(tmp, 'robot.urdf')
        with open(path, 'w') as f:
            f.write(urdf_text)
        out = subprocess.run(['check_urdf', path], capture_output=True, text=True)
    assert out.returncode == 0, out.stdout + out.stderr
    assert 'base_footprint' in out.stdout


def test_urdf_links_and_sensors(urdf_text):
    root = ET.fromstring(urdf_text)
    links = {link.get('name'): link for link in root.findall('link')}
    assert 'base_footprint' in links and 'base_link' in links
    assert links['base_footprint'].find('inertial') is None
    sensors = {s.get('name'): s for s in root.iter('sensor')}
    assert sensors['lidar'].find('.//samples').text.strip() == '360'
    assert float(sensors['lidar'].find('update_rate').text) == 10
    assert float(sensors['lidar'].find('.//range/max').text) >= 5
    assert float(sensors['lidar'].find('.//range/min').text) <= 0.2
    assert float(sensors['camera'].find('update_rate').text) == 15
    assert sensors['camera'].find('.//image/width').text.strip() == '640'
    assert sensors['camera'].find('.//image/height').text.strip() == '480'
    assert float(sensors['imu'].find('update_rate').text) == 100
    # every sensor frame must be a URDF link (hence in the TF tree)
    for s in sensors.values():
        assert s.find('gz_frame_id').text.strip() in links


def _xyz(joint):
    return [float(v) for v in joint.find('origin').get('xyz').split()]


def test_urdf_geometry(urdf_text):
    root = ET.fromstring(urdf_text)
    joints = {j.get('name'): j for j in root.findall('joint')}
    links = {link.get('name'): link for link in root.findall('link')}
    # wheels: radius 0.08 m, axis height above ground == radius
    base_z = _xyz(joints['base_footprint_joint'])[2]
    for side in ('left', 'right'):
        r = float(links[f'{side}_wheel_link'].find('collision/geometry/cylinder').get('radius'))
        assert r == pytest.approx(0.08)
        assert base_z + _xyz(joints[f'{side}_wheel_joint'])[2] == pytest.approx(r)
    # caster touches the ground too
    cr = float(links['caster_link'].find('collision/geometry/sphere').get('radius'))
    assert base_z + _xyz(joints['caster_joint'])[2] == pytest.approx(cr)
    # LiDAR 0.15 m ahead of the body centre, on the centre line
    lx, ly, lz = _xyz(joints['lidar_joint'])
    assert (lx, ly) == (pytest.approx(0.15), pytest.approx(0.0))
    # scan plane must clear the body top
    assert lz > float(links['base_link'].find('collision/geometry/box').get('size').split()[2]) / 2
    # body footprint inside 0.5 x 0.5 m
    bx, by, _ = [float(v) for v in links['base_link'].find('collision/geometry/box').get('size').split()]
    assert bx <= 0.5 and by <= 0.5


def test_center_of_mass_between_caster_and_wheel_axle(urdf_text):
    """Single rear caster: the CoM must stay behind the wheel axle (x=0) and ahead of the caster."""
    root = ET.fromstring(urdf_text)
    joints = {j.find('child').get('link'): _xyz(j) for j in root.findall('joint')}
    total, moment = 0.0, 0.0
    for link in root.findall('link'):
        inertial = link.find('inertial')
        if inertial is None:
            continue
        mass = float(inertial.find('mass').get('value'))
        org = inertial.find('origin')
        ox = float(org.get('xyz').split()[0]) if org is not None else 0.0
        jx = joints[link.get('name')][0] if link.get('name') in joints else 0.0
        if link.get('name') == 'base_link':
            jx = 0.0
        total += mass
        moment += mass * (jx + ox)
    com_x = moment / total
    caster_x = joints['caster_link'][0]
    assert caster_x + 0.03 < com_x < -0.02, f'CoM x={com_x:.3f}'


def test_world_box_and_physics():
    root = ET.parse(WORLD).getroot()
    world = root.find('world')
    step = float(world.find('physics/max_step_size').text)
    assert step == pytest.approx(0.001)
    assert float(world.find('physics/real_time_factor').text) == pytest.approx(1.0)
    box = [m for m in world.findall('model') if m.get('name') == 'box'][0]
    assert box.find('static').text.strip() == 'true'
    assert [float(v) for v in box.find('pose').text.split()[:3]] == [2.0, 0.0, 0.25]
    assert [float(v) for v in box.find('.//box/size').text.split()] == [0.5, 1.0, 0.5]


def test_launch_file_parses():
    import importlib.util
    spec = importlib.util.spec_from_file_location('sim_launch', LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    desc = mod.generate_launch_description()
    assert desc is not None


def test_bridge_config_has_contract_topics():
    text = open(BRIDGE).read()
    for topic in ('/clock', '/cmd_vel', '/odom', '/joint_states', '/scan',
                  '/imu', '/camera/image_raw', '/camera/camera_info', '/tf'):
        assert f'ros_topic_name: "{topic}"' in text
    assert 'geometry_msgs/msg/TwistStamped' in text
