"""Stage existing, editable worlds; never synthesize geometry or solve IK at runtime."""
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from .config import share

def stage_world(simulator, key, case, directory):
    directory = Path(directory)
    files = share() / 'worlds'
    if simulator == 'gazebo':
        # Only resolve mesh file paths. The actual SDF geometry is authored in worlds/gazebo.
        root = ET.parse(files / 'gazebo' / f'{key}.sdf')
        for uri in root.findall('.//mesh/uri'):
            prefix = 'model://benchmark_meshes/'
            if uri.text.startswith(prefix):
                uri.text = (files / 'meshes' / uri.text[len(prefix):]).resolve().as_uri()
        dest = directory / 'world.sdf'
        root.write(dest, encoding='utf-8', xml_declaration=True)
        return dest
    if simulator != 'mujoco':
        raise ValueError('simulator must be gazebo or mujoco')
    original = Path(get_package_share_directory('panda_mujoco_bringup')) / 'mjcf'
    # MuJoCo must read one MJCF containing both the robot and independent world bodies.
    # Stage a copy of the ORIGINAL robot XML. Only path, time step, initial keyframe change.
    robot = ET.parse(original / 'panda_ros.xml')
    robot.find('compiler').set('meshdir', str((original / 'assets').resolve()))
    robot.find('option').set('timestep', '0.001')
    keyframe = robot.find('keyframe/key[@name="ros_home"]')
    q = keyframe.get('qpos').split()[:7]
    u = keyframe.get('ctrl').split()[:7]
    finger = 0.02 if case['attachment'] == 'grasped' else 0.0065
    pose = case['peg_center_xyz'] + case['peg_center_quat_wxyz']
    keyframe.set('qpos', ' '.join(map(str, q + [finger, finger] + pose)))
    keyframe.set('ctrl', ' '.join(map(str, u + [finger])))
    robot.write(directory / 'panda_ros.xml', encoding='utf-8', xml_declaration=True)
    scene = ET.parse(files / 'mujoco' / f'{key}.xml')
    for mesh in scene.findall('asset/mesh'):
        prefix = 'benchmark_meshes/'
        if mesh.get('file','').startswith(prefix):
            mesh.set('file', str((files / 'meshes' / mesh.get('file')[len(prefix):]).resolve()))
    dest = directory / 'scene.xml'
    scene.write(dest, encoding='utf-8', xml_declaration=True)
    return dest
