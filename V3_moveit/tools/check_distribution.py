"""Check distributable inputs and optional build outputs. Never opens a device."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
REQUIRED = (
    'VERSION', 'LICENSE', 'INSTALL_UBUNTU.sh', 'START_TELEOP.sh',
    'src/v3_moveit/description/s5.urdf', 'src/v3_moveit/description/s5.srdf',
    'src/v3_moveit/config/runtime.yaml', 'src/v3_moveit/config/servo.yaml',
    'vendor/jaka/include/jakaAPI.h', 'vendor/jaka/lib/libjakaAPI.so',
    'vendor/dh116/DH116-R000-A1/urdf/DH116-R000-A1.urdf',
    'vendor/dh116/hand_control_interfaces/package.xml',
    'vendor/dh116/hand_control_service/package.xml',
    'vendor/dh116/sdk_20261031/lib/libLHandProLib.so',
    'vendor/python-wheels/pyqtgraph-0.13.4-py3-none-any.whl',
    'vendor/python-wheels/pyopengl-3.1.10-py3-none-any.whl',
    'vendor/ubuntu/ros2-apt-source_1.2.0.noble_all.deb',
    'quest/server.py', 'quest/index.html', 'tools/operator_scene/CMakeLists.txt',
)
BUILT = (
    'install/setup.bash', 'install/v3_moveit/lib/libv3_jaka_system.so',
    'install/v3_moveit/lib/v3_moveit/v3_fixed_servo_node',
    '.cache/dh116/build/v3_dh116_feedback',
    '.cache/dh116/build/v3_dh116_grasp',
    '.cache/operator/scene_build/v3_operator_scene',
    '.cache/operator/arm_build/v3_arm_power',
    '.cache/operator/hand_ros/install/setup.bash',
    '.cache/operator/dh116_driver/install/setup.bash',
    '.cache/operator/python/pyqtgraph/__init__.py',
    '.cache/operator/python/OpenGL/__init__.py',
    '.cache/operator/display.urdf',
)


def check(root=ROOT, built=False, verify_manifest=False):
    errors = []
    for name in REQUIRED + (BUILT if built else ()):
        path = root / name
        if not path.is_file() or path.stat().st_size == 0:
            errors.append('missing or empty: ' + name)
    models = (
        ('src/v3_moveit/description/s5.urdf', 'v3_moveit', root/'src/v3_moveit'),
        ('vendor/dh116/DH116-R000-A1/urdf/DH116-R000-A1.urdf',
         'DH116-R000-A1', root/'vendor/dh116/DH116-R000-A1'),
    )
    for filename, package, folder in models:
        try:
            for mesh in ET.parse(root/filename).findall('.//mesh'):
                uri = mesh.get('filename', '')
                prefix = 'package://' + package + '/'
                if not uri.startswith(prefix) or not (folder/uri[len(prefix):]).is_file():
                    errors.append('unresolved mesh: ' + uri)
        except (OSError, ET.ParseError) as error:
            errors.append(str(error))
    if verify_manifest:
        try:
            manifest = json.loads((root/'release_manifest.json').read_text())
            for name, expected in manifest['files'].items():
                path = (root/name).resolve()
                if not path.is_relative_to(root.resolve()) or not path.is_file():
                    errors.append('manifest path absent/invalid: '+name)
                elif hashlib.sha256(path.read_bytes()).hexdigest() != expected['sha256']:
                    errors.append('manifest hash differs: '+name)
        except (OSError, ValueError, KeyError) as error:
            errors.append(str(error))
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--built', action='store_true')
    parser.add_argument('--verify-manifest', action='store_true')
    parser.add_argument('--quiet', action='store_true')
    args = parser.parse_args()
    errors = check(built=args.built, verify_manifest=args.verify_manifest)
    for error in errors:
        print(error, file=sys.stderr)
    if not args.quiet:
        print(json.dumps(dict(passed=not errors, built=args.built,
                              manifest=args.verify_manifest, errors=errors)))
    return bool(errors)


if __name__ == '__main__':
    raise SystemExit(main())
