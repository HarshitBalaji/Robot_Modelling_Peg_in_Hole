from setuptools import setup, find_packages
from pathlib import Path
from glob import glob

name = 'panda_peg_benchmark'
resources = [
    ('share/ament_index/resource_index/packages', ['resource/' + name]),
    ('share/' + name, ['package.xml','README.md','OFFLINE_CHECKS.txt']),
    ('share/' + name + '/launch', glob('launch/*.launch.py')),
    ('share/' + name + '/config', glob('config/*.yaml')),
    ('share/' + name + '/test', glob('test/*.py')),
]
# Install every explicit world and mesh, retaining its relative directory.
for directory in sorted({p.parent for p in Path('worlds').rglob('*') if p.is_file()}):
    resources.append(('share/' + name + '/' + str(directory), [str(p) for p in directory.iterdir() if p.is_file()]))
setup(name=name, version='0.2.0', packages=find_packages(), data_files=resources,
      install_requires=['setuptools'], zip_safe=False,
      maintainer='Maintainer', maintainer_email='maintainer@example.com',
      description='Peg-in-hole worlds and scripts', license='Apache-2.0',
      entry_points={'console_scripts': ['s01 = panda_peg_benchmark.scenarios.s01_baseline:main', 's02 = panda_peg_benchmark.scenarios.s02_misalignment:main', 's03 = panda_peg_benchmark.scenarios.s03_interference:main', 's04 = panda_peg_benchmark.scenarios.s04_square:main', 's05 = panda_peg_benchmark.scenarios.s05_horizontal:main', 's06 = panda_peg_benchmark.scenarios.s06_upward:main', 's07 = panda_peg_benchmark.scenarios.s07_chamfer:main', 's08 = panda_peg_benchmark.scenarios.s08_grasp:main']})
