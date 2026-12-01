# Copyright 2026 Minos
# SPDX-License-Identifier: Apache-2.0

from configparser import ConfigParser
from pathlib import Path
from xml.etree import ElementTree

from setuptools import find_packages, setup


manifest = ElementTree.parse('package.xml').getroot()
package_name = manifest.findtext('name')
maintainer = manifest.find('maintainer')
licenses = manifest.findall('license')
share_dir = f'share/{package_name}'

data_files = [
    ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
    (share_dir, ['package.xml'] + [entry.attrib['file'] for entry in licenses]),
]
for directory, pattern in [('launch', '*.launch.py'), ('config', '*')]:
    files = sorted(str(path) for path in Path(directory).glob(pattern) if path.is_file())
    if files:
        data_files.append((f'{share_dir}/{directory}', files))

config = ConfigParser()
config.read('setup.cfg')
optional_nodes = config.get('minos', 'optional_nodes', fallback='').split()
optional_scripts = [
    f'{node} = {package_name}.{node}:main'
    for node in optional_nodes
    if Path(package_name, f'{node}.py').is_file()
]

setup(
    name=package_name,
    version=manifest.findtext('version'),
    description=manifest.findtext('description'),
    maintainer=maintainer.text,
    maintainer_email=maintainer.attrib['email'],
    license=' AND '.join(entry.text for entry in licenses),
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    entry_points={'console_scripts': optional_scripts} if optional_scripts else {},
    zip_safe=True,
)
