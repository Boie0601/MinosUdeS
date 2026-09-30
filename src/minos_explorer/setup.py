from setuptools import setup, find_packages

package_name = 'minos_explorer'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='simon',
    maintainer_email='simon@example.com',
    description='Explorer node for Minos',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'explorer = custom_explorer.explorer:main',
            'explorer_zigzag = custom_explorer.explorer_zigzag:main',
            'explorer_coverage = custom_explorer.explorer_coverage:main',
        ],
    },
)