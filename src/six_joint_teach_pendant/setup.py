from setuptools import setup


package_name = 'six_joint_teach_pendant'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (
            'share/' + package_name,
            [
                'package.xml',
                'README.md',
                'SOP.md',
                'VERIFICATION_WBS.md',
                'sample_pick_place.json',
            ],
        ),
    ],
    install_requires=['setuptools', 'PySide6'],
    zip_safe=True,
    maintainer='Robot Team',
    maintainer_email='rithani@lgb.co.in',
    description='Simulation-only PySide6 teach pendant for the six-joint robot',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'six-joint-teach-pendant = six_joint_teach_pendant.main:main',
        ],
    },
)
