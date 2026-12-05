from setuptools import find_packages, setup

package_name = 'lamp_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='keshavb20',
    maintainer_email='keshavb20@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': ['lamp_controller = lamp_control.lamp_controller_node:main',
	'hand_tracker = lamp_control.hand_tracker_node:main',
        ],
    },
)
