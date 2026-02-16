from setuptools import find_packages, setup

package_name = 'xarm_position_tracker'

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
    maintainer='xarm-in-case',
    maintainer_email='xarm-in-case@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ee_position_listener = xarm_position_tracker.ee_position_listener:main',
            'servo_transformer = xarm_position_tracker.servo_transformer:main',
        ],
    },
)
