from setuptools import find_packages, setup

package_name = 'enterprise_arm_motion'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/motion.launch.py']),
        ('share/' + package_name + '/config', ['config/motion.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shivam Singh',
    maintainer_email='maintainer@example.com',
    description='MoveIt-backed high-level arm motion actions and client.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'motion_server = enterprise_arm_motion.motion_server:main',
    ]},
)
