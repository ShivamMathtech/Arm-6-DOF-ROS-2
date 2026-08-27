from setuptools import find_packages, setup

package_name = 'enterprise_arm_tools'
setup(
    name=package_name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True, maintainer='Shivam Singh',
    maintainer_email='maintainer@example.com', license='Apache-2.0',
    description='Enterprise arm command-line tools and demonstrations.',
    entry_points={'console_scripts': [
        'arm-fk = enterprise_arm_tools.cli:arm_fk',
        'arm-ik = enterprise_arm_tools.cli:arm_ik',
        'arm-check-ik = enterprise_arm_tools.cli:arm_ik',
        'arm-home = enterprise_arm_tools.cli:arm_home',
        'arm-joints = enterprise_arm_tools.cli:arm_joints',
        'arm-pose = enterprise_arm_tools.cli:arm_pose',
        'arm-stop = enterprise_arm_tools.cli:arm_stop',
        'arm-status = enterprise_arm_tools.cli:arm_status',
        'arm-diagnostics = enterprise_arm_tools.cli:arm_diagnostics',
        'demo-fk = enterprise_arm_tools.cli:arm_fk',
        'demo-ik = enterprise_arm_tools.cli:arm_ik',
        'demo-joint-motion = enterprise_arm_tools.cli:demo_joint_motion',
        'demo-cartesian-motion = enterprise_arm_tools.cli:demo_cartesian_motion',
        'demo-moveit = enterprise_arm_tools.cli:demo_joint_motion',
        'demo-collision = enterprise_arm_tools.cli:demo_collision',
        'demo-pick-place = enterprise_arm_tools.cli:demo_pick_place',
        'demo-diagnostics = enterprise_arm_tools.cli:arm_diagnostics',
    ]})
