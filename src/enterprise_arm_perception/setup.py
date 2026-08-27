from setuptools import find_packages, setup

package_name = 'enterprise_arm_perception'
setup(
    name=package_name, version='0.1.0', packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/perception.launch.py']),
        ('share/' + package_name + '/config', ['config/perception.yaml'])],
    install_requires=['setuptools'], zip_safe=True, maintainer='Shivam Singh',
    maintainer_email='maintainer@example.com', license='Apache-2.0',
    description='Generic perception adapter for planning.',
    entry_points={'console_scripts': [
        'object_adapter = enterprise_arm_perception.object_adapter:main']})
