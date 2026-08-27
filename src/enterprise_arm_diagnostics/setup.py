from setuptools import find_packages, setup

package_name = 'enterprise_arm_diagnostics'
setup(
    name=package_name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/diagnostics.launch.py']),
        ('share/' + package_name + '/config', ['config/diagnostics.yaml'])],
    install_requires=['setuptools'], zip_safe=True, maintainer='Shivam Singh',
    maintainer_email='maintainer@example.com', license='Apache-2.0',
    description='Enterprise arm observability node.',
    entry_points={'console_scripts': [
        'diagnostics_node = enterprise_arm_diagnostics.diagnostics_node:main']})
