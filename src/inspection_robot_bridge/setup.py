from setuptools import setup

package_name = 'inspection_robot_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'Pillow', 'PyYAML'],
    zip_safe=True,
    maintainer='Inspection Robot',
    maintainer_email='dev@example.com',
    description='Map, deployment, and inspection upload support for the ROSOrin adapter.',
    license='MIT',
)
