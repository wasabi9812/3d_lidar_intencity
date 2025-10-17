from setuptools import setup

package_name = 'sick_reflector_detector'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/detector.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Detect 50cm x 5cm reflective strip from PointCloud2 intensity',
    license='MIT',
    entry_points={
        'console_scripts': [
            'detector = sick_reflector_detector.detector_node:main',
        ],
    },
)
