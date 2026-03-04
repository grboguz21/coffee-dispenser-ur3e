from setuptools import setup

package_name = 'surface_detector'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            "surface_detection = surface_detector.surface_detection:main",
            "circle_detection = surface_detector.circle_detection:main",
            "static_transform_publisher = surface_detector.static_transform_publisher:main",
            "test_srv = surface_detector.test_srv:main",
            "test_client = surface_detector.test_client:main",
            "surface_detection_real = surface_detector.surface_detection_real:main",
        ],
    },
)
