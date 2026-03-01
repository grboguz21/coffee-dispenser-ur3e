from setuptools import setup

package_name = 'advanced_perception'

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
        "yolo_segmentation = advanced_perception.yolo_segmentation:main",
        "mask_visualizer   = advanced_perception.mask_visualizer:main",
        "depth_estimation  = advanced_perception.depth_estimation:main",
        "seg_marker  = advanced_perception.seg_marker:main",
        "test_client  = advanced_perception.test_client:main",
        ],
    },
)
