import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'face_detection'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'models'),
            glob(os.path.join('models', '*.pt'))
            + glob(os.path.join('models', '*.engine'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='andrea',
    maintainer_email='andrea@todo.todo',
    description='YOLO face detection node for Rakuda (RGB + depth -> Detection2DArray + TF face_target)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'yolo_face_node = face_detection.yolo_face_node:main',
        ],
    },
)
