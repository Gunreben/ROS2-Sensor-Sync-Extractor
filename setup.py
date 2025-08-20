from setuptools import setup

package_name = 'sensor_sync_extractor'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    package_dir={'': 'src'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gunreben',
    maintainer_email='gunreben@example.com',
    description='Join NovAtel BESTPOS with camera images and save synchronized pairs.',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'extract_bestpos_images_node = sensor_sync_extractor.extract_bestpos_images_node:main',
        ],
    },
)


