from setuptools import find_packages, setup

package_name = 'koopatroopas_chase_object'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Victor Sorgi Pedroso',
    maintainer_email='victor.sorgi.pedroso@icloud.com',
    description='Chase a colored object using fused camera + LIDAR sensing and a PD controller.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'chase=koopatroopas_chase_object.chase_object:main',
            'detect=koopatroopas_chase_object.detect_object:main',  
            'get_range=koopatroopas_chase_object.get_object_range:main',
            'debugger=koopatroopas_chase_object.debug:main',  
        ],
    },
)