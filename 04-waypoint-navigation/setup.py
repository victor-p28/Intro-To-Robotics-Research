from setuptools import find_packages, setup

package_name = 'koopatroopas_navigate_to_goal'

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
    description='Navigate to sequential waypoints using odometry with reactive obstacle avoidance.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'range=koopatroopas_navigate_to_goal.getObjectRange:main',
            'rangehelp=koopatroopas_navigate_to_goal.range:main',
            'go=koopatroopas_navigate_to_goal.goToGoal:main',  
            'gohelp=koopatroopas_navigate_to_goal.build_up:main', 
            'debugger=koopatroopas_navigate_to_goal.debug:main',  
        ],
    },
)