from setuptools import find_packages, setup

package_name = 'pnp_eval'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='polagoni-m',
    maintainer_email='polagoni-m@users.noreply.github.com',
    description='Scene randomisation, simulation grasp helper, evaluation driver and analysis.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_attach_node = pnp_eval.sim_attach_node:main',
            'run_eval = pnp_eval.run_eval:main',
            'analyze = pnp_eval.analyze:main',
            'record_demo = pnp_eval.record_demo:main',
        ],
    },
)
