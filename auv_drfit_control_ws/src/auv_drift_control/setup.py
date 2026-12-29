from setuptools import setup
from glob import glob
package_name = 'auv_drift_control'
setup(name=package_name, version='0.1.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages',['resource/'+package_name]),
                  ('share/'+package_name,['package.xml','README.md']),
                  ('share/'+package_name+'/config',glob('config/*.yaml')),
                  ('share/'+package_name+'/launch',glob('launch/*.py'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Research package maintainer', maintainer_email='maintainer@example.org',
      description='Sideslip compensated LOS AUV experiment', license='Apache-2.0',
      entry_points={'console_scripts':['experiment = auv_drift_control.node:main',
                                       'analyze = auv_drift_control.analyze:main']})
