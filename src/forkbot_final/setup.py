from setuptools import setup
from glob import glob
from os.path import isfile
p='forkbot_final'
setup(name=p,version='0.1.0',packages=[p],data_files=[
 ('share/ament_index/resource_index/packages',['resource/'+p]),('share/'+p,['package.xml','CREDITS.md']),
 *[('share/'+p+'/'+d,[f for f in glob(d+'/*') if isfile(f)]) for d in ['launch','worlds','urdf','rviz','models']]],
 install_requires=['setuptools'],zip_safe=False,maintainer='Jose Jacinto Sanchez',
 description='Proyecto final ForkBot',license='Academic use; see CREDITS.md',
 entry_points={'console_scripts':['vision = forkbot_final.vision:main','task = forkbot_final.task:main','warehouse = forkbot_final.warehouse:main']})
