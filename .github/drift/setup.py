"""Install only the candidate forest files into this disposable checkout on CI."""
import os
from pathlib import Path
import shutil

folder=Path('sim/forest100')
for src in (Path(__file__).parent/'candidate').iterdir():
    if src.is_file() and src.suffix in ('.py','.sh'):
        shutil.copyfile(src, folder/src.name)
mode=os.environ['CASE']
nav=folder/'nav.py'
if mode=='baro':
    nav.write_text(nav.read_text().replace('    height=height_feedback(t,height)','    # baseline baro height'))
elif mode=='openvins':
    script=folder/'run.sh'
    script.write_text(script.read_text().replace(':-assisted',':-openvins'))
elif mode!='clean':
    raise ValueError(mode)
