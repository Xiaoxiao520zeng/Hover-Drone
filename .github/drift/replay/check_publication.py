"""Verify the committed deliverables without ROS, a flight controller or a simulator."""
from pathlib import Path
import hashlib
import os
import shutil
import re
import urllib.request
from PIL import Image
import cv2
from playwright.sync_api import sync_playwright

assets = {
    'flight.mp4':'04c1990faba7b2c216c1aa8dc12a55eb118ecaece9c28940ebd60dace54e5d4d',
    'Hover-Drone-3D.html':'7d63d52a9f20dfa5637518c4f1d5c815050525fc918d9b881e3b96567d78e939',
    'close-pass.webp':'6c13cff44f927dfa08ef6f7e6fb17a369d1869f80de50dd9d42c6eee3a89d230',
}
for name, expected in assets.items():
    assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==expected
for name in re.findall(r'\]\(([^)]+)\)', Path('README.md').read_text()):
    if not name.startswith('https://'):
        assert Path(name.split('?')[0]).is_file(),name
for p in Path('.').glob('*.jpg'):
    with Image.open(p) as im:
        im.verify()
with Image.open('close-pass.webp') as im:
    assert im.n_frames==108 and im.size==(720,448)
    for i in range(im.n_frames):
        im.seek(i)
        im.load()
    print('CHECK animated preview',im.n_frames,im.size)
video=cv2.VideoCapture('flight.mp4')
assert video.isOpened() and abs(video.get(cv2.CAP_PROP_FPS)-24)<1.e-4
n=0
while True:
    ok, frame=video.read()
    if not ok:
        break
    assert frame.shape == (720,1280,3)
    if n in (0,145,522,1039):
        assert frame.std()>10
    n+=1
video.release()
assert n==1040
print('CHECK H264 720p',n)
with sync_playwright() as p:
    exe=shutil.which('google-chrome') or shutil.which('chromium')
    browser=p.chromium.launch(headless=True,executable_path=exe,args=['--enable-webgl','--enable-unsafe-swiftshader','--use-angle=swiftshader'])
    page=browser.new_page(viewport={'width':1360,'height':870},offline=True)
    errors=[]
    page.on('pageerror',lambda e:errors.append(str(e)))
    page.goto(Path('Hover-Drone-3D.html').resolve().as_uri())
    page.wait_for_selector('body[data-ready="ok"]',timeout=25000)
    for width,height in [(1360,870),(390,803)]:
        page.set_viewport_size({'width':width,'height':height})
        for i in range(3):
            page.locator('[data-mode="%d"]'%i).click()
        page.locator('#top').click()
        page.locator('#home').click()
        assert page.evaluate('document.documentElement.scrollWidth')<=width
    assert not errors,errors
    browser.close()
    print('CHECK offline 3D, two viewports and three modes')
if os.getenv('GITHUB_REPOSITORY')=='Xiaoxiao520zeng/Hover-Drone':
    base='https://raw.githubusercontent.com/Xiaoxiao520zeng/Hover-Drone/'+os.environ['GITHUB_SHA']+'/.github/drift/replay/'
    for name in assets:
        with urllib.request.urlopen(urllib.request.Request(base+name,method='HEAD'),timeout=25) as r:
            print('CHECK public',name,r.status,r.headers.get('Content-Type'),r.headers.get('Content-Length'))
            assert r.status==200
