"""Open only the generated offline document on the cloud runner."""
from recorded import *
from playwright.sync_api import sync_playwright
import shutil
from PIL import ImageChops
with sync_playwright() as p:
    exe=shutil.which('google-chrome') or shutil.which('chromium')
    browser=p.chromium.launch(headless=True,executable_path=exe,args=['--enable-webgl','--enable-unsafe-swiftshader','--use-angle=swiftshader'])
    page=browser.new_page(viewport={'width':1320,'height':860},offline=True)
    errors=[]
    page.on('pageerror',lambda x:errors.append(str(x)))
    page.on('console',lambda m:print('CONSOLE',m.type,m.text[:240]) if m.type=='error' else None)
    page.goto((OUT/'Hover-Drone-3D.html').resolve().as_uri())
    page.wait_for_selector('body[data-ready]',timeout=25000)
    assert page.locator('body').get_attribute('data-ready')=='ok',errors
    def shot(k):
        page.wait_for_timeout(180)
        im=Image.open(io.BytesIO(page.screenshot())).convert('RGB')
        center=np.array(im)[im.height//3:2*im.height//3,im.width//3:2*im.width//3]
        assert center.std()>14,(center.mean(),center.std())
        if k:preview(im,k,850)
        return im
    a=shot('desktop')
    page.locator('[data-mode="1"]').click()
    b=shot('both')
    assert ImageChops.difference(a,b).getbbox()
    page.locator('[data-mode="2"]').click()
    page.locator('#top').click()
    c=shot('collision')
    page.locator('#back').click()
    page.locator('[data-mode="0"]').click()
    page.locator('#in').click()
    page.locator('#out').click()
    page.locator('#auto').click()
    page.wait_for_timeout(350)
    page.locator('#auto').click()
    page.mouse.move(400,400)
    page.mouse.down()
    page.mouse.move(750,500,steps=10)
    page.mouse.up()
    page.locator('#home').click()
    page.set_viewport_size({'width':390,'height':803})
    d=shot('phone')
    assert not errors,errors
    assert page.evaluate('document.documentElement.scrollWidth')<=390
    print('CHECK 3D viewer offline pass')
    browser.close()