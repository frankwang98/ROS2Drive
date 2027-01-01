import { chromium } from 'playwright';
import assert from 'node:assert/strict';
const browser=await chromium.launch({headless:true});
try{
  const page=await browser.newPage({viewport:{width:1365,height:900}});
  const errors=[];
  page.on('pageerror',e=>errors.push(e.message));
  await page.goto('http://127.0.0.1:8765/');
  await page.locator('#clear').click();
  await page.locator('#run').click();
  assert.match(await page.locator('#status').innerText(),/起点和终点/);
  const b=await page.locator('#map').boundingBox();
  const y=b.y+b.height*.56;
  await page.mouse.click(b.x+b.width*.28,y);
  await page.mouse.click(b.x+b.width*.72,y);
  assert.match(await page.locator('#routeInfo').innerText(),/2 路点/);
  async function runToEnd(expected){
    await page.locator('#run').click();
    await page.waitForFunction(()=>!document.querySelector('#export').disabled,{},{timeout:90000});
    await page.locator('#seek').evaluate(e=>{e.value=e.max;e.dispatchEvent(new Event('input',{bubbles:true}));});
    assert.match(await page.locator('#verdict').innerText(),expected);
  }
  await runToEnd(/到达终点/);
  assert.match(await page.locator('#telemetry').innerText(),/SUCCEEDED/);
  await page.screenshot({path:'site/studio-preview.png'});
  await page.locator('#obstacleMode').click();
  await page.mouse.click(b.x+b.width*.50,y);
  assert.match(await page.locator('#routeInfo').innerText(),/1 障碍物/);
  await runToEnd(/安全停车/);
  assert.match(await page.locator('#faults').innerText(),/PLANNING_FAILED/);
  assert.equal(await page.locator('#safety').innerText(),'停车');
  await page.locator('#example').click();
  await page.locator('summary').click();
  await page.locator('#fault').selectOption('estop');
  await runToEnd(/安全停车/);
  assert.match(await page.locator('#faults').innerText(),/FATAL.*EMERGENCY_STOP/);
  assert.equal(await page.locator('#safety').innerText(),'急停');
  await page.setViewportSize({width:390,height:844});
  await page.waitForFunction(()=>document.documentElement.scrollWidth<=window.innerWidth);
  assert.equal(errors.length,0,errors.join('\n'));
  console.log('Studio browser: route drawn, invalid route rejected, arrival, obstacle stop, injected E-stop, mobile width verified.');
}finally{await browser.close()}
