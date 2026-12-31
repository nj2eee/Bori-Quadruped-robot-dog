const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{
 const browser=await chromium.launch({executablePath:process.env.BROWSER_PATH});
 try{
  const page=await browser.newPage({viewport:{width:390,height:844},hasTouch:true,isMobile:true});
  const capture=async name=>{
   if(process.env.BORI_SCREENSHOTS)await page.screenshot({path:require('node:path').join(process.env.BORI_SCREENSHOTS,name+'.png')});
  };
  const errors=[],frames=[];
  page.on('pageerror',e=>errors.push(e.message));
  let mode='pilot',saved=0,reachable=false,images=0,off=0;
  await page.route('http://bori.test/**',async r=>{
   const path=new URL(r.request().url()).pathname;
   if(path==='/frame'){images++;return r.fulfill({contentType:'image/jpeg',body:require('fs').readFileSync(__dirname+'/icon-192.png')})}
   if(path==='/off'){off++;return r.fulfill({body:''})}
   if(path==='/remember'){
    assert.equal(r.request().headers()['x-bori'],'mock');
    saved++;
    return r.fulfill({body:''});
   }
   if(path==='/'){
    const html=require('fs').readFileSync(__dirname+'/index.html','utf8');
    return r.fulfill({contentType:'text/html',body:html.replace('<html lang="en">','<html lang="en" data-android="true">')});
   }
   if(path==='/pilot'){
    if(!reachable)return r.fulfill({status:403,body:''});
    frames.push(r.request().postDataJSON());
    return r.fulfill({json:{mode,tick:frames.length,action:'idle',face:'happy',guard:'normal',speed:0,allowed:0,angles:[0,0,0],position:[0,0,0],contacts:[true,true,true,true],names:['FL','FR','BL','BR'].flatMap(leg=>['hip','thigh','knee'].map(j=>leg+' '+j)),joints:[2,38,-76,-2,38,-76,2,38,-76,-2,38,-76],scan:Array.from({length:90},(_,i)=>3.4+Math.sin(i/6)),terrain:'level',station:0}});
   }
   return r.fulfill({path:__dirname+(path==='/'?'/index.html':path)});
  });
  page.setDefaultTimeout(3000);
  await page.goto('http://bori.test/#mock');
  await page.waitForTimeout(150);
  assert.equal(saved,0);
  reachable=true;
  await page.waitForSelector('#link.online');
  await page.waitForTimeout(100);
  assert.equal(saved,1);
  assert(frames.every(f=>!f.enabled));
  await page.reload();
  await page.waitForSelector('#link.online');
  assert.equal(await page.innerText('#enable'),'Enable');
  assert.equal(images,0);
  await page.waitForSelector('#dog[data-ready=true]',{timeout:15000});
  const canvas=page.locator('#dog'), rect=await canvas.boundingBox();
  const before=await canvas.screenshot();
  await page.mouse.move(rect.x+rect.width/2,rect.y+rect.height/2);
  await page.mouse.down();await page.mouse.move(rect.x+65,rect.y+80);await page.mouse.up();
  await page.waitForTimeout(150);assert(!before.equals(await canvas.screenshot()));
  await canvas.dblclick();
  await page.click('#link');
  await page.waitForSelector('#scanPair:visible');
  await page.waitForSelector("#update:visible");
  await page.screenshot({path:'/tmp/bori-pair-ui.png'});
  await page.click('#close');
  await page.click('#webcam');
  await page.waitForSelector('#hp:visible');
  for(const [width,height] of [[390,844],[360,640],[320,548],[720,314],[844,390]]){
   await page.setViewportSize({width,height});
   const d=await page.locator('#hp').boundingBox();
   assert(d.height>=height*.25);
   await page.click('#expand');
   assert((await page.locator('#hp').boundingBox()).height>=height-90);
   assert((await page.locator('#stop').boundingBox()).y<height-40);
   await page.click('#expand');
  }
  await page.setViewportSize({width:390,height:844});
  await page.click('#webcam');
  await page.waitForTimeout(250);
  assert.equal(off,1);
  const stopped=images;
  await page.waitForTimeout(180);
  assert.equal(images,stopped);
  await page.click('#enable');
  await page.click('#mic');
  assert.equal(await page.getAttribute('#mic','aria-pressed'),'true');
  await page.evaluate(()=>{window.voiceReady(listening);window.boriSpeech(listening,'Bori sit down.','')});
  await page.waitForTimeout(150);
  assert(frames.some(f=>f.action==='sit'));
  await page.evaluate(()=>{listening=89;window.boriSpeech(89,'Stop','');window.boriSpeech(89,'Jump','')});
  await page.waitForTimeout(100);
  assert(!frames.at(-1).enabled&&!frames.some(f=>f.action==='jump'));
  await page.click('#enable');
  await page.getByText('Run',{exact:true}).click();
  const pad=await page.locator('.pad').first().boundingBox();
  await page.mouse.move(pad.x+pad.width/2,pad.y+10);await page.mouse.down();
  await page.waitForTimeout(130);assert(frames.some(f=>f.axes[0]===1&&f.speed==='Run'));
  await page.mouse.up();await page.waitForTimeout(100);assert.equal(frames.at(-1).axes[0],0);
  await capture('drive');
  await page.click('text=Skills');await page.click('text=Dance');await page.waitForTimeout(130);
  assert.equal(frames.filter(f=>f.action==='dance').length,1);
  await capture('skills');
  await page.click('text=Sensors');await page.waitForSelector('#joints div');await capture('sensors');
  await page.click('text=Skills');
  for(const [m,label] of [['course','Balance'],['look','Look around'],['twist','Rest / rise']]){
   mode=m;await page.getByText(label,{exact:true}).waitFor();
  }
  await page.click('text=Drive');
  await page.waitForSelector('#mode:text("twist")');
  for(const [label,dir] of [['Twist left',1],['Twist right',-1]]){
    const box=await page.getByText(label,{exact:true}).boundingBox();
    await page.mouse.move(box.x+10,box.y+10);await page.mouse.down();await page.waitForTimeout(140);
    assert.deepEqual(frames.at(-1).axes,[0,dir,-dir]);
    await page.mouse.up();await page.waitForTimeout(100);
    assert.deepEqual(frames.at(-1).axes,[0,0,0]);
  }
  await page.click('#stop');await page.waitForTimeout(80);assert(!frames.at(-1).enabled);
  await page.click('text=Drive');await page.setViewportSize({width:844,height:390});
  await page.waitForTimeout(200);await capture('twist');
  mode='pilot';await page.locator('.speed').waitFor();
  for(const [width,height] of [[360,640],[390,720],[390,844],[320,548],[720,314],[650,273],[844,350],[844,390]]){
   await page.setViewportSize({width,height});
   const fits=await page.evaluate(()=>{
    const bounds=s=>document.querySelector(s).getBoundingClientRect();
    const stop=bounds('#stop'),pad=bounds('.pad');
    const model=bounds('#dog'),nav=bounds('nav'),speed=bounds('.speed');
    const ordered=model.bottom<=nav.top && nav.bottom<=speed.top && speed.bottom<=stop.top;
    return ordered && model.height>=innerHeight*.24 && document.documentElement.scrollWidth<=innerWidth &&
      stop.bottom<=innerHeight-8 && stop.right<=innerWidth && pad.bottom<=innerHeight-8 &&
      (pad.right<=bounds('#enable').left || pad.bottom<=bounds('footer').top);
   });
   assert(fits,'Controls overlap or clip at '+width+'x'+height);
  }
  assert.deepEqual(errors,[]);console.log('Mobile browser checks passed');
 }finally{await browser.close()}
})();
