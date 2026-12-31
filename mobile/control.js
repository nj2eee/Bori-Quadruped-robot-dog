'use strict';
const $=s=>document.querySelector(s), all=s=>[...document.querySelectorAll(s)];
const pads=all('.pad'),speeds=all('.speed button'),owners=new Map();
const token=location.hash.slice(1), client=Math.random().toString(36).slice(2);
const android=document.documentElement.dataset.android==='true';
let remembered=false,forgetting=false;
let x=0,y=0,z=0,speed='Slow',enabled=!token,online=false,mode='pilot',seq=0;
let action='',busy=false,last=0,tab=0,tick=-1,advanced=0,reason='',state={};
const stationary=()=>mode==='look'||mode==='twist';
let listening=0,voiceSession=0;
let assist=null;
all('#twistTools button').forEach((button,index)=>{
 button.onpointerdown=e=>{
  if(!enabled||!online||!stationary()||owners.size||assist!==null||state.action==='rest'||e.button!==0)return;
  cancelVoice();button.setPointerCapture(e.pointerId);assist=e.pointerId;
  x=0;y=index===0?1:-1;z=-y;
  pads.forEach((p,i)=>{
   p.classList.add('active');
   p.lastElementChild.style.transform='translateX('+(-.22*p.clientWidth*(i?z:y))+'px)';
  });
  reason='';draw();send();
 };
 button.onpointerup=button.onpointercancel=button.onlostpointercapture=e=>{
  if(assist!==e.pointerId)return;
  clearPads();draw();send(true);
 };
});

$('#mic').hidden=!android;
function cancelVoice(){
 if(!listening)return;
 listening=0;
 $('#mic').setAttribute('aria-pressed','false');
 location.assign('bori:cancel');
}
$('#mic').onclick=()=>{
 if(listening){cancelVoice();reason='Listening canceled';draw();return}
 if(!online||!enabled||owners.size)return;
 listening=++voiceSession;
 $('#mic').setAttribute('aria-pressed','true');
 reason='Preparing offline English…';draw();
 location.assign('bori:listen/'+listening);
};
window.voiceReady=id=>{
 if(listening===id){reason='Listening · Tap again to cancel';draw()}
};
window.boriSpeech=(id,phrase,error)=>{
 if(id!==listening||!listening)return;
 listening=0;$('#mic').setAttribute('aria-pressed','false');
 if(error){reason=error;draw();return}
 const word=phrase.toLowerCase().replace(/[.!?,]/g,'').trim().replace(/^bori +/,'');
 if(word==='stop'){lock('Voice stop · Drive locked');return}
 if(!enabled||!online||owners.size||document.hidden)return;
 const aliases={'stand up':'stand','sit down':'sit','shake hands':'shake','go forward':'forward',
  'go back':'back','backward':'back','move forward':'forward','move back':'back',
  'turn around':'turn 180°','track ball':'track / leave','leave ball':'track / leave',
  'rest':'rest / rise','rise':'rest / rise','look around':'look around'};
 const label=aliases[word]||word;
 const b=all('#actions button').find(el=>el.textContent.toLowerCase()===label);
 if(b&&!b.disabled&&label!=='keep walking'&&label!=='track / leave'){b.click();reason='Heard · '+word}
 else if(b&&label==='track / leave'&&((word==='track ball'&&!state.tracking)||(word==='leave ball'&&state.tracking))){b.click();reason='Heard · '+word}
 else reason='Try a skill name or Stop';
 draw();
};
function draw(){
 $('#mic').disabled=!enabled||!online||!!owners.size||assist!==null;
 all('#twistTools button').forEach(b=>b.disabled=!enabled||!online||state.action==='rest');

 const rates=speed==='Slow'?[8,3,.25]:speed==='Walk'?[16,7,.65]:[x<0||y||z?20:56,9,.8];
 const values=stationary()?[y,0,z]:[x*rates[0],y*rates[1],z*rates[2]];
 all('.stats b').forEach((el,i)=>el.textContent=values[i].toFixed(i===2?2:1));
 $('#state').textContent=!enabled?'Locked':online?state.action:'Practice';
 $('#enable').textContent=enabled?(android?'Lock':'Lock controls'):'Enable';
 $('#enable').disabled=!!token&&!online;
 $('#link').textContent=online?'Connected':token?'Offline':'Pair simulator';
 $('#link').classList.toggle('online',online);
 $('#mode').textContent=online?mode:'Preview';
 $('#hint').textContent=reason||(!token?'Local preview · Open the simulator link to drive':!online?'Waiting for simulator':state.reply||(tab?'STOP locks drive · Tricks may finish':'Release to stop · STOP locks drive'));
 if(stationary()&&online&&enabled&&!reason&&!tab){
  $('#hint').textContent=state.action==='rest'?'Skills → Rest / rise to stand':y*z<0?(y>0?'Twisting left · Release to center':'Twisting right · Release to center'):'Hold a twist button or spread both sticks';
 }
 $('#live').textContent=online?[state.guard,state.speed+' cm/s',state.face,state.ball].filter(v=>v&&v!=='—').join(' · '):'Command preview';
 speeds.forEach(b=>{b.disabled=!!owners.size;b.setAttribute('aria-pressed',b.textContent===speed)});
 all('#actions button').forEach(b=>b.disabled=!enabled||!online||!!owners.size);
}
function clearPads(){
 assist=null;owners.clear();x=y=z=0;
 pads.forEach(p=>{p.classList.remove('active');p.lastElementChild.style.transform=''});
}
function lock(message='Drive locked'){
 cancelVoice();cameraOff();
 enabled=false;clearPads();action='';reason=message;draw();send(true);
}
$('#stop').onclick=()=>lock('Drive stopped · A running trick may finish');
$('#enable').onclick=()=>{if(enabled)return lock();enabled=true;reason='';draw();send()};
speeds.forEach(b=>b.onclick=()=>{speed=b.textContent;draw()});
pads.forEach((p,i)=>{
  function move(e){
    if(owners.get(p)!==e.pointerId) return;
    const r=p.getBoundingClientRect(), radius=r.width*.22;
    let a=(e.clientX-r.left-r.width/2)/radius;
    let b=i||stationary()?0:(e.clientY-r.top-r.height/2)/radius;
    const d=Math.hypot(a,b);
    const scale=d<.1?0:1/Math.max(1,d);
    a*=scale;b*=scale;
    if(Math.abs(a)<.09)a=0;if(Math.abs(b)<.09)b=0;
    if(i) z=-a; else {x=-b;y=-a}
    p.lastElementChild.style.transform='translate('+a*radius+'px,'+b*radius+'px)';
    draw();
  }
  p.onpointerdown=e=>{
    if(assist!==null || !enabled || owners.has(p) || e.button!==0) return;
    cancelVoice();
    p.setPointerCapture(e.pointerId);
    owners.set(p,e.pointerId);
    p.classList.add('active');
    move(e);send();
  };
  p.onpointermove=move;
  p.onpointerup=e=>{
    if(owners.get(p)!==e.pointerId) return;
    owners.delete(p);
    if(i) z=0; else x=y=0;
    p.classList.remove('active');
    p.lastElementChild.style.transform='';
    send();
    draw();
  };
  p.onpointercancel=p.onlostpointercapture=e=>{
    if(owners.get(p)===e.pointerId) lock('Touch interrupted · Drive locked');
  };
});
function page(i){
 cancelVoice();if(i)cameraOff();
 clearPads();action='';tab=i;
 $('main').classList.toggle('secondary',!!i);
 all('nav button').forEach((b,j)=>b.classList.toggle('selected',j===i));
 $('#twistTools').hidden=!!i||!stationary();
 $('.sticks').hidden=!!i;$('.hero+.row').hidden=!!i||stationary();
 $('#skills').hidden=i!==1;$('#sensors').hidden=i!==2;
 draw();send();window.scrollTo(0,0);
}
all('nav button').forEach((b,i)=>b.onclick=()=>page(i));
function group(title,items){
 const label=document.createElement('small');label.textContent=title;
 const row=document.createElement('div');$('#actions').append(label,row);
 for(const [id,name] of Object.entries(items)){
  const b=document.createElement('button');b.textContent=name;
  b.onclick=()=>{cancelVoice();action=id;reason='';send()};row.append(b);
 }
}
function setup(){
 $('#actions').replaceChildren();
 all('.sticks small').forEach((el,i)=>el.textContent=(stationary()?['Front · horizontal','Rear · horizontal']:['Move','Turn'])[i]);
 all('.stats small').forEach((el,i)=>el.textContent=(stationary()?['Front','Neutral','Rear']:['Forward','Strafe','Turn'])[i]);
 all('.stats em').forEach((el,i)=>el.textContent=stationary()?'axis':i===2?'rad/s':'cm/s');
 if(stationary()){
  group('Stationary posture',mode==='look'?{rest:'Rest / rise',replay:'Look around'}:{rest:'Rest / rise'});
 }else{
  group('Posture & tricks',{sit:'Sit',stand:'Stand',shake:'Shake',beg:'Beg',jump:'Jump',dance:'Dance',lookup:'Look up'});
  if(mode==='pilot'){
   group('Ball camera',{stage:'Place ball',track:'Track / leave',around:'Turn 180°'});
   group('OLED expressions',{eyes_rest:'Rest eyes',eyes_wake:'Wake eyes'});
   group('Voice commands',{hello:'Hello',morning:'Morning',listen:'Listen',quiet:'Mute',speak:'Sound on',dead:'Play dead'});
   group('Movement cues',{forward:'Forward',back:'Back',walk:'Keep walking',left:'Turn left',right:'Turn right',strafe_left:'Slide left',strafe_right:'Slide right'});
   if(!android&&window.isSecureContext&&(window.SpeechRecognition||window.webkitSpeechRecognition))group('Phone speech',{mic:'Speak'});
  }else{
   const course={};['5° ramp','12° ramp','8 mm steps','20 mm steps','8° bank'].forEach((v,i)=>{course[i+1]=v;course[i+6]=v+' return'});
   group('Course checkpoints',{...course,11:'Balance',reset:'Reset'});
  }
 }
 $('#about').textContent=stationary()?'Move both sticks horizontally in opposite directions. Release both to center.':mode==='course'?'Select a checkpoint to reposition Bori. Balance runs a stationary platform test.':'Sit, then use Move to crawl. Release the sticks and wait for a steady stance before tricks. Keep walking and tracking continue until stopped. Sound needs audio enabled in Ubuntu.';
 if(!stationary()){
  const guide=document.createElement('details');
  guide.innerHTML='<summary>How to twist</summary><p>Stationary twist needs a separate simulation. Stop Pilot, launch <code>./mobile/start twist</code> with your usual network settings, then reconnect the relay and scan its new code. Enable drive and hold either Twist button. Release to center.</p>';
  $('#actions').append(guide);
 }
 if(android)$('#about').textContent+=' Tap the mic once and say a skill name or Stop. English recognition runs on this phone.';
 if(!token)$('#about').textContent='Preview only. Open the paired simulator link to activate skills. Other launch modes include Course, Twist and Look.';
 const mic=all('#actions button').find(b=>b.textContent==='Speak');
 if(mic)mic.onclick=()=>{
  const rec=new (window.SpeechRecognition||window.webkitSpeechRecognition)();
  rec.lang='en-US';rec.onerror=()=>{reason='Microphone unavailable · Use the buttons';draw()};
  rec.onresult=e=>{
   const word=e.results[0][0].transcript.toLowerCase().replace(/^bori /,'').replace(/[.!?]/g,'').trim();
   if(word==='stop')return lock();
   const b=all('#actions button').find(b=>b!==mic&&b.textContent.toLowerCase()===word);
   if(b&&enabled)b.click();else{reason='Say a button label or Stop';draw()}
  };
  rec.start();
 };
 page(tab);
}
function cells(selector,values){
 $(selector).replaceChildren(...Object.entries(values).map(([name,value])=>{
  const d=document.createElement('div'),label=document.createElement('small');
  label.textContent=name;d.append(label,String(value));return d;
 }));
}
const trail=[];
function telemetry(s){
 const lastPoint=trail.at(-1);
 if(lastPoint&&Math.hypot(lastPoint[0]-s.position[0],lastPoint[1]-s.position[1])>.5)trail.length=0;
 if(!trail.length||Math.hypot(lastPoint[0]-s.position[0],lastPoint[1]-s.position[1])>.01)trail.push(s.position);
 if(trail.length>300)trail.shift();
 if(tab===1){
  $('#camera').hidden=!s.image;
  if(s.image)$('#camera').src='data:image/jpeg;base64,'+s.image;
 }
 if(tab!==2)return;
 const plot=$('#plot').getContext('2d');
 plot.clearRect(0,0,320,150);plot.strokeStyle='#35383d';
 for(let i=0;i<320;i+=25){plot.beginPath();plot.moveTo(i,0);plot.lineTo(i,150);plot.moveTo(0,i);plot.lineTo(320,i);plot.stroke()}
 plot.save();plot.translate(160,75);
 plot.strokeStyle='#ff9855';plot.lineWidth=2;plot.beginPath();
 for(const [px,py] of trail)plot.lineTo((px-s.position[0])*100,-(py-s.position[1])*100);
 plot.stroke();plot.rotate(-s.angles[2]*Math.PI/180);plot.fillStyle='#ff843e';plot.fillRect(-13,-6,26,12);
 plot.fillStyle='#f6f6f6';plot.fillRect(8,-5,4,10);plot.restore();
 cells('#metrics',{'Speed':s.speed+' cm/s','Guard X':s.allowed+' cm/s',Guard:s.guard,Roll:s.angles[0]+'°',Pitch:s.angles[1]+'°',Yaw:s.angles[2]+'°',Feet:s.contacts.map(v=>v?'●':'○').join(' '),Face:s.face,Terrain:s.terrain,'X / m':s.position[0].toFixed(2),'Y / m':s.position[1].toFixed(2),Station:s.station||'Flat'});
 cells('#joints',Object.fromEntries(s.names.map((n,i)=>[n,s.joints[i]+'°'])));
 const c=$('#scan').getContext('2d');c.clearRect(0,0,320,150);
 c.strokeStyle='#444';for(let i=1;i<=4;i++){c.beginPath();c.arc(160,75,17*i,0,7);c.stroke()}
 c.fillStyle='#ff843e';c.fillRect(157,72,6,6);
 c.fillStyle='#83ebcd';s.scan.forEach((v,i)=>{let a=i*2*Math.PI/s.scan.length;if(v<8)c.fillRect(160-Math.sin(a)*v*8.5,75-Math.cos(a)*v*8.5,3,3)});
}
let streaming=false, generation=0, currentFrame, capture;
function expandCamera(large){
 clearPads();
 $('main').classList.toggle('enlarged',large);
 $('#expand').textContent=large?'Back to drive':'Expand';
 draw();send();
}
$('#expand').onclick=()=>expandCamera(!$('main').classList.contains('enlarged'));
function sizeCamera(){
 $('.hero').classList.toggle('streaming',streaming);
 $('main').classList.toggle('watching',streaming);
}
function cameraOff(){
 if(!streaming)return;
 streaming=false;generation++;
 capture?.abort();
 $('#hp').hidden=true;$('#hp').removeAttribute('src');
 if(currentFrame)URL.revokeObjectURL(currentFrame);
 currentFrame=null;
 sizeCamera();$('main').classList.remove('enlarged');
 $('#expand').hidden=true;$('#expand').textContent='Expand';
 $('#webcam').textContent='HP cam · Off';
 $('#webcam').setAttribute('aria-pressed','false');
 fetch('/off',{method:'POST',headers:{'X-Bori':token},keepalive:true}).catch(()=>{});
}
async function frames(id,failures=0){
 if(!streaming||id!==generation)return;
 capture=new AbortController();
 const timer=setTimeout(()=>capture.abort(),1400);
 try{
  const r=await fetch('/frame',{method:'POST',headers:{'X-Bori':token},signal:capture.signal});
  if(!r.ok||!r.headers.get('content-type')?.startsWith('image/jpeg'))throw Error();
  const blob=await r.blob();
  if(id!==generation)return;
  const old=currentFrame;
  currentFrame=URL.createObjectURL(blob);
  $('#hp').src=currentFrame;
  $('#hp').hidden=false;$('#expand').hidden=false;
  $('#webcam').textContent='HP cam · On';
  if(old)URL.revokeObjectURL(old);
  failures=0;
 }catch{
  if(id!==generation)return;
  if(++failures>=3){
   cameraOff();reason='HP camera unavailable · Check USB and relay';draw();return;
  }
 }finally{clearTimeout(timer)}
 setTimeout(()=>frames(id,failures),failures?300:110);
}
$('#webcam').onclick=()=>{
 if(streaming)return cameraOff();
 if(!online){reason='Connect to the simulator first';draw();return}
 streaming=true;reason='';sizeCamera();
 $('#webcam').setAttribute('aria-pressed','true');
 $('#webcam').textContent='Opening…';
 frames(++generation);
};
window.addEventListener('resize',()=>{if(streaming)sizeCamera()});
let locating=android&&!!token&&['8090','8092'].includes(location.port),nextSearch=0;
async function locate(){
 if(performance.now()<nextSearch||busy||forgetting||$('dialog').open)return;
 nextSearch=performance.now()+2000;
 reason='Finding paired simulator…';draw();
 try{
  const response=await fetch('/discover',{method:'POST',headers:{'X-Bori':token}});
  const ip=(await response.text()).trim();
  if(forgetting||$('dialog').open)return;
  if(/^\d{1,3}(\.\d{1,3}){3}$/.test(ip)){
   if(ip!==location.hostname||location.port!=='8092'){
    location.assign('http://'+ip+':8092/#'+token);
    return;
   }
   locating=false;return;
  }
 }catch{}
 if(location.port==='8090')locating=false;
 reason='Searching · Check Wi-Fi and Mac relay';draw();
}
async function send(force=false){
 if(locating){if(!force)locate();return}
 if(forgetting||!token||busy&&!force)return;
 busy=true;
 const id=++seq,cmd=action;action='';
 const body=JSON.stringify({client,seq:id,axes:[x,y,z],enabled,speed,action:cmd});
 const abort=new AbortController(),timer=setTimeout(()=>abort.abort(),400);
 try{
  const r=await fetch('/pilot',{method:'POST',headers:{'X-Bori':token},body,signal:abort.signal,keepalive:force});
  if(id!==seq)return;
  if(!r.ok)throw Error(r.status===409?'Another controller is active':'Check the pairing link');
  const s=await r.json();
  if(id!==seq||!s.mode)return;
  last=performance.now();
  if(s.tick!==tick){advanced=last;tick=s.tick}
  if(last-advanced>500)throw Error('Physics paused');
  const changed=mode!==s.mode||!online;
  state=s;online=true;mode=s.mode;
  if(android&&!remembered&&!forgetting){
   remembered=true;
   fetch('/remember',{method:'POST',headers:{'X-Bori':token}}).catch(()=>{remembered=false});
  }
  if(changed){reason='';setup()}
  telemetry(s);draw();
 }catch(e){
  if(id!==seq)return;
  cancelVoice();cameraOff();
  if(android&&location.port&&['8090','8092'].includes(location.port)&&e.name!=='Error')locating=true;
  online=enabled=false;action='';clearPads();reason=e.name==='Error'?e.message:'Simulator unreachable';draw();
 }finally{clearTimeout(timer);if(id===seq)busy=false}
}
if(android){
 $('#scanPair').hidden=false;
 $('#scanPair').onclick=()=>{lock();location.assign('bori:scan')};
 const update=document.createElement('button');
 update.id='update';update.textContent='Scan update QR';
 update.onclick=()=>{lock();location.assign('bori:update')};
 $('dialog').append(update);
 const forget=document.createElement('button');
 forget.id='forget';
 forget.textContent='Forget simulator';
 forget.onclick=()=>{lock();forgetting=true;location.assign('bori:forget')};
 $('dialog').append(forget);
}
$('#link').onclick=()=>{lock();$('dialog').showModal()};
$('#close').onclick=()=>$('dialog').close();
$('#pair').onclick=()=>{
 try{const u=new URL($('input').value.trim());if(!['http:','https:'].includes(u.protocol)||!u.hash)throw Error();
 if(u.origin===location.origin){
  if(android&&!/^#[A-Za-z0-9_-]{16,128}$/.test(u.hash))throw Error();
  location.hash=u.hash;location.reload();
 }else location.assign(u.href)}
 catch{$('input').placeholder='Paste the full link including #code';$('input').value=''}
};
for(const event of ['blur','pagehide'])window.addEventListener(event,()=>lock());
document.addEventListener('visibilitychange',()=>{if(document.hidden)lock()});
window.addEventListener('keydown',e=>{if(e.code==='Space')lock()});
setInterval(()=>{if(!document.hidden){if(enabled&&token&&performance.now()-last>300)lock('Delayed · Re-enable');send()}},50);
setup();
