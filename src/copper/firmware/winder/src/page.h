#pragma once

// Self-contained control panel served directly from ESP32 flash.
static const char PAGE[] PROGMEM = R"WINDER_PAGE(
<!doctype html>
<html lang="ru">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>Катушка · ESP32</title>
<style>
:root{color-scheme:dark;--bg:#101317;--panel:#1a1f26;--line:#303944;--text:#edf2f7;--muted:#9da9b7;--accent:#5cc8a1;--warn:#f0b35d;--danger:#ed6b6b}
*{box-sizing:border-box}body{margin:0;background:linear-gradient(145deg,#101317,#171d24);font:16px system-ui,-apple-system,Segoe UI,sans-serif;color:var(--text);min-height:100vh}main{max-width:760px;margin:auto;padding:20px 16px 34px}h1{font-size:26px;margin:0 0 4px}h2{font-size:17px;margin:0 0 14px}.sub{color:var(--muted);margin:0 0 20px}.card{background:var(--panel);border:1px solid var(--line);border-radius:16px;padding:17px;margin:12px 0;box-shadow:0 8px 26px #0002}.status{display:flex;align-items:center;gap:9px;color:var(--muted);font-size:14px}.dot{width:9px;height:9px;border-radius:50%;background:var(--warn)}.dot.ok{background:var(--accent)}.metrics{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}.metric{border:1px solid var(--line);border-radius:12px;padding:12px}.metric span{display:block;color:var(--muted);font-size:13px}.metric b{font-size:26px;line-height:1.3}.controls{display:grid;grid-template-columns:1fr 1fr;gap:10px}.controls button{min-height:72px;font-size:19px}.button-row{display:flex;flex-wrap:wrap;gap:9px}button,input{font:inherit}button{border:1px solid var(--line);border-radius:11px;background:#252d37;color:var(--text);padding:11px 15px;cursor:pointer;touch-action:none}button:hover{filter:brightness(1.13)}button:active,.hold.active{transform:translateY(1px);background:#354454}.hold.left{border-color:#6484b0}.hold.right{border-color:#58a88d}.stop{background:#562d34;border-color:#a34e58}.primary{background:#245d52;border-color:#3a967f}.field{display:flex;align-items:center;gap:9px;margin:10px 0}.field label{color:var(--muted);flex:1}.field input{width:130px;padding:9px;border:1px solid var(--line);border-radius:9px;background:#10151a;color:var(--text)}small,.hint{color:var(--muted);font-size:13px}.notice{min-height:21px;color:var(--muted);margin-top:11px}.notice.error{color:var(--danger)}@media(min-width:620px){.metrics{grid-template-columns:repeat(4,1fr)} }
.field{flex-wrap:wrap}.metric{min-width:0}.metric b{overflow-wrap:anywhere}button:disabled{opacity:.5}.hold{user-select:none}@media(max-width:420px){.field label{flex:1 0 100%}.field input{width:100px}} </style>
</head>
<body><main>
<h1>Катушка</h1><p class="sub">Ручное управление и настройка положения по энкодеру</p>
<div class="card"><div class="status"><i id="dot" class="dot"></i><span id="status">Подключение…</span></div><div class="metrics" style="margin-top:14px"><div class="metric"><span>Тики</span><b id="ticks">—</b></div><div class="metric"><span>Цель</span><b id="target">—</b></div><div class="metric"><span>Режим</span><b id="mode">—</b></div><div class="metric"><span>Скорость</span><b id="speedRead">—</b></div></div><small id="channels">A — · B — · ошибок —</small></div>
<div class="card"><h2>Поворот</h2><div class="controls"><button class="hold left" data-dir="left">◀ Влево<br><small>удерживайте</small></button><button class="hold right" data-dir="right">Вправо ▶<br><small>удерживайте</small></button></div><div class="button-row" style="margin-top:10px"><button class="stop" id="stop">■ Стоп</button><button id="run" class="primary">До цели</button></div><div class="field"><label for="speed">Скорость, %</label><input id="speed" type="number" min="10" max="50" step="1" inputmode="numeric"><button id="setSpeed">Применить</button></div></div>
<div class="card"><h2>Цель и счётчик</h2><div class="field"><label for="goal">Целевые тики</label><input id="goal" type="number" step="1" inputmode="numeric"><button id="saveGoal">Сохранить</button></div><div class="button-row"><button id="capture">Записать текущие тики</button><button id="zero">Сбросить в 0</button></div><p class="hint">Поверните вал кнопками, затем запишите показание как целевое. Значение сохраняется во flash ESP32.</p></div>
<div class="notice" id="notice"></div>
<div id="detail" role="status"></div></main>
<script>
const el = id => document.getElementById(id);
const dirs = [...document.querySelectorAll('.hold')];
let state = null, online = false, action = null, sending = false;
let speedDirty = false, goalDirty = false;
function notice(message, error=false) {
  el('notice').textContent = message;
  el('notice').className = error ? 'notice error' : 'notice';
}
async function cmd(op, epoch, v) {
  const body = new URLSearchParams({op,epoch});
  if (v !== undefined) body.set('v',v);
  const r = await fetch('/api/cmd',{method:'POST',headers:{'X-Winder':'1'},body,signal:AbortSignal.timeout ? AbortSignal.timeout(1500) : undefined});
  if(!r.ok) throw Error(await r.text());
}
function release() {
  dirs.forEach(b=>b.classList.remove('active'));
  if(action) clearInterval(action.timer);
  action=null;
}
function stop() {
  release();
  cmd('stop',0).then(()=>notice('Остановлено'),e=>notice(e.message,true));
}
async function start(op, button) {
  if(action){ stop(); return; }
  if(!online || state.mode!=='idle') return;
  const active={epoch:state.epoch,op,started:false};
  action=active;
  button?.classList.add('active');
  try {
    await cmd(op,active.epoch);
    if(action!==active) return;
    active.started=true;
    let pending=false;
    active.timer=setInterval(async ()=>{
      if(pending || action!==active) return;
      pending=true;
      try {await cmd('pulse',active.epoch);}
      catch(e){if(action===active) release();}
      finally{pending=false;}
    },160);
  } catch(e){if(action===active){release();notice(e.message,true);}}
}
async function setting(op,v) {
  if(sending || action) return;
  sending=true;
  try {
    const current=await fetch('/api/state',{cache:'no-store'}).then(r=>r.json());
    await cmd(op,current.epoch,v);
    if(op==='save'||op==='capture') goalDirty=false;
    if(op==='speed') speedDirty=false;
    notice('Готово');
  }
  catch(e){notice(e.message,true);}
  finally{sending=false;}
}
async function poll(){
  try{
    const r=await fetch('/api/state',{cache:'no-store',signal:AbortSignal.timeout ? AbortSignal.timeout(1500) : undefined});
    if(!r.ok)throw Error();
    const s=await r.json(); state=s;online=true;
    if(action?.started && action.epoch!==s.epoch) release();
    el('status').textContent='ESP32 на связи';el('dot').className='dot ok';
    el('ticks').textContent=s.ticks;el('target').textContent=s.target??'—';
    el('mode').textContent=({idle:'Ожидание',manual:'Вручную',target:'До цели'})[s.mode];
    el('speedRead').textContent=s.speed+'%';
    el('channels').textContent='A '+s.a+' · B '+s.b+' · ошибок '+s.invalid;
    el('detail').textContent=s.note||'';
    if(!goalDirty && document.activeElement!==el('goal'))el('goal').value=s.target??'';
    if(!speedDirty && document.activeElement!==el('speed'))el('speed').value=s.speed;
  }catch(e){online=false;el('status').textContent='Нет связи';el('dot').className='dot';if(action)stop();}
  for(const id of ['speed','goal','setSpeed','saveGoal','capture','zero','run']) el(id).disabled=!online||state.mode!=='idle'||(id==='run'&&state.target===null);
  for(const b of dirs)b.disabled=!online;
  setTimeout(poll,230);
}
dirs.forEach(b=>{
  b.addEventListener('pointerdown',e=>{e.preventDefault();if(e.button!==0)return;b.setPointerCapture(e.pointerId);start(b.dataset.dir,b);});
  for(const ev of ['pointerup','pointercancel','lostpointercapture']) b.addEventListener(ev,()=>{if(action?.op===b.dataset.dir)stop();});
  b.addEventListener('contextmenu',e=>e.preventDefault());
  b.addEventListener('keydown',e=>{if([' ','Enter'].includes(e.key)){e.preventDefault();if(!e.repeat)start(b.dataset.dir,b);}});
  b.addEventListener('keyup',e=>{if([' ','Enter'].includes(e.key)&&action?.op===b.dataset.dir)stop();});
});
el('run').onclick=()=>start('run');
el('stop').onclick=stop;
el('zero').onclick=()=>setting('zero');
el('capture').onclick=()=>setting('capture');
el('goal').oninput=()=>goalDirty=true;
el('speed').oninput=()=>speedDirty=true;
el('saveGoal').onclick=()=>setting('save',el('goal').value);
el('setSpeed').onclick=()=>setting('speed',el('speed').value);
function abandon(){if(action)stop();}
window.addEventListener('blur',abandon);
window.addEventListener('pagehide',abandon);
document.addEventListener('visibilitychange',()=>{if(document.hidden)abandon();});
poll();
</script></body></html>
)WINDER_PAGE";
