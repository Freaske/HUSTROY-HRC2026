#pragma once

constexpr char TEST_PAGE[] = R"HTML(<!doctype html>
<html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>HUSTROY · Test xe</title><style>
*{box-sizing:border-box}
body{font:15px/1.4 system-ui,-apple-system,sans-serif;background:#eef3f0;color:#143025;margin:0}
main{max-width:40rem;margin:auto;padding:.9rem .9rem 2rem}
header{display:flex;justify-content:space-between;align-items:center;gap:.6rem;margin:.2rem 0 .9rem}
h1{font-size:1.3rem;margin:0;letter-spacing:-.01em}
.pill{font:700 .78rem/1 system-ui,sans-serif;padding:.38rem .65rem;border-radius:99px;background:#d9e5de;color:#2e4a3d;white-space:nowrap}
.pill.run{background:#cfe8ff;color:#0e478a}.pill.ok{background:#d4f3e2;color:#115e39}.pill.err{background:#fde2e1;color:#991b1b}
section,form{padding:.85rem;background:#fff;border:1px solid #c9d9cf;border-radius:.65rem;margin:0 0 .85rem}
h2{font-size:.95rem;margin:0 0 .6rem;color:#1e4737}
label,strong{display:block;font-weight:700;margin-bottom:.35rem}
input,button{font:inherit;border-radius:.4rem}
input{width:100%;padding:.5rem .55rem;border:1px solid #7f9d91;background:#f8fbf9;color:#143025}
button{padding:.55rem .7rem;border:1px solid #356552;background:#e6f4ee;color:#143025;font-weight:600;cursor:pointer;touch-action:manipulation}
button:active{transform:scale(.98)}
button.pri{background:#185d43;border-color:#185d43;color:#fff}
button.stop{background:#b42328;color:#fff;border-color:#b42328}
.buttons{display:flex;flex-wrap:wrap;gap:.45rem}
.buttons button{flex:1 1 auto;min-width:5.2rem}
.bits{display:grid;grid-template-columns:repeat(5,1fr);gap:.45rem;margin-bottom:.65rem}
.bit{border:1px solid #c3d5cb;background:#f4f8f5;border-radius:.5rem;padding:.45rem .2rem;text-align:center}
.bit small{display:block;font-size:.72rem;color:#527063;font-weight:700}
.bit b{display:block;font:700 1.25rem/1.2 ui-monospace,monospace;color:#527063}
.bit.on{background:#122d22;border-color:#122d22}.bit.on small{color:#9fd8be}.bit.on b{color:#5ef2a8}
.telem{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:.4rem .6rem;font-size:.86rem}
.telem div{background:#f5f9f6;border:1px solid #dce8e1;border-radius:.4rem;padding:.38rem .55rem;display:flex;justify-content:space-between;gap:.4rem}
.telem span{color:#4d6b5e}.telem b{font-family:ui-monospace,monospace}
.telem b.rev{color:#b42328}.telem b.bump{color:#b45309}
.tune-grid{display:grid;gap:.55rem}
.tune-row{display:grid;grid-template-columns:1fr auto;gap:.4rem;align-items:end;padding-bottom:.5rem;border-bottom:1px solid #e7efe9}
.tune-row:last-child{border-bottom:0;padding-bottom:0}
.tune-label{font-size:.86rem;font-weight:700;margin-bottom:.25rem}
.tune-label span{font-weight:500;color:#4f6b5e;font-size:.78rem}
.step-box{display:grid;grid-template-columns:2.4rem minmax(0,1fr) 2.4rem auto;gap:.35rem;align-items:center}
.step-box input{text-align:center;font-family:ui-monospace,monospace;font-weight:700}
.step-box button{padding:.5rem .55rem;min-width:2.4rem}
.hint{font-size:.82rem;color:#496659;margin:.45rem 0 0}
p,pre{margin:.5rem 0 0}
pre{white-space:pre-wrap;overflow-wrap:anywhere;font:12px/1.4 ui-monospace,monospace;background:#f4f8f5;padding:.55rem;border-radius:.4rem;border:1px solid #dce8e1}
.raw-row{display:flex;gap:.45rem}.raw-row input{flex:1}
</style></head><body><main>
<header>
  <h1>HUSTROY · Test xe</h1>
  <span id="conn" class="pill">Đang kết nối</span>
</header>

<section aria-label="Cảm biến 5 mắt TCRT5000">
  <h2>Cảm biến TCRT5000 (S1 → S5)</h2>
  <div class="bits" id="bits">
    <div class="bit"><small>S1</small><b>0</b></div>
    <div class="bit"><small>S2</small><b>0</b></div>
    <div class="bit"><small>S3</small><b>0</b></div>
    <div class="bit"><small>S4</small><b>0</b></div>
    <div class="bit"><small>S5</small><b>0</b></div>
  </div>
  <div class="telem">
    <div><span>Trạng thái</span><b id="t-line">—</b></div>
    <div><span>Sai số e</span><b id="t-err">0.00</b></div>
    <div><span>PWM L / R</span><b id="t-pwm">0 / 0</b></div>
    <div><span>Vận tốc L / R</span><b id="t-vel">0.00 / 0.00 m/s</b></div>
    <div><span>Gờ giảm tốc</span><b id="t-bump">Tắt</b></div>
    <div><span>Bánh răng</span><b id="t-gear">Bình thường</b></div>
    <div><span>Chế độ</span><b id="t-mode">—</b></div>
    <div><span>Mã dừng</span><b id="t-stop">—</b></div>
  </div>
</section>

<section aria-label="Điều khiển">
  <div class="buttons">
    <button data-cmd="MODE LINE_FOLLOW">Bám line</button>
    <button data-cmd="MODE SENSOR_TEST">Cảm biến</button>
    <button data-cmd="ARM">ARM</button>
    <button class="pri" data-cmd="GO">GO</button>
    <button class="stop" data-cmd="STOP">STOP</button>
    <button data-cmd="DISARM">DISARM</button>
  </div>
</section>

<section aria-label="Chỉnh nhanh thông số">
  <h2>Chỉnh nhanh thông số</h2>
  <div class="tune-grid">
    <div class="tune-row">
      <div><div class="tune-label">KP <span>Độ nhạy PID</span></div>
      <div class="step-box"><button type="button" data-step="kp:-1">-</button><input id="kp" type="number" step="0.5" min="0" max="1000"><button type="button" data-step="kp:1">+</button><button type="button" data-set="KP:kp">Gửi</button></div></div>
    </div>
    <div class="tune-row">
      <div><div class="tune-label">KI <span>Tích phân / khử sai số tĩnh</span></div>
      <div class="step-box"><button type="button" data-step="ki:-0.05">-</button><input id="ki" type="number" step="0.01" min="0" max="1000"><button type="button" data-step="ki:0.05">+</button><button type="button" data-set="KI:ki">Gửi</button></div></div>
    </div>
    <div class="tune-row">
      <div><div class="tune-label">KD <span>Giảm rung / D</span></div>
      <div class="step-box"><button type="button" data-step="kd:-0.2">-</button><input id="kd" type="number" step="0.1" min="0" max="1000"><button type="button" data-step="kd:0.2">+</button><button type="button" data-set="KD:kd">Gửi</button></div></div>
    </div>
    <div class="tune-row">
      <div><div class="tune-label">SPD <span>Tốc độ nền</span></div>
      <div class="step-box"><button type="button" data-step="spd:-5">-</button><input id="spd" type="number" step="1" min="1" max="250"><button type="button" data-step="spd:5">+</button><button type="button" data-set="SPD:spd">Gửi</button></div></div>
    </div>
    <div class="tune-row">
      <div><div class="tune-label">PIVOT <span>Tốc độ cua 90° / bánh răng R18.2</span></div>
      <div class="step-box"><button type="button" data-step="pivot:-5">-</button><input id="pivot" type="number" step="1" min="1" max="250"><button type="button" data-step="pivot:5">+</button><button type="button" data-set="PIVOT:pivot">Gửi</button></div></div>
    </div>
    <div class="tune-row">
      <div><div class="tune-label">BUMP <span>Tốc độ leo gờ giảm tốc</span></div>
      <div class="step-box"><button type="button" data-step="bump:-5">-</button><input id="bump" type="number" step="1" min="1" max="250"><button type="button" data-step="bump:5">+</button><button type="button" data-set="BUMP:bump">Gửi</button></div></div>
    </div>
  </div>
  <div class="buttons" style="margin-top:.7rem">
    <button type="button" class="pri" id="apply-all">Áp dụng tất cả</button>
    <button type="button" id="load-get">Đọc từ xe</button>
    <button type="button" data-cmd="SAVE">Lưu Flash</button>
  </div>
  <p class="hint">Xe phải ở trạng thái STOP mới đổi thông số hoặc SAVE.</p>
</section>

<form id="cmd-form"><label for="command">Lệnh trực tiếp</label>
<div class="raw-row"><input id="command" maxlength="63" autocapitalize="characters" autocomplete="off" placeholder="TRIM=-5, FF=..., LIMIT=..., AUTO"><button type="submit">Gửi</button></div>
<p id="reply" role="status"></p></form>

<section><strong>Log trực tiếp</strong><pre id="log">Đang kết nối…</pre></section>

<script>
const $=q=>document.querySelector(q);
const command=$('#command'),reply=$('#reply'),log=$('#log'),conn=$('#conn');
const bitCells=[...$('#bits').children];
const fields={kp:$('#kp'),ki:$('#ki'),kd:$('#kd'),spd:$('#spd'),pivot:$('#pivot'),bump:$('#bump')};

async function send(value){
  if(!value)return'';
  try{
    const response=await fetch('/command',{method:'POST',headers:{'X-Hustroy-Control':'1'},body:value});
    const text=await response.text();
    reply.textContent=value+' → '+text;
    return text;
  }catch{
    reply.textContent='Mất kết nối với xe';
    return'';
  }
}

function parseGet(text){
  const m=k=>{const r=text.match(new RegExp('\\b'+k+'=([-\\d.]+)'));return r?r[1]:null;};
  if(m('KP'))fields.kp.value=m('KP');
  if(m('KI'))fields.ki.value=m('KI');
  if(m('KD'))fields.kd.value=m('KD');
  if(m('SPD'))fields.spd.value=m('SPD');
  if(m('PIVOT'))fields.pivot.value=m('PIVOT');
  if(m('BUMP'))fields.bump.value=m('BUMP');
  const max=m('MAX');
  if(max){fields.spd.max=max;fields.pivot.max=max;fields.bump.max=max;}
}

async function loadParams(){
  const text=await send('GET');
  if(text)parseGet(text);
}

for(const button of document.querySelectorAll('[data-cmd]')){
  button.onclick=()=>send(button.dataset.cmd);
}
for(const button of document.querySelectorAll('[data-step]')){
  button.onclick=()=>{
    const[id,delta]=button.dataset.step.split(':');
    const input=fields[id];
    const cur=parseFloat(input.value||'0');
    const next=Math.min(parseFloat(input.max||'1000'),Math.max(parseFloat(input.min||'0'),cur+parseFloat(delta)));
    input.value=Number.isInteger(parseFloat(delta))?Math.round(next):Math.round(next*100)/100;
  };
}
for(const button of document.querySelectorAll('[data-set]')){
  button.onclick=()=>{
    const[name,id]=button.dataset.set.split(':');
    const val=fields[id].value.trim();
    if(val)send(name+'='+val);
  };
}
$('#load-get').onclick=loadParams;
$('#apply-all').onclick=async()=>{
  for(const[name,id] of [['KP','kp'],['KI','ki'],['KD','kd'],['SPD','spd'],['PIVOT','pivot'],['BUMP','bump']]){
    const val=fields[id].value.trim();
    if(val)await send(name+'='+val);
  }
};
$('#cmd-form').onsubmit=e=>{e.preventDefault();send(command.value.trim().toUpperCase());};

function updateTelemetry(text){
  const get=k=>{const r=text.match(new RegExp('\\b'+k+'=([^\\s]+)'));return r?r[1]:'';};
  const bits=get('BITS');
  if(bits.length===5){
    for(let i=0;i<5;i++){
      const on=bits[i]==='1';
      bitCells[i].classList.toggle('on',on);
      bitCells[i].querySelector('b').textContent=bits[i];
    }
  }
  const run=get('RUN')==='1',arm=get('ARM')==='1';
  conn.textContent=run?'Đang chạy':arm?'ARMED':'Đã kết nối';
  conn.className='pill '+(run?'run':'ok');
  $('#t-line').textContent=get('LINE')||'—';
  $('#t-err').textContent=get('e')||'0.00';
  const pl=get('PWM_L')||'0',pr=get('PWM_R')||'0';
  const pwmEl=$('#t-pwm');
  pwmEl.textContent=pl+' / '+pr;
  pwmEl.className=(Number(pl)<0||Number(pr)<0)?'rev':'';
  const vl=get('VL')||'0.00',vr=get('VR')||'0.00';
  $('#t-vel').textContent=vl+' / '+vr+' m/s';
  const bumpOn=get('BUMP')==='1';
  const bumpEl=$('#t-bump');
  bumpEl.textContent=bumpOn?'Đang giảm tốc':'Tắt';
  bumpEl.className=bumpOn?'bump':'';
  const gearOn=get('GEAR')==='1';
  const gearEl=$('#t-gear');
  gearEl.textContent=gearOn?'Đang hãm cua':'Bình thường';
  gearEl.className=gearOn?'bump':'';
  $('#t-mode').textContent=get('MODE')||'—';
  $('#t-stop').textContent=get('STOP')||'—';
}

async function refresh(){
  const timeout=new AbortController();
  const deadline=setTimeout(()=>timeout.abort(),1000);
  try{
    const response=await fetch('/log',{cache:'no-store',signal:timeout.signal});
    if(!response.ok)throw Error();
    const text=await response.text();
    log.textContent=text;
    if(text)updateTelemetry(text);
  }catch{
    log.textContent='Mất kết nối với xe';
    conn.textContent='Mất kết nối';
    conn.className='pill err';
  }finally{
    clearTimeout(deadline);
    setTimeout(refresh,100);
  }
}
loadParams();
refresh();
</script></main></body></html>)HTML";
