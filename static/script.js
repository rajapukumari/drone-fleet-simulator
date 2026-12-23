/* =========================================================================
   script.js — front-end for the Drone Fleet Mission Planning Simulator
   Talks to the Flask API, renders the map on <canvas>, drives the controls.
   ========================================================================= */

const WORLD = { w: 100, h: 100 };
const SENSOR = {
  optical: { label: 'Optical' },
  thermal: { label: 'Thermal' },
  lidar:   { label: 'LiDAR' },
  any:     { label: 'Any' },
};

const state = {
  data: null,          // latest payload from the server
  view: 'optimized',   // 'optimized' | 'baseline'
  mode: 'idle',
  anim: { t: 0, playing: false, max: 0 },
};

const canvas = document.getElementById('map');
const g = canvas.getContext('2d');
const SCALE = canvas.width / WORLD.w;
const px = v => v * SCALE;

const el = id => document.getElementById(id);
const btnPlay = el('btnPlay');
const btnView = el('btnView');
const mapStatus = el('mapStatus');

let replanTimer = null;

/* ---------------------------------------------------------------- helpers */
function priorityColor(p){
  return ['#64748b','#60a5fa','#facc15','#fb923c','#ef4444'][Math.max(1,Math.min(5,p))-1];
}
function fmt(v, unit, digits){
  if(v===null || v===undefined || !isFinite(v)) return '∞';
  return v.toFixed(digits===undefined?1:digits) + (unit||'');
}
const pct = v => (v*100).toFixed(0)+'%';

async function api(path, body, method){
  // API actions such as reset/re-plan/scenario are POST endpoints even when
  // they do not need a request body. Keep GET for read-only requests.
  const httpMethod = method || (body !== undefined ? 'POST' : 'GET');
  const opts = { method: httpMethod };
  if(body !== undefined){
    opts.headers = {'Content-Type':'application/json'};
    opts.body = JSON.stringify(body);
  }
  const res = await fetch(path, opts);
  if(!res.ok){
    let msg = 'Request failed ('+res.status+')';
    try{ const j = await res.json(); if(j.error) msg = j.error; }catch(e){}
    throw new Error(msg);
  }
  return res.json();
}

/* ---------------------------------------------------------------- actions */
async function loadState(){
  applyData(await api('/api/state'));
}
async function doReplan(){
  setStatus('Planning…');
  applyData(await api('/api/replan', undefined, 'POST'));
}
async function doReset(){
  setStatus('Resetting world…');
  const data = await api('/api/reset', undefined, 'POST');
  // Reset the client-side view as well as the server-side world.
  state.view = 'optimized';
  btnView.innerHTML = 'View: Optimised &#10227;';
  state.mode = 'idle';
  document.querySelectorAll('.tool').forEach(b =>
    b.classList.toggle('active', b.dataset.mode === 'idle'));
  canvas.style.cursor = 'crosshair';
  applyData(data);
  setStatus('World reset to the original sample scenario.');
}
async function doScenario(){
  const data = await api('/api/scenario', undefined, 'POST');
  applyData(data);
}
function scheduleReplan(){
  clearTimeout(replanTimer);
  replanTimer = setTimeout(()=>{ doReplan().catch(showError); }, 200);
}
function showError(e){ setStatus('Error: ' + e.message); }
function setStatus(t){ mapStatus.textContent = t; }

function applyData(data){
  const oldScenario = el('conflictSummary').querySelector('.scenario');
  if(oldScenario) oldScenario.remove();
  state.data = data;
  state.anim.t = 0;
  state.anim.playing = false;
  btnPlay.innerHTML = '&#9654; Play routes';
  computeTimeline();
  render();
  updatePanels();
  if(data.scenario) showScenarioReport(data.scenario);
}

function computeTimeline(){
  const routes = currentRoutes();
  state.anim.max = routes.reduce(
    (m, r) => Math.max(m, (r.time||0) + (r.delay||0)), 0);
}

/* --------------------------------------------------------------- rendering */
function currentRoutes(){
  if(!state.data) return [];
  return state.view === 'baseline'
    ? state.data.result.baseline.routes
    : state.data.result.resolved.routes;
}
function currentConflictList(){
  if(!state.data) return [];
  return state.view === 'baseline'
    ? (state.data.result.baseline.metrics.conflictList || [])
    : state.data.result.resolved.before.list;
}

function render(){
  if(!state.data) return;
  const world = state.data.world;

  // background + grid
  g.fillStyle = '#0a0f1a'; g.fillRect(0,0,canvas.width,canvas.height);
  g.strokeStyle = 'rgba(60,90,140,0.18)'; g.lineWidth = 1;
  for(let x=0;x<=WORLD.w;x+=10){ g.beginPath(); g.moveTo(px(x),0); g.lineTo(px(x),canvas.height); g.stroke(); }
  for(let y=0;y<=WORLD.h;y+=10){ g.beginPath(); g.moveTo(0,px(y)); g.lineTo(canvas.width,px(y)); g.stroke(); }

  // no-fly zones
  for(const z of world.zones){
    g.fillStyle='rgba(239,68,68,0.16)'; g.strokeStyle='rgba(239,68,68,0.65)'; g.lineWidth=2;
    g.beginPath();
    if(z.type==='circle') g.arc(px(z.x), px(z.y), z.r*SCALE, 0, Math.PI*2);
    else g.rect(px(z.x), px(z.y), z.w*SCALE, z.h*SCALE);
    g.fill(); g.stroke();
  }

  // routes
  for(const r of currentRoutes()) drawRoute(r);

  // conflicts
  for(const c of currentConflictList()){
    const x=px(c.x), y=px(c.y);
    g.strokeStyle='#ef4444'; g.lineWidth=2.5;
    g.beginPath(); g.arc(x, y, world.minSep*SCALE, 0, Math.PI*2); g.stroke();
    g.fillStyle='#ef4444'; g.font='bold 16px sans-serif'; g.textAlign='center'; g.textBaseline='middle';
    g.fillText('!', x, y);
  }

  // tasks
  const assignment = state.data.result.assignment;
  const droneByName = {};
  for(const d of world.drones) droneByName[d.name] = d;
  for(const t of world.tasks){
    const droneName = assignment[t.id];
    const covered = !!droneName;
    drawTask(t, covered ? (droneByName[droneName] || {}).color : '#64748b');
  }

  // depot
  const dx=px(world.depot.x), dy=px(world.depot.y);
  g.fillStyle='#22c55e'; g.fillRect(dx-7,dy-7,14,14);
  g.fillStyle='#04170b'; g.font='bold 10px sans-serif'; g.textAlign='center'; g.textBaseline='middle';
  g.fillText('H', dx, dy+1);

  // moving drone markers
  for(const r of currentRoutes()) drawDroneMarker(r, state.anim.t);

  // legend
  g.fillStyle='rgba(10,15,26,0.75)'; g.fillRect(6, canvas.height-58, 320, 52);
  g.strokeStyle='#25324a'; g.strokeRect(6, canvas.height-58, 320, 52);
  g.textAlign='left'; g.textBaseline='middle'; g.fillStyle='#8fa1bd'; g.font='11px sans-serif';
  g.fillText('Shapes = sensor need (● optical ▲ thermal ■ lidar ◆ any)', 14, canvas.height-45);
  g.fillText('Ring color = assigned drone  •  ! = separation conflict', 14, canvas.height-27);
}

function drawRoute(r){
  if(!r.feasible || !r.poly || r.poly.length<2) return;
  g.beginPath();
  g.moveTo(px(r.poly[0][0]), px(r.poly[0][1]));
  for(let i=1;i<r.poly.length;i++) g.lineTo(px(r.poly[i][0]), px(r.poly[i][1]));
  g.strokeStyle=r.color; g.lineWidth=3; g.globalAlpha=0.85; g.stroke(); g.globalAlpha=1;
  g.setLineDash([6,6]); g.strokeStyle='rgba(255,255,255,0.25)'; g.lineWidth=1; g.stroke();
  g.setLineDash([]);
}

function drawTask(t, ringColor){
  const x=px(t.x), y=px(t.y);
  const col=priorityColor(t.priority);
  const r=6 + t.priority*0.9;
  g.beginPath();
  if(t.sensor==='thermal'){ g.moveTo(x,y-r); g.lineTo(x+r,y+r); g.lineTo(x-r,y+r); g.closePath(); }
  else if(t.sensor==='lidar'){ g.rect(x-r,y-r,2*r,2*r); }
  else if(t.sensor==='any'){ g.moveTo(x,y-r); g.lineTo(x+r,y); g.lineTo(x,y+r); g.lineTo(x-r,y); g.closePath(); }
  else { g.arc(x,y,r,0,Math.PI*2); }
  g.fillStyle=col; g.globalAlpha=0.9; g.fill(); g.globalAlpha=1;
  g.strokeStyle='#0a0f1a'; g.lineWidth=1.5; g.stroke();

  g.beginPath(); g.arc(x,y,r+3,0,Math.PI*2);
  g.strokeStyle=ringColor; g.lineWidth=2; g.stroke();

  g.fillStyle='#e6edf7'; g.font='bold 10px sans-serif'; g.textAlign='center'; g.textBaseline='middle';
  g.fillText(t.id, x, y+1);
}

function cumOf(poly){
  const c=[0];
  for(let i=1;i<poly.length;i++)
    c.push(c[i-1] + Math.hypot(poly[i][0]-poly[i-1][0], poly[i][1]-poly[i-1][1]));
  return c;
}
function pointAtDist(poly, cum, d){
  const total=cum[cum.length-1];
  if(d<=0) return poly[0];
  if(d>=total) return poly[poly.length-1];
  let lo=0, hi=cum.length-1;
  while(lo<hi-1){ const mid=(lo+hi)>>1; if(cum[mid]<=d) lo=mid; else hi=mid; }
  const seg=(cum[hi]-cum[lo])||1e-9, f=(d-cum[lo])/seg;
  return [poly[lo][0]+(poly[hi][0]-poly[lo][0])*f, poly[lo][1]+(poly[hi][1]-poly[lo][1])*f];
}
function drawDroneMarker(r, t){
  if(!r.feasible || !r.poly || r.poly.length<2) return;
  const local = t - (r.delay||0);
  if(local<0 || local>r.time) return;
  const cum = cumOf(r.poly);
  const p = pointAtDist(r.poly, cum, local * r.speed);
  const x=px(p[0]), y=px(p[1]);
  g.beginPath(); g.arc(x,y,8,0,Math.PI*2);
  g.fillStyle=r.color; g.fill(); g.strokeStyle='#fff'; g.lineWidth=2; g.stroke();
  g.fillStyle='#0a0f1a'; g.font='bold 9px sans-serif'; g.textAlign='center'; g.textBaseline='middle';
  g.fillText(r.drone, x, y+1);
}

/* ------------------------------------------------------------------- loop */
function tick(){
  if(state.anim.playing && state.data){
    state.anim.t += 0.35;
    if(state.anim.t >= state.anim.max){
      state.anim.t = state.anim.max; state.anim.playing=false; btnPlay.innerHTML='&#9654; Play routes';
    }
    render();
  }
  requestAnimationFrame(tick);
}

/* ----------------------------------------------------------------- panels */
function updatePanels(){
  const d = state.data; if(!d) return;
  const world = d.world, res = d.result;
  const b = res.baseline.metrics, o = res.optimized.metrics, after = res.resolved.after;

  el('metricBig').innerHTML = `
    <div class="metric"><span>Coverage</span><b class="good">${pct(o.coverage)}</b></div>
    <div class="metric"><span>Makespan</span><b>${fmt(o.makespan,'s')}</b></div>
    <div class="metric"><span>Energy</span><b>${fmt(o.energy,'u')}</b></div>
    <div class="metric"><span>Violations</span><b class="${o.violations?'bad':'good'}">${o.violations}</b></div>
    <div class="metric"><span>Conflicts (resolved)</span><b class="${after.count?'warn':'good'}">${res.resolved.before.count} → ${after.count}</b></div>
    <div class="metric"><span>Planner runtime</span><b>${fmt(res.optimized.runtime,' ms',0)}</b></div>`;

  const rows = [
    ['Priority-weighted coverage', pct(b.coverage), pct(o.coverage)],
    ['Makespan (completion time)', fmt(b.makespan,'s'), fmt(o.makespan,'s')],
    ['Total energy use',           fmt(b.energy,'u'),   fmt(o.energy,'u')],
    ['Constraint violations',      b.violations,        o.violations],
    ['Separation conflicts',       b.conflicts,         o.conflicts],
    ['Conflicts after resolution', b.conflicts,         after.count],
    ['Tasks covered',              b.covNum+'/'+world.tasks.length, o.covNum+'/'+world.tasks.length],
  ];
  let html = '<tr><th>Objective</th><th>Baseline (greedy)</th><th>Optimised (MO-EA)</th></tr>';
  for(const [n,gv,ov] of rows) html += `<tr><td>${n}</td><td class="num">${gv}</td><td class="num">${ov}</td></tr>`;
  el('cmpTable').innerHTML = html;

  el('plannerNote').innerHTML =
    `Optimised planner: MO evolutionary search — ${res.optimized.population} individuals × ` +
    `${res.optimized.generations} generations in ${res.optimized.runtime.toFixed(0)} ms. ` +
    `Baseline = greedy nearest-task.`;

  // conflicts
  const before = res.resolved.before, applied = res.resolved.applied;
  el('conflictSummary').innerHTML =
    `<div>Detected conflicts (optimised plan): <b class="${before.count?'bad':'good'}">${before.count}</b>
     &nbsp;|&nbsp; after resolution: <b class="${after.count?'warn':'good'}">${after.count}</b></div>
     ${applied.length ? `<div class="muted" style="margin-top:4px">Resolution applied:
       ${applied.map(a=>`<span class="pill">${a.drone} hold +${a.delay}s</span>`).join(' ')}</div>` : ''}`;

  const cl = el('conflictList');
  if(before.list.length===0){
    cl.innerHTML = '<li class="good">No separation / overlap conflicts. ✓</li>';
  } else {
    cl.innerHTML = before.list.map(c=>{
      const unresolved = after.list.some(x=>x.a===c.a&&x.b===c.b);
      return `<li><b>${c.a} ↔ ${c.b}</b> — min dist ${c.dist}u at t=${c.time}s ` +
             (unresolved?'<span class="bad">[unresolved]</span>':'<span class="good">[resolved by hold]</span>') + '</li>';
    }).join('');
  }

  // drones
  el('dronePanel').innerHTML = world.drones.map((dr,i)=>{
    const r = res.optimized.routes[i] || {tasks:[], taskIds:[], feasible:true, length:0, time:0};
    const nT = (r.taskIds||[]).length;
    const util = dr.range>0 ? Math.min(1, (r.length||0)/dr.range) : 0;
    const ok = (nT===0) || r.feasible;
    return `<div class="drone-row">
      <div class="row">
        <span class="dot" style="background:${dr.color}"></span>
        <b>${dr.name}</b>
        <span class="pill">${SENSOR[dr.sensor]?SENSOR[dr.sensor].label:dr.sensor}</span>
        <span class="muted">v=${dr.speed}u/s</span>
        <span class="muted">range=${dr.range.toFixed(0)}u</span>
        <span class="muted" style="margin-left:auto">${nT} task(s)</span>
      </div>
      <div class="row">
        <span class="muted" style="flex:0 0 64px">Battery</span>
        <input type="range" min="10" max="100" value="${dr.battery}" data-batt="${dr.name}">
        <span style="flex:0 0 44px;text-align:right" data-battlabel="${dr.name}">${dr.battery}%</span>
      </div>
      <div class="small ${ok?'':'bad'}">
        Route ${fmt(r.length,'u')} / range ${dr.range.toFixed(0)}u &nbsp;·&nbsp; ${(util*100)|0}% of range
        &nbsp;·&nbsp; time ${fmt(r.time,'s')} ${ok?'':' <span class="bad">[range exceeded]</span>'}
      </div>
    </div>`;
  }).join('');

  el('dronePanel').querySelectorAll('input[data-batt]').forEach(input=>{
    input.addEventListener('input', e=>{
      const lab = el('dronePanel').querySelector(`[data-battlabel="${e.target.dataset.batt}"]`);
      if(lab) lab.textContent = e.target.value + '%';
    });
    input.addEventListener('change', e=>{
      api('/api/battery', { name:e.target.dataset.batt, battery:+e.target.value })
        .then(applyData).catch(showError);
    });
  });

  // tasks
  const assign = res.assignment;
  const droneByName = {}; for(const dr of world.drones) droneByName[dr.name]=dr;
  el('taskPanel').innerHTML = '<ul class="clean">' + world.tasks.map(t=>{
    const dn = assign[t.id];
    const tag = dn
      ? `<span class="pill" style="border-color:${droneByName[dn].color};color:${droneByName[dn].color}">${dn}</span>`
      : '<span class="pill">unassigned</span>';
    return `<li>
      <span class="dot" style="background:${priorityColor(t.priority)};display:inline-block;vertical-align:middle"></span>
      <b>${t.id}</b> · P${t.priority} · ${SENSOR[t.sensor]?SENSOR[t.sensor].label:t.sensor}
      <span class="muted">(${t.x},${t.y})</span>
      <span class="task-actions">
        ${tag}
        <button type="button" class="delete-task" data-delete-task="${t.id}"
          aria-label="Delete task ${t.id}" title="Delete ${t.id}">🗑 Delete</button>
      </span>
    </li>`;
  }).join('') + '</ul>';

  el('taskPanel').querySelectorAll('[data-delete-task]').forEach(button=>{
    button.addEventListener('click', async ()=>{
      const taskId = button.dataset.deleteTask;
      if(!window.confirm(`Delete task ${taskId}? This will recalculate drone assignments and routes.`)) return;
      button.disabled = true;
      setStatus(`Deleting ${taskId} and re-planning…`);
      try{
        const data = await api('/api/task/delete', { id: taskId });
        state.anim.t = 0;
        state.anim.playing = false;
        btnPlay.innerHTML = '&#9654; Play routes';
        applyData(data);
        setStatus(`${taskId} deleted. Drone assignments and routes updated.`);
      }catch(error){
        button.disabled = false;
        showError(error);
      }
    });
  });

  setStatus(`View: ${state.view} · plan ready in ${res.optimized.runtime.toFixed(0)} ms · ` +
            `coverage ${pct(o.coverage)}, conflicts ${res.resolved.before.count}→${after.count}.`);
}

function showScenarioReport(sc){
  const box = el('conflictSummary');
  const b = sc.before;
  const a = state.data.result.optimized.metrics;
  const div = document.createElement('div');
  div.className = 'scenario';
  div.innerHTML =
    `<b>Judge scenario applied</b><br>+ Urgent inspection point (P5) &nbsp; + new blocked zone<br>
     <b>Before:</b> coverage ${pct(b.coverage)}, makespan ${fmt(b.makespan,'s')},
       energy ${fmt(b.energy,'u')}, violations ${b.violations}, conflicts ${b.conflicts}<br>
     <b>After:</b> coverage ${pct(a.coverage)}, makespan ${fmt(a.makespan,'s')},
       energy ${fmt(a.energy,'u')}, violations ${a.violations}, conflicts ${state.data.result.resolved.before.count}
     <span class="muted">(tasks reallocated &amp; routes redrawn)</span>`;
  box.prepend(div);
  setStatus('Re-planned after adding an urgent task and blocking a route. Compare before/after above.');
}

/* --------------------------------------------------------------- controls */
document.querySelectorAll('.tool').forEach(btn=>{
  btn.addEventListener('click', ()=>{
    document.querySelectorAll('.tool').forEach(b=>b.classList.remove('active'));
    btn.classList.add('active');
    state.mode = btn.dataset.mode;
    canvas.style.cursor = state.mode==='idle' ? 'crosshair' : 'copy';
    setStatus(state.mode==='task' ? 'Click on the map to add a task.'
      : state.mode==='block' ? 'Drag on the map to create a blocked (no-fly) zone.'
      : 'Select tool active.');
  });
});

el('btnReplan').addEventListener('click', ()=>doReplan().catch(showError));
el('btnReset').addEventListener('click', ()=>doReset().catch(showError));
el('btnScenario').addEventListener('click', ()=>doScenario().catch(showError));

btnView.addEventListener('click', ()=>{
  state.view = state.view==='optimized' ? 'baseline' : 'optimized';
  btnView.innerHTML = 'View: ' + (state.view==='optimized' ? 'Optimised &#10227;' : 'Baseline &#10227;');
  state.anim.t = 0; state.anim.playing = false; btnPlay.innerHTML='&#9654; Play routes';
  computeTimeline(); render(); updatePanels();
});

btnPlay.addEventListener('click', ()=>{
  if(state.anim.playing){ state.anim.playing=false; btnPlay.innerHTML='&#9654; Play routes'; }
  else{
    if(state.anim.t >= state.anim.max) state.anim.t = 0;
    state.anim.playing = true; btnPlay.innerHTML='&#10074;&#10074; Pause';
  }
});

/* ------------------------------------------------------ canvas interaction */
let dragStart=null, dragCur=null;
function worldPoint(e){
  const r = canvas.getBoundingClientRect();
  return { x:(e.clientX-r.left)/r.width*WORLD.w, y:(e.clientY-r.top)/r.height*WORLD.h };
}
canvas.addEventListener('mousedown', e=>{
  if(state.mode==='block'){ dragStart=worldPoint(e); dragCur=dragStart; }
});
canvas.addEventListener('mousemove', e=>{
  if(state.mode==='block' && dragStart){
    dragCur=worldPoint(e); render();
    const x=Math.min(dragStart.x,dragCur.x), y=Math.min(dragStart.y,dragCur.y);
    const w=Math.abs(dragCur.x-dragStart.x), h=Math.abs(dragCur.y-dragStart.y);
    g.fillStyle='rgba(239,68,68,0.25)'; g.strokeStyle='#ef4444'; g.lineWidth=2;
    g.fillRect(px(x),px(y),w*SCALE,h*SCALE); g.strokeRect(px(x),px(y),w*SCALE,h*SCALE);
  }
});
canvas.addEventListener('mouseup', e=>{
  const p = worldPoint(e);
  if(state.mode==='task'){
    api('/api/task', {
      x:p.x, y:p.y,
      priority:+el('newPriority').value,
      sensor:el('newSensor').value,
    }).then(applyData).catch(showError);
  } else if(state.mode==='block' && dragStart){
    const x=Math.min(dragStart.x,p.x), y=Math.min(dragStart.y,p.y);
    const w=Math.abs(p.x-dragStart.x), h=Math.abs(p.y-dragStart.y);
    if(w>3 && h>3) api('/api/zone', {type:'rect',x,y,w,h}).then(applyData).catch(showError);
    dragStart=null; dragCur=null; render();
  }
});

/* -------------------------------------------------------------------- boot */
loadState().catch(showError);
tick();
