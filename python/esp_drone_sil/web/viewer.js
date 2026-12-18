import * as T from 'three';
import {OrbitControls} from './vendor/three/OrbitControls.js';
import {makeAircraft} from './aircraft.js';
import {landscape} from './landscape.js';
import {sample, bounds} from './replay.js';
import {request, setupDesign} from './design.js';

const $ = id => document.getElementById(id);
const renderer = new T.WebGLRenderer({canvas:$('scene'), antialias:true});
renderer.setPixelRatio(Math.min(window.devicePixelRatio,2));
const scene = new T.Scene();
const {sky,align} = landscape(scene);
const camera = new T.PerspectiveCamera(45,1,.45,4500);
const orbit = new OrbitControls(camera,renderer.domElement);
orbit.enablePan = false;
orbit.minDistance = 1.25;
orbit.maxDistance = 250;
orbit.maxPolarAngle = Math.PI*.83;
orbit.enabled = false;
const {plane,animate} = makeAircraft();
scene.add(plane);
const shadow = new T.Mesh(new T.CircleGeometry(1,32),new T.MeshBasicMaterial({
  color:0x101822,transparent:true,opacity:.35,depthWrite:false
}));
shadow.rotation.x = -Math.PI/2;
scene.add(shadow);
const route = new T.Group();
scene.add(route);
const ctx = $('track').getContext('2d');
const rad = Math.PI/180;
const up = new T.Vector3(0,1,0);
const cyan = '#65f4dc', amber = '#ffca73';
let flight, extent, trail, estimate, cameraMode = 'chase';
let playing = false, time = 0, duration = 0, previous = 0, dirty = true;

function resize() {
  const {clientWidth:w,clientHeight:h} = renderer.domElement;
  renderer.setSize(w,h,false);
  camera.aspect = w/h;
  camera.updateProjectionMatrix();
  dirty = true;
}
new ResizeObserver(resize).observe(renderer.domElement);
resize();

function buildRoute() {
  align(flight);
  $('phase').hidden = !flight.phases;
  $('altitudePlot').hidden = !flight.phases;
  $('phaseSelect').replaceChildren(...(flight.phases || []).map(event=>
    new Option(event.name+' · '+clock(event.time),event.time)));
  for (const mesh of route.children) {
    mesh.geometry.dispose();
    mesh.material.dispose();
  }
  route.clear();
  const s = flight.series;
  function line(points,color,dashed=false) {
    const material = dashed ? new T.LineDashedMaterial({color,dashSize:4,gapSize:3}) :
                              new T.LineBasicMaterial({color});
    const mesh = new T.Line(new T.BufferGeometry().setFromPoints(points), material);
    if (dashed) mesh.computeLineDistances();
    route.add(mesh);
    return mesh;
  }
  function path(prefix,color) {
    const points = s.timeSec.map((_,i) => new T.Vector3(
      s[prefix+'Pe'][i], -s[prefix+'Pd'][i]+(flight.phases ? .3 : 0), -s[prefix+'Pn'][i]));
    return line(points,color);
  }
  trail = path('true',cyan);
  estimate = path('est',amber);
  const corners = flight.waypoints.map(([n,e,h]) => new T.Vector3(e,h,-n));
  if (corners.length) line([new T.Vector3(0,-s.truePd[0],0), ...corners],0xffffff,true);
  for (const p of corners) {
    const marker = new T.Mesh(new T.OctahedronGeometry(2.2),new T.MeshBasicMaterial({color:0xff713b}));
    marker.position.copy(p);
    route.add(marker);
    line([p,new T.Vector3(p.x,0,p.z)],0xffb18a,true);
  }
}

function moveCamera(f) {
  const p = plane.position;
  // Keep the depth buffer precise enough to resolve runway markings at altitude.
  const near = cameraMode === 'map' ? 45 : .45;
  if (camera.near !== near) {
    camera.near = near;
    camera.updateProjectionMatrix();
  }
  scene.fog.density = cameraMode==='map' ? Math.min(.00083,.25/extent.size) : .00083;
  if (cameraMode === 'map') {
    const height = extent.size*1.85/Math.min(1,camera.aspect) + extent.altitude + 30;
    camera.far = Math.max(4500,height+100);
    camera.updateProjectionMatrix();
    camera.position.set(extent.east,height,-extent.north);
    camera.up.set(0,0,-1);
    camera.lookAt(extent.east,0,-extent.north);
    // Enlarge the UAV in overview only so it remains visible at mission scale.
    plane.scale.setScalar(extent.size/23);
    return;
  }
  plane.scale.setScalar(flight.span/1.5);
  camera.up.copy(up);
  if (cameraMode === 'chase') {
    const offset = new T.Vector3(.83,.62,2.38)
      .multiplyScalar(Math.max(1,1.42/camera.aspect)*plane.scale.x)
      .applyAxisAngle(up,-f.trueYawDeg*rad);
    camera.position.copy(p).add(offset);
    camera.lookAt(p.x,p.y+.08,p.z);
  } else {
    camera.position.sub(orbit.target).add(p);
    orbit.target.copy(p);
    orbit.update();
  }
  camera.position.y = Math.max(.45,camera.position.y);
}

function drawTrack(f) {
  const s = flight.series, scale = 274/extent.size;
  const x = e => 210+(e-extent.east)*scale;
  const y = n => 170-(n-extent.north)*scale;
  ctx.clearRect(0,0,420,340);
  ctx.fillStyle = '#ffffff08';
  ctx.fillRect(0,0,420,340);
  ctx.strokeStyle = '#ffffff16';
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let i=10;i<420;i+=40) {
    ctx.moveTo(i,0); ctx.lineTo(i,340);
    ctx.moveTo(0,i); ctx.lineTo(420,i);
  }
  ctx.stroke();
  ctx.fillStyle = '#c9dfef';
  ctx.font = 'bold 22px Segoe UI';
  ctx.textAlign = 'center';
  ctx.fillText('N',24,34);
  ctx.beginPath();
  ctx.setLineDash([9,7]);
  ctx.moveTo(x(0),y(0));
  for (const [n,e] of flight.waypoints) ctx.lineTo(x(e),y(n));
  ctx.strokeStyle = '#d5e6f4a8';
  ctx.lineWidth = 3;
  ctx.stroke();
  ctx.setLineDash([]);
  function plot(prefix,color) {
    ctx.beginPath();
    for (let i=0;i<=f.index;i+=4) ctx.lineTo(x(s[prefix+'Pe'][i]),y(s[prefix+'Pn'][i]));
    ctx.lineTo(x(f[prefix+'Pe']),y(f[prefix+'Pn']));
    ctx.strokeStyle = color;
    ctx.lineWidth = 4;
    ctx.stroke();
  }
  plot('true',cyan);
  if (estimate.visible) plot('est',amber);
  flight.waypoints.forEach(([n,e],i) => {
    ctx.beginPath();
    ctx.arc(x(e),y(n),16,0,Math.PI*2);
    ctx.fillStyle = i<f.navWpReached ? cyan : '#edf4f9';
    ctx.fill();
    ctx.fillStyle = '#102335';
    ctx.fillText(i+1,x(e),y(n)+7);
  });
  ctx.save();
  ctx.translate(x(f.truePe), y(f.truePn));
  ctx.rotate(f.trueYawDeg*rad);
  ctx.fillStyle = '#ff8045';
  ctx.strokeStyle = '#122333';
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(0,-22); ctx.lineTo(15,17); ctx.lineTo(0,11); ctx.lineTo(-15,17);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();
  ctx.restore();
}

function drawAltitude(f) {
  const plot = $('altitudePlot').getContext('2d');
  const s = flight.series;
  const x = t=>10+400*t/duration;
  const y = d=>132+90*d/Math.max(1,extent.altitude);
  plot.clearRect(0,0,420,146);
  plot.fillStyle = '#c9dfef';
  plot.font = '22px Segoe UI';
  plot.fillText('Altitude · m',10,24);
  plot.textAlign = 'right';
  plot.fillText('Peak '+extent.altitude.toFixed(1),410,24);
  plot.textAlign = 'left';
  plot.strokeStyle = '#ffffff30';
  plot.lineWidth = 2;
  plot.beginPath();
  for (const phase of flight.phases) {
    plot.moveTo(x(phase.time),36);
    plot.lineTo(x(phase.time),132);
  }
  plot.stroke();
  plot.beginPath();
  for (let i=0;i<s.timeSec.length;i+=5) plot.lineTo(x(s.timeSec[i]),y(s.truePd[i]));
  plot.strokeStyle = cyan;
  plot.lineWidth = 4;
  plot.stroke();
  plot.fillStyle = '#ff8753';
  plot.beginPath();
  plot.arc(x(f.timeSec),y(f.truePd),8,0,Math.PI*2);
  plot.fill();
}

function clock(seconds) {
  const t = Math.floor(seconds);
  return [Math.floor(t/60), t%60].map(v=>String(v).padStart(2,'0')).join(':');
}

function draw() {
  const f = sample(flight.series,time);
  animate(f,flight.limits,flight.phases ? flight.span/1.5 : 0);
  moveCamera(f);
  shadow.visible = !!flight.phases && f.truePd > -6 && cameraMode !== 'map';
  if (shadow.visible) {
    shadow.position.set(f.truePe-f.truePd*.45,.19,-f.truePn-f.truePd*.25);
    shadow.scale.set(flight.span*.4,flight.span*.19,1);
    shadow.rotation.z = f.trueYawDeg*rad;
    shadow.material.opacity = .42*(1+f.truePd/6);
  }
  sky.position.copy(camera.position);
  trail.geometry.setDrawRange(0,f.index+1);
  estimate.geometry.setDrawRange(0,f.index+1);
  estimate.visible = $('estimate').checked;
  renderer.render(scene,camera);
  drawTrack(f);
  if (flight.phases) drawAltitude(f);
  $('speed').textContent = f.trueAirspeedMps.toFixed(1);
  $('alt').textContent = (-f.truePd).toFixed(1);
  $('roll').textContent = f.trueRollDeg.toFixed(1)+'°';
  $('pitch').textContent = f.truePitchDeg.toFixed(1)+'°';
  $('heading').textContent = String(Math.round(f.trueYawDeg+360)%360).padStart(3,'0')+'°';
  $('climb').textContent = (-f.trueVd).toFixed(1);
  $('throttle').textContent = Math.round(f.actThrottle*100)+'%';
  $('progress').textContent = flight.waypoints.length ? f.navWpReached+' / '+flight.waypoints.length : '';
  $('seek').value = time;
  $('time').textContent = clock(time);
  const phase = flight.phases?.findLast(event=>event.time<=time);
  if (phase) $('phaseSelect').value = phase.time;
  $('notice').textContent = phase ? (phase.name==='Ground contact' ? 'Unexpected ground contact' : '') :
    f.truePd >= 0 ? 'Ground contact' :
    flight.groundTime <= time ? 'Ground contact earlier in this run' :
    cameraMode==='orbit' ? 'Drag to rotate · Scroll to zoom' : '';
}

function setPlaying(value) {
  playing = value;
  previous = performance.now();
  $('playIcon').setAttribute('d',playing?'M6 4h4v16H6zm8 0h4v16h-4z':'M6 4v16l14-8z');
  $('play').setAttribute('aria-label',playing?'Pause':'Play');
  $('status').textContent = playing?'Replaying':time>=duration?'Replay complete':'Paused';
  dirty = true;
}

async function loadFlight(settings=flight?.settings) {
  const old = flight;
  const wasPlaying = playing;
  playing = false;
  $('notice').textContent = 'Running simulation…';
  $('status').textContent = 'Simulating';
  const controls = document.querySelectorAll('header button,header select,main button,main select,main input');
  controls.forEach(el=>el.disabled=true);
  try {
    flight = await request('/api/'+$('mission').value+'/'+$('feedback').value,settings);
    extent = bounds(flight);
    const s = flight.series;
    extent.altitude = -Math.min(...s.truePd);
    flight.groundTime = s.timeSec[s.truePd.findIndex(d=>d>=0)] ?? Infinity;
    time = 0;
    duration = s.timeSec.at(-1);
    $('seek').max = duration;
    $('duration').textContent = clock(duration);
    buildRoute();
    setPlaying(true);
  } catch (error) {
    flight = old;
    if (old) {
      $('mission').value = old.scenario;
      $('feedback').value = old.feedback;
      setPlaying(wasPlaying);
    } else {
      $('status').textContent = 'Unavailable';
    }
    if ($('setup').open) throw error;
    $('notice').textContent = error.message;
    if (old) window.alert(error.message);
  } finally {
    controls.forEach(el=>el.disabled=!flight);
    $('mission').disabled = $('feedback').disabled = false;
  }
}

function tick(now) {
  if (flight && (playing || dirty)) {
    if (playing) {
      time = Math.min(duration,time+Math.max(0,now-previous)*Number($('rate').value)/1000);
      if (time>=duration) setPlaying(false);
    }
    previous = now;
    draw();
    dirty = false;
  }
  requestAnimationFrame(tick);
}

for (const button of document.querySelectorAll('[data-camera]')) {
  button.onclick = () => {
    if (cameraMode===button.dataset.camera) return;
    cameraMode = button.dataset.camera;
    orbit.enabled = cameraMode==='orbit';
    if (orbit.enabled) {
      camera.up.copy(up);
      orbit.target.copy(plane.position);
      const offset = new T.Vector3(1.7,.98,1.6).multiplyScalar(Math.max(1,1.1/camera.aspect)*flight.span/1.5);
      camera.position.copy(plane.position).add(offset);
      orbit.update();
    }
    for (const b of document.querySelectorAll('[data-camera]')) b.setAttribute('aria-pressed',b===button);
    dirty = true;
  };
}
orbit.addEventListener('change',()=>dirty=true);
$('mission').onchange = $('feedback').onchange = () => loadFlight();
$('phaseSelect').onchange = () => { time = Number($('phaseSelect').value); setPlaying(false); };
setupDesign(()=>flight,()=>{
  const wasPlaying = playing;
  setPlaying(false);
  return ()=>setPlaying(wasPlaying);
},loadFlight);
$('estimate').onchange = ()=>dirty=true;
$('seek').oninput = () => { time = Number($('seek').value); setPlaying(false); };
$('play').onclick = () => {
  if (time>=duration) time=0;
  setPlaying(!playing);
};
$('restart').onclick = () => { time=0; setPlaying(true); };
window.addEventListener('keydown',event=>{
  if (flight && event.code==='Space' && event.target===document.body) {
    event.preventDefault();
    $('play').click();
  }
});
if (new URLSearchParams(location.search).get('flight')==='runway') $('mission').value='runway';
loadFlight();
requestAnimationFrame(tick);
