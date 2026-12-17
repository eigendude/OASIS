################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Self-contained playback, acoustic comparison and independent telemetry."""

PAGE: str = r"""<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Station · Room and rail</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#091623;color:#eaf3f4;font:15px/1.5 system-ui;font-variant-numeric:tabular-nums}
main{max-width:1280px;margin:auto;padding:26px 3vw 70px}header,.flex{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap}
h1{font-size:clamp(28px,4vw,48px);letter-spacing:-.045em;margin:3px 0 14px}h2{font-size:19px;margin:0 0 8px}p{color:#b3c6d2;margin:6px 0}
a,.green,small{color:#65e6c4}small{letter-spacing:.15em;font-weight:650}strong{font-size:22px;display:block}.amber{color:#ffbf71}
.grid,.stats{display:grid;gap:14px;margin:14px 0}.grid{grid-template-columns:1.2fr 1fr}.stats{grid-template-columns:repeat(4,1fr)}
section,article{background:#112637;padding:16px;border:1px solid #263e50;border-radius:14px;min-width:0}
button,select{font:inherit;color:inherit;padding:9px 13px;background:#20394c;border:1px solid #3c5366;border-radius:8px;cursor:pointer}
button:hover,button:focus-visible,select:focus-visible{border-color:#65e6c4}button[aria-pressed=true],button.primary{background:#65e6c4;color:#07202b;border-color:transparent}
nav{display:flex;gap:7px;flex-wrap:wrap;margin:13px 0}video{display:block;width:100%;aspect-ratio:16/9;background:#040c12;border-radius:8px}audio{width:100%}
canvas{display:block;width:100%;cursor:crosshair}#read{min-height:3em;color:#a6fbe4}#notes{font-size:14px}#levels{display:flex;gap:22px;margin:15px 0}#levels b{font-size:27px;display:block}
#events button{padding:7px 10px}#paired{display:grid;grid-template-columns:1fr 1fr;gap:12px}#paired div{border-top:2px solid #8099ac;padding-top:8px}#paired div+div{border-color:#65e6c4}
#paired button{margin:6px 0;width:100%}#music{overflow-wrap:anywhere}#fnotes{color:#ffd099}
details{margin-top:18px}summary{cursor:pointer;color:#65e6c4}table{width:100%;text-align:left}td,th{padding:7px;border-bottom:1px solid #2c4150}
@media(max-width:850px){.grid{grid-template-columns:1fr}.stats{grid-template-columns:1fr 1fr}main{padding:14px}article{padding:11px}strong{font-size:19px}}
</style>
<main><header><div><small>ACLIMA &nbsp; / &nbsp; LEGO AI &nbsp; / &nbsp; STATION</small><h1>Room and rail</h1></div><select id="run" aria-label="Recording"></select></header>
<div class="stats" id="stats"></div>
<div class="grid"><section>
<small>PARKED ROOM &nbsp; / &nbsp; SLIDING DOOR</small>
<h2>Open minus closed</h2><p id="doorSummary"></p>
<nav id="doorButtons"><select id="doorChoice" aria-label="Matched room pair"></select>
<button id="closed">▶ Closed</button><button id="opened">▶ Open</button></nav>
<p id="doorResult"></p></section>
<section><small>WITNESSED PASSES &nbsp; / &nbsp; STATION</small><h2>Train minus parked room</h2>
<div id="motorResults"></div><p>Median paired changes in relative dB. Unadjusted differences include changes in the room and music.</p></section></div>
<nav id="attempts"></nav><nav id="events"></nav>
<div class="grid"><section>
<div class="flex"><h2 id="title"></h2><span id="clock" class="green"></span></div>
<video controls playsinline preload="metadata" id="player"></video>
<nav><button id="start">▶ Start request</button><button id="before">▶ Before motion</button><button id="end">▶ Stop &amp; room</button><button id="all">▶ Full attempt</button></nav>
<div id="read"></div><p id="music"></p><p id="fans"></p><p id="route" class="green"></p><p id="door" class="green"></p><p id="partial" class="amber"></p>
</section>
<section><h2>What rose above the room?</h2>
<div id="paired"><div>Parked room<button id="park">▶ Background</button><p id="a"></p></div><div id="right"><span id="sample">Camera pass</span><button id="test" class="primary">▶ Compare</button><p id="b"></p></div></div>
<div id="levels"></div>
<div class="flex"><small>SPECTRUM &nbsp; / &nbsp; dBFS</small><select id="range" aria-label="Frequency range"><option value="256">0 – 2 kHz</option><option value="768">0 – 6 kHz</option></select></div>
<canvas id="freq" width="720" height="260" aria-label="Room and selected spectra"></canvas>
<p id="fnotes"></p><p id="notes"></p>
</section></div>
<section><div class="flex"><h2>Trajectory and sound</h2><a id="full">Full spectrogram &amp; fingerprint ↗</a></div>
<p id="milestones"></p>
<canvas id="time" width="1200" height="300" aria-label="Synchronized voltage, feeder currents, velocity and whine"></canvas>
<p>Click the timeline to seek. Gaps mean no reliable measurement. Red ticks mark candidate load interruptions. A current change alone cannot prove lost wheel contact.</p>
<p id="contact"></p><p id="cost"></p></section>
<div class="grid"><section><small>NEGATIVE CONTROL &nbsp; / &nbsp; UNATTRIBUTED</small><h2 id="ambiguous"></h2>
<p id="idleNote"></p><button id="idle">▶ Hear the parked peak</button> <button id="idleAB">Inspect spectrum</button>
<audio id="room" src="parked.flac" preload="metadata"></audio>
</section><section><h2>Motor comparison</h2><p id="matches"></p><p id="gain"></p></section></div>
<section><div class="flex"><h2>Air around the recording</h2><a id="history">Sensor journal &amp; gaps ↗</a></div>
<p>90 minutes either side · room recording shaded · gaps left blank. Home Assistant provides an outdoor weather estimate. AirLab eCO₂ is a gas proxy. Direct CO₂ and PM₂.₅ were unavailable at discovery.</p>
<div class="flex"><select id="channel" aria-label="Air channel"></select><span id="value"></span></div>
<canvas id="trend" width="1200" height="155" aria-label="Air readings relative to the recording"></canvas>
<p id="coverage"></p><p id="validation"></p></section>
<section><h2>Evidence by camera approach</h2><div style="overflow:auto"><table><thead><tr><th>Motor / pass</th><th>Travel</th><th>Speed</th><th>Front x</th><th>Broadband Δ</th><th>Whine Δ</th><th>Observed door / air estimate</th><th>Match</th><th>Music</th></tr></thead><tbody id="rows"></tbody></table></div></section>
<details><summary>How to read these observations</summary>
<p>Native 48 kHz mono, fixed step 8. Relative levels at Station only. The microphone rests on the table, with a 10 cm motor-to-surface reference. Panel x is a camera coordinate. Distance, orientation and table vibration vary. No calibrated desk level or RPM follows from these data.</p>
<p>Each comparison uses six disjoint 128 ms Hann windows. The analysis starts about 60 ms after a recorded approach. The traces show median bin amplitude. Broadband is median window RMS. Whine is median power over three FFT bins centered at 976.5625 Hz, corrected for window energy. The dashed marker indicates PWM. A tone can have other sources.</p>
<p id="rule"></p>
<p>Controls are disjoint intervals of zero request and duty, near-zero voltage, paired idle-like load and camera speed below 10 mm/s, plus held-out approved idle sound. Matched controls require the same observed door state, Spotify track, state, active player, app volume, unmuted speaker route and known speaker volume. All seven fan readings must agree within 100 RPM or 10%, with distinct off states. Pairs are within three minutes. The door comparison changes only the observed door criterion. Unadjusted examples favor similar playback metadata then proximity. Air estimates never supply labels. The same control may be reused. Pass counts require motion, drive and a witnessed return. One attempt does not establish general accuracy.</p>
<p>A possible music mask requires continuous matched playback, device, song, volume and route observations, no sustained detection and less than 6 dB rise. This cannot establish causation. Missing metadata stays unknown. The camera may lose sight of the panel while the train is moving. Findings are observational only.</p></details></main>
<script>
const study=/*DATA*/, $=id=>document.getElementById(id), text=(id,value)=>$(id).textContent=value;
const player=$('player'),room=$('room'),fmt=(v,d=1)=>v==null?'—':Number(v).toFixed(d),delta=(a,b)=>a==null||b==null?'—':((a>=b?'+':'')+fmt(a-b)+' dB');
let run,chosen,stopAt=null,roomStop=null,frame=0;
const valid=p=>p.witness&&p.return&&p.powered;
const passes=study.runs.flatMap(r=>r.passes.filter(valid)),known=passes.filter(p=>p.masked!==null);
const stat=(v,k)=>{let a=document.createElement('article'),b=document.createElement('strong');b.textContent=v;a.append(b,k);$('stats').append(a)};
stat(passes.filter(p=>p.hit).length+' / '+passes.length,'Passes with sustained whine');
stat((study.idle_hits+study.runs.reduce((a,r)=>a+r.hits,0))+' / '+(study.held+study.runs.reduce((a,r)=>a+r.controls,0)),'Parked detector hits');
stat(known.length?known.filter(p=>p.masked).length+' / '+known.length:'Unknown','Potential music masks · '+(passes.length-known.length)+' unassessed');
stat(new Set(study.runs.map(r=>r.motor).filter(Boolean)).size,'Motor configurations');
text('rule','Detection requires at least four of six windows above '+fmt(study.threshold)+' dBFS, the first four seconds of the separate idle reference at the 95th percentile plus 6 dB. The remaining idle test intervals are held out.');
text('gain','Common listening gain '+delta(study.gain,0)+'. Original PCM remains unchanged. TV volume is unknown unless independently measured.');
text('ambiguous','Parked peak at '+fmt(study.example.tone_t,3)+' s');
text('idleNote',fmt(study.example.peak)+' dBFS peak near PWM with traction off. '+(study.example.hit?'Detector fired.':'It did not persist long enough to trigger.')+' Source unknown.');
function play(t,end=null){
 room.pause();player.volume=Math.min(1,10**((study.gain-run.gain)/20));stopAt=end;
 player.currentTime=Math.max(0,t);player.play().catch(()=>{});
}
function idle(t,length=1.6){player.pause();room.volume=1;room.currentTime=t;roomStop=t+length;room.play().catch(()=>{})}
room.ontimeupdate=()=>{if(roomStop!==null&&room.currentTime>=roomStop){room.pause();roomStop=null}};
room.onplay=()=>player.pause();player.onplay=()=>room.pause();
$('idle').onclick=()=>idle(study.example.tone_t-.8);
$('idleAB').onclick=()=>select(study.example,false);
$('park').onclick=()=>{if(chosen.doorPair)return hearDoor('closed');if(chosen.background) chosen===study.example?idle(chosen.background.t,.768):play(chosen.background.t,chosen.background.t+.768)};
$('test').onclick=()=>chosen.doorPair?hearDoor('open'):chosen===study.example?idle(chosen.t,.768):play(chosen.t,chosen.t+.768);
$('start').onclick=()=>play(0,(run.motion??run.request??2)+2);
$('all').onclick=()=>play(0);
$('before').onclick=()=>{if(run.early)select(run.early,false);play((run.request??1)-.9,(run.motion??run.stop??run.duration)+.5)};
$('end').onclick=()=>play((run.stop??run.duration)-2.5);
function drawSpectrum(cursor=125){
 const c=$('freq'),g=c.getContext('2d'),max=+$('range').value;
 g.clearRect(0,0,c.width,c.height);g.font='17px system-ui';
 const x=i=>52+649*i/max,y=v=>217-1.85*(v+125);
 for(let db=-120;db<=-20;db+=20){g.fillStyle='#9ab0c0';g.fillText(db,2,y(db)+6);g.fillStyle='#294559';g.fillRect(52,y(db),650,1)}
 for(let i=0;i<=4;i++){g.fillStyle='#b8c8d4';g.fillText(i*max*7.8125/4,42+159*i,247)}
 for(const [clip,color] of [[chosen.background,'#95a8be'],[chosen,'#65e6c4']]){
 if(!clip)continue;g.strokeStyle=color;g.lineWidth=2;g.beginPath();
 for(let i=1;i<=max;i++)g.lineTo(x(i),y(clip.levels[i]));g.stroke()}
 g.strokeStyle='#ffbf71';g.setLineDash([4,5]);g.beginPath();g.moveTo(x(125),8);g.lineTo(x(125),220);g.stroke();g.setLineDash([]);
 g.fillStyle='#ffbf71';g.fillRect(x(cursor)-.5,8,1,212);
 text('fnotes',fmt(cursor*7.8125,2)+' Hz  ·  '+fmt(chosen.levels[cursor])+' dBFS  ·  '+delta(chosen.levels[cursor],chosen.background?.levels[cursor])+' vs room');
}
$('freq').onpointermove=e=>drawSpectrum(Math.max(1,Math.min(+$('range').value,Math.round((e.offsetX*720/$('freq').clientWidth-52)*$('range').value/649))));
$('range').onchange=()=>drawSpectrum();
function select(p,listen=true){
 chosen=p;const bg=p.background;
 text('sample',p.doorPair?'Open room':p===study.example?'Idle peak':run.parked_hits.includes(p)?'Parked hit':p===run.loaded?'Loaded, low motion':p===run.early?'Start response':(p.return?'Pass ':'Approach ')+p.trial);
 text('a',bg?fmt(bg.t,3)+' s · '+fmt(bg.rms)+' dBFS':'Unavailable');
 text('b',fmt(p.t,3)+' s · '+fmt(p.rms)+' dBFS');
 $('park').disabled=!bg;
 $('levels').innerHTML='<div>Broadband<b>'+delta(p.rms,bg?.rms)+'</b></div><div class="green">Whine band<b>'+delta(p.whine,bg?.whine)+'</b></div>';
 text('notes',p.doorPair?'Observed opening · matched parked samples from '+p.background.session+' and '+p.session+'.':p===study.example||run.parked_hits.includes(p)?'Traction off · unattributed.':(p.hit?'Sustained tone. ':'No sustained excess. ')+(p.matched?'Door, playback and seven fans matched. ':'Unadjusted · room match unverified. ')+(p.trial&&!p.return?'Approach only. No confirmed return. ':'')+'Measured '+fmt(p.v,2)+' V · '+fmt(p.station)+' / '+fmt(p.far)+' mA.');
 for(const button of $('events').children)button.setAttribute('aria-pressed',button.sample===p);
 drawSpectrum();if(listen)play(p.t-.55,p.t+2.2);
}
function button(name,p){const b=document.createElement('button');b.textContent=name;b.sample=p;b.onclick=()=>select(p);$('events').append(b)}
const base=document.createElement('canvas');base.width=1200;base.height=300;
function timeline(){
 const g=base.getContext('2d');g.clearRect(0,0,1200,300);g.font='15px system-ui';
 const x=t=>135+1035*t/run.duration;
 for(let p of run.passes){g.fillStyle='#27475b';g.fillRect(x(p.t),10,10,250)}
 for(let [i,k,lo,hi,label,color] of [[0,1,-3,3,'V req / read','#ffbf71'],[0,2,-3,3,'','#65e6c4'],[1,3,0,240,'Station / far mA','#ffbf71'],[1,4,0,240,'','#65e6c4'],[2,5,-160,160,'Camera mm/s','#90bafb'],[3,9,-110,-20,'Whine dBFS','#65e6c4']]){
 let y=10+i*64;g.fillStyle='#bed0df';g.fillText(label,3,y+32);g.fillStyle='#294559';g.fillRect(135,y+55,1035,1);
 g.strokeStyle=color;g.lineWidth=1.5;g.beginPath();let last=-1;
 for(const r of run.timeline){if(r[k]==null)continue;let v=y+52-50*Math.min(1,Math.max(0,(r[k]-lo)/(hi-lo)));if(r[0]-last>.06)g.moveTo(x(r[0]),v);else g.lineTo(x(r[0]),v);last=r[0]}g.stroke()}
 g.fillStyle='#ff6b78';for(const r of run.timeline)if(r[10])g.fillRect(x(r[0]),4,2,258);
 g.fillStyle='#bed0df';for(let i=0;i<=5;i++)g.fillText(fmt(run.duration*i/5)+' s',x(run.duration*i/5)-20,290)
}
$('time').onclick=e=>{stopAt=null;player.currentTime=Math.max(0,(e.offsetX*1200/$('time').clientWidth-135)*run.duration/1035)};
function draw(){
 let t=player.currentTime;
 if(stopAt!==null && t>=stopAt){player.pause();stopAt=null}
 const g=$('time').getContext('2d');g.clearRect(0,0,1200,300);g.drawImage(base,0,0);g.fillStyle='white';g.fillRect(135+t*1035/run.duration,4,2,260);
 let a=0,b=run.timeline.length-1;while(a<b){const mid=(a+b)>>1;if(run.timeline[mid][0]<t)a=mid+1;else b=mid}
 const r=run.timeline[a];text('clock',fmt(t,3)+' s');
 text('read',Math.abs(t-r[0])>.1?'Measurement gap':r[7]+'  ·  '+fmt(r[1],2)+' V requested / '+fmt(r[2],2)+' V measured  ·  '+fmt(r[3])+' / '+fmt(r[4])+' mA ('+r[8]+')  ·  '+fmt(r[5])+' mm/s  ·  x '+fmt(r[6])+' mm  ·  dominant '+fmt(r[11])+' Hz');
 let context={};for(const [u,e] of run.context){if(u>t)break;if(t-u<=(e.kind==='spotify'?5:2))context[e.kind==='fans'?e.host:e.kind]=e}
 let s=context.spotify,o=context.output,d=context.spotify_desktop;
 const path=run.routes.findLast(v=>v[0]<=t)?.[1];
 text('route','Spotify route · '+(s&&(o||path==='Samsung · Spotify Connect')?path??'unknown':'unknown'));
 const door=run.door.find(v=>v[0]<=t&&v[1]>t);
 text('door','Sliding door · observed '+(door?.[2]??'unknown')+' · air estimate '+(door?.[3]??'unknown')+' · '+fmt(run.unknown)+' / '+fmt(run.duration)+' s unknown to air model');
 const sensor=run.air[$('channel').value],point=sensor?.values.findLast(v=>v[0]<=t);
 text('value',point&&t-point[0]<=sensor.ttl?fmt(point[1],2)+' '+sensor.unit+' · '+fmt(t-point[0],0)+' s old':'No fresh reading');

 text('music','Spotify · '+(s?[s.state,s.track,s.artist,s.device,s.progress_ms!=null?s.progress_ms+' ms':'',s.spotify_volume_pct!=null?s.spotify_volume_pct+'% app':''].filter(Boolean).join(' · '):'unknown')+'  /  Mac · '+(o?.name??'unknown')+(o?.internal_volume_pct!=null?' '+fmt(o.internal_volume_pct,0)+'%':'')+(o?.muted?' muted':'')+(d?' · desktop event '+[d.state,d.artist,d.track].filter(Boolean).join(' '):''));
 text('fans','RPM · '+(Object.values(context).filter(e=>e.kind==='fans').map(e=>e.host+' '+Object.entries(e.rpm).map(([k,v])=>k.split('/').pop()+' '+(v==null?'—':Math.round(v))).join(' / ')).join(' · ')||'unknown'));
 if(!player.paused)frame=requestAnimationFrame(draw)
}
player.onplaying=()=>{cancelAnimationFrame(frame);draw()};player.onseeked=()=>{cancelAnimationFrame(frame);draw()};player.onpause=()=>{stopAt=null;cancelAnimationFrame(frame);draw()};
function load(index,trial=null){
 run=study.runs[index];$('run').value=index;player.pause();room.pause();stopAt=null;player.src=run.src;
 player.volume=Math.min(1,10**((study.gain-run.gain)/20));
 run.unknown=run.door.reduce((n,[a,b,o,i])=>n+(i==='unknown'?b-a:0),0);
 text('partial',run.capture_error?'Partial recording · '+run.capture_error+' · missing tail excluded.':'');
 $('history').href=run.id+'/environment.json';$('channel').replaceChildren();
 for(const [k,a] of Object.entries(run.air))$('channel').add(new Option(k+' · '+a.location,k));
 $('channel').value=Object.keys(run.air).find(k=>run.air[k].values.length)||Object.keys(run.air)[0];
 airChart();
 text('title',run.run+'  ·  Motor '+(run.motor||'unknown'));$('full').href=run.id+'/index.html';
 $('events').replaceChildren();
 const best=run.passes.filter(p=>valid(p)&&p.background).sort((a,b)=>(b.whine-b.background.whine)-(a.whine-a.background.whine))[0];
 for(let p of run.passes)button((p===best?'★ ':'')+(valid(p)?'Pass ':'Approach ')+p.trial+'  ·  '+fmt(p.t)+' s',p);
 if(run.early)button('Start response',run.early);if(run.loaded)button('Loaded, low motion',run.loaded);
 for(const p of run.parked_hits)button('Parked hit · '+fmt(p.t)+' s',p);
 text('milestones','Request '+fmt(run.request,3)+' s  ·  first resolved travel '+fmt(run.motion,3)+' s  ·  stop '+fmt(run.stop,3)+' s  ·  '+(run.supervisor??run.reason??'unknown')+' · driver '+(run.reason??'unknown'));
 const o=run.overhead;text('cost','Capture and publication · '+fmt(o.cpu_percent_one_core)+'% of one CPU core · '+fmt(o.submitted_pcm_mbps,3)+' Mbps submitted · '+o.usb_requests+' USB requests · '+fmt(o.archived_bytes_excluding_metadata/1e6,2)+' MB stored');
 const contact=run.timeline.find(r=>r[10]);text('contact',contact?'Load fell toward idle at '+fmt(contact[0],3)+' s. Inspect continuity.':'No load-return flag. Bridge contact is unverified.');if(!run.timeline.some(r=>r[8]==='changed'))text('contact','No established load observed. A missing load cannot identify a failed contact.');if(contact){const btn=document.createElement('button');btn.textContent='▶ Review change';btn.onclick=()=>play(contact[0]-1.5,contact[0]+1.5);$('contact').append(btn)}
 for(const btn of $('attempts').children)btn.setAttribute('aria-pressed',btn.value==index);
 const p=run.passes.find(p=>p.trial===trial)||best||run.loaded||run.early||run.passes[0]||study.example;select(p,false);timeline();draw();
 if(trial!==null)play(p.t-.55,p.t+2.2);else player.currentTime=p===study.example?0:p.t+.25;
}
for(let [i,r] of study.runs.entries()){
 const attempt=document.createElement('button');attempt.value=i;attempt.textContent=r.run+'  ·  '+(r.passes.some(valid)?'Witnessed passes':r.supervisor==='forward_no_progress'?'No forward progress':r.supervisor||r.reason||'Attempt');attempt.onclick=()=>{load(i);if(!r.passes.some(valid))play(0)};$('attempts').append(attempt);
 $('run').add(new Option(r.run+' · Motor '+r.motor+' · '+r.id.slice(0,8),i));
 for(const p of r.passes){
 const tr=document.createElement('tr'),b=document.createElement('button');b.textContent=r.run+' · '+r.motor+' / '+p.trial;b.onclick=()=>load(i,p.trial);tr.insertCell().append(b);
 for(const v of [valid(p)?'Witnessed':'Incomplete',fmt(p.speed)+' mm/s',fmt(p.x)+' mm',delta(p.rms,p.background?.rms),delta(p.whine,p.background?.whine),p.observed+' / '+p.inferred,p.matched?'Matched':'Unadjusted',p.masked==null?'Unknown':p.masked?'Possible mask':'No mask flag'])tr.insertCell().textContent=v;
 $('rows').append(tr)}}
text('matches',study.pairs.map(p=>{let a=study.runs.find(r=>r.id===p.a),b=study.runs.find(r=>r.id===p.b);return a.motor+' pass '+p.first+' vs '+b.motor+' pass '+p.second+' · '+delta(p.delta,0)+' whine'}).join(' / ')||'No matched pair yet. Compare different motors within 10% signed speed and 10 mm at the same camera landmark.');
function airChart(){
 const a=run.air[$('channel').value], c=$('trend'),g=c.getContext('2d'),x=t=>85+(t+5400)*1080/(10800+run.duration);
 g.clearRect(0,0,1200,155);g.font='16px system-ui';g.fillStyle='#365168';g.fillRect(x(0),5,x(run.duration)-x(0),116);
 g.fillStyle='#bed0df';for(const t of [-90,-45,0,45,90])g.fillText(t+' min',x(t*60)-23,147);
 const vals=a.values.map(p=>p[1]),low=Math.min(...vals),high=Math.max(...vals);
 const during=a.values.filter(v=>v[0]>=0&&v[0]<run.duration).length;
 text('coverage',a.sensor+' · '+a.location+' · '+a.values.length+' readings in window · '+during+' timestamped during audio · '+fmt(a.gaps.reduce((s,[a,b])=>s+b-a,0)/60,1)+' min without coverage. Gaps begin after '+a.ttl+' s. Uncollected future time counts as missing.');
 if(!vals.length){g.fillText('No readings in this window',100,60);return}
 const y=v=>high===low?65:110-85*(v-low)/(high-low);
 g.fillText(fmt(high,2),3,26);g.fillText(fmt(low,2),3,112);g.fillText(a.unit,3,71);
 g.strokeStyle=g.fillStyle='#65e6c4';g.beginPath();let prev=-Infinity;
 for(const [t,v] of a.values){if(t-prev<=a.ttl)g.lineTo(x(t),y(v));else g.moveTo(x(t),y(v));g.fillRect(x(t)-2,y(v)-2,4,4);prev=t}g.stroke()
}
$('channel').onchange=()=>{airChart();cancelAnimationFrame(frame);draw()};
const folds=study.validation;
text('validation',folds.length?'Air only · held-out cycles · '+folds.map((f,i)=>'Cycle '+(i+1)+' · open lag '+fmt(f.delay_s.open)+' s · close lag '+fmt(f.delay_s.closed)+' s · '+f.false_transitions+' false transitions · '+fmt(f.unknown_s)+' / '+fmt(f.total_s)+' s unknown').join(' | '):study.cycles+' complete door cycles. At least two are needed for validation. Delays and false transitions are unknown.');
for(const m of study.motors){
 let line=document.createElement('p');line.textContent='Motor '+m.motor+' · '+(m.controlled?'Matched':'All paired')+' '+m.count+'/'+m.total+' · broadband '+delta(m.rms,0)+' · whine '+delta(m.whine,0);
 if(m.count&&m.controlled)line.className='green';$('motorResults').append(line)
}
function doorSummary(){
 const d=study.doors[+$('doorChoice').value];if(!d)return;
 text('doorResult','Broadband '+delta(d.open.rms,d.closed.rms)+' · whine '+delta(d.open.whine,d.closed.whine)+' · same listening gain')
}
function hearDoor(which){
 const d=study.doors[+$('doorChoice').value],p=d[which];
 load(study.runs.findIndex(r=>r.id===p.session));
 select({...d.open,background:d.closed,doorPair:true},false);play(p.t,p.t+.768)
}
for(const [i,p] of study.doors.entries())$('doorChoice').add(new Option('Pair '+(i+1),i));
$('doorButtons').hidden=!study.doors.length;
if(!study.doors.length)$('doorButtons').setAttribute('style','display:none');
$('doorChoice').value=0;$('doorChoice').onchange=doorSummary;
$('closed').onclick=()=>hearDoor('closed');$('opened').onclick=()=>hearDoor('open');
text('doorSummary',study.doors.length?study.doors.length+' matched parked comparisons.':'Unknown · no matched parked clips with observed open and closed states. Air estimates never replace observations.');
doorSummary();
$('run').onchange=()=>load(+$('run').value);load(Math.max(0,study.runs.findIndex(r=>r.passes.some(valid))));
</script></html>"""
