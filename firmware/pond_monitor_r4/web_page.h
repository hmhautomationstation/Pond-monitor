// Web UI served by the pond monitor (single page, polls /api/status).
// Stored in flash. Edit freely; keep it free of the sequence )HTML"
#pragma once
const char WEB_PAGE[] = R"HTML(<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Pond Monitor</title>
<style>
:root{--bg:#0f1720;--card:#18232f;--fg:#e6edf3;--mut:#8b9bab;--acc:#3aa6ff;--ok:#2fbf71;--bad:#e5534b}
@media(prefers-color-scheme:light){:root{--bg:#f3f6f9;--card:#fff;--fg:#14202b;--mut:#5b6b7a;--acc:#0b6bcb;--ok:#18804a;--bad:#c62f27}}
body{margin:0;font:15px system-ui,sans-serif;background:var(--bg);color:var(--fg)}
header{padding:14px 16px;font-weight:600;font-size:18px}
header span{font-weight:400;color:var(--mut);font-size:13px;margin-left:8px}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:12px;padding:0 12px 24px}
.c{background:var(--card);border-radius:10px;padding:14px}
h2{margin:0 0 8px;font-size:12px;letter-spacing:.07em;text-transform:uppercase;color:var(--mut)}
.r{display:flex;justify-content:space-between;align-items:center;padding:4px 0;border-bottom:1px solid #8883}
.r b{font-variant-numeric:tabular-nums}
button{background:var(--acc);color:#fff;border:0;border-radius:6px;padding:8px 12px;margin:6px 6px 0 0;font:inherit;cursor:pointer}
button.s{background:#8886;color:var(--fg)}
input{width:84px;padding:5px;border-radius:6px;border:1px solid #8886;background:transparent;color:var(--fg);font:inherit;text-align:right}
.bar{height:10px;border-radius:5px;background:#8883;overflow:hidden;margin-top:10px}.bar i{display:block;height:100%;background:var(--acc);width:0}
.ok{color:var(--ok)}.bad{color:var(--bad)}
#msg{position:fixed;bottom:14px;left:50%;transform:translateX(-50%);background:var(--card);padding:8px 14px;border-radius:8px;display:none;box-shadow:0 2px 10px #0006}
</style></head><body>
<header>Pond Monitor<span id="net"></span></header>
<main>
<div class="c"><h2>Water</h2><div id="w"></div></div>
<div class="c"><h2>Flow &amp; level</h2><div id="f"></div><div class="bar"><i id="lv"></i></div></div>
<div class="c"><h2>Feeder</h2><div id="fd"></div>
<button onclick="cmd('/api/feed')">Feed now</button>
<button class="s" id="fe" onclick="cmd('/api/feeder?enable='+(S.feeder?0:1))"></button><br>
<button class="s" onclick="cmd('/api/jog?dir=1&ms=500')">Jog &#9654;</button>
<button class="s" onclick="cmd('/api/jog?dir=0&ms=500')">Jog &#9664;</button></div>
<div class="c"><h2>Auto-fill</h2><div id="fl"></div>
<button onclick="cmd('/api/fill?cmd=open')">Open valve</button>
<button class="s" onclick="cmd('/api/fill?cmd=close')">Close valve</button>
<button class="s" id="fen" onclick="cmd('/api/fill?cmd='+(S.fillen?'disable':'enable'))"></button></div>
<div class="c"><h2>Settings</h2>
<div class="r">Feed every (hours)<input id="sh" type="number" step="0.25" min="0.25" max="168"></div>
<div class="r">Servo run time (ms)<input id="sm" type="number" step="50" min="100" max="5000"></div>
<div class="r">Start fill below (%)<input id="sl" type="number" min="5" max="90"></div>
<div class="r">Stop fill above (%)<input id="sa" type="number" min="10" max="100"></div>
<button onclick="save()">Save</button></div>
<div class="c"><h2>Recent feeds</h2><div id="lg"></div></div>
</main><div id="msg"></div>
<script>
var S={},first=1;
function $(i){return document.getElementById(i)}
function row(k,v){return '<div class="r"><span>'+k+'</span><b>'+v+'</b></div>'}
function n(v,d,u){return v==null?'--':v.toFixed(d)+(u||'')}
function ago(s){return s<0?'never':s<90?s+' s ago':s<5400?Math.round(s/60)+' min ago':(s/3600).toFixed(1)+' h ago'}
function inn(s){return s<0?'--':s<90?s+' s':s<5400?Math.round(s/60)+' min':(s/3600).toFixed(1)+' h'}
function say(t){var m=$('msg');m.textContent=t;m.style.display='block';setTimeout(function(){m.style.display='none'},2500)}
function cmd(u){fetch(u).then(function(r){return r.json()}).then(function(j){say(j.ok?'Done':(j.error||'Failed'));poll()}).catch(function(){say('No response')})}
function save(){cmd('/api/set?feed_hours='+$('sh').value+'&feed_ms='+$('sm').value+'&fill_low='+$('sl').value+'&fill_high='+$('sa').value)}
function poll(){fetch('/api/status').then(function(r){return r.json()}).then(function(s){S=s;draw(s)}).catch(function(){$('net').textContent='offline'})}
function draw(s){
$('net').textContent=s.net+' '+s.ip+(s.net=='wifi'?' ('+s.rssi+' dBm)':'')+(s.mqtt?' · MQTT up':' · MQTT down');
$('w').innerHTML=row('Temperature',n(s.t,1,' &deg;C'))+row('pH',n(s.ph,2))+row('Dissolved O&#8322;',n(s.do,2,' mg/L'))+row('Turbidity',n(s.ntu,1,' NTU'))+row('TDS',n(s.tds,0,' ppm'))+row('Ammonia',n(s.nh3,3,' mg/L'))+row('Nitrate',n(s.no3,2,' mg/L'));
$('f').innerHTML=row('Filter flow',n(s.ff,1,' L/min'))+row('Aerator flow',n(s.fa,1,' L/min'))+row('Pond level',n(s.lvl,0,' %'));
$('lv').style.width=Math.max(0,Math.min(100,s.lvl||0))+'%';
$('fd').innerHTML=row('Auto feeding',s.feeder?'<span class="ok">on</span>':'off')+row('Last feed',ago(s.last))+row('Next feed in',s.feeder?inn(s.next):'--')+row('Feeds since boot',s.feeds);
$('fe').textContent=s.feeder?'Disable auto':'Enable auto';
$('fl').innerHTML=row('Valve',s.valve?'<span class="ok">OPEN</span>':'closed')+row('Auto-fill',s.fillen?'<span class="ok">enabled</span>':'<span class="bad">disabled</span>')+row('Fill time today',Math.round(s.fdaily/60)+' min')+row('Alert',s.alert=='none'?'none':'<span class="bad">'+s.alert+'</span>');
$('fen').textContent=s.fillen?'Disable auto-fill':'Enable auto-fill';
if(first){first=0;$('sh').value=s.hours;$('sm').value=s.ms;$('sl').value=s.low;$('sa').value=s.high}
var h='';for(var i=0;i<s.log.length;i++){h+=row(ago(s.log[i][0]),s.log[i][1]+' &middot; '+s.log[i][2]+' ms')}
$('lg').innerHTML=h||'<div class="r"><span>No feeds yet</span></div>'}
poll();setInterval(poll,3000)
</script></body></html>
)HTML";
