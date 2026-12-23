import json


html = '''<!doctype html><meta charset="utf-8"><title>FR-07 Pro · Gazebo 轨迹回放</title>
<style>
body{background:#0c1821;color:#ebf6f9;font:16px system-ui;margin:3vh auto;width:min(94vw,850px)}
h2{font-size:22px}small{color:#8daeba}canvas{width:100%;display:block}
section{display:flex;gap:16px;align-items:center}input{flex:1;accent-color:#4de0bf}
button,select{background:#20404c;color:white;border:none;padding:9px;border-radius:6px}
output{font-variant-numeric:tabular-nums;color:#65e3cd}
</style><h2>FR-07 Pro　<small>Gazebo Fortress / 轨迹回放</small></h2>
<section><output id="info"></output></section>
<canvas id="map" width="1200" height="930"></canvas>
<section><button id="play">暂停</button><input type="range" min="0" value="0" id="seek">
<select id="rate"><option>0.5</option><option selected>1</option><option>2</option><option>4</option></select>倍速</section>
<p><small>虚线为规划路径，绿色为后轴中心的世界坐标轨迹。车身按比例绘制，黄色标记指向车头。网格间距 2 m。</small></p>
<script>
const d=DATA,ref=PLAN,c=map.getContext('2d');let pos=0,playing=true,prev=performance.now();
const extent=ref.reduce((m,[x,y])=>Math.max(m,Math.abs(x)*.78+2,Math.abs(y)+2),15.5);
const zoom=465/extent, limit=2*Math.ceil(extent*.65);
seek.max=d.length-1;
function path(points,color,width){
 c.beginPath(); for(const p of points)c.lineTo(p[0],p[1]); c.strokeStyle=color;c.lineWidth=width;c.stroke()
}
function draw(){
 let i=Math.floor(pos),[t,x,y,z,h,v,e,eh,u,a,s]=d[i];seek.value=i;
 info.textContent='时间 '+t.toFixed(2)+' s　速度 '+v.toFixed(2)+' m/s　横向误差 '+(100*e).toFixed(2)+' cm　转角 '+(a*180/Math.PI).toFixed(2)+'°';
 c.resetTransform();c.clearRect(0,0,1200,930);c.translate(600,465);c.scale(zoom,-zoom);
 for(let j=-limit;j<=limit;j+=2){
 path([[j,-limit],[j,limit]],'#1a3340',.025);path([[-limit,j],[limit,j]],'#1a3340',.025)}
 c.setLineDash([.28,.18]);path(ref,'#e5c789',.14);c.setLineDash([]);
 path(d.slice(0,i+1).map(r=>[r[1],r[2]]),'#4de0bf',.08);
 c.translate(x,y);c.rotate(h);c.fillStyle='#e6f5fd';c.fillRect(-.33,-.2625,1.32,.525);
 c.fillStyle='#ffae39';c.fillRect(.77,-.26,.22,.52);
 for(let side of [-1,1])for(let f of [0,1]){
 c.save();c.translate(.66*f,.3225*side);if(f)c.rotate(Math.atan(Math.tan(a)/(1-side*.3225*Math.tan(a)/.66)));
 c.fillStyle='#7396a5';c.fillRect(-.21,-.06,.42,.12);c.restore()}
}
function tick(now){
 if(playing){pos=Math.min(d.length-1,pos+(now-prev)*rate.value/10);draw();
 if(pos>=d.length-1){playing=false;play.textContent='重播'}}
 prev=now;requestAnimationFrame(tick)}
play.onclick=()=>{if(pos>=d.length-1)pos=0;playing=!playing;play.textContent=playing?'暂停':'继续'};
seek.oninput=()=>{pos=+seek.value;draw()};requestAnimationFrame(tick)
</script>'''


def save_replay(filename, rows, xy):
    data = json.dumps([[round(float(v), 7) for v in row[:11]] for row in rows])
    plan = json.dumps(xy[:-1:10].round(5).tolist() + [xy[-1].round(5).tolist()])
    filename.write_text(html.replace('DATA', data).replace('PLAN', plan), encoding='utf-8')
