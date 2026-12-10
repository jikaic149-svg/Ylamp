"""Offline J1 curves from a completed run; never imports a hardware interface.

F2 Hairline Line: basics-gallery.html / Thirty days of sign-ups.
Keep its card, linear hairline path, source-record barcode, real-point
markers and reveal. One aligned four-panel figure preserves physical units.
"""
from __future__ import annotations

import argparse
from bisect import bisect_right
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path


STYLE = Path.home()/".codex/skills/lieflat-charts"


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def mean_velocity(rows, window_ms=100):
    """Backward endpoint difference at actual source times, not a new sensor."""
    ticks = [int(row[0]) for row in rows]
    result = []
    for row in rows:
        before = bisect_right(ticks, int(row[0])-window_ms)-1
        if before < 0:
            result.append(None)
            continue
        dt = int(row[0])-ticks[before]
        result.append(math.radians(row[4]-rows[before][4])/(dt*.001))
    return result


def platforms(rows, knots, legs):
    """Longest equal-position run inside each uniform core, excluding gaps."""
    found = []
    for leg in legs:
        begin, end = (knots[leg[key]] for key in ("ramp_end_index", "cruise_end_index"))
        selected = [row for row in rows if begin <= row[2]*1000 <= end]
        if len(selected) < 2:
            raise ValueError("Uniform core has insufficient observations")
        # A run ends at any changed code or observation gap >100ms, as in
        # the acquisition statistics. No interpolation or synthetic samples.
        groups, current = [], []
        for row in selected:
            if current and (row[4] != current[-1][4] or row[0]-current[-1][0] > 100):
                groups.append(current)
                current = []
            current.append(row)
        groups.append(current)
        run = max(groups, key=lambda group: group[-1][0]-group[0][0])
        first, last = run[0], run[-1]
        found.append(dict(begin=first[2], end=last[2], ms=int(last[0]-first[0]),
            speed=leg["reference_rad_s"], target_travel_deg=abs(last[3]-first[3])))
    return found


def load_run(directory):
    result = json.loads((directory/"results.json").read_text(encoding="utf-8"))
    if not result["success"] or not result["hardware_motion_committed"]:
        raise ValueError("Plot a completed real run, not a failed or synthetic trial")
    for name, expected in result["evidence_sha256"].items():
        if Path(name).name != name or digest(directory/name) != expected:
            raise ValueError("Recorded evidence hash differs: "+name)
    plan = json.loads((directory/"plan.json").read_text(encoding="utf-8"))
    with (directory/"tracking_j1.csv").open(encoding="utf-8", newline="") as stream:
        reader = csv.reader(stream)
        header = next(reader)
        rows = [[int(row[0]), int(row[1]), *map(float, row[2:])] for row in reader]
    if len(header) != 10 or len(rows) != result["analysis"]["j1_samples"]:
        raise ValueError("Unexpected tracking schema/count")
    start = result["active"]["start_ms"]
    for i, row in enumerate(rows):
        if (len(row) != 10 or not all(map(math.isfinite, row)) or
                abs(row[3]-row[4]-row[5]) > 1e-9 or
                abs(((row[0]-start) & 0xffffffff)*.001-row[2]) > 1e-12 or
                (i and (row[0] <= rows[i-1][0] or row[1] <= rows[i-1][1]))):
            raise ValueError("Invalid source-time tracking row")
    spans = platforms(rows, result["active"]["knot_ms"], plan["legs"])
    for actual, original in zip(spans, result["analysis"]["stages"]):
        if abs(actual["ms"]-original["phases"]["uniform"]["longest_same_code_ms"]) > 1e-6:
            raise ValueError("Platform statistic differs from acquisition")
    return dict(rows=rows, v100=mean_velocity(rows), platforms=spans,
        origin=result["active"]["origin_deg"][0], knots=result["active"]["knot_ms"],
        legs=plan["legs"], stages=result["analysis"]["stages"],
        duration=result["active"]["duration_ms"]*.001,
        handover=(result["gravity_handover"]["tick_ms"]-start)*.001,
        count=len(rows), firmware=plan["firmware_sha256"],
        executor_sha256=result["script_sha256"],
        sources={name: digest(directory/name) for name in
                 ("results.json", "tracking_j1.csv", "plan.json")},
        template=dict(id="F2 Hairline Line", title="Thirty days of sign-ups",
            gallery="templates/basics-gallery.html",
            sha256=digest(STYLE/"templates/basics-gallery.html")),
        full_time_precision=True, downsampling=False)


HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>J1低速实测曲线 · 2026-12-01</title>
<script>__MONO__</script>
<style id="mono"></style>
<style>
body,svg text{font-family:Inter,"Segoe UI","Microsoft YaHei",sans-serif}
body{padding:26px 24px}
.grid2{display:block;max-width:1390px}
.card{padding:22px 26px 18px}
h2{font-size:19px}
.badge{font-size:10px;font-weight:700;letter-spacing:.1em;color:#6A6963;margin-bottom:8px}
.sub{color:#4A4944;line-height:1.8}
.controls{display:flex;gap:8px;flex-wrap:wrap;margin:10px 0}
button{font:600 12px Inter,"Microsoft YaHei",sans-serif;border:1px solid #C6C5BF;
  border-radius:99px;background:#F0EFEB;color:#4A4944;padding:7px 15px;cursor:pointer}
button[aria-pressed=true]{background:#1C1C1A;color:#F0EFEB;border-color:#1C1C1A}
button:focus-visible,svg:focus-visible{outline:2px solid #4A4944;outline-offset:4px}
.readout{font-size:11px;line-height:1.8;min-height:40px;color:#4A4944;font-variant-numeric:tabular-nums}
.plot{overflow-x:auto}
#dayline{display:block;width:100%;min-width:720px;height:auto}
.src{color:#6A6963;line-height:1.8;overflow-wrap:anywhere}
.note{font-size:11px;color:#4A4944;line-height:1.9;margin-top:8px}
@media(max-width:760px){body{padding:12px}.card{padding:12px}.sub{font-size:11px}}
@media print{body{padding:0}.controls{display:none}.card{padding:0}}
</style>
</head>
<body>
<div class="grid2"><div class="card wide">
  <div class="badge">YLAMP V1.2 · J1 · 2026-12-01 · 实机记录 RUN02</div>
  <h2>目标持续移动时，J1出现位置平台后追赶</h2>
  <div class="sub">
    0.02／0.08 rad/s，各正反一程 · 14.5秒参考轨迹，含结束保持共约15.15秒 · 7557条J1源记录<br>
    浅灰带＝匀速核心；较深灰带＋端点圆点＝该核心最长位置同码区间。所有面板共享时间轴，未抽样。
  </div>
  <nav class="controls" aria-label="选择时间范围">
    <button data-view="0" aria-pressed="true">全程</button>
    <button data-view="1" aria-pressed="false">0.02 正向放大</button>
    <button data-view="2" aria-pressed="false">0.02 反向放大</button>
    <button data-view="3" aria-pressed="false">0.08 正向放大</button>
    <button data-view="4" aria-pressed="false">0.08 反向放大</button>
    <button id="replay" aria-label="重播曲线入场动画">重播图表</button>
  </nav>
  <div class="readout" id="readout" aria-live="polite">指向曲线可读同一源时刻的目标、反馈与估计力矩；键盘左右键逐条查看。</div>
  <div class="plot">
    <svg id="dayline" viewBox="0 0 1280 1024" preserveAspectRatio="xMidYMid meet"
      role="img" tabindex="0" aria-labelledby="chart-title chart-desc"></svg>
  </div>
  <div class="note">
    角度共同减去START原点 <span id="origin"></span>°，不改变软件零点。
    速度保留驱动原始回报；另列“后向100 ms编码器均速”＝位置两端差／真实源时间差（窗口约100～102 ms），
    不是瞬时速度，也未拿均速替换原始曲线。相邻源记录间隔大于2 ms时断线，不补帧。<br>
    力矩是驱动回报的估计值，并非独立轴端力矩测量；目标来自本次真实START绑定的原生参考，不是同tick实发CAN测量。
    本页只读取存档，没有连接或驱动设备。
  </div>
  <div class="src" id="source"></div>
</div></div>
<script id="data" type="application/json">__DATA__</script>
<script>
'use strict';
document.getElementById('mono').textContent=MONO.CARD_CSS;
const DATA=JSON.parse(document.getElementById('data').textContent);
const {INK,PAPER,GRID,L,el,txt,tip}=MONO;
const SPEED_ONLY=__SPEED_ONLY__;
const S=document.getElementById('dayline'), R=DATA.rows;
const VIEWS=[[0,Math.ceil(R.at(-1)[2]*10)/10],[.5,4],[4,7.5],[7.5,11],[11,14.6]];
const X0=84,X1=1256,TOP=SPEED_ONLY?55:70,STEP=242,HEIGHT=SPEED_ONLY?350:155;
let view=0,cursor=0,visible=[],cross=[];
window.chartState={count:R.length,range:VIEWS[0],template:DATA.template.id};
document.getElementById('origin').textContent=DATA.origin.toFixed(6);
document.getElementById('source').textContent=
  'F2 HAIRLINE LINE · MONO · TRACKING_J1.CSV · SHA-256 '+DATA.sources['tracking_j1.csv']+
  ' · RESULTS.JSON '+DATA.sources['results.json'];
if(SPEED_ONLY){
 document.title='J1目标速度与实际速度—时间曲线';
 document.querySelector('h2').textContent='J1 目标速度与实际速度';
 document.querySelector('.sub').textContent='黑实线：实际速度（驱动原始回报）　灰虚线：目标速度';
 for(const selector of ['.badge','.controls','.note'])document.querySelector(selector).style.display='none';
 document.getElementById('readout').textContent='指向曲线查看同一时刻的目标速度与实际速度。';
 document.getElementById('source').textContent='RUN02 · TRACKING_J1.CSV · 原始速度回报 · 未平均／滤波';
 S.setAttribute('viewBox','0 0 1280 510');
}
const panels=SPEED_ONLY?[
 {title:'速度（rad/s）',sub:'',
  series:[{name:'实际速度',color:INK,width:1.15,value:r=>r[7]},
          {name:'目标速度',color:L[2],width:1.5,dash:'7 5',value:r=>r[6]}]}
]:[
 {title:'01 角度位移（°）',sub:'黑实线：实测　灰虚线：目标',
  series:[{name:'实测',color:INK,width:1.35,value:(r)=>r[4]-DATA.origin},
          {name:'目标',color:L[2],width:1.3,dash:'6 4',value:(r)=>r[3]-DATA.origin}]},
 {title:'02 速度（rad/s）',sub:'灰细线：驱动回报　黑实线：后向100 ms编码器均速　灰虚线：目标',
  series:[{name:'驱动回报',color:L[3],width:.75,value:r=>r[7]},
          {name:'100 ms编码器均速',color:INK,width:1.3,value:(r,i)=>DATA.v100[i]},
          {name:'目标',color:L[1],width:1.4,dash:'6 4',value:r=>r[6]}]},
 {title:'03 位置误差（°）',sub:'目标 − 实测；正值表示实际位置落后于正向目标',
  series:[{name:'目标减实测',color:INK,width:1.2,value:r=>r[5]}]},
 {title:'04 驱动回报估计力矩（N·m）',sub:'并非独立轴端力矩测量',
  series:[{name:'估计力矩',color:INK,width:1.05,value:r=>r[8]}]}
];
function nearest(t){
 let lo=0,hi=R.length;
 while(lo<hi){const m=(lo+hi)>>1;if(R[m][2]<t)lo=m+1;else hi=m;}
 if(lo===R.length)return lo-1;
 return lo>0&&t-R[lo-1][2]<R[lo][2]-t?lo-1:lo;
}
function showCursor(i){
 cursor=i; const r=R[i], range=VIEWS[view];
 if(r[2]<range[0]||r[2]>range[1])return;
 const x=X0+(r[2]-range[0])/(range[1]-range[0])*(X1-X0);
 for(const item of cross){
  item.line.setAttribute('x1',x);item.line.setAttribute('x2',x);
  item.line.setAttribute('visibility','visible');
  const value=item.value(r,i);
  item.dot.setAttribute('visibility',value===null?'hidden':'visible');
  if(value!==null){item.dot.setAttribute('cx',x);item.dot.setAttribute('cy',item.y(value));}
 }
 const mv=DATA.v100[i]===null?'—':DATA.v100[i].toFixed(4);
 document.getElementById('readout').textContent=SPEED_ONLY?
  `时间=${r[2].toFixed(3)} s　目标速度=${r[6].toFixed(4)} rad/s　实际速度=${r[7].toFixed(4)} rad/s`:
  `t=${r[2].toFixed(3)} s　目标=${r[3].toFixed(4)}°　实测=${r[4].toFixed(4)}°　误差=${r[5].toFixed(4)}°`+
  `　v目标=${r[6].toFixed(4)}　v回报=${r[7].toFixed(4)}　v100ms=${mv} rad/s`+
  `　估计力矩=${r[8].toFixed(4)} N·m　源tick=${r[0]}／count=${r[1]}`;
}
function render(s){
 s.innerHTML='';cross=[];
 const range=VIEWS[view],dx=range[1]-range[0],x=t=>X0+(t-range[0])/dx*(X1-X0);
 visible=R.map((r,i)=>i).filter(i=>R[i][2]>=range[0]&&R[i][2]<=range[1]);
 el(s,'title',{id:'chart-title'}).textContent=SPEED_ONLY?'J1目标速度与实际速度随时间变化':'J1目标与反馈，四面板共享源时间轴';
 el(s,'desc',{id:'chart-desc'}).textContent=SPEED_ONLY?'横坐标时间，纵坐标速度；两条曲线分别为目标与驱动原始速度回报。':'角度、速度、位置误差、驱动估计力矩。灰带标出恒速核心及最长位置同码区间。';
 // F2: preserve linear time mapping and the source-record barcode floor.
 panels.forEach((panel,p)=>{
  const top=TOP+p*STEP,base=top+HEIGHT,vals=[0];
  for(const series of panel.series)for(const i of visible){
   const value=series.value(R[i],i);if(value!==null)vals.push(value);
  }
  const low=Math.min(...vals),high=Math.max(...vals),pad=Math.max((high-low)*.1,.005);
  const y=v=>base-(v-(low-pad))/(high-low+2*pad)*HEIGHT;
  txt(s,{x:X0,y:top-43,'font-size':14,'font-weight':700,fill:INK},panel.title);
  txt(s,{x:X0,y:top-24,'font-size':10.5,'font-weight':500,fill:L[1]},panel.sub);
  const defs=el(s,'defs',{}),clip=el(defs,'clipPath',{id:'clip'+p});
  el(clip,'rect',{x:X0,y:top,width:X1-X0,height:HEIGHT});
  const layer=el(s,'g',{'clip-path':`url(#clip${p})`});
  if(!SPEED_ONLY)DATA.legs.forEach((leg,n)=>{
   const begin=DATA.knots[leg.ramp_end_index]*.001,end=DATA.knots[leg.cruise_end_index]*.001;
   el(layer,'rect',{x:x(begin),y:top,width:x(end)-x(begin),height:HEIGHT,fill:GRID});
   const span=DATA.platforms[n];
   el(layer,'rect',{x:x(span.begin),y:top,width:x(span.end)-x(span.begin),height:HEIGHT,fill:L[5]});
   if(begin<range[1]&&end>range[0]){
    const center=x((Math.max(begin,range[0])+Math.min(end,range[1]))/2);
    txt(s,{x:center,y:top-7,'font-size':9.5,'font-weight':600,fill:L[1],'text-anchor':'middle'},
      `${leg.reference_rad_s>0?'+':''}${leg.reference_rad_s.toFixed(2)} · 同码${span.ms}ms`);
   }
  });
  for(let tick=0;tick<5;tick++){
   const value=low-pad+(high-low+2*pad)*tick/4,yy=y(value);
   el(layer,'line',{x1:X0,y1:yy,x2:X1,y2:yy,stroke:GRID,'stroke-width':.7});
   txt(s,{x:X0-12,y:yy+3,'text-anchor':'end','font-size':10,'font-weight':600,fill:L[2]},
       value.toFixed(SPEED_ONLY||p===1?3:2));
  }
  if(low<=0&&high>=0)el(layer,'line',{x1:X0,y1:y(0),x2:X1,y2:y(0),stroke:L[4],
      'stroke-width':.8,'stroke-dasharray':'3 4'});
  const step=dx>8?1:dx>4?.5:.25;
  for(let t=Math.ceil(range[0]/step)*step;t<=range[1]+1e-8;t+=step){
   el(layer,'line',{x1:x(t),y1:top,x2:x(t),y2:base,stroke:GRID,'stroke-width':.6});
   txt(s,{x:x(t),y:base+20,'text-anchor':'middle','font-size':9.5,'font-weight':600,fill:L[2]},
     Number(t.toFixed(2)));
  }
  // F2 calendar floor translated to source records: one tick per actual frame.
  const floor=visible.map(i=>`M${x(R[i][2]).toFixed(3)} ${base}v-4`).join('');
  if(!SPEED_ONLY)el(layer,'path',{d:floor,fill:'none',stroke:L[5],'stroke-width':.35});
  panel.series.forEach(series=>{
   let d='',previous=null;
   for(const i of visible){
    const value=series.value(R[i],i);
    if(value===null){previous=null;continue;}
    const move=previous===null||R[i][0]-R[previous][0]>2;
    d+=(move?'M':'L')+x(R[i][2]).toFixed(4)+' '+y(value).toFixed(4);
    previous=i;
   }
   const path=el(layer,'path',{d,fill:'none',stroke:series.color,'stroke-width':series.width,
     'stroke-linejoin':'round','stroke-linecap':'round','data-series':series.name});
   if(series.dash)path.setAttribute('stroke-dasharray',series.dash);
   else{path.setAttribute('pathLength',1);path.classList.add('draw');}
   tip(path,series.name+' · '+R.length+'条真实源记录，未抽样');
  });
  if(!SPEED_ONLY&&p===0)DATA.platforms.forEach(span=>{
   for(const t of [span.begin,span.end]){
    const i=nearest(t);if(t<range[0]||t>range[1])continue;
    const marker=el(layer,'circle',{cx:x(R[i][2]),cy:y(R[i][4]-DATA.origin),r:3,
      fill:PAPER,stroke:INK,'stroke-width':1});
    tip(marker,`最长同码区间 ${span.ms}ms；期间目标移动${span.target_travel_deg.toFixed(4)}°`);
   }
  });
  const line=el(s,'line',{x1:0,y1:top,x2:0,y2:base,stroke:L[1],
    'stroke-width':.8,'stroke-dasharray':'3 3',visibility:'hidden','pointer-events':'none'});
  const dot=el(s,'circle',{r:3.2,fill:PAPER,stroke:INK,'stroke-width':1.2,visibility:'hidden','pointer-events':'none'});
  cross.push({line,dot,y,value:panel.series[p===1?1:0].value});
  txt(s,{x:X1,y:base+36,'font-size':11,'font-weight':600,fill:L[2],'text-anchor':'end'},SPEED_ONLY?'时间（s）':'START后源时间（s）');
 });
 window.chartState.range=range;window.chartState.visible=visible.length;
 s.onpointermove=e=>{
  const bounds=s.getBoundingClientRect(),xx=(e.clientX-bounds.left)/bounds.width*1280;
  if(xx<X0||xx>X1)return;
  showCursor(nearest(range[0]+(xx-X0)/(X1-X0)*dx));
 };
 s.onkeydown=e=>{
  if(!['ArrowLeft','ArrowRight'].includes(e.key))return;e.preventDefault();
  showCursor(Math.min(visible.at(-1),Math.max(visible[0],cursor+(e.key==='ArrowRight'?1:-1))));
 };
}
document.querySelectorAll('[data-view]').forEach(button=>button.onclick=()=>{
 view=Number(button.dataset.view);
 document.querySelectorAll('[data-view]').forEach(b=>b.setAttribute('aria-pressed',String(b===button)));
 render(S);showCursor(nearest(VIEWS[view][0]));
});
document.getElementById('replay').onclick=()=>render(S);
MONO.obsReveal('dayline',render);
</script>
</body></html>
"""


def self_test():
    rows = [[1000+i*2, i, i*.002, 0., math.degrees(.02*i*.002), 0., 0., 0., 0., 0.]
            for i in range(151)]
    velocity = mean_velocity(rows)
    assert all(value is None for value in velocity[:50])
    assert max(abs(value-.02) for value in velocity[50:]) < 1e-12
    still = [row.copy() for row in rows]
    for row in still:
        row[3], row[4] = .02*row[2], 0.
    span = platforms(still, [0, 300], [dict(ramp_end_index=0, cruise_end_index=1,
                                          reference_rad_s=.02)])[0]
    assert span["ms"] == 300 and abs(span["target_travel_deg"]-.006) < 1e-12


def preview(path, speed_only=False):
    """Render and check the actual offline artifact in the installed Edge."""
    from playwright.sync_api import sync_playwright
    errors, external = [], []
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(channel="msedge", headless=True)
        page = browser.new_page(viewport=dict(width=1440, height=800 if speed_only else 1400),
                                device_scale_factor=1.5, reduced_motion="reduce")
        page.set_default_timeout(8000)
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.on("request", lambda request: external.append(request.url)
                if request.url.startswith(("http:", "https:")) else None)
        page.goto(path.as_uri(), wait_until="load")
        page.wait_for_function("window.chartState && window.chartState.visible === 7557")
        assert page.locator("path[data-series]").count() == (2 if speed_only else 7)
        if not speed_only:
            page.get_by_role("button", name="0.02 正向放大", exact=True).click()
            assert page.evaluate("window.chartState.range") == [.5, 4]
        page.locator("#dayline").hover(position=dict(x=300, y=170))
        assert ("实际速度=" if speed_only else "源tick=") in page.locator("#readout").inner_text()
        if speed_only:
            page.locator("#dayline").click(position=dict(x=300, y=170))
            assert all(word not in page.locator("body").inner_text()
                       for word in ("100 ms", "角度", "力矩", "同码"))
            readout = "仅目标速度与实际速度 · 横坐标时间（s）· 纵坐标速度（rad/s）"
        else:
            page.get_by_role("button", name="0.08 反向放大", exact=True).click()
            assert page.evaluate("window.chartState.range") == [11, 14.6]
            page.get_by_role("button", name="全程", exact=True).click()
            page.locator("#replay").click()
            readout = "全程7557条源记录 · 点击上方按钮放大单程；指向曲线可联动读数。"
        page.evaluate("(text)=>document.getElementById('readout').textContent=text", readout)
        page.mouse.move(0, 0)
        assert not errors and not external, (errors, external)
        assert not page.evaluate("document.documentElement.scrollWidth > innerWidth")
        image = path.with_suffix(".png")
        if image.exists():
            raise FileExistsError(image)
        page.screenshot(path=str(image), full_page=True)
        browser.close()
    return dict(browser_errors=errors, external_requests=external,
                zoom_checked=not speed_only, hover_replay_checks=True, png=str(image))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path)
    parser.add_argument("--preview", action="store_true")
    parser.add_argument("--speed-only", action="store_true",
                        help="Only raw actual and target speed versus time")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    self_test()
    if args.self_test:
        print("Offline chart statistics self-test: OK")
        return
    if args.run is None:
        parser.error("--run is required")
    directory = args.run.resolve()
    data = load_run(directory)
    tokens = (STYLE/"mono-tokens.js").read_text(encoding="utf-8").replace("</script", r"<\/script")
    text = HTML.replace("__MONO__", tokens)
    text = text.replace("__SPEED_ONLY__", "true" if args.speed_only else "false")
    text = text.replace("__DATA__", json.dumps(data, ensure_ascii=False, allow_nan=False,
                                             separators=(",", ":")))
    assert text.count("</script>") == 3, "An embedded closing script tag broke the document"
    path = directory/("j1_speed_time.html" if args.speed_only else "j1_motion_curves.html")
    with path.open("x", encoding="utf-8", newline="\n") as stream:
        stream.write(text)
    print(json.dumps(dict(html=str(path), samples=data["count"], downsampling=False,
                          platforms_ms=[span["ms"] for span in data["platforms"]])))
    if args.preview:
        print(json.dumps(preview(path, args.speed_only)))


if __name__ == "__main__":
    main()
