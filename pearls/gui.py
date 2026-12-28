"""One-click replay GUI: python -m pearls.gui  ->  http://127.0.0.1:7352"""
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from .metrics import evaluate
from .scenarios import SCENARIOS
from .sim import run

PORT = 7352  # 7000 + day of year of first configuration (18 Dec)

PAGE = """<!doctype html><meta charset=utf-8><title>String of Pearls</title><style>
body{font:15px system-ui;margin:24px;background:#fcfcfb;color:#0b0b0b;max-width:1100px}
canvas{width:100%;border:1px solid #ddd;background:#fff;margin:6px 0}select,button,input{font:inherit;padding:5px 9px}
#m{color:#52514e;min-height:1.5em}label{margin-right:10px}</style><h1>String of Pearls</h1>
<label>Scenario <select id=s>@OPTIONS@</select></label><label>Drones <input id=n type=number min=3 max=10 value=5></label>
<label>Noise <input id=e type=number min=0 max=4 step=.5 value=1></label><button id=g>Run</button>
<p id=m>Pick a scenario and press Run.</p>
<div>Top view (follows the swarm)</div><canvas id=a width=1100 height=300></canvas>
<div>Side view</div><canvas id=b width=1100 height=170></canvas><input id=t type=range min=0 max=0 value=0 style="width:100%">
<script>
const $=i=>document.getElementById(i);let d=null,k=0,timer=0;
function view(c,ax,mid,k){const x=c.getContext('2d'),S=7,f=d.p[k],act=d.act[k];x.clearRect(0,0,1100,300);
 const cx=d.c[k],X=p=>550+(p[0]-cx)*S,Y=p=>c.height/2-(p[ax]-mid)*(ax==2?3.6:S)*(ax==1?-1:1);
 x.fillStyle='#777';x.font='13px system-ui';for(let g=Math.ceil((cx-80)/20)*20;g<cx+80;g+=20){x.fillRect(550+(g-cx)*S,c.height-6,1,6);x.fillText(g+' m',553+(g-cx)*S,c.height-8)}
 x.strokeStyle='#2a78d6';x.lineWidth=2;x.beginPath();act.forEach((j,i)=>i?x.lineTo(X(f[j]),Y(f[j])):x.moveTo(X(f[j]),Y(f[j])));x.stroke();
 f.forEach((p,j)=>{const on=act.includes(j);x.beginPath();x.arc(X(p),Y(p),9,0,7);x.fillStyle=on?'#2a78d6':'#fff';x.fill();x.strokeStyle=on?'#fff':'#d03b3b';x.stroke();
 x.fillStyle='#0b0b0b';x.fillText((j+1)+(on?'':' left'),X(p)-4,Y(p)-14)})}
function draw(){view($('a'),1,d.e[k],k);view($('b'),2,18,k);$('t').value=k;$('m').textContent=d.msg+'  |  t = '+d.t[k].toFixed(1)+' s, string speed '+d.vref[k].toFixed(1)+' m/s'}
$('t').oninput=()=>{k=+$('t').value;d&&draw()};
$('g').onclick=async()=>{$('g').disabled=true;clearInterval(timer);$('m').textContent='Simulating...';
 try{const r=await fetch(`/run?s=${$('s').value}&n=${$('n').value}&e=${$('e').value}`);d=await r.json();if(d.error)throw d.error;
 k=0;$('t').max=d.t.length-1;timer=setInterval(()=>{if(k<d.t.length-1){k++;draw()}},40)}catch(e){$('m').textContent='Failed: '+e}$('g').disabled=false};
</script>"""


def simulate(scenario, n, eta):
    if scenario not in SCENARIOS or not 3 <= n <= 10 or not 0 <= eta <= 4:
        raise ValueError("invalid scenario, drone count (3-10) or noise (0-4)")
    if any(f.drone >= n for f in SCENARIOS[scenario].faults):
        raise ValueError("this scenario needs more drones")
    r = run(scenario, n=n, eta=eta)
    m, L = evaluate(r), r["log"]
    lost = r["sc"].lost
    ref = next(i for i in range(n) if i not in lost)      # a healthy observer
    act = [a.copy() for a in L["active"][::2, ref]]
    act = [[j for j in range(n) if a >> j & 1] for a in act]
    p = L["p"][::2]
    cen = [p[k][a].mean(0) for k, a in enumerate(act)]
    msg = (f"{'Mission OK' if m['success'] else 'Mission FAILED'}: RMS formation error {m['rms_err']:.2f} m, "
           f"closest approach {m['min_sep']:.1f} m, {m['t_mission']:.0f} s")
    return dict(p=p.round(2).tolist(), act=act, c=[float(c[0]) for c in cen], e=[float(c[1]) for c in cen],
                t=L["t"][::2].tolist(), vref=L["vref"][::2, ref].tolist(), msg=msg)


class H(BaseHTTPRequestHandler):
    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/":
            opts = "".join(f"<option value={k}>{v.title}</option>" for k, v in SCENARIOS.items())
            return self._send("text/html; charset=utf-8", PAGE.replace("@OPTIONS@", opts))
        if u.path == "/run":
            q = parse_qs(u.query)
            try:
                out = simulate(q["s"][0], int(q["n"][0]), float(q["e"][0]))
            except (KeyError, ValueError) as e:
                out = dict(error=str(e))
            return self._send("application/json", json.dumps(out))
        self.send_error(404)

    def _send(self, kind, body):
        body = body.encode()
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):
        pass


if __name__ == "__main__":
    print(f"String of Pearls GUI: http://127.0.0.1:{PORT}  (Ctrl+C to stop)")
    ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()
