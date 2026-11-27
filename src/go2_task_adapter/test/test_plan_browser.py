"""实际 Chromium 渲染扩展：保留拐点，隐藏开关及终态清理。"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import threading

import pytest


def test_browser_draws_actual_bend_and_clears_hidden_or_terminal_path():
    chrome = shutil.which('google-chrome') or shutil.which('chromium')
    if not chrome:
        pytest.skip('需要 Chromium 验证 Canvas 实际渲染')
    script = (Path(__file__).resolve().parents[1] / 'web/plan.js').read_text()
    # 与原版 app.js 一样使用经典脚本全局词法变量和可替换的 draw 函数。
    page = '''<!doctype html><html><body>
<label><input id="showRoute" type="checkbox">任务路线</label><div class="legend"></div>
<canvas id="map" width="160" height="160"></canvas><output id="result">WAIT</output>
<script>
const $=id=>document.getElementById(id), cv=$('map'),g=cv.getContext('2d');
const DPR=1,SX=x=>x,SY=y=>y,TERMINAL=new Set(['SUCCEEDED','FAILED','CANCELED']);
let selectedMap={map_id:'test'},state={pose:{trusted:true,map_id:'test'}},job=null;
function task(){return job;}
function draw(){g.clearRect(0,0,160,160);}
function scheduleDraw(){draw();}
</script><script src="/extension.js"></script><script>
setTimeout(()=>{
 try{
  if(!$('showGlobalPlan').checked)throw Error('缺少默认启用的路径开关');
  draw();
  const blue=(x,y)=>{const p=g.getImageData(x,y,1,1).data;return p[2]>200&&p[1]>100&&p[0]<30&&p[3]>200;};
  if(!blue(20,60)||!blue(60,100))throw Error('没有绘制原始折线');
  if(blue(60,60))throw Error('错误地把拐点拉成直线');
  const box=$('showGlobalPlan');box.checked=false;box.dispatchEvent(new Event('change'));
  if(blue(20,60))throw Error('关闭图层后残留路径');
  box.checked=true;box.dispatchEvent(new Event('change'));draw();
  if(!blue(20,60))throw Error('重新打开图层后路径消失');
  job={state:'CANCELED'};draw();
  if(blue(20,60))throw Error('取消目标后残留路径');
  $('result').textContent='PASS';
 }catch(e){$('result').textContent='FAIL '+e.message;}
},1400);
</script></body></html>'''
    plan = json.dumps(dict(available=True, frame='map', point_count=3, length_m=160.,
                           points=[[20,20,0],[20,100,0],[100,100,0]]))

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            body, mime = (script, 'text/javascript') if self.path == '/extension.js' else (
                (plan, 'application/json') if self.path == '/display/plan.json' else (page, 'text/html'))
            payload = body.encode()
            self.send_response(200)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        with tempfile.TemporaryDirectory(prefix='go2-plan-browser-') as profile:
            result = subprocess.run([chrome, '--headless', '--no-sandbox', '--disable-gpu',
                '--disable-dev-shm-usage', '--no-proxy-server', '--no-first-run',
                '--user-data-dir=' + profile, '--virtual-time-budget=2500', '--dump-dom',
                f'http://127.0.0.1:{server.server_port}'], capture_output=True, text=True, timeout=20.)
            assert result.returncode == 0, result.stderr
            assert '<output id="result">PASS</output>' in result.stdout, result.stdout + result.stderr
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2.)
