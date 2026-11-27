"""Verify draft heading against the public console's actual canvas handlers."""
import os
from pathlib import Path
import shutil
import subprocess

import pytest


def test_mouse_drag_sets_waypoint_heading_without_changing_normal_pan(tmp_path):
    chrome = shutil.which('google-chrome') or shutil.which('chromium')
    public = os.environ.get('DOG_TASK_API_ROOT')
    if not chrome or not public:
        pytest.skip('需要 Chromium 和公共 dog-task-api 仓库')

    web = Path(public) / 'client/web'
    extension = Path(__file__).resolve().parents[1] / 'web/waypoint_heading.js'
    shutil.copy(web / 'app.js', tmp_path)
    shutil.copy(web / 'style.css', tmp_path)
    shutil.copy(extension, tmp_path)
    page = (web / 'index.html').read_text()
    test = '''
<script src="waypoint_heading.js"></script>
<output id="headingTest">WAIT</output>
<script>
try {
  selectedMap = {map_id: 'lab', origin: [0, 0, 0], resolution: .1, width: 100, height: 100};
  $('operator').value = '测试员';
  fullView();
  if (!W || !H) throw Error('canvas has no area');
  cv.setPointerCapture = () => {}; // Synthetic pointer events have no hardware capture.
  const rect = cv.getBoundingClientRect(), cx = rect.left + W/2, cy = rect.top + H/2;
  function mouse(type, x, y) {
    cv.dispatchEvent(new PointerEvent(type, {pointerId: 1, pointerType: 'mouse', button: 0,
      clientX: cx+x, clientY: cy+y, bubbles: true}));
  }
  newType = 'pass';
  setMode('stop');
  mouse('pointerdown', 0, 0);
  mouse('pointermove', 0, -40);
  if (stops.length !== 0 || view.cy !== 5) throw Error('drag panned or committed early');
  mouse('pointerup', 0, -40);
  const route = taskBody().stops;
  if (route.length !== 1 || route[0].type !== 'pass' || route[0].yaw_deg !== 90 ||
      Math.abs(route[0].x-5) > .03 || Math.abs(route[0].y-5) > .03) throw Error(JSON.stringify(route));
  mouse('pointerdown', 25, 0);
  mouse('pointerup', 25, 0);
  if (stops.length !== 2 || stops[1].yaw_deg !== 0) throw Error('default yaw changed');
  mouse('pointerdown', 0, 20);
  mouse('pointermove', 20, 20);
  mouse('pointercancel', 20, 20);
  if (stops.length !== 2) throw Error('cancel committed a waypoint');
  setMode('view');
  mouse('pointerdown', 0, 0);
  mouse('pointermove', 25, 0);
  mouse('pointerup', 25, 0);
  if (view.cx === 5 || stops.length !== 2) throw Error('ordinary pan no longer works');
  $('headingTest').textContent = 'PASS';
} catch (error) {
  $('headingTest').textContent = 'FAIL ' + error.message;
}
</script>'''
    # Use the same order as the server's concatenated script, with the public DOM already parsed.
    page = page.replace('<script src="/app.js" defer></script>', '')
    page = page.replace('href="/style.css"', 'href="style.css"')
    page = page.replace('</body>', '<script src="app.js"></script>' + test + '</body>')
    (tmp_path / 'index.html').write_text(page)
    result = subprocess.run([chrome, '--headless', '--no-sandbox', '--disable-gpu',
        '--disable-dev-shm-usage', '--no-first-run', '--window-size=1200,900',
        '--user-data-dir=' + str(tmp_path / 'profile'), '--dump-dom', (tmp_path / 'index.html').as_uri()],
        capture_output=True, text=True, timeout=20.)
    assert result.returncode == 0, result.stderr
    assert '<output id="headingTest">PASS</output>' in result.stdout, (
        result.stdout.partition('<output id="headingTest">')[2].split('</output>')[0] or result.stderr)
