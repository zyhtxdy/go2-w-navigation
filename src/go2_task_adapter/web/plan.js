// 本组扩展，接在原版 app.js 后；只增加显示，不发送目标或运动指令。
(() => {
  'use strict';
  const anchor = $('showRoute');
  if (!anchor || typeof draw !== 'function' || typeof scheduleDraw !== 'function') return;
  const label = document.createElement('label');
  label.title = 'Nav2 实际路径，与任务站点连线分开显示';
  const box = document.createElement('input');
  box.type = 'checkbox'; box.id = 'showGlobalPlan'; box.checked = true;
  label.append(box, document.createTextNode('全局规划路径'));
  anchor.parentElement.after(label);
  const legend = document.querySelector('.legend');
  const key = document.createElement('span');
  const swatch = document.createElement('i'); swatch.className = 'sw go2-real-plan';
  key.append(swatch, document.createTextNode('实际全局路径'));
  const note = document.createElement('span');
  note.id = 'globalPlanNote'; note.className = 'muted'; note.setAttribute('aria-live', 'polite');
  if (legend) legend.append(key, note);
  let current = null, received = -Infinity, why = '等待规划路径', busy = false;
  const color = '#00a0ff';
  function shown() {
    const pose = state && state.pose;
    const t = task();
    return box.checked && current && current.available && performance.now()-received < 2500 &&
      selectedMap && pose && pose.trusted && pose.map_id === selectedMap.map_id &&
      !(t && (TERMINAL.has(t.state) || ['PAUSED', 'CANCELING'].includes(t.state)));
  }
  function text() {
    if (!box.checked) note.textContent = '全局路径：已隐藏';
    else if (shown()) note.textContent = `全局路径：${current.point_count} 点，${current.length_m.toFixed(2)} m`;
    else note.textContent = `全局路径：${why || '当前没有有效的执行路径'}`;
  }
  function paint() {
    text();
    if (!shown() || !current.points.length) return;
    g.save(); g.setTransform(DPR, 0, 0, DPR, 0, 0);
    g.setLineDash([]); g.lineJoin = 'round'; g.lineCap = 'round';
    // 沿用每个原始路径点，保留折线与绕行；不按站点重新连线。
    g.beginPath();
    current.points.forEach((p, i) => i ? g.lineTo(SX(p[0]), SY(p[1])) : g.moveTo(SX(p[0]), SY(p[1])));
    g.strokeStyle = 'rgba(255,255,255,0.85)'; g.lineWidth = 5.5; g.stroke();
    g.strokeStyle = color; g.lineWidth = 3; g.stroke();
    const first = current.points[0], last = current.points[current.points.length-1];
    g.beginPath(); g.arc(SX(first[0]), SY(first[1]), 4, 0, 2*Math.PI); g.fillStyle = color; g.fill();
    g.beginPath(); g.arc(SX(last[0]), SY(last[1]), 5, 0, 2*Math.PI); g.stroke();
    g.restore();
  }
  const originalDraw = draw;
  draw = function () { originalDraw(); paint(); };
  box.addEventListener('change', () => { text(); scheduleDraw(); if (box.checked) poll(); });
  async function poll() {
    if (busy || !box.checked) return;
    busy = true;
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 2000);
    try {
      const response = await fetch('/display/plan.json', { cache: 'no-store', signal: controller.signal });
      if (!response.ok) throw new Error(`路径接口 HTTP ${response.status}`);
      const data = await response.json();
      if (!Array.isArray(data.points) || (data.available &&
          (!data.points.every(p => Array.isArray(p) && p.length === 3 && p.every(Number.isFinite)) ||
           !Number.isFinite(data.length_m) || data.frame !== 'map'))) throw new Error('路径数据格式无效');
      current = data; received = performance.now(); why = data.reason || '';
    } catch (error) {
      current = null; why = error.name === 'AbortError' ? '路径接口超时' : error.message;
    } finally {
      clearTimeout(timeout); busy = false; text(); scheduleDraw();
    }
  }
  setInterval(() => {
    if (performance.now()-received >= 2500) { current = null; text(); scheduleDraw(); }
    poll();
  }, 500);
  text(); poll();
})();
