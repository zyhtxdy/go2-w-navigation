// 附加到公共控制台脚本。拖动只编辑本地任务草稿。
(() => {
  'use strict';
  const hint = $('addStop').closest('.seg-row').nextElementSibling;
  hint.append(' 在加站点模式下，单击使用默认朝向，按住左键拖出方向可指定朝向。');
  const dragThreshold = 6;
  let gesture = null;

  function arrow(x, y, endX, endY, color) {
    const angle = Math.atan2(endY - y, endX - x);
    const head = 5;
    g.save();
    g.strokeStyle = color;
    g.lineWidth = 2;
    g.setLineDash([]);
    g.beginPath();
    g.moveTo(x, y);
    g.lineTo(endX, endY);
    g.lineTo(endX - head * Math.cos(angle - .6), endY - head * Math.sin(angle - .6));
    g.moveTo(endX, endY);
    g.lineTo(endX - head * Math.cos(angle + .6), endY - head * Math.sin(angle + .6));
    g.stroke();
    g.restore();
  }

  const baseMarker = marker;
  marker = function (stop, x, y, hollow, color) {
    baseMarker(stop, x, y, hollow, color);
    if (stop.type === 'pass' && Number.isFinite(stop.yaw_deg)) {
      const yaw = stop.yaw_deg * Math.PI / 180;
      arrow(x, y, x + 17 * Math.cos(yaw), y - 17 * Math.sin(yaw), color || TYPE_COLOR(stop.type));
    }
  };

  const baseDraw = draw;
  draw = function () {
    baseDraw();
    if (!gesture || !gesture.dragged || mode !== 'stop' || gesture.map !== selectedMap) return;
    const {start, end} = gesture;
    arrow(SX(start.x), SY(start.y), end.x, end.y, TYPE_COLOR(newType));
  };

  // Capture before the public canvas handler, which treats every drag as panning.
  cv.addEventListener('pointerdown', event => {
    if (mode !== 'stop' || !selectedMap || event.pointerType !== 'mouse' || event.button !== 0) return;
    const screen = eventPoint(event);
    const start = toWorld(screen.x, screen.y);
    if (!insideMap(start)) return;
    event.stopImmediatePropagation();
    stopFollow();
    cv.setPointerCapture(event.pointerId);
    gesture = {id: event.pointerId, map: selectedMap, screen, start, end: screen, dragged: false};
  }, true);

  function updateEnd(event, current) {
    current.end = eventPoint(event);
    current.dragged = Math.hypot(current.end.x - current.screen.x,
      current.end.y - current.screen.y) >= dragThreshold;
  }

  cv.addEventListener('pointermove', event => {
    if (!gesture || gesture.id !== event.pointerId) return;
    updateEnd(event, gesture);
    scheduleDraw();
  }, true);

  function finish(event) {
    if (!gesture || gesture.id !== event.pointerId) return;
    event.stopImmediatePropagation();
    const current = gesture;
    gesture = null;
    if (event.type === 'pointerup' && mode === 'stop' && current.map === selectedMap) {
      updateEnd(event, current);
      const index = stops.length;
      mapClick(current.start, current.screen);
      if (current.dragged && stops.length > index) {
        // The console uses map +X to the right and +Y up at every zoom level.
        stops[index].yaw_deg = Math.round(Math.atan2(current.screen.y - current.end.y,
          current.end.x - current.screen.x) * 180 / Math.PI);
        renderEditor();
      }
    }
    scheduleDraw();
  }
  for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    cv.addEventListener(type, finish, true);
  }
})();
