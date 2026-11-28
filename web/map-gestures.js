/**
 * Shared 2D Map Viewport Gesture Controller:
 * - Multi-touch pinch-to-zoom + simultaneous 2-finger pan (mobile & tablet)
 * - Cursor-anchored mouse wheel zoom (desktop)
 * - Single-finger pan OR custom tool drag (initial pose / goal / waypoints)
 * - Double-click / double-tap zoom-in in view mode
 * - Smooth programmatic zoom (for +/- buttons)
 */
export function attachMapGestures(canvas, opts) {
  const minPpm = opts.minPpm ?? 8;
  const maxPpm = opts.maxPpm ?? 170;
  const pointers = new Map();
  let panState = null;
  let pinchState = null;
  let toolDrag = false;
  let lastTapTime = 0;
  let lastTapPos = null;

  function clampPpm(v) {
    return Math.max(minPpm, Math.min(maxPpm, v));
  }

  function screenToWorld(clientX, clientY, c, p) {
    const rect = canvas.getBoundingClientRect();
    const cx = clientX - rect.left;
    const cy = clientY - rect.top;
    return [c[0] + (cx - rect.width / 2) / p, c[1] - (cy - rect.height / 2) / p];
  }

  function zoomAt(clientX, clientY, factor) {
    const prevPpm = opts.getPpm();
    const nextPpm = clampPpm(prevPpm * factor);
    if (Math.abs(nextPpm - prevPpm) < 1e-6) return;
    const prevCenter = opts.getCenter();
    const rect = canvas.getBoundingClientRect();
    const dx = clientX - rect.left - rect.width / 2;
    const dy = clientY - rect.top - rect.height / 2;
    const wx = prevCenter[0] + dx / prevPpm;
    const wy = prevCenter[1] - dy / prevPpm;
    opts.setPpm(nextPpm);
    opts.setCenter([wx - dx / nextPpm, wy + dy / nextPpm]);
  }

  function startPinch() {
    const pts = [...pointers.values()];
    if (pts.length < 2) return;
    if (toolDrag) {
      toolDrag = false;
      opts.onToolCancel?.();
    }
    panState = null;
    const [a, b] = pts;
    const midX = (a.x + b.x) * 0.5;
    const midY = (a.y + b.y) * 0.5;
    const dist = Math.max(8, Math.hypot(b.x - a.x, b.y - a.y));
    const curCenter = opts.getCenter();
    const curPpm = opts.getPpm();
    pinchState = {
      startDist: dist,
      startPpm: curPpm,
      anchorWorld: screenToWorld(midX, midY, curCenter, curPpm),
    };
    opts.onUserPan?.();
  }

  canvas.addEventListener('pointerdown', event => {
    if (event.button && event.button !== 0) return;
    pointers.set(event.pointerId, { x: event.clientX, y: event.clientY });
    try { canvas.setPointerCapture(event.pointerId); } catch (_err) {}

    if (pointers.size >= 2) {
      startPinch();
      return;
    }

    const isView = !opts.isViewMode || opts.isViewMode();
    if (isView) {
      // Double-tap / double-click zoom-in in view mode
      const now = performance.now();
      if (lastTapPos && now - lastTapTime < 300 &&
          Math.hypot(event.clientX - lastTapPos[0], event.clientY - lastTapPos[1]) < 28) {
        lastTapTime = 0;
        lastTapPos = null;
        zoomAt(event.clientX, event.clientY, 1.5);
        return;
      }
      lastTapTime = now;
      lastTapPos = [event.clientX, event.clientY];
      panState = {
        startX: event.clientX,
        startY: event.clientY,
        startCenter: [...opts.getCenter()],
        moved: false,
      };
    } else {
      toolDrag = true;
      const rect = canvas.getBoundingClientRect();
      opts.onToolDown?.(event.clientX - rect.left, event.clientY - rect.top);
    }
  });

  canvas.addEventListener('pointermove', event => {
    if (!pointers.has(event.pointerId)) return;
    pointers.set(event.pointerId, { x: event.clientX, y: event.clientY });

    if (pinchState && pointers.size >= 2) {
      const [a, b] = [...pointers.values()];
      const midX = (a.x + b.x) * 0.5;
      const midY = (a.y + b.y) * 0.5;
      const dist = Math.max(8, Math.hypot(b.x - a.x, b.y - a.y));
      const nextPpm = clampPpm(pinchState.startPpm * (dist / pinchState.startDist));
      const rect = canvas.getBoundingClientRect();
      const dx = midX - rect.left - rect.width / 2;
      const dy = midY - rect.top - rect.height / 2;
      opts.setPpm(nextPpm);
      opts.setCenter([
        pinchState.anchorWorld[0] - dx / nextPpm,
        pinchState.anchorWorld[1] + dy / nextPpm,
      ]);
      return;
    }

    if (panState && pointers.size === 1) {
      const dx = event.clientX - panState.startX;
      const dy = event.clientY - panState.startY;
      if (!panState.moved && Math.hypot(dx, dy) > 4) {
        panState.moved = true;
        opts.onUserPan?.();
      }
      const p = opts.getPpm();
      opts.setCenter([panState.startCenter[0] - dx / p, panState.startCenter[1] + dy / p]);
      return;
    }

    if (toolDrag && pointers.size === 1) {
      const rect = canvas.getBoundingClientRect();
      opts.onToolMove?.(event.clientX - rect.left, event.clientY - rect.top);
    }
  });

  function endPointer(event, cancelled = false) {
    pointers.delete(event.pointerId);
    try {
      if (canvas.hasPointerCapture(event.pointerId)) canvas.releasePointerCapture(event.pointerId);
    } catch (_err) {}

    if (pinchState) {
      if (pointers.size < 2) {
        pinchState = null;
        // Transition remaining single finger smoothly into pan if in view mode
        if (pointers.size === 1 && (!opts.isViewMode || opts.isViewMode())) {
          const [rem] = [...pointers.values()];
          panState = {
            startX: rem.x,
            startY: rem.y,
            startCenter: [...opts.getCenter()],
            moved: true,
          };
        }
      }
      return;
    }

    if (panState) {
      panState = null;
      return;
    }

    if (toolDrag) {
      toolDrag = false;
      if (cancelled) opts.onToolCancel?.();
      else opts.onToolUp?.();
    }
  }

  canvas.addEventListener('pointerup', e => endPointer(e, false));
  canvas.addEventListener('pointercancel', e => endPointer(e, true));
  canvas.addEventListener('lostpointercapture', e => endPointer(e, true));

  canvas.addEventListener('wheel', event => {
    event.preventDefault();
    const factor = Math.exp(-event.deltaY * 0.0012);
    zoomAt(event.clientX, event.clientY, factor);
  }, { passive: false });

  // Prevent iOS Safari native pinch gesture on canvas
  canvas.addEventListener('gesturestart', e => e.preventDefault(), { passive: false });
  canvas.addEventListener('gesturechange', e => e.preventDefault(), { passive: false });

  return {
    zoomBy(factor) {
      const rect = canvas.getBoundingClientRect();
      zoomAt(rect.left + rect.width * 0.5, rect.top + rect.height * 0.5, factor);
    },
  };
}
