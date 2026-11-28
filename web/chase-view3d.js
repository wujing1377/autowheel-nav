/**
 * Zero-dependency 3D Racing Chase-Cam Viewport for Segmented Live Point Clouds
 * + CAD-proportioned Shaded Electric Wheelchair Model.
 *
 * All coordinates are in `base_link` (X forward, Y left, Z up; ground plane Z = -0.13 m).
 */

const GROUND_Z = -0.13;

// Build a shaded 3D box (6 quads) in base_link coordinates
function makeBox(x0, x1, y0, y1, z0, z1, colors) {
  const v = [
    [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
    [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
  ];
  return [
    { pts: [v[4], v[5], v[6], v[7]], fill: colors.top, stroke: colors.edge },    // +Z top
    { pts: [v[1], v[2], v[6], v[5]], fill: colors.front, stroke: colors.edge },  // +X front
    { pts: [v[0], v[3], v[7], v[4]], fill: colors.back, stroke: colors.edge },   // -X back
    { pts: [v[3], v[2], v[6], v[7]], fill: colors.side, stroke: colors.edge },   // +Y left
    { pts: [v[0], v[1], v[5], v[4]], fill: colors.side, stroke: colors.edge },   // -Y right
  ];
}

// Build a cylinder along Y axis (for wheelchair wheels)
function makeWheelY(cx, cy, cz, radius, width, segs = 14) {
  const faces = [];
  const yL = cy + width * 0.5;
  const yR = cy - width * 0.5;
  const ringL = [];
  const ringR = [];
  for (let i = 0; i < segs; i++) {
    const a = (i / segs) * Math.PI * 2;
    const px = cx + Math.cos(a) * radius;
    const pz = cz + Math.sin(a) * radius;
    ringL.push([px, yL, pz]);
    ringR.push([px, yR, pz]);
  }
  // Tire tread quads
  for (let i = 0; i < segs; i++) {
    const j = (i + 1) % segs;
    faces.push({
      pts: [ringL[i], ringL[j], ringR[j], ringR[i]],
      fill: i % 2 === 0 ? '#1B2333' : '#232D42',
      stroke: 'rgba(148,163,184,0.12)',
    });
  }
  // Side discs + inner alloy hub
  faces.push({ pts: ringL, fill: '#263248', stroke: '#475569' });
  faces.push({ pts: ringR, fill: '#263248', stroke: '#475569' });
  const hubL = [];
  const hubR = [];
  const hr = radius * 0.52;
  for (let i = 0; i < 10; i++) {
    const a = (i / 10) * Math.PI * 2;
    hubL.push([cx + Math.cos(a) * hr, yL + 0.002, cz + Math.sin(a) * hr]);
    hubR.push([cx + Math.cos(a) * hr, yR - 0.002, cz + Math.sin(a) * hr]);
  }
  faces.push({ pts: hubL, fill: '#64748B', stroke: '#94A3B8' });
  faces.push({ pts: hubR, fill: '#64748B', stroke: '#94A3B8' });
  return faces;
}

// Build a cylinder along Z axis (for LiDAR puck)
function makeCylinderZ(cx, cy, z0, z1, radius, fillTop, fillSide, segs = 12) {
  const faces = [];
  const bot = [];
  const top = [];
  for (let i = 0; i < segs; i++) {
    const a = (i / segs) * Math.PI * 2;
    const px = cx + Math.cos(a) * radius;
    const py = cy + Math.sin(a) * radius;
    bot.push([px, py, z0]);
    top.push([px, py, z1]);
  }
  for (let i = 0; i < segs; i++) {
    const j = (i + 1) % segs;
    faces.push({ pts: [bot[i], bot[j], top[j], top[i]], fill: fillSide, stroke: 'rgba(56,189,248,0.28)' });
  }
  faces.push({ pts: top, fill: fillTop, stroke: '#38BDF8' });
  return faces;
}

function buildWheelchairMesh() {
  const faces = [];
  // Chassis & battery box
  faces.push(...makeBox(-0.18, 0.44, -0.20, 0.20, 0.05, 0.26, {
    top: '#1E293B', front: '#273449', back: '#151E2E', side: '#1A2436', edge: 'rgba(148,163,184,0.2)',
  }));
  // Footrest plate (extends forward to x = 0.78)
  faces.push(...makeBox(0.46, 0.76, -0.22, 0.22, 0.02, 0.06, {
    top: '#334155', front: '#475569', back: '#1E293B', side: '#293548', edge: 'rgba(52,211,153,0.35)',
  }));
  // Footrest support struts
  faces.push(...makeBox(0.42, 0.50, 0.17, 0.22, 0.05, 0.30, {
    top: '#475569', front: '#64748B', back: '#334155', side: '#475569', edge: 'rgba(148,163,184,0.25)',
  }));
  faces.push(...makeBox(0.42, 0.50, -0.22, -0.17, 0.05, 0.30, {
    top: '#475569', front: '#64748B', back: '#334155', side: '#475569', edge: 'rgba(148,163,184,0.25)',
  }));
  // Seat cushion
  faces.push(...makeBox(-0.14, 0.42, -0.23, 0.23, 0.28, 0.37, {
    top: '#2C3A52', front: '#243044', back: '#1B2536', side: '#212C3F', edge: 'rgba(148,163,184,0.22)',
  }));
  // Backrest cushion
  faces.push(...makeBox(-0.22, -0.11, -0.23, 0.23, 0.36, 0.88, {
    top: '#334155', front: '#2C3A52', back: '#1E293B', side: '#253247', edge: 'rgba(148,163,184,0.24)',
  }));
  // Armrests (left & right)
  for (const sy of [1, -1]) {
    faces.push(...makeBox(-0.14, 0.36, sy * 0.24 - 0.03, sy * 0.24 + 0.03, 0.54, 0.59, {
      top: '#475569', front: '#334155', back: '#334155', side: '#3B485E', edge: 'rgba(148,163,184,0.25)',
    }));
  }
  // Sensor mast at rear (-0.16, 0) rising to C16 at z = 1.32
  faces.push(...makeBox(-0.19, -0.13, -0.025, 0.025, 0.86, 1.25, {
    top: '#64748B', front: '#475569', back: '#334155', side: '#475569', edge: 'rgba(148,163,184,0.3)',
  }));
  // C16 3D LiDAR puck at (-0.16, 0, 1.32)
  faces.push(...makeCylinderZ(-0.16, 0.0, 1.25, 1.37, 0.065, '#38BDF8', '#0EA5E9', 12));
  // Dual front N10 2D LiDARs at (0.57, ±0.27, 0.41)
  faces.push(...makeCylinderZ(0.57, 0.27, 0.38, 0.44, 0.036, '#FB923C', '#C2410C', 8));
  faces.push(...makeCylinderZ(0.57, -0.27, 0.38, 0.44, 0.036, '#A78BFA', '#6D28D9', 8));
  // Rear drive wheels (x=0, y=±0.26, r=0.165, centered at z = GROUND_Z + 0.165 = 0.035)
  faces.push(...makeWheelY(0.0, 0.265, GROUND_Z + 0.165, 0.165, 0.055, 14));
  faces.push(...makeWheelY(0.0, -0.265, GROUND_Z + 0.165, 0.165, 0.055, 14));
  // Front swivel casters (x=0.54, y=±0.22, r=0.08)
  faces.push(...makeWheelY(0.54, 0.22, GROUND_Z + 0.08, 0.08, 0.035, 10));
  faces.push(...makeWheelY(0.54, -0.22, GROUND_Z + 0.08, 0.08, 0.035, 10));
  return faces;
}

export function createChaseView3D(canvas, opts = {}) {
  const ctx = canvas.getContext('2d');
  const meshFaces = buildWheelchairMesh();

  // Default racing chase-cam angles (behind wheelchair looking forward +X)
  const DEFAULT_CAM = { az: 0.0, el: 0.35, dist: 4.1, lookX: 1.45, lookZ: 0.38 };
  const cam = { ...DEFAULT_CAM };
  const targetCam = { ...DEFAULT_CAM };

  let obsPts = [];
  let gndPts = [];
  let lastObsAt = 0;
  let lastGndAt = 0;
  let showObs = true;
  let showGnd = true;
  let stopFrontM = 1.06;
  let collisionAction = 0; // 0=none, 1=stop, 2=slowdown, 3=approach
  let visible = true;
  let active = true;

  // Pointer orbit & pinch-zoom inside the 3D PiP
  const ptrs = new Map();
  let orbitStart = null;
  let pinchStart = null;

  canvas.addEventListener('pointerdown', e => {
    e.stopPropagation();
    ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY });
    try { canvas.setPointerCapture(e.pointerId); } catch (_err) {}
    if (ptrs.size >= 2) {
      orbitStart = null;
      const [a, b] = [...ptrs.values()];
      pinchStart = { dist: Math.max(8, Math.hypot(b.x - a.x, b.y - a.y)), camDist: targetCam.dist };
    } else {
      orbitStart = { x: e.clientX, y: e.clientY, az: targetCam.az, el: targetCam.el };
    }
  });

  canvas.addEventListener('pointermove', e => {
    if (!ptrs.has(e.pointerId)) return;
    e.stopPropagation();
    ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (pinchStart && ptrs.size >= 2) {
      const [a, b] = [...ptrs.values()];
      const d = Math.max(8, Math.hypot(b.x - a.x, b.y - a.y));
      targetCam.dist = Math.max(2.0, Math.min(10.0, pinchStart.camDist * (pinchStart.dist / d)));
      return;
    }
    if (orbitStart && ptrs.size === 1) {
      const dx = e.clientX - orbitStart.x;
      const dy = e.clientY - orbitStart.y;
      targetCam.az = orbitStart.az - dx * 0.011;
      targetCam.el = Math.max(0.10, Math.min(1.28, orbitStart.el + dy * 0.009));
    }
  });

  function releasePtr(e) {
    ptrs.delete(e.pointerId);
    try { if (canvas.hasPointerCapture(e.pointerId)) canvas.releasePointerCapture(e.pointerId); } catch (_err) {}
    if (ptrs.size < 2) pinchStart = null;
    if (ptrs.size === 0) orbitStart = null;
  }
  canvas.addEventListener('pointerup', releasePtr);
  canvas.addEventListener('pointercancel', releasePtr);
  canvas.addEventListener('lostpointercapture', releasePtr);

  canvas.addEventListener('wheel', e => {
    e.preventDefault();
    e.stopPropagation();
    targetCam.dist = Math.max(2.0, Math.min(10.0, targetCam.dist * Math.exp(e.deltaY * 0.0012)));
  }, { passive: false });

  canvas.addEventListener('dblclick', e => {
    e.stopPropagation();
    Object.assign(targetCam, DEFAULT_CAM);
  });

  function buildCameraBasis(width, height) {
    // Camera orbits behind the wheelchair around (lookX, 0, lookZ)
    const cosEl = Math.cos(cam.el);
    const sinEl = Math.sin(cam.el);
    const cx = cam.lookX - Math.cos(cam.az) * cosEl * cam.dist;
    const cy = -Math.sin(cam.az) * cosEl * cam.dist;
    const cz = cam.lookZ + sinEl * cam.dist;

    // Forward unit vector (from camera toward look target)
    let fx = cam.lookX - cx;
    let fy = 0 - cy;
    let fz = cam.lookZ - cz;
    const fl = Math.hypot(fx, fy, fz) || 1;
    fx /= fl; fy /= fl; fz /= fl;

    // Right = normalize(forward x worldUp(0,0,1))
    let rx = fy;
    let ry = -fx;
    let rz = 0;
    const rl = Math.hypot(rx, ry) || 1;
    rx /= rl; ry /= rl;

    // Up = right x forward
    const ux = ry * fz - rz * fy;
    const uy = rz * fx - rx * fz;
    const uz = rx * fy - ry * fx;

    const focal = Math.min(width, height) * 1.18;
    return { cx, cy, cz, fx, fy, fz, rx, ry, rz, ux, uy, uz, focal, hw: width * 0.5, hh: height * 0.54 };
  }

  function project(x, y, z, b) {
    const dx = x - b.cx;
    const dy = y - b.cy;
    const dz = z - b.cz;
    const depth = dx * b.fx + dy * b.fy + dz * b.fz;
    if (depth < 0.25) return null;
    const px = dx * b.rx + dy * b.ry + dz * b.rz;
    const py = dx * b.ux + dy * b.uy + dz * b.uz;
    const scale = b.focal / depth;
    return [b.hw + px * scale, b.hh - py * scale, depth, scale];
  }

  function drawLine3D(x0, y0, z0, x1, y1, z1, b) {
    const a = project(x0, y0, z0, b);
    const p = project(x1, y1, z1, b);
    if (!a || !p) return;
    ctx.beginPath();
    ctx.moveTo(a[0], a[1]);
    ctx.lineTo(p[0], p[1]);
    ctx.stroke();
  }

  function drawPoly3D(pts, b, fill, stroke, lineWidth = 1) {
    const proj = [];
    for (let i = 0; i < pts.length; i++) {
      const p = project(pts[i][0], pts[i][1], pts[i][2], b);
      if (!p) return;
      proj.push(p);
    }
    ctx.beginPath();
    ctx.moveTo(proj[0][0], proj[0][1]);
    for (let i = 1; i < proj.length; i++) ctx.lineTo(proj[i][0], proj[i][1]);
    ctx.closePath();
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lineWidth; ctx.stroke(); }
  }

  function render(now) {
    if (!active) return;
    // Smooth camera damping
    cam.az += (targetCam.az - cam.az) * 0.22;
    cam.el += (targetCam.el - cam.el) * 0.22;
    cam.dist += (targetCam.dist - cam.dist) * 0.22;

    if (visible && canvas.clientWidth > 0 && canvas.clientHeight > 0) {
      const w = canvas.clientWidth;
      const h = canvas.clientHeight;
      const dpr = window.devicePixelRatio || 1;
      if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
        canvas.width = Math.round(w * dpr);
        canvas.height = Math.round(h * dpr);
      }
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

      // Deep night cockpit sky-to-road gradient
      const bg = ctx.createLinearGradient(0, 0, 0, h);
      bg.addColorStop(0.0, '#070B14');
      bg.addColorStop(0.45, '#0B1220');
      bg.addColorStop(1.0, '#060A12');
      ctx.fillStyle = bg;
      ctx.fillRect(0, 0, w, h);

      const b = buildCameraBasis(w, h);

      // 1. Perspective floor grid & forward range arcs (2m, 4m, 8m, 12m)
      ctx.lineWidth = 1;
      for (let gx = -2; gx <= 14; gx += 2) {
        const fade = Math.max(0.03, 0.14 - Math.abs(gx) * 0.008);
        ctx.strokeStyle = `rgba(148, 163, 184, ${fade.toFixed(3)})`;
        drawLine3D(gx, -8, GROUND_Z, gx, 8, GROUND_Z, b);
      }
      for (let gy = -8; gy <= 8; gy += 2) {
        const isCenter = gy === 0;
        ctx.strokeStyle = isCenter ? 'rgba(56, 189, 248, 0.20)' : 'rgba(148, 163, 184, 0.08)';
        drawLine3D(-2, gy, GROUND_Z, 14, gy, GROUND_Z, b);
      }
      // Concentric range arcs ahead of wheelchair
      for (const r of [2, 4, 8]) {
        ctx.strokeStyle = r === 2 ? 'rgba(56, 189, 248, 0.22)' : 'rgba(148, 163, 184, 0.11)';
        ctx.beginPath();
        let started = false;
        for (let deg = -65; deg <= 65; deg += 5) {
          const rad = (deg * Math.PI) / 180;
          const p = project(Math.cos(rad) * r, Math.sin(rad) * r, GROUND_Z, b);
          if (!p) { started = false; continue; }
          if (!started) { ctx.moveTo(p[0], p[1]); started = true; }
          else ctx.lineTo(p[0], p[1]);
        }
        ctx.stroke();
      }

      // 2. Safety polygons on ground plane (PolygonSlowdown + PolygonStop)
      const slowFront = Math.max(1.35, stopFrontM + 0.25);
      const isSlow = collisionAction === 2 || collisionAction === 3;
      const isStop = collisionAction === 1;
      drawPoly3D(
        [[slowFront, 0.58, GROUND_Z], [slowFront, -0.58, GROUND_Z], [-0.60, -0.58, GROUND_Z], [-0.60, 0.58, GROUND_Z]],
        b,
        isSlow ? 'rgba(245, 158, 11, 0.16)' : 'rgba(245, 158, 11, 0.03)',
        isSlow ? 'rgba(251, 191, 36, 0.85)' : 'rgba(245, 158, 11, 0.30)',
        isSlow ? 1.5 : 1,
      );
      drawPoly3D(
        [[stopFrontM, 0.50, GROUND_Z], [stopFrontM, -0.50, GROUND_Z], [-0.53, -0.50, GROUND_Z], [-0.53, 0.50, GROUND_Z]],
        b,
        isStop ? 'rgba(239, 68, 68, 0.28)' : 'rgba(239, 68, 68, 0.05)',
        isStop ? '#F87171' : 'rgba(239, 68, 68, 0.52)',
        isStop ? 1.8 : 1.1,
      );

      // Soft chassis drop shadow
      drawPoly3D(
        [[0.78, 0.32, GROUND_Z + 0.004], [0.78, -0.32, GROUND_Z + 0.004], [-0.28, -0.32, GROUND_Z + 0.004], [-0.28, 0.32, GROUND_Z + 0.004]],
        b, 'rgba(0, 0, 0, 0.52)', 'rgba(52, 211, 153, 0.35)', 1,
      );

      // 3. Segmented Ground 3D Points (cool cyan-slate, fades with depth)
      const gndFresh = showGnd && gndPts.length > 0 && (now - lastGndAt < 2500);
      if (gndFresh) {
        for (let i = 0; i < gndPts.length; i += 3) {
          const p = project(gndPts[i], gndPts[i + 1], gndPts[i + 2], b);
          if (!p || p[0] < -4 || p[0] > w + 4 || p[1] < -4 || p[1] > h + 4) continue;
          const alpha = Math.max(0.14, Math.min(0.62, 1.0 - p[2] / 22.0));
          const sz = Math.max(1.2, Math.min(2.6, 5.8 / p[2]));
          ctx.fillStyle = `rgba(56, 189, 248, ${alpha.toFixed(2)})`;
          ctx.fillRect(p[0] - sz * 0.5, p[1] - sz * 0.5, sz, sz);
        }
      }

      // 4. Depth-sort wheelchair faces + obstacle points together so front obstacles occlude cleanly
      const drawQueue = [];
      for (let i = 0; i < meshFaces.length; i++) {
        const f = meshFaces[i];
        let sx = 0, sy = 0, sz = 0;
        for (let k = 0; k < f.pts.length; k++) {
          sx += f.pts[k][0]; sy += f.pts[k][1]; sz += f.pts[k][2];
        }
        const inv = 1 / f.pts.length;
        const depth = (sx * inv - b.cx) * b.fx + (sy * inv - b.cy) * b.fy + (sz * inv - b.cz) * b.fz;
        if (depth > 0.25) drawQueue.push({ kind: 0, depth, face: f });
      }

      const obsFresh = showObs && obsPts.length > 0 && (now - lastObsAt < 2500);
      if (obsFresh) {
        for (let i = 0; i < obsPts.length; i += 3) {
          const ox = obsPts[i], oy = obsPts[i + 1], oz = obsPts[i + 2];
          const p = project(ox, oy, oz, b);
          if (!p || p[0] < -4 || p[0] > w + 4 || p[1] < -4 || p[1] > h + 4) continue;
          drawQueue.push({ kind: 1, depth: p[2], sx: p[0], sy: p[1], zg: oz - GROUND_Z });
        }
      }

      drawQueue.sort((a, c) => c.depth - a.depth);

      for (let i = 0; i < drawQueue.length; i++) {
        const item = drawQueue[i];
        if (item.kind === 0) {
          drawPoly3D(item.face.pts, b, item.face.fill, item.face.stroke, 0.8);
        } else {
          const alpha = Math.max(0.28, Math.min(0.95, 1.15 - item.depth / 20.0));
          const sz = Math.max(1.6, Math.min(3.8, 8.5 / item.depth));
          // Height-coded obstacle palette: low curb = amber, body-height = coral/orange, overhead = violet
          let rgb;
          if (item.zg < 0.42) rgb = '251, 191, 36';
          else if (item.zg <= 1.40) rgb = '251, 113, 133';
          else rgb = '167, 139, 250';
          ctx.fillStyle = `rgba(${rgb}, ${alpha.toFixed(2)})`;
          ctx.fillRect(item.sx - sz * 0.5, item.sy - sz * 0.5, sz, sz);
        }
      }

      // Subtle waiting hint when no 3D cloud stream yet
      if (!gndFresh && !obsFresh) {
        ctx.fillStyle = 'rgba(148, 163, 184, 0.55)';
        ctx.font = '500 10.5px "Inter", system-ui';
        ctx.textAlign = 'center';
        ctx.fillText('等待 3D 分割点云…', w * 0.5, h * 0.24);
        ctx.textAlign = 'start';
      }
    }
    requestAnimationFrame(render);
  }

  requestAnimationFrame(render);

  return {
    setCloud(data) {
      const now = performance.now();
      if (Array.isArray(data.obs)) { obsPts = data.obs; lastObsAt = now; }
      if (Array.isArray(data.gnd)) { gndPts = data.gnd; lastGndAt = now; }
    },
    setSafety(frontM, actionType) {
      if (Number.isFinite(frontM)) stopFrontM = frontM;
      if (Number.isFinite(actionType)) collisionAction = actionType;
    },
    setFilters({ obs, gnd }) {
      if (obs !== undefined) showObs = Boolean(obs);
      if (gnd !== undefined) showGnd = Boolean(gnd);
    },
    setVisible(v) { visible = Boolean(v); },
    resetCamera() { Object.assign(targetCam, DEFAULT_CAM); },
    destroy() { active = false; },
  };
}
