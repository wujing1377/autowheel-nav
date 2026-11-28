/**
 * Zero-dependency WebGL 3D Live Point Cloud Viewer with the real Gazebo `wheelchair.glb` model.
 * All coordinates are in ROS `base_link` (X forward, Y left, Z up; floor at Z = -0.13 m).
 */

const GROUND_Z = -0.13;

// ---- Minimal Column-Major Mat4 Utilities ----
function mat4Identity() {
  return new Float32Array([1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  0, 0, 0, 1]);
}

function mat4Mul(a, b) {
  const out = new Float32Array(16);
  for (let c = 0; c < 4; c++) {
    const b0 = b[c * 4], b1 = b[c * 4 + 1], b2 = b[c * 4 + 2], b3 = b[c * 4 + 3];
    out[c * 4]     = a[0] * b0 + a[4] * b1 + a[8]  * b2 + a[12] * b3;
    out[c * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9]  * b2 + a[13] * b3;
    out[c * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
    out[c * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
  }
  return out;
}

function mat4FromTRS(t, q, s) {
  const tx = t ? t[0] : 0, ty = t ? t[1] : 0, tz = t ? t[2] : 0;
  const x = q ? q[0] : 0, y = q ? q[1] : 0, z = q ? q[2] : 0, w = q ? q[3] : 1;
  const sx = s ? s[0] : 1, sy = s ? s[1] : 1, sz = s ? s[2] : 1;
  const x2 = x + x, y2 = y + y, z2 = z + z;
  const xx = x * x2, xy = x * y2, xz = x * z2;
  const yy = y * y2, yz = y * z2, zz = z * z2;
  const wx = w * x2, wy = w * y2, wz = w * z2;
  return new Float32Array([
    (1 - (yy + zz)) * sx, (xy + wz) * sx,       (xz - wy) * sx,       0,
    (xy - wz) * sy,       (1 - (xx + zz)) * sy, (yz + wx) * sy,       0,
    (xz + wy) * sz,       (yz - wx) * sz,       (1 - (xx + yy)) * sz, 0,
    tx,                   ty,                   tz,                   1,
  ]);
}

function mat4Perspective(fovRad, aspect, near, far) {
  const f = 1.0 / Math.tan(fovRad * 0.5);
  const nf = 1.0 / (near - far);
  return new Float32Array([
    f / aspect, 0, 0, 0,
    0, f, 0, 0,
    0, 0, (far + near) * nf, -1,
    0, 0, 2 * far * near * nf, 0,
  ]);
}

function mat4LookAt(eye, target, up) {
  let fx = target[0] - eye[0], fy = target[1] - eye[1], fz = target[2] - eye[2];
  const fl = Math.hypot(fx, fy, fz) || 1;
  fx /= fl; fy /= fl; fz /= fl;
  let rx = fy * up[2] - fz * up[1];
  let ry = fz * up[0] - fx * up[2];
  let rz = fx * up[1] - fy * up[0];
  const rl = Math.hypot(rx, ry, rz) || 1;
  rx /= rl; ry /= rl; rz /= rl;
  const ux = ry * fz - rz * fy;
  const uy = rz * fx - rx * fz;
  const uz = rx * fy - ry * fx;
  return new Float32Array([
    rx, ux, -fx, 0,
    ry, uy, -fy, 0,
    rz, uz, -fz, 0,
    -(rx * eye[0] + ry * eye[1] + rz * eye[2]),
    -(ux * eye[0] + uy * eye[1] + uz * eye[2]),
    (fx * eye[0] + fy * eye[1] + fz * eye[2]),
    1,
  ]);
}

// ---- GLSL Shaders ----
const MESH_VS = `
  attribute vec3 aPos;
  attribute vec3 aNorm;
  uniform mat4 uVP;
  uniform mat4 uModel;
  varying vec3 vWorldPos;
  varying vec3 vNormal;
  void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNormal = normalize(mat3(uModel) * aNorm);
    gl_Position = uVP * wp;
  }
`;

const MESH_FS = `
  precision mediump float;
  uniform vec3 uBaseColor;
  uniform float uMetallic;
  uniform float uRoughness;
  uniform vec3 uEye;
  varying vec3 vWorldPos;
  varying vec3 vNormal;
  void main() {
    vec3 N = normalize(vNormal);
    vec3 V = normalize(uEye - vWorldPos);
    // Lift dark sRGB albedo slightly for crisp dark-cockpit readability
    vec3 albedo = pow(max(uBaseColor, vec3(0.0)), vec3(0.48));
    albedo = mix(albedo, vec3(0.16, 0.22, 0.30), 0.10);

    // 3-point studio lighting (key + cyan rim + hemisphere ambient)
    vec3 L1 = normalize(vec3(2.5, 2.2, 4.5));
    vec3 L2 = normalize(vec3(-3.0, -2.5, 2.4));
    float diff1 = max(dot(N, L1), 0.0);
    float diff2 = max(dot(N, L2), 0.0);
    float hemi = 0.5 + 0.5 * N.z;
    vec3 amb = mix(vec3(0.16, 0.20, 0.27), vec3(0.40, 0.48, 0.58), hemi);

    vec3 H1 = normalize(L1 + V);
    vec3 H2 = normalize(L2 + V);
    float shininess = mix(96.0, 12.0, clamp(uRoughness, 0.05, 1.0));
    float spec1 = pow(max(dot(N, H1), 0.0), shininess);
    float spec2 = pow(max(dot(N, H2), 0.0), shininess * 0.6);
    float fresnel = pow(1.0 - max(dot(N, V), 0.0), 3.0);

    vec3 specColor = mix(vec3(0.26), albedo * 1.15 + vec3(0.20), uMetallic);
    vec3 color = albedo * (amb + diff1 * vec3(0.95, 0.97, 1.0) + diff2 * vec3(0.28, 0.44, 0.60))
               + specColor * (spec1 * 0.72 + spec2 * 0.28)
               + vec3(0.14, 0.42, 0.60) * fresnel * (0.22 + 0.35 * uMetallic);
    gl_FragColor = vec4(clamp(color, 0.0, 1.0), 1.0);
  }
`;

const LINE_VS = `
  attribute vec3 aPos;
  uniform mat4 uVP;
  void main() {
    gl_Position = uVP * vec4(aPos, 1.0);
  }
`;

const LINE_FS = `
  precision mediump float;
  uniform vec4 uColor;
  void main() {
    gl_FragColor = uColor;
  }
`;

const POINT_VS = `
  attribute vec3 aPos;
  uniform mat4 uVP;
  uniform float uPointScale;
  uniform float uMinSize;
  uniform float uMaxSize;
  varying float vDepth;
  varying float vZg;
  void main() {
    vec4 clip = uVP * vec4(aPos, 1.0);
    gl_Position = clip;
    vDepth = max(clip.w, 0.5);
    vZg = aPos.z + 0.13;
    gl_PointSize = clamp(uPointScale / vDepth, uMinSize, uMaxSize);
  }
`;

const POINT_FS = `
  precision mediump float;
  uniform int uMode; // 0 = ground, 1 = height-coded obstacle
  varying float vDepth;
  varying float vZg;
  void main() {
    vec2 d = gl_PointCoord - vec2(0.5);
    if (dot(d, d) > 0.25) discard;
    if (uMode == 0) {
      float a = clamp(0.68 - vDepth / 26.0, 0.12, 0.62);
      gl_FragColor = vec4(0.22, 0.74, 0.97, a);
    } else {
      vec3 rgb;
      if (vZg < 0.42) rgb = vec3(0.984, 0.749, 0.141);       // low obstacle (amber)
      else if (vZg <= 1.40) rgb = vec3(0.984, 0.443, 0.522); // structural obstacle (coral)
      else rgb = vec3(0.655, 0.545, 0.980);                  // overhead canopy (violet)
      float a = clamp(1.10 - vDepth / 22.0, 0.28, 0.95);
      gl_FragColor = vec4(rgb, a);
    }
  }
`;

function compileShader(gl, type, src) {
  const s = gl.createShader(type);
  gl.shaderSource(s, src);
  gl.compileShader(s);
  if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
    throw new Error(gl.getShaderInfoLog(s) || 'shader compile error');
  }
  return s;
}

function createProgram(gl, vs, fs) {
  const p = gl.createProgram();
  gl.attachShader(p, compileShader(gl, gl.VERTEX_SHADER, vs));
  gl.attachShader(p, compileShader(gl, gl.FRAGMENT_SHADER, fs));
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
    throw new Error(gl.getProgramInfoLog(p) || 'program link error');
  }
  return p;
}

// Parse binary GLB (glTF 2.0) and upload node 1 (`base_link` ROS Z-up subtree) directly to GPU
function parseWheelchairGlb(gl, arrayBuffer) {
  const dv = new DataView(arrayBuffer);
  if (dv.getUint32(0, true) !== 0x46546C67) throw new Error('Invalid GLB header');
  const jsonLen = dv.getUint32(12, true);
  const gltf = JSON.parse(new TextDecoder().decode(new Uint8Array(arrayBuffer, 20, jsonLen)));
  const binOff = 20 + jsonLen + 8;
  const binBuf = arrayBuffer.slice(binOff);

  function readAccessor(accIdx) {
    const acc = gltf.accessors[accIdx];
    const bv = gltf.bufferViews[acc.bufferView];
    const byteOffset = (bv.byteOffset || 0) + (acc.byteOffset || 0);
    const numComp = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4 }[acc.type] || 1;
    const total = acc.count * numComp;
    if (acc.componentType === 5126) return new Float32Array(binBuf, byteOffset, total);
    if (acc.componentType === 5123) return new Uint16Array(binBuf, byteOffset, total);
    if (acc.componentType === 5125) return new Uint32Array(binBuf, byteOffset, total);
    throw new Error(`Unsupported componentType ${acc.componentType}`);
  }

  const materials = (gltf.materials || []).map(m => {
    const pbr = m.pbrMetallicRoughness || {};
    const c = pbr.baseColorFactor || [0.5, 0.5, 0.5, 1];
    return {
      color: [c[0], c[1], c[2]],
      metallic: pbr.metallicFactor ?? 0.2,
      roughness: pbr.roughnessFactor ?? 0.6,
    };
  });

  // Upload each mesh's primitives once to GPU
  const gpuMeshes = (gltf.meshes || []).map(mesh => (mesh.primitives || []).map(prim => {
    const pos = readAccessor(prim.attributes.POSITION);
    const norm = readAccessor(prim.attributes.NORMAL);
    const idx = readAccessor(prim.indices);
    const posBuf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
    gl.bufferData(gl.ARRAY_BUFFER, pos, gl.STATIC_DRAW);
    const normBuf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, normBuf);
    gl.bufferData(gl.ARRAY_BUFFER, norm, gl.STATIC_DRAW);
    const idxBuf = gl.createBuffer();
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, idxBuf);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, idx, gl.STATIC_DRAW);
    const mat = materials[prim.material] || { color: [0.5, 0.5, 0.5], metallic: 0.2, roughness: 0.6 };
    return { posBuf, normBuf, idxBuf, count: idx.length, idxType: idx instanceof Uint32Array ? gl.UNSIGNED_INT : gl.UNSIGNED_SHORT, mat };
  }));

  // Walk `base_link` subtree (node 1 is already ROS Z-up with floor at z=0 -> shift -0.13m to base_link)
  const nodes = gltf.nodes || [];
  let rootIdx = nodes.findIndex(n => n.name === 'base_link');
  if (rootIdx < 0) rootIdx = 0;
  const rootMat = mat4FromTRS([0, 0, GROUND_Z], null, null);
  const drawables = [];

  function walk(nodeIdx, parentMat) {
    const n = nodes[nodeIdx];
    if (!n) return;
    const local = n.matrix ? new Float32Array(n.matrix) : mat4FromTRS(n.translation, n.rotation, n.scale);
    const world = mat4Mul(parentMat, local);
    if (n.mesh !== undefined && gpuMeshes[n.mesh]) {
      for (const prim of gpuMeshes[n.mesh]) {
        drawables.push({ prim, model: world });
      }
    }
    for (const child of (n.children || [])) walk(child, world);
  }
  walk(rootIdx, rootMat);
  return drawables;
}

function buildFloorGeometry() {
  const grid = [];
  for (let gx = -2; gx <= 14; gx += 2) {
    grid.push(gx, -8, GROUND_Z, gx, 8, GROUND_Z);
  }
  for (let gy = -8; gy <= 8; gy += 2) {
    if (gy === 0) continue;
    grid.push(-2, gy, GROUND_Z, 14, gy, GROUND_Z);
  }
  const centerLine = [-2, 0, GROUND_Z + 0.002, 14, 0, GROUND_Z + 0.002];
  const arcs = [];
  for (const r of [2, 4, 8]) {
    for (let deg = -65; deg < 65; deg += 5) {
      const a0 = (deg * Math.PI) / 180;
      const a1 = ((deg + 5) * Math.PI) / 180;
      arcs.push(Math.cos(a0) * r, Math.sin(a0) * r, GROUND_Z + 0.003);
      arcs.push(Math.cos(a1) * r, Math.sin(a1) * r, GROUND_Z + 0.003);
    }
  }
  return {
    grid: new Float32Array(grid),
    centerLine: new Float32Array(centerLine),
    arcs: new Float32Array(arcs),
  };
}

function rectLoop(x0, x1, y0, y1, z) {
  return new Float32Array([
    x0, y0, z, x1, y0, z,
    x1, y0, z, x1, y1, z,
    x1, y1, z, x0, y1, z,
    x0, y1, z, x0, y0, z,
  ]);
}

function rectFill(x0, x1, y0, y1, z) {
  return new Float32Array([
    x0, y0, z, x1, y0, z, x1, y1, z,
    x0, y0, z, x1, y1, z, x0, y1, z,
  ]);
}

export function createChaseView3D(canvas) {
  const gl = canvas.getContext('webgl', { antialias: true, alpha: false, powerPreference: 'high-performance' });
  if (!gl) {
    return {
      setCloud() {}, setSafety() {}, setFilters() {}, setVisible() {}, resetCamera() {}, destroy() {},
    };
  }

  const meshProg = createProgram(gl, MESH_VS, MESH_FS);
  const lineProg = createProgram(gl, LINE_VS, LINE_FS);
  const pointProg = createProgram(gl, POINT_VS, POINT_FS);

  const mLoc = {
    aPos: gl.getAttribLocation(meshProg, 'aPos'),
    aNorm: gl.getAttribLocation(meshProg, 'aNorm'),
    uVP: gl.getUniformLocation(meshProg, 'uVP'),
    uModel: gl.getUniformLocation(meshProg, 'uModel'),
    uBaseColor: gl.getUniformLocation(meshProg, 'uBaseColor'),
    uMetallic: gl.getUniformLocation(meshProg, 'uMetallic'),
    uRoughness: gl.getUniformLocation(meshProg, 'uRoughness'),
    uEye: gl.getUniformLocation(meshProg, 'uEye'),
  };
  const lLoc = {
    aPos: gl.getAttribLocation(lineProg, 'aPos'),
    uVP: gl.getUniformLocation(lineProg, 'uVP'),
    uColor: gl.getUniformLocation(lineProg, 'uColor'),
  };
  const pLoc = {
    aPos: gl.getAttribLocation(pointProg, 'aPos'),
    uVP: gl.getUniformLocation(pointProg, 'uVP'),
    uPointScale: gl.getUniformLocation(pointProg, 'uPointScale'),
    uMinSize: gl.getUniformLocation(pointProg, 'uMinSize'),
    uMaxSize: gl.getUniformLocation(pointProg, 'uMaxSize'),
    uMode: gl.getUniformLocation(pointProg, 'uMode'),
  };

  // Static floor buffers
  const floor = buildFloorGeometry();
  function uploadStatic(arr) {
    const b = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, b);
    gl.bufferData(gl.ARRAY_BUFFER, arr, gl.STATIC_DRAW);
    return { buf: b, count: arr.length / 3 };
  }
  const gridGeo = uploadStatic(floor.grid);
  const centerGeo = uploadStatic(floor.centerLine);
  const arcsGeo = uploadStatic(floor.arcs);

  // Dynamic buffers for safety boxes and live point clouds
  const dynLineBuf = gl.createBuffer();
  const gndBuf = gl.createBuffer();
  const obsBuf = gl.createBuffer();

  let wheelchairDrawables = [];
  fetch('/assets/wheelchair.glb')
    .then(r => (r.ok ? r.arrayBuffer() : Promise.reject(new Error(`HTTP ${r.status}`))))
    .then(buf => { wheelchairDrawables = parseWheelchairGlb(gl, buf); })
    .catch(() => {});

  // Default third-person camera behind & slightly above the wheelchair looking ahead (+X)
  const DEFAULT_CAM = { az: 0.0, el: 0.34, dist: 3.65, lookX: 1.35, lookZ: 0.42 };
  const cam = { ...DEFAULT_CAM };
  const targetCam = { ...DEFAULT_CAM };

  let gndCount = 0;
  let obsCount = 0;
  let lastGndAt = 0;
  let lastObsAt = 0;
  let showObs = true;
  let showGnd = true;
  let stopFrontM = 1.06;
  let collisionAction = 0;
  let visible = true;
  let active = true;

  // Interactive orbit + pinch/wheel zoom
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
      targetCam.dist = Math.max(1.8, Math.min(10.0, pinchStart.camDist * (pinchStart.dist / d)));
      return;
    }
    if (orbitStart && ptrs.size === 1) {
      const dx = e.clientX - orbitStart.x;
      const dy = e.clientY - orbitStart.y;
      targetCam.az = orbitStart.az - dx * 0.011;
      targetCam.el = Math.max(0.08, Math.min(1.32, orbitStart.el + dy * 0.009));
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
    targetCam.dist = Math.max(1.8, Math.min(10.0, targetCam.dist * Math.exp(e.deltaY * 0.0012)));
  }, { passive: false });

  canvas.addEventListener('dblclick', e => {
    e.stopPropagation();
    Object.assign(targetCam, DEFAULT_CAM);
  });

  function drawLines(geo, color, vp, mode = gl.LINES) {
    gl.useProgram(lineProg);
    gl.uniformMatrix4fv(lLoc.uVP, false, vp);
    gl.uniform4fv(lLoc.uColor, color);
    gl.bindBuffer(gl.ARRAY_BUFFER, geo.buf);
    gl.enableVertexAttribArray(lLoc.aPos);
    gl.vertexAttribPointer(lLoc.aPos, 3, gl.FLOAT, false, 0, 0);
    gl.drawArrays(mode, 0, geo.count);
  }

  function drawDynamic(arr, color, vp, mode) {
    gl.useProgram(lineProg);
    gl.uniformMatrix4fv(lLoc.uVP, false, vp);
    gl.uniform4fv(lLoc.uColor, color);
    gl.bindBuffer(gl.ARRAY_BUFFER, dynLineBuf);
    gl.bufferData(gl.ARRAY_BUFFER, arr, gl.DYNAMIC_DRAW);
    gl.enableVertexAttribArray(lLoc.aPos);
    gl.vertexAttribPointer(lLoc.aPos, 3, gl.FLOAT, false, 0, 0);
    gl.drawArrays(mode, 0, arr.length / 3);
  }

  function render(now) {
    if (!active) return;
    cam.az += (targetCam.az - cam.az) * 0.22;
    cam.el += (targetCam.el - cam.el) * 0.22;
    cam.dist += (targetCam.dist - cam.dist) * 0.22;

    if (visible && canvas.clientWidth > 0 && canvas.clientHeight > 0) {
      const w = canvas.clientWidth;
      const h = canvas.clientHeight;
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const pw = Math.round(w * dpr);
      const ph = Math.round(h * dpr);
      if (canvas.width !== pw || canvas.height !== ph) {
        canvas.width = pw;
        canvas.height = ph;
      }
      gl.viewport(0, 0, pw, ph);
      gl.clearColor(0.031, 0.047, 0.082, 1.0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      gl.enable(gl.DEPTH_TEST);
      gl.depthFunc(gl.LEQUAL);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);

      const cosEl = Math.cos(cam.el);
      const eye = [
        cam.lookX - Math.cos(cam.az) * cosEl * cam.dist,
        -Math.sin(cam.az) * cosEl * cam.dist,
        cam.lookZ + Math.sin(cam.el) * cam.dist,
      ];
      const view = mat4LookAt(eye, [cam.lookX, 0, cam.lookZ], [0, 0, 1]);
      const proj = mat4Perspective(46 * Math.PI / 180, pw / ph, 0.12, 60.0);
      const vp = mat4Mul(proj, view);

      // 1. Floor grid, centerline, range arcs & safety zones
      drawLines(gridGeo, [0.58, 0.64, 0.72, 0.13], vp);
      drawLines(centerGeo, [0.22, 0.74, 0.97, 0.24], vp);
      drawLines(arcsGeo, [0.58, 0.64, 0.72, 0.18], vp);

      const slowFront = Math.max(1.35, stopFrontM + 0.25);
      const isSlow = collisionAction === 2 || collisionAction === 3 || collisionAction === 4;
      const isStop = collisionAction === 1;
      gl.depthMask(false);
      drawDynamic(rectFill(-0.60, slowFront, -0.58, 0.58, GROUND_Z + 0.004),
        isSlow ? [0.96, 0.62, 0.04, 0.16] : [0.96, 0.62, 0.04, 0.035], vp, gl.TRIANGLES);
      drawDynamic(rectLoop(-0.60, slowFront, -0.58, 0.58, GROUND_Z + 0.005),
        isSlow ? [0.98, 0.75, 0.14, 0.90] : [0.96, 0.62, 0.04, 0.34], vp, gl.LINES);
      drawDynamic(rectFill(-0.53, stopFrontM, -0.50, 0.50, GROUND_Z + 0.006),
        isStop ? [0.94, 0.27, 0.27, 0.28] : [0.94, 0.27, 0.27, 0.06], vp, gl.TRIANGLES);
      drawDynamic(rectLoop(-0.53, stopFrontM, -0.50, 0.50, GROUND_Z + 0.007),
        isStop ? [0.97, 0.44, 0.44, 0.95] : [0.94, 0.27, 0.27, 0.58], vp, gl.LINES);
      gl.depthMask(true);

      // 2. Real Gazebo Wheelchair 3D Model (37.9k triangles, hardware Z-buffer + PBR shading)
      if (wheelchairDrawables.length) {
        gl.useProgram(meshProg);
        gl.uniformMatrix4fv(mLoc.uVP, false, vp);
        gl.uniform3fv(mLoc.uEye, eye);
        gl.enableVertexAttribArray(mLoc.aPos);
        gl.enableVertexAttribArray(mLoc.aNorm);
        for (let i = 0; i < wheelchairDrawables.length; i++) {
          const { prim, model } = wheelchairDrawables[i];
          gl.uniformMatrix4fv(mLoc.uModel, false, model);
          gl.uniform3fv(mLoc.uBaseColor, prim.mat.color);
          gl.uniform1f(mLoc.uMetallic, prim.mat.metallic);
          gl.uniform1f(mLoc.uRoughness, prim.mat.roughness);
          gl.bindBuffer(gl.ARRAY_BUFFER, prim.posBuf);
          gl.vertexAttribPointer(mLoc.aPos, 3, gl.FLOAT, false, 0, 0);
          gl.bindBuffer(gl.ARRAY_BUFFER, prim.normBuf);
          gl.vertexAttribPointer(mLoc.aNorm, 3, gl.FLOAT, false, 0, 0);
          gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, prim.idxBuf);
          gl.drawElements(gl.TRIANGLES, prim.count, prim.idxType, 0);
        }
        gl.disableVertexAttribArray(mLoc.aNorm);
      }

      // 3. Live 3D Segmented Point Clouds (shared hardware Z-buffer!)
      const gndFresh = showGnd && gndCount > 0 && (now - lastGndAt < 2500);
      const obsFresh = showObs && obsCount > 0 && (now - lastObsAt < 2500);
      if (gndFresh || obsFresh) {
        gl.useProgram(pointProg);
        gl.uniformMatrix4fv(pLoc.uVP, false, vp);
        gl.enableVertexAttribArray(pLoc.aPos);
        gl.depthMask(false);
        if (gndFresh) {
          gl.uniform1i(pLoc.uMode, 0);
          gl.uniform1f(pLoc.uPointScale, 15.0 * dpr);
          gl.uniform1f(pLoc.uMinSize, 1.6 * dpr);
          gl.uniform1f(pLoc.uMaxSize, 3.6 * dpr);
          gl.bindBuffer(gl.ARRAY_BUFFER, gndBuf);
          gl.vertexAttribPointer(pLoc.aPos, 3, gl.FLOAT, false, 0, 0);
          gl.drawArrays(gl.POINTS, 0, gndCount);
        }
        if (obsFresh) {
          gl.uniform1i(pLoc.uMode, 1);
          gl.uniform1f(pLoc.uPointScale, 24.0 * dpr);
          gl.uniform1f(pLoc.uMinSize, 2.2 * dpr);
          gl.uniform1f(pLoc.uMaxSize, 5.2 * dpr);
          gl.bindBuffer(gl.ARRAY_BUFFER, obsBuf);
          gl.vertexAttribPointer(pLoc.aPos, 3, gl.FLOAT, false, 0, 0);
          gl.drawArrays(gl.POINTS, 0, obsCount);
        }
        gl.depthMask(true);
      }
    }
    requestAnimationFrame(render);
  }

  requestAnimationFrame(render);

  return {
    setCloud(data) {
      const now = performance.now();
      if (Array.isArray(data.gnd)) {
        gndCount = Math.floor(data.gnd.length / 3);
        gl.bindBuffer(gl.ARRAY_BUFFER, gndBuf);
        gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(data.gnd), gl.DYNAMIC_DRAW);
        lastGndAt = now;
      }
      if (Array.isArray(data.obs)) {
        obsCount = Math.floor(data.obs.length / 3);
        gl.bindBuffer(gl.ARRAY_BUFFER, obsBuf);
        gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(data.obs), gl.DYNAMIC_DRAW);
        lastObsAt = now;
      }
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
