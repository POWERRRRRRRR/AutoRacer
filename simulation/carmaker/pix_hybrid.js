'use strict';
// Geometry, overview and navigation adapted from TM99 whole/map.js.
// All image sampling is in static surface or environment coordinates.
const $ = (id) => document.getElementById(id),
  el = $('gl'),
  stage = $('stage'),
  hud = $('labels'),
  ctx = hud.getContext('2d'),
  profile = $('profile'),
  prof = profile.getContext('2d');
const g = el.getContext('webgl2', {
  alpha: true,
  antialias: false,
  depth: true,
  stencil: false,
  preserveDrawingBuffer: true,
  premultipliedAlpha: false,
});
const add = (a, b, t = 1) => a.map((v, i) => v + b[i] * t),
  mul = (a, t) => a.map((v) => v * t),
  dot = (a, b) => a.reduce((s, v, i) => s + v * b[i], 0),
  unit = (a) => mul(a, 1 / Math.hypot(...a));
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]],
  clamp = (v, a, b) => Math.max(a, Math.min(b, v)),
  rad = Math.PI / 180,
  fmt = (x) => (x / 1000).toFixed(3);
const names = [
  '起点',
  '上层道路',
  '桥面',
  '桥下',
  '弯道与凸面镜',
  '护墙',
  '第一隧道',
  '岩壁',
  '树冠',
  '上下层道路',
  '直道与排水',
  '右弯',
  '第二隧道入口',
  '隧道',
  '岩壁弯道',
  '树冠',
  '直道',
  '连续弯道',
  '覆盖薄弱处',
  '回头弯',
  '近终点',
  '最后一弯',
  '终点',
];
const tabs = ['wide', 'orbit', 'ride', 'body', 'steer', 'free'],
  places = META.places.map((x) => [x]),
  max = META.distance;
let body,
  frame = 0,
  free,
  custom = null,
  prevTime = 0,
  cells = [],
  cloud,
  sky,
  skyTex,
  horizon,
  stamp = 0,
  shown = 0;
const held = new Set();
let mode = 'wide',
  pos = 1700,
  lens = 76,
  yaw = 0,
  pitch = 0,
  dist = 35,
  pan = 0,
  side = 0,
  layer = 0,
  playing = false,
  ready = false,
  loading = false,
  fail = false,
  dirty = true,
  last = 0,
  select = [],
  pick = null;
let path,
  orient,
  ww = 1,
  hh = 1,
  ratio = 1,
  sceneCount = 0;
const inflate = async (id) => {
  const raw = $('b' + id).textContent;
  const data = Uint8Array.fromBase64
    ? Uint8Array.fromBase64(raw)
    : Uint8Array.from(atob(raw), (c) => c.charCodeAt(0));
  return new Response(new Blob([data]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer();
};
function problem(e) {
  fail = true;
  playing = false;
  console.error(e);
  $('loading').hidden = false;
  $('loading').firstElementChild.textContent =
    '加载失败，请检查文件是否完整，并用支持 WebGL 2 的新版桌面 Chrome 或 Edge 打开。 ' + e.message;
  document.title = 'ERROR ' + e.message;
}
const space = `
uniform mat3 basis;
uniform vec3 eye;
uniform vec4 optics;
vec4 projection(vec3 pt){
 vec3 p=(pt-eye)*basis;
 if(optics.w>0.)return vec4(p.xy*optics.xy,p.z/3400.,1.);
 return vec4(p.xy*optics.xy,p.z*1.000025-.14,p.z);
}`;
const uniform = (p, n) => g.getUniformLocation(p, n);
function program(v, f) {
  const p = g.createProgram();
  for (const [type, src] of [
    [g.VERTEX_SHADER, v],
    [g.FRAGMENT_SHADER, f],
  ]) {
    const sh = g.createShader(type);
    g.shaderSource(sh, src);
    g.compileShader(sh);
    if (!g.getShaderParameter(sh, g.COMPILE_STATUS)) throw Error(g.getShaderInfoLog(sh));
    g.attachShader(p, sh);
    g.deleteShader(sh);
  }
  g.linkProgram(p);
  if (!g.getProgramParameter(p, g.LINK_STATUS)) throw Error(g.getProgramInfoLog(p));
  return p;
}
function array(a, stride, kind) {
  const vao = g.createVertexArray(),
    b = g.createBuffer();
  g.bindVertexArray(vao);
  g.bindBuffer(g.ARRAY_BUFFER, b);
  g.bufferData(g.ARRAY_BUFFER, a, g.STATIC_DRAW);
  g.enableVertexAttribArray(0);
  g.vertexAttribPointer(0, 3, kind === 0 ? g.SHORT : g.FLOAT, false, stride, 0);
  g.enableVertexAttribArray(1);
  g.vertexAttribPointer(
    1,
    kind === 2 ? 2 : 4,
    kind === 2 ? g.FLOAT : g.UNSIGNED_BYTE,
    false,
    stride,
    kind === 0 ? 6 : 12,
  );
  g.bindVertexArray(null);
  return { vao, b, n: a.byteLength / stride };
}
function texture(nearest, unit = 0) {
  const t = g.createTexture();
  g.activeTexture(g.TEXTURE0 + unit);
  g.bindTexture(g.TEXTURE_2D, t);
  for (const k of [g.TEXTURE_MIN_FILTER, g.TEXTURE_MAG_FILTER])
    g.texParameteri(g.TEXTURE_2D, k, nearest ? g.NEAREST : g.LINEAR);
  for (const k of [g.TEXTURE_WRAP_S, g.TEXTURE_WRAP_T]) g.texParameteri(g.TEXTURE_2D, k, g.CLAMP_TO_EDGE);
  return t;
}
function point(x) {
  let lo = 0,
    hi = path.length / 16 - 1;
  while (lo + 1 < hi) {
    let mid = (lo + hi) >> 1;
    if (path[mid * 16] < x) lo = mid;
    else hi = mid;
  }
  const q = clamp((x - path[lo * 16]) / (path[hi * 16] - path[lo * 16]), 0, 1);
  const val = (j) => [0, 1, 2].map((k) => path[lo * 16 + j + k] * (1 - q) + path[hi * 16 + j + k] * q);
  return { p: val(1), f: unit(val(4)), u: unit(val(7)) };
}
// Manual visual inspection only. Search the same two road triangles drawn by
// geometry(), locally in station to avoid snapping between stacked switchbacks.
let car;
function edgePoint(i, side) {
  return Array.from(path.subarray(16 * i + 10 + side * 3, 16 * i + 13 + side * 3));
}
function contact(x, y, around) {
  let lo = 0,
    hi = length - 1;
  while (lo + 1 < hi) {
    const j = (lo + hi) >> 1;
    if (path[16 * j] < around) lo = j;
    else hi = j;
  }
  let best = null,
    score = Infinity;
  for (let j = Math.max(0, lo - 12); j <= Math.min(length - 2, lo + 12); j++) {
    const L = edgePoint(j, 0),
      R = edgePoint(j, 1),
      nextL = edgePoint(j + 1, 0),
      nextR = edgePoint(j + 1, 1);
    for (const [a, b, c, invert] of [
      [L, R, nextL, false],
      [nextR, nextL, R, true],
    ]) {
      const u = add(b, a, -1),
        v = add(c, a, -1),
        det = u[0] * v[1] - u[1] * v[0];
      if (Math.abs(det) < 1e-7) continue;
      const h = ((x - a[0]) * v[1] - (y - a[1]) * v[0]) / det;
      const t = ((y - a[1]) * u[0] - (x - a[0]) * u[1]) / det;
      if (h < -1e-5 || t < -1e-5 || t + h > 1.00001) continue;
      const s = path[j * 16] + (invert ? 1 - t : t) * (path[j * 16 + 16] - path[j * 16]);
      if (Math.abs(s - around) < score) {
        best = { p: [x, y, a[2] + h * u[2] + t * v[2]], s };
        score = Math.abs(s - around);
      }
    }
  }
  return best;
}
function park(s) {
  const a = point(s),
    q = contact(a.p[0], a.p[1], s);
  const segment = Math.min(length - 2, Math.max(0, Math.round((s / max) * (length - 1))));
  const mid = mul(add(edgePoint(segment, 0), edgePoint(segment, 1)), 0.5);
  car = { p: q ? q.p : mid, az: Math.atan2(a.f[1], a.f[0]), v: 0, edge: false };
}
function drive(dt) {
  const gas = Number(held.has('KeyW')) - Number(held.has('KeyS'));
  const steer = Number(held.has('KeyA')) - Number(held.has('KeyD'));
  const n = Math.max(1, Math.ceil(dt / 0.02)),
    t = dt / n;
  for (let j = 0; j < n; j++) {
    if (held.has('Space') || !gas)
      car.v = Math.sign(car.v) * Math.max(0, Math.abs(car.v) - t * (held.has('Space') ? 8 : 2));
    else car.v = clamp(car.v + t * gas * (gas * car.v < 0 ? 7 : 3), -5, 60 / 3.6);
    const turn = t * car.v * steer * Math.min(0.235, 0.93 / Math.max(1, Math.abs(car.v)));
    const dir = car.az + turn * 0.5;
    const q = contact(car.p[0] + car.v * t * Math.cos(dir), car.p[1] + car.v * t * Math.sin(dir), pos);
    if (!q) {
      car.v = 0;
      car.edge = true;
      break;
    }
    car.az += turn;
    car.edge = false;
    car.p = q.p;
    pos = q.s;
  }
  set(pos, true);
}
function cameraAt(t) {
  const i = Math.min(Math.floor(t), META.poses - 2),
    j = i * 10;
  const vec = (c) => [0, 1, 2].map((n) => body[j + n + c] + (body[j + n + c + 10] - body[j + n + c]) * (t - i));
  const f = unit(vec(7)),
    r = unit(vec(4));
  return { eye: vec(1), f, u: unit(cross(r, f)) };
}
function view() {
  const a = point(pos),
    aspect = el.width / el.height;
  let f = a.f,
    u = a.u,
    eye = a.p,
    r,
    forward,
    up,
    opt;
  if (custom) return { ...custom, opt: [custom.x, custom.x * aspect, 0.5 * custom.x * el.width, 0] };
  if (mode === 'wide') {
    const az = yaw * rad,
      angle = pitch * rad;
    r = [Math.cos(az), -Math.sin(az), 0];
    forward = [Math.sin(az) * Math.cos(angle), Math.cos(az) * Math.cos(angle), -Math.sin(angle)];
    up = cross(r, forward);
    let xmin = 1e6,
      ymin = 1e6,
      xmax = -1e6,
      ymax = -1e6;
    for (let i = 0; i < path.length; i += 16 * 20) {
      const p = path.subarray(i + 1, i + 4),
        x = dot(p, r),
        y = dot(p, up);
      xmin = Math.min(xmin, x);
      ymin = Math.min(ymin, y);
      xmax = Math.max(xmax, x);
      ymax = Math.max(ymax, y);
    }
    const height = dist * 1.21 * Math.max((xmax - xmin) / aspect, ymax - ymin);
    eye = add(mul(r, (xmin + xmax) * 0.5 + pan), up, (ymin + ymax) * 0.5 + side);
    opt = [
      2 / (height * aspect),
      2 / height,
      el.height / height,
      clamp((2 * ratio) / Math.sqrt(dist), 1.65, 4),
    ];
  } else {
    if (mode === 'body') ({ eye, f, u } = cameraAt(frame));
    else if (mode === 'steer') {
      const dx = Math.cos(car.az),
        dy = Math.sin(car.az);
      f = unit([dx, dy, -(dx * u[0] + dy * u[1]) / u[2]]);
      eye = add(car.p, u, 1.5);
    } else if (mode === 'free') ({ eye, f, u } = free);
    else eye = add(add(a.p, u, mode === 'ride' ? height : 1.0), unit(cross(f, u)), offset);
    r = unit(cross(f, u));
    forward = unit(add(mul(f, Math.cos(yaw * rad)), r, Math.sin(yaw * rad)));
    r = unit(cross(forward, u));
    forward = unit(add(mul(forward, Math.cos(pitch * rad)), u, -Math.sin(pitch * rad)));
    up = unit(cross(r, forward));
    if (mode === 'orbit') eye = add(add(add(eye, forward, -dist), r, pan), up, side);
    const focal = (0.5 * el.width) / Math.tan((lens * rad) / 2);
    opt = [(2 * focal) / el.width, (2 * focal) / el.height, focal, 0];
  }
  return { eye, r, up, forward, opt, basis: [...r, ...up, ...forward] };
}
function setup(p) {
  g.useProgram(p);
  g.uniform3fv(uniform(p, 'eye'), orient.eye);
  g.uniform4fv(uniform(p, 'optics'), orient.opt);
  g.uniformMatrix3fv(uniform(p, 'basis'), false, orient.basis);
}
function screen(p) {
  let d = add(p, orient.eye, -1),
    z = mode === 'wide' ? 1 : dot(d, orient.forward);
  return z < 0.1
    ? null
    : [
        (ww / 2) * (1 + (dot(d, orient.r) * orient.opt[0]) / z),
        (hh / 2) * (1 - (dot(d, orient.up) * orient.opt[1]) / z),
      ];
}
function tag(p, text, color, left = false) {
  if (!p) return;
  const [x, y] = p;
  if (x < 0 || y < 0 || x > ww || y > hh) return;
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.arc(x, y, 5.2, 0, Math.PI * 2);
  ctx.fill();
  ctx.lineWidth = 2;
  ctx.strokeStyle = '#142326';
  ctx.stroke();
  ctx.font = '600 12px system-ui';
  const w = ctx.measureText(text).width + 16;
  const xx = clamp(x + (left ? -w - 9 : 9), 5, ww - w - 5),
    yy = clamp(y - 24, 5, hh - 29);
  ctx.fillStyle = '#101b20ea';
  ctx.fillRect(xx, yy, w, 23);
  ctx.fillStyle = color;
  ctx.fillText(text, xx + 8, yy + 16);
}
function labels() {
  ctx.clearRect(0, 0, ww, hh);
  select = [];
  if (mode === 'wide' || $('line').checked) {
    const wide = mode === 'wide',
      a = wide ? 0 : Math.max(0, pos - 115),
      b = wide ? max : Math.min(max, pos + 115);
    ctx.beginPath();
    let stroke = false;
    for (let x = a; x <= b; x += wide ? 2 : 0.5) {
      const loc = point(x);
      const p = screen(add(loc.p, loc.u, 0.13));
      if (!p) {
        stroke = false;
        continue;
      }
      if (stroke) ctx.lineTo(...p);
      else ctx.moveTo(...p);
      stroke = true;
      if (wide) select.push([x, ...p]);
    }
    if ($('line').checked) {
      ctx.lineJoin = 'round';
      ctx.strokeStyle = '#10241ead';
      ctx.lineWidth = wide ? 4.4 : 4;
      ctx.stroke();
      ctx.strokeStyle = wide ? '#bbf4a6' : '#d2fb9ccc';
      ctx.lineWidth = wide ? 1.9 : 1.8;
      ctx.stroke();
    }
    if (wide) {
      tag(screen(point(0).p), '起点', '#addec8');
      tag(screen(point(max).p), '终点', '#addec8', true);
    }
    if (mode !== 'ride') {
      const a = screen(point(pos).p);
      if (a) {
        ctx.beginPath();
        ctx.arc(a[0], a[1], 10, 0, Math.PI * 2);
        ctx.strokeStyle = '#ffc468';
        ctx.lineWidth = 1.5;
        ctx.stroke();
      }
      tag(a, fmt(pos) + ' km', '#ffd07d', a && a[0] > ww * 0.75);
    }
  }
}
function elevation() {
  const h = profile.clientHeight,
    w = profile.clientWidth;
  if (!w || !h || !path) return;
  prof.clearRect(0, 0, w, h);
  prof.beginPath();
  prof.moveTo(0, h);
  for (let i = 0; i < w; i++) prof.lineTo(i, h - 3 - ((h - 7) * (point((max * i) / w).p[2] + 3)) / 722);
  prof.lineTo(w, h);
  prof.closePath();
  prof.fillStyle = '#354744';
  prof.fill();
  prof.save();
  prof.beginPath();
  prof.rect(0, 0, (w * pos) / max, h);
  prof.clip();
  prof.globalCompositeOperation = 'source-atop';
  prof.fillStyle = '#96ca99';
  prof.fillRect(0, 0, w, h);
  prof.restore();
  prof.fillStyle = '#ffcd7f';
  prof.fillRect((w * pos) / max - 1, 0, 2, h);
}
function resize() {
  ww = stage.clientWidth;
  hh = stage.clientHeight;
  ratio = Math.max(0.5, Math.min(1.6, devicePixelRatio, 2100 / ww, 1300 / hh));
  for (const c of [el, hud, profile]) {
    c.width = Math.round(c.clientWidth * ratio);
    c.height = Math.round(c.clientHeight * ratio);
  }
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  prof.setTransform(ratio, 0, 0, ratio, 0, 0);
  elevation();
  dirty = true;
}
function set(x, fromPose = false) {
  if (!fromPose) {
    custom = null;
    if (mode === 'body') {
      let lo = 0,
        hi = META.poses - 1;
      while (lo + 1 < hi) {
        const m = (lo + hi) >> 1;
        if (body[m * 10] < x) lo = m;
        else hi = m;
      }
      frame = x <= 0 ? 0 : x >= max ? META.poses - 1 : hi;
    }
    if (mode === 'steer') park(clamp(x, 0, max));
    if (mode === 'free') {
      const q = point(clamp(x, 0, max));
      free = { eye: add(q.p, q.u, 1.55), f: q.f, u: q.u };
      yaw = 0;
      pitch = 5;
    }
  }
  pos = clamp(x, 0, max);

  $('km').innerHTML = fmt(pos) + ' <small>km</small>';
  $('seek').value = pos;
  $('jump').value = places.some((a) => a[0] === Math.round(pos)) ? Math.round(pos) : '';
  if (path) $('z').textContent = '相对高程 ' + (point(pos).p[2] - point(max).p[2]).toFixed(1) + ' m';
  elevation();
  dirty = true;
}
// Global shared coordinates. Geometry is indexed by surveyed cross section and
// measured radial range, independent of the navigation camera and projection.
const surfaceVert =
  `#version 300 es
precision highp float;
layout(location=0) in vec3 xyz;
layout(location=1) in vec2 uv;
out vec3 world;
out vec2 coord;
` +
  space +
  `
void main(){gl_Position=projection(xyz);world=xyz;coord=uv;}`;
const surfaceFrag = `#version 300 es
precision highp float;
in vec3 world;
in vec2 coord;
uniform sampler2D tex;
uniform int style;
out vec4 pixel;
void main(){
 vec4 photo=texture(tex,coord);
 vec3 color=photo.rgb;
 float tag=texelFetch(tex,clamp(ivec2(coord*vec2(textureSize(tex,0))),ivec2(0),textureSize(tex,0)-1),0).a;
 if((style==0||style==4||style==5)&&tag<.15)discard;
 if(style==4&&tag>.5&&tag<.82)discard;
 if(style==1||style==2){
  vec3 normal=normalize(cross(dFdx(world),dFdy(world)));
  float value=.33+.54*abs(dot(normal,normalize(vec3(-.25,.43,1.))));
  color=vec3(.65,.79,.83)*value;
  if(style==2)color=tag<.15?vec3(1.,.09,.21):tag<.5?vec3(.08,.5,1.):tag<.82?vec3(1.,.44,.075):photo.rgb;
 }else if(style==3){
  float x=clamp(world.z/715.,0.,1.);
  color=mix(mix(vec3(.13,.53,.71),vec3(.49,.88,.69),smoothstep(.0,.5,x)),vec3(1.,.65,.22),smoothstep(.5,1.,x));
 }
 pixel=vec4(color,1.);
}`;
let ranges,
  model,
  installed = '',
  tiles = [],
  nearby = new Map(),
  chunks = 0;
const columns = 56,
  step = 256,
  length = META.length;
function sample(j) {
  return Array.from(path.subarray(j * 16 + 1, j * 16 + 4));
}
function geometry(k, lite) {
  const road = lite ? 288 : 384,
    start = k * step,
    n = Math.min(length - start - 1, step),
    stride = lite ? 4 : 1;
  const w = columns / stride + 1,
    line = 2 + 2 * w,
    height = Math.ceil(n / stride) + 1;
  const v = new Float32Array(height * line * 5),
    dep = new Float32Array(height * line);
  const indices = new Uint16Array(height * line * 6);
  let size = 0;
  function put(i, p, u, t, d) {
    v[5 * i] = p[0];
    v[5 * i + 1] = p[1];
    v[5 * i + 2] = p[2];
    v[5 * i + 3] = u / (road + 672);
    v[5 * i + 4] = t;
    dep[i] = d;
  }
  function tri(a, b, c) {
    const lo = Math.min(dep[a], dep[b], dep[c]),
      hi = Math.max(dep[a], dep[b], dep[c]);
    if (!lo || hi - lo > Math.min(2.45, lo * 0.145 + 0.22 * stride)) return;
    indices[size++] = a;
    indices[size++] = b;
    indices[size++] = c;
  }
  for (let row = 0; row < height; row++) {
    const j = Math.min(row * stride, n),
      id = start + j,
      base = row * line,
      t = j / n;
    const L = Array.from(path.subarray(16 * id + 10, 16 * id + 13)),
      R = Array.from(path.subarray(16 * id + 13, 16 * id + 16));
    put(base, L, 0.5, t, 1);
    put(base + 1, R, road - 0.5, t, 1);
    if (row) {
      const b = base - line;
      tri(b, b + 1, base);
      tri(base, b + 1, base + 1);
    }
    const O = mul(add(L, R), 0.5);
    O[2] += 1.48;
    for (let side = 0; side < 2; side++) {
      const edge = side ? R : L,
        x = edge[0] - O[0],
        y = edge[1] - O[1],
        half = Math.hypot(x, y);
      const min = Math.atan2(edge[2] - O[2], half);
      for (let a = 0; a < w; a++) {
        const idx = base + 2 + side * w + a,
          col = a * stride;
        const r = ranges[(2 * id + side) * (columns + 1) + col] * 0.001;
        if (!r) continue;
        const angle = min + ((Math.PI / 2 - min) * col) / columns,
          scale = (r * Math.cos(angle)) / half;
        const p =
          a === 0 && Math.abs(Math.hypot(half, edge[2] - O[2]) - r) < 0.001
            ? edge
            : [O[0] + x * scale, O[1] + y * scale, O[2] + r * Math.sin(angle)];
        put(idx, p, road + side * 336 + clamp(col * 6, 0.5, 335.5), t, r);
      }
      if (!row) continue;
      for (let a = 1; a < w; a++) {
        const d = base + 2 + side * w + a,
          c = d - 1,
          b = d - line,
          A = b - 1;
        if (dep[A] && dep[d] && (!dep[b] || !dep[c] || Math.abs(dep[A] - dep[d]) < Math.abs(dep[b] - dep[c]))) {
          tri(A, b, d);
          tri(A, d, c);
        } else {
          tri(A, b, c);
          tri(b, d, c);
        }
      }
    }
  }
  const gpu = array(v, 20, 2),
    ib = g.createBuffer();
  g.bindVertexArray(gpu.vao);
  g.bindBuffer(g.ELEMENT_ARRAY_BUFFER, ib);
  g.bufferData(g.ELEMENT_ARRAY_BUFFER, indices.subarray(0, size), g.STATIC_DRAW);
  g.bindVertexArray(null);
  return { ...gpu, ib, count: size, center: sample(start + Math.floor(n / 2)), k, lite };
}
const af = g?.getExtension('EXT_texture_filter_anisotropic');
async function load(k, lite) {
  const str = $('b' + (lite ? 'l' : 't') + k).textContent;
  const bytes = Uint8Array.fromBase64
    ? Uint8Array.fromBase64(str)
    : Uint8Array.from(atob(str), (x) => x.charCodeAt(0));
  const img = await createImageBitmap(new Blob([bytes], { type: 'image/webp' }), {
    colorSpaceConversion: 'none',
    premultiplyAlpha: 'none',
  });
  if (
    img.width !== (lite ? 120 : 1056) ||
    img.height !== Math.min(length - 1 - k * step, step) * (lite ? 1 : 10)
  )
    throw Error('纹理缺失 ' + k);
  const t = texture(false);
  g.texImage2D(g.TEXTURE_2D, 0, g.RGBA, g.RGBA, g.UNSIGNED_BYTE, img);
  img.close();
  g.generateMipmap(g.TEXTURE_2D);
  g.texParameteri(g.TEXTURE_2D, g.TEXTURE_MIN_FILTER, g.LINEAR_MIPMAP_LINEAR);
  if (af && !lite)
    g.texParameterf(
      g.TEXTURE_2D,
      af.TEXTURE_MAX_ANISOTROPY_EXT,
      Math.min(8, g.getParameter(af.MAX_TEXTURE_MAX_ANISOTROPY_EXT)),
    );
  return { ...geometry(k, lite), tex: t };
}
function release(a) {
  g.deleteVertexArray(a.vao);
  g.deleteBuffer(a.ib);
  g.deleteBuffer(a.b);
  g.deleteTexture(a.tex);
}
function keys() {
  const camera = view();
  if (mode === 'wide' && dist > 0.19) return [];
  const ctr = mode === 'wide' ? point(pos).p : camera.eye;
  const list = [];
  for (const a of tiles) {
    const d = add(a.center, ctr, -1),
      len = Math.hypot(...d);
    if (mode === 'wide') {
      const x = add(a.center, camera.eye, -1);
      if (
        Math.abs(dot(x, camera.r)) < 1 / camera.opt[0] + 55 &&
        Math.abs(dot(x, camera.up)) < 1 / camera.opt[1] + 55
      )
        list.push([a.k, len]);
    } else if (len < 165) list.push([a.k, len]);
  }
  return list
    .sort((a, b) => a[1] - b[1])
    .slice(0, 14)
    .map((a) => a[0])
    .sort((a, b) => a - b);
}
function currentKey() {
  return mode + '/' + keys().join(',');
}
async function prepare() {
  loading = true;
  const list = keys(),
    id = mode + '/' + list.join(',');
  const pending = list.filter((k) => !nearby.has(k));
  try {
    for (let j = 0; j < pending.length; j += 3) {
      await Promise.all(pending.slice(j, j + 3).map(async (k) => nearby.set(k, await load(k, false))));
    }
    for (const [k, a] of nearby)
      if (!list.includes(k)) {
        release(a);
        nearby.delete(k);
      }
    installed = id;
    dirty = true;
  } finally {
    loading = false;
  }
}
// A cell shares an origin for centimetre quantization. Each instance retains
// a world-space mean, three metric standard deviations, color and opacity.
let lining, liningShader;
function initLining(data) {
  const vertex = new Float32Array(data),
    bytes = new Uint8Array(data);
  const triangles = [];
  let base = 0;
  for (const tunnel of META.tunnels) {
    for (let i = 1; i < tunnel.rows; i++)
      for (let side = 0; side < 2; side++)
        for (let j = 1; j <= 56; j++) {
          const d = base + i * 114 + side * 57 + j,
            c = d - 1,
            b = d - 114,
            a = b - 1;
          const valid = [a, b, c, d].every((k) => bytes[16 * k + 15]);
          if (valid) triangles.push(a, b, c, b, c, d);
        }
    base += tunnel.rows * 114;
  }
  if (base * 16 !== data.byteLength) throw Error('隧道断面不完整');
  lining = array(vertex, 16, 1);
  g.bindVertexArray(lining.vao);
  g.bindBuffer(g.ELEMENT_ARRAY_BUFFER, g.createBuffer());
  g.bufferData(g.ELEMENT_ARRAY_BUFFER, new Uint32Array(triangles), g.STATIC_DRAW);
  g.bindVertexArray(null);
  lining.count = triangles.length;
  liningShader = program(
    `#version 300 es
precision highp float;
layout(location=0) in vec3 xyz;
layout(location=1) in vec4 rgba;
out vec3 col;
` +
      space +
      `
void main(){gl_Position=projection(xyz);col=rgba.rgb/255.;}
`,
    `#version 300 es
precision highp float;
in vec3 col;
uniform int style;
out vec4 pixel;
void main(){pixel=vec4(style==2?vec3(.1,.55,1.):col,1.);}
`,
  );
}
function drawLining() {
  if (
    !META.tunnels.some(
      (t) => Math.hypot(...add(orient.eye, sample(t.first + Math.floor(t.rows / 2)), -1)) < 260,
    )
  )
    return;
  setup(liningShader);
  g.uniform1i(uniform(liningShader, 'style'), layer);
  g.bindVertexArray(lining.vao);
  g.drawElements(g.TRIANGLES, lining.count, g.UNSIGNED_INT, 0);
  g.bindVertexArray(null);
  sceneCount += lining.count / 3;
}
async function initField() {
  initLining(await inflate('lining'));
  cloud = program(
    `#version 300 es
precision highp float;
layout(location=0) in vec3 xyz;
layout(location=1) in vec4 rgbTag;
layout(location=2) in vec4 shape;
uniform vec3 origin;
uniform vec2 screenSize;
uniform int style;
out vec4 tint;
out vec2 d;
` +
      space +
      `
void main(){
 vec3 delta=origin+xyz*.01-eye;
 vec3 p=delta*basis;
 if(p.z<.5){gl_Position=vec4(2.,2.,2.,1.);return;}
 vec3 sigma=.025*exp2(shape.xyz/32.);
 float radius=max(sigma.x,max(sigma.y,sigma.z));
 sigma*=mix(.61,.98,smoothstep(5.,33.,p.z));
 if(p.z<3.*radius||abs(p.x)>p.z/optics.x+4.*radius||abs(p.y)>p.z/optics.y+4.*radius){gl_Position=vec4(2.,2.,2.,1.);return;}
 // Project the diagonal 3D covariance with the perspective Jacobian.
 vec3 dx=(basis[0]-basis[2]*p.x/p.z)*sigma*optics.z/p.z;
 vec3 dy=(basis[1]-basis[2]*p.y/p.z)*sigma*optics.z/p.z;
 float a=sqrt(dot(dx,dx)+.20),b=dot(dx,dy)/a;
 float c=sqrt(max(.20,dot(dy,dy)+.20-b*b));
 d=2.4*(vec2(float(gl_VertexID&1),float(gl_VertexID>>1))*2.-1.);
 vec2 shift=mat2(a,b,0.,c)*d;
 gl_Position=projection(origin+xyz*.01);
 gl_Position.xy+=shift*2.*p.z/screenSize;
 vec3 rgb=rgbTag.xyz/255.;
 float tag=rgbTag.w;
 if(style==2&&tag==5.)rgb=vec3(.78,.47,.99);
 if(style==2&&(tag==10.||tag==3.))rgb=vec3(.1,.56,1.);
 float weight=shape.w/255.*(1.-smoothstep(195.,250.,length(delta)));
 if(tag==5.)weight*=smoothstep(17.,36.,p.z);
 if(tag==3.)weight*=.74;
 tint=vec4(rgb,weight);
}`,
    `#version 300 es
precision highp float;
in vec2 d;
in vec4 tint;
out vec4 pixel;
void main(){
 float q=dot(d,d);
 if(q>5.76)discard;
 pixel=vec4(tint.rgb,tint.a*exp(-.5*q));
}`,
  );
  sky = program(
    `#version 300 es
precision highp float;
out vec2 xy;
void main(){
 xy=vec2(gl_VertexID==1?3.:-1.,gl_VertexID==2?3.:-1.);
 gl_Position=vec4(xy,0.,1.);
}`,
    `#version 300 es
precision highp float;
in vec2 xy;
uniform mat3 basis;
uniform vec4 optics;
uniform sampler2D skyMap;
uniform highp sampler2DArray horizon;
uniform vec4 anchors;
uniform vec4 weights;
out vec4 pixel;
void main(){
 vec3 ray=normalize(basis*vec3(xy/optics.xy,1.));
 float u=atan(ray.y,ray.x)/6.2831853+.5;
 vec3 sky=texture(skyMap,vec2(u,max(0.,ray.z))).rgb;
 vec3 background=mix(vec3(.31,.36,.32),sky,smoothstep(-.24,.08,ray.z));
 vec4 local=vec4(0.);
 float v=(ray.z+.23)/.84;
 if(v>0.&&v<1.){
  for(int i=0;i<4;i++){
   vec4 a=texture(horizon,vec3(u,v,anchors[i]));
   local+=vec4(a.rgb,1.)*(a.a*weights[i]);
  }
 }
 float edge=smoothstep(0.,.075,min(v,1.-v));
 pixel=vec4(mix(background,local.rgb/max(.0001,local.a),edge*min(1.,local.a)),1.);
}`,
  );
  const [data, light, views] = await Promise.all([inflate('field'), inflate('sky'), inflate('horizon')]);
  if (views.byteLength !== 512 * 96 * 4 * META.count) throw Error('远景数据长度异常');
  horizon = g.createTexture();
  g.activeTexture(g.TEXTURE1);
  g.bindTexture(g.TEXTURE_2D_ARRAY, horizon);
  for (const k of [g.TEXTURE_MIN_FILTER, g.TEXTURE_MAG_FILTER])
    g.texParameteri(g.TEXTURE_2D_ARRAY, k, g.LINEAR);
  g.texParameteri(g.TEXTURE_2D_ARRAY, g.TEXTURE_WRAP_T, g.CLAMP_TO_EDGE);
  g.texImage3D(
    g.TEXTURE_2D_ARRAY,
    0,
    g.RGBA8,
    512,
    96,
    META.count,
    0,
    g.RGBA,
    g.UNSIGNED_BYTE,
    new Uint8Array(views),
  );
  if (data.byteLength !== 14 * META.counts.reduce((a, b) => a + b) || light.byteLength !== 128 * 32 * 3)
    throw Error('高斯或环境光长度异常');
  const buffer = g.createBuffer();
  g.bindBuffer(g.ARRAY_BUFFER, buffer);
  g.bufferData(g.ARRAY_BUFFER, data, g.STATIC_DRAW);
  for (const [x, y, z, base, count] of META.cells) {
    const vao = g.createVertexArray();
    g.bindVertexArray(vao);
    for (const [loc, n, type, offset] of [
      [0, 3, g.SHORT, 0],
      [1, 4, g.UNSIGNED_BYTE, 6],
      [2, 4, g.UNSIGNED_BYTE, 10],
    ]) {
      g.enableVertexAttribArray(loc);
      g.vertexAttribPointer(loc, n, type, false, 14, base * 14 + offset);
      g.vertexAttribDivisor(loc, 1);
    }
    cells.push({ x, y, z, vao, count, depth: 0 });
  }
  g.bindVertexArray(null);
  skyTex = texture(false);
  g.texParameteri(g.TEXTURE_2D, g.TEXTURE_WRAP_S, g.REPEAT);
  g.texImage2D(g.TEXTURE_2D, 0, g.RGB, 128, 32, 0, g.RGB, g.UNSIGNED_BYTE, new Uint8Array(light));
}
function drawSky() {
  g.disable(g.DEPTH_TEST);
  setup(sky);
  // Blend in world space. No source camera ID, timestamp or route station is needed.
  const closest = tiles
    .map((a) => [Math.hypot(...add(a.center, orient.eye, -1)), a.k])
    .sort((a, b) => a[0] - b[0]);
  const edge = Math.min(145, closest[4][0]),
    selected = closest.slice(0, 4);
  const weights = selected.map((a) => Math.max(0, 1 - (a[0] / edge) ** 2) ** 2 / (1 + (a[0] / 31) ** 2));
  const total = weights.reduce((a, b) => a + b, 0);
  g.uniform4fv(
    uniform(sky, 'anchors'),
    selected.map((a) => a[1]),
  );
  g.uniform4fv(
    uniform(sky, 'weights'),
    weights.map((w) => w / Math.max(0.18, total)),
  );
  g.uniform1i(uniform(sky, 'horizon'), 1);
  g.activeTexture(g.TEXTURE0);
  g.bindTexture(g.TEXTURE_2D, skyTex);
  g.drawArrays(g.TRIANGLES, 0, 3);
  g.enable(g.DEPTH_TEST);
}
function drawField() {
  const { eye, r, up, forward: f, opt } = orient,
    visible = [];
  const ax = 1 / opt[0],
    ay = 1 / opt[1],
    hx = 21 * Math.hypot(1, ax),
    hy = 21 * Math.hypot(1, ay);
  for (const a of cells) {
    const x = a.x - eye[0],
      y = a.y - eye[1],
      z = a.z - eye[2];
    if (x * x + y * y + z * z > 271 * 271) continue;
    const d = x * f[0] + y * f[1] + z * f[2];
    if (
      d < -21 ||
      Math.abs(x * r[0] + y * r[1] + z * r[2]) > d * ax + hx ||
      Math.abs(x * up[0] + y * up[1] + z * up[2]) > d * ay + hy
    )
      continue;
    a.depth = d;
    visible.push(a);
  }
  // Coarse transparency sorting is per spatial cell, depth tested against the mesh.
  visible.sort((a, b) => b.depth - a.depth);
  setup(cloud);
  g.uniform2f(uniform(cloud, 'screenSize'), el.width, el.height);
  g.uniform1i(uniform(cloud, 'style'), layer);
  const origin = uniform(cloud, 'origin');
  g.enable(g.BLEND);
  g.blendFuncSeparate(g.SRC_ALPHA, g.ONE_MINUS_SRC_ALPHA, g.ONE, g.ONE_MINUS_SRC_ALPHA);
  g.depthMask(false);
  for (const a of visible) {
    g.uniform3f(origin, a.x, a.y, a.z);
    g.bindVertexArray(a.vao);
    g.drawArraysInstanced(g.TRIANGLE_STRIP, 0, 4, a.count);
    shown += a.count;
  }
  g.bindVertexArray(null);
  g.depthMask(true);
  g.disable(g.BLEND);
}

function draw() {
  orient = view();
  setup(model);
  g.viewport(0, 0, el.width, el.height);
  g.clear(g.COLOR_BUFFER_BIT | g.DEPTH_BUFFER_BIT);
  if (mode !== 'wide' && [0, 4].includes(layer)) {
    drawSky();
    setup(model);
  }
  g.uniform1i(uniform(model, 'style'), layer);
  g.activeTexture(g.TEXTURE0);
  sceneCount = 0;
  chunks = 0;
  for (const coarse of tiles) {
    const a = nearby.get(coarse.k) || coarse;
    const d = add(a.center, orient.eye, -1),
      z = dot(d, orient.forward);
    if (mode !== 'wide') {
      const x = Math.abs(dot(d, orient.r)),
        y = Math.abs(dot(d, orient.up));
      if (z < -65 || x > (z + 65) / orient.opt[0] + 65 || y > (z + 65) / orient.opt[1] + 65) continue;
    }
    g.bindVertexArray(a.vao);
    g.bindTexture(g.TEXTURE_2D, a.tex);
    g.drawElements(g.TRIANGLES, a.count, g.UNSIGNED_SHORT, 0);
    sceneCount += a.count / 3;
    chunks++;
  }
  g.bindVertexArray(null);
  shown = 0;
  if (mode !== 'wide' && [0, 2, 4].includes(layer)) drawLining();
  if (mode !== 'wide' && [0, 2, 4].includes(layer)) drawField();
  const err = g.getError();
  if (err !== 0) throw Error('绘制失败 ' + err);
  $('detail').textContent =
    mode === 'wide'
      ? '全程 10.658 km　·　' + tiles.length + ' 段'
      : mode === 'orbit'
        ? '环绕距离 ' + dist.toFixed(1) + ' m'
        : mode === 'steer'
          ? car.edge
            ? '路面边缘 · 反向驶回'
            : (car.v * 3.6).toFixed(1) + ' km/h'
          : mode === 'body'
            ? 'CarMaker　' + (frame * 0.02).toFixed(2) + ' s'
            : mode === 'free'
              ? '自由视点　Z ' + orient.eye[2].toFixed(1) + ' m'
              : '视点高度 ' + height.toFixed(2) + ' m';
  $('info').textContent = (sceneCount / 10000).toFixed(1) + ' 万面　' + (shown / 10000).toFixed(1) + ' 万高斯';
  labels();
  dirty = false;
  document.title = 'TM99 · ' + mode + ' / ' + fmt(pos) + ' / ' + layer;
}
function selected(event) {
  const b = el.getBoundingClientRect(),
    x = event.clientX - b.left,
    y = event.clientY - b.top;
  let near = 900,
    z = null;
  for (const [m, a, c] of select) {
    const d = (x - a) ** 2 + (y - c) ** 2;
    if (d < near) {
      z = m;
      near = d;
    }
  }
  return z;
}
function controls() {
  for (const [i, r] of places.entries()) $('jump').add(new Option(fmt(r[0]) + '　' + names[i], r[0]));
  $('jump').add(new Option('选择路段', ''), 0);
  for (const name of tabs) $(name).onclick = () => choose(name);
  $('reset').onclick = () => {
    reset();
    set(pos);
  };
  $('aboutBtn').onclick = () => {
    play(false);
    held.clear();
    if (car) car.v = 0;
    $('about').showModal();
  };
  $('close').onclick = () => $('about').close();
  $('fs').onclick = () =>
    document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen();
  $('line').onchange = () => {
    dirty = true;
  };
  $('layer').onchange = () => {
    layer = Number($('layer').value);
    $('key').hidden = layer !== 2;
    dirty = true;
  };

  $('jump').onchange = () => {
    if ($('jump').value !== '') {
      set(+$('jump').value);
      reset();
    }
  };
  $('seek').oninput = () => {
    play(false);
    set(+$('seek').value);
  };
  $('prev').onclick = () => stepBy(-1);
  $('next').onclick = () => stepBy(1);
  $('play').onclick = () => {
    if (pos >= max) set(0);
    play(!playing);
  };
  profile.onpointerdown = (e) => {
    play(false);
    set((max * (e.clientX - profile.getBoundingClientRect().left)) / profile.clientWidth);
  };
  let drag;
  el.oncontextmenu = (e) => e.preventDefault();
  el.onpointerdown = (e) => {
    drag = [e.clientX, e.clientY, 0, e.button === 2 || e.shiftKey];
    el.setPointerCapture(e.pointerId);
  };
  el.onpointermove = (e) => {
    if (!drag || !el.hasPointerCapture(e.pointerId)) return;
    custom = null;
    const dx = e.clientX - drag[0],
      dy = e.clientY - drag[1];
    drag[2] += Math.abs(dx) + Math.abs(dy);
    if (drag[3] && (mode === 'wide' || mode === 'orbit')) {
      const s = mode === 'wide' ? 2 / (orient.opt[1] * hh) : dist / ww;
      pan -= dx * s;
      side += dy * s;
    } else {
      yaw -= dx * 0.27;
      pitch = clamp(pitch + dy * 0.22, mode === 'wide' ? 8 : mode === 'orbit' ? 2 : -71, 86);
    }
    drag[0] = e.clientX;
    drag[1] = e.clientY;
    dirty = true;
  };
  el.onpointerup = (e) => {
    if (drag && drag[2] < 5 && mode === 'wide') {
      const m = selected(e);
      if (m !== null) {
        play(false);
        set(m);
      }
    }
    drag = null;
  };
  el.onpointercancel = () => (drag = null);
  el.ondblclick = (e) => {
    if (mode === 'wide') {
      const m = selected(e);
      if (m !== null) {
        set(m);
        choose('orbit');
      }
    } else if (mode === 'orbit') choose('ride');
    else reset();
  };
  el.onwheel = (e) => {
    e.preventDefault();
    let prev = dist;
    zoom(Math.exp(clamp(e.deltaY, -200, 200) * 0.0013));
    if (mode === 'wide' && orient && orient.opt[3] > 0) {
      const bounds = el.getBoundingClientRect(),
        z = 1 - dist / prev;
      pan += (z * ((2 * (e.clientX - bounds.left)) / ww - 1)) / orient.opt[0];
      side += (z * (1 - (2 * (e.clientY - bounds.top)) / hh)) / orient.opt[1];
    }
  };
  document.onkeydown = (e) => {
    if ($('about').open) return;
    if (e.code === 'KeyH') {
      document.body.classList.toggle('clean');
      return;
    }
    if (['SELECT', 'INPUT'].includes(e.target.tagName) && e.code.startsWith('Arrow')) return;
    if (mode === 'steer' && ['KeyW', 'KeyS', 'KeyA', 'KeyD', 'Space'].includes(e.code)) {
      held.add(e.code);
      e.preventDefault();
      return;
    }
    if (
      mode === 'free' &&
      ['KeyW', 'KeyS', 'KeyA', 'KeyD', 'KeyQ', 'KeyE', 'ShiftLeft', 'ShiftRight'].includes(e.code)
    ) {
      custom = null;
      held.add(e.code);
      e.preventDefault();
      return;
    }
    if (mode === 'ride' && ['KeyA', 'KeyD', 'KeyQ', 'KeyE'].includes(e.code)) {
      e.preventDefault();
      offset = clamp(offset + (e.code === 'KeyA' ? -0.25 : e.code === 'KeyD' ? 0.25 : 0), -8, 8);
      height = clamp(height + (e.code === 'KeyQ' ? 0.25 : e.code === 'KeyE' ? -0.25 : 0), 0.28, 28);
      dirty = true;
    }
    if (e.code === 'Space') {
      e.preventDefault();
      if (!['free', 'steer'].includes(mode) && !e.repeat) $('play').click();
    }
    if (['ArrowRight', 'ArrowUp', 'ArrowLeft', 'ArrowDown', 'KeyW', 'KeyS'].includes(e.code)) {
      e.preventDefault();
      stepBy(['ArrowRight', 'ArrowUp', 'KeyW'].includes(e.code) ? 1 : -1);
    }
  };
  document.onkeyup = (e) => held.delete(e.code);
  window.addEventListener('blur', () => {
    held.clear();
    if (car) car.v = 0;
  });
  new ResizeObserver(resize).observe(stage);
  el.addEventListener('webglcontextlost', (e) => {
    e.preventDefault();
    problem(Error('WebGL 资源不足，请重新打开文件。'));
  });
}
let height = 1.55,
  offset = 0;
function play(value) {
  playing = value;
  last = 0;
  $('play').textContent = playing ? 'Ⅱ 暂停' : '▶ 播放';
}
function reset() {
  play(false);
  custom = null;
  held.clear();
  pan = 0;
  side = 0;
  offset = 0;
  height = 1.55;
  [yaw, pitch, dist, lens] = {
    wide: [ww / hh > 2 ? -122 : -135, 48, 1, 75],
    orbit: [-32, 37, 32, 65],
    ride: [0, 5, 0, 82],
    body: [0, 0, 0, 82],
    steer: [0, 6, 0, 82],
    free: [0, 0, 0, 82],
  }[mode];
  dirty = true;
}
function choose(name) {
  const start = mode === 'wide' ? null : view();
  mode = name;
  $('speed').replaceChildren();
  const archived = mode === 'body';
  for (const v of archived ? [0.25, 0.5, 1, 2, 4] : [10, 20, 30, 40, 60, 100]) {
    $('speed').add(new Option(v + (archived ? ' ×' : ' km/h'), v, false, v === (archived ? 1 : 30)));
  }
  $('speed').hidden = $('play').hidden = ['free', 'steer'].includes(mode);
  for (const k of tabs) $(k).classList.toggle('on', k === mode);
  $('line').checked = mode === 'wide';
  $('help').textContent = {
    wide: '单击路线选点，双击进入环绕 · 拖动旋转 · 滚轮缩放',
    orbit: '拖动环绕 · 滚轮缩放 · 右键平移 · 双击进入沿路视角',
    ride: '拖动转头 · A/D 横移 · H 净屏',
    free: 'W/S 前后 · A/D 横移 · Q/E 升降 · Shift 加速',
    steer: 'W/S 前后 · A/D 转向 · 空格制动',
    body: '历史位姿 · 拖动转头 · H 净屏',
  }[mode];
  reset();
  set(pos);
  if (mode === 'free' && start) {
    free = { eye: start.eye.slice(), f: start.forward.slice(), u: start.up.slice() };
    pitch = 0;
    lens = (2 * Math.atan(1 / start.opt[0])) / rad;
  }
  resize();
}
let counter = 0;
function update(t) {
  if (fail) return;
  try {
    if (ready) {
      const dt = Math.min(0.12, (t - prevTime) / 1000);
      prevTime = t;
      if (mode === 'steer' && (held.size || car.v)) drive(dt);
      if (mode === 'free' && held.size && orient) {
        const step = dt * (held.has('ShiftLeft') || held.has('ShiftRight') ? 12 : 3);
        const axis = (a, b) => step * (Number(held.has('Key' + a)) - Number(held.has('Key' + b)));
        free.eye = add(
          add(add(free.eye, orient.forward, axis('W', 'S')), orient.r, axis('D', 'A')),
          [0, 0, 1],
          axis('Q', 'E'),
        );
        dirty = true;
      }
      if (playing && mode === 'body') {
        frame = Math.min(META.poses - 1, frame + dt * 50 * Number($('speed').value));
        set(body[Math.floor(frame) * 10], true);
        if (frame >= META.poses - 1) play(false);
      } else if (playing) {
        if (last) {
          set(pos + (Math.min(0.18, (t - last) / 1000) * Number($('speed').value)) / 3.6);
          if (pos >= max) play(false);
        }
        last = t;
      }
      if (dirty) {
        if (!loading && currentKey() !== installed) prepare().catch(problem);
        draw();
        if (playing || held.size || (mode === 'steer' && car.v)) {
          if (t - stamp > 500) {
            $('fps').textContent = Math.round((1000 * counter) / (t - stamp)) + ' fps';
            stamp = t;
            counter = 0;
          }
          counter++;
        } else {
          $('fps').textContent = '静止';
          counter = 0;
          stamp = t;
        }
      }
    }
    requestAnimationFrame(update);
  } catch (e) {
    problem(e);
  }
}
function stepBy(sign) {
  play(false);
  set(pos + sign * (mode === 'wide' ? 50 : mode === 'ride' ? 1 : 4));
}
function zoom(value) {
  custom = null;
  if (mode === 'wide') dist = clamp(dist * value, 0.018, 2.8);
  else if (mode === 'orbit') dist = clamp(dist * value, 2.2, 1900);
  else lens = clamp(lens * value, 30, 108);
  dirty = true;
}
async function start() {
  if (!g || !globalThis.DecompressionStream) throw Error('浏览器缺少必要功能');
  g.clearColor(0, 0, 0, 0);
  g.enable(g.DEPTH_TEST);
  model = program(surfaceVert, surfaceFrag);
  const [a, b] = await Promise.all([inflate('path'), inflate('shell')]);
  path = new Float32Array(a);
  ranges = new Uint16Array(b);
  if (path.length !== length * 16 || ranges.length !== length * 114) throw Error('断面数据长度异常');
  for (let j = 0; j < META.count; j += 8) {
    tiles.push(
      ...(await Promise.all(Array.from({ length: Math.min(META.count - j, 8) }, (_, i) => load(j + i, true)))),
    );
    $('loading').firstElementChild.textContent = '正在拼接全程网格　' + tiles.length + ' / ' + META.count;
  }
  $('loading').firstElementChild.textContent = '加载高斯与远景…';
  await initField();
  if (META.poses) body = new Float32Array(await inflate('body'));
  else $('body').hidden = true;
  controls();
  resize();
  choose('ride');
  await prepare();
  ready = true;
  $('loading').hidden = true;
  requestAnimationFrame(update);
}
// The simulator supplies camera pose in the survey frame, never a source image or route index.
const boot = start();
boot.catch(problem);
let serial = 0;
window.tm99 = Object.freeze({
  ready: boot,
  async setPose({ eye, right, forward, hfov = 82 }) {
    await boot;
    if (
      ![eye, right, forward].every((v) => Array.isArray(v) && v.length === 3 && v.every(Number.isFinite)) ||
      !Number.isFinite(hfov) ||
      hfov < 20 ||
      hfov > 135 ||
      Math.abs(dot(right, forward)) > 0.001 ||
      Math.abs(dot(right, right) - 1) > 0.001 ||
      Math.abs(dot(forward, forward) - 1) > 0.001
    )
      throw Error('无效相机位姿');
    const token = ++serial;
    if (mode !== 'free') choose('free');
    const f = unit(forward),
      u = unit(cross(right, f)),
      r = cross(f, u);
    free = { eye: eye.slice(), f, u };
    yaw = pitch = 0;
    lens = hfov;
    custom = {
      eye: free.eye,
      r,
      up: u,
      forward: f,
      x: 1 / Math.tan((rad * hfov) / 2),
      basis: [...r, ...u, ...f],
    };
    dirty = true;
    while (loading && !fail) await new Promise(requestAnimationFrame);
    if (token !== serial || !custom || fail) return false;
    if (currentKey() !== installed) await prepare();
    if (token !== serial || !custom || fail) return false;
    draw();
    return true;
  },
  canvas: el,
});
