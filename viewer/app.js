// app.js
//
// The live viewer. It runs in the browser on the laptop; the robot only
// sends data (tools/viewer_bridge.cpp) and this page does all the drawing.
//
// The file reads top to bottom:
//   1. Scene       the 3D world: floor grid, lights, mouse controls
//   2. Layers      one per thing you can switch on and off under "Displays"
//   3. Messages    decoding what arrives on the WebSocket (see
//                  src/telemetry/viewer_protocol.hpp for the layout)
//   4. Panels      the camera picture and the numbers on the right
//   5. Connection  open the WebSocket, reconnect when it drops
//   6. Frame loop  runs for every screen refresh
//
// World coordinates are the robot's: x forward from where it started, y to
// its left, z up, in metres. Nothing here can send a command to the robot.

import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { buildRobot } from './robot_model.js';

const $ = (id) => document.getElementById(id);

// ============================================================================
// 1. Scene
// ============================================================================

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);   // z is up, as on the robot

const canvas = $('scene');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0e1116);

const camera = new THREE.PerspectiveCamera(50, 1, 0.02, 200);
const HOME_VIEW = { position: new THREE.Vector3(-1.9, -1.5, 1.7), target: new THREE.Vector3(0.5, 0, 0.15) };
camera.position.copy(HOME_VIEW.position);
const controls = new OrbitControls(camera, canvas);
controls.target.copy(HOME_VIEW.target);
controls.enableDamping = true;
controls.dampingFactor = 0.12;
controls.maxPolarAngle = Math.PI / 2 - 0.02;   // do not go under the floor
controls.minDistance = 0.3;
controls.maxDistance = 40;

const sky = new THREE.HemisphereLight(0xffffff, 0x2a3140, 1.7);
sky.position.set(0, 0, 1);            // up is z here, not three.js's usual y
scene.add(sky);
const sun = new THREE.DirectionalLight(0xffffff, 1.6);
sun.position.set(-2, -3, 6);
scene.add(sun);
const fill = new THREE.DirectionalLight(0xffffff, 0.7);   // so that a black robot's sides are not lost
fill.position.set(3, 2, 1.5);
scene.add(fill);

// The panels cover the edges of the window, so the middle of the picture is
// moved to the middle of the part that is left free.
function resize() {
  const width = window.innerWidth, height = window.innerHeight;
  renderer.setSize(width, height, false);
  camera.aspect = width / height;
  const covered = (selector) => {
    const element = document.querySelector(selector);
    return element && getComputedStyle(element).display !== 'none' ? element.offsetWidth + 12 : 0;
  };
  const shiftX = (covered('.panel.right') - covered('.panel.left')) / 2;
  camera.setViewOffset(width, height, shiftX, -22, width, height);
  camera.updateProjectionMatrix();
}
window.addEventListener('resize', resize);
resize();

// ============================================================================
// 2. Layers
// ============================================================================

const layers = {};   // name -> THREE.Object3D, toggled by the checkboxes

// ---- 1 m grid, with a marker where the robot started -------------------------
{
  const group = new THREE.Group();
  const grid = new THREE.GridHelper(26, 26, 0x5a6677, 0x2e3744);
  grid.rotation.x = Math.PI / 2;        // GridHelper lies in x-z; ours is x-y
  grid.position.z = -0.002;
  group.add(grid);
  const axes = new THREE.AxesHelper(0.3);   // red = x (forward at start), green = y (left)
  axes.position.z = 0.003;
  group.add(axes);
  layers.grid = group;
  scene.add(group);
}

// ---- The robot ------------------------------------------------------------------
const robot = buildRobot();
layers.robot = robot.root;
scene.add(robot.root);
// Parts that are not fitted yet can be tried on from the Displays panel.
layers.jetson = robot.parts.jetson;
layers.arm = robot.parts.arm;

// ---- Global map: one texture pixel per 5 cm cell ----------------------------------
const map = {
  size: 512,
  cellSize: 0.05,
  origin: -12.8,
  cells: new Int8Array(512 * 512),
  pixels: new Uint8Array(512 * 512 * 4),
  texture: null,
  wallsDirty: false,
  known: { x0: 512, y0: 512, x1: -1, y1: -1 },
};
{
  map.texture = new THREE.DataTexture(map.pixels, map.size, map.size, THREE.RGBAFormat);
  map.texture.magFilter = THREE.NearestFilter;
  map.texture.minFilter = THREE.LinearFilter;
  map.texture.colorSpace = THREE.SRGBColorSpace;
  const plane = new THREE.Mesh(
    new THREE.PlaneGeometry(map.size * map.cellSize, map.size * map.cellSize),
    new THREE.MeshBasicMaterial({ map: map.texture, transparent: true, depthWrite: false }));
  plane.position.z = 0.001;
  layers.map = plane;
  scene.add(plane);
}

// Colours of a map cell by its evidence value: -100 free ... +100 occupied.
function paintCell(index, value) {
  const p = index * 4;
  if (value > 0) {            // occupied: near white, stronger with more evidence
    const a = Math.min(1, value / 30);
    map.pixels[p] = 226; map.pixels[p + 1] = 232; map.pixels[p + 2] = 240; map.pixels[p + 3] = 255 * a;
  } else if (value < 0) {     // free: a lighter patch of floor
    const a = Math.min(1, -value / 20);
    map.pixels[p] = 52; map.pixels[p + 1] = 61; map.pixels[p + 2] = 74; map.pixels[p + 3] = 235 * a;
  } else {                    // unknown: see through to the background
    map.pixels[p + 3] = 0;
  }
}

// ---- Map walls in 3D: a short block on every occupied cell --------------------------
const WALL_LIMIT = 30000;
const walls = new THREE.InstancedMesh(
  new THREE.BoxGeometry(0.05, 0.05, 0.22),
  new THREE.MeshStandardMaterial({ color: 0x93a4b8, roughness: 0.9, transparent: true, opacity: 0.8 }),
  WALL_LIMIT);
walls.count = 0;
walls.frustumCulled = false;
layers.walls = walls;
scene.add(walls);

function rebuildWalls() {
  const matrix = new THREE.Matrix4();
  let count = 0;
  const k = map.known;
  for (let y = k.y0; y <= k.y1 && count < WALL_LIMIT; y++) {
    for (let x = k.x0; x <= k.x1 && count < WALL_LIMIT; x++) {
      if (map.cells[y * map.size + x] > 30) {
        matrix.setPosition(map.origin + (x + 0.5) * map.cellSize, map.origin + (y + 0.5) * map.cellSize, 0.11);
        walls.setMatrixAt(count++, matrix);
      }
    }
  }
  walls.count = count;
  walls.instanceMatrix.needsUpdate = true;
}

// ---- Driven path --------------------------------------------------------------------
const PATH_LIMIT = 100000;
const path = { positions: new Float32Array(PATH_LIMIT * 3), count: 0, line: null };
{
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(path.positions, 3));
  geometry.setDrawRange(0, 0);
  path.line = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color: 0x3fb950 }));
  path.line.frustumCulled = false;
  layers.path = path.line;
  scene.add(path.line);
}

// ---- Depth points: what the camera measures right now, placed in the world --------------
const CLOUD_LIMIT = 160 * 120;
const cloud = {
  positions: new Float32Array(CLOUD_LIMIT * 3),
  colours: new Float32Array(CLOUD_LIMIT * 3),
  points: null,
};
{
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(cloud.positions, 3));
  geometry.setAttribute('color', new THREE.BufferAttribute(cloud.colours, 3));
  geometry.setDrawRange(0, 0);
  cloud.points = new THREE.Points(geometry, new THREE.PointsMaterial({ size: 2.5, sizeAttenuation: false, vertexColors: true }));
  cloud.points.frustumCulled = false;
  layers.cloud = cloud.points;
  scene.add(cloud.points);
}

// ---- Camera view: the four edges of what the lens sees, 0.8 m out -------------------------
const cone = new THREE.LineSegments(
  new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(8 * 2 * 3), 3)),
  new THREE.LineBasicMaterial({ color: 0x58a6ff, transparent: true, opacity: 0.7 }));
cone.frustumCulled = false;
layers.cone = cone;
robot.root.add(cone);   // moves with the robot

function updateCone(lens) {
  // Corner rays of a 640x480 image with the Astra's focal length.
  const reach = 0.8, halfX = 320 / 570.3, halfY = 240 / 570.3;
  const corners = [[-halfX, halfY], [halfX, halfY], [halfX, -halfY], [-halfX, -halfY]]
    .map(([x, y]) => lens.toRobot(x * reach, y * reach, reach));
  const apex = lens.toRobot(0, 0, 0);
  const p = cone.geometry.attributes.position.array;
  let i = 0;
  const put = (a, b) => { p.set(a, i); p.set(b, i + 3); i += 6; };
  for (let k = 0; k < 4; k++) {
    put(apex, corners[k]);
    put(corners[k], corners[(k + 1) % 4]);
  }
  cone.geometry.attributes.position.needsUpdate = true;
}

// ---- Obstacle strip: the lane the watcher guards, and the nearest thing in it ---------------
const strip = new THREE.Group();
const stripLane = new THREE.Mesh(
  new THREE.PlaneGeometry(0.8, 0.5),
  new THREE.MeshBasicMaterial({ color: 0x3fb950, transparent: true, opacity: 0.22, depthWrite: false, side: THREE.DoubleSide }));
stripLane.position.set(0.18 + 0.4, 0, 0.006);
const stripBar = new THREE.Mesh(
  new THREE.BoxGeometry(0.02, 0.5, 0.3),
  new THREE.MeshBasicMaterial({ color: 0xf85149, transparent: true, opacity: 0.55 }));
strip.add(stripLane, stripBar);
strip.visible = false;
layers.strip = strip;
robot.root.add(strip);

// ---- Target heading: where the drive program is steering to, during a move ---------------------
// Drawn in the world, not on the robot, because it is a direction on the floor.
const aim = new THREE.Group();
{
  const shaft = new THREE.Mesh(new THREE.BoxGeometry(0.36, 0.012, 0.004), new THREE.MeshBasicMaterial({ color: 0xd29922 }));
  shaft.position.set(0.18 + 0.18, 0, 0);
  const head = new THREE.Mesh(new THREE.ConeGeometry(0.03, 0.08, 3), new THREE.MeshBasicMaterial({ color: 0xd29922 }));
  head.rotation.z = -Math.PI / 2;
  head.scale.z = 0.1;
  head.position.set(0.18 + 0.36 + 0.04, 0, 0);
  aim.add(shaft, head);
  aim.position.z = 0.014;
}
layers.aim = aim;
scene.add(aim);

// ---- Checkboxes -------------------------------------------------------------------------------
for (const box of document.querySelectorAll('[data-layer]')) {
  const name = box.dataset.layer;
  const saved = localStorage.getItem('layer.' + name);
  if (saved !== null) box.checked = saved === '1';
  const apply = () => {
    layers[name].userData.wanted = box.checked;
    layers[name].visible = box.checked && layers[name].userData.available !== false;
    localStorage.setItem('layer.' + name, box.checked ? '1' : '0');
  };
  box.addEventListener('change', apply);
  apply();
}
// A layer can also be hidden because there is nothing to show yet.
function setAvailable(name, available) {
  const layer = layers[name];
  layer.userData.available = available;
  layer.visible = available && layer.userData.wanted !== false;
}
setAvailable('strip', false);
setAvailable('cone', false);
setAvailable('aim', false);

// ============================================================================
// 3. Messages
// ============================================================================

const KIND = { camera: 1, depth: 2, map: 3, path: 4 };
const HEADER_BYTES = 16;

let state = null;            // the newest {"type":"state"} message
let stateArrived = 0;        // performance.now() when it came
const pose = { x: 0, y: 0, heading: 0, seen: false };   // where the model is drawn (smoothed)
const counters = { bytes: 0, pictures: 0, depths: 0 };

// The camera's place on the robot, worked out from the floor plane the
// watcher measured: y = a z + b x + c in camera coordinates (x right, y up,
// z forward). Same arithmetic as src/mapping/depth_scan.cpp.
function makeLens(a, b, c, forward, left) {
  const norm = Math.hypot(1, a, b);
  const up = [-b / norm, 1 / norm, -a / norm];
  const dotUpZ = up[2];
  let ahead = [-dotUpZ * up[0], -dotUpZ * up[1], 1 - dotUpZ * up[2]];
  const aheadLength = Math.hypot(...ahead);
  ahead = ahead.map((v) => v / aheadLength);
  const dotUpX = up[0], dotAheadX = ahead[0];
  let right = [1 - dotUpX * up[0] - dotAheadX * ahead[0], -dotUpX * up[1] - dotAheadX * ahead[1], -dotUpX * up[2] - dotAheadX * ahead[2]];
  const rightLength = Math.hypot(...right);
  right = right.map((v) => v / rightLength);
  const height = -c / norm;
  return {
    height,
    tiltUp: Math.atan(-a),
    // Camera point (x right, y up, z forward) -> robot frame (forward, left, up).
    toRobot(x, y, z) {
      return [
        x * ahead[0] + y * ahead[1] + z * ahead[2] + forward,
        -(x * right[0] + y * right[1] + z * right[2]) + left,
        x * up[0] + y * up[1] + z * up[2] + height,
      ];
    },
  };
}

function onDepth(view, buffer) {
  let at = HEADER_BYTES;
  const width = view.getUint16(at, true), height = view.getUint16(at + 2, true);
  const focal = view.getFloat32(at + 4, true);
  const lens = makeLens(view.getFloat32(at + 8, true), view.getFloat32(at + 12, true), view.getFloat32(at + 16, true),
                        view.getFloat32(at + 20, true), view.getFloat32(at + 24, true));
  const robotX = view.getFloat32(at + 28, true), robotY = view.getFloat32(at + 32, true);
  const heading = view.getFloat32(at + 36, true);
  at += 40;
  const depth = new Uint16Array(buffer.slice(at, at + width * height * 2));
  counters.depths++;

  // Place every reading in the world and colour it the way the map judges it.
  const cosH = Math.cos(heading), sinH = Math.sin(heading);
  const cx = width / 2 - 0.5, cy = height / 2 - 0.5;
  let n = 0;
  for (let v = 0; v < height; v++) {
    for (let u = 0; u < width; u++) {
      const mm = depth[v * width + u];
      if (mm === 0 || n >= CLOUD_LIMIT) continue;
      const z = mm / 1000;
      const [forward, left, up] = lens.toRobot((u - cx) * z / focal, (cy - v) * z / focal, z);
      cloud.positions[n * 3] = robotX + forward * cosH - left * sinH;
      cloud.positions[n * 3 + 1] = robotY + forward * sinH + left * cosH;
      cloud.positions[n * 3 + 2] = up;
      let r = 1.0, g = 0.69, b = 0.13;                             // in the robot's way
      if (Math.abs(up) <= 0.05) { r = 0.37; g = 0.42; b = 0.48; }  // floor
      else if (up > 0.6) { r = 0.35; g = 0.65; b = 1.0; }          // above the robot
      else if (up < 0) { r = 0.75; g = 0.3; b = 0.9; }             // below the floor
      cloud.colours[n * 3] = r; cloud.colours[n * 3 + 1] = g; cloud.colours[n * 3 + 2] = b;
      n++;
    }
  }
  cloud.points.geometry.setDrawRange(0, n);
  cloud.points.geometry.attributes.position.needsUpdate = true;
  cloud.points.geometry.attributes.color.needsUpdate = true;

  // Raise and tilt the model's camera to what was measured. It keeps its own
  // place fore-and-aft unless the bridge was told where the lens is.
  const [lensForward, lensLeft, lensUp] = lens.toRobot(0, 0, 0);
  if (lensForward !== 0 || lensLeft !== 0) { robot.camera.position.x = lensForward - 0.021; robot.camera.position.y = lensLeft; }
  robot.camera.position.z = lensUp;
  robot.camera.rotation.y = -lens.tiltUp;
  updateCone(lens);
  setAvailable('cone', true);

  lastDepth = { width, height, depth };
  if (pictureMode === 'depth') drawDepthPicture();
}

function onMap(view, buffer) {
  let at = HEADER_BYTES;
  map.cellSize = view.getFloat32(at, true);
  map.origin = view.getFloat32(at + 4, true);
  const x0 = view.getUint16(at + 16, true), y0 = view.getUint16(at + 18, true);
  const width = view.getUint16(at + 20, true), height = view.getUint16(at + 22, true);
  at += 24;
  const cells = new Int8Array(buffer, at, width * height);
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const index = (y0 + y) * map.size + (x0 + x);
      const value = cells[y * width + x];
      map.cells[index] = value;
      paintCell(index, value);
    }
  }
  map.known.x0 = Math.min(map.known.x0, x0);
  map.known.y0 = Math.min(map.known.y0, y0);
  map.known.x1 = Math.max(map.known.x1, x0 + width - 1);
  map.known.y1 = Math.max(map.known.y1, y0 + height - 1);
  map.texture.needsUpdate = true;
  map.wallsDirty = true;
}

function onPath(view) {
  const first = view.getUint32(HEADER_BYTES, true), count = view.getUint32(HEADER_BYTES + 4, true);
  for (let k = 0; k < count && first + k < PATH_LIMIT; k++) {
    const at = HEADER_BYTES + 8 + k * 8;
    path.positions[(first + k) * 3] = view.getFloat32(at, true);
    path.positions[(first + k) * 3 + 1] = view.getFloat32(at + 4, true);
    path.positions[(first + k) * 3 + 2] = 0.012;
  }
  path.count = Math.min(first + count, PATH_LIMIT);
  path.line.geometry.setDrawRange(0, path.count);
  path.line.geometry.attributes.position.needsUpdate = true;
}

function onBinary(buffer) {
  counters.bytes += buffer.byteLength;
  const view = new DataView(buffer);
  switch (view.getUint8(0)) {
    case KIND.camera: onCameraPicture(buffer); break;
    case KIND.depth: onDepth(view, buffer); break;
    case KIND.map: onMap(view, buffer); break;
    case KIND.path: onPath(view); break;
  }
}

function onText(text) {
  counters.bytes += text.length;
  const message = JSON.parse(text);
  if (message.type === 'state') {
    state = message;
    stateArrived = performance.now();
  } else if (message.type === 'hello') {
    // A fresh connection: the bridge is about to send the whole map and path again.
    map.cells.fill(0);
    map.pixels.fill(0);
    map.known = { x0: map.size, y0: map.size, x1: -1, y1: -1 };
    map.texture.needsUpdate = true;
    map.wallsDirty = true;
    path.count = 0;
    path.line.geometry.setDrawRange(0, 0);
  }
}

// ============================================================================
// 4. Panels
// ============================================================================

const picture = $('picture');
const pictureContext = picture.getContext('2d');
let pictureMode = localStorage.getItem('picture') === 'depth' ? 'depth' : 'colour';
let lastDepth = null;
let lastPictureAt = 0;

async function onCameraPicture(buffer) {
  counters.pictures++;
  lastPictureAt = performance.now();
  if (pictureMode !== 'colour') return;
  const jpeg = new Blob([new Uint8Array(buffer, HEADER_BYTES + 8)], { type: 'image/jpeg' });
  const bitmap = await createImageBitmap(jpeg);
  if (pictureMode !== 'colour') return;
  if (picture.width !== bitmap.width) { picture.width = bitmap.width; picture.height = bitmap.height; }
  pictureContext.drawImage(bitmap, 0, 0);
  bitmap.close();
  $('picture-note').hidden = true;
}

// "Turbo" colour scale from 0 (dark blue) to 1 (dark red), as a fitted
// polynomial (Anton Mikhailov, Google, Apache 2.0) so no table is needed.
function turbo(t) {
  const poly = (c) => c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
  const r = poly([0.13572138, 4.61539260, -42.66032258, 132.13108234, -152.94239396, 59.28637943]);
  const g = poly([0.09140261, 2.19418839, 4.84296658, -14.18503333, 4.27729857, 2.82956604]);
  const b = poly([0.10667330, 12.64194608, -60.58204836, 110.36276771, -89.90310912, 27.34824973]);
  return [r, g, b].map((v) => 255 * Math.min(1, Math.max(0, v)));
}
const TURBO = Array.from({ length: 256 }, (_, i) => turbo(i / 255));   // index 0 = far (blue), 255 = near (red)

function drawDepthPicture() {
  if (!lastDepth) return;
  const { width, height, depth } = lastDepth;
  if (picture.width !== width) { picture.width = width; picture.height = height; }
  const image = pictureContext.createImageData(width, height);
  for (let i = 0; i < depth.length; i++) {
    const mm = depth[i];
    if (mm !== 0) {   // 0.5 m -> near end of the scale, 6 m -> far end
      const t = Math.min(1, Math.max(0, (mm - 500) / 5500));
      const [r, g, b] = TURBO[Math.round(255 * (1 - t))];
      image.data[i * 4] = r; image.data[i * 4 + 1] = g; image.data[i * 4 + 2] = b;
    }
    image.data[i * 4 + 3] = 255;
  }
  pictureContext.putImageData(image, 0, 0);
  $('picture-note').hidden = true;
}

function setPictureMode(mode) {
  pictureMode = mode;
  localStorage.setItem('picture', mode);
  $('tab-colour').classList.toggle('on', mode === 'colour');
  $('tab-depth').classList.toggle('on', mode === 'depth');
  picture.classList.toggle('blocky', mode === 'depth');
  $('depth-scale').hidden = mode !== 'depth';
  if (mode === 'depth') drawDepthPicture();
}
$('tab-colour').addEventListener('click', () => setPictureMode('colour'));
$('tab-depth').addEventListener('click', () => setPictureMode('depth'));
setPictureMode(pictureMode);

const WATCHER_REASONS = {
  1: 'something ahead', 2: 'view blocked up close', 3: 'depth image empty', 4: 'no depth frames',
  5: 'finding the floor', 6: 'watcher stopping', 7: 'camera has moved',
};

function setText(id, text, tone = '') {
  const element = $(id);
  if (element.textContent !== text) element.textContent = text;
  if (element.className !== tone && !element.classList.contains('dots')) element.className = tone;
}
function setDots(id, bits, order) {
  const dots = $(id).children;
  order.forEach((bit, i) => dots[i].classList.toggle('hit', (bits & bit) !== 0));
}

let rates = { pictures: 0, depths: 0, kbytes: 0 };

function updatePanels() {
  const link = $('link');
  const connected = socket && socket.readyState === WebSocket.OPEN;
  const fresh = state && performance.now() - stateArrived < 1500;
  if (!connected) { link.textContent = 'Disconnected, retrying'; link.className = 'pill down'; }
  else if (!fresh) { link.textContent = 'Connected, no data yet'; link.className = 'pill wait'; }
  else if (!state.base.alive) { link.textContent = 'Drive program not running'; link.className = 'pill wait'; }
  else if (state.base.simulated) { link.textContent = 'Simulation, not the real robot'; link.className = 'pill sim'; }
  else { link.textContent = 'Live'; link.className = 'pill live'; }
  // The numbers on the page are a simulator's for as long as the last data seen was.
  const simulated = Boolean(connected && state && state.base.seen && state.base.simulated);
  $('sim-banner').hidden = !simulated;

  robot.setGhost(!(connected && fresh && state.base.alive));
  if (!state) return;
  if (!connected || !fresh) {   // the numbers below are old: say so rather than show them as current
    setText('age', connected ? 'waiting for data from the bridge' : 'no connection to the robot', 'warn');
    setAvailable('strip', false);
    setAvailable('aim', false);
    return;
  }
  const { base, camera: cam, bridge } = state;
  const drive = state.drive && state.drive.valid ? state.drive : null;

  if (base.seen) {
    const percent = Math.min(100, Math.max(0, ((base.battery_v - 13.2) / (16.7 - 13.2)) * 100));
    setText('battery', `${base.battery_v.toFixed(1)} V` + (base.simulated ? '  (simulated)' : ''), percent < 15 ? 'bad' : '');
    $('battery-bar').style.width = `${percent}%`;
    $('battery-bar').style.background = percent < 15 ? 'var(--bad)' : percent < 35 ? 'var(--warn)' : 'var(--good)';
    setText('charger', base.charger);
    setText('speed', `${(base.v * 100).toFixed(1)} cm/s  (asked ${(base.v_target * 100).toFixed(1)})`);
    setText('turn', `${(base.w * 180 / Math.PI).toFixed(1)} °/s`);
    setText('position', `x ${base.x.toFixed(2)} m   y ${base.y.toFixed(2)} m`);
    const degrees = ((base.heading * 180 / Math.PI) % 360 + 540) % 360 - 180;
    setText('heading', `${degrees.toFixed(1)}°` + (base.gyro_calibrated ? '' : '  (wheels only, no gyro)'), base.gyro_calibrated ? '' : 'warn');
    setText('distance', `${base.distance.toFixed(2)} m`);
    setDots('bumper', base.bumper, [4, 2, 1]);      // left, centre, right
    setDots('cliff', base.cliff, [4, 2, 1]);
    setDots('drop', base.wheel_drop, [2, 1]);       // left, right
    // A stop can be latched without any of the sensor bits being set (a
    // timeout, say), so the drive program's own flag decides.
    const stopped = base.faults_latched !== 0 || (drive && drive.faulted);
    const faultText = base.faults_latched ? base.fault_text : 'stopped by a safety check';
    setText('faults', stopped ? `${faultText}, needs a clear` : 'none', stopped ? 'bad' : 'good');
    setText('age', base.alive ? `live, ${base.age_ms.toFixed(0)} ms old` : `stopped ${(base.age_ms / 1000).toFixed(0)} s ago`, base.alive ? '' : 'warn');
  } else {
    setText('age', 'drive program has not run', 'warn');
  }

  // What the drive program is doing right now.
  const moving = drive && drive.phase !== 0;
  if (!drive) setText('doing', base.seen ? 'no move information' : '–', 'dim');
  else if (drive.locked) setText('doing', 'locked, will not move', 'warn');
  else if (!moving) setText('doing', `idle, ${(drive.motion_budget_s - drive.motion_used_s).toFixed(0)} s of motion left`);
  else if (drive.kind === 3) setText('doing', 'steered by hand');
  else if (drive.kind === 4) setText('doing', `following a path, ${(drive.to_go * 100).toFixed(0)} cm to go` + (drive.phase === 2 ? ' (settling)' : ''));
  else if (drive.kind === 1) setText('doing', `forward, ${(drive.to_go * 100).toFixed(0)} cm to go` + (drive.phase === 2 ? ' (settling)' : ''));
  else setText('doing', `turning ${drive.to_go >= 0 ? 'left' : 'right'}, ${Math.abs(drive.to_go).toFixed(1)}° to go` + (drive.phase === 2 ? ' (settling)' : ''));
  setAvailable('aim', Boolean(moving));
  if (moving) {
    aim.position.x = pose.x; aim.position.y = pose.y;
    aim.rotation.z = drive.heading_setpoint;
  }

  // Room on each side: the camera watcher's own numbers if it publishes
  // them, otherwise what the drive program last heard from it.
  const watcher = cam.watcher;
  const sideSource = cam.depth_alive && watcher.valid ? watcher : (drive && drive.watcher_fresh && drive.watcher_has_sides ? drive : null);
  const side = (mm) => (mm ? `${(mm / 1000).toFixed(2)} m` : 'open');
  if (sideSource) setText('sides', `left ${side(sideSource.left_mm)}, right ${side(sideSource.right_mm)}`);
  else setText('sides', 'not measured', 'dim');

  if (!cam.depth_alive && drive && drive.watcher_used && drive.watcher_fresh) {
    setText('watcher', drive.watcher_clear ? 'clear (heard by the drive program)' : 'BLOCKED (heard by the drive program)', drive.watcher_clear ? 'good' : 'bad');
  } else if (!cam.depth_alive) setText('watcher', drive && !drive.watcher_used ? 'no watcher in use' : 'no depth camera data', 'warn');
  else if (!watcher.valid) setText('watcher', 'watcher not reporting', 'dim');
  else if (watcher.clear) setText('watcher', watcher.nearest_mm ? `clear, nearest ${(watcher.nearest_mm / 1000).toFixed(2)} m` : 'clear', 'good');
  else setText('watcher', `BLOCKED: ${WATCHER_REASONS[watcher.reason] || 'reason ' + watcher.reason}` + (watcher.nearest_mm ? ` at ${(watcher.nearest_mm / 1000).toFixed(2)} m` : ''), 'bad');

  setAvailable('strip', cam.depth_alive && watcher.valid);
  stripLane.material.color.set(watcher.clear ? 0x3fb950 : 0xf85149);
  stripBar.visible = watcher.nearest_mm > 0 && watcher.nearest_mm < 4000;
  stripBar.position.set(watcher.nearest_mm / 1000, 0, 0.15);

  setText('lens', cam.floor_known ? `${(cam.height_m * 100).toFixed(0)} cm up, tilted ${cam.tilt_up_deg.toFixed(1)}° up` : (cam.depth_alive ? 'floor not found yet' : 'no data'), cam.floor_known ? '' : 'warn');
  setText('network', `${rates.kbytes.toFixed(0)} kB/s, ${rates.pictures.toFixed(0)} pictures/s`);
  setText('load', `${bridge.cpu_percent.toFixed(0)}% of one core` + (bridge.skipped ? `, ${bridge.skipped} skipped` : ''));
  setText('picture-rate', pictureMode === 'colour' ? `${rates.pictures.toFixed(0)} pictures/s` : `${rates.depths.toFixed(0)} depth frames/s`);
  if (performance.now() - lastPictureAt > 3000 && pictureMode === 'colour') {
    $('picture-note').hidden = false;
    $('picture-note').textContent = cam.colour_alive ? 'Waiting for the camera…'
      : (base.simulated ? 'This simulation has no camera' : 'No colour picture from the robot');
  }
}
setInterval(updatePanels, 100);
setInterval(() => {
  rates = { pictures: counters.pictures, depths: counters.depths, kbytes: counters.bytes / 1000 };
  counters.pictures = counters.depths = counters.bytes = 0;
}, 1000);

// ============================================================================
// 5. Connection
// ============================================================================

// Normally the page is served by the robot, so the data comes from the same
// address. "?robot=192.168.1.50:8080" points a page from elsewhere at a robot.
const robotAddress = new URLSearchParams(location.search).get('robot') || location.host;
let socket = null;

function connect() {
  socket = new WebSocket(`ws://${robotAddress}/ws`);
  socket.binaryType = 'arraybuffer';
  socket.onmessage = (event) => (typeof event.data === 'string' ? onText(event.data) : onBinary(event.data));
  socket.onclose = () => setTimeout(connect, 1000);
  socket.onerror = () => socket.close();
}
connect();

// ============================================================================
// 6. Frame loop
// ============================================================================

let follow = localStorage.getItem('follow') !== '0';   // on unless switched off
$('view-follow').classList.toggle('on', follow);
$('view-follow').addEventListener('click', () => {
  follow = !follow;
  localStorage.setItem('follow', follow ? '1' : '0');
  $('view-follow').classList.toggle('on', follow);
});
function viewTop() {
  const target = controls.target;
  camera.position.set(target.x - 0.001, target.y, Math.max(6, camera.position.distanceTo(target)));
}
function viewReset() {
  const shift = follow ? new THREE.Vector3(pose.x, pose.y, 0) : new THREE.Vector3();
  camera.position.copy(HOME_VIEW.position).add(shift);
  controls.target.copy(HOME_VIEW.target).add(shift);
}
$('view-top').addEventListener('click', viewTop);
$('view-reset').addEventListener('click', viewReset);
window.addEventListener('keydown', (event) => {
  if (event.key === 'f') $('view-follow').click();
  if (event.key === 't') viewTop();
  if (event.key === 'r') viewReset();
});

let lastFrame = performance.now();
let lastWallBuild = 0;

function frame(now) {
  const dt = Math.min(0.1, (now - lastFrame) / 1000);
  lastFrame = now;

  if (state && state.base.seen) {
    const base = state.base;
    // Slide towards the newest pose instead of jumping 20 times a second.
    const blend = pose.seen ? 1 - Math.exp(-dt * 18) : 1;
    const before = { x: pose.x, y: pose.y };
    pose.x += (base.x - pose.x) * blend;
    pose.y += (base.y - pose.y) * blend;
    pose.heading += (base.heading - pose.heading) * blend;
    pose.seen = true;
    robot.root.position.set(pose.x, pose.y, 0);
    robot.root.rotation.z = pose.heading;

    // Wheels: each turns at its own rim speed.
    if (state.base.alive) {
      const half = 0.115, radius = 0.035;
      robot.wheels.left.rotation.y += ((base.v - base.w * half) / radius) * dt;
      robot.wheels.right.rotation.y += ((base.v + base.w * half) / radius) * dt;
    }
    if (follow) {   // carry the view along with the robot, without turning it
      const dx = pose.x - before.x, dy = pose.y - before.y;
      camera.position.x += dx; camera.position.y += dy;
      controls.target.x += dx; controls.target.y += dy;
    }
  }

  if (map.wallsDirty && now - lastWallBuild > 400) {
    map.wallsDirty = false;
    lastWallBuild = now;
    rebuildWalls();
  }

  controls.update();
  renderer.render(scene, camera);
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);

// For tests and for poking around in the browser console.
window.viewer = { scene, camera, controls, map, path, cloud, robot, get state() { return state; } };
