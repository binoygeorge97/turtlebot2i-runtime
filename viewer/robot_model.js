// robot_model.js
//
// A 3D model of this particular TurtleBot 2i, built from simple shapes after
// photos of the real robot: a Kobuki base, five black perforated plates on
// black posts, and what is bolted to them. It is a likeness, not CAD: sizes
// of bought parts are their real ones, and positions are read off the photos
// to within a few centimetres.
//
// From the floor up:
//   base        Kobuki, with the NUC sitting on it (front right)
//   plate 1     a low plate just above the NUC
//   plate 2     the big LiPo battery, poking out at the front right
//   plate 3     the USB hub and the little voltage display
//   shelf 4     the Orbbec Astra, the camera the robot navigates by,
//               looking out through the gap in the front of the shelf
//   shelf 5     empty; only a rim around the back
//   top plate   RealSense D435 (silver) and the Creative depth camera
//
// Coordinates are the robot's own: x forward, y left, z up, in metres, with
// the origin on the floor between the wheels.
//
// Returned by name, for the viewer to use:
//   wheels.left / wheels.right   spin about their axle
//   camera                        the Astra; raised and tilted to what the watcher measured
//   parts.jetson, parts.arm       not on the robot today; hidden unless switched on
//   arm.setJoints([...])          ready for live joint angles (arm phase)

import * as THREE from 'three';

const COLOURS = {
  body: 0x2c323b,
  bumper: 0x191c21,
  plate: 0x23272e,
  post: 0x1f2329,
  dark: 0x262a31,       // black plastic boxes
  metal: 0xb9c0c8,
  silver: 0xc9ced4,
  rubber: 0x0c0d0f,
  hub: 0x9aa3ad,
  lens: 0x08080a,
  gold: 0xc8a13a,
  red: 0xc0392b,
  usbBlue: 0x2f6fd6,
  accent: 0x58a6ff,
};

// Heights of the plates' undersides above the floor, and their thickness.
// Shelf 4 is set so that the Astra's lens comes 33 cm above the floor, as
// measured on the robot; the rest are spaced as in the photos.
const LEVEL = { baseTop: 0.111, p1: 0.152, p2: 0.196, p3: 0.262, s4: 0.293, s5: 0.372, top: 0.415 };
const PLATE_THICKNESS = 0.004;
const on = (level) => level + PLATE_THICKNESS;   // the surface things stand on

function material(colour, extra = {}) {
  return new THREE.MeshStandardMaterial({ color: colour, roughness: 0.65, metalness: 0.1, ...extra });
}

// A box positioned by its centre.
function box(sizeX, sizeY, sizeZ, colour, x = 0, y = 0, z = 0, extra = {}) {
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(sizeX, sizeY, sizeZ), material(colour, extra));
  mesh.position.set(x, y, z);
  return mesh;
}

// An upright cylinder (axis along z), positioned by its centre.
function drum(radius, height, colour, x = 0, y = 0, z = 0, segments = 48) {
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, height, segments), material(colour));
  mesh.rotation.x = Math.PI / 2;   // three.js cylinders stand along y; ours stand along z
  mesh.position.set(x, y, z);
  return mesh;
}

// A round lens looking along +x, positioned by its centre: dark glass in a
// lighter ring, so that it shows on a black camera.
function lens(radius, x, y, z, colour = COLOURS.lens) {
  const group = new THREE.Group();
  const ring = new THREE.Mesh(new THREE.CylinderGeometry(radius * 1.18, radius * 1.18, 0.002, 20), material(0x3a3f48, { metalness: 0.5 }));
  const glass = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, 0.003, 20),
                               material(colour, { roughness: 0.1, metalness: 0.8 }));
  group.add(ring, glass);
  group.rotation.z = Math.PI / 2;
  group.position.set(x, y, z);
  return group;
}

// ---- Kobuki base -----------------------------------------------------------------

function buildWheel() {
  const wheel = new THREE.Group();
  wheel.add(new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.022, 32), material(COLOURS.rubber)));
  wheel.add(new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 0.024, 24), material(COLOURS.hub)));
  for (let k = 0; k < 3; k++) {   // spokes, so that you can see it turning
    const spoke = box(0.062, 0.025, 0.006, COLOURS.hub);
    spoke.rotation.y = (k * Math.PI) / 3;
    wheel.add(spoke);
  }
  return wheel;
}

function buildBase() {
  const base = new THREE.Group();
  base.add(drum(0.177, 0.085, COLOURS.body, 0, 0, 0.0625));            // main body
  base.add(drum(0.170, 0.006, COLOURS.plate, 0, 0, 0.108));            // top cover
  // Bumper: the front half of a slightly wider ring.
  const bumper = new THREE.Mesh(
    new THREE.CylinderGeometry(0.181, 0.181, 0.05, 48, 1, true, 0, Math.PI),
    material(COLOURS.bumper, { side: THREE.DoubleSide }));
  bumper.rotation.x = Math.PI / 2;
  bumper.position.z = 0.05;
  base.add(bumper);
  for (const x of [0.115, -0.135]) {   // casters front and back
    const caster = new THREE.Mesh(new THREE.SphereGeometry(0.012, 16, 12), material(COLOURS.metal));
    caster.position.set(x, 0, 0.012);
    base.add(caster);
  }
  return base;
}

// ---- Plates and posts ---------------------------------------------------------------

// The plates are full of small holes. A tiny repeating picture of one hole
// gives that look without thousands of real holes.
function perforatedTexture() {
  const size = 64;
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = size;
  const context = canvas.getContext('2d');
  context.fillStyle = '#3a404b';
  context.fillRect(0, 0, size, size);
  context.fillStyle = '#0b0c0f';
  context.beginPath();
  context.arc(size / 2, size / 2, size * 0.14, 0, 2 * Math.PI);
  context.fill();
  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(1 / 0.0125, 1 / 0.0125);   // one hole every 12.5 mm
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  return texture;
}

// Outline of a round plate seen from above, with a slot cut into its front:
// straight sides `slotHalfWidth` either side of the centre line, ending in a
// half circle whose centre is `slotCentre` ahead of the middle of the plate.
// `front` cuts the plate off square that far ahead of the middle, which is
// how the upper shelves become a rim around the back. Every plate below the
// top one is some version of this.
function slottedDisc(radius, slotCentre, slotHalfWidth, front = radius) {
  const reach = Math.min(front, Math.sqrt(radius * radius - slotHalfWidth * slotHalfWidth));
  const start = Math.acos(reach / radius);
  const shape = new THREE.Shape();
  shape.moveTo(reach, slotHalfWidth);
  shape.absarc(0, 0, radius, start, 2 * Math.PI - start, false);                 // round the back
  shape.lineTo(reach, -slotHalfWidth);
  shape.absarc(slotCentre, 0, slotHalfWidth, -Math.PI / 2, Math.PI / 2, true);   // into the slot and out
  shape.closePath();
  return shape;
}

// Outline of the top plate: a square with the front corners cut off and the
// back corners rounded.
function topPlateOutline(half, cut, round) {
  const shape = new THREE.Shape();
  shape.moveTo(half, half - cut);
  shape.lineTo(half - cut, half);
  shape.lineTo(-half + round, half);
  shape.quadraticCurveTo(-half, half, -half, half - round);
  shape.lineTo(-half, -half + round);
  shape.quadraticCurveTo(-half, -half, -half + round, -half);
  shape.lineTo(half - cut, -half);
  shape.lineTo(half, -half + cut);
  shape.closePath();
  return shape;
}

function buildPlates() {
  const plates = new THREE.Group();
  const faces = new THREE.MeshStandardMaterial({ map: perforatedTexture(), roughness: 0.6, metalness: 0.25 });
  const edges = material(0x23272e, { roughness: 0.5 });
  const add = (shape, level) => {
    const geometry = new THREE.ExtrudeGeometry(shape, { depth: PLATE_THICKNESS, bevelEnabled: false, curveSegments: 40 });
    const plate = new THREE.Mesh(geometry, [faces, edges]);   // [top and bottom, rim]
    plate.position.z = level;
    plates.add(plate);
  };
  add(slottedDisc(0.152, 0.110, 0.045), LEVEL.p1);
  add(slottedDisc(0.165, 0.110, 0.050), LEVEL.p2);
  add(slottedDisc(0.165, 0.120, 0.050), LEVEL.p3);    // a small notch in front of the hub
  add(slottedDisc(0.165, 0.062, 0.062, 0.135), LEVEL.s4);    // a deep slot: the Astra sits at the end of it
  add(slottedDisc(0.165, -0.020, 0.105, 0.050), LEVEL.s5);   // little more than a rim around the back
  add(topPlateOutline(0.165, 0.055, 0.060), LEVEL.top);

  // The bracket that sticks out of plate 2 under the end of the battery.
  const bracket = box(0.060, 0.055, PLATE_THICKNESS, COLOURS.plate, 0.176, -0.082, LEVEL.p2 + PLATE_THICKNESS / 2);
  bracket.rotation.z = 0.5;
  plates.add(bracket);

  // Black hex posts from the base to the top plate.
  const posts = [[0.122, 0.078], [0.122, -0.078], [0.012, 0.150], [0.012, -0.150], [-0.118, 0.092], [-0.118, -0.092]];
  const length = LEVEL.top - LEVEL.baseTop;
  for (const [x, y] of posts) {
    plates.add(drum(0.0058, length, COLOURS.post, x, y, LEVEL.baseTop + length / 2, 6));
  }
  return plates;
}

// ---- What is bolted on ------------------------------------------------------------------

// The NUC: a low dark-grey box with a black lid and vent grilles.
function buildNuc() {
  const nuc = new THREE.Group();
  const size = 0.115, height = 0.038;
  nuc.add(box(size, size, height, 0x34383e, 0, 0, 0, { metalness: 0.4, roughness: 0.5 }));
  nuc.add(box(size, size, 0.003, 0x0e0f12, 0, 0, height / 2));                  // lid
  nuc.add(box(0.001, 0.085, 0.012, 0x090a0c, size / 2, 0, 0.004));              // front grille
  nuc.add(box(0.085, 0.001, 0.012, 0x090a0c, 0, -size / 2, 0.004));             // side grille
  nuc.add(box(0.001, 0.006, 0.006, COLOURS.accent, size / 2, -0.045, -0.010, { emissive: COLOURS.accent, emissiveIntensity: 0.8 }));
  return nuc;
}

// A wire that sags between the points it is given.
function wire(points, radius, colour) {
  const curve = new THREE.CatmullRomCurve3(points.map(([x, y, z]) => new THREE.Vector3(x, y, z)));
  return new THREE.Mesh(new THREE.TubeGeometry(curve, points.length * 8, radius, 6), material(colour));
}

// The LiPo pack: a silver brick with a black and gold label down each side
// and its leads coming out of one end.
function buildBattery() {
  const battery = new THREE.Group();
  const length = 0.168, width = 0.066, height = 0.058;
  battery.add(box(length, width, height, COLOURS.silver, 0, 0, 0, { roughness: 0.3, metalness: 0.65 }));
  battery.add(box(length - 0.004, width + 0.0012, height * 0.86, 0x0f1114, 0, 0, -0.002));                         // label, both sides
  battery.add(box(length * 0.26, width + 0.002, height * 0.62, COLOURS.gold, length * 0.30, 0, -0.006, { metalness: 0.55, roughness: 0.4 }));
  battery.add(box(0.001, width * 0.8, height * 0.8, 0x0b0c0e, length / 2 + 0.0004, 0, 0));                         // the end the leads leave by
  const end = length / 2;
  battery.add(wire([[end, 0.012, 0.010], [end + 0.030, 0.016, 0.004], [end + 0.050, 0.020, -0.030], [end + 0.050, 0.026, -0.070]], 0.0032, COLOURS.red));
  battery.add(wire([[end, -0.006, 0.010], [end + 0.028, -0.006, 0.002], [end + 0.044, -0.004, -0.032], [end + 0.042, 0.000, -0.066]], 0.0032, 0x101010));
  battery.add(box(0.012, 0.016, 0.022, COLOURS.red, end + 0.047, 0.014, -0.078));                                  // the plug
  return battery;
}

// The powered USB hub: a long bar with a row of switches.
function buildHub() {
  const hub = new THREE.Group();
  hub.add(box(0.048, 0.165, 0.024, COLOURS.dark));
  for (let k = 0; k < 7; k++) {
    hub.add(box(0.012, 0.010, 0.004, 0x30353d, 0.006, -0.066 + k * 0.022, 0.013));
  }
  return hub;
}

// The Orbbec Astra: a wide flat bar with three lenses, on a foot.
function buildAstra() {
  const camera = new THREE.Group();
  camera.add(box(0.040, 0.165, 0.030, COLOURS.dark));
  for (const y of [-0.05, -0.012, 0.038]) camera.add(lens(0.0075, 0.021, y, 0));
  camera.add(box(0.035, 0.06, 0.019, COLOURS.dark, -0.003, 0, -0.0245));   // its foot
  return camera;
}

// Intel RealSense D435: a small silver bar with four dark windows.
function buildRealSense() {
  const camera = new THREE.Group();
  const body = new THREE.Mesh(new THREE.CapsuleGeometry(0.0125, 0.065, 6, 16), material(COLOURS.silver, { roughness: 0.3, metalness: 0.7 }));
  camera.add(body);
  camera.add(box(0.002, 0.078, 0.017, 0x0c0d10, 0.0118, 0, 0));
  for (const y of [-0.029, -0.010, 0.012, 0.030]) camera.add(lens(0.0055, 0.0135, y, 0, 0x1d2630));
  return camera;
}

// The Creative depth camera (an SR300 inside): a dark bar clipped over the plate's edge.
function buildCreative() {
  const camera = new THREE.Group();
  camera.add(box(0.070, 0.050, 0.012, COLOURS.dark, -0.030, 0, 0.012));    // the clip, lying on the plate
  camera.add(box(0.028, 0.128, 0.034, 0x171c2a, 0.012, 0, -0.011));        // the camera, hanging in front
  for (const y of [-0.034, -0.012, 0.030]) camera.add(lens(0.005, 0.0265, y, -0.010));
  return camera;
}

// The finned aluminium case for the Jetson Xavier. Not on the robot yet.
function buildJetsonCase() {
  const jetson = new THREE.Group();
  const length = 0.120, width = 0.130, bodyHeight = 0.030, finHeight = 0.020;
  const metal = { roughness: 0.45, metalness: 0.55 };
  jetson.add(box(length, width, bodyHeight, 0x24272c, 0, 0, bodyHeight / 2, metal));
  const fins = 22;
  for (let k = 0; k < fins; k++) {
    const y = -width / 2 + (k + 0.5) * (width / fins);
    jetson.add(box(length, 0.0028, finHeight, 0x2b2f35, 0, y, bodyHeight + finHeight / 2, metal));
  }
  // The row of sockets, on the side facing the back of the robot.
  const face = -length / 2 - 0.0006;
  jetson.add(box(0.001, 0.108, 0.018, 0x0a0b0d, face, 0, 0.014));
  for (const y of [-0.012, 0.010]) {                                    // two pairs of blue USB 3 sockets
    jetson.add(box(0.001, 0.014, 0.006, COLOURS.usbBlue, face - 0.0004, y, 0.017));
    jetson.add(box(0.001, 0.014, 0.006, COLOURS.usbBlue, face - 0.0004, y, 0.009));
  }
  jetson.add(box(0.001, 0.016, 0.006, COLOURS.metal, face - 0.0004, 0.035, 0.017));   // DisplayPort
  jetson.add(box(0.001, 0.015, 0.005, COLOURS.metal, face - 0.0004, 0.035, 0.009));   // HDMI
  jetson.add(box(0.001, 0.016, 0.012, COLOURS.metal, face - 0.0004, -0.034, 0.013));  // network
  return jetson;
}

// The Pincher arm as a chain of joints, each a Group that turns about one
// axis, so that live joint angles can pose it later. Not on the robot today.
function buildArm() {
  const root = new THREE.Group();
  const servo = () => box(0.040, 0.032, 0.050, COLOURS.dark);
  const link = (length) => box(0.024, 0.036, length, 0xd7dbe0, 0, 0, length / 2);

  root.add(box(0.07, 0.07, 0.008, COLOURS.plate, 0, 0, 0.004));
  const turntable = new THREE.Group();         // joint 1: turns about z
  turntable.position.z = 0.008;
  turntable.add(box(0.050, 0.040, 0.040, COLOURS.dark, 0, 0, 0.020));
  root.add(turntable);

  const shoulder = new THREE.Group();          // joint 2: turns about y
  shoulder.position.z = 0.052;
  shoulder.add(servo(), link(0.105));
  turntable.add(shoulder);

  const elbow = new THREE.Group();             // joint 3
  elbow.position.z = 0.105;
  elbow.add(servo(), link(0.105));
  shoulder.add(elbow);

  const wrist = new THREE.Group();             // joint 4
  wrist.position.z = 0.105;
  wrist.add(servo(), link(0.060));
  elbow.add(wrist);

  const hand = new THREE.Group();              // the gripper
  hand.position.z = 0.060;
  hand.add(box(0.030, 0.060, 0.020, COLOURS.dark, 0, 0, 0.010));
  const fingers = [box(0.012, 0.006, 0.045, 0xd7dbe0, 0, 0.018, 0.042), box(0.012, 0.006, 0.045, 0xd7dbe0, 0, -0.018, 0.042)];
  hand.add(...fingers);
  wrist.add(hand);

  // Angles in radians: [turntable, shoulder, elbow, wrist], and the gripper
  // opening in metres. All zero = pointing straight up.
  const setJoints = ([pan, lift, bend, tip], opening = 0.03) => {
    turntable.rotation.z = pan;
    shoulder.rotation.y = lift;
    elbow.rotation.y = bend;
    wrist.rotation.y = tip;
    fingers[0].position.y = opening / 2 + 0.003;
    fingers[1].position.y = -opening / 2 - 0.003;
  };
  setJoints([0, -0.95, 2.25, 0.35]);   // folded, resting over the plate
  return { root, setJoints };
}

// ---- The whole robot ----------------------------------------------------------------------

export function buildRobot() {
  const robot = new THREE.Group();
  robot.add(buildBase());
  robot.add(buildPlates());

  const wheels = { left: buildWheel(), right: buildWheel() };
  wheels.left.position.set(0, 0.115, 0.035);
  wheels.right.position.set(0, -0.115, 0.035);
  robot.add(wheels.left, wheels.right);

  // On the base: the NUC, front right, under plate 1.
  const nuc = buildNuc();
  nuc.position.set(0.050, -0.075, LEVEL.baseTop + 0.019);
  robot.add(nuc);

  // Plate 2: the battery lying across the front right, its lead end over
  // the edge, and a second black box in the middle.
  const battery = buildBattery();
  battery.position.set(0.104, -0.098, on(LEVEL.p2) + 0.029);
  battery.rotation.z = 0.62;
  robot.add(battery);
  robot.add(box(0.105, 0.105, 0.036, COLOURS.dark, -0.010, 0.025, on(LEVEL.p2) + 0.018));
  robot.add(box(0.001, 0.070, 0.010, 0x07080a, 0.0428, 0.025, on(LEVEL.p2) + 0.022));   // its grille

  // Plate 3: the USB hub across the front, and the voltage display beside it.
  const hub = buildHub();
  hub.position.set(0.040, 0, on(LEVEL.p3) + 0.012);
  robot.add(hub);
  const display = new THREE.Group();
  display.add(box(0.014, 0.034, 0.010, 0x14161a));
  display.add(box(0.001, 0.024, 0.007, 0xff3b30, 0.0072, 0, 0, { emissive: 0xff3b30, emissiveIntensity: 1.0 }));
  display.position.set(0.112, 0.092, on(LEVEL.p3) + 0.005);
  display.rotation.z = 0.5;
  robot.add(display);

  // Shelf 4: the Astra, at the end of the slot. The viewer raises and tilts
  // it to what the watcher measures; this is where it sits until then.
  const camera = buildAstra();
  camera.position.set(-0.024, 0, on(LEVEL.s4) + 0.034);
  robot.add(camera);

  // Top plate: the RealSense on its little stand at the front edge, and the
  // Creative camera clipped over the edge beside it, on the right.
  const realsense = buildRealSense();
  realsense.position.set(0.138, 0.030, on(LEVEL.top) + 0.024);
  robot.add(realsense);
  robot.add(drum(0.004, 0.012, COLOURS.dark, 0.134, 0.030, on(LEVEL.top) + 0.006, 8));
  robot.add(box(0.030, 0.040, 0.003, COLOURS.dark, 0.134, 0.030, on(LEVEL.top) + 0.0015));
  const creative = buildCreative();
  creative.position.set(0.150, -0.085, on(LEVEL.top));
  creative.rotation.z = -0.28;
  robot.add(creative);

  // The two cameras' cables: back across the top plate, over its left edge
  // and down to the hub.
  const top = on(LEVEL.top) + 0.003, hubTop = on(LEVEL.p3) + 0.026;
  robot.add(wire([[0.124, 0.030, top + 0.018], [0.095, 0.050, top], [0.030, 0.120, top], [-0.010, 0.172, top - 0.004],
                  [-0.014, 0.176, top - 0.060], [0.000, 0.165, hubTop + 0.040], [0.030, 0.095, hubTop + 0.004], [0.040, 0.075, hubTop - 0.010]], 0.0025, 0x101114));
  robot.add(wire([[0.110, -0.078, top + 0.006], [0.070, -0.040, top], [0.020, 0.100, top], [-0.022, 0.172, top - 0.004],
                  [-0.027, 0.177, top - 0.065], [-0.010, 0.166, hubTop + 0.035], [0.022, 0.092, hubTop + 0.004], [0.036, 0.060, hubTop - 0.010]], 0.0025, 0x101114));

  // Parts that are not on the robot today. Hidden unless switched on. There
  // is no room between the lower shelves for the Jetson's case, so it is
  // shown on the top plate, behind the cameras.
  const jetson = buildJetsonCase();
  jetson.position.set(-0.060, 0.045, on(LEVEL.top));
  jetson.visible = false;
  robot.add(jetson);
  const arm = buildArm();
  arm.root.position.set(0.040, -0.030, on(LEVEL.top));
  arm.root.visible = false;
  robot.add(arm.root);

  // A light arrow on the top plate: "this way is forward".
  const arrow = new THREE.Mesh(new THREE.ConeGeometry(0.016, 0.045, 3),
                               material(COLOURS.accent, { emissive: COLOURS.accent, emissiveIntensity: 0.6 }));
  arrow.rotation.z = -Math.PI / 2;
  arrow.scale.z = 0.1;
  arrow.position.set(0.085, 0.105, on(LEVEL.top) + 0.0015);
  robot.add(arrow);

  // A soft shadow so the robot sits on the floor instead of floating.
  const shadow = new THREE.Mesh(
    new THREE.CircleGeometry(0.21, 40),
    new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.35, depthWrite: false }));
  shadow.position.z = 0.004;
  robot.add(shadow);

  // "Ghost" look for when the data is stale.
  const solids = new Set();
  robot.traverse((part) => {
    if (part.isMesh && part !== shadow) {
      for (const m of Array.isArray(part.material) ? part.material : [part.material]) solids.add(m);
    }
  });
  const setGhost = (ghost) => {
    for (const m of solids) {
      m.transparent = ghost;
      m.opacity = ghost ? 0.35 : 1.0;
      m.depthWrite = !ghost;
    }
  };

  return { root: robot, wheels, camera, arm, parts: { jetson, arm: arm.root }, setGhost };
}
