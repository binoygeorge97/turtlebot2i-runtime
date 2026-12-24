// robot_model.js
//
// A 3D model of the TurtleBot 2i built from simple shapes, using the robot's
// real main dimensions (Kobuki base 354 mm across, wheels 70 mm, 230 mm
// apart, and so on). It is a likeness, not CAD: good enough to see where the
// robot is, which way it faces and where its camera looks.
//
// Coordinates are the robot's own: x forward, y left, z up, in metres, with
// the origin on the floor between the wheels.
//
// The parts that move are returned by name so the viewer can animate them:
//   wheels.left / wheels.right   spin about their axle
//   camera                        sits at the lens height the watcher measured
//   arm.setJoints([...])          ready for live joint angles (arm phase)

import * as THREE from 'three';

const COLOURS = {
  body: 0x2c323b,
  bumper: 0x191c21,
  plate: 0x3a424e,
  metal: 0xb9c0c8,
  rubber: 0x0c0d0f,
  hub: 0x9aa3ad,
  servo: 0x1a1c20,
  bracket: 0xd7dbe0,
  nuc: 0x3a4250,
  lens: 0x0a0a0c,
  accent: 0x58a6ff,
};

function material(colour, extra = {}) {
  return new THREE.MeshStandardMaterial({ color: colour, roughness: 0.65, metalness: 0.1, ...extra });
}

// A box whose position is given by its centre.
function box(sizeX, sizeY, sizeZ, colour, x = 0, y = 0, z = 0) {
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(sizeX, sizeY, sizeZ), material(colour));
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

function buildWheel() {
  const wheel = new THREE.Group();
  const tyre = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.022, 32), material(COLOURS.rubber));
  wheel.add(tyre);   // the cylinder's own axis (y) is the axle, which is what we want
  const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 0.024, 24), material(COLOURS.hub));
  wheel.add(hub);
  // Spokes, so that you can see it turning.
  for (let k = 0; k < 3; k++) {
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
  // Casters front and back.
  for (const x of [0.115, -0.135]) {
    const caster = new THREE.Mesh(new THREE.SphereGeometry(0.012, 16, 12), material(COLOURS.metal));
    caster.position.set(x, 0, 0.012);
    base.add(caster);
  }
  // A light arrow on top: "this way is forward".
  const arrow = new THREE.Mesh(new THREE.ConeGeometry(0.022, 0.06, 3), material(COLOURS.accent, { emissive: COLOURS.accent, emissiveIntensity: 0.5 }));
  arrow.rotation.z = -Math.PI / 2;
  arrow.scale.z = 0.15;
  arrow.position.set(0.125, 0, 0.1125);
  base.add(arrow);
  return base;
}

// The 2i's decks: flat plates held apart by metal posts.
function buildDecks() {
  const decks = new THREE.Group();
  const heights = [0.150, 0.262, 0.386];
  const plateShape = new THREE.Shape();
  const r = 0.158, cut = 0.108;   // an octagon-like plate
  const corners = [[r, cut], [cut, r], [-cut, r], [-r, cut], [-r, -cut], [-cut, -r], [cut, -r], [r, -cut]];
  corners.forEach(([x, y], i) => (i === 0 ? plateShape.moveTo(x, y) : plateShape.lineTo(x, y)));
  plateShape.closePath();
  const plateGeometry = new THREE.ExtrudeGeometry(plateShape, { depth: 0.005, bevelEnabled: false });
  for (const z of heights) {
    const plate = new THREE.Mesh(plateGeometry, material(COLOURS.plate));
    plate.position.z = z;
    decks.add(plate);
  }
  // Posts between the base and each deck.
  const levels = [0.111, ...heights];
  const posts = [[0.118, 0.095], [0.118, -0.095], [-0.118, 0.095], [-0.118, -0.095], [0, 0.148], [0, -0.148]];
  for (let k = 0; k + 1 < levels.length; k++) {
    const bottom = levels[k] + (k === 0 ? 0 : 0.005);
    const length = levels[k + 1] - bottom;
    for (const [x, y] of posts) {
      decks.add(drum(0.005, length, COLOURS.metal, x, y, bottom + length / 2, 10));
    }
  }
  // The NUC on the first deck.
  decks.add(box(0.115, 0.111, 0.036, COLOURS.nuc, -0.045, 0, heights[0] + 0.005 + 0.018));
  decks.add(box(0.004, 0.08, 0.012, COLOURS.accent, 0.0135, 0, heights[0] + 0.005 + 0.018));
  return decks;
}

// The Orbbec Astra: a wide flat bar with three lenses.
function buildCamera() {
  const camera = new THREE.Group();
  camera.add(box(0.040, 0.165, 0.030, COLOURS.bumper));
  for (const y of [-0.05, -0.012, 0.038]) {
    const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, 0.004, 20), material(COLOURS.lens, { roughness: 0.2, metalness: 0.6 }));
    lens.rotation.z = Math.PI / 2;
    lens.position.set(0.021, y, 0);
    camera.add(lens);
  }
  camera.add(box(0.03, 0.05, 0.012, COLOURS.plate, -0.005, 0, -0.021));   // its foot
  return camera;
}

// The Pincher arm as a chain of joints, each a Group that turns about one
// axis, so that live joint angles can pose it later.
function buildArm() {
  const root = new THREE.Group();
  const servo = () => box(0.040, 0.032, 0.050, COLOURS.servo);
  const link = (length) => box(0.024, 0.036, length, COLOURS.bracket, 0, 0, length / 2);

  root.add(box(0.07, 0.07, 0.008, COLOURS.plate, 0, 0, 0.004));
  const turntable = new THREE.Group();         // joint 1: turns about z
  turntable.position.z = 0.008;
  turntable.add(box(0.050, 0.040, 0.040, COLOURS.servo, 0, 0, 0.020));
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
  hand.add(box(0.030, 0.060, 0.020, COLOURS.servo, 0, 0, 0.010));
  const fingers = [box(0.012, 0.006, 0.045, COLOURS.bracket, 0, 0.018, 0.042), box(0.012, 0.006, 0.045, COLOURS.bracket, 0, -0.018, 0.042)];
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
  setJoints([0, -0.95, 2.25, 0.35]);   // folded, resting over the deck
  return { root, setJoints };
}

export function buildRobot() {
  const robot = new THREE.Group();
  robot.add(buildBase());
  robot.add(buildDecks());

  const wheels = { left: buildWheel(), right: buildWheel() };
  wheels.left.position.set(0, 0.115, 0.035);
  wheels.right.position.set(0, -0.115, 0.035);
  robot.add(wheels.left, wheels.right);

  const camera = buildCamera();
  camera.position.set(0.10, 0, 0.30);
  robot.add(camera);

  // The second camera (SR300) on a short mast at the back, looking down at the arm.
  robot.add(drum(0.006, 0.16, COLOURS.metal, -0.125, 0, 0.391 + 0.08, 10));
  const sr300 = box(0.022, 0.11, 0.014, COLOURS.bumper, -0.115, 0, 0.391 + 0.165);
  sr300.rotation.y = 0.6;
  robot.add(sr300);

  const arm = buildArm();
  arm.root.position.set(0.085, 0, 0.391);
  robot.add(arm.root);

  // A soft shadow so the robot sits on the floor instead of floating.
  const shadow = new THREE.Mesh(
    new THREE.CircleGeometry(0.21, 40),
    new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.35, depthWrite: false }));
  shadow.position.z = 0.004;
  robot.add(shadow);

  // "Ghost" look for when the data is stale.
  const solids = [];
  robot.traverse((part) => {
    if (part.isMesh && part !== shadow) solids.push(part.material);
  });
  const setGhost = (ghost) => {
    for (const m of solids) {
      m.transparent = ghost;
      m.opacity = ghost ? 0.35 : 1.0;
      m.depthWrite = !ghost;
    }
  };

  return { root: robot, wheels, camera, arm, setGhost };
}
