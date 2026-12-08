const START = { lat: 40.11454, lon: 32.98361, heading: 33.4, ground: 980 };
const DEG2RAD = Math.PI / 180;

Cesium.Ion.defaultAccessToken = window.CESIUM_TOKEN;

const viewer = new Cesium.Viewer('globe', {
  terrain: Cesium.Terrain.fromWorldTerrain(),   // 3D mountains and valleys
  baseLayerPicker: false, geocoder: false, animation: false, timeline: false,
  homeButton: false, sceneModePicker: false, navigationHelpButton: false,
});

Cesium.createOsmBuildingsAsync()                // 3D buildings
  .then((buildings) => viewer.scene.primitives.add(buildings));

let state = newState();
const ground = state.ground || 0;
state = Object.assign(newState(), { h: ground, u: 0, w: 0, theta: 0 });

const ctl = { pitch: 0, roll: 0, yaw: 0, throttle: 0.0, brake: false };
const keys = {};
let chase = true;

const CG_HEIGHT = 2;
const CG_FORWARD = 0;

function position() {
  const lat = START.lat + (state.north / 6378137) / DEG2RAD;
  const lon = START.lon + (state.east / (6378137 * Math.cos(START.lat * DEG2RAD))) / DEG2RAD;
  return Cesium.Cartesian3.fromDegrees(lon, lat, state.h + CG_HEIGHT);
}
const MODEL_HEADING = -90        // Model Correction

const modelFix = Cesium.Quaternion.fromHeadingPitchRoll(
    Cesium.HeadingPitchRoll.fromDegrees(MODEL_HEADING, 0, 0));

function attitude() {
  return Cesium.Transforms.headingPitchRollQuaternion(
    position(),
    new Cesium.HeadingPitchRoll(state.psi - 90 * DEG2RAD, state.theta, state.phi));
}

function orientation() {
  return Cesium.Quaternion.multiply(attitude(), modelFix, new Cesium.Quaternion());
}

// Places the model's origin CG_HEIGHT "below" the centre, in the aircraft's own axes
function modelPosition() {
  const offset = Cesium.Matrix3.multiplyByVector(
    Cesium.Matrix3.fromQuaternion(attitude()),
    new Cesium.Cartesian3(CG_FORWARD, 0, CG_HEIGHT), new Cesium.Cartesian3());
  return Cesium.Cartesian3.subtract(position(), offset, new Cesium.Cartesian3());
}

// The 3D aircraft. The model's nose points east at heading 0, so subtract 90 degrees.
const plane = viewer.entities.add({
  position: new Cesium.CallbackPositionProperty(modelPosition, false),
  orientation: new Cesium.CallbackProperty(orientation, false),
  model: { uri: 'kaan.glb', minimumPixelSize: 80 },
});

addEventListener('keydown', (e) => {
  keys[e.code] = true;
  if (e.code.startsWith('Arrow')) e.preventDefault();
  if (e.code === 'KeyR') state = newState();
  if (e.code === 'KeyG') {     
    const ground = state.ground || 0;
    state = Object.assign(newState(), { h: ground, u: 0, w: 0, theta: 0 });
    ctl.throttle = 0; }
  if (e.code === 'KeyV' && !e.repeat) chase = !chase;
}, true);
addEventListener('keyup', (e) => { keys[e.code] = false; }, true);
addEventListener('blur', () => { for (const k in keys) keys[k] = false; });

function readKeys(dt) {
  const axis = (a, b) => (keys[a] ? 1 : 0) - (keys[b] ? 1 : 0);
  ctl.pitch = 0.5 * axis('ArrowDown', 'ArrowUp');
  ctl.roll = 0.3 * axis('ArrowRight', 'ArrowLeft');
  ctl.yaw = 0.5 * axis('KeyD', 'KeyA');
  ctl.brake = !!keys.KeyB;
  ctl.throttle = Math.max(0, Math.min(1, ctl.throttle + 0.5 * dt * axis('KeyW', 'KeyS')));
}

let last = performance.now();
function loop(now) {
  let frame = Math.min((now - last) / 1000, 0.1);
  last = now;
  const here = Cesium.Cartographic.fromCartesian(position());
  state.ground = viewer.scene.globe.getHeight(here) ?? state.ground ?? 0;
  if (!menu.running) frame = 0;   // frozen until Play
  readKeys(frame);
  for (; frame > 0; frame -= 0.005) step(state, ctl, Math.min(frame, 0.005));

  // Camera: behind the aircraft, or looking straight down like a map
  viewer.camera.lookAt(position(), chase
    ? new Cesium.HeadingPitchRange(state.psi, -15 * DEG2RAD, 50)
    : new Cesium.HeadingPitchRange(0, -90 * DEG2RAD, 3000));

  document.getElementById('hud').textContent =
    `Speed    ${(Math.hypot(state.u, state.w) * 1.944).toFixed(0)} kt\n` +
    `Altitude ${state.h.toFixed(0)} m\n` +
    `Heading  ${(state.psi / DEG2RAD).toFixed(0)} deg\n` +
    `Throttle ${(ctl.throttle * 100).toFixed(0)} %\n\n` +
    `Arrows: pitch/roll  A/D: rudder\nW/S: throttle  B: brake\nV: view  R: air  G: ground`;
  requestAnimationFrame(loop);
}
requestAnimationFrame(loop);