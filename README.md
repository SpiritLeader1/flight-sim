# 3D Web Flight Simulator

A browser flight simulator that flies **F-16 flight dynamics** with a **KAAN 3D model**,
shown on a 3D globe with [CesiumJS](https://cesium.com/platform/cesiumjs/). It starts on
runway 03R at Ankara Esenboğa Airport (LTAC).

> For learning and fun only. Not for flight training. The KAAN model is visual only: the
> flight behaviour is **not** KAAN's, and the simulator does not represent the performance
> of any operational aircraft.

## Features

- 6-DOF F-16 model with polynomial aerodynamics and an engine with afterburner
- Simple fly-by-wire controls
- Quaternion attitude integration
- 3D terrain, imagery and buildings from Cesium ion
- Chase view and top-down view
- Start screen with instructions, countdown and pause

## Controls

| Key | Action |
|---|---|
| ↓ / ↑ | Pull up / push down (pitch rate) |
| ← / → | Roll left / right (roll rate) |
| A / D | Rudder left / right (steering on the ground) |
| W / S | Throttle up / down (afterburner above 77%) |
| B | Brake |
| V | Change view |
| G | Restart on the runway |
| R | Restart in the air |
| P or Esc | Pause and open the menu |

A keyboard is required.

### Take-off

1. Press **Play** and wait for the 3-second countdown.
2. Press **G** to start on the runway, once the terrain has loaded.
3. Hold **W** to full throttle and keep straight with **A / D**.
4. At about **160 kt**, hold **↓**.

## Getting started

### 1. Get the code

```bash
git clone https://github.com/YOUR-USERNAME/flight-sim-3d.git
cd flight-sim-3d
```

### 2. Add your Cesium ion token

Create a token at [ion.cesium.com](https://ion.cesium.com/tokens) with only the
`assets:read` scope and access to:

- Cesium World Terrain
- Bing Maps Aerial
- Cesium OSM Buildings

Then create `config.js` in the project folder:

```js
window.CESIUM_TOKEN = 'your_token_here';
```

Do not commit this file. Keep `config.js` listed in `.gitignore`.

### 3. Run a local web server

```bash
python3 -m http.server 8000
```

Open <http://localhost:8000>. Opening `index.html` by double-clicking will not work.

## Project structure

| File | Purpose |
|---|---|
| `index.html` | Page layout, script loading and model credit |
| `config.js` | Your Cesium token (not in the repository) |
| `f16.js` | F-16 dynamics, flight controls and ground handling |
| `menu.js` | Start screen, instructions, countdown and pause |
| `main.js` | Cesium scene, aircraft model, keyboard and camera |
| `kaan.glb` | 3D aircraft model |

Scripts load in this order: Cesium, `config.js`, `f16.js`, `menu.js`, `main.js`.

## Flight model and references

| Part | Source |
|---|---|
| Aerodynamic coefficients | Morelli polynomial model, taken from [AeroBenchVVPython](https://github.com/stanleybak/AeroBenchVVPython) (commit `94d4464`) |
| Equations of motion, mass and inertia terms, engine | AeroBenchVVPython, which follows Stevens & Lewis |
| Flight control laws, actuator lag, ground handling | Simple additions for this project, with no published reference |

References:

1. S. Bak, AeroBenchVVPython, GPL-3.0.
2. E. A. Morelli, "Global nonlinear parametric modelling with application to F-16
   aerodynamics", American Control Conference, 1998.
3. B. L. Stevens and F. L. Lewis, *Aircraft Control and Simulation*, Wiley.
4. L. T. Nguyen et al.,
   [NASA Technical Paper 1538](https://ntrs.nasa.gov/citations/19800005879), 1979.

References 2 to 4 are the original works behind the source code. The coefficients were
taken from reference 1 and have not been checked against them.

**Differences from the source:** it is translated to JavaScript; its additional table
damping is not applied, because the Morelli polynomials already include damping; angle
of attack and sideslip are limited; attitude uses quaternions.

**Comparison:** over 500 random flight conditions, accelerations and engine power rate
matched the original Python with a relative difference below 1e-6, with the table damping
switched off in the original.

## Customising

- **Start position:** edit `START` in `main.js` (latitude, longitude, heading, ground height).
- **Aircraft model:** change `uri` in `main.js`. If the nose points the wrong way, change
  `MODEL_HEADING`.
- **Control feel:** edit `flightControls` in `f16.js`.

## Publishing with GitHub Pages

1. Add a repository secret named `CESIUM_TOKEN`
   (Settings → Secrets and variables → Actions).
2. Set Settings → Pages → Source to **GitHub Actions**.
3. Push to `main`. The workflow in `.github/workflows/deploy.yml` creates `config.js`
   and publishes the site.

The token is visible to website visitors. Restrict it in Cesium ion to your site's
address, for example `https://YOUR-USERNAME.github.io`.

## Known limitations

- No landing gear model, flaps, crash detection, wind or autopilot
- Aircraft collide with the ground only, not with buildings
- The aerodynamic model has no Mach effects, so high-speed behaviour is unreliable
- The chase camera may flip suddenly near vertical flight
- The 3D model's control surfaces do not move

## Credits

- Flight model: ported from AeroBenchVVPython by Stanley Bak
- Aircraft model:
  ["KAAN - Milli Muharip Uçak - KAAN 3D MODEL"](https://sketchfab.com/3d-models/kaan-milli-muharip-ucak-kaan-3d-model-43fd80d277bf40aea2cac1cc4d9de46e)
  by Özcan Özaltın, licensed under
  [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)
- 3D globe: [CesiumJS](https://github.com/CesiumGS/cesium)
- Terrain, imagery and buildings: Cesium ion and its data providers

## License

The source code is released under the **GNU General Public License v3.0** (see `LICENSE`),
as `f16.js` is derived from GPL-3.0 code. The 3D model, libraries and map data keep their
own licenses.
