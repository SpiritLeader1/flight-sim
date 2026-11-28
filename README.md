# 3D Web Flight Simulator

A browser flight simulator with 6-degrees-of-freedom flight dynamics, shown in 3D with
[CesiumJS](https://cesium.com/platform/cesiumjs/). It starts on runway 03R at Ankara
Esenboğa Airport (LTAC).

> For learning and fun only. Not for flight training. The flight model uses approximate
> Cessna 172 data, whatever aircraft model is displayed.

## Features

- 6-DOF rigid-body flight physics with a simplified stall
- 3D aircraft model on the globe
- 3D terrain and buildings from Cesium ion
- Chase view and top-down view
- Speed, altitude, heading and throttle display

## Controls

| Key | Action |
|---|---|
| ↓ / ↑ | Nose up / nose down |
| ← / → | Roll left / right |
| A / D | Rudder left / right (steering on the ground) |
| W / S | Throttle up / down |
| B | Brake |
| V | Change view |
| G | Restart on the runway |
| R | Restart in the air |

**Take-off:** wait for the terrain to load, apply full throttle with W, and gently hold ↓
at about 60 kt.

A keyboard is required.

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
| `physics.js` | Equations of motion, aircraft data and ground handling |
| `main.js` | Cesium scene, aircraft model, controls and camera |
| `config.js` | Your Cesium token (not in the repository) |
| `kaan.glb` | 3D aircraft model |

## Customising

- **Start position:** edit `START` in `main.js` (latitude, longitude, heading, ground height).
- **Aircraft model:** change `uri` in `main.js`. If the nose points the wrong way, change
  `MODEL_HEADING`.
- **Flight behaviour:** edit the aircraft data and coefficients in `physics.js`.

## Publishing with GitHub Pages

1. Add a repository secret named `CESIUM_TOKEN`
   (Settings → Secrets and variables → Actions).
2. Set Settings → Pages → Source to **GitHub Actions**.
3. Push to `main`. The workflow in `.github/workflows/deploy.yml` creates `config.js`
   and publishes the site.

The token is visible to website visitors. Restrict it in Cesium ion to your site's
address, for example `https://YOUR-USERNAME.github.io`.

## Known limitations

- Aircraft collide with the ground only, not with buildings
- Simplified landing gear and no crash detection
- No wind and no autopilot
- Very steep pitch angles (near 90°) are not supported

## Credits

- Aircraft model:
  ["KAAN - Milli Muharip Uçak - KAAN 3D MODEL"](https://sketchfab.com/3d-models/kaan-milli-muharip-ucak-kaan-3d-model-43fd80d277bf40aea2cac1cc4d9de46e)
  by Özcan Özaltın, licensed under
  [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
- 3D globe: [CesiumJS](https://github.com/CesiumGS/cesium)
- Terrain, imagery and buildings: Cesium ion and its data providers

## License

The source code is released under the license in the `LICENSE` file. Third-party models
and map data keep their own licenses.
