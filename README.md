# MOTORVOLT: GEAR SHIFT

A 3D kart racer for the Nintendo 3DS, built with devkitPro (libctru + citro3d).

## Tracks
- **Grand Oval** — the original classic circuit.
- **Timber Heights** — an elevated figure-eight with a wooden overpass, stilts, forest scenery, and mushrooms.

A track-selection menu appears before the race. Use LEFT/RIGHT to choose a track and A to start. A looping cinematic course introduction plays before the start sequence; press A to continue. The camera reveals the kart from the front, swings behind it, then shows a 3-2-1-GO countdown. After the finish, the camera orbits the kart.

## Controls
- Circle Pad: steer
- A: gas (press during the countdown “2” for a launch boost), B: brake
- R: drift (hold while turning, release for a boost)
- L: hop
- Y: toggle front-facing kart camera
- SELECT: restart the current race, START: quit

## Build locally
Install devkitPro with the `3ds-dev` package, then run `make`.

## Build on GitHub
Every push runs the workflow in `.github/workflows/build.yml`. Open the Actions tab, pick the latest run, and download the `kart3d` artifact.

## Play
Open `kart3d.3dsx` in the Azahar emulator, or copy it to `/3ds/` on a 3DS with homebrew.
