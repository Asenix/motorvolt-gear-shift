# MOTORVOLT: GEAR SHIFT

A 3D kart racer for the Nintendo 3DS, built with devkitPro (libctru + citro3d).

## Controls
- Circle Pad: steer
- A: gas, B: brake
- R: drift (hold while turning, release for a boost)
- L: hop
- Y: respawn on the track
- SELECT: restart, START: quit

## Build locally
Install devkitPro with the `3ds-dev` package, then run `make`.

## Build on GitHub
Every push runs the workflow in `.github/workflows/build.yml`.
Open the Actions tab, pick the latest run, and download the `kart3d` artifact.

## Play
Open `kart3d.3dsx` in the Azahar emulator, or copy it to `/3ds/` on a 3DS with homebrew.
