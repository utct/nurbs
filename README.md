# NURBS Haptics

An interactive tool to sculpt and manipulate NURBS surfaces with haptic feedback using a Novint Haptic Falcon.

![NURBS surface being sculpted with the Falcon](screen.png)

## Requirements

- Mac
- Novint Falcon (optional but highly recommended)
- [PlugData](https://plugdata.org) for sound (optional)

CHAI3D is included as a git submodule (`chai3d/`).

## Build

```bash
# Build CHAI3D 
cmake -S chai3d -B chai3d/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build chai3d/build --target chai3d glfw -j 8

# Build the app
cmake -B build -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build build -j 8
```

Build in Release; Debug is too slow for smooth haptics.

## Run

```bash
./build/nurbs-haptics            
./build/nurbs-haptics --mouse    # mouse only 
./build/nurbs-haptics --press    # start in press (clay) mode
```

For sound, open `sound/instrument.pd` in PlugData (listens on UDP port 9000).

## Controls

| | Falcon | Mouse |
|---|---|---|
| Move | Move the grip | Move the mouse |
| Height | Move the grip | Scroll or ↑ / ↓ |
| Dig | Centre button | Left click |
| Raise | Side buttons | Right click |
| Grab and drag | Grab button (DHD button 2) | Shift + left click, or middle click |

| Key | Action |
|---|---|
| M | Toggle press mode |
| R | Reset the surface |
| H | Reset the mouse height |
| Q or Esc | Quit |


## Credits

Utku Cerit, University of Calgary.

- Piegl, L. and Tiller, W. *The NURBS Book*. Springer, 1997.
- Conti, F. et al. *The CHAI Libraries*. Eurohaptics 2003.
- Force Dimension SDK (DHD) for the Falcon.
