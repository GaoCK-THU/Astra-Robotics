# Percussion model and animation

Open [percussion.glb](percussion.glb) in a glTF 2.0 viewer and play **Performance**. The file includes the seated robot, two sticks, pedal, beater, stands, five drum shells and four cymbal stations. All geometry, materials and animation are embedded. Use a lit environment for the metal surfaces.

The model uses metres, Y up and +Z forward. The player's left side is +X. The rigid parts use separate transform tracks, with 1,680 poses at 60 Hz and the final pose held through 28 seconds. To add sound, start [room.wav](../02_percussion/room.wav) at zero. [Frame and contact data](../02_percussion/README.md) use the same clock.

The drumheads and cymbals use their resting shapes. Standard metallic and roughness values approximate the custom cymbal shader. The stage, cameras, lighting, vibration displays and audio are omitted. The GLB is a visual asset. Use the [simulation code](../../cases/02_percussion/README.md) for dynamics.

## Rebuild

From this directory, use Node.js 22.7 or later and Python 3 with NumPy. Set `PYTHON` to select another interpreter. No network access or solver run is needed.

```sh
node export.mjs rebuilt.glb
```

The exporter uses the project's scene and surface code, bundled Three.js and `frame_qpos` from [trajectory.npz](../02_percussion/trajectory.npz). It adapts the scene in memory and writes only the GLB. Omitting the output path replaces `percussion.glb`.
