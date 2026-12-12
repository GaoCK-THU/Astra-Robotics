# Static workpieces and manipulation fixtures

These 16 self-contained GLB files capture the nine scenes in [case 01](../../cases/01_manipulation/README.md). Open them in a glTF 2.0 viewer or import them into a 3D editor. Positions use metres in the original Y-up scene coordinates. The number at the end of each filename is the zero-based frame in the 30 fps manipulation video.

## Individual objects

- [Closed travel bag](bag_only_510.glb) includes both panels, handles, liners, hardware and a fully engaged zipper. Select the named tooth groups to inspect the mechanism.
- [Vial](vial_only_195.glb) shows the capped payload at its dock position with the surrounding equipment removed.
- [Recapped PET bottle](bottle_only_1370.glb) includes the molded wall, red band and cap. The band and wall share an indexed mesh with two material groups.

These objects retain their scene transforms so they can be aligned with the [trajectory data](../01_manipulation/README.md). To place one at a new origin, move its top-level group.

## Scene snapshots

| Scene | Files | Geometry |
| --- | --- | --- |
| Travel bag | [Open](travel_bag_235.glb) · [Closing](zipper_418.glb) | Vial transfer and slider return. The two frames have 0 and 23 of 51 sites engaged. |
| Bottle | [Squeeze](bottle_612.glb) · [Pour](pour_976.glb) | Loaded wall, grippers, cap and receiving glass. The pour shows the tilt with the cap removed. |
| Gantry | [Service loop](gantry_1518.glb) | Frame, carriages, collars and hanging cable |
| Routing | [Cable and guides](routing_1825.glb) | Swept cable following 65 nodes and three guides |
| Cloth | [A](cloth_a_1980.glb) · [B](cloth_b_1980.glb) | The two drapes use different gripper paths over the same mold. |
| O-ring | [Section view](ring_2120.glb) | Ring, spindle and sectioned pusher sleeve |
| Hose | [A](hose_a_2322.glb) · [B](hose_b_2322.glb) | Sectioned hose and barbed connector with two grip spacings |
| Connector | [Latch closing](connector_2436.glb) | Socket, flat cable, tools and partly rotated latch |
| Zip-seal bag | [Interlock](zip_seal_2675.glb) | Nut, two sheets and three opposing rib profiles with 12 of 23 sites engaged |

A and B match the left and right video views. The meshes retain the workpieces and nearby tools. The four assembly workcells omit the robot links and outer platform. Each GLB captures one pose. It contains no animation, physics constraints or collision model. The cutaways and sheet surfaces are intended for visualization.

The exporter preserves the source geometry and uses simple double-sided metallic and roughness materials. It approximates transparent surfaces and leaves out canvas lettering, procedural textures, shader effects, shadows, overlays and fluid meshes. For liquid data see the [fluid replay](../fluids/). Lighting and transparency sorting depend on the viewer.

## Rebuild and check

Run these commands at the project root with Python 3, NumPy, Node.js and the project's esbuild dependency installed. Use a new output folder. Set `PYTHON` or `ESBUILD` to override the executables.

```sh
python3 exports/workcell_meshes/verify.py
node exports/workcell_meshes/export.cjs rebuilt-workcells
python3 exports/workcell_meshes/verify.py rebuilt-workcells
```

The exporter evaluates the scene constructors from `soft/geometry.js` and `assembly/scene.js` in a temporary Node bundle. It reads the saved states and uses [samples.py](samples.py) to select workpiece positions and gripper targets from the numeric exports. It needs no browser, GPU or physics rerun. The checker reads both GLB chunks and validates scene graphs, geometry bounds, normals, triangle indices, selected components and the cloth vertices against the recorded poses. The original procedural geometry and exporter are covered by the [project license](../../LICENSE). See [dependency notices](../../THIRD_PARTY.md) for the libraries used during export.
