# Third-party materials

| Files | Origin and modifications | License |
| --- | --- | --- |
| `vendor/three.core.min.js`, `vendor/three.module.min.js` | Three.js r172, bundled minified distribution with its original file headers | [MIT](vendor/THREE-LICENSE.txt) |
| `vendor/panda.json` | Franka Emika Panda geometry from the MuJoCo Menagerie model. Mesh data and transforms were converted to a packed JSON representation. | [Apache License 2.0](vendor/PANDA-LICENSE.txt) |
| `vendor/pose.json` | Project pose templates calculated using the Panda model. Distributed alongside the model attribution. | [Model license](vendor/PANDA-LICENSE.txt) |

The [assembled Panda mesh](exports/robot/panda.glb) is an adaptation of the same MuJoCo Menagerie Panda geometry under the [Apache License 2.0](vendor/PANDA-LICENSE.txt). We applied the saved arm pose, converted the mesh and assigned display materials. The Panda also appears in rendered workcell previews. Keep the notices and license with redistributions. The other GLBs use the project’s procedural geometry.

The simulation code was developed independently. It includes original procedural geometry, fitted numerical parameters and derived controller trajectories. Reference videos and their soundtracks are excluded. The video checksum file identifies the separately delivered renders.

The browser, operating system fonts, Python and JavaScript packages, PhysX SDK, CUDA toolkit, MuJoCo and FFmpeg are external dependencies. Install them separately. Their own licenses apply. The project license does not grant rights to any third-party work or trademark.
