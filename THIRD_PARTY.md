# Third-party code

Code from other projects that is kept in this repository, with its licence. Licence texts are
next to the files. Only permissive licences are accepted (MIT, BSD, Apache-2.0, zlib, ISC, CC0,
public domain).

| Name | Version | Licence | Source | Use |
|---|---|---|---|---|
| three.js core (`groundstation/vendor/three.module.min.js`) | r170 | MIT (`groundstation/vendor/three.LICENSE`) | https://github.com/mrdoob/three.js | WebGL rendering of the ground station's 3D view |
| three.js addon Sky (`groundstation/vendor/three-addons/objects/Sky.js`) | r170 | MIT (`groundstation/vendor/three-addons/LICENSE`) | https://github.com/mrdoob/three.js/tree/r170/examples/jsm/objects | physically based (Preetham) sky |
| three.js addons EffectComposer, Pass, RenderPass, ShaderPass, MaskPass, OutputPass, GTAOPass, UnrealBloomPass (`groundstation/vendor/three-addons/postprocessing/`) | r170 | MIT (same) | https://github.com/mrdoob/three.js/tree/r170/examples/jsm/postprocessing | HIGH quality: ambient occlusion and bloom |
| three.js addon shaders Copy, Output, LuminosityHighPass, GTAO, PoissonDenoise (`groundstation/vendor/three-addons/shaders/`) | r170 | MIT (same) | https://github.com/mrdoob/three.js/tree/r170/examples/jsm/shaders | used by the post-processing passes |
| three.js addon SimplexNoise (`groundstation/vendor/three-addons/math/SimplexNoise.js`) | r170 | MIT (same) | https://github.com/mrdoob/three.js/tree/r170/examples/jsm/math | noise texture of GTAOPass |
| three.js addon GLTFExporter (`groundstation/vendor/three-addons/exporters/GLTFExporter.js`) | r170 | MIT (same) | https://github.com/mrdoob/three.js/tree/r170/examples/jsm/exporters | writes the helicopter model as glTF (`tools/export_heli_glb.py`) |

The addon files are unmodified except their `'three'` import, rewritten to the vendored
`three.module.min.js` with a relative path (no import map or bundler is used).
