// Export the procedural helicopter (heli_model.js + cockpit.js, the same code as the 3D view) as
// binary glTF. The model is exported in its rest pose: every joint at zero, the pivot of each
// articulated part at its hinge (docs/design/heli-model.md lists the nodes, axes and signs).
// Renderer-only parts (motion-blur discs, light glows, the dynamic beacon light) are left out.
//
// Result in window.__heliExport = { state: 'loading' | 'done' | 'error', glb (base64), bytes,
// nodes: [{ name, parent, pos }], error }. tools/export_heli_glb.py reads it over the DevTools
// protocol; opened by hand in a browser the page also offers the file for download.

import * as THREE from '../vendor/three.module.min.js';
import { GLTFExporter } from '../vendor/three-addons/exporters/GLTFExporter.js';
import { HeliModel } from '../js/heli_model.js';
import { Cockpit } from '../js/cockpit.js';
import { Store } from '../js/store.js';
import { EXPORT } from '../js/visual_config.js';

const out = { state: 'loading', glb: '', bytes: 0, nodes: [], error: '' };
window.__heliExport = out;
const statusEl = document.getElementById('status');

function fail(err) {
  out.state = 'error';
  out.error = String((err && err.stack) || err);
  statusEl.textContent = `export failed: ${out.error}`;
  statusEl.className = 'error';
}

function toBase64(buf) {
  const bytes = new Uint8Array(buf);
  const CHUNK = 0x8000; // String.fromCharCode argument limit
  let s = '';
  for (let i = 0; i < bytes.length; i += CHUNK) s += String.fromCharCode.apply(null, bytes.subarray(i, i + CHUNK));
  return btoa(s);
}

async function run() {
  const heli = new HeliModel({ physicalPaint: EXPORT.PHYSICAL_PAINT, anisotropy: 1 });
  const cockpit = new Cockpit(heli, new Store());
  cockpit._drawScreens(performance.now()); // displays as drawn with no data

  const root = new THREE.Group();
  root.name = EXPORT.ROOT;
  root.rotation.y = Math.PI; // model nose is -z; a glTF asset faces +Z
  root.add(heli.root);
  root.updateMatrixWorld(true);
  const restore = heli.hideForExport();

  root.traverse((o) => {
    if (!o.name || !o.visible || o === root) return;
    const p = o.position;
    out.nodes.push({ name: o.name, parent: o.parent ? o.parent.name : '', pos: [p.x, p.y, p.z].map((v) => Math.round(v * 1000) / 1000) });
  });
  const glb = await new GLTFExporter().parseAsync(root, {
    binary: true, onlyVisible: true, maxTextureSize: EXPORT.MAX_TEXTURE_PX,
  });
  restore();
  out.glb = toBase64(glb);
  out.bytes = glb.byteLength;
  out.state = 'done';
  statusEl.textContent = `done: ${glb.byteLength} bytes, ${out.nodes.length} named nodes`;
  document.getElementById('nodes').textContent = out.nodes.map((n) => `${n.name}  <  ${n.parent}  ${n.pos.join(' ')}`).join('\n');
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([glb], { type: 'model/gltf-binary' }));
  a.download = 'azos_heli.glb';
  a.textContent = 'download azos_heli.glb';
  statusEl.after(a);
}

window.addEventListener('error', (e) => fail(e.error || e.message));
window.addEventListener('unhandledrejection', (e) => fail(e.reason));
run().catch(fail);
