// Elevation worker: downloads and decodes terrarium tiles off the main thread, so streaming
// terrain never stalls a frame. Message in: { id, url }. Message out: { id, ok, status, w, h,
// data (Float32Array, transferred) } or { id, ok: false, status, error }.

import { decodeTerrarium } from './terrarium.js';

self.onmessage = async (ev) => {
  const { id, url } = ev.data;
  try {
    const r = await fetch(url, { mode: 'cors', credentials: 'omit', referrerPolicy: 'no-referrer' });
    if (!r.ok) {
      self.postMessage({ id, ok: false, status: r.status, error: `HTTP ${r.status}` });
      return;
    }
    const t = await decodeTerrarium(await r.blob());
    self.postMessage({ id, ok: true, status: r.status, w: t.w, h: t.h, data: t.data }, [t.data.buffer]);
  } catch (err) {
    self.postMessage({ id, ok: false, status: 0, error: String((err && err.message) || err) });
  }
};
