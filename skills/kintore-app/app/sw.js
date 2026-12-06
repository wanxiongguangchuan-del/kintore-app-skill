// オフラインでも開けるようにする仕組み（Service Worker）
// 中身を直したら、下の VERSION の数字を1つ上げる（スマホに新しい版が届く）
const VERSION = 'kintore-v1';
const FILES = ['./', './index.html', './manifest.webmanifest', './icon-192.png', './icon-512.png', './apple-touch-icon.png',
  ...["./demo/incline-bp.jpg", "./demo/incline-db.jpg", "./demo/cable-fly.jpg", "./demo/decline-pushup.jpg", "./demo/bench.jpg", "./demo/smith-bench.jpg", "./demo/db-press.jpg", "./demo/db-fly.jpg", "./demo/pec-fly.jpg", "./demo/pushup.jpg", "./demo/dips.jpg", "./demo/cable-cross.jpg", "./demo/db-sp.jpg", "./demo/bb-sp.jpg", "./demo/front-raise.jpg", "./demo/pike-pushup.jpg", "./demo/side-raise.jpg", "./demo/cable-side.jpg", "./demo/incline-side.jpg", "./demo/rear-raise.jpg", "./demo/face-pull.jpg", "./demo/rear-fly.jpg", "./demo/bb-curl.jpg", "./demo/db-curl.jpg", "./demo/incline-curl.jpg", "./demo/pushdown.jpg", "./demo/cable-french.jpg", "./demo/lying-ext.jpg", "./demo/cable-oh.jpg", "./demo/cable-lean-oh.jpg", "./demo/oh-ext.jpg", "./demo/cg-bench.jpg", "./demo/bench-dips.jpg", "./demo/hammer.jpg", "./demo/wrist-curl.jpg", "./demo/cable-wrist.jpg", "./demo/reverse-curl.jpg", "./demo/pullup.jpg", "./demo/lat-pd.jpg", "./demo/sa-pd.jpg", "./demo/bb-row.jpg", "./demo/cable-row.jpg", "./demo/db-row.jpg", "./demo/cs-row.jpg", "./demo/shrug.jpg", "./demo/back-ext.jpg", "./demo/deadlift.jpg", "./demo/superman.jpg", "./demo/crunch.jpg", "./demo/cable-crunch.jpg", "./demo/ab-roller.jpg", "./demo/leg-raise.jpg", "./demo/hanging-lr.jpg", "./demo/russian.jpg", "./demo/side-plank.jpg", "./demo/squat.jpg", "./demo/leg-press.jpg", "./demo/leg-ext.jpg", "./demo/hack-squat.jpg", "./demo/goblet.jpg", "./demo/bulgarian.jpg", "./demo/rdl.jpg", "./demo/leg-curl.jpg", "./demo/hip-thrust.jpg", "./demo/glute-bridge.jpg", "./demo/calf.jpg", "./demo/calf-press.jpg", "./demo/toe-raise.jpg", "./demo/incline-bp.mp4", "./demo/incline-db.mp4", "./demo/cable-fly.mp4", "./demo/decline-pushup.mp4", "./demo/bench.mp4", "./demo/smith-bench.mp4", "./demo/db-press.mp4", "./demo/db-fly.mp4", "./demo/pec-fly.mp4", "./demo/pushup.mp4", "./demo/dips.mp4", "./demo/cable-cross.mp4", "./demo/db-sp.mp4", "./demo/bb-sp.mp4", "./demo/front-raise.mp4", "./demo/pike-pushup.mp4", "./demo/side-raise.mp4", "./demo/cable-side.mp4", "./demo/incline-side.mp4", "./demo/rear-raise.mp4", "./demo/face-pull.mp4", "./demo/rear-fly.mp4", "./demo/bb-curl.mp4", "./demo/db-curl.mp4", "./demo/incline-curl.mp4", "./demo/pushdown.mp4", "./demo/cable-french.mp4", "./demo/lying-ext.mp4", "./demo/cable-oh.mp4", "./demo/cable-lean-oh.mp4", "./demo/oh-ext.mp4", "./demo/cg-bench.mp4", "./demo/bench-dips.mp4", "./demo/hammer.mp4", "./demo/wrist-curl.mp4", "./demo/cable-wrist.mp4", "./demo/reverse-curl.mp4", "./demo/pullup.mp4", "./demo/lat-pd.mp4", "./demo/sa-pd.mp4", "./demo/bb-row.mp4", "./demo/cable-row.mp4", "./demo/db-row.mp4", "./demo/cs-row.mp4", "./demo/shrug.mp4", "./demo/back-ext.mp4", "./demo/deadlift.mp4", "./demo/superman.mp4", "./demo/crunch.mp4", "./demo/cable-crunch.mp4", "./demo/ab-roller.mp4", "./demo/leg-raise.mp4", "./demo/hanging-lr.mp4", "./demo/russian.mp4", "./demo/side-plank.mp4", "./demo/squat.mp4", "./demo/leg-press.mp4", "./demo/leg-ext.mp4", "./demo/hack-squat.mp4", "./demo/goblet.mp4", "./demo/bulgarian.mp4", "./demo/rdl.mp4", "./demo/leg-curl.mp4", "./demo/hip-thrust.mp4", "./demo/glute-bridge.mp4", "./demo/calf.mp4", "./demo/calf-press.mp4", "./demo/toe-raise.mp4"]];

self.addEventListener('install', (e) => {
  e.waitUntil(caches.open(VERSION).then((c) => c.addAll(FILES)).then(() => self.skipWaiting()));
});
self.addEventListener('activate', (e) => {
  e.waitUntil(caches.keys().then((ks) => Promise.all(ks.filter((k) => k !== VERSION).map((k) => caches.delete(k)))).then(() => self.clients.claim()));
});

// 動画は「何バイト目から何バイト目まで」と少しずつ読まれる（iPhone）。保存した動画から、その部分だけを返す
async function fromCacheWithRange(req) {
  const hit = await caches.match(req.url);
  if (!hit) return fetch(req);
  const range = req.headers.get('range');
  if (!range) return hit;
  const buf = await hit.arrayBuffer();
  const m = /bytes=(\d*)-(\d*)/.exec(range) || [];
  const size = buf.byteLength;
  let start = m[1] ? parseInt(m[1], 10) : 0;
  let end = m[2] ? parseInt(m[2], 10) : size - 1;
  if (!m[1] && m[2]) { start = size - parseInt(m[2], 10); end = size - 1; }
  end = Math.min(end, size - 1);
  return new Response(buf.slice(start, end + 1), {
    status: 206,
    headers: { 'Content-Type': 'video/mp4', 'Content-Range': `bytes ${start}-${end}/${size}`, 'Content-Length': String(end - start + 1), 'Accept-Ranges': 'bytes' },
  });
}

self.addEventListener('fetch', (e) => {
  if (e.request.method !== 'GET' || !e.request.url.startsWith(self.location.origin)) return;
  // ページ本体はネットを先に見る（新しい版がすぐ届く）。つながらなければ保存したものを出す
  if (e.request.mode === 'navigate') {
    e.respondWith(fetch(e.request).then((r) => { const copy = r.clone(); caches.open(VERSION).then((c) => c.put('./index.html', copy)); return r; }).catch(() => caches.match('./index.html')));
    return;
  }
  if (new URL(e.request.url).pathname.endsWith('.mp4')) {
    e.respondWith(fromCacheWithRange(e.request));
    return;
  }
  e.respondWith(caches.match(e.request).then((r) => r || fetch(e.request)));
});
