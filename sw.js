const OFFLINE = {"build":"3cf390525cd7fb39","files":["./","index.html","manifest.webmanifest","layout.css","runtime.css","player.js","worklet.js","engine.wasm","project.json","issues.json","library.json","assets/asset_mxf5ip74_c4222310.png","assets/asset_mxf5y2cq_8deedb11.png","assets/asset_mxt5iqo3_9a2f3252.png","assets/asset_mxt5knip_11366a45.png","assets/asset_mxt61kh8_9ec51452.png","assets/asset_mxt62oqo_50a6a323.png","assets/asset_mxt6856l_596c210c.png","assets/JetBrainsMono-Regular.woff2","assets/JetBrainsMono-SemiBold.woff2","block-info.md"]};
/**
 * The offline app's service worker (offline-app.js). The synth export (src/packs/synth.js) writes this file as `sw.js`
 * beside the page, after one line that names its build and the files the page loads:
 *
 *   const OFFLINE = { build: "<id>", files: ["./", "index.html", "player.js", …] };
 *
 * It keeps those files in one cache per build of this synth (its scope: two synths on one host keep apart). Install
 * fetches them all past the browser's HTTP cache and takes over at once; activate drops this synth's older builds.
 * A request for one of them is answered from the cache, anything else (version.json, which the update notice must
 * read from the host) goes to the network. A new export is a new `sw.js`, which the browser finds on its own.
 */
/* global OFFLINE */
const SCOPE = self.registration.scope;
const PREFIX = `lemnos ${SCOPE} `, CACHE = `${PREFIX}${OFFLINE.build}`;
const KEPT = new Set(OFFLINE.files.map((path) => new URL(path, SCOPE).href));

self.addEventListener("install", (event) => {
  event.waitUntil(caches.open(CACHE).then((cache) => cache.addAll(OFFLINE.files.map((path) => new Request(new URL(path, SCOPE), { cache: "reload" })))).then(() => self.skipWaiting()));
});

self.addEventListener("activate", (event) => {
  event.waitUntil(caches.keys().then((names) => Promise.all(names.filter((name) => name.startsWith(PREFIX) && name !== CACHE).map((name) => caches.delete(name)))).then(() => self.clients.claim()));
});

self.addEventListener("fetch", (event) => {
  if (event.request.method !== "GET") return;
  const url = new URL(event.request.url);
  url.search = ""; url.hash = "";
  if (!KEPT.has(url.href)) return;
  event.respondWith(caches.open(CACHE).then((cache) => cache.match(url.href)).then((hit) => hit || fetch(event.request)));
});
