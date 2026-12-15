// Offline test of the map's data reader (index.html, window.potreeFetchRange).
//
// The repository is served at its GitHub Pages address by request interception,
// and Hugging Face (resolve -> 302 -> CDN) is simulated from the same parts, so
// nothing leaves this machine and no Hugging Face allowance is used.
//
//   npm install            (puppeteer-core; uses your installed Chrome)
//   MODE=normal node sources_test.mjs
//
// MODE: normal     GitHub serves everything; expect zero Hugging Face requests
//       sitedown   GitHub fails every octree part; expect the CDN to take over
//       expiry     as sitedown, and CDN links expire after 400 reads
//       ratelimit  as sitedown, and the first link request gets a 429
//       flaky      8% of GitHub reads fail at random; expect retries, no holes
// Env: CHROME (default /usr/bin/google-chrome), ORIGIN, BASEP, WALK (seconds).
import puppeteer from 'puppeteer-core';
import fs from 'node:fs'; import path from 'node:path'; import crypto from 'node:crypto';
import { fileURLToPath } from 'node:url';

const MODE = process.env.MODE || 'normal', WALK = +(process.env.WALK || 30);
const SITE = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const ORIGIN = process.env.ORIGIN || 'https://asas-labs.github.io';
const BASEP = process.env.BASEP || '/Hudson-River-Mapping/';
const PCDIR = path.join(SITE, 'pointclouds/run2_clean3');
const HFP = '/datasets/ASASLab/hudson-esplanade-pointcloud/resolve/main/run2_clean3/';
const CDN = 'https://us.aws.cdn.hf.co';
const TYPES = {'.html':'text/html','.js':'text/javascript','.css':'text/css','.json':'application/json',
  '.png':'image/png','.svg':'image/svg+xml','.gif':'image/gif','.woff2':'font/woff2'};
const CORS = {'access-control-allow-origin':ORIGIN,'access-control-expose-headers':'Content-Range,Accept-Ranges,RateLimit','accept-ranges':'bytes'};
const CDNCORS = {'access-control-allow-origin':'*','access-control-expose-headers':'*'};   // as the real CDN answers

// The whole octree as Hugging Face holds it, read virtually from the parts.
const parts = JSON.parse(fs.readFileSync(path.join(PCDIR, 'parts.json')));
function readOctree(a, z){
  const out = Buffer.alloc(z - a + 1), C = parts.octree.chunk; let o = 0;
  for (let i = Math.floor(a / C); i < parts.octree.files.length && i * C <= z; i++){
    const lo = Math.max(a, i * C) - i * C, hi = Math.min(z, i * C + C - 1) - i * C;
    const fd = fs.openSync(path.join(PCDIR, parts.octree.files[i]), 'r');
    fs.readSync(fd, out, o, hi - lo + 1, lo); fs.closeSync(fd); o += hi - lo + 1;
  }
  return out;
}
const HIER = fs.readFileSync(path.join(PCDIR, 'hierarchy.bin'));
function hfBytes(f, a, z){ return f.startsWith('octree') ? readOctree(a, z) : HIER.subarray(a, z + 1); }
function hfSize(f){ return f.startsWith('octree') ? parts.octree.size : HIER.length; }
function reply(r, bytesFn, size, cors){
  const m = (r.headers()['range'] || '').match(/bytes=(\d+)-(\d*)/);
  const a = m ? +m[1] : 0, z = m && m[2] ? Math.min(+m[2], size - 1) : size - 1;
  return r.respond({ status: m ? 206 : 200, headers: { ...cors, ...(m ? {'content-range': `bytes ${a}-${z}/${size}`} : {}) },
                     contentType: 'application/octet-stream', body: bytesFn(a, z) });
}

const n = { site: 0, siteFail: 0, resolve: 0, cdn: 0, cdn403: 0, r429: 0 };
let link = 0, first429 = true; const uses = new Map();
const b = await puppeteer.launch({ executablePath: process.env.CHROME || '/usr/bin/google-chrome', headless: 'new',
  args: ['--use-angle=vulkan','--enable-features=Vulkan','--ignore-gpu-blocklist','--no-sandbox'], defaultViewport: {width:1280,height:800} });
const p = await b.newPage(); const errs = [];
await p.setRequestInterception(true);
p.on('request', r => {
  const u = new URL(r.url());
  if (r.method() === 'OPTIONS') return r.respond({ status: 204, headers: { ...(u.origin === CDN ? CDNCORS : CORS),
    'access-control-allow-headers': '*', 'access-control-allow-methods': '*' } });
  if (u.host === 'huggingface.co' && u.pathname.startsWith(HFP)){
    const f = u.pathname.slice(HFP.length);
    if (f === 'metadata.json') return r.respond({ status: 200, headers: CORS, contentType: 'application/json', body: fs.readFileSync(path.join(PCDIR, f)) });
    n.resolve++;
    if (MODE === 'ratelimit' && first429){ first429 = false; n.r429++;
      return r.respond({ status: 429, headers: { ...CORS, ratelimit: '"resolvers";r=0;t=5' }, body: 'rate limited' }); }
    const exp = Math.floor(Date.now() / 1000) + 3600;
    return r.respond({ status: 302, headers: { ...CORS, location: `${CDN}/xet-bridge-us/sim/${f}?link=${++link}&Expires=${exp}&Signature=x` } });
  }
  if (u.origin === CDN){
    n.cdn++; const f = u.pathname.split('/').pop(), id = u.searchParams.get('link');
    uses.set(id, (uses.get(id) || 0) + 1);
    if (MODE === 'expiry' && uses.get(id) > 400){ n.cdn403++; return r.respond({ status: 403, headers: CDNCORS, body: 'expired' }); }
    return reply(r, (a, z) => hfBytes(f, a, z), hfSize(f), CDNCORS);
  }
  if (u.origin !== ORIGIN) return r.respond({ status: 599, body: 'offline test' });
  let rel = decodeURIComponent(u.pathname);
  if (!rel.startsWith(BASEP)) return r.respond({ status: 404, body: '404' });
  rel = rel.slice(BASEP.length) || 'index.html';
  const file = path.join(SITE, rel);
  if (!file.startsWith(SITE) || !fs.existsSync(file) || fs.statSync(file).isDirectory())
    return r.respond({ status: 404, contentType: 'text/html', body: '<!DOCTYPE html>404' });
  if (rel.startsWith('pointclouds/')){
    n.site++;
    const part = /octree\.bin\.\d/.test(rel);
    if (part && ['sitedown','expiry','ratelimit'].includes(MODE)){ n.siteFail++; return r.respond({ status: 503, body: 'down' }); }
    if (part && MODE === 'flaky' && Math.random() < 0.08){ n.siteFail++; return r.respond({ status: 503, body: 'blip' }); }
    const size = fs.statSync(file).size;
    return reply(r, (a, z) => { const buf = Buffer.alloc(z - a + 1), fd = fs.openSync(file, 'r'); fs.readSync(fd, buf, 0, buf.length, a); fs.closeSync(fd); return buf; }, size, CORS);
  }
  r.respond({ status: 200, contentType: TYPES[path.extname(file)] || 'application/octet-stream', body: fs.readFileSync(file) });
});
p.on('pageerror', e => errs.push(String(e).slice(0, 160)));
await p.goto(ORIGIN + BASEP, { waitUntil: 'load', timeout: 90000 });
const wait = ms => new Promise(r => setTimeout(r, ms));

// 1. byte-exactness through the page's reader: part boundaries, ends, random spots
const C = parts.octree.chunk, S = parts.octree.size, R = [[0, 99], [S - 50, S - 1]];
for (let k = 1; k < parts.octree.files.length; k++){ const B = k * C; R.push([B - 100, B + 100], [B - 1, B], [B - 3e6, B + 2e6]); }
for (let i = 0; i < 10; i++){ const a = Math.floor(Math.random() * (S - 4e6)); R.push([a, a + Math.floor(Math.random() * 3e6)]); }
const want = R.map(([a, z]) => crypto.createHash('sha256').update(readOctree(a, z)).digest('hex'));
await p.waitForFunction(() => !!window.potreeFetchRange, { timeout: 30000 });
const got = await p.evaluate(async R => {
  const hex = b => [...new Uint8Array(b)].map(x => x.toString(16).padStart(2, '0')).join('');
  const o = []; for (const [a, z] of R) o.push(hex(await crypto.subtle.digest('SHA-256', await window.potreeFetchRange('x/../octree.bin.png', BigInt(a), BigInt(z)))));
  return o;
}, R);
const exact = got.filter((g, i) => g === want[i]).length;

// 2. a visit: open, then walk the rail
await wait(25000);
await p.focus('body'); await p.keyboard.down('KeyW'); await wait(WALK * 1000); await p.keyboard.up('KeyW'); await wait(6000);
const st = await p.evaluate(() => ({ at: document.getElementById('railpos')?.textContent, served: document.getElementById('cdata')?.textContent,
  points: document.getElementById('npts')?.textContent, stuck: Potree.numNodesLoading, stat: window.__pc }));
await b.close();

console.log(`[${MODE}] byte-exact ranges: ${exact}/${R.length}`);
console.log(`[${MODE}] at ${st.at}; ${st.points} points; served by "${st.served}"; nodes still loading: ${st.stuck}`);
console.log(`[${MODE}] pieces: GitHub ${st.stat.site}, Hugging Face CDN ${st.stat.hf}; retries ${st.stat.retries}; link requests ${n.resolve} (429s ${n.r429}, expired ${n.cdn403})`);
console.log(`[${MODE}] page errors: ${errs.length ? JSON.stringify(errs.slice(0, 3)) : 'none'}`);
const ok = exact === R.length && !errs.length && st.points && st.points.includes('72.7')
  && (MODE !== 'normal' || (st.stat.hf === 0 && n.resolve === 0));
console.log(ok ? 'PASS' : 'FAIL'); process.exit(ok ? 0 : 1);
