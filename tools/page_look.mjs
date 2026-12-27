// The probe's web page in a headless Chrome: script errors, what it shows, screenshots (light, dark, narrow) and, asked
// for, a rename through its form - which restarts the probe.
//   node tools/page_look.mjs http://127.0.0.1:8080/ /tmp/look [rename NAME]     (just sim --page-port 8080 serves one)
// Writes /tmp/look_{light,dark,narrow}.png. It watches --secs N (6) before the pictures.
import {spawn} from 'node:child_process'; import {writeFileSync, mkdtempSync, rmSync} from 'node:fs'; import {tmpdir} from 'node:os'; import {join} from 'node:path';
const args = process.argv.slice(2); const at = args.indexOf('--secs'); const secs = at < 0 ? 6 : Number(args.splice(at, 2)[1]);
const [url, out, act, name] = args;
if (!out) { console.error('usage: page_look.mjs URL OUT [rename NAME] [--secs N]'); process.exit(2); }
const prof = mkdtempSync(join(tmpdir(), 'page-look-'));
const ch = spawn('google-chrome-stable', ['--headless=new','--remote-debugging-port=0','--no-first-run','--disable-gpu','--user-data-dir='+prof,'about:blank'], {stdio:['ignore','ignore','pipe']});
const ws = await new Promise(r => { let b=''; ch.stderr.on('data', d => { b+=d; const m=b.match(/ws:\/\/\S+/); if(m) r(m[0]); }); });
const port = new URL(ws).port; const tab = (await (await fetch(`http://127.0.0.1:${port}/json`)).json()).find(t => t.type==='page');
const s = new WebSocket(tab.webSocketDebuggerUrl); await new Promise(r => s.onopen = r);
let id=0; const wait=new Map(); const errs=[]; let failed=0, ok=0;
s.onmessage = m => { const d=JSON.parse(m.data); if(d.id){wait.get(d.id)(d.result ?? d.error);} else if(d.method==='Runtime.exceptionThrown') errs.push(d.params.exceptionDetails.exception?.description ?? d.params.exceptionDetails.text); else if(d.method==='Log.entryAdded') errs.push(d.params.entry.level+': '+d.params.entry.text); else if(d.method==='Network.loadingFailed') failed++; else if(d.method==='Network.loadingFinished') ok++; };
const c = (method, params={}) => new Promise(r => { wait.set(++id, r); s.send(JSON.stringify({id, method, params})); });
const ev = async e => (await c('Runtime.evaluate', {expression:e, awaitPromise:true, returnByValue:true})).result?.value;
const sleep = ms => new Promise(r => setTimeout(r, ms));
const shot = async (n, w, h, dark) => { await c('Emulation.setDeviceMetricsOverride',{width:w,height:h,deviceScaleFactor:1,mobile:false}); await c('Emulation.setEmulatedMedia',{features:[{name:'prefers-color-scheme',value:dark?'dark':'light'}]}); await sleep(1300); writeFileSync(`${out}_${n}.png`, Buffer.from((await c('Page.captureScreenshot')).data,'base64')); };
await c('Page.enable'); await c('Runtime.enable'); await c('Log.enable'); await c('Network.enable');
const t0=Date.now(); await c('Page.navigate',{url}); while(!(await ev("document.querySelectorAll('#tiles b').length"))) { await sleep(20); if(Date.now()-t0>15000) break; }
console.log('first values after', Date.now()-t0, 'ms');
await sleep(secs*1000);
await shot('light',1000,860,false); await shot('dark',1000,860,true); await shot('narrow',380,1100,false);
console.log(await ev("[document.title, document.getElementById('state').textContent, about.textContent, tiles.innerText.replaceAll('\\n',' '), document.getElementById('checks').innerText, charts.innerText.replaceAll('\\n',' | ')].join('\\n')"));
if (act==='rename') {
  const n=JSON.stringify(name);
  console.log('bad name keeps the button off:', await ev(`(()=>{const i=document.getElementById('new'); i.value='-x'; i.oninput(); return document.getElementById('save').disabled})()`));
  await ev(`(()=>{const i=document.getElementById('new'); i.value=${n}; i.oninput(); document.getElementById('save').click()})()`);
  const t=Date.now(); let last=''; while(Date.now()-t<70000){ const x=await ev("said.textContent+' ['+document.getElementById('state').textContent+'] '+document.title"); if(x!==last){console.log(((Date.now()-t)/1000).toFixed(1)+' s', x); last=x;} if(/now runs|has not come/.test(x)) break; await sleep(100); }
}
console.log('requests ok', ok, 'failed', failed, '\nerrors:', errs.length?errs.join('\n'):'none'); s.close();
ch.once('exit', () => rmSync(prof, {recursive: true, force: true, maxRetries: 5}));   // its own profile only
ch.kill();
process.exitCode = errs.length ? 1 : 0;
