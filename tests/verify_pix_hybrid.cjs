// WebGL acceptance on a disconnected page. Usage: node tests/verify_pix_hybrid.cjs asset.html [outputDirectory]
const cp = require('node:child_process'),
  fs = require('node:fs');
const path = require('node:path'),
  os = require('node:os');
const { pathToFileURL } = require('node:url');
const asset = pathToFileURL(fs.realpathSync(process.argv[2])).href;
const profile = fs.mkdtempSync(path.join(os.tmpdir(), 'tm99-'));
const proc = cp.spawn(
  process.env.CHROME || '/opt/google/chrome/chrome',
  [
    '--headless',
    '--disable-background-networking',
    '--disable-component-update',
    '--disable-sync',
    '--no-first-run',
    '--no-default-browser-check',
    '--ignore-gpu-blocklist',
    '--use-gl=angle',
    '--use-angle=gl',
    '--ozone-platform=x11',
    '--enable-gpu',
    '--disable-dev-shm-usage',
    '--window-size=1280,840',
    '--user-data-dir=' + profile,
    '--remote-debugging-pipe',
    'about:blank',
  ],
  { stdio: ['ignore', 'ignore', 'ignore', 'pipe', 'pipe'] },
);
const wait = (ms) => new Promise((r) => setTimeout(r, ms));
let seq = 0,
  sessionId,
  buf = '',
  messages = new Map();
const watchdog = setTimeout(() => {
  process.exitCode = 1;
  proc.kill();
}, 300000);
proc.stdio[4].on('data', (d) => {
  const lines = (buf + d).split('\0');
  buf = lines.pop();
  for (let line of lines) {
    let m = JSON.parse(line);
    if (messages.has(m.id)) {
      messages.get(m.id)(m);
      messages.delete(m.id);
    }
    if (m.method === 'Runtime.exceptionThrown') {
      process.exitCode = 1;
      console.error(m.params.exceptionDetails.exception.description.slice(0, 300));
    }
  }
});
proc.on('exit', (code) => {
  clearTimeout(watchdog);
  fs.rmSync(profile, { recursive: true, force: true });
  if (code) process.exitCode = 1;
});
async function invoke(method, params = {}) {
  let id = ++seq;
  let rsp = await new Promise((ok) => {
    messages.set(id, ok);
    proc.stdio[3].write(JSON.stringify({ id, method, params, sessionId }) + '\0');
  });
  if (rsp.error) throw Error(JSON.stringify(rsp.error));
  return rsp.result;
}
async function js(expression) {
  let v = await invoke('Runtime.evaluate', { expression, returnByValue: true, awaitPromise: true });
  if (v.exceptionDetails) throw Error(v.exceptionDetails.exception.description);
  return v.result.value;
}
async function shot(name) {
  let o = await invoke('Page.captureScreenshot', { format: 'jpeg', quality: 87 });
  fs.writeFileSync(path.join(process.argv[3], name + '.jpg'), Buffer.from(o.data, 'base64'));
}
(async () => {
  const targetId = (await invoke('Target.createTarget', { url: 'about:blank' })).targetId;
  sessionId = (await invoke('Target.attachToTarget', { targetId, flatten: true })).sessionId;
  await invoke('Runtime.enable');
  await invoke('Page.enable');
  await invoke('Network.enable');
  await invoke('Network.emulateNetworkConditions', {
    offline: true,
    latency: 0,
    downloadThroughput: 0,
    uploadThroughput: 0,
  });
  async function until(exp) {
    for (let i = 0; i < 160; i++) {
      let x = await js(exp);
      if (x) return x;
      const title = await js('document.title');
      if (title.includes('ERROR'))
        throw Error(await js('document.getElementById("state")?.textContent||document.getElementById("loading")?.textContent||document.title'));
      await wait(350);
    }
    throw Error(exp);
  }
  await invoke('Page.navigate', { url: asset });
  if (asset.endsWith('/explore.html')) {
    await until("typeof ready!=='undefined'&&ready");
    if (!(await js(`route.length===8621 && sites.length===222 && !$('method') &&
        !document.querySelector('video') && sites.every((s,i)=>
          route[s.middle][0]===i && !s.file) && world.roads.length===223 &&
          world.fields.every(f=>f.n>0 && f.hi.length===3) &&
          new Set(world.fields.map(f=>f.level)).size===6 &&
          world.fields.filter(r=>r.level===4||r.level===5).length===444 &&
          world.probes.points.length>400 && world.sky && world.appearance && active.size>0`)))
      throw Error('unexpected scene or content');
    if (await js("!!$('resolution')")) {
      await js(`(()=>{
        const screen=$('resolution'),before=selected,pos=eye.slice()
        for(const scale of [2,1]){
          screen.value=scale;screen.dispatchEvent(new Event('change'))
          const box=g.getParameter(g.VIEWPORT)
          if(g.drawingBufferWidth!==960*scale || g.drawingBufferHeight!==600*scale ||
             box[2]!==960*scale || box[3]!==600*scale || g.getError() ||
             selected!==before || distance(eye,pos)>0)throw Error('wrong resolution or changed pose')
        }
        return true
      })()`);
    }
    for (const block of [0, 22, 70, 102, 115, 195, 221]) {
      await js(`$('site').value=${block};$('site').dispatchEvent(new Event('change'));true`);
      await until(`ready && selected===sites[${block}].middle && +$('frame').value===selected`);
      console.log(await js(`(()=>{
        function hash(){
          const x=new Uint8Array(canvas.width*canvas.height*4)
          g.readPixels(0,0,canvas.width,canvas.height,g.RGBA,g.UNSIGNED_BYTE,x)
          let h=7;for(let i=0;i<x.length;i+=17)h=(Math.imul(h,131)+x[i])|0;return h
        }
        const first=hash(),loaded=route[selected][0],at=selected
        move(0,1.2);draw();const shifted=hash()
        yaw=.22;draw();const rotated=hash();selected=at
        $('reset').click()
        if(first===shifted||shifted===rotated||first!==hash()||g.getError())throw Error('view '+loaded)
        return [loaded,first]
      })()`));
    }
    // Travel across an old cut without loading by route ID, turn around and
    // check that preloading a different set of pages cannot change the pose.
    await js("follow(route.findIndex(r=>r[1]>=1392)-1);true");
    await until("ready && !task && route[selected][0]===28");
    console.log(await js(`(async()=>{
      let t=eye.slice(),f=selected
      move(2,3)
      if(route[selected][0]!==29||distance(t,eye)<2.9)throw Error('manual crossing')
      move(2,-3)
      if(distance(t,eye)>.002||selected!==f)throw Error('reverse')
      const pixels=()=>{
        const x=new Uint8Array(canvas.width*canvas.height*4)
        g.readPixels(0,0,canvas.width,canvas.height,g.RGBA,g.UNSIGNED_BYTE,x)
        return x
      }
      draw()
      const ref=pixels()
      for(const d of [-8,8]){
        activate(await preload(add(eye,basis[2],d)))
        draw()
        const x=pixels()
        if(x.some((v,i)=>v!==ref[i]))throw Error('cache-dependent image')
      }
      return ['PASS manual crossing',f]
    })()`));
    if (process.argv[3]) await shot('crossing-mip');
    await js("$('play').click();true");
    await until("ready && route[selected][0]===29");
    await js("$('play').click();true");
    await js("$('frame').value=8620;$('frame').dispatchEvent(new Event('change'));true");
    await until("ready && selected===8620 && $('station').textContent.includes('8621')");
    if (process.argv[3]) await shot('last-mip');
    console.log('PASS offline scene');
    return;
  }
  if (asset.includes('/TM99-HD/')) {
    await until("typeof current!=='undefined'&&current&&el('bottom').naturalWidth===960");
    if (process.argv[3]) await shot('detail');
    console.log(await js(`(async()=>{
      let count=0
      for(const k of (data.repeat?[0,1,3]:[0,1])){
        setMode(k)
        for(let i=0;i<data.groups[k].length;i++){
          el('loc').value=i;choose()
          for(const record of site.frames){
            for(const src of record.files){
              let a=new Image();a.src=src;await a.decode()
              if(a.width!==960||a.height!==(k?576:600))throw Error('invalid crop')
              count++
            }
          }
          el('methods').lastChild.click()
          await Promise.all([el('bottom').decode(),el('left').decode()])
          if(el('bottom').src===el('left').src)throw Error('version selection')
        }
      }
      if(data.repeat){
        setMode(4)
        if(el('methodsPage').hidden || el('scorecard').rows.length!==5 ||
           !el('coverage').textContent.includes(String(data.repeat.n))) throw Error('method comparison')
      }
      if(data.video){
        setMode(2)
        const v=el('film')
        await new Promise((ok,no)=>{v.onloadeddata=ok;v.onerror=()=>no(Error('video'));v.load()})
        if(v.videoWidth!==1440||v.videoHeight!==900||v.duration<1)throw Error('HD film')
      }
      return ['PASS offline',count, data.video]
    })()`));
    return;
  }
  if (asset.endsWith('/index.html')) {
    await until("document.getElementById('drive')?.readyState>=2");
    console.log(await js(`(async()=>{
      if(photos.length!==192 || end!==8620 || movie.videoWidth!==960 ||
          movie.videoHeight!==600 || Math.abs(movie.duration-862.1)>.03)throw Error('drive')
      for(let i=0;i<photos.length;i++){
        select(i)
        const images=document.querySelectorAll('#photos img')
        if(images.length!==(d.paired?3:2))throw Error('photo comparison')
        await Promise.all(Array.from(images,x=>x.decode()))
      }
      if(d.paired){
        if($('table').rows.length!==2)throw Error('both photo baselines required')
        $('rank').value=2;rank()
        const changes=photos.map(p=>p.sc[1][0]-p.sc[0][0])
        if(changes[+ref.value]!==Math.max(...changes))throw Error('lost regression')
        $('rank').value=-1;rank()
      }
      $('compare').click()
      const old=$('before')
      if(old.readyState<1)await new Promise((ok,no)=>{
        setTimeout(()=>no(Error('previous metadata')),15000)
        old.addEventListener('loadedmetadata',ok,{once:true})
        old.addEventListener('error',()=>no(Error('previous film')),{once:true})
      })
      for(const k of [0,1228,4300,end]){
        const done=new Promise(r=>movie.addEventListener('seeked',r,{once:true}))
        seek(k);await done
        if(old.seeking)await new Promise(ok=>old.addEventListener('seeked',ok,{once:true}))
        if(!$('films').classList.contains('split')||Math.floor(old.currentTime*10)!==k)
          throw Error('different camera clock')
        if(cur!==k||!$('fly').href.endsWith('explore.html?frame='+k))throw Error('scene link')
      }
      return ['PASS offline drive',photos.length,end+1,movie.duration]
    })()`));
    if (fs.existsSync(path.join(path.dirname(process.argv[2]),'TM99-CarMaker.mp4'))) {
      await until("!$('sim').hidden");
      await js("$('sim').click();true");
      await until("capture.open && live.videoWidth===960 && live.readyState>=2");
      await js("$('switchLive').click();true");
      await until("capture.open && live.videoWidth===1920 && live.readyState>=2 && Math.abs(live.duration-34.1)<.03");
      await js("$('closeLive').click();true");
      await until("!capture.open && live.paused");
      console.log('PASS live camera pair');
    }
    if (process.argv[3]) await shot('drive-mip');
    if (fs.existsSync(path.join(path.dirname(process.argv[2]),'TM99-CarMaker-full.mp4'))) {
      await until("!$('race').hidden");
      await js("$('race').click();true");
      await until('trip.open && full.videoWidth===960 && full.readyState>=2');
      console.log(await js(`(async()=>{
        full.pause()
        if(Math.abs(full.duration-d.trip.s.length/10)>.03 || d.trip.s.length!==d.trip.kmh.length ||
          d.trip.s.at(-1)<10500 || full===movie || full===live)throw Error('wrong race record')
        for(const m of [1392,5550,9926]){
          const done=new Promise(r=>full.addEventListener('seeked',r,{once:true}))
          $('tripPoint').value=m;$('tripPoint').onchange();await done
          const k=nearest(d.trip.s,m)
          if(Math.floor(full.currentTime*10)!==k || !$('telemetry').value.includes(km(d.trip.s[k])) ||
            !$('telemetry').value.includes(d.trip.kmh[k].toFixed(1)+' km/h') || !movie.paused || cur!==end)
            throw Error('mixed two trip clocks')
        }
        return ['PASS independent full trip',d.trip.s.length,full.duration]
      })()`));
      if (process.argv[3]) await shot('drive-race');
      const target = await js("[$('tripScene').href,Math.floor(full.currentTime*10),d.trip.s.length,d.trip.s[Math.floor(full.currentTime*10)]]");
      await js("$('closeTrip').click();true");
      await until('!trip.open && full.paused');
      if(!target[0].endsWith('/explore.html?drive=car&frame='+target[1]))throw Error('wrong 3D camera link');
      await invoke('Page.navigate', {url:target[0]});
      await until("typeof ready!=='undefined'&&ready&&typeof car!=='undefined'&&car");
      const view=await js('[selected,route.length,route[selected][1],eye,...base]');
      if(view[0]!==target[1] || view[1]!==target[2] || Math.abs(view[2]-target[3])>.001)
        throw Error('3D scene used historical frames for live camera');
      console.log('PASS CarMaker 3D pose',JSON.stringify(view));
      if (process.argv[3]) await shot('drive-race-3d');
    }
    return;
  }
  async function mark(mode, name, cmd = '') {
    if (cmd) await js(cmd);
    await until(
      'document.title.includes("TM99 · ' + mode + ' /")&&!loading&&!dirty&&!fail&&installed===currentKey()',
    );
    const info = await js(
      '[document.title,$("detail").innerText,$("info").innerText,sceneCount,g.getError(),chunks,nearby.size]',
    );
    console.log(name, JSON.stringify(info));
    if (info[4]) throw Error('GL ' + info[4]);
    if (name && process.argv[3]) await shot(name);
  }
  await mark('ride', 'opening');
  const renderer = await js(
    "g.getParameter(g.getExtension('WEBGL_debug_renderer_info').UNMASKED_RENDERER_WEBGL)",
  );
  console.log('GPU', renderer);
  async function check(fn) {
    const result = await js('(' + fn.toString() + ')()');
    console.log(JSON.stringify(result));
  }
  await check(async () => {
    const initial = view();
    const pose = { eye: initial.eye, right: initial.r, forward: initial.forward, hfov: 82 };
    const snap = async (p) => {
      if (!(await tm99.setPose(p))) throw Error('pose not installed');
      const pixels = new Uint8Array(el.width * el.height * 4);
      g.readPixels(0, 0, el.width, el.height, g.RGBA, g.UNSIGNED_BYTE, pixels);
      if (g.getError()) throw Error('readback failed');
      return pixels;
    };
    const start = await snap(pose);
    const offset = await snap({ ...pose, eye: add(pose.eye, pose.right, 1.2) });
    const a = 0.53,
      rotated = await snap({
        ...pose,
        right: add(mul(pose.right, Math.cos(a)), pose.forward, -Math.sin(a)),
        forward: add(mul(pose.forward, Math.cos(a)), pose.right, Math.sin(a)),
      });
    const back = await snap(pose);
    function diff(data) {
      let n = 0;
      for (let i = 0; i < data.length; i += 4) if (Math.abs(data[i + 1] - start[i + 1]) > 5) n++;
      return n / (data.length / 4);
    }
    if (!start.every((b, i) => b === back[i]) || diff(offset) < 0.12 || diff(rotated) < 0.12)
      throw Error('fixed scene failed');
    for (const invalid of [{ right: pose.forward }, { eye: [0, 0, NaN] }, { hfov: 0 }]) {
      let rejected = false;
      try {
        await tm99.setPose({ ...pose, ...invalid });
      } catch {
        rejected = true;
      }
      if (!rejected) throw Error('invalid pose accepted');
    }
    return { lateral: diff(offset), turn: diff(rotated), returnExact: true, invalidRejected: 3 };
  });
  await mark('steer', 'manual', "choose('steer');set(3400)");
  await check(() => {
    const key = (code, down) => document.dispatchEvent(new KeyboardEvent(down ? 'keydown' : 'keyup', { code }));
    const start = car.p,
      heading = car.az;
    key('KeyW', true);
    key('KeyD', true);
    for (let i = 0; i < 40; i++) drive(0.02);
    key('KeyD', false);
    key('KeyW', false);
    key('Space', true);
    for (let i = 0; i < 25; i++) drive(0.02);
    if (car.v !== 0 || car.az >= heading || Math.hypot(...add(car.p, start, -1)) < 0.5)
      throw Error('steering or brake');
    const after = pos;
    key('Space', false);
    key('KeyS', true);
    for (let i = 0; i < 30; i++) drive(0.02);
    key('KeyS', false);
    const reverse = pos;
    if (car.v >= 0 || pos >= after) throw Error('reverse');
    set(3400);
    car.az += Math.PI / 2;
    key('KeyW', true);
    for (let i = 0; i < 140; i++) drive(0.02);
    key('KeyW', false);
    if (!car.edge || car.v !== 0 || !contact(car.p[0], car.p[1], pos)) throw Error('surface bounds');
    return { start: 3400, after, reverse, edge: car.edge };
  });
  await mark('body', 'onboard', "choose('body');set(9400)");
  await mark('ride', 'tunnel', "choose('ride');set(4940)");
  await mark('ride', 'provenance', "set(3400);$('layer').value=2;$('layer').onchange()");
  await mark('orbit', 'orbit', "$('layer').value=0;$('layer').onchange();choose('orbit');set(1080)");
  await mark('wide', 'overview', "choose('wide')");
  await mark('body', '', "choose('body');set(0)");
  await check(async () => {
    let accepted = 0,
      minVariation = 255,
      triangles = 0;
    const total = META.count;
    for (let k = 0; k < total; k++) {
      const at = Math.min(k * step + 128, length - 2);
      set(path[16 * at]);
      await prepare();
      draw();
      const image = new Uint8Array(4 * el.width);
      g.readPixels(0, Math.floor(el.height * 0.38), el.width, 1, g.RGBA, g.UNSIGNED_BYTE, image);
      let lo = 255,
        hi = 0;
      for (let i = 1; i < image.length; i += 4) {
        lo = Math.min(lo, image[i]);
        hi = Math.max(hi, image[i]);
      }
      if (hi === lo || !nearby.has(k) || !shown || g.getError() !== 0 || fail)
        throw Error('empty or incomplete tile ' + k);
      triangles += nearby.get(k).count / 3;
      minVariation = Math.min(minVariation, hi - lo);
      accepted++;
    }
    return { accepted, total, minVariation, triangles };
  });
  console.log('PASS offline');
})()
  .catch((e) => {
    process.exitCode = 1;
    console.error('ERROR', e.message.slice(0, 700));
  })
  .finally(() => proc.kill('SIGTERM'));
