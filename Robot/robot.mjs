#!/usr/bin/env node
// Talk to the GoPiGo (DexterOS) through its JupyterLab server on port 8090.
//
//   node robot.mjs run "<shell command>"      run a command on the robot, print output
//   node robot.mjs put <local-file> <remote>  upload a file (remote path relative to Jupyter root)
//   node robot.mjs get <remote> [local-file]  download a file
//   node robot.mjs push <local-dir> <remote>  upload a folder (skips caches, logs, sim output)
//
// Robot address defaults to 192.168.137.220; override with ROBOT_HOST.

import { readFileSync, writeFileSync, readdirSync, statSync } from 'node:fs';
import { basename, join } from 'node:path';

const HOST = process.env.ROBOT_HOST || '192.168.137.220';
const BASE = `http://${HOST}:8090`;

let cookie = '';
let xsrf = '';

async function session() {
  const res = await fetch(`${BASE}/lab`);
  const setCookies = res.headers.getSetCookie();
  cookie = setCookies.map(c => c.split(';')[0]).join('; ');
  const m = cookie.match(/_xsrf=([^;]+)/);
  xsrf = m ? m[1] : '';
}

async function api(method, path, body) {
  const res = await fetch(`${BASE}${path}`, {
    method,
    headers: { Cookie: cookie, 'X-XSRFToken': xsrf, 'Content-Type': 'application/json' },
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  if (!res.ok) throw new Error(`${method} ${path} -> ${res.status} ${await res.text()}`);
  const text = await res.text();
  return text ? JSON.parse(text) : null;
}

const stripAnsi = s => s.replace(/\x1b\[[0-9;?]*[ -/]*[@-~]/g, '').replace(/\x1b\][^\x07]*\x07/g, '').replace(/\r/g, '');

async function run(command, timeoutMs = Number(process.env.ROBOT_TIMEOUT || 120000)) {
  const term = await api('POST', '/api/terminals');
  const ws = new WebSocket(`ws://${HOST}:8090/terminals/websocket/${term.name}`, { headers: { Cookie: cookie } });
  // Marker is printed as two halves so the echoed command line never matches it.
  const START = '__ROBOT_START__', END = '__ROBOT_END__';
  let buf = '';
  const result = await new Promise((resolve, reject) => {
    const timer = setTimeout(() => reject(new Error(`timed out after ${timeoutMs} ms\n${stripAnsi(buf)}`)), timeoutMs);
    ws.onopen = () => {
      const script = `stty -echo; export TERM=dumb PS1=''; printf '%s%s\\n' '__ROBOT_' 'START__'; ` +
        `{ ${command}\n} 2>&1; printf '%s%s%s\\n' '__ROBOT_' 'END__' "$?"\n`;
      ws.send(JSON.stringify(['stdin', script]));
    };
    ws.onmessage = ev => {
      const msg = JSON.parse(ev.data);
      if (msg[0] !== 'stdout') return;
      buf += msg[1];
      const clean = stripAnsi(buf);
      const s = clean.indexOf(START + '\n');
      const e = clean.indexOf(END, s + 1);
      if (s >= 0 && e >= 0 && clean.indexOf('\n', e) >= 0) {
        clearTimeout(timer);
        const code = parseInt(clean.slice(e + END.length), 10);
        resolve({ output: clean.slice(s + START.length + 1, e), code });
      }
    };
    ws.onerror = err => { clearTimeout(timer); reject(err.error || err); };
  });
  ws.close();
  await api('DELETE', `/api/terminals/${term.name}`).catch(() => {});
  return result;
}

async function put(local, remote) {
  const data = readFileSync(local);
  const isText = !data.includes(0);
  await api('PUT', `/api/contents/${encodeURI(remote)}`, isText
    ? { type: 'file', format: 'text', content: data.toString('utf8') }
    : { type: 'file', format: 'base64', content: data.toString('base64') });
  console.log(`uploaded ${local} -> ${remote}`);
}

const SKIP = new Set(['__pycache__', 'logs', 'sim_out', 'models', '.git', 'carebot.pid']);

async function push(localDir, remoteDir) {
  await api('PUT', `/api/contents/${encodeURI(remoteDir)}`, { type: 'directory' }).catch(() => {});
  for (const name of readdirSync(localDir)) {
    if (SKIP.has(name) || name.endsWith('.pyc')) continue;
    const lp = join(localDir, name), rp = `${remoteDir}/${name}`;
    if (statSync(lp).isDirectory()) await push(lp, rp);
    else await put(lp, rp);
  }
}

async function get(remote, local) {
  const f = await api('GET', `/api/contents/${encodeURI(remote)}?content=1&type=file`);
  const out = local || basename(remote);
  writeFileSync(out, f.format === 'base64' ? Buffer.from(f.content, 'base64') : f.content);
  console.log(`downloaded ${remote} -> ${out}`);
}

const [cmd, ...args] = process.argv.slice(2);
try {
  await session();
  if (cmd === 'run') {
    const { output, code } = await run(args.join(' '));
    process.stdout.write(output);
    process.exitCode = code;
  } else if (cmd === 'put') {
    await put(args[0], args[1] || basename(args[0]));
  } else if (cmd === 'get') {
    await get(args[0], args[1]);
  } else if (cmd === 'push') {
    await push(args[0], args[1] || basename(args[0]));
  } else {
    console.log('usage: node robot.mjs run "<cmd>" | put <local> <remote> | get <remote> [local] | push <dir> <remote>');
    process.exitCode = 2;
  }
} catch (err) {
  console.error(`robot.mjs: ${err.message || err}`);
  process.exitCode = 1;
}
