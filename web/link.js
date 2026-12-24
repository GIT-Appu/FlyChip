// Runs the drone inside this page and lets one phone fly it, straight from phone to computer (WebRTC).
// The PeerJS server only introduces the two. Packets are checked the way the chip's own Wi-Fi code does it.
'use strict';
const FlyLink = (() => {
  const KEYS = { keys: true, count: 0 }, phones = new Set(), now = () => performance.now();
  let tell = () => {}, run, line, state = null, sim = 0, t0 = 0;
  // ---- the pilot's seat: one pilot at a time, free again after 1.5 s of silence, a phone beats the keyboard, STOP works from anyone
  let pilot = null, lastT = -1e9, cur = [0, 0, 0, 0], btn = 0;
  function packet(who, b) {
    if (b.length !== 8 || b[0] !== 0xA5) return;
    let sum = 0; for (let i = 0; i < 7; i++) sum += b[i]; if ((sum & 255) !== b[7]) return;
    const t = now(); if (who.t && t - who.t < 1000 && ((b[1] - who.seq) & 255) > 128) return;   // arrived late, a newer one is already in use
    who.t = t; who.seq = b[1];
    if (pilot !== who && (t - lastT > 1500 || (pilot && pilot.keys && !who.keys))) { pilot = who; btn = 0; }
    const mine = pilot === who, v = new DataView(b.buffer, b.byteOffset, 8);
    if (mine) { cur = [2, 3, 4, 5].map(i => Math.max(-1, Math.min(1, v.getInt8(i) / 100))); btn = b[6] & 7; } else if (b[6] & 4) btn |= 4;
    if (mine || b[6] & 4) { if (mine) lastT = t; line(`P ${cur.join(' ')} ${btn}`); }
    if (!who.keys && ++who.count % 10 === 0 && state) who.c.send(JSON.stringify({ p: state.ph, t: state.txt, v: state.v, h: state.h, f: state.f, me: +mine }));
  }
  // ---- the phone's side of the link
  let peer, id, net = 'wait', taken = 0;
  const fresh = () => 'flychip-' + [...crypto.getRandomValues(new Uint8Array(10))].map(x => x.toString(16).padStart(2, '0')).join('');   // nobody can guess it: only phones that scan this screen can fly
  const keep = v => { try { return v ? (sessionStorage.fly = v) : sessionStorage.fly; } catch (e) { return v; } };
  function connect() {
    if (typeof Peer === 'undefined') { net = 'off'; return; }
    const p = peer = new Peer(id, FLY_NET); let over = false;
    const again = ms => { clearTimeout(slow); if (over || p !== peer) return; over = true; net = net === 'on' ? 'wait' : 'off'; try { p.destroy(); } catch (e) {} setTimeout(connect, ms); };
    const slow = setTimeout(() => again(100), 4000);
    p.on('open', () => { clearTimeout(slow); net = 'on'; taken = 0; });
    p.on('disconnected', () => { if (!p.destroyed) setTimeout(() => { if (!p.destroyed && p.disconnected) p.reconnect(); }, 2000); });   // a phone that is already joined keeps flying meanwhile
    p.on('error', e => { if (e.type === 'unavailable-id') { if (++taken > 2) { taken = 0; id = keep(fresh()); } again(1200); } else if (['network', 'server-error', 'socket-error', 'socket-closed'].includes(e.type)) { if (!phones.size) again(4000); } });
    p.on('connection', c => {
      if (phones.size >= 4) return c.on('open', () => c.close());
      const who = { c, count: 0, seen: now() }; phones.add(who);
      c.on('data', d => { who.seen = now(); if (d instanceof ArrayBuffer) packet(who, new Uint8Array(d)); else if (ArrayBuffer.isView(d)) packet(who, new Uint8Array(d.buffer, d.byteOffset, d.byteLength)); });
      const gone = () => phones.delete(who); c.on('close', gone); c.on('error', gone);
    });
  }
  addEventListener('pagehide', () => { try { peer.destroy(); } catch (e) {} });
  const people = () => {
    for (const w of phones) if (now() - w.seen > 15000) { phones.delete(w); w.c.close(); }
    tell({ link: { phones: phones.size, seat: pilot && now() - lastT < 1500 ? (pilot.keys ? 'keys' : 'phone') : '', net, url: net === 'on' ? new URL('fly.html', location.href).href.split('#')[0] + '#' + id.slice(8) : '' } });
  };
  // ---- the drone: real time, 1000 steps a second
  function tick() {
    const due = now() / 1000 - t0 - sim;
    if (due > .25) t0 += due - .02;                                  // the page was hidden or the computer stalled: do not race to catch up
    const n = Math.min(250, Math.round((now() / 1000 - t0 - sim) * 1000)); if (n < 1) return;
    run(n / 1000); sim += n / 1000; tell(state = JSON.parse(E.ccall('fly_state', 'string', [], [])));
  }
  let E;
  return {
    async start(handler) {
      tell = handler; E = await FlyEngine(); run = E.cwrap('fly_run', null, ['number']); line = E.cwrap('fly_command', null, ['string']);
      E.ccall('fly_start', null, ['number'], [Math.random() * 1e9 | 0]); tell(JSON.parse(E.ccall('fly_world', 'string', [], [])));
      t0 = now() / 1000; setInterval(tick, 8); id = keep() || keep(fresh()); connect(); people(); setInterval(people, 400);
    },
    send(x) { if (!line) return; if (typeof x !== 'string') return packet(KEYS, x); if (/^(N [01] \d{1,9}|M [0-3] [01]|[TDB] [01]|H)$/.test(x)) line(x); },
  };
})();
