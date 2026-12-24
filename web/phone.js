// The phone remote (remote/remote.html) is the chip's own page, unchanged. On the chip it talks to the drone's Wi-Fi.
// Here this file stands in for that connection and sends the same packets to the computer that showed the QR code.
'use strict';
(() => {
  const key = location.hash.slice(1), say = t => { const m = document.getElementById('msg'); if (m) m.textContent = t; };
  let peer = null, current = null;
  function introduce() {
    if (peer && !peer.destroyed && !peer.disconnected) return peer;
    if (peer) try { peer.destroy(); } catch (e) {}
    peer = new Peer('flychip-phone-' + [...crypto.getRandomValues(new Uint8Array(8))].map(x => x.toString(16).padStart(2, '0')).join(''), FLY_NET);
    peer.on('error', e => current && current.end(e.type === 'peer-unavailable' ? 'Open the game on the computer, then scan its QR code again.' : 'No internet connection. Trying again…'));
    return peer;
  }
  class Link {
    constructor() {
      this.readyState = 0; this.heard = 0; current = this;
      if (!/^[0-9a-f]{20}$/.test(key) || typeof Peer === 'undefined') { setTimeout(() => say(key ? 'This page did not load fully. Reload it.' : 'Scan the QR code on the game screen.'), 0); return; }
      const p = introduce(), go = () => {
        if (this.readyState) return; clearTimeout(this.timer);
        this.timer = setTimeout(() => this.end('Cannot reach the computer. Put both on the same Wi-Fi.'), 12000);
        const c = this.c = p.connect('flychip-' + key, { serialization: 'raw', reliable: false });
        c.on('open', () => { if (this.readyState) return; clearTimeout(this.timer); this.readyState = 1; this.heard = Date.now(); this.timer = setInterval(() => { if (Date.now() - this.heard > 5000) this.end(); }, 1000); });
        c.on('data', d => { this.heard = Date.now(); if (typeof d === 'string' && this.onmessage) this.onmessage({ data: d }); });
        c.on('close', () => this.end()); c.on('error', () => this.end());
      };
      this.timer = setTimeout(() => { p.destroy(); this.end('Slow connection. Trying again…'); }, 4500);
      if (p.open) setTimeout(go, 0); else p.once('open', go);
    }
    get bufferedAmount() { return this.c && this.c.dataChannel ? this.c.dataChannel.bufferedAmount : 0; }
    send(b) { try { this.c.send(b); } catch (e) { this.end(); } }
    end(why) { if (this.readyState === 3) return; this.readyState = 3; clearTimeout(this.timer); clearInterval(this.timer); if (this.c) try { this.c.close(); } catch (e) {} if (why) say(why); setTimeout(() => this.onclose && this.onclose(), why ? 1500 : 0); }
  }
  // only the remote's own link to the drone is replaced; PeerJS keeps the real WebSocket for its introductions
  const Real = window.WebSocket;
  window.WebSocket = new Proxy(Real, { construct: (T, args) => args[0] === 'ws://' + location.host + '/ws' ? new Link() : new T(...args) });
  addEventListener('pagehide', () => { try { peer.destroy(); } catch (e) {} });
  addEventListener('pageshow', e => { if (e.persisted) location.reload(); });
})();
