// Shared by the game screen and the phone: how the two find a direct path to each other.
'use strict';
const FLY_NET = { debug: 0, config: { iceServers: [{ urls: ['stun:stun.l.google.com:19302', 'stun:stun.cloudflare.com:3478'] }] } };
// Browsers hide local addresses behind names ending in ".local". Where such a name cannot be looked up, the lookup blocks every
// address after it for many seconds. So those names wait a moment, and the addresses that work everywhere go first.
if (window.RTCPeerConnection) {
  const add = RTCPeerConnection.prototype.addIceCandidate;
  RTCPeerConnection.prototype.addIceCandidate = function (c) {
    if (!c || !/\.local /.test(c.candidate || '')) return add.apply(this, arguments);
    setTimeout(() => { if (this.signalingState !== 'closed') add.call(this, c).catch(() => {}); }, 1200); return Promise.resolve();
  };
}
