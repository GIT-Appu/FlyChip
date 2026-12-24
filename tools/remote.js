// Makes dist/fly.html: the chip's own remote page, byte for byte, with three script tags added before its first script.
const fs = require('fs'), page = fs.readFileSync('remote/remote.html', 'utf8'), at = page.indexOf('<script>');
if (at < 0 || page.indexOf('new WebSocket(') < at) throw new Error('remote.html has changed: check phone.js');
const peer = fs.readFileSync('web/index.html', 'utf8').match(/<script src="[^"]*peerjs[^>]*><\/script>/)[0];
fs.writeFileSync('dist/fly.html', page.slice(0, at) + peer + '<script src="net.js"></script><script src="phone.js"></script>\n' + page.slice(at));
