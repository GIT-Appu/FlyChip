// Flies the compiled game engine round the course with a scripted pilot: 20 random drones of each kind.
const lines = [];
require('../dist/engine.js')({ print: t => lines.push(t) }).then(E => {
  for (const tri of [0, 1]) E.ccall('fly_test', 'number', ['number', 'number', 'number'], [tri, 20, 400]);
  console.log(lines.join('\n'));
  const r = lines.filter(l => / motors: /.test(l)).map(l => l.match(/(\d+)\/20 finished the course, (\d+) crashed/));
  if (r.length !== 2 || r.some(m => +m[1] < 18 || +m[2] > 0)) { console.error('FAILED'); process.exit(1); }
});
