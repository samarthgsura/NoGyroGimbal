// Headless run of the SIL verification suite (node tests/run_tests.js)
const SF = require('../src/engine.js');
let fails = 0;
const t0 = Date.now();
SF.TESTS.forEach((T, i) => {
  const a = Date.now(), r = T.run();
  if (!r.pass) fails++;
  console.log(`${String(i + 1).padStart(2)} ${r.pass ? 'PASS' : 'FAIL'}  ${T.name.padEnd(28)} ${r.metrics}  (${Date.now() - a} ms)`);
});
// determinism: same seed twice gives identical results
const run = () => { const s = new SF.Sim({ seed: 9, params: { dist: { mode: 'turbulence', mag: 10, freq: 0.7 } } }); s.run(3000); return [s.pay.p, s.pay.r, s.fusP.pitch]; };
const x = run(), y = run();
const det = x.every((v, i) => v === y[i]);
console.log('determinism:', det ? 'identical' : 'DIFFERENT', x.map(v => v.toFixed(6)).join(' '));
// default interactive scenario
const s = new SF.Sim({ seed: 1 }); s.run(5000);
console.log('default sine 12 deg 0.5 Hz after 10 s: state', s.state, 'payload', s.pay.p.toFixed(2), s.pay.r.toFixed(2));
console.log(`${SF.TESTS.length - fails}/${SF.TESTS.length} passed, ${Date.now() - t0} ms`);
process.exit(fails || !det ? 1 : 0);
