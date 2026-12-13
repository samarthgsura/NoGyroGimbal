// Checks the rev B kinematics: the IK levels the payload exactly through the nested joints, and the
// IMU model reads 1 g along +Z when still and level.
const SF = require('../src/engine.js');
let worst = 0;
for (let bp = -30; bp <= 30; bp += 5) for (let br = -30; br <= 30; br += 5) for (const [tp, tr] of [[0, 0], [10, -5]]) {
  const j = SF.levelingIK(br, bp, tr, tp);
  const R = SF.mm(SF.mm(SF.fromEuler(bp, br), SF.rx(j.r * Math.PI / 180)), SF.ry(j.p * Math.PI / 180));
  const e = SF.eulerOf(R); worst = Math.max(worst, Math.abs(e.p - tp), Math.abs(e.r - tr));
}
console.log('IK through R_base*Rx(roll)*Ry(pitch): worst error', worst.toExponential(2), 'deg over base +-30 deg');
const s = new SF.Sim({ seed: 3, params: { dist: { mode: 'none' } } }); s.run(200);
console.log('still and level: payload IMU f =', s.sense.pay.f.map(v => v.toFixed(4)).join(' '), 'g; joint torques: gravity roll', (s.tau.gr * 1000).toFixed(2), 'N mm, pitch', (s.tau.gp * 1000).toFixed(2), 'N mm');
process.exit(worst < 1e-6 ? 0 : 1);
