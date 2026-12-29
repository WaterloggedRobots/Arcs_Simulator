/* How this phone is turned, for the gyro button of the jog panels (phone.html and app.html; PhoneHost.Page puts this in). The browser gives the
   phone's angles over the ground; `turn()` gives how it has turned since `zero()`, about the robot base's axes: whoever holds the phone looks
   along the base's X, as with the sticks (up = X+), whichever way the room lies. */
const gyro = (() => {
  const mul = (a, b) => [a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2], a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]];
  const inv = q => [q[0], -q[1], -q[2], -q[3]], about = (i, deg) => { const q = [Math.cos(deg * Math.PI / 360), 0, 0, 0]; q[i] = Math.sin(deg * Math.PI / 360); return q; };
  let q = null, ref = null, face = null, heard = null, at = 0;
  const hear = e => { if (e.alpha == null || e.beta == null || e.gamma == null) return; q = mul(about(3, e.alpha), mul(about(1, e.beta), about(2, e.gamma))); at = performance.now(); if (heard) heard(); };
  return {
    /** Starts listening: '' or why it can't. Call it from a tap: an iPhone asks. */
    async start() {
      const E = window.DeviceOrientationEvent; if (!E) return 'This phone has no gyro';
let no = false; if (E.requestPermission) { try { no = await E.requestPermission() !== 'granted'; } catch { no = true; } }
      q = ref = null; addEventListener('deviceorientation', hear);
      await new Promise(ok => { heard = ok; setTimeout(ok, 1500); }); heard = null;
      if (q) return ''; removeEventListener('deviceorientation', hear); return no ? 'The gyro is not allowed for this page' : 'This phone has no gyro';
    },
    stop() { removeEventListener('deviceorientation', hear); q = ref = null; },
    /** From here on. `drawnTurned`: the page is drawn a quarter turn clockwise on an upright screen. */
    zero(drawnTurned) {
      ref = q; if (!q) return;
      const a = ((screen.orientation ? screen.orientation.angle : window.orientation || 0) + (drawnTurned ? 90 : 0)) * Math.PI / 180;
      const f = mul(mul(q, [0, Math.sin(a), Math.cos(a), -1]), inv(q));   // up on the screen and into it: level or upright, one of the two points forwards
      face = about(3, Math.atan2(f[2], f[1]) * 180 / Math.PI);
    },
    /** w, x, y, z, or null without a fresh reading. */
    turn() { return q && ref && performance.now() - at < 1000 ? mul(inv(face), mul(mul(q, inv(ref)), face)).map(v => +v.toFixed(6)) : null; },
  };
})();
