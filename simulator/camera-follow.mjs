// World-space metres, Y up. Move the orbit target and the camera by the
// same delta so the viewer keeps their chosen angle, distance and pan.
export class CameraFollow {
  constructor({radius = .032, heightBand = .018, snapDistance = .32} = {}) {
    this.radius = radius;
    this.heightBand = heightBand;
    this.snapDistance = snapDistance;
    this.time = null;
    this.anchor = {x: 0, y: 0, z: 0};
    this.filtered = {...this.anchor};
    this.lastSample = {...this.anchor};
    this.delta = {...this.anchor};
  }

  reset(x, y, z, time) {
    Object.assign(this.anchor, {x, y, z});
    Object.assign(this.filtered, this.anchor);
    Object.assign(this.lastSample, this.anchor);
    this.time = time;
  }

  update(x, y, z, time) {
    const {anchor, filtered, lastSample, delta} = this;
    delta.x = delta.y = delta.z = 0;
    if (this.time === null) {
      this.reset(x, y, z, time);
      return delta;
    }
    // A large discontinuity is a new run or a jump on the replay timeline.
    if (Math.hypot(x - lastSample.x, y - lastSample.y, z - lastSample.z) > this.snapDistance) {
      delta.x = x - anchor.x;
      delta.y = y - anchor.y;
      delta.z = z - anchor.z;
      this.reset(x, y, z, time);
      return delta;
    }
    const dt = Math.max(0, Math.min(time - this.time, .15));
    this.time = time;
    lastSample.x = x; lastSample.y = y; lastSample.z = z;

    // Filter gait oscillations before deciding whether the dog has actually
    // left the quiet region. A sustained climb can still raise the framing.
    const horizontal = -Math.expm1(-dt / .18);
    const vertical = -Math.expm1(-dt / .40);
    filtered.x += (x - filtered.x) * horizontal;
    filtered.z += (z - filtered.z) * horizontal;
    filtered.y += (y - filtered.y) * vertical;
    const dx = filtered.x - anchor.x, dz = filtered.z - anchor.z;
    const distance = Math.hypot(dx, dz);
    const gain = distance > this.radius ? 1 - this.radius / distance : 0;
    const ease = -Math.expm1(-dt / .14);
    delta.x = dx * gain * ease;
    delta.z = dz * gain * ease;
    const dy = filtered.y - anchor.y;
    delta.y = Math.sign(dy) * Math.max(0, Math.abs(dy) - this.heightBand) * ease;
    anchor.x += delta.x; anchor.y += delta.y; anchor.z += delta.z;
    return delta;
  }
}
