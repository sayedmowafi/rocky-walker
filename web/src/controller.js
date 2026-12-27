// Rocky's walking controller, ported from rocky/gait/generator.py and rocky/motion/controller.py.
// Units: metres, radians, seconds. tests/controller.test.js checks it against the Python version.
const SETTLE_TOL = 0.002
const RAD = Math.PI / 180
const N = 5
const clip = (v, lo, hi) => Math.min(hi, Math.max(lo, v))
const round12 = (v) => Math.round(v * 1e12) / 1e12
const mod1 = (v) => ((v % 1) + 1) % 1

export function legIK([x, y, z], leg) {
  const r = Math.hypot(x, y) - leg.coxa
  const c3 = (r * r + z * z - leg.femur ** 2 - leg.tibia ** 2) / (2 * leg.femur * leg.tibia)
  if (Math.abs(c3) > 1) return null
  const t3 = -Math.acos(c3)
  const t2 = Math.atan2(z, r) - Math.atan2(leg.tibia * Math.sin(t3), leg.femur + leg.tibia * Math.cos(t3))
  return [Math.atan2(y, x), t2, t3]
}

export class WalkController {
  constructor(spec, gait = 'wave') {
    this.leg = { coxa: spec.leg.coxa_mm / 1e3, femur: spec.leg.femur_mm / 1e3, tibia: spec.leg.tibia_mm / 1e3 }
    this.mountR = spec.body.mount_radius_mm / 1e3
    this.height = spec.gait.body_height_mm / 1e3
    this.stepHeight = spec.gait.step_height_mm / 1e3
    this.maxStride = spec.gait.max_stride_mm / 1e3
    this.period = spec.gait.period_s
    this.duties = spec.gait.duty_factor
    this.maxLin = spec.motion.max_linear_accel_mps2
    this.maxAng = spec.motion.max_angular_accel_dps2 * RAD
    this.maxSpeed = spec.max_speed_dps * RAD
    this.limits = ['coxa_deg', 'femur_deg', 'tibia_deg'].map((k) => spec.limits[k].map((d) => d * RAD))
    const s = spec.gait.stance_radius_mm / 1e3
    this.yaws = Array.from({ length: N }, (_, i) => (2 * Math.PI * i) / N)
    this.neutral = this.yaws.map((a) => [s * Math.cos(a), s * Math.sin(a), -this.height])
    this.offsets = Array.from({ length: N }, (_, i) => ((2 * i) % N) / N)
    this.reset()
    this.setGait(gait)
  }

  // Back to the neutral stance, standing still.
  reset() {
    this.cmd = [0, 0, 0]
    this.feet = this.neutral.map((p) => [...p])
    this.liftoff = this.neutral.map((p) => [...p])
    this.swinging = Array(N).fill(false)
    this.idle = true
    this.angles = this.feet.flatMap((f, i) => legIK(this.toLeg(f, i), this.leg))
  }

  setGait(gait) {
    this.gait = gait
    this.duty = this.duties[gait]
    this.swing = round12(1 - this.duty)
    this.resetPhase()
  }

  local(i, phase) {
    const l = round12(mod1(phase - this.offsets[i]))
    return l >= 1 ? 0 : l
  }

  resetPhase() {
    this.phase = 0
    this.prev = this.offsets.map((_, i) => this.local(i, 0) || 1)
  }

  toLeg([x, y, z], i) {
    const c = Math.cos(this.yaws[i])
    const s = Math.sin(this.yaws[i])
    const dx = x - this.mountR * c
    const dy = y - this.mountR * s
    return [c * dx + s * dy, -s * dx + c * dy, z]
  }

  // Slow a command down until no leg needs a stride longer than it can take.
  clamp([vx, vy, wz]) {
    const stance = this.duty * this.period
    const longest = Math.max(...this.neutral.map((n) => Math.hypot(vx - wz * n[1], vy + wz * n[0]))) * stance
    const k = longest > this.maxStride ? this.maxStride / longest : 1
    return [vx * k, vy * k, wz * k]
  }

  ramp(dt, target) {
    let dx = target[0] - this.cmd[0]
    let dy = target[1] - this.cmd[1]
    const n = Math.hypot(dx, dy)
    const lim = this.maxLin * dt
    if (n > lim) {
      dx *= lim / n
      dy *= lim / n
    }
    const dw = clip(target[2] - this.cmd[2], -this.maxAng * dt, this.maxAng * dt)
    return [this.cmd[0] + dx, this.cmd[1] + dy, this.cmd[2] + dw]
  }

  planFeet(dt) {
    const [vx, vy, wz] = this.clamp(this.cmd)
    const zero = Math.abs(vx) < 1e-6 && Math.abs(vy) < 1e-6 && Math.abs(wz) < 1e-6
    const off = (i) => Math.hypot(this.feet[i][0] - this.neutral[i][0], this.feet[i][1] - this.neutral[i][1])
    if (zero && !this.swinging.some(Boolean) && this.feet.every((_, i) => off(i) <= SETTLE_TOL)) {
      this.idle = true
      return
    }
    if (this.idle) {
      this.idle = false
      this.resetPhase()
    }
    this.phase = mod1(this.phase + dt / this.period)
    const half = (this.duty * this.period) / 2
    const [ct, st] = [Math.cos(wz * half), Math.sin(wz * half)]
    const [cs, ss] = [Math.cos(-wz * dt), Math.sin(-wz * dt)]
    for (let i = 0; i < N; i++) {
      const l = this.local(i, this.phase)
      const n = this.neutral[i]
      const tx = ct * n[0] - st * n[1] + vx * half
      const ty = st * n[0] + ct * n[1] + vy * half
      if (l < this.prev[i] && l < this.swing && !this.swinging[i] && !(zero && off(i) <= SETTLE_TOL)) {
        this.swinging[i] = true
        this.liftoff[i] = [...this.feet[i]]
      }
      if (this.swinging[i] && l >= this.swing) {
        this.feet[i] = [tx, ty, -this.height]
        this.swinging[i] = false
      } else if (this.swinging[i]) {
        const u = l / this.swing
        const e = u * u * (3 - 2 * u)
        const [lx, ly] = this.liftoff[i]
        this.feet[i] = [lx + (tx - lx) * e, ly + (ty - ly) * e, -this.height + this.stepHeight * Math.sin(Math.PI * u)]
      } else {
        const [x, y] = this.feet[i]
        this.feet[i] = [cs * x - ss * y - vx * dt, ss * x + cs * y - vy * dt, -this.height]
      }
      this.prev[i] = l
    }
  }

  // One control step. `target` is [vx, vy, wz] in the body frame; returns the command really used.
  tick(dt, target) {
    this.cmd = this.ramp(dt, this.clamp(target))
    this.planFeet(dt)
    const step = this.maxSpeed * dt
    for (let i = 0; i < N; i++) {
      const a = legIK(this.toLeg(this.feet[i], i), this.leg)
      if (!a) continue
      for (let j = 0; j < 3; j++) {
        const k = i * 3 + j
        const want = clip(a[j], ...this.limits[j])
        this.angles[k] += clip(want - this.angles[k], -step, step)
      }
    }
    return this.cmd
  }
}
