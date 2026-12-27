// The browser's walking controller must give the same joint angles as the Python one.
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import { WalkController } from '../src/controller.js'

const read = (p) => JSON.parse(readFileSync(new URL(p, import.meta.url)))
const spec = read('../public/spec.json')
const ref = read('./walk.json')

for (const gait of ['wave', 'star']) {
  test(`${gait} gait matches Python`, () => {
    const c = new WalkController(spec, gait)
    let worst = 0
    let tick = 0
    ref[gait].forEach((frame, k) => {
      for (; tick < Math.round((k * 100) / 30); ) {
        tick++
        const t = tick * 0.01 - 1
        c.tick(0.01, t <= 1e-12 || t >= 5 ? [0, 0, 0] : [0.03, 0.02, 0.1])
      }
      frame.forEach((a, j) => (worst = Math.max(worst, Math.abs(a - c.angles[j]))))
    })
    assert.ok(worst < 1e-4, `worst joint error ${worst} rad`)
  })
}
