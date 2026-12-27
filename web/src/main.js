import './style.css'
import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import { toCreasedNormals } from 'three/addons/utils/BufferGeometryUtils.js'
import { WalkController } from './controller.js'

const $ = (s) => document.querySelector(s)
const TICK = 0.01
const FPS = 30

const PARTS = { shell: 'Shell', chassis: 'Body', legs: 'Legs', covers: 'Leg covers', feet: 'Feet', kit: 'First aid box' }
const PRESETS = {
  'Printed black': ['#26292b', '#1f2224', '#1f2224', '#26292b', '#151617', '#1f8a4c'],
  Rock: ['#7d6a55', '#4b423a', '#5a4d41', '#6f5e4c', '#2c2825', '#1f8a4c'],
  'Show covers': ['#26292b', '#1f2224', '#1f2224', '#3f7fc4', '#151617', '#1f8a4c'],
  Blue: ['#e6e8e4', '#1f4f9e', '#1f4f9e', '#e6e8e4', '#1b1d1f', '#1f8a4c'],
  Sandstone: ['#c9a676', '#8a6a48', '#3a3532', '#c9a676', '#1f1d1b', '#1f8a4c'],
}
const COVERS = { hip: 'Hip', thigh: 'Thigh', knee: 'Knee caps', shin: 'Shin' }
const DRIVES = { stand: ['Stand', [0, 0, 0]], walk: ['Walk', [1, 0, 0]], diagonal: ['Walk diagonally', [0.7, 0.7, 0]], spin: ['Turn in place', [0, 0, 1]] }
const CLIPS = { dance: 'Dance', 'ring-ripple': 'Ring ripple', 'star-step': 'Star step', 'rock-mode': 'Rock mode', 'rest-mode': 'Sit and rest' }

// ---------- saved look ----------
const look = { kit: true, design: 'enclosed', covers: Object.keys(COVERS), colours: PRESETS['Printed black'].slice() }
function readLook(q) {
  const p = new URLSearchParams(q)
  if (['open', 'enclosed', 'xray'].includes(p.get('legs'))) look.design = p.get('legs')
  if (p.has('covers')) look.covers = p.get('covers').split('.').filter((c) => c in COVERS)
  if (p.has('kit')) look.kit = p.get('kit') === '1'
  const c = (p.get('colours') || '').split('.').map((h) => '#' + h)
  if (c.length === 5) c.push(look.colours[5]) // links from before the first aid box
  if (c.length === 6 && c.every((h) => /^#[0-9a-f]{6}$/i.test(h))) look.colours = c
}
const writeLook = () =>
  new URLSearchParams({ kit: look.kit ? '1' : '0', legs: look.design, covers: look.covers.join('.'), colours: look.colours.map((h) => h.slice(1)).join('.') }).toString()
const saveLook = () => {
  try {
    localStorage.setItem('look', writeLook())
  } catch {}
}
try {
  readLook(location.hash.slice(1) || localStorage.getItem('look') || '')
} catch {}

// ---------- scene ----------
const canvas = $('#view')
let renderer
try {
  renderer = new THREE.WebGLRenderer({ canvas, antialias: true })
} catch (e) {
  $('#status').textContent = 'This browser can’t show 3D. Turn on hardware acceleration, or try another browser.'
  throw e
}
renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
renderer.shadowMap.enabled = true
renderer.toneMapping = THREE.NeutralToneMapping
renderer.toneMappingExposure = 1
const scene = new THREE.Scene()
scene.background = new THREE.Color('#cfd8d6')
scene.fog = new THREE.Fog('#cfd8d6', 1.6, 4.5)
scene.environment = new THREE.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), 0.04).texture
scene.environmentIntensity = 0.42
const camera = new THREE.PerspectiveCamera(36, 1, 0.01, 20)
const controls = new OrbitControls(camera, canvas)
Object.assign(controls, { enableDamping: true, dampingFactor: 0.08, minDistance: 0.12, maxDistance: 2.5, maxPolarAngle: Math.PI * 0.96, zoomToCursor: true })

const sun = new THREE.DirectionalLight('#fff1dc', 2.6)
sun.castShadow = true
sun.shadow.mapSize.set(2048, 2048)
Object.assign(sun.shadow.camera, { left: -0.45, right: 0.45, top: 0.45, bottom: -0.45, near: 0.1, far: 3 })
sun.shadow.normalBias = 0.0015
sun.shadow.radius = 5
const rim = new THREE.DirectionalLight('#cfe6ff', 1.3)
scene.add(sun, sun.target, rim, rim.target, new THREE.HemisphereLight('#ffffff', '#aebbb7', 0.7))

function floorTexture() {
  const c = Object.assign(document.createElement('canvas'), { width: 256, height: 256 })
  const g = c.getContext('2d')
  g.fillStyle = '#d3dcda'
  g.fillRect(0, 0, 256, 256)
  g.strokeStyle = '#b3c0bc'
  g.lineWidth = 3
  g.strokeRect(0, 0, 256, 256)
  const t = new THREE.CanvasTexture(c)
  t.wrapS = t.wrapT = THREE.RepeatWrapping
  t.repeat.set(120, 120) // 10 cm squares
  t.anisotropy = renderer.capabilities.getMaxAnisotropy()
  t.colorSpace = THREE.SRGBColorSpace
  return t
}
const floor = new THREE.Mesh(new THREE.PlaneGeometry(12, 12), new THREE.MeshStandardMaterial({ map: floorTexture(), roughness: 0.95, envMapIntensity: 0.6 }))
floor.rotation.x = -Math.PI / 2
floor.receiveShadow = true
scene.add(floor)

const plastic = () => new THREE.MeshStandardMaterial({ roughness: 0.52, metalness: 0 })
const mats = {
  shell: plastic(), chassis: plastic(), legs: plastic(), covers: plastic(), feet: new THREE.MeshStandardMaterial({ roughness: 0.85 }), kit: plastic(),
  white: new THREE.MeshStandardMaterial({ color: '#f4f4ef', roughness: 0.8 }),
  plaster: new THREE.MeshStandardMaterial({ color: '#d9a27c', roughness: 0.8 }),
  wipes: new THREE.MeshStandardMaterial({ color: '#4f8fd0', roughness: 0.6 }),
  servos: new THREE.MeshStandardMaterial({ color: '#4a4f52', roughness: 0.6 }),
  metal: new THREE.MeshStandardMaterial({ color: '#c6cacc', roughness: 0.3, metalness: 0.9 }),
  electronics: new THREE.MeshStandardMaterial({ color: '#3d7a5a', roughness: 0.6 }),
  cables: new THREE.MeshStandardMaterial({ color: '#f07a1c', roughness: 0.5 }),
}

// ---------- robot ----------
const world = new THREE.Group() // z up, like the CAD
world.rotation.x = -Math.PI / 2
const torso = new THREE.Group()
torso.matrixAutoUpdate = false
world.add(torso)
scene.add(world)
const joints = []
const coverMeshes = []
const cableMeshes = []
const lifted = new THREE.Group() // shell, cap and first aid box come off together
const kit = new THREE.Group()
const lid = new THREE.Group()
const KIT_MATS = { kit_base: 'kit', kit_lid: 'kit', kit_cross: 'white', kit_white: 'white', kit_plaster: 'plaster', kit_blue: 'wipes', kit_metal: 'metal' }
let cap
let lidOpen = 0

function buildRobot(gltf, spec) {
  const segs = {}
  gltf.scene.traverse((o) => {
    if (!o.isMesh) return
    const [seg, slot] = (o.name.includes('__') ? o.name : o.parent.name).split('__')
    const geo = toCreasedNormals(o.geometry, slot === 'shell' || slot === 'cap' ? 0.02 : 0.55)
    ;(segs[seg] ||= []).push([slot, geo])
  })
  const fill = (group, seg) => {
    for (const [slot, geo] of segs[seg] || []) {
      const cover = slot.startsWith('cover_')
      const m = new THREE.Mesh(geo, mats[cover ? 'covers' : slot === 'cap' ? 'shell' : KIT_MATS[slot] || slot])
      m.castShadow = m.receiveShadow = true
      if (cover) {
        m.userData.cover = slot.slice(6)
        coverMeshes.push(m)
      } else if (slot === 'cables') cableMeshes.push(m)
      if (slot === 'cap') cap = m
      const home = slot === 'shell' || slot === 'cap' ? lifted : slot === 'kit_lid' || slot === 'kit_cross' ? lid : slot in KIT_MATS ? kit : group
      home.add(m)
    }
  }
  const mm = (v) => v / 1000
  lid.position.set(...spec.kit_hinge_mm.map(mm))
  torso.add(lifted.add(kit.add(lid)))
  fill(torso, 'torso')
  for (let i = 0; i < 5; i++) {
    const yaw = (2 * Math.PI * i) / 5
    const mount = new THREE.Group()
    mount.position.set(mm(spec.body.mount_radius_mm) * Math.cos(yaw), mm(spec.body.mount_radius_mm) * Math.sin(yaw), 0)
    mount.rotation.z = yaw
    const [coxa, femur, tibia] = [new THREE.Group(), new THREE.Group(), new THREE.Group()]
    femur.position.x = mm(spec.leg.coxa_mm)
    tibia.position.x = mm(spec.leg.femur_mm)
    fill(mount, 'leg_static')
    fill(coxa, 'coxa')
    fill(femur, 'femur')
    fill(tibia, 'tibia')
    torso.add(mount.add(coxa.add(femur.add(tibia))))
    joints.push(coxa, femur, tibia)
  }
}

function applyAngles(a) {
  for (let j = 0; j < 15; j++) {
    if (j % 3 === 0) joints[j].rotation.z = a[j]
    else joints[j].rotation.y = -a[j]
  }
}

function applyLook() {
  Object.keys(PARTS).forEach((k, i) => mats[k].color.set(look.colours[i]))
  const xray = look.design === 'xray'
  const on = look.design !== 'open'
  Object.assign(mats.covers, { transparent: xray, opacity: xray ? 0.24 : 1, depthWrite: !xray })
  mats.covers.needsUpdate = true
  for (const m of coverMeshes) {
    m.visible = on && look.covers.includes(m.userData.cover)
    m.castShadow = !xray
  }
  for (const m of cableMeshes) m.visible = on
  kit.visible = look.kit
  cap.visible = !look.kit
}

// ---------- motion ----------
let ctl, moves, spec
const base = { x: 0, y: 0, yaw: 0 } // where Rocky stands
let mode = 'stand' // a DRIVES or CLIPS key, or 'drive' while steering by hand
let pending = null
let clipT = 0
let paused = false
let speed = 1
let acc = 0
const pad = [0, 0]
let turnHeld = 0
const keys = new Set()
const shown = { m: new THREE.Matrix4(), a: null } // pose on screen, for blending between moves
let blend = 1
const from = { p: new THREE.Vector3(), q: new THREE.Quaternion(), a: [] }
const S1 = new THREE.Vector3(1, 1, 1)

const isClip = (m) => m in CLIPS
function startBlend() {
  shown.m.decompose(from.p, from.q, new THREE.Vector3())
  from.a = shown.a.slice()
  blend = 0
}
function setMode(m) {
  if (m === mode && !pending) return
  if (isClip(m) && !isClip(mode) && !ctl.idle) {
    pending = m // finish the step first, so no planted foot slides
    mode = 'stand'
  } else {
    pending = null
    if (isClip(m) || isClip(mode)) {
      startBlend()
      ctl.reset()
      clipT = 0
    }
    mode = m
  }
  paintMoves()
}

function heldCommand() {
  let f = pad[1]
  let s = pad[0]
  if (keys.has('w') || keys.has('arrowup')) f += 1
  if (keys.has('s') || keys.has('arrowdown')) f -= 1
  if (keys.has('d') || keys.has('arrowright')) s += 1
  if (keys.has('a') || keys.has('arrowleft')) s -= 1
  const w = turnHeld + (keys.has('q') ? 1 : 0) - (keys.has('e') ? 1 : 0)
  return f || s || w ? [f, s, Math.max(-1, Math.min(1, w))] : null
}

const dir = new THREE.Vector3()
function command() {
  const max = spec.gait.max_stride_mm / 1e3 / (ctl.duty * ctl.period)
  const maxW = max / (spec.gait.stance_radius_mm / 1e3)
  const held = heldCommand()
  if (held) {
    // "forward" is away from the camera: Rocky has no front
    if (mode !== 'drive') setMode('drive')
    camera.getWorldDirection(dir)
    const h = Math.atan2(-dir.z, dir.x) - base.yaw
    const n = Math.max(1, Math.hypot(held[0], held[1]))
    const [f, s] = [(held[0] / n) * max, (held[1] / n) * max]
    return [f * Math.cos(h) + s * Math.sin(h), f * Math.sin(h) - s * Math.cos(h), held[2] * maxW]
  }
  if (mode === 'drive') setMode('stand')
  const c = DRIVES[mode]?.[1] || [0, 0, 0]
  return [c[0] * max * 0.9, c[1] * max * 0.9, c[2] * maxW * 0.9]
}

const T = new THREE.Matrix4()
const B = new THREE.Matrix4()
const P = new THREE.Vector3()
const Q = new THREE.Quaternion()
const A = new THREE.Matrix4()
const pa = new THREE.Vector3()
const pb = new THREE.Vector3()
const qa = new THREE.Quaternion()
const qb = new THREE.Quaternion()
const poseOf = (f, m) => m.set(f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8], f[9], f[10], f[11], 0, 0, 0, 1)
const mix = (a, b, t) => a.map((v, i) => v + (b[i] - v) * t)

function update(dt) {
  const simDt = paused ? 0 : dt * speed
  let angles
  const cmd = command()
  B.makeRotationZ(base.yaw).setPosition(base.x, base.y, 0)
  if (isClip(mode)) {
    const c = moves[mode]
    clipT = (clipT + simDt) % ((c.length - 1) / FPS)
    const k = Math.floor(clipT * FPS)
    const u = clipT * FPS - k
    poseOf(c[k], A).decompose(pa, qa, S1)
    poseOf(c[k + 1], A).decompose(pb, qb, S1)
    T.compose(pa.lerp(pb, u), qa.slerp(qb, u), S1).premultiply(B)
    angles = mix(c[k].slice(12), c[k + 1].slice(12), u)
  } else {
    for (acc += simDt; acc >= TICK; acc -= TICK) {
      const [vx, vy, wz] = ctl.tick(TICK, cmd)
      base.yaw += wz * TICK
      base.x += (Math.cos(base.yaw) * vx - Math.sin(base.yaw) * vy) * TICK
      base.y += (Math.sin(base.yaw) * vx + Math.cos(base.yaw) * vy) * TICK
    }
    T.makeRotationZ(base.yaw).setPosition(base.x, base.y, ctl.height)
    angles = ctl.angles.slice()
    if (pending && ctl.idle) setMode(pending)
  }
  if (blend < 1) {
    blend = Math.min(1, blend + dt / 0.5)
    const e = blend * blend * (3 - 2 * blend)
    T.decompose(P, Q, S1)
    T.compose(from.p.clone().lerp(P, e), from.q.clone().slerp(Q, e), S1)
    angles = mix(from.a, angles, e)
  }
  const want = $('#kitOpen').checked ? 1.92 : 0
  lidOpen += (want - lidOpen) * (calm.matches ? 1 : 1 - Math.exp(-dt * 7))
  lid.rotation.x = -lidOpen
  shown.m.copy(T)
  shown.a = angles
  torso.matrix.copy(T)
  torso.matrixWorldNeedsUpdate = true
  applyAngles(angles)
}

// ---------- camera ----------
const lastBase = new THREE.Vector3()
function follow() {
  const now = new THREE.Vector3(base.x, 0, -base.y)
  const d = now.clone().sub(lastBase)
  camera.position.add(d)
  controls.target.add(d)
  lastBase.copy(now)
  sun.target.position.copy(now)
  sun.position.set(now.x + 0.7, 1.3, now.z + 0.55)
  rim.target.position.copy(now)
  rim.position.set(now.x - 0.9, 0.7, now.z - 1)
  // slide the floor along in whole squares so it never runs out
  floor.position.set(Math.round(now.x * 10) / 10, 0, Math.round(now.z * 10) / 10)
}
const calm = matchMedia('(prefers-reduced-motion: reduce)')
const narrow = matchMedia('(max-width: 760px)')
function resetView() {
  controls.target.set(base.x, 0.07, -base.y)
  camera.position.set(base.x + 0.52, 0.42, -base.y + 0.78).sub(controls.target).multiplyScalar(narrow.matches ? 2 : 1).add(controls.target)
  controls.update()
}
function lookInside() {
  if (!look.kit) {
    look.kit = true
    paintLook()
  }
  $('#kitOpen').checked = true
  // the lid is hinged on the body's +y side, so look from -y and above
  const c = new THREE.Vector3(base.x, 0.18, -base.y)
  const a = base.yaw - Math.PI / 2 + 0.4
  controls.target.copy(c)
  camera.position.set(Math.cos(a) * 0.27, 0.3, -Math.sin(a) * 0.27).multiplyScalar(narrow.matches ? 1.75 : 1.3).add(c)
  controls.update()
}
function resize() {
  const [w, h] = [innerWidth, innerHeight]
  renderer.setSize(w, h, false)
  camera.aspect = w / h
  // keep Rocky centred in the space the panel leaves free
  if (narrow.matches) camera.setViewOffset(w, h, 0, 100, w, h)
  else camera.setViewOffset(w, h, 150, 0, w, h)
  camera.updateProjectionMatrix()
}

// ---------- controls ----------
const press = (box, v) => box.querySelectorAll('[data-v]').forEach((b) => b.setAttribute('aria-pressed', b.dataset.v === v))
const chip = (box, v, text, fn) => {
  const b = Object.assign(document.createElement('button'), { textContent: text, onclick: fn })
  b.dataset.v = v
  box.append(b)
}
const paintMoves = () => press($('#moves'), pending || mode)

function paintLook() {
  press($('#design'), look.design)
  $('#covers').toggleAttribute('data-off', look.design === 'open')
  document.querySelectorAll('#covers input').forEach((i) => {
    i.checked = look.covers.includes(i.value)
    i.disabled = look.design === 'open'
  })
  document.querySelectorAll('#parts input').forEach((i, k) => (i.value = look.colours[k]))
  const name = Object.keys(PRESETS).find((k) => PRESETS[k].join() === look.colours.join())
  press($('#presets'), name)
  const grams = look.design === 'open' ? 0 : look.covers.reduce((n, c) => n + spec.cover_grams_per_leg[c] * 5, 0)
  const total = spec.total_kg + (grams + (look.kit ? spec.kit_grams : 0)) / 1000
  const extra = grams ? `These covers add about ${Math.round(grams / 10) * 10} g. ` : ''
  $('#weight').textContent = `${extra}Rocky weighs about ${total.toFixed(2)} kg like this. In simulation the steady walk stays within the safe motor limit up to 2.82 kg.`
  $('#kitOn').checked = look.kit
  $('#kitOpen').disabled = !look.kit
  $('#kitInfo').textContent = `The box replaces the shell's centre cap and bolts down through the shell's own screw holes. It holds a bandage, gauze, plasters, wipes, gloves and small scissors, and adds about ${Math.round(spec.kit_grams / 10) * 10} g and 4 cm of height.`
  applyLook()
  saveLook()
}

function buildUI() {
  for (const [k, [t]] of Object.entries(DRIVES)) chip($('#moves'), k, t, () => setMode(k))
  for (const [k, t] of Object.entries(CLIPS)) chip($('#moves'), k, t, () => setMode(k))
  for (const k of Object.keys(PRESETS))
    chip($('#presets'), k, k, () => {
      look.colours = PRESETS[k].slice()
      paintLook()
    })
  for (const [k, t] of Object.entries(COVERS)) {
    const l = Object.assign(document.createElement('label'), { className: 'check' })
    const i = Object.assign(document.createElement('input'), { type: 'checkbox', value: k })
    i.onchange = () => {
      look.covers = Object.keys(COVERS).filter((c) => (c === k ? i.checked : look.covers.includes(c)))
      paintLook()
    }
    l.append(i, t)
    $('#covers').append(l)
  }
  Object.values(PARTS).forEach((t, k) => {
    const l = Object.assign(document.createElement('label'), { className: 'part', textContent: t })
    const i = Object.assign(document.createElement('input'), { type: 'color' })
    i.oninput = () => {
      look.colours[k] = i.value
      paintLook()
    }
    l.append(i)
    $('#parts').append(l)
  })
  $('#design').onclick = (e) => {
    if (!e.target.dataset.v) return
    look.design = e.target.dataset.v
    paintLook()
  }
  $('#gait').onclick = (e) => {
    if (!e.target.dataset.v) return
    ctl.setGait(e.target.dataset.v)
    ctl.swinging.fill(false)
    press($('#gait'), ctl.gait)
  }
  $('#speed').oninput = (e) => {
    speed = +e.target.value
    $('#speedOut').textContent = `${speed}×`
  }
  $('#pause').onclick = () => {
    paused = !paused
    $('#pause').textContent = paused ? 'Resume' : 'Pause'
  }
  $('#recentre').onclick = resetView
  $('#lift').onchange = (e) => (lifted.position.z = e.target.checked ? 0.09 : 0)
  $('#kitOn').onchange = (e) => {
    look.kit = e.target.checked
    paintLook()
  }
  $('#kitView').onclick = lookInside
  $('#share').onclick = async () => {
    const url = `${location.origin}${location.pathname}#${writeLook()}`
    history.replaceState(null, '', url)
    try {
      await navigator.clipboard.writeText(url)
      $('#share').textContent = 'Link copied'
    } catch {
      $('#share').textContent = 'Copy the link from the address bar'
    }
    setTimeout(() => ($('#share').textContent = 'Copy link to this look'), 2500)
  }
  document.querySelectorAll('#panel nav button').forEach((b) => {
    b.onclick = () => {
      document.querySelectorAll('#panel nav button').forEach((o) => o.setAttribute('aria-pressed', o === b))
      document.querySelectorAll('#panel section').forEach((s) => s.classList.toggle('open', s.dataset.panel === b.dataset.tab))
    }
  })

  // keyboard
  const used = ['w', 'a', 's', 'd', 'q', 'e', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright']
  addEventListener('keydown', (e) => {
    const k = e.key.toLowerCase()
    if (e.ctrlKey || e.metaKey || e.altKey || !used.includes(k) || e.target.matches('input')) return
    keys.add(k)
    e.preventDefault()
  })
  addEventListener('keyup', (e) => keys.delete(e.key.toLowerCase()))
  addEventListener('blur', () => keys.clear())

  // drive pad
  const p = $('#pad')
  const move = (e) => {
    const r = p.getBoundingClientRect()
    let x = (e.clientX - r.left) / r.width - 0.5
    let y = (e.clientY - r.top) / r.height - 0.5
    const n = Math.max(1, Math.hypot(x, y) / 0.36)
    x /= n
    y /= n
    pad[0] = x / 0.36
    pad[1] = -y / 0.36
    p.style.setProperty('--x', `${x * r.width}px`)
    p.style.setProperty('--y', `${y * r.height}px`)
  }
  const stop = () => {
    pad[0] = pad[1] = 0
    p.style.setProperty('--x', '0px')
    p.style.setProperty('--y', '0px')
  }
  p.onpointerdown = (e) => {
    p.setPointerCapture(e.pointerId)
    move(e)
  }
  p.onpointermove = (e) => p.hasPointerCapture(e.pointerId) && move(e)
  p.onlostpointercapture = p.onpointercancel = stop
  document.querySelectorAll('[data-turn]').forEach((b) => {
    b.onpointerdown = (e) => {
      b.setPointerCapture(e.pointerId)
      turnHeld = +b.dataset.turn
    }
    b.onlostpointercapture = b.onpointercancel = () => (turnHeld = 0)
    b.onkeydown = (e) => ['Enter', ' '].includes(e.key) && (turnHeld = +b.dataset.turn)
    b.onkeyup = b.onblur = () => (turnHeld = 0)
  })
}

// ---------- start ----------
const get = async (u) => {
  const r = await fetch(u)
  if (!r.ok) throw new Error(`${u}: ${r.status}`)
  return r.json()
}
try {
  let gltf
  ;[gltf, moves, spec] = await Promise.all([new GLTFLoader().loadAsync('/rocky.glb'), get('/moves.json'), get('/spec.json')])
  buildRobot(gltf, spec)
  ctl = new WalkController(spec)
  buildUI()
  if (matchMedia('(pointer: coarse)').matches) $('#hint').textContent = 'Drag to look around. Use the pad to walk.'
  paintLook()
  paintMoves()
  press($('#gait'), 'wave')
  resize()
  resetView()
  addEventListener('resize', resize)
  addEventListener('hashchange', () => {
    readLook(location.hash.slice(1))
    paintLook()
  })
  if (import.meta.env.DEV) window.rocky = { base, camera, controls, setMode, get ctl() { return ctl }, get mode() { return mode }, renderer, scene, update, follow }
  let last = performance.now()
  renderer.setAnimationLoop((now) => {
    const dt = Math.min(0.1, (now - last) / 1000)
    last = now
    update(dt)
    follow()
    controls.update()
    renderer.render(scene, camera)
  })
  $('#status').textContent = ''
} catch (e) {
  console.error(e)
  $('#status').textContent = 'Rocky didn’t load. Check your connection and reload the page.'
}
