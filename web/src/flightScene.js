import * as THREE from 'three'
import { buildIndoorScene } from './indoorScene.js'

const asset = name => `${import.meta.env.BASE_URL}forest/${name}.webp`
const up = new THREE.Vector3(0, 1, 0)
const east = new THREE.Vector3(1, 0, 0)
const angle = Math.PI * 2
const vector = (x, y, z) => new THREE.Vector3(x, z, -y)
const trailX = y => -1.6 + 0.235 * y + 1.32 * Math.sin(y * 0.39)

function randomSource(seed) {
  let state = seed >>> 0
  return () => {
    state = (Math.imul(state, 1664525) + 1013904223) >>> 0
    return state / 4294967296
  }
}

function forestFloor(x, y) {
  const edge = Math.min(1, Math.max(0, (Math.abs(x - trailX(y)) - 0.6) / 2.4))
  return edge * (0.11 + 0.14 * Math.sin(x * 0.73 + y * 0.33) * Math.cos(y * 0.51)
    + 0.055 * Math.sin(y * 1.8 - x * 1.14))
}

function colorTexture(loader, name) {
  const texture = loader.load(asset(name))
  texture.colorSpace = THREE.SRGBColorSpace
  texture.anisotropy = 8
  return texture
}

function placeInstances(scene, geometry, material, items, shadows = true) {
  const batch = new THREE.InstancedMesh(geometry, material, items.length)
  const transform = new THREE.Matrix4()
  for (const [index, [position, rotation, scale, color]] of items.entries()) {
    batch.setMatrixAt(index, transform.compose(position, rotation, scale))
    batch.setColorAt(index, color)
  }
  batch.castShadow = shadows
  batch.receiveShadow = true
  scene.add(batch)
  return batch
}

function segment(a, b, radius, color) {
  const direction = b.clone().sub(a)
  return [a, new THREE.Quaternion().setFromUnitVectors(up, direction.clone().normalize()),
    new THREE.Vector3(radius, direction.length(), radius), color]
}

function buildGround(scene, material, random, length) {
  const geometry = new THREE.PlaneGeometry(104, 104, 182, 182)
  geometry.rotateX(-Math.PI / 2)
  geometry.translate(0, 0, -length * 0.43)
  const positions = geometry.attributes.position
  const uv = geometry.attributes.uv
  const colors = []
  const soil = new THREE.Color('#bda57a')
  const moss = new THREE.Color('#6e8942')
  const color = new THREE.Color()
  for (let i = 0; i < positions.count; i++) {
    const x = positions.getX(i)
    const y = -positions.getZ(i)
    const distance = Math.abs(x - trailX(y))
    const patch = Math.sin(x * 0.67 + y * 0.21) * Math.sin(y * 0.41 - x * 0.33)
    const green = THREE.MathUtils.smoothstep(distance + patch * 0.58, 0.48, 2.8)
    color.copy(soil).lerp(moss, green * (0.67 + patch * 0.30)).multiplyScalar(0.78 + random() * 0.44)
    colors.push(color.r, color.g, color.b)
    positions.setY(i, forestFloor(x, y) - 0.055)
    uv.setXY(i, (x + 52) / 3.05, y / 3.05)
  }
  geometry.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3))
  geometry.computeVertexNormals()
  const ground = new THREE.Mesh(geometry, material)
  ground.receiveShadow = true
  scene.add(ground)
}

function buildTrees(scene, bark, needles, trees, random) {
  const trunks = []
  const branches = []
  const foliage = []
  const trunkGeometry = new THREE.CylinderGeometry(0.25, 1, 1, 10, 4)
  trunkGeometry.translate(0, 0.5, 0)
  const trunkUv = trunkGeometry.attributes.uv
  for (let i = 0; i < trunkUv.count; i++) trunkUv.setY(i, trunkUv.getY(i) * 3.6)
  const twigGeometry = new THREE.CylinderGeometry(0.11, 1, 1, 5)
  twigGeometry.translate(0, 0.5, 0)
  const needlesGeometry = new THREE.PlaneGeometry(1, 0.84)
  needlesGeometry.translate(0.42, 0, 0)

  for (const [x, y, radius, height] of trees) {
    const ground = forestFloor(x, y) - 0.13
    const base = vector(x, y, ground)
    const top = vector(x + (random() - 0.5) * 0.8, y + (random() - 0.5) * 0.8, height + ground)
    const brown = new THREE.Color().setHSL(0.08 + random() * 0.04, 0.18, 0.52 + random() * 0.24)
    const green = new THREE.Color().setHSL(0.20 + random() * 0.08, 0.28 + random() * 0.22, 0.35 + random() * 0.20)
    trunks.push(segment(base, top, radius, brown))

    if (Math.abs(x - trailX(y)) < 8) {
      for (let root = 0; root < 5; root++) {
        const yaw = root * angle / 5 + random() * 0.6
        const px = x + Math.cos(yaw) * radius * (1.3 + random() * 2.3)
        const py = y + Math.sin(yaw) * radius * (1.3 + random() * 2.3)
        branches.push(segment(vector(x, y, ground + radius * 0.8),
          vector(px, py, forestFloor(px, py) - 0.022), radius * 0.38, brown))
      }
    }

    const start = 0.34 + random() * 0.20
    const levels = 8 + Math.floor(random() * 6)
    const yawOffset = random() * angle
    for (let level = 0; level < levels; level++) {
      const progress = level / levels
      const treetop = start + (1 - start) * progress
      const count = 4 + Math.floor(random() * 3)
      const origin = base.clone().lerp(top, treetop)
      for (let branch = 0; branch < count; branch++) {
        const yaw = branch * angle / count + level * 1.22 + yawOffset + random() * 0.58
        const length = height * (0.13 + radius * 0.18) * (1 - 0.77 * progress) * (0.6 + random() * 0.65)
        const backward = new THREE.Vector3(Math.cos(yaw), -0.17 + progress * 0.4, Math.sin(yaw))
        const tip = origin.clone().addScaledVector(backward, length)
        branches.push(segment(origin, tip, radius * (0.15 - progress * 0.072), brown))
        for (let spray = 1; spray <= 4; spray++) {
          const a = yaw + (spray % 2 ? 0.43 : -0.55) * (1 - spray / 5.2)
          const direction = new THREE.Vector3(Math.cos(a), random() * 0.7 - 0.33, Math.sin(a)).normalize()
          const rotation = new THREE.Quaternion().setFromUnitVectors(east, direction)
          rotation.multiply(new THREE.Quaternion().setFromAxisAngle(east, 0.65 + random() * 2.4))
          const size = length * (0.58 + random() * 0.53)
          foliage.push([origin.clone().lerp(tip, spray / 4.7), rotation,
            new THREE.Vector3(size, size, size), green.clone().multiplyScalar(0.89 + random() * 0.46)])
        }
      }
    }
  }
  placeInstances(scene, trunkGeometry, bark, trunks)
  placeInstances(scene, twigGeometry, bark, branches)
  placeInstances(scene, needlesGeometry, needles, foliage)
}

function fernGeometry() {
  const positions = []
  for (let leaf = 0; leaf < 8; leaf++) {
    const spin = leaf * angle / 8 + Math.sin(leaf * 2.1) * 0.34
    const reach = 0.55 + 0.19 * Math.sin(leaf * 1.9)
    const tip = (t, spread) => {
      const rise = Math.sin(t * 2.1) * (0.34 + 0.06 * Math.sin(leaf))
      return [Math.cos(spin) * reach * t - Math.sin(spin) * spread, rise,
        Math.sin(spin) * reach * t + Math.cos(spin) * spread]
    }
    for (let step = 1; step <= 10; step++) {
      const t = step / 11
      for (const side of [-1, 1]) {
        const spread = Math.sin(t * Math.PI) * 0.115 * side
        positions.push(...tip(t - 0.035, 0), ...tip(t + 0.13, spread), ...tip(t + 0.04, spread * 0.42),
          ...tip(t - 0.035, 0), ...tip(t + 0.04, spread * 0.42), ...tip(t + 0.048, 0))
      }
    }
  }
  const geometry = new THREE.BufferGeometry()
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3))
  geometry.computeVertexNormals()
  return geometry
}

function buildUnderstory(scene, random, length) {
  const ferns = []
  const grass = []
  const stones = []
  const colors = ['#648143', '#6a7337', '#435d32', '#718a46', '#8d8a53', '#3e5a36'].map(c => new THREE.Color(c))
  const grassGeometry = new THREE.BufferGeometry()
  grassGeometry.setAttribute('position', new THREE.Float32BufferAttribute([
    -0.08, 0, 0, 0.08, 0, 0, 0.08, 1, 0.09,
    0, 0, -0.08, 0, 0, 0.08, 0.06, 0.84, 0.16,
    -0.18, 0, -0.01, -0.04, 0, 0.03, -0.24, 0.68, 0.15,
  ], 3))
  grassGeometry.computeVertexNormals()
  for (let i = 0; i < 13_500; i++) {
    const y = -6 + random() * (length + 19)
    const offset = (random() - 0.5) * 31
    if (Math.abs(offset) < 0.8 + random() * 0.47) continue
    const x = trailX(y) + offset
    const position = vector(x, y, forestFloor(x, y) - 0.055)
    const rotation = new THREE.Quaternion().setFromAxisAngle(up, random() * angle)
    const color = colors[Math.floor(random() * colors.length)]
    const size = 0.08 + random() ** 2 * 0.50
    if (i % 23 === 0 && Math.abs(offset) < 9) {
      ferns.push([position, rotation, new THREE.Vector3(0.6, 0.6, 0.6).multiplyScalar(0.5 + random()), color])
    } else if (i % 41 === 0) {
      stones.push([position, rotation, new THREE.Vector3(size, size * 0.43, size * 0.84), new THREE.Color('#6e6c50')])
    } else {
      grass.push([position, rotation, new THREE.Vector3(size * 1.06, size, size * 1.06), color])
    }
  }
  const leaves = new THREE.MeshLambertMaterial({ side: THREE.DoubleSide })
  placeInstances(scene, grassGeometry, leaves, grass, false)
  placeInstances(scene, fernGeometry(), leaves, ferns, false)
  placeInstances(scene, new THREE.IcosahedronGeometry(1, 0), new THREE.MeshStandardMaterial({ roughness: 1 }), stones, false)
}

function buildDrone() {
  const drone = new THREE.Group()
  const graphite = new THREE.MeshStandardMaterial({ color: '#303936', roughness: 0.42, metalness: 0.48 })
  const black = new THREE.MeshStandardMaterial({ color: '#151b18', roughness: 0.52, metalness: 0.32 })
  const aluminum = new THREE.MeshStandardMaterial({ color: '#abaa92', roughness: 0.46, metalness: 0.48 })
  const glow = new THREE.MeshBasicMaterial({ color: '#cbff86' })
  const blade = new THREE.MeshBasicMaterial({ color: '#d8e6db', transparent: true, opacity: 0.19,
    side: THREE.DoubleSide, depthWrite: false })
  const rotor = new THREE.RingGeometry(0.045, 0.134, 28)
  rotor.rotateX(-Math.PI / 2)
  const add = (geometry, material, x, y, z) => {
    const mesh = new THREE.Mesh(geometry, material)
    mesh.position.set(x, y, z)
    mesh.castShadow = true
    drone.add(mesh)
    return mesh
  }
  add(new THREE.BoxGeometry(0.23, 0.115, 0.35), graphite, 0, 0, 0)
  add(new THREE.BoxGeometry(0.185, 0.092, 0.27), aluminum, 0, 0.065, 0.011)
  add(new THREE.BoxGeometry(0.138, 0.09, 0.08), black, 0, -0.011, -0.174)
  add(new THREE.BoxGeometry(0.12, 0.013, 0.017), glow, 0, 0.035, 0.194)
  for (const x of [-1, 1]) {
    for (const z of [-1, 1]) {
      const arm = add(new THREE.BoxGeometry(0.047, 0.032, 0.27), graphite, 0.16 * x, -0.015, 0.126 * z)
      arm.rotation.y = 0.85 * x * z
      add(new THREE.CylinderGeometry(0.045, 0.042, 0.042, 14), graphite, x * 0.262, 0, z * 0.216)
      add(rotor, blade, x * 0.262, 0.047, z * 0.216).castShadow = false
      add(new THREE.BoxGeometry(0.03, 0.095, 0.032), black, x * 0.14, -0.063, z * 0.084)
    }
  }
  return drone
}

function buildForestScene(scene, recording, loader) {
  scene.background = new THREE.Color('#adb8a4')
  scene.fog = new THREE.FogExp2('#9eac95', 0.038)
  const ambient = new THREE.HemisphereLight('#e5ead6', '#505636', 1.8)
  const sun = new THREE.DirectionalLight('#fff0c8', 3.25)
  sun.position.set(-16, 24, 4)
  sun.target.position.set(1, 0, -recording.length / 2)
  sun.castShadow = true
  sun.shadow.mapSize.set(2048, 2048)
  const view = recording.length / 2 + 11
  Object.assign(sun.shadow.camera, { left: -view, right: view, top: view, bottom: -view, near: 1, far: 68 })
  sun.shadow.bias = -0.00035
  sun.shadow.normalBias = 0.11
  scene.add(ambient, sun, sun.target)

  const random = randomSource(recording.world.seed)
  const textures = [colorTexture(loader, 'ground'), colorTexture(loader, 'bark'), colorTexture(loader, 'needles')]
  const [ground, trunk, pine] = textures
  ground.wrapS = ground.wrapT = trunk.wrapS = trunk.wrapT = THREE.RepeatWrapping
  const groundMaterial = new THREE.MeshStandardMaterial({ map: ground, bumpMap: ground, bumpScale: 0.08,
    vertexColors: true, roughness: 1 })
  const bark = new THREE.MeshStandardMaterial({ map: trunk, bumpMap: trunk, bumpScale: 0.055, roughness: 0.95 })
  const needles = new THREE.MeshStandardMaterial({ map: pine, side: THREE.DoubleSide, alphaTest: 0.38,
    roughness: 0.82, emissive: '#27331b', emissiveIntensity: 0.19 })
  buildGround(scene, groundMaterial, random, recording.length)
  buildTrees(scene, bark, needles, recording.world.trees, random)
  buildUnderstory(scene, random, recording.length)
  return { sun, textures }
}

export function createFlightScene(container, recording) {
  const indoor = Boolean(recording.world.layout)
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: 'high-performance' })
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.7))
  renderer.shadowMap.enabled = !indoor
  renderer.shadowMap.type = THREE.PCFShadowMap
  renderer.toneMapping = THREE.ACESFilmicToneMapping
  renderer.toneMappingExposure = indoor ? 1.1 : 1.15
  renderer.domElement.setAttribute('aria-hidden', 'true')
  container.append(renderer.domElement)

  const scene = new THREE.Scene()
  const camera = new THREE.PerspectiveCamera(54, 1, 0.07, 120)
  const manager = new THREE.LoadingManager()
  const { sun, textures } = indoor
    ? { textures: buildIndoorScene(scene, recording.world) }
    : buildForestScene(scene, recording, new THREE.TextureLoader(manager))
  const solidBoxes = (recording.world.boxes || []).map(({ center, size }) => (
    new THREE.Box3().setFromCenterAndSize(vector(...center), new THREE.Vector3(size[0], size[2], size[1])).expandByScalar(0.11)
  ))
  const drone = buildDrone()
  if (indoor && recording.clearanceRadius) drone.scale.setScalar(recording.clearanceRadius / 0.48)
  drone.traverse(object => { object.castShadow = false })
  scene.add(drone)

  const rayPositions = new Float32Array(200 * 6)
  const rayGeometry = new THREE.BufferGeometry()
  rayGeometry.setAttribute('position', new THREE.BufferAttribute(rayPositions, 3).setUsage(THREE.DynamicDrawUsage))
  const rays = new THREE.LineSegments(rayGeometry, new THREE.LineBasicMaterial({ color: '#b5fc83', transparent: true,
    opacity: 0.19, depthWrite: false }))
  const hitPositions = new Float32Array(200 * 3)
  const hitGeometry = new THREE.BufferGeometry()
  hitGeometry.setAttribute('position', new THREE.BufferAttribute(hitPositions, 3).setUsage(THREE.DynamicDrawUsage))
  const hits = new THREE.Points(hitGeometry, new THREE.PointsMaterial({ color: '#dfed91', size: 0.065,
    transparent: true, opacity: 0.82, depthWrite: false }))
  rays.frustumCulled = hits.frustumCulled = false
  scene.add(rays, hits)
  let sensorFrame

  function draw(sample, cameraMode, showRays) {
    const [x, y, z] = sample.position
    const heading = new THREE.Vector3(Math.sin(sample.yaw), 0, -Math.cos(sample.yaw))
    const position = vector(x, y, z)
    drone.position.copy(position)
    drone.rotation.set(-0.035 * sample.speed, -sample.yaw, 0, 'YXZ')
    drone.visible = cameraMode === 'follow'
    camera.position.copy(position)
    const target = position.clone().addScaledVector(heading, 8)
    if (cameraMode === 'follow') {
      camera.position.addScaledVector(heading, indoor ? -1.96 : -2.52).addScaledVector(up, indoor ? 0.42 : 0.76)
      if (indoor) {
        const direction = camera.position.clone().sub(position)
        let distance = direction.length()
        const ray = new THREE.Ray(position, direction.normalize())
        const point = new THREE.Vector3()
        for (const bounds of solidBoxes) {
          if (ray.intersectBox(bounds, point)) distance = Math.min(distance, position.distanceTo(point) - 0.025)
        }
        camera.position.copy(position).addScaledVector(direction, distance)
        drone.visible = distance > 0.45
      }
      target.addScaledVector(up, -0.64)
      camera.fov = 52
    } else {
      camera.position.addScaledVector(heading, 0.18)
      target.addScaledVector(up, -0.48)
      camera.fov = 66
    }
    camera.lookAt(target)
    camera.updateProjectionMatrix()

    hits.visible = rays.visible = showRays
    if (showRays && sensorFrame !== sample.frame) {
      sensorFrame = sample.frame
      const origin = vector(...sensorFrame.position)
      let n = 0
      const stride = Math.max(12, Math.ceil(sensorFrame.hits.length / 800) * 4)
      for (let i = 0; i < sensorFrame.hits.length && n < 200; i += stride) {
        const end = vector(sensorFrame.hits[i] / 100, sensorFrame.hits[i + 1] / 100,
          sensorFrame.hits[i + 2] / 100).addScaledVector(up, 0.025)
        origin.toArray(rayPositions, n * 6)
        end.toArray(rayPositions, n * 6 + 3)
        end.toArray(hitPositions, n * 3)
        n++
      }
      rayGeometry.setDrawRange(0, n * 2)
      hitGeometry.setDrawRange(0, n)
      rayGeometry.attributes.position.needsUpdate = hitGeometry.attributes.position.needsUpdate = true
    }
    renderer.render(scene, camera)
  }

  return {
    draw,
    resize() {
      const { clientWidth: width, clientHeight: height } = container
      if (!width || !height) return
      camera.aspect = width / height
      renderer.setSize(width, height)
    },
    dispose() {
      const geometries = new Set()
      const materials = new Set()
      scene.traverse(object => {
        if (object.geometry) geometries.add(object.geometry)
        if (object.material) materials.add(object.material)
        if (object.isInstancedMesh) object.dispose()
      })
      for (const geometry of geometries) geometry.dispose()
      for (const material of materials) material.dispose()
      for (const texture of textures) texture.dispose()
      sun?.shadow.dispose()
      renderer.dispose()
      renderer.forceContextLoss()
      renderer.domElement.remove()
    },
    ready(callback) {
      if (indoor) {
        callback()
        return
      }
      manager.onLoad = () => {
        sun.shadow.autoUpdate = false
        sun.shadow.needsUpdate = true
        callback()
      }
    },
  }
}
