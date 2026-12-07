import * as THREE from 'three'

const point = (x, y, z) => new THREE.Vector3(x, z, -y)

function surfaceTexture(tile) {
  const canvas = document.createElement('canvas')
  const size = 256
  canvas.width = canvas.height = size
  const ctx = canvas.getContext('2d')
  const image = ctx.createImageData(size, size)
  let state = 519283
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      state = (Math.imul(state, 1664525) + 1013904223) >>> 0
      const mottling = 8 * Math.sin(x / 19 + y / 16) + 4 * Math.cos(x / 5 - y / 8)
      const grain = 24 * state / 4294967296
      const grout = tile && (x <= 1 || y <= 1) ? 58 : 0
      const value = 205 + mottling + grain - grout
      const i = (y * size + x) * 4
      image.data.set([value + 2, value, value - 3, 255], i)
    }
  }
  ctx.putImageData(image, 0, 0)
  const texture = new THREE.CanvasTexture(canvas)
  texture.colorSpace = THREE.SRGBColorSpace
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping
  texture.anisotropy = 8
  return texture
}

function signTexture(label, color) {
  const canvas = document.createElement('canvas')
  canvas.width = 512
  canvas.height = 120
  const ctx = canvas.getContext('2d')
  ctx.fillStyle = '#242b25'
  ctx.fillRect(0, 0, 512, 120)
  ctx.fillStyle = color
  ctx.fillRect(16, 20, 7, 80)
  ctx.font = 'bold 43px monospace'
  ctx.textBaseline = 'middle'
  ctx.textAlign = 'center'
  ctx.fillText(label, 266, 62, 449)
  const texture = new THREE.CanvasTexture(canvas)
  texture.colorSpace = THREE.SRGBColorSpace
  return texture
}

export function buildIndoorScene(scene, world) {
  const [left, right, back, front, top] = world.bounds
  const course = world.layout === 'course'
  const width = right - left
  const length = front - back
  const middleX = (right + left) / 2
  const middleY = (front + back) / 2
  const concrete = surfaceTexture(false)
  const tile = surfaceTexture(true)
  tile.repeat.set(width / 1.15, length / 1.15)
  const resources = [concrete, tile]

  function material(color, roughness = 0.81) {
    return new THREE.MeshStandardMaterial({ color, roughness, map: concrete, bumpMap: concrete, bumpScale: 0.023, metalness: 0.06 })
  }

  function box(center, size, surface) {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(size[0], size[2], size[1]), surface)
    mesh.position.copy(point(...center))
    scene.add(mesh)
    return mesh
  }

  scene.background = new THREE.Color('#161b18')
  scene.fog = new THREE.Fog('#222a27', 20, 40)
  scene.add(new THREE.HemisphereLight('#e7eee8', '#6b5b4b', course ? 2.0 : 1.83))
  const largeLight = new THREE.DirectionalLight('#fff0d6', 0.74)
  largeLight.position.set(-2, top - 0.3, 4)
  scene.add(largeLight)

  const surface = {
    shell: material(course ? '#586663' : '#707063'),
    ceiling: material(course ? '#4a5653' : '#999383'),
    door: material('#ae9b7d'),
    gate: material('#50665c'),
    beam: material('#cb793d', 0.54),
    hurdle: material('#a55b3e', 0.74),
    barrier: material('#9c6846', 0.73),
    cabinet: material('#596861', 0.64),
    crate: material('#9e744f'),
  }
  const trim = material(course ? '#e5c884' : '#736046', 0.56)
  const darkMetal = material('#303b37', 0.5)
  const lanePaint = new THREE.MeshBasicMaterial({ color: course ? '#bcb080' : '#8c846b' })
  const tube = new THREE.MeshBasicMaterial({ color: '#fff3d4' })
  const edges = new THREE.LineBasicMaterial({ color: '#302c23', transparent: true, opacity: 0.19 })
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(width + 0.4, length + 0.4),
    new THREE.MeshStandardMaterial({ color: course ? '#626b65' : '#8b8370', map: tile, bumpMap: tile,
      bumpScale: 0.027, metalness: 0.12, roughness: 0.86 }))
  floor.rotation.x = -Math.PI / 2
  floor.position.copy(point(middleX, middleY, 0))
  scene.add(floor)

  for (const obstacle of world.boxes) {
    const { center, size, kind } = obstacle
    const [x, y, z] = center
    const [w, depth, h] = size
    const frontY = y - depth / 2 - 0.004
    const mesh = box(center, size, surface[kind])
    if (!['shell', 'ceiling'].includes(kind)) {
      mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(mesh.geometry), edges))
    }
    if (kind === 'gate' || kind === 'door') {
      for (const offset of [-1, 1]) {
        const stroke = Math.min(0.095, w / 4)
        box([x + offset * (w - stroke) / 2, frontY, z], [stroke, 0.012, h], trim)
      }
      if (h > 1.65) box([x, frontY, Math.min(0.29, z)], [w, 0.013, 0.15], darkMetal)
    }
    if (kind === 'beam' || kind === 'hurdle' || kind === 'barrier') {
      const bands = Math.floor(w / 0.44)
      for (let i = 0; i < bands; i += 2) {
        const stripe = new THREE.Mesh(new THREE.PlaneGeometry(0.26, 0.085), darkMetal)
        stripe.position.copy(point(x - w / 2 + (i + 0.7) * 0.44, frontY,
          kind === 'barrier' ? z - 0.20 : z + h / 2 - 0.12))
        scene.add(stripe)
      }
      const texture = signTexture({ beam: 'PODLET', hurdle: 'PŘELET', barrier: 'PŘEKÁŽKA' }[kind], '#ebcb86')
      resources.push(texture)
      const label = new THREE.Mesh(new THREE.PlaneGeometry(Math.min(w * 0.58, 1.5), 0.35),
        new THREE.MeshBasicMaterial({ map: texture }))
      label.position.copy(point(x + (kind === 'hurdle' ? -1.30 : 0), frontY, z))
      scene.add(label)
    }
    if (kind === 'cabinet' || kind === 'crate') {
      for (const offset of [-0.31, 0.31]) {
        box([x + w * offset, frontY, z], [0.045, 0.014, h * 0.88], trim)
      }
      box([x, frontY, z + h * 0.22], [w * 0.17, 0.025, 0.035], darkMetal)
    }
  }

  for (const edge of [left + 0.25, right - 0.25]) {
    box([edge, middleY, 0.003], [0.035, length, 0.004], lanePaint)
  }
  const lightingStep = Math.max(course ? 4 : 3.8, length / 12)
  for (let y = back + 2; y < front - 0.75; y += lightingStep) {
    for (const x of [middleX - width * 0.31, middleX + width * 0.31]) {
      box([x, y, top - 0.055], [0.15, 1.9, 0.08], darkMetal)
      box([x, y, top - 0.102], [0.095, 1.66, 0.018], tube)
    }
    const light = new THREE.PointLight(course ? '#f5e6bf' : '#ffe5be', course ? 43 : 37, 10.5, 2)
    light.position.copy(point(middleX + (y % 2 < 1 ? -1 : 1) * width * 0.22, y, top - 0.28))
    scene.add(light)
  }
  return resources
}
