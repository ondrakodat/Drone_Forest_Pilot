<script setup>
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { decimal } from './recording.js'

const props = defineProps({
  recording: { type: Object, required: true },
  sample: { type: Object, required: true },
  mode: { type: String, required: true },
  layer: { type: Number, required: true },
})

const canvas = ref(null)
let resizeObserver
let animation
let drag
let azimuth = -0.74

const colors = {
  background: '#14231d', grid: '#2d3d33', minor: '#203128', trail: '#e3fa9a',
  future: '#8fa27e', free: '#335c51', occupied: '#e0b26c', trunks: '#586e54', text: '#aabdac',
}

const profileObstacles = computed(() => {
  const { world, frames } = props.recording
  const spans = []
  for (const { center, size, kind } of world.boxes || []) {
    if (kind === 'ceiling' || kind === 'shell') continue
    for (let i = 1; i < frames.length; i++) {
      const before = frames[i - 1]
      const after = frames[i]
      let enter = 0
      let exit = 1
      for (let axis = 0; axis < 2; axis++) {
        const start = before.position[axis]
        const delta = after.position[axis] - start
        const low = center[axis] - size[axis] / 2
        const high = center[axis] + size[axis] / 2
        if (Math.abs(delta) < 1e-8) {
          if (start < low || start > high) exit = -1
          continue
        }
        const a = (low - start) / delta
        const b = (high - start) / delta
        enter = Math.max(enter, Math.min(a, b))
        exit = Math.min(exit, Math.max(a, b))
      }
      if (enter >= exit) continue
      const distance = after.distance - before.distance
      spans.push([before.distance + enter * distance, before.distance + exit * distance,
        center[2] - size[2] / 2, center[2] + size[2] / 2])
    }
  }
  return spans
})

function polyline(ctx, points, stroke, width, dash = []) {
  if (!points.length) return
  ctx.beginPath()
  ctx.moveTo(...points[0])
  for (const point of points.slice(1)) ctx.lineTo(...point)
  ctx.strokeStyle = stroke
  ctx.lineWidth = width
  ctx.setLineDash(dash)
  ctx.stroke()
  ctx.setLineDash([])
}

function circle(ctx, [x, y], radius, color) {
  ctx.fillStyle = color
  ctx.beginPath()
  ctx.arc(x, y, radius, 0, Math.PI * 2)
  ctx.fill()
}

function drawRoute(ctx, project) {
  const { recording, sample } = props
  const route = recording.frames.map(frame => project(...frame.position))
  const position = project(...sample.position)
  polyline(ctx, route, colors.future, 1.3, [3, 5])
  polyline(ctx, [...route.slice(0, sample.index + 1), position], colors.trail, 2.2)
  circle(ctx, route[0], 3, colors.trail)
  circle(ctx, route.at(-1), 3.2, colors.future)
  circle(ctx, position, 8, '#dff4942e')
  const failed = recording.speedTrial?.passed === false && sample.index === recording.frames.length - 1
  circle(ctx, position, 4.5, failed ? '#f5a67b' : colors.trail)
  circle(ctx, position, 2, '#1c3426')
}

function drawPlan(ctx, width, height) {
  const { recording, sample, mode, layer } = props
  const { grid } = recording
  const [nx, ny] = grid.size
  const [left, bottom] = grid.origin
  const scale = Math.min((width - 28) / (nx * grid.resolution), (height - 26) / (ny * grid.resolution))
  const centerX = left + nx * grid.resolution / 2
  const centerY = bottom + ny * grid.resolution / 2
  const project = (x, y) => [width / 2 + (x - centerX) * scale, height / 2 - (y - centerY) * scale]
  const [minX, maxY] = project(left, bottom)
  const [maxX, minY] = project(left + nx * grid.resolution, bottom + ny * grid.resolution)
  const meters = grid.resolution * scale
  const slice = nx * ny * layer

  for (let x = Math.floor(left / 2) * 2; project(x, 0)[0] < width; x += 2) {
    const [px] = project(x, 0)
    polyline(ctx, [[px, 0], [px, height]], x % 10 === 0 ? colors.grid : colors.minor, 0.8)
  }
  for (let y = -Math.ceil(height / scale / 2); project(0, y)[1] > 0; y += 2) {
    const [, py] = project(0, y)
    polyline(ctx, [[0, py], [width, py]], y % 10 === 0 ? colors.grid : colors.minor, 0.8)
  }
  ctx.strokeStyle = '#465a4a'
  ctx.setLineDash([3, 5])
  ctx.strokeRect(minX, minY, maxX - minX, maxY - minY)
  ctx.setLineDash([])

  if (recording.speedTrial) {
    const endY = recording.frames[0].position[1] + 100
    const [, line] = project(0, endY)
    polyline(ctx, [[minX, line], [maxX, line]], '#e0b26c', 1.3, [3, 3])
  }

  if (mode === 'occupancy') {
    for (let id = 0; id < nx * ny; id++) {
      const occupied = recording.occupiedSince[slice + id]
      const free = recording.freeSince[slice + id]
      if (occupied >= 0 && occupied <= sample.index) ctx.fillStyle = colors.occupied
      else if (free >= 0 && free <= sample.index) ctx.fillStyle = colors.free
      else continue
      ctx.fillRect(minX + (id % nx) * meters, maxY - (Math.floor(id / nx) + 1) * meters,
        Math.max(1, meters - 0.45), Math.max(1, meters - 0.45))
    }
  } else {
    for (const { center: [x, y, z], size: [w, depth, h], kind } of recording.world.boxes || []) {
      if (kind === 'ceiling' || Math.abs(z - sample.position[2]) > h / 2) continue
      const [px, py] = project(x - w / 2, y + depth / 2)
      ctx.fillStyle = kind === 'beam' || kind === 'hurdle' ? '#9a7046' : '#82937d'
      ctx.fillRect(px, py, Math.max(2, w * scale), Math.max(2, depth * scale))
    }
    for (const [x, y, radius] of recording.world.trees) {
      const [px, py] = project(x, y)
      if (px > minX && px < maxX && py > minY && py < maxY) {
        circle(ctx, [px, py], Math.max(1.7, radius * scale), colors.trunks)
      }
    }
  }

  const [x, y] = sample.position
  const aperture = recording.sensor.horizontalFov * Math.PI / 360
  const [px, py] = project(x, y)
  const start = sample.yaw - Math.PI / 2 - aperture
  const end = sample.yaw - Math.PI / 2 + aperture
  ctx.beginPath()
  ctx.moveTo(px, py)
  ctx.arc(px, py, Math.min(recording.sensor.range, 5.5) * scale, start, end)
  ctx.closePath()
  ctx.fillStyle = '#d7f78b13'
  ctx.fill()
  ctx.strokeStyle = '#d7f78b43'
  ctx.stroke()
  drawRoute(ctx, project)

  ctx.fillStyle = colors.text
  ctx.font = '11px "IBM Plex Mono", monospace'
  ctx.fillText('S', 16, 23)
  polyline(ctx, [[19, 28], [19, 44]], colors.text, 1)
  polyline(ctx, [[15, 33], [19, 28], [23, 33]], colors.text, 1)
  const scaleX = width - 18 - 5 * scale
  ctx.fillText('5 m', scaleX, height - 23)
  polyline(ctx, [[scaleX, height - 17], [width - 18, height - 17]], colors.text, 1)
  polyline(ctx, [[scaleX, height - 20], [scaleX, height - 14]], colors.text, 1)
  polyline(ctx, [[width - 18, height - 20], [width - 18, height - 14]], colors.text, 1)
}

function drawCorridor(ctx, width, height) {
  const { recording } = props
  const { world, frames } = recording
  const [west, east] = world.bounds
  const start = frames[0].position[1]
  const left = 31
  const top = 56
  const bottom = height - 33
  const right = width - 18
  const project = (x, y) => [left + (y - start) / 100 * (right - left),
    top + (east - x) / (east - west) * (bottom - top)]

  ctx.font = '11px "IBM Plex Mono", monospace'
  ctx.fillStyle = colors.text
  for (const distance of [0, 20, 40, 60, 80, 100]) {
    const [x] = project(0, start + distance)
    const label = distance === 100 ? '100 m' : `${distance}`
    polyline(ctx, [[x, top], [x, bottom]], colors.grid, 1)
    ctx.fillText(label, Math.min(x - 5, right - ctx.measureText(label).width), bottom + 19)
  }
  for (const x of [west, 0, east]) {
    const [, y] = project(x, start)
    polyline(ctx, [[left, y], [right, y]], x === 0 ? colors.grid : '#708672', 1)
    ctx.fillText(`${x}`, 11, y + 3)
  }
  for (const { center: [x, y], size: [w, depth], kind } of world.boxes) {
    if (kind !== 'barrier') continue
    const [a, upper] = project(x + w / 2, y - depth / 2)
    const [b, lower] = project(x - w / 2, y + depth / 2)
    ctx.fillStyle = '#b27d4f'
    ctx.fillRect(a, upper, Math.max(4, b - a), lower - upper)
  }
  polyline(ctx, [[right, top], [right, bottom]], '#e0b26c', 1.2, [3, 3])
  drawRoute(ctx, project)
}

function drawAltitude(ctx, width, height) {
  const { recording, sample } = props
  const { frames, world } = recording
  const maxHeight = Math.ceil(world.bounds?.[4] ?? Math.max(2, ...frames.map(frame => frame.position[2])))
  const inset = { left: 34, right: width - 18, top: 45, bottom: height - 33 }
  const project = (distance, z) => [inset.left + distance / recording.length * (inset.right - inset.left),
    inset.bottom - z / maxHeight * (inset.bottom - inset.top)]
  ctx.font = '12px "IBM Plex Mono", monospace'
  ctx.fillStyle = colors.text
  for (let z = 0; z <= maxHeight; z += Math.max(1, Math.ceil(maxHeight / 7))) {
    const [, y] = project(0, z)
    polyline(ctx, [[inset.left, y], [inset.right, y]], colors.grid, 1)
    ctx.fillText(`${z} m`, 5, y + 4)
  }
  ctx.fillText('0', inset.left, height - 12)
  const end = `${decimal(recording.length)} m`
  ctx.fillText(end, inset.right - ctx.measureText(end).width, height - 12)
  ctx.fillStyle = '#b27d4f'
  for (const [start, finish, minZ, maxZ] of profileObstacles.value) {
    const [x, y] = project(start, maxZ)
    const [right, bottom] = project(finish, minZ)
    ctx.fillRect(x, y, right - x + 0.4, bottom - y)
  }

  const route = frames.map(frame => project(frame.distance, frame.position[2]))
  const at = project(sample.distance, sample.position[2])
  polyline(ctx, route, colors.future, 1.5, [3, 5])
  polyline(ctx, [...route.slice(0, sample.index + 1), at], colors.trail, 2.3)
  polyline(ctx, [[at[0], inset.top], [at[0], inset.bottom]], '#e3fa9a66', 1)
  circle(ctx, at, 4.7, colors.trail)
  const label = `${decimal(sample.position[2], 2)} m`
  ctx.fillStyle = '#dbedcb'
  ctx.fillText(label, Math.min(Math.max(inset.left, at[0] + 8), inset.right - ctx.measureText(label).width),
    Math.max(inset.top + 13, at[1] - 11))
}

function drawCloud(ctx, width, height) {
  const { recording, sample } = props
  const { frames, grid } = recording
  const centerX = (frames[0].position[0] + frames.at(-1).position[0]) / 2
  const centerY = (frames[0].position[1] + frames.at(-1).position[1]) / 2 + 2.5
  const scale = Math.min(width, height * 1.2) / Math.max(32, recording.length * 1.28)
  const sin = Math.sin(azimuth)
  const cos = Math.cos(azimuth)
  const project = (x, y, z = 0) => [width / 2 + ((x - centerX) * cos - (y - centerY) * sin) * scale,
    height * 0.58 + ((x - centerX) * sin + (y - centerY) * cos) * scale * 0.48 - z * scale]

  for (let i = -16; i <= 16; i += 4) {
    polyline(ctx, [project(centerX + i, centerY - 16), project(centerX + i, centerY + 16)], colors.grid, 0.8)
    polyline(ctx, [project(centerX - 16, centerY + i), project(centerX + 16, centerY + i)], colors.grid, 0.8)
  }
  const jump = Math.max(1, Math.ceil(sample.index / 28))
  function drawHits(hits, ground, color) {
    ctx.fillStyle = color
    ctx.beginPath()
    for (let i = 0; i < hits.length; i += 4) {
      if ((hits[i + 3] === 1) !== ground) continue
      const [x, y] = project(hits[i] / 100, hits[i + 1] / 100, hits[i + 2] / 100)
      ctx.rect(x, y, ground ? 1 : 1.6, ground ? 1 : 1.6)
    }
    ctx.fill()
  }
  for (let i = 0; i < sample.index; i += jump) {
    drawHits(frames[i].hits, true, '#75a68c55')
    drawHits(frames[i].hits, false, '#cc9c6a65')
  }
  drawHits(sample.frame.hits, true, '#8fcaa7')
  drawHits(sample.frame.hits, false, '#ffcb83')
  drawRoute(ctx, project)
  const origin = project(...grid.origin)
  polyline(ctx, [origin, project(grid.origin[0], grid.origin[1], 6)], '#839f87', 1)
}

function draw() {
  animation = undefined
  const element = canvas.value
  if (!element) return
  const width = element.clientWidth
  const height = element.clientHeight
  if (width <= 28 || height <= 26) return
  const ratio = Math.min(window.devicePixelRatio || 1, 2)
  const nextWidth = Math.round(width * ratio)
  const nextHeight = Math.round(height * ratio)
  if (element.width !== nextWidth || element.height !== nextHeight) {
    element.width = nextWidth
    element.height = nextHeight
  }
  const ctx = element.getContext('2d')
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0)
  ctx.fillStyle = colors.background
  ctx.fillRect(0, 0, width, height)
  if (props.mode === 'profile') drawAltitude(ctx, width, height)
  else if (props.mode === 'cloud') drawCloud(ctx, width, height)
  else if (props.mode === 'route' && props.recording.speedTrial && props.recording.world.layout) drawCorridor(ctx, width, height)
  else drawPlan(ctx, width, height)
}

function scheduleDraw() {
  if (animation === undefined) animation = requestAnimationFrame(draw)
}

function startDrag(event) {
  if (props.mode !== 'cloud') return
  drag = { x: event.clientX, azimuth }
  canvas.value.setPointerCapture(event.pointerId)
}

function moveDrag(event) {
  if (!drag) return
  azimuth = drag.azimuth + (event.clientX - drag.x) * 0.009
  scheduleDraw()
}

function rotateKeys(event) {
  if (props.mode !== 'cloud' || !['ArrowLeft', 'ArrowRight'].includes(event.key)) return
  event.preventDefault()
  azimuth += event.key === 'ArrowLeft' ? -0.15 : 0.15
  scheduleDraw()
}

watch(() => [props.recording, props.sample, props.mode, props.layer], scheduleDraw)
onMounted(() => {
  resizeObserver = new ResizeObserver(scheduleDraw)
  resizeObserver.observe(canvas.value)
  scheduleDraw()
})
onBeforeUnmount(() => {
  resizeObserver?.disconnect()
  cancelAnimationFrame(animation)
})
</script>

<template>
  <canvas
    ref="canvas"
    class="map-canvas"
    :class="{ 'can-orbit': mode === 'cloud' }"
    role="img"
    :tabindex="mode === 'cloud' ? 0 : undefined"
    :aria-label="mode === 'cloud' ? 'Mračno bodů. Tažením nebo šipkami otáčíš pohled.' : mode === 'profile' ? 'Výška dronu podél uletěné trasy' : 'Mapa s polohou dronu a zaznamenanou trasou'"
    @pointerdown="startDrag"
    @pointermove="moveDrag"
    @lostpointercapture="drag = undefined"
    @keydown="rotateKeys"
  />
</template>
