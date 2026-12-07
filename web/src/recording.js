export const MAX_RECORDING_BYTES = 16 * 1024 * 1024
const formats = [0, 1, 2].map(digits => new Intl.NumberFormat('cs-CZ', {
  minimumFractionDigits: digits, maximumFractionDigits: digits,
}))
export const decimal = (n, digits = 1) => formats[digits].format(n)

export function timecode(seconds, digits = 1) {
  const scale = 10 ** digits
  const total = Math.round(seconds * scale + 1e-8)
  const minutes = String(Math.floor(total / (60 * scale))).padStart(2, '0')
  const secs = String(Math.floor(total / scale) % 60).padStart(2, '0')
  const fraction = String(total % scale).padStart(digits, '0')
  return `${minutes}:${secs}${digits ? `.${fraction}` : ''}`
}

function numberBetween(value, min, max) {
  return Number.isFinite(value) && value >= min && value <= max
}

const vector = (value, dimensions, predicate) => Array.isArray(value)
  && value.length === dimensions && value.every(predicate)

const boxKinds = new Set(['shell', 'ceiling', 'door', 'gate', 'beam', 'hurdle', 'cabinet', 'crate', 'barrier'])

function validIndoorWorld(world) {
  if (world.layout === undefined) return true
  if (!['building', 'course'].includes(world.layout)
      || !vector(world.bounds, 5, n => numberBetween(n, -100, 100))
      || !Array.isArray(world.boxes) || world.boxes.length === 0 || world.boxes.length > 200) return false
  const [left, right, back, front, top] = world.bounds
  return numberBetween(right - left, 1, 80) && numberBetween(front - back, 1, 120)
    && numberBetween(top, 1, 24) && world.boxes.every(box => box && boxKinds.has(box.kind)
      && vector(box.center, 3, n => numberBetween(n, -100, 100))
      && vector(box.size, 3, n => numberBetween(n, 0.01, 120)))
}

export function prepareRecording(recording) {
  if (recording?.format !== 'forestpilot-replay' || recording.version !== 1) {
    throw new Error('Vyber soubor ForestPilot Replay ve formátu JSON (verze 1).')
  }
  const { grid, world, frames, duration, length, hz, sensor } = recording
  if (!numberBetween(duration, 0.1, 120) || !numberBetween(length, 0.1, 100)
      || !numberBetween(hz, 1, 60) || !numberBetween(sensor?.range, 1, 100)
      || !numberBetween(sensor.horizontalFov, 1, 180) || !Number.isInteger(sensor.rays)
      || !numberBetween(sensor.rays, 1, 4000)
      || !grid || !vector(grid.origin, 3, n => numberBetween(n, -100, 100))
      || !vector(grid.size, 3, n => Number.isInteger(n) && numberBetween(n, 1, 256))
      || !numberBetween(grid.resolution, 0.1, 5) || !world || !Number.isInteger(world.seed)
      || !Array.isArray(world.trees) || world.trees.length > 1500
      || !world.trees.every(tree => vector(tree, 4, n => numberBetween(n, -160, 160))
          && numberBetween(tree[2], 0.04, 4) && numberBetween(tree[3], 0.5, 40))
      || !validIndoorWorld(world)
      || !Array.isArray(frames) || frames.length < 2 || frames.length > 1200) {
    throw new Error('Záznam má neúplná nebo nepodporovaná data scény, mapy či snímků.')
  }

  const cellCount = grid.size.reduce((product, n) => product * n, 1)
  if (cellCount > 2_000_000) throw new Error('Mřížka záznamu přesahuje 2 miliony voxelů.')
  const freeSince = new Int16Array(cellCount).fill(-1)
  const occupiedSince = new Int16Array(cellCount).fill(-1)
  const counts = []
  let free = 0
  let occupied = 0
  let lastTime = -1
  let lastDistance = -1
  for (const [index, frame] of frames.entries()) {
    const validIds = ids => Array.isArray(ids) && ids.length <= cellCount
      && ids.every(id => Number.isInteger(id) && id >= 0 && id < cellCount)
    if (!frame || !numberBetween(frame.t, 0, duration) || frame.t <= lastTime
        || !numberBetween(frame.distance, 0, length + 0.001) || frame.distance < lastDistance
        || !vector(frame.position, 3, n => numberBetween(n, -160, 160))
        || !numberBetween(frame.yaw, -Math.PI * 2, Math.PI * 2)
        || !numberBetween(frame.speed, 0, 100)
        || (frame.nearest !== null && !numberBetween(frame.nearest, 0, sensor.range))
        || !Array.isArray(frame.hits) || frame.hits.length % 4 || frame.hits.length > sensor.rays * 4
        || !frame.hits.every((n, i) => Number.isInteger(n)
          && (i % 4 === 3 ? n === 1 || n === 2 : numberBetween(n, -20000, 20000)))
        || !validIds(frame.free) || !validIds(frame.occupied)) {
      throw new Error(`Chybná data ve snímku ${index + 1}.`)
    }
    lastTime = frame.t
    lastDistance = frame.distance
    for (const id of frame.occupied) {
      if (occupiedSince[id] !== -1) throw new Error(`Opakovaná změna voxelu ve snímku ${index + 1}.`)
      occupiedSince[id] = index
      occupied++
      if (freeSince[id] !== -1) free--
    }
    for (const id of frame.free) {
      if (freeSince[id] !== -1 || occupiedSince[id] !== -1) {
        throw new Error(`Nekonzistentní změna voxelu ve snímku ${index + 1}.`)
      }
      freeSince[id] = index
      free++
    }
    counts.push({ free, occupied, unknown: cellCount - free - occupied })
  }
  if (frames[0].t !== 0 || frames[0].distance !== 0 || lastTime !== duration
      || Math.abs(lastDistance - length) > 0.001) {
    throw new Error('Začátek a konec záznamu musí odpovídat délce a trvání letu.')
  }
  const { checkpoints, profile, clearanceRadius, speedTrial } = recording
  if (checkpoints !== undefined && (!Array.isArray(checkpoints) || checkpoints.length > 100
      || !checkpoints.every(point => point && Number.isInteger(point.index) && numberBetween(point.index, 0, frames.length - 1)
        && typeof point.label === 'string' && point.label.length <= 120
        && typeof point.detail === 'string' && point.detail.length <= 260))) {
    throw new Error('Záznam obsahuje neplatný bod trasy.')
  }
  if (clearanceRadius !== undefined && !numberBetween(clearanceRadius, 0.05, 2)) {
    throw new Error('Bezpečnostní rezerva v záznamu je neplatná.')
  }
  if (speedTrial !== undefined && (!speedTrial || typeof speedTrial.passed !== 'boolean'
      || !numberBetween(speedTrial.kmh, 1, 150)
      || (speedTrial.failure !== undefined && !['', 'avoidance', 'braking'].includes(speedTrial.failure))
      || (speedTrial.avoidances !== undefined && (!Number.isInteger(speedTrial.avoidances)
        || !numberBetween(speedTrial.avoidances, 0, 100))))) {
    throw new Error('Záznam obsahuje neplatný výsledek rychlostního testu.')
  }
  if (profile !== undefined && (!profile || !numberBetween(profile.totalMs, 0, 3_600_000)
      || typeof profile.runtime !== 'string' || profile.runtime.length > 120
      || !Array.isArray(profile.scanMapMs) || profile.scanMapMs.length !== frames.length
      || !profile.scanMapMs.every(pair => vector(pair, 2, n => numberBetween(n, 0, 60_000))))) {
    throw new Error('Naměřené časy neodpovídají snímkům záznamu.')
  }
  return { ...recording, counts, freeSince, occupiedSince }
}

export function sampleRecording(recording, time) {
  const { frames } = recording
  let low = 0
  let high = frames.length - 1
  while (low < high) {
    const middle = Math.ceil((low + high) / 2)
    if (frames[middle].t <= time) low = middle
    else high = middle - 1
  }
  const frame = frames[low]
  const next = frames[low + 1] || frame
  const fraction = next === frame ? 0 : (time - frame.t) / (next.t - frame.t)
  const mix = (a, b) => a + (b - a) * fraction
  const yawDelta = Math.atan2(Math.sin(next.yaw - frame.yaw), Math.cos(next.yaw - frame.yaw))
  return {
    index: low, frame,
    position: frame.position.map((coordinate, i) => mix(coordinate, next.position[i])),
    yaw: frame.yaw + yawDelta * fraction,
    distance: mix(frame.distance, next.distance), speed: mix(frame.speed, next.speed),
  }
}
