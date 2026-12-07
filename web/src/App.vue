<script setup>
import { computed, onBeforeUnmount, onMounted, ref, shallowRef } from 'vue'
import {
  Activity, Box, Building2, Focus, Gauge, Layers3, LocateFixed, Map, Maximize, Minimize,
  Mountain, Pause, Play, Radar, Route, ScanLine, SkipBack, SkipForward, Trees, Upload, Video, Waypoints,
} from 'lucide-vue-next'
import FlightView from './FlightView.vue'
import MapView from './MapView.vue'
import ComputeProfile from './ComputeProfile.vue'
import SpeedTest from './SpeedTest.vue'
import { decimal, MAX_RECORDING_BYTES, prepareRecording, sampleRecording, timecode } from './recording.js'

const recording = shallowRef(null)
const current = ref(0)
const playing = ref(false)
const speed = ref(1)
const camera = ref('follow')
const showRays = ref(false)
const mapMode = ref('occupancy')
const layer = ref(3)
const loadError = ref('')
const importError = ref('')
const importStatus = ref('')
const imported = ref(false)
const scenarioId = ref('')
const loadingScenario = ref('')
const input = ref(null)
const player = ref(null)
const fullscreen = ref(false)
let animation
let previousTime
let loadRevision = 0
const brandImage = `${import.meta.env.BASE_URL}forestpilot.svg`
const coverImage = `${import.meta.env.BASE_URL}forest/forest-cover.webp`

const scenarios = [
  { id: 'forest', file: 'forest-20m', title: 'Průlet lesem', icon: Trees, description: 'Klikatá trasa mezi kmeny jehličnanů.' },
  { id: 'building', file: 'building', title: 'Průlet budovou', icon: Building2, description: 'Tři dveřní otvory propojují chodby a místnosti.' },
  { id: 'course', file: 'obstacle-course', title: 'Překážková dráha', icon: Waypoints, description: 'Podlety, přelet bloku a dvě úzké brány na opačných stranách.' },
]
const testRecordings = [
  { id: 'speed-pass', file: 'speed-100m-pass' },
  { id: 'speed-fail', file: 'speed-100m-fail' },
]
const modes = [
  { id: 'occupancy', label: 'Obsazenost', icon: Layers3 },
  { id: 'cloud', label: 'Mračno', name: 'Mračno bodů', icon: ScanLine },
  { id: 'route', label: 'Trasa', icon: Route },
  { id: 'profile', label: 'Výška', name: 'Výškový profil', icon: Mountain },
]
const legend = {
  occupancy: [ ['free', 'Volný prostor'], ['occupied', 'Překážka'], ['unknown', 'Neznámé'] ],
  cloud: [ ['free', 'Terén'], ['occupied', 'Kmeny'], ['unknown', 'Předchozí skeny'] ],
  route: [ ['trail', 'Uletěno'], ['planned', 'Zbývá'], ['trees', 'Kmeny ve scéně'] ],
  profile: [ ['trail', 'Uletěno'], ['planned', 'Zbývá'], ['occupied', 'Překážka'] ],
}
const sample = computed(() => recording.value && sampleRecording(recording.value, current.value))
const progress = computed(() => recording.value ? (100 * current.value / recording.value.duration) : 0)
const timeDigits = computed(() => recording.value?.duration < 10 ? 2 : 1)
const clock = seconds => timecode(seconds, timeDigits.value)
const skipSeconds = computed(() => recording.value.duration < 1 ? 0.05 : recording.value.duration < 5 ? 0.25 : 5)
const skipLabel = computed(() => `${decimal(skipSeconds.value, skipSeconds.value < 1 ? 2 : 0)} s`)
const mapCounts = computed(() => recording.value?.counts[sample.value?.index])
const altitude = computed(() => recording.value.grid.origin[2] + (layer.value + 0.5) * recording.value.grid.resolution)
const runName = computed(() => typeof recording.value?.title === 'string' ? recording.value.title.slice(0, 100) : 'Průlet lesem')
const near = computed(() => sample.value.frame.nearest === null ? '—' : `${decimal(sample.value.frame.nearest, 2)} m`)
const indoor = computed(() => Boolean(recording.value?.world.layout))
const testMarkers = computed(() => {
  if (!recording.value?.speedTrial) return []
  const checkpoints = recording.value.checkpoints || []
  const failedAvoidance = recording.value.speedTrial.failure === 'avoidance'
  const detection = failedAvoidance ? checkpoints.findLast(point => point.label.startsWith('Zachycena překážka')) : undefined
  const maneuver = (detection
    ? checkpoints.find(point => point.index >= detection.index && point.label.startsWith('Úhyb ')) || detection
    : checkpoints.find(point => point.label.startsWith('Úhyb ')))
    || checkpoints.find(point => point.label.startsWith('Zachycena překážka'))
  const braking = checkpoints.find(point => point.label === 'Začátek brzdění')
  return [
    ...(maneuver ? [{ index: maneuver.index, label: failedAvoidance ? 'Skočit na chybný úhyb' : 'Skočit na první úhyb' }] : []),
    ...(braking ? [{ index: braking.index, label: 'Skočit na brzdění' }] : []),
    { index: recording.value.frames.length - 1, label: 'Skočit na výsledek' },
  ]
})
const activeLegend = computed(() => {
  if (!indoor.value) return mapMode.value === 'profile' ? legend.profile.slice(0, 2) : legend[mapMode.value]
  if (mapMode.value === 'cloud') return [ ['free', 'Podlaha'], ['occupied', 'Stěny a překážky'], ['unknown', 'Starší skeny'] ]
  if (mapMode.value === 'route' && recording.value?.speedTrial) return [ ...legend.route.slice(0, 2), ['occupied', 'Překážky'] ]
  if (mapMode.value === 'route') return [ ...legend.route.slice(0, 2), ['trees', 'Stěny a překážky'] ]
  return legend[mapMode.value]
})
const coverage = computed(() => {
  if (!indoor.value) return ''
  const positions = recording.value.frames.map(frame => frame.position)
  const east = positions.map(point => point[0])
  const up = positions.map(point => point[2])
  return `Výška ${decimal(Math.min(...up), 2)}–${decimal(Math.max(...up), 2)} m · boční rozsah ${decimal(Math.max(...east) - Math.min(...east), 2)} m`
})

const timeline = computed(() => {
  if (!recording.value) return []
  const { frames, length, checkpoints } = recording.value
  const start = { index: 0, label: 'První sken', detail: 'První měření ukazuje okolí startu.' }
  const end = { index: frames.length - 1, label: 'Konec záznamu', detail: `Uloženo ${decimal(frames.length, 0)} snímků měření.` }
  if (checkpoints?.length) {
    return [start, ...checkpoints, ...(checkpoints.some(point => point.index === end.index) ? [] : [end])]
      .sort((a, b) => a.index - b.index)
  }
  const mid = frames.findIndex(frame => frame.distance >= length / 2)
  const firstBend = frames.findIndex(frame => frame.distance >= 0.18 * length)
  const largest = frames.slice(firstBend, mid).reduce((max, frame, i) => (
    frame.occupied.length > frames[max].occupied.length ? i + firstBend : max
  ), firstBend)
  return [
    start,
    { index: largest, label: 'Nové překážky v mapě', detail: `Sken přidal ${frames[largest].occupied.length} obsazených voxelů.` },
    { index: mid, label: 'Polovina trasy', detail: `Od startu uletěno ${decimal(frames[mid].distance)} m.` },
    end,
  ].filter((event, index, events) => (index !== 1 || frames[largest].occupied.length > 0)
    && events.findIndex(item => item.index === event.index) === index)
})

const steps = computed(() => {
  if (!sample.value) return []
  const { position, frame, index } = sample.value
  return [
    { label: 'Poloha', icon: LocateFixed, data: `X ${decimal(position[0], 2)} · Y ${decimal(position[1], 2)} m`,
      detail: 'Poloha a orientace dronu určují, odkud vedou paprsky.' },
    { label: 'Snímání', icon: Radar, data: `${decimal(frame.hits.length / 4, 0)} zásahů`,
      detail: indoor.value ? 'Paprsky dopadají na podlahu, stěny a překážky.' : 'LiDAR zaznamená odrazy od kmenů a země.' },
    { label: 'Integrace', icon: Box, data: `+${frame.free.length} volných · +${frame.occupied.length} obsazených`,
      detail: 'Paprsky označí volný prostor a jejich zásahy překážky.' },
    { label: 'Mapa', icon: Layers3, data: `Snímek ${index + 1} / ${recording.value.frames.length}`,
      detail: 'Nová pozorování se skládají s těmi z předchozích snímků.' },
  ]
})

function setRecording(value) {
  const prepared = prepareRecording(value)
  pause()
  current.value = 0
  recording.value = prepared
  mapMode.value = prepared.speedTrial ? 'route' : prepared.world.layout === 'course' ? 'profile' : 'occupancy'
  const [,, z] = prepared.frames[0].position
  const { origin, resolution, size } = prepared.grid
  layer.value = Math.max(0, Math.min(size[2] - 1, Math.floor((z - origin[2]) / resolution)))
}

async function loadScenario(id = 'forest', scroll = false) {
  const scenario = [...scenarios, ...testRecordings].find(item => item.id === id)
  if (!scenario) return
  if (loadingScenario.value === id) return
  if (scenarioId.value === id && !loadingScenario.value) {
    if (scroll) document.getElementById('prehravac')?.scrollIntoView()
    return
  }
  loadError.value = ''
  importError.value = ''
  loadingScenario.value = id
  pause()
  const revision = ++loadRevision
  try {
    const response = await fetch(`${import.meta.env.BASE_URL}recordings/${scenario.file}.json`)
    if (!response.ok) throw new Error(`HTTP ${response.status}`)
    const data = await response.json()
    if (revision === loadRevision) {
      setRecording(data)
      scenarioId.value = id
      importStatus.value = ''
      importError.value = ''
      imported.value = false
      if (scroll) document.getElementById('prehravac')?.scrollIntoView()
    }
  } catch (error) {
    if (revision === loadRevision) {
      loadError.value = 'Ukázkový záznam se nepodařilo načíst. Zkus načtení znovu nebo otevři vlastní soubor.'
      if (recording.value) importError.value = loadError.value
      console.warn('ForestPilot recording', error)
    }
  } finally {
    if (revision === loadRevision) loadingScenario.value = ''
  }
}

async function importRecording(event) {
  const file = event.target.files?.[0]
  event.target.value = ''
  if (!file) return
  const revision = ++loadRevision
  loadingScenario.value = ''
  importError.value = ''
  importStatus.value = ''
  try {
    if (file.size > MAX_RECORDING_BYTES) throw new Error('Záznam může mít nejvýše 16 MB.')
    let data
    try { data = JSON.parse(await file.text()) }
    catch { throw new Error('Soubor nelze otevřít jako JSON.') }
    if (revision !== loadRevision) return
    setRecording(data)
    scenarioId.value = ''
    imported.value = true
    loadError.value = ''
    importStatus.value = `Otevřen záznam ${file.name}`
    document.getElementById('prehravac')?.scrollIntoView()
  } catch (error) {
    if (revision === loadRevision) importError.value = error.message
  }
}

function seek(time) {
  if (recording.value) current.value = Math.max(0, Math.min(recording.value.duration, time))
}

function tick(now) {
  if (!playing.value) return
  if (previousTime !== undefined) seek(current.value + (now - previousTime) / 1000 * speed.value)
  previousTime = now
  if (current.value >= recording.value.duration) pause()
  else animation = requestAnimationFrame(tick)
}

function pause() {
  playing.value = false
  previousTime = undefined
  cancelAnimationFrame(animation)
}

function togglePlay() {
  if (!recording.value) return
  if (playing.value) pause()
  else {
    if (current.value >= recording.value.duration) seek(0)
    playing.value = true
    animation = requestAnimationFrame(tick)
  }
}

function playFromCover() {
  if (!playing.value) togglePlay()
}

function jumpTo(index) {
  pause()
  seek(recording.value.frames[index].t)
  document.getElementById('prehravac')?.scrollIntoView()
}

function keyboard(event) {
  if (event.defaultPrevented || event.repeat || event.target.isContentEditable
      || event.target.closest('button, input, select, textarea, a, [tabindex]')) return
  if (event.code === 'Space') {
    event.preventDefault()
    togglePlay()
  }
}

function fullscreenChanged() {
  fullscreen.value = document.fullscreenElement === player.value
}

async function toggleFullscreen() {
  try {
    if (document.fullscreenElement) await document.exitFullscreen()
    else await player.value?.requestFullscreen()
  } catch {
    fullscreen.value = false
  }
}

onMounted(() => {
  loadScenario()
  window.addEventListener('keydown', keyboard)
  document.addEventListener('fullscreenchange', fullscreenChanged)
})
onBeforeUnmount(() => {
  loadRevision++
  pause()
  window.removeEventListener('keydown', keyboard)
  document.removeEventListener('fullscreenchange', fullscreenChanged)
})
</script>

<template>
  <header class="topbar">
    <div class="workspace topbar-inner">
      <a class="brand" href="#domu">
        <img :src="brandImage" width="35" height="35" alt="" />
        <span>ForestPilot</span>
      </a>
      <nav aria-label="Hlavní navigace">
        <a href="#scenare">Scénáře</a>
        <a href="#test-rychlosti">Test 100 m</a>
        <a href="#mapa">Mapy z průletu</a>
        <a href="#vypocet">Výpočet</a>
      </nav>
      <button class="import-button" type="button" @click="input.click()"><Upload :size="17" /> <span>Otevřít záznam</span></button>
      <input ref="input" type="file" accept=".json,application/json" class="sr-only" tabindex="-1" aria-label="Otevřít záznam ForestPilot JSON" @change="importRecording" />
    </div>
  </header>

  <main>
    <div v-if="importError || importStatus" class="notice" :class="{ error: importError }" role="status">
      <span>{{ importError || importStatus }}</span>
      <button type="button" @click="importError = ''; importStatus = ''">Zavřít</button>
    </div>
    <section id="domu" class="cover" aria-labelledby="page-title">
      <img class="cover-image" :src="coverImage" width="1774" height="887" alt="" fetchpriority="high" />
      <div class="workspace cover-inner">
        <div class="cover-copy">
          <div class="eyebrow"><span></span> Záznamy modelovaných letů</div>
          <h1 id="page-title">Průlety <em>dronu</em></h1>
          <p>Proleť lesem, budovou nebo překážkovou dráhou a sleduj, jak z měření LiDARu vzniká mapa.</p>
          <div class="cover-actions">
            <a class="cover-action" href="#scenare">Vybrat scénář</a>
            <a class="cover-action cover-action-secondary" href="#prehravac" @click="playFromCover"><Play :size="16" fill="currentColor" /> Přehrát průlet</a>
          </div>
        </div>
        <dl v-if="recording" class="cover-stats">
          <div><dt>Délka letu</dt><dd>{{ decimal(recording.length) }} <small>m</small></dd></div>
          <div><dt>Čas záznamu</dt><dd>{{ decimal(recording.duration, 2) }} <small>s</small></dd></div>
        </dl>
      </div>
    </section>

    <section id="scenare" class="scenarios-section" aria-labelledby="scenarios-title">
      <div class="workspace">
        <div class="section-lead">
          <h2 id="scenarios-title">Scénáře <em>letu</em></h2>
        </div>
        <div class="scenarios" role="group" aria-label="Výběr záznamu letu" :aria-busy="Boolean(loadingScenario)">
          <button v-for="scenario in scenarios" :key="scenario.id" class="scenario-card" type="button"
            :aria-pressed="scenarioId === scenario.id" @click="loadScenario(scenario.id, true)">
            <span class="scenario-icon"><component :is="scenario.icon" :size="23" /></span>
            <span class="scenario-name">{{ scenario.title }}</span>
            <span class="scenario-description">{{ scenario.description }}</span>
            <span class="scenario-label"><Activity v-if="loadingScenario === scenario.id" :size="15" /><Play v-else :size="13" />{{ loadingScenario === scenario.id ? 'Načítám' : scenarioId === scenario.id ? 'Vybraný záznam' : 'Otevřít záznam' }}</span>
          </button>
        </div>
      </div>
    </section>

    <SpeedTest :selected="scenarioId" @open="loadScenario($event, true)" />

    <section id="prehravac" class="replay-section" aria-labelledby="replay-title">
      <div class="workspace">
        <div class="section-lead">
          <div class="replay-heading">
            <div class="eyebrow"><span></span> {{ recording?.source === 'offline-model' ? 'Modelovaný let' : 'Letový záznam' }}<template v-if="recording?.id"> · {{ recording.id }}</template></div>
            <h2 id="replay-title">{{ runName }}</h2>
          </div>
          <div v-if="recording?.speedTrial" class="study-replay-info">
            <p>Podélná nájezdová rychlost {{ decimal(recording.speedTrial.kmh) }} km/h.<br />{{ recording.speedTrial.passed ? 'Minul překážky a dobrzdil na 100 m.' : recording.speedTrial.failure === 'avoidance' ? `Nedostatečný odstup po ${decimal(recording.length, 2)} m.` : 'Na 100 m měl stále nenulovou rychlost.' }}</p>
            <div class="study-replay-actions">
              <button v-for="marker in testMarkers" :key="marker.label" type="button" @click="jumpTo(marker.index)">{{ marker.label }}</button>
            </div>
          </div>
          <p v-else-if="coverage">{{ coverage }}<template v-if="recording.clearanceRadius"><br />Ověřená rezerva {{ decimal(recording.clearanceRadius, 2) }} m v modelu.</template></p>
          <p v-else>Časová osa propojuje pohled na let, trasu a změny mapy.</p>
        </div>
        <div v-if="!recording" class="load-state" role="status">
          <template v-if="loadError"><p>{{ loadError }}</p><button class="import-button" @click="loadScenario()">Načíst ukázkový let</button></template>
          <template v-else><Activity :size="22" /> Načítám záznam letu…</template>
        </div>

        <template v-else>
          <div class="view-grid">
            <section ref="player" class="panel player-panel" aria-labelledby="view-title">
              <div class="panel-header">
                <div class="panel-title"><Video :size="18" /><h3 id="view-title">Pohled na let</h3></div>
                <div class="segmented camera-tabs" role="group" aria-label="Pohled kamery">
                  <button :aria-pressed="camera === 'follow'" @click="camera = 'follow'">Za dronem</button>
                  <button :aria-pressed="camera === 'fpv'" @click="camera = 'fpv'">FPV</button>
                </div>
              </div>

              <div class="player-screen">
                <FlightView :recording="recording" :sample="sample" :camera="camera" :rays="showRays" />
                <div class="screen-vignette"></div>
                <span class="screen-corner top-left"></span><span class="screen-corner top-right"></span>
                <span class="screen-corner bottom-left"></span><span class="screen-corner bottom-right"></span>
                <div class="screen-tag"><span></span>{{ camera === 'follow' ? 'SLEDOVACÍ KAMERA' : 'PALUBNÍ KAMERA' }}</div>
                <span class="screen-time">T + {{ clock(current) }}</span>
                <div v-if="camera === 'fpv'" class="reticle" aria-hidden="true"><Focus :size="26" /></div>
                <div class="screen-side"><Building2 v-if="indoor" :size="16" /><Mountain v-else :size="16" />{{ recording.environment || 'Letová scéna' }}</div>
                <div class="screen-tools">
                  <button class="screen-button" :aria-pressed="showRays" :title="showRays ? 'Skrýt paprsky LiDARu' : 'Zobrazit paprsky LiDARu'" @click="showRays = !showRays"><Radar :size="17" /><span>LiDAR</span></button>
                  <button v-if="fullscreen || player?.requestFullscreen" class="screen-button" :aria-label="fullscreen ? 'Ukončit celou obrazovku' : 'Na celou obrazovku'" :title="fullscreen ? 'Ukončit celou obrazovku' : 'Na celou obrazovku'" @click="toggleFullscreen"><Minimize v-if="fullscreen" :size="17" /><Maximize v-else :size="17" /></button>
                </div>
              </div>

              <div class="transport">
                <div class="scrubber">
                  <input v-model.number="current" type="range" min="0" :max="recording.duration" step="any" :style="{ '--progress': `${progress}%` }" aria-label="Čas přehrávání" :aria-valuetext="clock(current)" />
                  <div class="timeline-labels" aria-hidden="true"><span v-for="part in [0, 0.25, 0.5, 0.75, 1]" :key="part">{{ timecode(recording.duration * part, timeDigits === 2 ? 2 : 0) }}</span></div>
                </div>
                <div class="transport-row">
                  <div class="transport-buttons">
                    <button class="play-button" type="button" :aria-label="playing ? 'Pozastavit' : 'Přehrát'" :title="playing ? 'Pozastavit (mezerník)' : 'Přehrát (mezerník)'" @click="togglePlay"><Pause v-if="playing" :size="19" fill="currentColor" /><Play v-else :size="19" fill="currentColor" /></button>
                    <button class="icon-button" type="button" :aria-label="`O ${skipLabel} zpět`" :title="`O ${skipLabel} zpět`" @click="seek(current - skipSeconds)"><SkipBack :size="18" /></button>
                    <button class="icon-button" type="button" :aria-label="`O ${skipLabel} vpřed`" :title="`O ${skipLabel} vpřed`" @click="seek(current + skipSeconds)"><SkipForward :size="18" /></button>
                    <span class="transport-time"><strong>{{ clock(current) }}</strong><span> / {{ clock(recording.duration) }}</span></span>
                  </div>
                  <label class="speed-control"><span class="sr-only">Rychlost přehrávání</span><select v-model.number="speed"><option :value="0.1">0,1×</option><option :value="0.25">0,25×</option><option :value="0.5">0,5×</option><option :value="1">1×</option><option :value="1.5">1,5×</option><option :value="2">2×</option></select></label>
                </div>
              </div>
            </section>

            <section id="mapa" class="panel map-panel" aria-labelledby="map-title">
              <div class="panel-header">
                <div class="panel-title"><Map :size="18" /><h3 id="map-title">Mapy z průletu</h3></div>
                <span class="map-step" title="Index uloženého snímku">{{ String(sample.index + 1).padStart(3, '0') }} / {{ recording.frames.length }}</span>
              </div>
              <div class="map-content">
                <div class="segmented map-tabs" role="group" aria-label="Druh mapy">
                  <button v-for="mode in modes" :key="mode.id" :aria-pressed="mapMode === mode.id" :aria-label="mode.name || mode.label" @click="mapMode = mode.id"><component :is="mode.icon" :size="14" />{{ mode.label }}</button>
                </div>
                <div class="map-screen">
                  <MapView :recording="recording" :sample="sample" :mode="mapMode" :layer="layer" />
                  <span class="map-caption">{{ { cloud: '3D · LIDAR', route: 'PŮDORYS · XY', occupancy: 'ŘEZ · XY', profile: 'VÝŠKA · TRASA' }[mapMode] }}</span>
                </div>
                <div class="map-legend">
                  <span v-for="[key, label] in activeLegend" :key="key"><i :class="`legend-${key}`"></i>{{ label }}</span>
                </div>
                <div v-if="mapMode === 'occupancy'" class="layer-control">
                  <div><label for="layer">Výška řezu</label><output>{{ decimal(altitude) }} m</output></div>
                  <input id="layer" v-model.number="layer" type="range" min="0" :max="recording.grid.size[2] - 1" step="1" :aria-valuetext="`${decimal(altitude)} metru`" />
                </div>
                <div v-else class="layer-control map-hint">
                  <template v-if="mapMode === 'cloud'">Tažením nebo šipkami otáčíš mračno bodů.</template>
                  <template v-else-if="mapMode === 'profile'">Výška nad podlahou či terénem podle uletěné vzdálenosti.</template>
                  <template v-else>{{ recording.speedTrial ? 'Boční osa je zvětšená, aby byly vidět úhyby.' : indoor ? 'Obrysy jsou ve výšce dronu.' : 'Tečkovaná trasa ukazuje zbytek uloženého letu.' }}</template>
                </div>
              </div>
            </section>
          </div>

          <section class="telemetry" aria-label="Telemetrie letu">
            <article class="metric"><span class="metric-icon"><Route :size="19" /></span><div><h3>{{ recording.speedTrial ? 'Postup koridorem' : 'Uletěná vzdálenost' }}</h3><p>{{ decimal(sample.distance, 2) }} <small>m</small></p><span v-if="recording.speedTrial">ze 100 m po ose koridoru</span><span v-else>z {{ decimal(recording.length) }} m trasy</span></div></article>
            <article class="metric"><span class="metric-icon"><Mountain :size="19" /></span><div><h3>Výška dronu</h3><p>{{ decimal(sample.position[2], 2) }} <small>m</small></p><span>Boční poloha X {{ decimal(sample.position[0], 2) }} m</span></div></article>
            <article class="metric"><span class="metric-icon"><Gauge :size="19" /></span><div><h3>Rychlost dronu</h3><p>{{ decimal(sample.speed, 2) }} <small>m/s</small></p><span>{{ decimal(sample.speed * 3.6) }} km/h podél trasy</span></div></article>
            <article class="metric"><span class="metric-icon"><Radar :size="19" /></span><div><h3>{{ indoor ? 'Nejbližší překážka' : 'Nejbližší kmen' }}</h3><p>{{ near }}</p><span>Podle aktuálního skenu</span></div></article>
          </section>
        </template>
      </div>
    </section>

    <section v-if="recording" id="data" class="processing" aria-labelledby="processing-title">
      <div class="workspace">
        <div class="section-lead">
          <h2 id="processing-title">Jak vzniká <em>mapa</em></h2>
          <span class="map-step">{{ recording.hz }} HZ · VOXEL {{ decimal(recording.grid.resolution) }} M</span>
        </div>
        <div class="pipeline">
          <article v-for="step in steps" :key="step.label" class="pipeline-step">
            <span class="step-icon"><component :is="step.icon" :size="19" /></span>
            <h3>{{ step.label }}</h3><span class="step-data">{{ step.data }}</span><p>{{ step.detail }}</p>
          </article>
        </div>
        <div class="analysis-grid">
          <div class="analysis-block">
            <h3>Události v záznamu</h3>
            <button v-for="event in timeline" :key="`${event.index}:${event.label}`" class="event" :class="{ reached: sample.index >= event.index }" @click="jumpTo(event.index)">
              <span class="event-time">{{ clock(recording.frames[event.index].t) }}</span><span><strong>{{ event.label }}</strong><small>{{ event.detail }}</small></span><Play :size="14" />
            </button>
          </div>
          <div class="analysis-block counts">
            <h3>Stav celé 3D mapy</h3>
            <div v-for="[key, label] in legend.occupancy" :key="key" class="count-row">
              <span><i :class="`legend-${key}`"></i>{{ label }}</span><strong>{{ decimal(mapCounts[key], 0) }}</strong>
            </div>
            <div class="count-bar" aria-hidden="true"><span v-for="[key] in legend.occupancy" :key="key" :class="`legend-${key}`" :style="{ flexGrow: mapCounts[key] }"></span></div>
            <p>Počty zahrnují všechny výškové vrstvy. Přepínač výšky mění pouze zobrazený řez.</p>
          </div>
        </div>
        <ComputeProfile v-if="!recording.speedTrial" :recording="recording" :index="sample.index" />
        <a v-else id="vypocet" class="study-back" href="#test-rychlosti">Zobrazit měření k rychlostnímu testu</a>
      </div>
    </section>
  </main>
  <footer class="footer">
    <div class="workspace footer-inner">
      <a class="brand" href="#domu"><img :src="brandImage" width="28" height="28" alt="" /><span>ForestPilot</span></a>
      <button v-if="imported" type="button" @click="loadScenario('forest', true)">Otevřít ukázkový let</button>
      <span v-else-if="recording" class="footer-caption"><Waypoints :size="16" /> {{ recording.frames.length }} snímků LiDARu</span>
    </div>
  </footer>
</template>
