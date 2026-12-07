<script setup>
import { onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { Orbit } from 'lucide-vue-next'

const props = defineProps({
  recording: { type: Object, required: true },
  sample: { type: Object, required: true },
  camera: { type: String, required: true },
  rays: { type: Boolean, required: true },
})

const viewport = ref(null)
const status = ref('loading')
let scene
let observer
let animation
let disconnected = false
let revision = 0

function draw() {
  animation = undefined
  scene?.draw(props.sample, props.camera, props.rays)
}

function scheduleDraw() {
  if (animation === undefined) animation = requestAnimationFrame(draw)
}

async function load() {
  const request = ++revision
  status.value = 'loading'
  scene?.dispose()
  scene = undefined
  try {
    const { createFlightScene } = await import('./flightScene.js')
    if (disconnected || request !== revision) return
    scene = createFlightScene(viewport.value, props.recording)
    scene.resize()
    scene.ready(() => {
      if (disconnected || request !== revision) return
      status.value = 'ready'
      scheduleDraw()
    })
    scheduleDraw()
  } catch (error) {
    if (request === revision) status.value = 'unavailable'
    console.warn('ForestPilot WebGL', error)
  }
}

watch(() => props.recording, load)
watch(() => [props.sample, props.camera, props.rays], scheduleDraw)
onMounted(() => {
  observer = new ResizeObserver(() => {
    scene?.resize()
    scheduleDraw()
  })
  observer.observe(viewport.value)
  load()
})
onBeforeUnmount(() => {
  disconnected = true
  observer?.disconnect()
  cancelAnimationFrame(animation)
  scene?.dispose()
})
</script>

<template>
  <div class="forest-view">
    <div ref="viewport" class="forest-viewport" :class="{ 'forest-ready': status === 'ready' }" />
    <div v-if="status !== 'ready'" class="forest-placeholder" role="status">
      <Orbit :size="29" />
      <span>{{ status === 'loading' ? 'Načítám 3D scénu…' : '3D pohled vyžaduje WebGL 2' }}</span>
      <small v-if="status === 'unavailable'">Mapy a telemetrie zůstávají dostupné.</small>
    </div>
  </div>
</template>
