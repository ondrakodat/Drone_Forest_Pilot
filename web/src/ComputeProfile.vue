<script setup>
import { computed } from 'vue'
import { Cpu } from 'lucide-vue-next'
import { decimal, timecode } from './recording.js'

const props = defineProps({
  recording: { type: Object, required: true },
  index: { type: Number, required: true },
})

const profile = computed(() => props.recording.profile)
const timings = computed(() => profile.value?.scanMapMs || [])
const totals = computed(() => timings.value.map(([scan, map]) => scan + map))
const sorted = computed(() => [...totals.value].sort((a, b) => a - b))
const median = computed(() => {
  const values = sorted.value
  return (values[Math.floor((values.length - 1) / 2)] + values[Math.floor(values.length / 2)]) / 2
})
const p95 = computed(() => sorted.value[Math.ceil(sorted.value.length * 0.95) - 1])
const max = computed(() => Math.max(1, sorted.value.at(-1) || 0))
const budget = computed(() => 1_000 / props.recording.hz)
const onBudget = computed(() => totals.value.filter(ms => ms <= budget.value).length)
const active = computed(() => timings.value[props.index])
</script>

<template>
  <section id="vypocet" class="compute-profile" aria-labelledby="compute-title">
    <div class="compute-heading">
      <h3 id="compute-title"><Cpu :size="23" /> Výpočetní náročnost</h3>
      <span v-if="profile" class="compute-runtime">{{ profile.runtime }}</span>
    </div>
    <p v-if="!profile" class="compute-note">S tímto záznamem nebyla uložena měření výpočetního času.</p>
    <template v-else>
      <dl class="compute-metrics">
        <div><dt>Vytvoření celého záznamu</dt><dd>{{ decimal(profile.totalMs / 1000, 2) }} <small>s</small></dd></div>
        <div><dt>Medián jednoho snímku</dt><dd>{{ decimal(median, 2) }} <small>ms</small></dd></div>
        <div><dt>95. percentil snímku</dt><dd>{{ decimal(p95, 2) }} <small>ms</small></dd></div>
        <div><dt>Paprsků za snímek</dt><dd>{{ decimal(recording.sensor.rays, 0) }}</dd></div>
      </dl>
      <div class="compute-chart" role="img" :aria-label="`Čas výpočtu snímků v milisekundách. Aktuální sken ${decimal(active[0], 2)}, integrace mapy ${decimal(active[1], 2)}.`">
        <div class="compute-scale" aria-hidden="true"><span>{{ decimal(max, 1) }} ms</span><span>0</span></div>
        <div class="compute-bars" aria-hidden="true">
          <div v-for="([scan, map], i) in timings" :key="i" :class="{ 'current-bar': i === index }" class="compute-bar">
            <i :style="{ height: `${scan / max * 100}%` }" /><i :style="{ height: `${map / max * 100}%` }" />
          </div>
        </div>
      </div>
      <div class="compute-details">
        <span>{{ timecode(recording.frames[index].t, recording.duration < 10 ? 2 : 1) }}</span>
        <span><i class="compute-dot scan-dot" /> Výpočet skenu <strong>{{ decimal(active[0], 2) }} ms</strong></span>
        <span><i class="compute-dot map-dot" /> Integrace mapy <strong>{{ decimal(active[1], 2) }} ms</strong></span>
      </div>
      <p class="compute-note">Časy pocházejí z lokálního výpočtu modelu a voxelové mapy v Pythonu. Do intervalu {{ decimal(budget, 1) }} ms při {{ recording.hz }} Hz se vešlo {{ onBudget }} z {{ totals.length }} snímků.</p>
    </template>
  </section>
</template>
