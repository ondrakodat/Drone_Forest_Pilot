<script setup>
import { onMounted, ref } from 'vue'
import { Activity, CircleCheck, CircleX, Play } from 'lucide-vue-next'
import { decimal } from './recording.js'

defineProps({ selected: { type: String, default: '' } })
const emit = defineEmits(['open'])
const report = ref(null)
const unavailable = ref(false)

onMounted(async () => {
  try {
    const response = await fetch(`${import.meta.env.BASE_URL}recordings/speed-test-100m.json`)
    if (!response.ok) throw new Error(`HTTP ${response.status}`)
    report.value = await response.json()
  } catch (error) {
    unavailable.value = true
    console.warn('ForestPilot speed test', error)
  }
})
</script>

<template>
  <section id="test-rychlosti" class="speed-study" aria-labelledby="study-title">
    <div class="workspace">
      <div class="section-lead">
        <h2 id="study-title">Rychlostní test <em>100 m</em></h2>
        <p>Dron po detekci volí stranu úhybu, míjí {{ report?.obstaclesM?.length || 3 }} překážky a na konci musí dobrzdit. Karty uvádějí podélnou nájezdovou rychlost.</p>
      </div>
      <p v-if="!report" role="status">{{ unavailable ? 'Výsledky testu se nepodařilo načíst.' : 'Načítám výsledky měření…' }}</p>
      <template v-else>
        <div class="speed-study-results">
          <article class="speed-result pass" :class="{ selected: selected === 'speed-pass' }">
            <h3><CircleCheck :size="20" /> Nejrychlejší úspěšný pokus</h3>
            <p class="speed-result-value">{{ decimal(report.topPass.kmh) }} <small>km/h</small></p>
            <p>Minul všechny {{ report.topPass.avoidances }} překážky a zastavil na 100 m ve všech {{ report.scanPhases }} časových posunech skenu.</p>
            <button type="button" @click="emit('open', 'speed-pass')"><Play :size="14" /> Otevřít úspěšný záznam</button>
          </article>
          <article class="speed-result fail" :class="{ selected: selected === 'speed-fail' }">
            <h3><CircleX :size="20" /> První chybný pokus</h3>
            <p class="speed-result-value">{{ decimal(report.firstFail.kmh) }} <small>km/h</small></p>
            <p v-if="report.firstFail.failure === 'avoidance'">Po {{ decimal(report.firstFail.reachedM, 2) }} m chybělo při úhybu {{ decimal(-report.firstFail.marginM, 2) }} m k požadovanému odstupu. Nevyšlo {{ report.firstFail.failedPhases }} z {{ report.scanPhases }} posunů skenu.</p>
            <p v-else>Na hranici 100 m měl stále {{ decimal(report.firstFail.arrivalSpeedKmh, 2) }} km/h. Nevyšlo {{ report.firstFail.failedPhases }} z {{ report.scanPhases }} posunů skenu.</p>
            <button type="button" @click="emit('open', 'speed-fail')"><Play :size="14" /> Otevřít chybný záznam</button>
          </article>
        </div>

        <div class="study-readings">
          <div>
            <h3><Activity :size="18" /> Co zvládlo ROS 2 na tomto PC</h3>
            <dl>
              <div><dt>Vstupní LiDAR / hloubková kamera</dt><dd>{{ decimal(report.ros.lidarHz) }} / {{ decimal(report.ros.depthHz) }} Hz</dd></div>
              <div><dt>Vydané aktualizace mapy</dt><dd>{{ decimal(report.ros.mapHz, 2) }} Hz</dd></div>
              <div><dt>Integrace paprsků (p95)</dt><dd>{{ decimal(report.ros.rayP95Ms, 2) }} ms</dd></div>
              <div><dt>Od zprávy o mapě ke kandidátovi (p95)</dt><dd>{{ decimal(report.ros.candidateP95Ms, 2) }} ms</dd></div>
            </dl>
            <p>Při {{ decimal(report.reference.kmh, 0) }} km/h to odpovídá přibližně {{ decimal(report.reference.kmh / 3.6 / report.ros.lidarHz, 2) }} m mezi vstupy LiDARu a {{ decimal(report.reference.kmh / 3.6 / report.ros.mapHz, 2) }} m mezi vydanými mapami.</p>
          </div>
          <div>
            <h3>Proč {{ decimal(report.reference.kmh, 0) }} km/h neprošlo</h3>
            <p>Model po {{ decimal(report.reference.reachedM, 2) }} m nedodržel odstup u první překážky. Současný plánovač má v simulaci nastavený strop {{ decimal(report.plannerCapKmh) }} km/h. Brzdná funkce odmítla {{ report.plannerRejectedKmh.map(kmh => `${decimal(kmh, 2)} km/h`).join(' i ') }}.</p>
            <p>Test používá dosah {{ decimal(report.rangeM, 0) }} m, odstup {{ decimal(report.reserveM, 2) }} m a limit zrychlení {{ decimal(report.accelerationMps2) }} m/s² pro jednotlivé manévry. Reakční rozpočet {{ decimal(report.delayMs / 1000, 2) }} s vychází z měření ROS 2 nad záznamem z Gazeba.</p>
          </div>
        </div>

        <details class="study-trials">
          <summary>Výsledky všech rychlostí v kroku {{ decimal(report.stepKmh) }} km/h</summary>
          <table>
            <thead><tr><th>Rychlost</th><th>Neúspěšné posuny</th><th>Výsledek</th></tr></thead>
            <tbody><tr v-for="trial in report.trials" :key="trial.kmh"><td>{{ decimal(trial.kmh) }} km/h</td><td>{{ trial.failedPhases }} / {{ report.scanPhases }}</td><td>{{ trial.passed ? 'Objel překážky a zastavil' : trial.failure === 'avoidance' ? `Nedostatečný odstup po ${decimal(trial.reachedM, 2)} m` : 'Nedobrzdil' }}</td></tr></tbody>
          </table>
        </details>
      </template>
    </div>
  </section>
</template>
