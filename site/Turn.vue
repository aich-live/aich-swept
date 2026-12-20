<script setup lang="ts">
// Plan a quarter turn with the chosen rear axle radius.
// Keep model coordinates in metres and flip the SVG y axis.
import { computed, ref } from 'vue'
import { advance, axleRadius, car, plan, van } from '../dist/index.js'

const vehicle = ref<'car' | 'van'>('car')
const body = computed(() => vehicle.value === 'car' ? car : van)
const extra = ref(0)
const radius = computed(() => axleRadius(body.value) + extra.value)
const start = { x: 0, y: 0, heading: 0 }
const route = computed(() => {
  const v = body.value
  const r = radius.value
  const kerbRadius = Math.hypot(r + v.trackWidth / 2, v.wheelbase)
  const profile = { ...v, kerbRadius }
  const target = advance(start, { steer: 1, distance: r * Math.PI / 2 }, r)
  return plan({ start, profile, target, poseCap: 10 })
})

const outline = computed(() => {
  const result = route.value
  if (!result.ok) return ''
  return result.envelope.flat().map(ring => 'M' + ring.join('L') + 'Z').join(' ')
})
const span = computed(() => radius.value + body.value.length + 2)
</script>

<template>
  <section class="turn">
    <label>Vehicle
      <select v-model="vehicle">
        <option value="car">Yaris</option>
        <option value="van">Transit Custom</option>
      </select>
    </label>
    <label>Rear axle radius · {{ radius.toFixed(2) }} m
      <input v-model.number="extra" type="range" min="0" max="8" step="0.1"
             :aria-valuetext="radius.toFixed(2) + ' metres'">
    </label>
    <template v-if="route.ok">
      <svg :viewBox="`-2 ${2 - span} ${span} ${span}`" role="img"
           aria-label="Quarter turn from east to north">
        <g transform="scale(1 -1)" stroke-width=".04" fill="none">
          <path :d="outline" fill-rule="evenodd" fill="var(--vp-c-brand-soft)" stroke="var(--vp-c-brand-1)" />
          <polyline :points="route.poses.map(p => [p.x, p.y]).join(' ')"
                    stroke="currentColor" stroke-dasharray=".14 .1" />
          <rect v-for="(pose, i) in [start, route.poses[route.poses.length - 1]]" :key="i"
                :transform="`translate(${pose.x} ${pose.y}) rotate(${pose.heading * 180 / Math.PI})`"
                :x="-body.rearOverhang" :y="-body.width / 2" :width="body.length"
                :height="body.width" stroke="currentColor" />
        </g>
      </svg>
      <output>Travel {{ route.length.toFixed(2) }} m · Body {{ body.length }} × {{ body.width }} m</output>
    </template>
    <output v-else>Unable to plan turn ({{ route.reason }}).</output>
  </section>
</template>

<style scoped>
.turn {
  display: grid;
  gap: 1rem;
  padding: 1rem;
  border: 1px solid var(--vp-c-divider);
  border-radius: 8px;
}
label { display: grid; gap: .4rem; }
select {
  appearance: auto;
  background: var(--vp-c-bg-soft);
  padding: .5rem;
  border-radius: 4px;
}
input { accent-color: var(--vp-c-brand-1); }
svg { width: 100%; max-height: 24rem; }
output { text-align: center; }
</style>
