<script setup lang="ts">
// Replan when the entrance changes. Playback only reads sampled poses,
// so pausing and scrubbing never invoke another search.
import { computed, onBeforeUnmount, onMounted, ref, shallowRef, watch } from 'vue'
import { drive } from './drive.mjs'
import type { Result } from './drive.worker'

const vehicle = ref<'van' | 'car'>('van')
const width = ref(3.2)
const site = computed(() => drive(vehicle.value, width.value))
const body = computed(() => site.value.profile)
const result = shallowRef<Result>()
const route = computed(() => result.value?.ok ? result.value : undefined)
const error = ref(false)
const position = ref(0)
const playing = ref(false)
const poses = computed(() => route.value?.poses ?? [site.value.start])
const pose = computed(() => poses.value[Math.round(position.value)]!)
const transform = computed(() => {
  const { x, y, heading } = pose.value
  return `translate(${x} ${y}) rotate(${heading * 180 / Math.PI})`
})
let frame = 0
let worker: Worker | undefined
let timer: number | undefined

function pause() {
  playing.value = false
  cancelAnimationFrame(frame)
}

function play() {
  if (playing.value) return pause()
  const last = poses.value.length - 1
  if (position.value >= last) position.value = 0
  playing.value = true
  const from = position.value
  const start = performance.now()
  function step(now: number) {
    position.value = Math.min(last, from + Math.max(0, now - start) * last / 7000)
    if (position.value >= last) return pause()
    frame = requestAnimationFrame(step)
  }
  frame = requestAnimationFrame(step)
}

function stop() {
  pause()
  window.clearTimeout(timer)
  worker?.terminate()
  worker = undefined
}

function request() {
  try {
    const task = new Worker(new URL('./drive.worker.ts', import.meta.url), { type: 'module' })
    worker = task
    task.onmessage = (event: MessageEvent<Result>) => {
      if (worker !== task) return
      result.value = event.data
      task.terminate()
    }
    task.onerror = () => {
      if (worker === task) error.value = true
      task.terminate()
    }
    task.postMessage({ vehicle: vehicle.value, width: width.value })
  } catch {
    error.value = true
  }
}

onMounted(request)
onBeforeUnmount(stop)
watch(site, () => {
  stop()
  position.value = 0
  result.value = undefined
  error.value = false
  timer = window.setTimeout(request, 100)
})
</script>

<template>
  <section aria-label="Drive through a gate" class="drive">
    <div class="controls">
      <label>Vehicle
        <select v-model="vehicle">
          <option value="van">Transit Custom</option>
          <option value="car">Yaris</option>
        </select>
      </label>
      <label>Gate · {{ width.toFixed(1) }} m
        <input v-model.number="width" type="range" min="2" max="4" step="0.1"
               :aria-valuetext="width.toFixed(1) + ' metres'">
      </label>
    </div>
    <svg viewBox="-10 -9.7 15.4 19.7" role="img"
         aria-label="Plan view looking down on a left turn from the street into a walled plot">
      <rect x="-10" y="-9.7" width="15.4" height="19.7" fill="var(--vp-c-bg-soft)" />
      <g transform="scale(1 -1)" stroke-width=".055">
        <rect x="-3" y="0" width="7.5" height="9" fill="var(--vp-c-bg)" />
        <rect x="-10" y="-9.45" width="15.4" height="9.45" fill="var(--vp-c-default-soft)" />
        <path d="M-10 -4.7H5.4" stroke="var(--vp-c-bg)" stroke-dasharray="1 .7" stroke-width=".1" />
        <path d="M-1.45 3V8.6H1.45V3" stroke="var(--vp-c-text-2)" fill="none" stroke-dasharray=".3 .15" />
        <circle cx="-2.15" cy="3" r="1.08" fill="#779c5333" stroke="#779c53" stroke-dasharray=".25 .08" />
        <polygon v-for="o in site.obstacles" :key="o.id" :points="o.polygon.join(' ')"
                 :fill="o.kind === 'post' ? 'currentColor' : 'var(--vp-c-text-2)'" />
        <g transform="translate(2.1 3.6)" fill="var(--vp-c-bg-soft)">
          <rect x=".14" y=".54" width="1.46" height="2.52" rx=".2" />
          <rect x=".22" y=".95" width="1.3" height="1.43" rx=".1" fill="var(--vp-c-text-2)" />
        </g>
        <path :d="`M${-width/2} .2h${width}`" stroke="currentColor" stroke-dasharray=".12 .12" />
        <g v-if="route" stroke="var(--vp-c-brand-1)">
          <path :d="route.outline" fill="var(--vp-c-brand-soft)" fill-rule="evenodd" />
          <g v-for="(wheel, i) in route.wheels" :key="i">
            <polygon :points="wheel.band" fill="var(--vp-c-brand-1)" fill-opacity=".22" stroke="none" />
            <polyline :points="wheel.front" fill="none" stroke-dasharray=".18 .1" />
            <polyline :points="wheel.rear" fill="none" stroke-width=".08" />
          </g>
        </g>
        <g :transform="transform">
          <rect :x="-body.rearOverhang" :y="-body.width/2" :width="body.length" :height="body.width"
                rx=".13" fill="var(--vp-c-brand-3)" stroke="var(--vp-c-bg)" />
          <rect :x="body.wheelbase - .7" :y=".17 - body.width/2" width=".73" :height="body.width - .34"
                rx=".08" fill="#bceae7" />
          <path d="M-.18 -.34L.18 0L-.18 .34" fill="none" stroke="white" stroke-width=".1" />
          <g v-for="x in [0, body.wheelbase]" :key="x">
            <rect v-for="side in [-1, 1]" :key="side" :x="x - .28" :y="side * body.trackWidth/2 - .1"
                  width=".56" height=".2" rx=".05" fill="#14232b" />
          </g>
        </g>
        <g v-if="route" stroke="var(--gap)" fill="none" stroke-width=".11">
          <polyline :points="route.segment.join(' ')" />
          <circle v-for="[x,y] in route.segment" :key="x + ',' + y" :cx="x" :cy="y" r=".12" />
        </g>
      </g>
      <g font-size=".58" fill="currentColor" transform="translate(-9.45 -8)">
        <text font-weight="600">{{ body.length }} × {{ body.width }} m</text>
        <path d="M0 1.25h1" stroke="var(--vp-c-brand-1)" stroke-width=".08" />
        <text x="1.3" y="1.45">Body</text>
        <path d="M0 2.45h1" stroke="var(--vp-c-brand-1)" opacity=".55" stroke-width=".32" />
        <text x="1.3" y="2.65">Wheels</text>
        <circle cx=".5" cy="3.65" r=".18" stroke="var(--gap)" stroke-width=".1" fill="none" />
        <text x="1.3" y="3.85">Min. gap</text>
        <path d="M0 5.65v.25h2v-.25" stroke="currentColor" fill="none" stroke-width=".06" />
        <text x="2.35" y="6.04">2 m</text>
      </g>
    </svg>
    <output>
      <template v-if="error">Could not run the planner. Reload to retry.</template>
      <template v-else-if="result">
        <strong v-if="route">{{ route.gap.distance.toFixed(3) }} m to {{ route.gap.id }}</strong>
        <span v-else-if="!result.ok">No route found ({{ result.reason }}). Try a wider gate.</span>
        <span v-if="route">{{ route.length.toFixed(2) }} m travel</span>
        <span>{{ result.ms.toFixed(1) }} ms planning</span>
      </template>
      <template v-else>Planning…</template>
    </output>
    <div class="controls">
      <button type="button" :disabled="!route" @click="play">{{ playing ? 'Pause' : 'Play' }}</button>
      <input v-model.number="position" type="range" aria-label="Position along route" min="0"
             :max="poses.length - 1" :disabled="!route" @input="pause">
    </div>
  </section>
</template>

<style scoped>
.drive { --gap: #b33c09; display: grid; gap: .65rem; font-size: .9rem; }
:global(.dark) .drive { --gap: #ffac70; }
.controls { display: flex; gap: 1rem; align-items: center; }
label { display: grid; gap: .15rem; }
label:last-child, input { flex: 1; min-width: 0; }
input { accent-color: var(--vp-c-brand-1); height: 2.5rem; width: 100%; }
select, button { padding: 0 .65rem; height: 2.5rem; border-radius: .35rem; }
select { appearance: auto; background: var(--vp-c-bg-soft); }
button { min-width: 6rem; color: white; background: var(--vp-c-brand-3); }
button:disabled { opacity: .55; }
:is(button, input, select):focus-visible { outline: 2px solid var(--vp-c-brand-1); outline-offset: 2px; }
svg { width: 100%; max-height: 30rem; background: var(--vp-c-bg-soft); border-radius: .4rem; }
output { display: flex; flex-wrap: wrap; justify-content: space-between; gap: 0 .8rem; }
strong { color: var(--gap); }
</style>
