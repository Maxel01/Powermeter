<script setup lang="ts">
import { computed } from 'vue'
import {
  computeSeriesStats,
  type CalChartPoint,
  type CalDebugCapture,
  type CalDebugSeriesStats
} from '../ble/protocol'
import CalibrationChart from './CalibrationChart.vue'

interface StatTile {
  label: string
  rawText: string
  forceText: string | null
  spanClass?: string
}

interface ChannelBlock {
  key: 'left' | 'right'
  heading: string | null
  headingClass: string
  tiles: StatTile[]
}

const props = defineProps<{
  capture: CalDebugCapture
  version: number
  scaleLeft?: number | null
  scaleRight?: number | null
  zeroRefMeanLeft?: number | null
  zeroRefMeanRight?: number | null
}>()

const emit = defineEmits<{
  (e: 'clear'): void
}>()

const samples = computed(() => {
  void props.version
  return props.capture.samples
})

const rawValsLeft = computed(() => {
  if (props.capture.side !== 'left' && props.capture.side !== 'both') return []
  return samples.value
    .map((s) => s.rawLeft)
    .filter((v): v is number => v !== null && Number.isFinite(v))
})

const rawValsRight = computed(() => {
  if (props.capture.side !== 'right' && props.capture.side !== 'both') return []
  return samples.value
    .map((s) => s.rawRight)
    .filter((v): v is number => v !== null && Number.isFinite(v))
})

const rawStatsLeft = computed(() => computeSeriesStats(rawValsLeft.value))
const rawStatsRight = computed(() => computeSeriesStats(rawValsRight.value))

function isValidScale(scale: number | null | undefined): scale is number {
  return scale !== null && scale !== undefined && Number.isFinite(scale) && scale !== 0
}

function toForceStats(
  rawVals: number[],
  rawStats: CalDebugSeriesStats | null,
  scale: number | null | undefined,
  zeroRefMean: number | null | undefined
): CalDebugSeriesStats | null {
  if (!rawStats || !isValidScale(scale)) return null
  const useRef =
    props.capture.kind === 'scale' &&
    props.capture.scalePhase === 'loaded' &&
    zeroRefMean !== null &&
    zeroRefMean !== undefined &&
    Number.isFinite(zeroRefMean)
  const refRaw = useRef ? zeroRefMean : rawStats.mean
  return computeSeriesStats(rawVals.map((r) => (r - refRaw) * scale))
}

const forceStatsLeft = computed(() =>
  toForceStats(rawValsLeft.value, rawStatsLeft.value, props.scaleLeft, props.zeroRefMeanLeft)
)

const forceStatsRight = computed(() =>
  toForceStats(rawValsRight.value, rawStatsRight.value, props.scaleRight, props.zeroRefMeanRight)
)

function buildTiles(raw: CalDebugSeriesStats, force: CalDebugSeriesStats | null): StatTile[] {
  return [
    { label: 'Min', rawText: String(Math.round(raw.min)), forceText: force ? `${force.min.toFixed(2)} N` : null },
    { label: 'Max', rawText: String(Math.round(raw.max)), forceText: force ? `${force.max.toFixed(2)} N` : null },
    { label: 'Spread', rawText: String(Math.round(raw.spread)), forceText: force ? `${force.spread.toFixed(2)} N` : null },
    { label: 'Mean', rawText: raw.mean.toFixed(1), forceText: force ? `${force.mean.toFixed(2)} N` : null },
    {
      label: 'Std (σ)',
      rawText: raw.std.toFixed(1),
      forceText: force ? `${force.std.toFixed(2)} N` : null,
      spanClass: 'col-span-2 sm:col-span-1'
    }
  ]
}

const channelBlocks = computed<ChannelBlock[]>(() => {
  const blocks: ChannelBlock[] = []
  if (rawStatsLeft.value) {
    blocks.push({
      key: 'left',
      heading: props.capture.side === 'both' ? 'Left [counts]' : null,
      headingClass: 'text-blue-400',
      tiles: buildTiles(rawStatsLeft.value, forceStatsLeft.value)
    })
  }
  if (rawStatsRight.value) {
    blocks.push({
      key: 'right',
      heading: props.capture.side === 'both' ? 'Right [counts]' : null,
      headingClass: 'text-green-400',
      tiles: buildTiles(rawStatsRight.value, forceStatsRight.value)
    })
  }
  return blocks
})

const chartPoints = computed<CalChartPoint[]>(() =>
  samples.value.map((s) => ({
    t: s.t,
    left: s.rawLeft,
    right: s.rawRight
  }))
)

const sampleCountLabel = computed(() => {
  if (props.capture.side === 'both') {
    return `L: ${rawStatsLeft.value?.count ?? 0} / R: ${rawStatsRight.value?.count ?? 0} samples`
  }
  const n = rawStatsLeft.value?.count ?? rawStatsRight.value?.count ?? 0
  return `${n} samples`
})

const maxAbsOmega = computed(() => {
  const list = samples.value
  if (list.length === 0) return null
  let maxVal = 0
  for (const s of list) {
    const a = Math.abs(s.omega)
    if (a > maxVal) maxVal = a
  }
  return maxVal
})

const durationS = computed(() => {
  const list = samples.value
  return list.length > 0 ? list[list.length - 1]!.t : 0
})

const title = computed(() => {
  const sideText = props.capture.side === 'left' ? 'Left' : props.capture.side === 'right' ? 'Right' : 'L & R'
  if (props.capture.kind === 'zero') {
    return `Zeroing (${sideText})`
  }
  if (props.capture.scalePhase === 'zero-ref') {
    return `Scale 90° Ref (${sideText})`
  }
  if (props.capture.scalePhase === 'loaded') {
    return `Scale Loaded (${sideText})`
  }
  return `Scale (${sideText})`
})
</script>

<template>
  <div class="border-t border-slate-800 pt-3 space-y-2.5">
    <div class="flex flex-wrap items-center justify-between gap-2">
      <span class="text-xs font-medium text-slate-300">{{ title }}</span>
      <div class="flex items-center gap-2">
        <UBadge :color="capture.active ? 'primary' : 'success'" variant="subtle" size="sm">
          {{ capture.active ? 'Recording…' : 'Completed' }}
        </UBadge>
        <UButton
          v-if="!capture.active"
          color="neutral"
          variant="ghost"
          size="xs"
          icon="i-lucide-trash-2"
          @click="emit('clear')"
        >
          Clear
        </UButton>
      </div>
    </div>

    <div class="flex flex-wrap items-center justify-between gap-2 text-xs text-slate-400 font-mono">
      <span>{{ sampleCountLabel }} · {{ durationS.toFixed(2) }} s</span>
      <span>max |ω|: {{ maxAbsOmega !== null ? `${maxAbsOmega.toFixed(2)} rad/s` : '--' }}</span>
    </div>

    <div class="flex flex-wrap items-center gap-3 text-[11px] text-slate-400">
      <span v-if="capture.side === 'left' || capture.side === 'both'" class="inline-flex items-center gap-1.5">
        <span class="inline-block w-3 h-0.5 bg-blue-500" /> Raw L [counts]
      </span>
      <span v-if="capture.side === 'right' || capture.side === 'both'" class="inline-flex items-center gap-1.5">
        <span class="inline-block w-3 h-0.5 bg-green-500" /> Raw R [counts]
      </span>
      <span class="inline-flex items-center gap-1.5">
        <span class="inline-block w-3 border-t border-dashed border-slate-400" /> Mean
      </span>
    </div>

    <CalibrationChart
      :samples="chartPoints"
      :version="version"
      :side="capture.side"
      :mean-left="rawStatsLeft?.mean ?? null"
      :mean-right="rawStatsRight?.mean ?? null"
      :decimals="0"
    />

    <div v-for="block in channelBlocks" :key="block.key" class="space-y-1">
      <div v-if="block.heading" class="text-[11px] font-medium" :class="block.headingClass">
        {{ block.heading }}
      </div>
      <div class="grid grid-cols-2 sm:grid-cols-5 gap-2 font-mono text-xs">
        <div
          v-for="tile in block.tiles"
          :key="tile.label"
          class="rounded bg-slate-950/60 px-2 py-1.5"
          :class="tile.spanClass"
        >
          <div class="text-[10px] text-slate-500 uppercase">{{ tile.label }}</div>
          <div class="text-slate-200 tabular-nums">{{ tile.rawText }}</div>
          <div v-if="tile.forceText" class="text-[10px] text-slate-400 tabular-nums">{{ tile.forceText }}</div>
        </div>
      </div>
    </div>
  </div>
</template>
