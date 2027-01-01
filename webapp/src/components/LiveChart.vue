<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref, watch } from 'vue'
import type { AppMode, ChartSample } from '../ble/protocol'

const props = defineProps<{
  samples: ChartSample[]
  version: number
  mode: AppMode
}>()

const CHART_WINDOW_S = 10
const RENDER_INTERVAL_MS = 66

const canvasRef = ref<HTMLCanvasElement | null>(null)
let resizeObserver: ResizeObserver | null = null
let lastRenderMs = 0

function drawSeries(
  ctx: CanvasRenderingContext2D,
  samples: ChartSample[],
  key: 'power' | 'second',
  color: string,
  xMin: number,
  xMax: number,
  width: number,
  height: number,
  padLeft: number,
  padRight: number,
  padTop: number,
  padBottom: number
): { yMin: number; yMax: number } {
  const plotW = width - padLeft - padRight
  const plotH = height - padTop - padBottom
  let yMin = Infinity
  let yMax = -Infinity

  for (const s of samples) {
    const v = s[key]
    if (!Number.isFinite(v)) continue
    if (v < yMin) yMin = v
    if (v > yMax) yMax = v
  }
  if (!Number.isFinite(yMin) || !Number.isFinite(yMax)) return { yMin: 0, yMax: 0 }
  if (yMax === yMin) {
    yMin -= 1
    yMax += 1
  }

  const margin = (yMax - yMin) * 0.1
  const lo = yMin - margin
  const hi = yMax + margin
  const mapX = (t: number) => padLeft + ((t - xMin) / Math.max(0.001, xMax - xMin)) * plotW
  const mapY = (v: number) => padTop + (1 - (v - lo) / (hi - lo)) * plotH

  if (key === 'power' && lo < 0 && hi > 0) {
    const y0 = mapY(0)
    ctx.strokeStyle = 'rgba(148,163,184,0.35)'
    ctx.lineWidth = 1
    ctx.setLineDash([4, 4])
    ctx.beginPath()
    ctx.moveTo(padLeft, y0)
    ctx.lineTo(padLeft + plotW, y0)
    ctx.stroke()
    ctx.setLineDash([])
  }

  ctx.strokeStyle = color
  ctx.lineWidth = 2
  ctx.beginPath()
  let started = false
  for (const s of samples) {
    const v = s[key]
    if (!Number.isFinite(v)) {
      started = false
      continue
    }
    const x = mapX(s.t)
    const y = mapY(v)
    if (!started) {
      ctx.moveTo(x, y)
      started = true
    } else {
      ctx.lineTo(x, y)
    }
  }
  ctx.stroke()

  return { yMin, yMax }
}

function render(force = false): void {
  const canvas = canvasRef.value
  if (!canvas) return
  const nowMs = performance.now()
  if (!force && nowMs - lastRenderMs < RENDER_INTERVAL_MS) return
  lastRenderMs = nowMs

  const ctx = canvas.getContext('2d')
  if (!ctx) return

  const rect = canvas.getBoundingClientRect()
  const dpr = window.devicePixelRatio || 1
  const w = Math.max(1, Math.round(rect.width * dpr))
  const h = Math.max(1, Math.round(rect.height * dpr))
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w
    canvas.height = h
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
  ctx.clearRect(0, 0, rect.width, rect.height)

  const padLeft = 42
  const padRight = 42
  const padTop = 10
  const padBottom = 18
  const plotW = rect.width - padLeft - padRight
  const plotH = rect.height - padTop - padBottom

  ctx.strokeStyle = 'rgba(148,163,184,0.18)'
  ctx.lineWidth = 1
  ctx.strokeRect(padLeft, padTop, plotW, plotH)

  if (props.samples.length < 2) {
    ctx.fillStyle = '#64748b'
    ctx.font = '12px system-ui, sans-serif'
    ctx.textAlign = 'center'
    ctx.fillText('Waiting for data…', padLeft + plotW / 2, padTop + plotH / 2 + 4)
    return
  }

  const xMax = props.samples[props.samples.length - 1]!.t
  const xMin = xMax - CHART_WINDOW_S

  const pStats = drawSeries(ctx, props.samples, 'power', '#ef4444', xMin, xMax, rect.width, rect.height, padLeft, padRight, padTop, padBottom)
  const sColor = props.mode === 'debug' ? '#3b82f6' : '#22c55e'
  const sStats = drawSeries(ctx, props.samples, 'second', sColor, xMin, xMax, rect.width, rect.height, padLeft, padRight, padTop, padBottom)

  ctx.font = '10px ui-monospace, monospace'
  ctx.fillStyle = '#fca5a5'
  ctx.textAlign = 'right'
  ctx.fillText(pStats.yMax.toFixed(0), padLeft - 4, padTop + 9)
  ctx.fillText(pStats.yMin.toFixed(0), padLeft - 4, padTop + plotH)

  ctx.fillStyle = props.mode === 'debug' ? '#93c5fd' : '#86efac'
  ctx.textAlign = 'left'
  ctx.fillText(sStats.yMax.toFixed(0), padLeft + plotW + 4, padTop + 9)
  ctx.fillText(sStats.yMin.toFixed(0), padLeft + plotW + 4, padTop + plotH)
}

watch(
  () => props.version,
  () => render(false)
)

watch(
  () => props.mode,
  () => render(true)
)

onMounted(() => {
  render(true)
  if (canvasRef.value && typeof ResizeObserver !== 'undefined') {
    resizeObserver = new ResizeObserver(() => render(true))
    resizeObserver.observe(canvasRef.value)
  }
})

onBeforeUnmount(() => {
  resizeObserver?.disconnect()
  resizeObserver = null
})
</script>

<template>
  <canvas ref="canvasRef" class="w-full h-48 block" />
</template>
