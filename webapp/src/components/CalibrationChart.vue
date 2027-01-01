<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref, watch } from 'vue'
import type { CalChartPoint, CrankSide } from '../ble/protocol'

const props = defineProps<{
  samples: CalChartPoint[]
  version: number
  side: CrankSide | 'both'
  meanLeft?: number | null
  meanRight?: number | null
  decimals?: number
}>()

const RENDER_INTERVAL_MS = 50

const canvasRef = ref<HTMLCanvasElement | null>(null)
let resizeObserver: ResizeObserver | null = null
let lastRenderMs = 0

function formatTick(val: number): string {
  const d = props.decimals ?? 0
  return d <= 0 ? Math.round(val).toString() : val.toFixed(d)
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

  const padLeft = 58
  const padRight = 14
  const padTop = 10
  const padBottom = 20
  const plotW = rect.width - padLeft - padRight
  const plotH = rect.height - padTop - padBottom

  ctx.strokeStyle = 'rgba(148,163,184,0.18)'
  ctx.lineWidth = 1
  ctx.strokeRect(padLeft, padTop, plotW, plotH)

  const showLeft = props.side === 'left' || props.side === 'both'
  const showRight = props.side === 'right' || props.side === 'both'

  let yMin = Infinity
  let yMax = -Infinity
  let validCount = 0
  for (const s of props.samples) {
    if (showLeft && s.left !== null && Number.isFinite(s.left)) {
      if (s.left < yMin) yMin = s.left
      if (s.left > yMax) yMax = s.left
      validCount++
    }
    if (showRight && s.right !== null && Number.isFinite(s.right)) {
      if (s.right < yMin) yMin = s.right
      if (s.right > yMax) yMax = s.right
      validCount++
    }
  }

  if (validCount < 2 || !Number.isFinite(yMin) || !Number.isFinite(yMax)) {
    ctx.fillStyle = '#64748b'
    ctx.font = '12px system-ui, sans-serif'
    ctx.textAlign = 'center'
    ctx.fillText('Waiting for raw samples…', padLeft + plotW / 2, padTop + plotH / 2 + 4)
    return
  }

  if (yMax === yMin) {
    const pad = (props.decimals ?? 0) > 0 ? 0.5 : 1
    yMin -= pad
    yMax += pad
  }

  const margin = (yMax - yMin) * 0.1
  const lo = yMin - margin
  const hi = yMax + margin
  const xMax = Math.max(0.1, props.samples[props.samples.length - 1]!.t)
  const mapX = (t: number) => padLeft + (t / xMax) * plotW
  const mapY = (v: number) => padTop + (1 - (v - lo) / (hi - lo)) * plotH

  // Horizontal grid line (midline)
  ctx.strokeStyle = 'rgba(148,163,184,0.12)'
  ctx.lineWidth = 1
  ctx.beginPath()
  const yMid = padTop + plotH / 2
  ctx.moveTo(padLeft, yMid)
  ctx.lineTo(padLeft + plotW, yMid)
  ctx.stroke()

  // Dashed mean lines
  const drawMean = (val: number | null | undefined, color: string) => {
    if (val === null || val === undefined || !Number.isFinite(val)) return
    const y = mapY(val)
    ctx.strokeStyle = color
    ctx.lineWidth = 1
    ctx.setLineDash([4, 4])
    ctx.beginPath()
    ctx.moveTo(padLeft, y)
    ctx.lineTo(padLeft + plotW, y)
    ctx.stroke()
    ctx.setLineDash([])
  }

  if (showLeft) drawMean(props.meanLeft, 'rgba(59,130,246,0.55)')
  if (showRight) drawMean(props.meanRight, 'rgba(34,197,94,0.55)')

  const drawSeries = (key: 'left' | 'right', color: string) => {
    ctx.strokeStyle = color
    ctx.lineWidth = 2
    ctx.beginPath()
    let started = false
    for (const s of props.samples) {
      const v = s[key]
      if (v === null || !Number.isFinite(v)) {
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
  }

  if (showLeft) drawSeries('left', '#3b82f6')
  if (showRight) drawSeries('right', '#22c55e')

  // Axis labels
  ctx.font = '10px ui-monospace, monospace'
  ctx.fillStyle = '#94a3b8'
  ctx.textAlign = 'right'
  ctx.fillText(formatTick(yMax), padLeft - 5, padTop + 9)
  ctx.fillText(formatTick(yMin), padLeft - 5, padTop + plotH)

  ctx.textAlign = 'left'
  ctx.fillText('0.0s', padLeft, rect.height - 5)
  ctx.textAlign = 'right'
  ctx.fillText(`${xMax.toFixed(1)}s`, padLeft + plotW, rect.height - 5)
}

watch(
  () => props.version,
  () => render(false)
)

watch(
  [() => props.side, () => props.decimals],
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
  <canvas ref="canvasRef" class="w-full h-44 block" />
</template>
