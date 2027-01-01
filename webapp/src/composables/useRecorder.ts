import { computed, ref, shallowRef } from 'vue'
import {
  CYCLING_CSV_HEADER,
  DEBUG_CSV_HEADER,
  cyclingPacketToCsvLine,
  debugPacketToCsvLine,
  formatDuration,
  makeCsvFilename,
  type AppMode,
  type ChartSample,
  type CyclingPacket,
  type DebugPacket
} from '../ble/protocol'

const CHART_WINDOW_S = 10

const isRecording = ref(false)
const csvRows = shallowRef<string[]>([])
const recordStartMs = ref<number | null>(null)
const rateHz = ref(0)
const nowMs = ref(Date.now())
const chartSamples = shallowRef<ChartSample[]>([])
const chartVersion = ref(0)
const avgPowerW = ref(0)
const hasUnsavedRows = ref(false)

let recentTimestamps: number[] = []
let sampleBuffer: ChartSample[] = []
let rowBuffer: string[] = []
let powerSum = 0
let powerCount = 0
let durationTimer: number | null = null

function startDurationTicker(): void {
  if (durationTimer !== null) return
  durationTimer = window.setInterval(() => {
    if (isRecording.value) {
      nowMs.value = Date.now()
    }
  }, 500)
}

export function useRecorder() {
  startDurationTicker()

  const packetCount = computed(() => csvRows.value.length)
  const hasRows = computed(() => csvRows.value.length > 0)
  const elapsedFormatted = computed(() => {
    if (recordStartMs.value === null) return '00:00'
    return formatDuration(nowMs.value - recordStartMs.value)
  })

  function ensureStarted(): void {
    if (!isRecording.value) {
      isRecording.value = true
      if (recordStartMs.value === null) {
        recordStartMs.value = Date.now()
      }
      nowMs.value = Date.now()
    }
  }

  function toggleRecording(): boolean {
    isRecording.value = !isRecording.value
    if (isRecording.value && recordStartMs.value === null) {
      recordStartMs.value = Date.now()
    }
    nowMs.value = Date.now()
    return isRecording.value
  }

  function pushBatch(
    mode: AppMode,
    packets: Array<DebugPacket | CyclingPacket>,
    chartSecond: (pkt: DebugPacket | CyclingPacket) => number
  ): void {
    if (packets.length === 0) return

    for (const pkt of packets) {
      const wallS = pkt.timestamp
      recentTimestamps.push(wallS)

      if (isRecording.value) {
        rowBuffer.push(
          mode === 'debug'
            ? debugPacketToCsvLine(pkt as DebugPacket)
            : cyclingPacketToCsvLine(pkt as CyclingPacket)
        )
        hasUnsavedRows.value = true
      }

      const power =
        mode === 'debug'
          ? (pkt as DebugPacket).powerFiltered
          : (pkt as CyclingPacket).instantaneousPower

      if (Number.isFinite(power)) {
        powerSum += power
        powerCount++
        avgPowerW.value = powerSum / powerCount
      }

      sampleBuffer.push({ t: wallS, power, second: chartSecond(pkt) })
    }

    const latestWallS = packets[packets.length - 1]!.timestamp
    while (recentTimestamps.length > 1 && latestWallS - recentTimestamps[0]! > 2.0) {
      recentTimestamps.shift()
    }
    if (recentTimestamps.length >= 2 && latestWallS > recentTimestamps[0]!) {
      rateHz.value = (recentTimestamps.length - 1) / (latestWallS - recentTimestamps[0]!)
    } else {
      rateHz.value = 0
    }

    while (sampleBuffer.length > 1 && latestWallS - sampleBuffer[0]!.t > CHART_WINDOW_S) {
      sampleBuffer.shift()
    }

    if (isRecording.value) {
      csvRows.value = rowBuffer.slice()
      nowMs.value = Date.now()
    }
    chartSamples.value = sampleBuffer
    chartVersion.value++
  }

  function resetRate(): void {
    recentTimestamps = []
    rateHz.value = 0
  }

  function clearRecording(): void {
    rowBuffer = []
    csvRows.value = []
    sampleBuffer = []
    chartSamples.value = []
    chartVersion.value++
    powerSum = 0
    powerCount = 0
    avgPowerW.value = 0
    hasUnsavedRows.value = false
    recordStartMs.value = isRecording.value ? Date.now() : null
    nowMs.value = Date.now()
  }

  function downloadCsv(mode: AppMode): string | null {
    if (rowBuffer.length === 0) return null
    const header = mode === 'debug' ? DEBUG_CSV_HEADER : CYCLING_CSV_HEADER
    const content = `${header}\n${rowBuffer.join('\n')}\n`
    const blob = new Blob([content], { type: 'text/csv;charset=utf-8' })
    const url = URL.createObjectURL(blob)
    const filename = makeCsvFilename(mode)
    const a = document.createElement('a')
    a.href = url
    a.download = filename
    document.body.appendChild(a)
    a.click()
    document.body.removeChild(a)
    URL.revokeObjectURL(url)
    hasUnsavedRows.value = false
    return filename
  }

  return {
    isRecording,
    packetCount,
    hasRows,
    hasUnsavedRows,
    rateHz,
    elapsedFormatted,
    avgPowerW,
    chartSamples,
    chartVersion,
    ensureStarted,
    toggleRecording,
    pushBatch,
    resetRate,
    clearRecording,
    downloadCsv
  }
}
