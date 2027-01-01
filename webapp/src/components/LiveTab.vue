<script setup lang="ts">
import { computed, ref } from 'vue'
import { CAL_VALID_CRANK, type AppMode } from '../ble/protocol'
import { useCalibrationBle } from '../composables/useCalibrationBle'
import { useEventLog } from '../composables/useEventLog'
import { usePowermeterBle } from '../composables/usePowermeterBle'
import { useRecorder } from '../composables/useRecorder'
import LiveChart from './LiveChart.vue'

const {
  mode,
  modeSwitching,
  isConnected,
  hasDebugService,
  needsOffsetCompensation,
  latestDebug,
  latestCycling,
  crankRpm,
  switchMode
} = usePowermeterBle()
const { hasControlPoint, zeroCalPending, deviceConfig, startZeroCalibration } = useCalibrationBle()
const { addLog } = useEventLog()

const confirmSwitchOpen = ref(false)
const confirmClearOpen = ref(false)
const pendingSwitchMode = ref<AppMode | null>(null)

const {
  isRecording,
  packetCount,
  hasRows,
  rateHz,
  elapsedFormatted,
  avgPowerW,
  chartSamples,
  chartVersion,
  toggleRecording,
  downloadCsv,
  clearRecording
} = useRecorder()

const powerText = computed(() => {
  if (mode.value === 'debug') {
    return latestDebug.value ? `${latestDebug.value.powerFiltered.toFixed(1)} W` : '-- W'
  }
  return latestCycling.value ? `${latestCycling.value.instantaneousPower} W` : '-- W'
})

const powerSub = computed(() => {
  if (mode.value === 'debug') {
    return latestDebug.value ? `Instant: ${latestDebug.value.powerInstant.toFixed(1)} W` : 'Instant: -- W'
  }
  return latestCycling.value ? `Flags: 0x${latestCycling.value.flags.toString(16)}` : 'Flags: --'
})

const cadenceText = computed(() => {
  if (mode.value === 'debug') {
    if (!latestDebug.value) return '-- RPM'
    return `${((latestDebug.value.omega * 60) / (2 * Math.PI)).toFixed(1)} RPM`
  }
  return `${crankRpm.value.toFixed(1)} RPM`
})

const cadenceSub = computed(() => {
  if (mode.value === 'debug') return `Crank: ${crankRpm.value.toFixed(1)} RPM`
  return 'From crank events'
})

const thirdLabel = computed(() => (mode.value === 'debug' ? 'Force L' : 'Balance'))
const thirdText = computed(() => {
  if (mode.value === 'debug') {
    return latestDebug.value ? `${latestDebug.value.fLeft.toFixed(1)} N` : '-- N'
  }
  const bal = latestCycling.value?.pedalPowerBalance
  if (bal === null || bal === undefined) return '-- %'
  return `${bal.toFixed(1)} / ${(100 - bal).toFixed(1)} %`
})
const thirdSub = computed(() => {
  if (mode.value === 'debug') {
    return latestDebug.value ? `Right: ${latestDebug.value.fRight.toFixed(1)} N` : 'Right: -- N'
  }
  return 'Left / Right'
})

const cyclingTorqueNm = computed<number | null>(() => {
  if (!latestCycling.value) return null
  if (crankRpm.value <= 5) return 0
  const omega = (crankRpm.value * 2 * Math.PI) / 60
  return Math.max(0, latestCycling.value.instantaneousPower) / omega
})

const torqueText = computed(() => {
  if (mode.value === 'debug') {
    return latestDebug.value ? `${latestDebug.value.torque.toFixed(2)} Nm` : '-- Nm'
  }
  return cyclingTorqueNm.value !== null ? `${cyclingTorqueNm.value.toFixed(1)} Nm` : '-- Nm'
})
const torqueSub = computed(() => {
  if (mode.value === 'debug') {
    return latestDebug.value ? `ω: ${latestDebug.value.omega.toFixed(2)} rad/s` : 'ω: -- rad/s'
  }
  const cfg = deviceConfig.value
  if (cyclingTorqueNm.value !== null && cfg && (cfg.validMask & CAL_VALID_CRANK) !== 0 && cfg.crankLengthMm > 0) {
    const avgForceN = cyclingTorqueNm.value / (cfg.crankLengthMm / 1000)
    return `Avg Force: ${avgForceN.toFixed(0)} N`
  }
  return ''
})

const fifthLabel = computed(() => (mode.value === 'debug' ? 'Angle / Revs' : 'Revolutions'))
const angleText = computed(() => {
  if (mode.value === 'debug' && latestDebug.value) {
    const deg = (((latestDebug.value.crankAngle * 180) / Math.PI) % 360 + 360) % 360
    return `${deg.toFixed(0)}°`
  }
  if (mode.value === 'cycling') {
    return latestCycling.value?.crankRevolutions !== null && latestCycling.value?.crankRevolutions !== undefined
      ? String(latestCycling.value.crankRevolutions)
      : '--'
  }
  return '--°'
})
const revsSub = computed(() => {
  if (mode.value === 'debug') {
    return `Revs: ${latestDebug.value?.crankRevolutions ?? '--'}`
  }
  return `Ø ${avgPowerW.value.toFixed(0)} W`
})

function onToggleRecord(): void {
  const active = toggleRecording()
  addLog(active ? 'Recording started.' : 'Recording paused.')
}

function onSaveCsv(): void {
  const filename = downloadCsv(mode.value)
  if (filename) {
    addLog(`CSV saved: ${filename} (${packetCount.value} rows)`)
  }
}

function onClear(): void {
  if (!hasRows.value) return
  confirmClearOpen.value = true
}

function onConfirmClear(): void {
  confirmClearOpen.value = false
  clearRecording()
  addLog('Recording cleared.')
}

function onSwitchMode(next: AppMode): void {
  if (modeSwitching.value || mode.value === next) return
  if (next === 'debug' && isConnected.value && !hasDebugService.value) return
  if (hasRows.value) {
    pendingSwitchMode.value = next
    confirmSwitchOpen.value = true
    return
  }
  void switchMode(next)
}

function onCancelSwitchMode(): void {
  confirmSwitchOpen.value = false
  pendingSwitchMode.value = null
}

async function onConfirmSwitchMode(): Promise<void> {
  const next = pendingSwitchMode.value
  confirmSwitchOpen.value = false
  pendingSwitchMode.value = null
  if (next) {
    await switchMode(next)
  }
}

const pendingSwitchLabel = computed(() =>
  pendingSwitchMode.value === 'debug' ? 'Debug' : 'Cycling (2A63)'
)
</script>

<template>
  <div class="space-y-3">
    <div class="grid grid-cols-2 gap-2">
      <UButton
        :color="mode === 'debug' ? 'primary' : 'neutral'"
        :variant="mode === 'debug' ? 'solid' : 'outline'"
        :loading="modeSwitching && mode === 'debug'"
        :disabled="modeSwitching || (isConnected && !hasDebugService)"
        block
        @click="onSwitchMode('debug')"
      >
        {{ isConnected && !hasDebugService ? 'Debug (off)' : 'Debug' }}
      </UButton>
      <UButton
        :color="mode === 'cycling' ? 'primary' : 'neutral'"
        :variant="mode === 'cycling' ? 'solid' : 'outline'"
        :loading="modeSwitching && mode === 'cycling'"
        :disabled="modeSwitching"
        block
        @click="onSwitchMode('cycling')"
      >
        Cycling (2A63)
      </UButton>
    </div>

    <UAlert
      v-if="isConnected && !hasDebugService"
      color="info"
      variant="subtle"
      icon="i-lucide-info"
      title="BLE Debug inactive"
      description="DEBUG_VIA_BLE is disabled on the connected firmware. Only Cycling (2A63) is available."
    />

    <UModal
      v-model:open="confirmSwitchOpen"
      title="Switch mode?"
      :description="`Switching to '${pendingSwitchLabel}' will clear all ${packetCount} recorded rows. The BLE connection stays active.`"
    >
      <template #footer>
        <div class="flex justify-end gap-2 w-full">
          <UButton color="neutral" variant="outline" @click="onCancelSwitchMode">
            Cancel
          </UButton>
          <UButton color="warning" icon="i-lucide-trash-2" @click="onConfirmSwitchMode">
            Clear data &amp; switch
          </UButton>
        </div>
      </template>
    </UModal>

    <UModal
      v-model:open="confirmClearOpen"
      title="Clear recording?"
      :description="`Delete all ${packetCount} recorded rows?`"
    >
      <template #footer>
        <div class="flex justify-end gap-2 w-full">
          <UButton color="neutral" variant="outline" @click="confirmClearOpen = false">
            Cancel
          </UButton>
          <UButton color="error" icon="i-lucide-trash-2" @click="onConfirmClear">
            Clear data
          </UButton>
        </div>
      </template>
    </UModal>

    <UAlert
      v-if="isConnected && needsOffsetCompensation"
      color="warning"
      variant="subtle"
      icon="i-lucide-triangle-alert"
      title="Zero-offset calibration recommended"
      description="Hold the crank unloaded and still, then tap 'Zero Offset' below."
    />

    <div class="grid grid-cols-2 sm:grid-cols-3 gap-2">
      <UCard :ui="{ body: 'p-3 sm:p-4' }">
        <div class="text-xs text-slate-400 uppercase tracking-wide">Power</div>
        <div class="text-2xl font-bold tabular-nums mt-0.5">{{ powerText }}</div>
        <div class="text-xs text-slate-400 tabular-nums mt-0.5">{{ powerSub }}</div>
      </UCard>

      <UCard :ui="{ body: 'p-3 sm:p-4' }">
        <div class="text-xs text-slate-400 uppercase tracking-wide">Cadence</div>
        <div class="text-2xl font-bold tabular-nums mt-0.5">{{ cadenceText }}</div>
        <div class="text-xs text-slate-400 tabular-nums mt-0.5">{{ cadenceSub }}</div>
      </UCard>

      <UCard :ui="{ body: 'p-3 sm:p-4' }">
        <div class="text-xs text-slate-400 uppercase tracking-wide">{{ thirdLabel }}</div>
        <div class="text-2xl font-bold tabular-nums mt-0.5">{{ thirdText }}</div>
        <div class="text-xs text-slate-400 tabular-nums mt-0.5">{{ thirdSub }}</div>
      </UCard>

      <UCard :ui="{ body: 'p-3 sm:p-4' }">
        <div class="text-xs text-slate-400 uppercase tracking-wide">Torque</div>
        <div class="text-2xl font-bold tabular-nums mt-0.5">{{ torqueText }}</div>
        <div class="text-xs text-slate-400 tabular-nums mt-0.5">{{ torqueSub }}</div>
      </UCard>

      <UCard :ui="{ body: 'p-3 sm:p-4' }">
        <div class="text-xs text-slate-400 uppercase tracking-wide">{{ fifthLabel }}</div>
        <div class="text-2xl font-bold tabular-nums mt-0.5">{{ angleText }}</div>
        <div class="text-xs text-slate-400 tabular-nums mt-0.5">{{ revsSub }}</div>
      </UCard>

      <UCard :ui="{ body: 'p-3 sm:p-4' }">
        <div class="text-xs text-slate-400 uppercase tracking-wide">Recording</div>
        <div class="text-2xl font-bold tabular-nums mt-0.5">{{ packetCount }}</div>
        <div class="text-xs text-slate-400 tabular-nums mt-0.5">
          {{ elapsedFormatted }} | {{ rateHz.toFixed(1) }} Hz
        </div>
      </UCard>
    </div>

    <UCard :ui="{ body: 'p-3 sm:p-4' }">
      <div class="flex items-center justify-between text-xs text-slate-400 mb-2">
        <div class="flex items-center gap-3">
          <span class="flex items-center gap-1.5">
            <span class="size-2.5 rounded-full bg-red-500 inline-block" />
            Power [W]
          </span>
          <span class="flex items-center gap-1.5">
            <span
              class="size-2.5 rounded-full inline-block"
              :class="mode === 'debug' ? 'bg-blue-500' : 'bg-green-500'"
            />
            {{ mode === 'debug' ? 'Force L [N]' : 'Cadence [RPM]' }}
          </span>
        </div>
        <span>10 s</span>
      </div>
      <LiveChart :samples="chartSamples" :version="chartVersion" :mode="mode" />
    </UCard>

    <div class="grid grid-cols-2 gap-2">
      <UButton
        :color="isRecording ? 'success' : 'neutral'"
        :variant="isRecording ? 'soft' : 'outline'"
        :icon="isRecording ? 'i-lucide-pause' : 'i-lucide-circle-dot'"
        size="lg"
        block
        @click="onToggleRecord"
      >
        {{ isRecording ? 'Recording: ON' : 'Recording: OFF' }}
      </UButton>
      <UButton
        color="neutral"
        variant="outline"
        icon="i-lucide-download"
        size="lg"
        :disabled="!hasRows"
        block
        @click="onSaveCsv"
      >
        Save CSV
      </UButton>
      <UButton
        color="neutral"
        variant="outline"
        icon="i-lucide-trash-2"
        size="lg"
        :disabled="!hasRows"
        block
        @click="onClear"
      >
        Clear Log
      </UButton>
      <UButton
        color="warning"
        variant="soft"
        icon="i-lucide-scale"
        size="lg"
        :loading="zeroCalPending"
        :disabled="!isConnected || !hasControlPoint || zeroCalPending"
        block
        @click="startZeroCalibration"
      >
        {{ zeroCalPending ? 'Zeroing…' : 'Zero Offset' }}
      </UButton>
    </div>
  </div>
</template>
