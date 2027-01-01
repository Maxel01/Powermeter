<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import type { StepperItem } from '@nuxt/ui'
import {
  CAL_FLAG_L_CONNECTED,
  CAL_FLAG_R_CONNECTED,
  CAL_VALID_SCALE_L,
  CAL_VALID_SCALE_R,
  ScaleCalResult,
  getScaleCalResultMeta
} from '../ble/protocol'
import { useCalibrationBle } from '../composables/useCalibrationBle'
import { useEventLog } from '../composables/useEventLog'
import { usePowermeterBle } from '../composables/usePowermeterBle'
import CalibrationDebugPanel from './CalibrationDebugPanel.vue'

const { mode, isConnected, hasDebugService, latestDebug } = usePowermeterBle()
const {
  hasConfigService,
  hasScaleCalChar,
  hasDebugRawChar,
  showCalDiagnostics,
  zeroCalPending,
  deviceConfig,
  configStatus,
  scaleCalStats,
  scaleZeroRefReady,
  scaleZeroRefMeanRaw,
  calDebugScale,
  calDebugVersion,
  wizSide,
  wizMassKg,
  startNativeScaleZeroRef,
  startNativeScaleCalibration,
  cancelNativeScaleCalibration,
  clearCalDebugCapture
} = useCalibrationBle()
const { addLog, notify } = useEventLog()

const wizMassInput = ref<string>(String(wizMassKg.value))
const scaleStep = ref<number>(0)

const flags = computed(() => configStatus.value?.statusFlags ?? 0)
const leftConnected = computed(() => (flags.value & CAL_FLAG_L_CONNECTED) !== 0)
const rightConnected = computed(() => (flags.value & CAL_FLAG_R_CONNECTED) !== 0)
const sideIsConnected = computed(() => (wizSide.value === 'left' ? leftConnected.value : rightConnected.value))
const isScaleCalRunning = computed(() => scaleCalStats.value?.result === ScaleCalResult.InProgress)
const sideZeroRefReady = computed(() => scaleZeroRefReady.value[wizSide.value])

const scaleStepperItems = computed<StepperItem[]>(() => [
  {
    slot: 'zero-ref',
    title: '1. Unloaded (90°)',
    description: 'Horizontal without weight',
    icon: 'i-lucide-move-horizontal'
  },
  {
    slot: 'loaded',
    title: '2. Loaded (90°)',
    description: 'Attach reference weight',
    icon: 'i-lucide-weight',
    disabled: !sideZeroRefReady.value
  }
])

watch(
  [sideZeroRefReady, wizSide],
  ([ready]) => {
    scaleStep.value = ready ? 1 : 0
  },
  { immediate: true }
)

watch(
  [leftConnected, rightConnected, configStatus],
  ([lConn, rConn, cfg]) => {
    if (!cfg || isScaleCalRunning.value) return
    if (lConn && !rConn && wizSide.value !== 'left') {
      wizSide.value = 'left'
    } else if (!lConn && rConn && wizSide.value !== 'right') {
      wizSide.value = 'right'
    }
  },
  { immediate: true }
)

const liveAngleDeg = computed<number | null>(() => {
  if (mode.value !== 'debug' || !latestDebug.value) return null
  return ((((latestDebug.value.crankAngle * 180) / Math.PI) % 360) + 360) % 360
})

const isHorizontalAngle = computed(() => {
  const a = liveAngleDeg.value
  return a !== null && (Math.abs(a - 90) <= 12 || Math.abs(a - 270) <= 12)
})

const sideOptions = computed(() => [
  {
    label: configStatus.value && !leftConnected.value ? 'Left (disconnected)' : 'Left',
    value: 'left',
    disabled: configStatus.value !== null && !leftConnected.value
  },
  {
    label: configStatus.value && !rightConnected.value ? 'Right (disconnected)' : 'Right',
    value: 'right',
    disabled: configStatus.value !== null && !rightConnected.value
  }
])

const scaleStatusBadge = computed<{ text: string; color: 'success' | 'neutral' } | null>(() => {
  if (configStatus.value && !sideIsConnected.value) {
    return { text: 'Disconnected', color: 'neutral' }
  }
  if (sideZeroRefReady.value) {
    return { text: '90° Ref OK', color: 'success' }
  }
  return null
})

const scaleCalMeta = computed(() =>
  scaleCalStats.value ? getScaleCalResultMeta(scaleCalStats.value.result) : null
)

const showScaleStats = computed(
  () => scaleCalStats.value !== null && scaleCalStats.value.result !== ScaleCalResult.Idle
)

const effectiveScaleLeft = computed<number | null>(() => {
  const s = scaleCalStats.value
  if (s && s.result === ScaleCalResult.Success && s.channel === 0 && s.computedScale !== 0) {
    return s.computedScale
  }
  const cfg = deviceConfig.value
  return cfg && (cfg.validMask & CAL_VALID_SCALE_L) !== 0 && cfg.scaleLeft !== 0 ? cfg.scaleLeft : null
})

const effectiveScaleRight = computed<number | null>(() => {
  const s = scaleCalStats.value
  if (s && s.result === ScaleCalResult.Success && s.channel === 1 && s.computedScale !== 0) {
    return s.computedScale
  }
  const cfg = deviceConfig.value
  return cfg && (cfg.validMask & CAL_VALID_SCALE_R) !== 0 && cfg.scaleRight !== 0 ? cfg.scaleRight : null
})

async function onStartScaleCal(): Promise<void> {
  const s = String(wizMassInput.value ?? '').trim().replace(',', '.')
  const val = s === '' ? Number.NaN : Number(s)
  if (!Number.isFinite(val) || val <= 0) {
    addLog('Please enter a valid reference weight [kg].')
    notify('Invalid reference weight [kg]', 'warning')
    return
  }
  wizMassKg.value = val
  await startNativeScaleCalibration(val)
}
</script>

<template>
  <UCard :ui="{ body: 'p-3 sm:p-4 space-y-3' }">
    <template #header>
      <div class="flex items-center justify-between gap-2">
        <span class="text-sm font-semibold">Scale Calibration (90°)</span>
        <div class="flex items-center gap-1.5">
          <UBadge
            v-if="hasDebugService && mode === 'debug'"
            :color="isHorizontalAngle ? 'success' : 'warning'"
            variant="subtle"
            size="sm"
          >
            {{ liveAngleDeg !== null ? `${liveAngleDeg.toFixed(0)}°${isHorizontalAngle ? ' ✓' : ''}` : '--°' }}
          </UBadge>
          <UBadge
            v-if="hasScaleCalChar && scaleStatusBadge"
            :color="scaleStatusBadge.color"
            variant="subtle"
            size="sm"
          >
            {{ scaleStatusBadge.text }}
          </UBadge>
        </div>
      </div>
    </template>

    <UAlert
      v-if="isConnected && hasConfigService && !hasScaleCalChar"
      color="warning"
      variant="subtle"
      icon="i-lucide-info"
      title="Firmware too old for native scale calibration"
      description="Characteristic 6E400013 was not found. Please update the firmware."
    />

    <div class="grid grid-cols-2 gap-3">
      <label class="space-y-1 text-xs text-slate-400">
        <span>Side</span>
        <USelect
          v-model="wizSide"
          :items="sideOptions"
          value-key="value"
          :disabled="isScaleCalRunning || (configStatus !== null && (!leftConnected || !rightConnected))"
          class="w-full"
        />
      </label>
      <label class="space-y-1 text-xs text-slate-400">
        <span>Reference Weight [kg]</span>
        <UInput v-model="wizMassInput" type="text" inputmode="decimal" :disabled="isScaleCalRunning" class="w-full" />
      </label>
    </div>

    <UStepper v-model="scaleStep" :items="scaleStepperItems" size="sm" :linear="false" class="w-full">
      <template #zero-ref>
        <div class="space-y-2.5 pt-1">
          <p class="text-xs text-slate-400">
            Hold the crank horizontal (3 / 9 o'clock) with no weight attached. Your riding zero offset stays unchanged.
          </p>
          <UButton
            v-if="!isScaleCalRunning"
            color="primary"
            variant="soft"
            icon="i-lucide-move-horizontal"
            :disabled="!hasScaleCalChar || (configStatus !== null && !sideIsConnected) || zeroCalPending"
            block
            @click="startNativeScaleZeroRef"
          >
            Measure 90° Reference
          </UButton>
          <UButton
            v-else
            color="error"
            variant="soft"
            icon="i-lucide-square"
            block
            @click="cancelNativeScaleCalibration"
          >
            Cancel ({{ scaleCalStats?.sampleCount ?? 0 }}/{{ scaleCalStats?.targetSamples ?? 250 }})
          </UButton>
        </div>
      </template>

      <template #loaded>
        <div class="space-y-2.5 pt-1">
          <p class="text-xs text-slate-400">
            Attach the reference weight in the same horizontal 90° position and keep the crank still.
          </p>
          <UButton
            v-if="!isScaleCalRunning"
            color="primary"
            icon="i-lucide-gauge"
            :disabled="!hasScaleCalChar || (configStatus !== null && !sideIsConnected) || !sideZeroRefReady || zeroCalPending"
            block
            @click="onStartScaleCal"
          >
            Calibrate Scale
          </UButton>
          <UButton
            v-else
            color="error"
            variant="soft"
            icon="i-lucide-square"
            block
            @click="cancelNativeScaleCalibration"
          >
            Cancel ({{ scaleCalStats?.sampleCount ?? 0 }}/{{ scaleCalStats?.targetSamples ?? 250 }})
          </UButton>
          <UButton
            v-if="!isScaleCalRunning"
            color="neutral"
            variant="ghost"
            size="xs"
            icon="i-lucide-rotate-ccw"
            block
            @click="scaleStep = 0"
          >
            Re-measure 90° Reference
          </UButton>
        </div>
      </template>
    </UStepper>

    <div
      v-if="showScaleStats && scaleCalStats"
      class="rounded-lg border border-slate-800 bg-slate-900/60 p-3 space-y-2"
    >
      <div class="flex flex-wrap items-center justify-between gap-2">
        <UBadge :color="scaleCalMeta?.color ?? 'neutral'" variant="subtle" size="sm">
          {{ scaleCalStats.channel === 0 ? 'Left' : 'Right' }}: {{ scaleCalMeta?.text }}
        </UBadge>
        <span class="font-mono text-xs text-slate-400">
          Samples: {{ scaleCalStats.sampleCount }} / {{ scaleCalStats.targetSamples }}
        </span>
      </div>

      <div class="rounded bg-slate-950/60 px-2 py-1.5 font-mono text-xs">
        <div class="text-[10px] text-slate-500 uppercase">Scale [N/count]</div>
        <div class="text-slate-200 tabular-nums">
          {{ scaleCalStats.computedScale !== 0 ? scaleCalStats.computedScale.toPrecision(7) : '--' }}
        </div>
      </div>
    </div>

    <CalibrationDebugPanel
      v-if="showCalDiagnostics && hasDebugRawChar && calDebugScale"
      :capture="calDebugScale"
      :version="calDebugVersion"
      :scale-left="effectiveScaleLeft"
      :scale-right="effectiveScaleRight"
      :zero-ref-mean-left="scaleZeroRefMeanRaw.left"
      :zero-ref-mean-right="scaleZeroRefMeanRaw.right"
      @clear="clearCalDebugCapture('scale')"
    />
  </UCard>
</template>
