<script setup lang="ts">
import { computed } from 'vue'
import {
  CAL_FLAG_CRANK,
  CAL_FLAG_L_CONNECTED,
  CAL_FLAG_L_OFFSET,
  CAL_FLAG_L_SCALE,
  CAL_FLAG_PARTIAL,
  CAL_FLAG_R_CONNECTED,
  CAL_FLAG_R_OFFSET,
  CAL_FLAG_R_SCALE,
  CAL_VALID_SCALE_L,
  CAL_VALID_SCALE_R,
  ScaleCalResult
} from '../ble/protocol'
import { useCalibrationBle } from '../composables/useCalibrationBle'
import { usePowermeterBle } from '../composables/usePowermeterBle'
import CalibrationConfigCard from './CalibrationConfigCard.vue'
import CalibrationDebugPanel from './CalibrationDebugPanel.vue'
import ScaleCalibrationCard from './ScaleCalibrationCard.vue'

const { mode, isConnected, hasDebugService, latestDebug } = usePowermeterBle()
const {
  hasControlPoint,
  hasConfigService,
  hasDebugRawChar,
  showCalDiagnostics,
  zeroCalPending,
  deviceConfig,
  configStatus,
  scaleCalStats,
  calDebugZero,
  calDebugVersion,
  ledMeta,
  startZeroCalibration,
  clearCalDebugCapture
} = useCalibrationBle()

const flags = computed(() => configStatus.value?.statusFlags ?? 0)
const leftConnected = computed(() => (flags.value & CAL_FLAG_L_CONNECTED) !== 0)
const rightConnected = computed(() => (flags.value & CAL_FLAG_R_CONNECTED) !== 0)
const anySensorConnected = computed(() => leftConnected.value || rightConnected.value)
const isPartialFallback = computed(() => (flags.value & CAL_FLAG_PARTIAL) !== 0)
const isScaleCalRunning = computed(() => scaleCalStats.value?.result === ScaleCalResult.InProgress)

const zeroTargetLabel = computed(() => {
  if (!configStatus.value) return '--'
  if (leftConnected.value && rightConnected.value) return 'Left & Right'
  if (leftConnected.value) return 'Left'
  if (rightConnected.value) return 'Right'
  return 'No sensor'
})

const liveAngleDeg = computed<number | null>(() => {
  if (mode.value !== 'debug' || !latestDebug.value) return null
  return ((((latestDebug.value.crankAngle * 180) / Math.PI) % 360) + 360) % 360
})

const isVerticalAngle = computed(() => {
  const a = liveAngleDeg.value
  return a !== null && (a <= 12 || a >= 348 || Math.abs(a - 180) <= 12)
})

const savedScaleLeft = computed<number | null>(() => {
  const cfg = deviceConfig.value
  return cfg && (cfg.validMask & CAL_VALID_SCALE_L) !== 0 && cfg.scaleLeft !== 0 ? cfg.scaleLeft : null
})

const savedScaleRight = computed<number | null>(() => {
  const cfg = deviceConfig.value
  return cfg && (cfg.validMask & CAL_VALID_SCALE_R) !== 0 && cfg.scaleRight !== 0 ? cfg.scaleRight : null
})
</script>

<template>
  <div class="space-y-3">
    <UAlert
      v-if="isConnected && !hasConfigService"
      color="warning"
      variant="subtle"
      icon="i-lucide-info"
      title="Config Service unavailable"
      description="The connected firmware does not expose the BLE config service (6E400010)."
    />

    <UCard :ui="{ body: 'p-3 sm:p-4 space-y-2' }">
      <template #header>
        <div class="text-sm font-semibold">Status</div>
      </template>
      <div class="flex flex-wrap gap-1.5">
        <UBadge :color="ledMeta?.color ?? 'neutral'" variant="subtle">
          Status: {{ ledMeta?.text ?? '--' }}
        </UBadge>
        <UBadge
          :color="(flags & CAL_FLAG_L_SCALE) !== 0 ? 'success' : configStatus && leftConnected ? 'warning' : 'neutral'"
          variant="subtle"
        >
          Scale L: {{ configStatus ? ((flags & CAL_FLAG_L_SCALE) !== 0 ? 'OK' : leftConnected ? 'missing' : 'disconnected') : '--' }}
        </UBadge>
        <UBadge
          :color="(flags & CAL_FLAG_R_SCALE) !== 0 ? 'success' : configStatus && rightConnected ? 'warning' : 'neutral'"
          variant="subtle"
        >
          Scale R: {{ configStatus ? ((flags & CAL_FLAG_R_SCALE) !== 0 ? 'OK' : rightConnected ? 'missing' : 'disconnected') : '--' }}
        </UBadge>
        <UBadge
          :color="(flags & CAL_FLAG_L_OFFSET) !== 0 ? 'success' : configStatus && leftConnected ? 'warning' : 'neutral'"
          variant="subtle"
        >
          Offset L: {{ configStatus ? ((flags & CAL_FLAG_L_OFFSET) !== 0 ? 'OK' : leftConnected ? 'needed' : 'disconnected') : '--' }}
        </UBadge>
        <UBadge
          :color="(flags & CAL_FLAG_R_OFFSET) !== 0 ? 'success' : configStatus && rightConnected ? 'warning' : 'neutral'"
          variant="subtle"
        >
          Offset R: {{ configStatus ? ((flags & CAL_FLAG_R_OFFSET) !== 0 ? 'OK' : rightConnected ? 'needed' : 'disconnected') : '--' }}
        </UBadge>
        <UBadge
          :color="(flags & CAL_FLAG_CRANK) !== 0 ? 'success' : configStatus ? 'error' : 'neutral'"
          variant="subtle"
        >
          Crank: {{ configStatus ? ((flags & CAL_FLAG_CRANK) !== 0 ? 'OK' : 'missing') : '--' }}
        </UBadge>
      </div>
      <UAlert
        v-if="isPartialFallback"
        color="warning"
        variant="subtle"
        icon="i-lucide-triangle-alert"
        title="Single-sided fallback active"
        description="Both HX711 sensors are connected, but only one side has a valid scale."
      />
    </UCard>

    <CalibrationConfigCard />

    <UCard :ui="{ body: 'p-3 sm:p-4 space-y-2.5' }">
      <template #header>
        <div class="flex items-center justify-between gap-2">
          <span class="text-sm font-semibold">Zero Offset (Pre-Ride)</span>
          <div class="flex items-center gap-1.5">
            <UBadge
              v-if="hasDebugService && mode === 'debug'"
              :color="isVerticalAngle ? 'success' : 'warning'"
              variant="subtle"
              size="sm"
            >
              {{ liveAngleDeg !== null ? `${liveAngleDeg.toFixed(0)}°${isVerticalAngle ? ' ✓' : ''}` : '--°' }}
            </UBadge>
            <UBadge
              :color="configStatus ? (anySensorConnected ? 'neutral' : 'error') : 'neutral'"
              variant="subtle"
              size="sm"
            >
              {{ zeroTargetLabel }}
            </UBadge>
          </div>
        </div>
      </template>

      <p class="text-xs text-slate-400">
        Hold the crank vertical (6 / 12 o'clock), unloaded and still.
      </p>

      <UButton
        color="warning"
        variant="soft"
        icon="i-lucide-scale"
        :loading="zeroCalPending"
        :disabled="!isConnected || !hasControlPoint || (configStatus !== null && !anySensorConnected) || zeroCalPending || isScaleCalRunning"
        block
        @click="startZeroCalibration"
      >
        Zero Offset
      </UButton>

      <CalibrationDebugPanel
        v-if="showCalDiagnostics && hasDebugRawChar && calDebugZero"
        :capture="calDebugZero"
        :version="calDebugVersion"
        :scale-left="savedScaleLeft"
        :scale-right="savedScaleRight"
        @clear="clearCalDebugCapture('zero')"
      />
    </UCard>

    <ScaleCalibrationCard />
  </div>
</template>
