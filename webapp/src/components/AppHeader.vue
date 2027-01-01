<script setup lang="ts">
import { computed } from 'vue'
import { useCalibrationBle } from '../composables/useCalibrationBle'
import { usePowermeterBle } from '../composables/usePowermeterBle'

const {
  webBluetoothSupported,
  connectionState,
  isConnected,
  isConnecting,
  batteryLevel,
  connectOrDisconnect
} = usePowermeterBle()
const { ledMeta } = useCalibrationBle()

const statusLabel = computed(() => {
  if (connectionState.value === 'connected') return 'Connected'
  if (connectionState.value === 'connecting') return 'Connecting…'
  return 'Disconnected'
})

const statusColor = computed(() => {
  if (connectionState.value === 'connected') return 'success'
  if (connectionState.value === 'connecting') return 'warning'
  return 'neutral'
})
</script>

<template>
  <header class="flex flex-wrap items-center justify-between gap-3 mb-4">
    <div class="flex flex-col gap-1">
      <h1 class="text-lg sm:text-xl font-bold tracking-tight flex items-center gap-2">
        <UIcon name="i-lucide-zap" class="text-blue-400 size-5" />
        <span>BikePowermeter</span>
      </h1>
      <div class="flex flex-wrap items-center gap-1.5">
        <UBadge :color="statusColor" variant="subtle" size="sm">
          {{ statusLabel }}
        </UBadge>
        <UBadge v-if="batteryLevel !== null" color="neutral" variant="subtle" size="sm" icon="i-lucide-battery-charging">
          {{ batteryLevel }}%
        </UBadge>
        <UBadge v-if="ledMeta" :color="ledMeta.color" variant="soft" size="sm">
          Status: {{ ledMeta.shortText }}
        </UBadge>
      </div>
    </div>

    <UButton
      :color="isConnected || isConnecting ? 'error' : 'primary'"
      :icon="isConnected || isConnecting ? 'i-lucide-bluetooth-off' : 'i-lucide-bluetooth'"
      :loading="isConnecting && !isConnected"
      :disabled="!webBluetoothSupported"
      size="md"
      @click="connectOrDisconnect"
    >
      {{ isConnected || isConnecting ? 'Disconnect' : 'Connect' }}
    </UButton>
  </header>
</template>
