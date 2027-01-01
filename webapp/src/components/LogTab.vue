<script setup lang="ts">
import { computed } from 'vue'
import { LED_STATUS_LIST } from '../ble/protocol'
import { useCalibrationBle } from '../composables/useCalibrationBle'
import { useEventLog } from '../composables/useEventLog'
import { usePowermeterBle } from '../composables/usePowermeterBle'
import { useWakeLock } from '../composables/useWakeLock'

const { autoReconnect } = usePowermeterBle()
const { wakeLockEnabled, setWakeLockEnabled } = useWakeLock()
const { showCalDiagnostics } = useCalibrationBle()
const { eventLog, clearLog } = useEventLog()

const wakeLockModel = computed({
  get: () => wakeLockEnabled.value,
  set: (val: boolean) => setWakeLockEnabled(val)
})
</script>

<template>
  <div class="space-y-3">
    <UCard :ui="{ body: 'p-3 sm:p-4 space-y-3' }">
      <template #header>
        <div class="text-sm font-semibold">Settings</div>
      </template>
      <div class="flex items-center justify-between">
        <div>
          <div class="text-sm font-medium">Auto-Reconnect</div>
          <div class="text-xs text-slate-400">Automatically reconnect on signal loss</div>
        </div>
        <USwitch v-model="autoReconnect" />
      </div>
      <div class="flex items-center justify-between">
        <div>
          <div class="text-sm font-medium">Keep Screen Awake</div>
          <div class="text-xs text-slate-400">Uses Wake Lock API while connected</div>
        </div>
        <USwitch v-model="wakeLockModel" />
      </div>
      <div class="flex items-center justify-between">
        <div>
          <div class="text-sm font-medium">Calibration Diagnostics</div>
          <div class="text-xs text-slate-400">Show raw HX711 plot and stats during calibration (requires Debug BLE)</div>
        </div>
        <USwitch v-model="showCalDiagnostics" />
      </div>
    </UCard>

    <UCard :ui="{ body: 'p-3 sm:p-4' }">
      <template #header>
        <div class="flex items-center justify-between">
          <span class="text-sm font-semibold">Status Log</span>
          <UButton color="neutral" variant="ghost" size="xs" icon="i-lucide-trash-2" :disabled="eventLog.length === 0" @click="clearLog">
            Clear
          </UButton>
        </div>
      </template>
      <div class="font-mono text-xs text-slate-300 max-h-56 overflow-y-auto space-y-0.5 leading-relaxed">
        <div v-if="eventLog.length === 0" class="text-slate-500">No events yet.</div>
        <div v-for="(entry, idx) in eventLog" :key="idx">
          <span class="text-slate-500">[{{ entry.time }}]</span> {{ entry.message }}
        </div>
      </div>
    </UCard>

    <UCard :ui="{ body: 'p-3 sm:p-4 space-y-2' }">
      <template #header>
        <div class="text-sm font-semibold">LED Codes (Reference)</div>
      </template>
      <div class="space-y-2 text-xs">
        <div class="flex items-start justify-between gap-2 pb-2 border-b border-slate-800/80">
          <UBadge color="primary" variant="subtle" size="sm">Advertising</UBadge>
          <div class="text-right text-slate-300">
            <div class="font-medium">1× Blue (40 ms / 2.0 s)</div>
            <div class="text-slate-400">Ready to connect (30 s timeout → Sleep)</div>
          </div>
        </div>
        <div
          v-for="item in LED_STATUS_LIST"
          :key="item.code"
          class="flex items-start justify-between gap-2 pb-2 border-b border-slate-800/80 last:border-b-0 last:pb-0"
        >
          <UBadge :color="item.color" variant="subtle" size="sm">{{ item.shortText }}</UBadge>
          <div class="text-right text-slate-300">
            <div class="font-medium">{{ item.pattern }}</div>
            <div class="text-slate-400">{{ item.meaning }}</div>
          </div>
        </div>
      </div>
    </UCard>
  </div>
</template>
