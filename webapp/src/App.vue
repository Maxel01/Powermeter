<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted } from 'vue'
import { useCalibrationBle } from './composables/useCalibrationBle'
import { useEventLog } from './composables/useEventLog'
import { usePowermeterBle } from './composables/usePowermeterBle'
import { useRecorder } from './composables/useRecorder'
import AppHeader from './components/AppHeader.vue'
import LiveTab from './components/LiveTab.vue'
import CalibrationTab from './components/CalibrationTab.vue'
import LogTab from './components/LogTab.vue'

const toast = useToast()
const { hasUnsavedRows } = useRecorder()

function onBeforeUnload(event: BeforeUnloadEvent): void {
  if (!hasUnsavedRows.value) return
  event.preventDefault()
  event.returnValue = ''
}

onMounted(() => {
  window.addEventListener('beforeunload', onBeforeUnload)
})

onBeforeUnmount(() => {
  window.removeEventListener('beforeunload', onBeforeUnload)
})

const { addLog } = useEventLog((title, color = 'info') => {
  toast.add({
    title,
    color
  })
})
const { webBluetoothSupported } = usePowermeterBle()
const { calibrationNeedsAttention } = useCalibrationBle()

addLog('Ready.')

const tabs = computed(() => [
  {
    label: 'Live',
    icon: 'i-lucide-activity',
    slot: 'live'
  },
  {
    label: 'Calibration',
    icon: 'i-lucide-sliders-horizontal',
    slot: 'calibration',
    badge: calibrationNeedsAttention.value ? '!' : undefined
  },
  {
    label: 'Log & Setup',
    icon: 'i-lucide-scroll-text',
    slot: 'log'
  }
])
</script>

<template>
  <UApp>
    <main class="max-w-3xl mx-auto px-3 py-4 sm:py-6">
      <AppHeader />

      <UAlert
        v-if="!webBluetoothSupported"
        class="mb-4"
        color="warning"
        variant="subtle"
        icon="i-lucide-triangle-alert"
        title="Web Bluetooth unavailable"
        description="Please open this app in Android Chrome (or desktop Chrome/Edge) over HTTPS or localhost."
      />

      <UTabs :items="tabs" class="w-full">
        <template #live>
          <div class="pt-3">
            <LiveTab />
          </div>
        </template>
        <template #calibration>
          <div class="pt-3">
            <CalibrationTab />
          </div>
        </template>
        <template #log>
          <div class="pt-3">
            <LogTab />
          </div>
        </template>
      </UTabs>
    </main>
  </UApp>
</template>
