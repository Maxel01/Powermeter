<script setup lang="ts">
import { ref, watch } from 'vue'
import {
  CAL_VALID_CRANK,
  CAL_VALID_SCALE_L,
  CAL_VALID_SCALE_R,
  CONFIG_PROTO_VERSION
} from '../ble/protocol'
import { useCalibrationBle } from '../composables/useCalibrationBle'
import { useEventLog } from '../composables/useEventLog'

const { hasConfigService, deviceConfig, readConfig, saveConfig } = useCalibrationBle()
const { addLog, notify } = useEventLog()

const crankInput = ref<string>('')
const scaleLInput = ref<string>('')
const scaleRInput = ref<string>('')
const savingConfig = ref(false)
const importInputRef = ref<HTMLInputElement | null>(null)

function parseOptionalNumber(raw: string | number | null | undefined): { empty: boolean; value: number } {
  const s = String(raw ?? '').trim().replace(',', '.')
  if (s === '') {
    return { empty: true, value: Number.NaN }
  }
  return { empty: false, value: Number(s) }
}

watch(
  deviceConfig,
  (cfg) => {
    if (!cfg) return
    scaleLInput.value = (cfg.validMask & CAL_VALID_SCALE_L) !== 0 ? String(cfg.scaleLeft) : ''
    scaleRInput.value = (cfg.validMask & CAL_VALID_SCALE_R) !== 0 ? String(cfg.scaleRight) : ''
    crankInput.value = (cfg.validMask & CAL_VALID_CRANK) !== 0 ? String(cfg.crankLengthMm) : ''
  },
  { immediate: true }
)

async function onSaveConfig(): Promise<void> {
  const prevMask = deviceConfig.value?.validMask ?? 0
  let validMask = 0
  let clearMask = 0
  let scaleL = 0
  let scaleR = 0
  let crankMm = 0

  const pL = parseOptionalNumber(scaleLInput.value)
  if (!pL.empty) {
    scaleL = pL.value
    if (!Number.isFinite(scaleL) || scaleL === 0 || Math.abs(scaleL) >= 10) {
      addLog('Invalid scale value (Left).')
      notify('Invalid scale value (Left)', 'error')
      return
    }
    validMask |= CAL_VALID_SCALE_L
  } else if ((prevMask & CAL_VALID_SCALE_L) !== 0) {
    clearMask |= CAL_VALID_SCALE_L
  }

  const pR = parseOptionalNumber(scaleRInput.value)
  if (!pR.empty) {
    scaleR = pR.value
    if (!Number.isFinite(scaleR) || scaleR === 0 || Math.abs(scaleR) >= 10) {
      addLog('Invalid scale value (Right).')
      notify('Invalid scale value (Right)', 'error')
      return
    }
    validMask |= CAL_VALID_SCALE_R
  } else if ((prevMask & CAL_VALID_SCALE_R) !== 0) {
    clearMask |= CAL_VALID_SCALE_R
  }

  const pCrank = parseOptionalNumber(crankInput.value)
  if (!pCrank.empty) {
    crankMm = pCrank.value
    if (!Number.isFinite(crankMm) || crankMm < 100 || crankMm > 250) {
      addLog('Invalid crank length (allowed: 100–250 mm).')
      notify('Invalid crank length (100–250 mm)', 'error')
      return
    }
    validMask |= CAL_VALID_CRANK
  } else if ((prevMask & CAL_VALID_CRANK) !== 0) {
    clearMask |= CAL_VALID_CRANK
  }

  if (validMask === 0 && clearMask === 0) {
    addLog('No values entered to save.')
    notify('No values to save', 'warning')
    return
  }

  savingConfig.value = true
  try {
    await saveConfig(validMask, clearMask, scaleL, scaleR, crankMm)
  } finally {
    savingConfig.value = false
  }
}

function onExportJson(): void {
  let validMask = 0
  const scaleLeft = parseOptionalNumber(scaleLInput.value).value
  const scaleRight = parseOptionalNumber(scaleRInput.value).value
  const crankLengthMm = parseOptionalNumber(crankInput.value).value

  if (Number.isFinite(scaleLeft) && scaleLeft !== 0) validMask |= CAL_VALID_SCALE_L
  if (Number.isFinite(scaleRight) && scaleRight !== 0) validMask |= CAL_VALID_SCALE_R
  if (Number.isFinite(crankLengthMm) && crankLengthMm >= 100 && crankLengthMm <= 250) {
    validMask |= CAL_VALID_CRANK
  }

  const payload = {
    version: CONFIG_PROTO_VERSION,
    validMask,
    scaleLeft: (validMask & CAL_VALID_SCALE_L) !== 0 ? scaleLeft : null,
    scaleRight: (validMask & CAL_VALID_SCALE_R) !== 0 ? scaleRight : null,
    crankLengthMm: (validMask & CAL_VALID_CRANK) !== 0 ? crankLengthMm : null,
    exportedAt: new Date().toISOString()
  }

  const blob = new Blob([JSON.stringify(payload, null, 2)], { type: 'application/json' })
  const url = URL.createObjectURL(blob)
  const a = document.createElement('a')
  a.href = url
  a.download = 'powermeter-calibration.json'
  document.body.appendChild(a)
  a.click()
  document.body.removeChild(a)
  URL.revokeObjectURL(url)
  addLog('Calibration exported as powermeter-calibration.json.')
}

function onTriggerImport(): void {
  if (importInputRef.value) {
    importInputRef.value.value = ''
    importInputRef.value.click()
  }
}

async function onImportFile(event: Event): Promise<void> {
  const input = event.target as HTMLInputElement
  const file = input.files?.[0]
  if (!file) return
  try {
    const data = JSON.parse(await file.text()) as {
      validMask?: number
      scaleLeft?: number | null
      scaleRight?: number | null
      crankLengthMm?: number | null
    }
    const mask = Number.isInteger(data.validMask) ? data.validMask! : 0
    if ((mask & CAL_VALID_SCALE_L) !== 0 && typeof data.scaleLeft === 'number' && Number.isFinite(data.scaleLeft)) {
      scaleLInput.value = String(data.scaleLeft)
    }
    if ((mask & CAL_VALID_SCALE_R) !== 0 && typeof data.scaleRight === 'number' && Number.isFinite(data.scaleRight)) {
      scaleRInput.value = String(data.scaleRight)
    }
    if ((mask & CAL_VALID_CRANK) !== 0 && typeof data.crankLengthMm === 'number' && Number.isFinite(data.crankLengthMm)) {
      crankInput.value = String(data.crankLengthMm)
    }
    addLog(`Backup loaded (${file.name}). Click 'Save' to apply.`)
  } catch (err) {
    const msg = err instanceof Error ? err.message : String(err)
    addLog(`JSON import failed: ${msg}`)
  }
}
</script>

<template>
  <UCard :ui="{ body: 'p-3 sm:p-4 space-y-3' }">
    <template #header>
      <div class="text-sm font-semibold">Configuration</div>
    </template>
    <div class="grid grid-cols-1 sm:grid-cols-3 gap-3">
      <label class="space-y-1 text-xs text-slate-400">
        <span>Crank Length [mm]</span>
        <UInput v-model="crankInput" type="text" inputmode="decimal" placeholder="e.g. 175.0" class="w-full" />
      </label>
      <label class="space-y-1 text-xs text-slate-400">
        <span>Scale Left [N/count]</span>
        <UInput v-model="scaleLInput" type="text" inputmode="decimal" placeholder="unset" class="w-full" />
      </label>
      <label class="space-y-1 text-xs text-slate-400">
        <span>Scale Right [N/count]</span>
        <UInput v-model="scaleRInput" type="text" inputmode="decimal" placeholder="unset" class="w-full" />
      </label>
    </div>
    <div class="grid grid-cols-2 gap-2">
      <UButton color="neutral" variant="outline" icon="i-lucide-refresh-cw" :disabled="!hasConfigService || savingConfig" block @click="readConfig">
        Read
      </UButton>
      <UButton color="primary" icon="i-lucide-save" :loading="savingConfig" :disabled="!hasConfigService || savingConfig" block @click="onSaveConfig">
        Save
      </UButton>
    </div>

    <div class="border-t border-slate-800 pt-3 space-y-2">
      <div class="text-xs font-medium text-slate-400">Backup (JSON)</div>
      <div class="grid grid-cols-2 gap-2">
        <UButton color="neutral" variant="outline" size="sm" icon="i-lucide-download" block @click="onExportJson">
          Export JSON
        </UButton>
        <UButton color="neutral" variant="outline" size="sm" icon="i-lucide-upload" block @click="onTriggerImport">
          Import JSON
        </UButton>
        <input ref="importInputRef" type="file" accept="application/json,.json" class="hidden" @change="onImportFile" />
      </div>
    </div>
  </UCard>
</template>
