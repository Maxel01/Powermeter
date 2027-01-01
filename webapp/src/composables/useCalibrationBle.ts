import { computed, ref, watch } from 'vue'
import {
  CAL_FLAG_L_CONNECTED,
  CAL_FLAG_R_CONNECTED,
  CONFIG_CHAR_UUID,
  CONFIG_SERVICE_UUID,
  CONFIG_STATUS_CHAR_UUID,
  CYCLING_POWER_CP_CHAR_UUID,
  CYCLING_POWER_SERVICE_UUID,
  DEBUG_RAW_CHAR_UUID,
  DEBUG_RAW_UPDATED_LEFT,
  DEBUG_RAW_UPDATED_RIGHT,
  GRAVITY_M_S2,
  McuClockSync,
  SCALE_CAL_CHAR_UUID,
  ScaleCalResult,
  decodeConfigPacket,
  decodeConfigStatusPacket,
  decodeDebugRawPacket,
  decodeScaleCalStatusPacket,
  encodeCancelScaleCalCommand,
  encodeConfigPacket,
  encodeStartScaleCalCommand,
  encodeZeroRefScaleCalCommand,
  getLedStatusMeta,
  getScaleCalResultMeta,
  writeBleChar,
  type CalCaptureKind,
  type CalDebugCapture,
  type CalScalePhase,
  type CalibrationConfigPacket,
  type CalibrationStatusPacket,
  type CrankSide,
  type DebugRawPacket,
  type ScaleCalStatusPacket
} from '../ble/protocol'
import { useEventLog } from './useEventLog'

const CAL_DIAGNOSTICS_STORAGE_KEY = 'pm.showCalDiagnostics'

function loadShowCalDiagnostics(): boolean {
  try {
    return window.localStorage.getItem(CAL_DIAGNOSTICS_STORAGE_KEY) === 'true'
  } catch {
    return false
  }
}

const zeroCalPending = ref(false)
const hasControlPoint = ref(false)
const hasConfigService = ref(false)
const hasScaleCalChar = ref(false)
const hasDebugRawChar = ref(false)
const showCalDiagnostics = ref(loadShowCalDiagnostics())

watch(showCalDiagnostics, (enabled) => {
  try {
    window.localStorage.setItem(CAL_DIAGNOSTICS_STORAGE_KEY, String(enabled))
  } catch {
    // ignore storage errors
  }
  if (enabled) {
    if (debugRawChar && !debugRawSubscribed) {
      void startDebugRawSubscription().catch(() => {})
    }
  } else {
    stopCalDebugCapture()
    void stopDebugRawSubscription()
  }
})

const deviceConfig = ref<CalibrationConfigPacket | null>(null)
const configStatus = ref<CalibrationStatusPacket | null>(null)
const scaleCalStats = ref<ScaleCalStatusPacket | null>(null)
const scaleZeroRefReady = ref<{ left: boolean; right: boolean }>({ left: false, right: false })
const scaleZeroRefMeanRaw = ref<{ left: number | null; right: number | null }>({ left: null, right: null })
const calDebugZero = ref<CalDebugCapture | null>(null)
const calDebugScale = ref<CalDebugCapture | null>(null)
const calDebugVersion = ref(0)

const wizSide = ref<CrankSide>('left')
const wizMassKg = ref(10.0)

const ledMeta = computed(() =>
  configStatus.value ? getLedStatusMeta(configStatus.value.ledStatusCode) : null
)
const calibrationNeedsAttention = computed(
  () => configStatus.value !== null && configStatus.value.ledStatusCode !== 0
)

let controlPointChar: BluetoothRemoteGATTCharacteristic | null = null
let configChar: BluetoothRemoteGATTCharacteristic | null = null
let configStatusChar: BluetoothRemoteGATTCharacteristic | null = null
let scaleCalChar: BluetoothRemoteGATTCharacteristic | null = null
let debugRawChar: BluetoothRemoteGATTCharacteristic | null = null
let debugRawSubscribed = false

let zeroCalTimer: number | null = null
let pendingReadConfigTimer: number | null = null
let lastScaleCalResult: number = ScaleCalResult.Idle
let calDebugStartS: number | null = null
const rawClockSync = new McuClockSync()

function clearZeroCalTimer(): void {
  if (zeroCalTimer !== null) {
    clearTimeout(zeroCalTimer)
    zeroCalTimer = null
  }
}

function clearPendingReadConfigTimer(): void {
  if (pendingReadConfigTimer !== null) {
    clearTimeout(pendingReadConfigTimer)
    pendingReadConfigTimer = null
  }
}

function scheduleReadConfigFallback(delayMs = 350): void {
  clearPendingReadConfigTimer()
  pendingReadConfigTimer = window.setTimeout(() => {
    pendingReadConfigTimer = null
    void readConfig()
  }, delayMs)
}

function handleDebugRawNotification(event: Event): void {
  const target = event.target as BluetoothRemoteGATTCharacteristic
  const dv = target.value
  if (!dv) return
  const packets = decodeDebugRawPacket(dv, rawClockSync)
  if (packets.length === 0) return
  appendCalDebugRawPackets(packets)
}

async function startDebugRawSubscription(): Promise<void> {
  if (!debugRawChar || debugRawSubscribed) return
  rawClockSync.reset()
  debugRawChar.addEventListener('characteristicvaluechanged', handleDebugRawNotification)
  await debugRawChar.startNotifications()
  debugRawSubscribed = true
}

async function stopDebugRawSubscription(): Promise<void> {
  if (!debugRawChar || !debugRawSubscribed) return
  debugRawSubscribed = false
  debugRawChar.removeEventListener('characteristicvaluechanged', handleDebugRawNotification)
  try {
    await debugRawChar.stopNotifications()
  } catch {
    // ignore if already disconnected or unsubscribed
  }
}

async function beginCalDebugCapture(
  kind: CalCaptureKind,
  side: CrankSide | 'both',
  scalePhase?: CalScalePhase
): Promise<void> {
  if (!showCalDiagnostics.value || !hasDebugRawChar.value || !debugRawChar) return
  if (calDebugZero.value?.active) calDebugZero.value.active = false
  if (calDebugScale.value?.active) calDebugScale.value.active = false
  calDebugStartS = null
  const next: CalDebugCapture = { kind, scalePhase, side, active: true, samples: [] }
  if (kind === 'zero') {
    calDebugZero.value = next
  } else {
    calDebugScale.value = next
  }
  calDebugVersion.value++
  rawClockSync.reset()
  if (!debugRawSubscribed) {
    try {
      await startDebugRawSubscription()
    } catch {
      // Do not block calibration if raw debug subscription fails
    }
  }
}

function appendCalDebugRawPackets(packets: DebugRawPacket[]): void {
  const cap = calDebugZero.value?.active
    ? calDebugZero.value
    : calDebugScale.value?.active
      ? calDebugScale.value
      : null
  if (!cap || packets.length === 0) return
  for (const pkt of packets) {
    if (calDebugStartS === null) {
      calDebugStartS = pkt.timestamp
    }
    cap.samples.push({
      t: Math.max(0, pkt.timestamp - calDebugStartS),
      rawLeft: (pkt.updatedMask & DEBUG_RAW_UPDATED_LEFT) !== 0 ? pkt.rawLeft : null,
      rawRight: (pkt.updatedMask & DEBUG_RAW_UPDATED_RIGHT) !== 0 ? pkt.rawRight : null,
      omega: pkt.omega
    })
  }
  calDebugVersion.value++
}

function stopCalDebugCapture(kind?: CalCaptureKind): void {
  let changed = false
  if ((!kind || kind === 'zero') && calDebugZero.value?.active) {
    calDebugZero.value.active = false
    changed = true
  }
  if ((!kind || kind === 'scale') && calDebugScale.value?.active) {
    const cap = calDebugScale.value
    cap.active = false
    if (cap.scalePhase === 'zero-ref' && (cap.side === 'left' || cap.side === 'right')) {
      const key = cap.side === 'left' ? 'rawLeft' : 'rawRight'
      let sum = 0
      let count = 0
      for (const s of cap.samples) {
        const v = s[key]
        if (v !== null && Number.isFinite(v)) {
          sum += v
          count++
        }
      }
      if (count > 0) {
        scaleZeroRefMeanRaw.value = {
          ...scaleZeroRefMeanRaw.value,
          [cap.side]: sum / count
        }
      }
    }
    changed = true
  }
  if (changed) {
    calDebugVersion.value++
  }
}

function clearCalDebugCapture(kind?: CalCaptureKind): void {
  if (!kind || kind === 'zero') {
    calDebugZero.value = null
  }
  if (!kind || kind === 'scale') {
    calDebugScale.value = null
  }
  if (!calDebugZero.value?.active && !calDebugScale.value?.active) {
    calDebugStartS = null
  }
  calDebugVersion.value++
}

function handleControlPointIndication(event: Event): void {
  const target = event.target as BluetoothRemoteGATTCharacteristic
  const dv = target.value
  // Ignore stray write-echo indications emitted by ArduinoBLE 2.1.1 (first byte != 0x20)
  if (!dv || dv.byteLength < 3 || dv.getUint8(0) !== 0x20) return
  const reqOpCode = dv.getUint8(1)
  const status = dv.getUint8(2)
  if (reqOpCode !== 0x0c) return

  clearZeroCalTimer()
  zeroCalPending.value = false
  stopCalDebugCapture('zero')

  const { addLog, notify } = useEventLog()
  if (status === 0x01) {
    const valStr = dv.byteLength >= 5 ? ` (value: ${dv.getInt16(3, true)})` : ''
    addLog(`Zero-offset calibration succeeded${valStr}.`)
    notify('Zero-offset calibration succeeded', 'success')
  } else {
    addLog(`Zero-offset calibration failed (status: 0x${status.toString(16)}).`)
    notify('Zero-offset calibration failed', 'error')
  }
}

function processConfigStatusDataView(dv: DataView): void {
  const parsed = decodeConfigStatusPacket(dv)
  if (!parsed) return
  configStatus.value = parsed
}

function handleConfigStatusNotification(event: Event): void {
  const target = event.target as BluetoothRemoteGATTCharacteristic
  if (target.value) {
    processConfigStatusDataView(target.value)
  }
}

function processScaleCalDataView(dv: DataView): void {
  const parsed = decodeScaleCalStatusPacket(dv)
  if (!parsed) return
  const prevResult = lastScaleCalResult
  lastScaleCalResult = parsed.result
  scaleCalStats.value = parsed

  if (parsed.result !== ScaleCalResult.InProgress) {
    stopCalDebugCapture('scale')
  }

  const { addLog, notify } = useEventLog()
  if (prevResult !== parsed.result) {
    const sideLabel = parsed.channel === 0 ? 'Left' : 'Right'
    const sideKey: CrankSide = parsed.channel === 0 ? 'left' : 'right'
    if (parsed.result === ScaleCalResult.ZeroReady) {
      scaleZeroRefReady.value = { ...scaleZeroRefReady.value, [sideKey]: true }
      addLog(`90° reference (${sideLabel}) OK | n=${parsed.sampleCount}`)
      notify('90° reference measured — attach weight now', 'success')
    } else if (parsed.result === ScaleCalResult.Success) {
      addLog(
        `Scale calibration (${sideLabel}) OK: ${parsed.computedScale.toPrecision(7)} N/count | ` +
          `n=${parsed.sampleCount}`
      )
      notify(`Scale (${sideLabel}) saved`, 'success')
      scheduleReadConfigFallback(250)
    } else if (parsed.result === ScaleCalResult.Idle) {
      scaleZeroRefReady.value = { left: false, right: false }
    } else if (
      parsed.result >= ScaleCalResult.ErrNotConnected &&
      parsed.result <= ScaleCalResult.ErrFlashWrite
    ) {
      if (parsed.result === ScaleCalResult.ErrNoOffset) {
        scaleZeroRefReady.value = { ...scaleZeroRefReady.value, [sideKey]: false }
      }
      const meta = getScaleCalResultMeta(parsed.result)
      addLog(`Scale calibration (${sideLabel}) ${meta.text} | n=${parsed.sampleCount}`)
      notify(meta.text, 'error')
    }
  } else if (parsed.result === ScaleCalResult.ZeroReady) {
    const sideKey: CrankSide = parsed.channel === 0 ? 'left' : 'right'
    if (!scaleZeroRefReady.value[sideKey]) {
      scaleZeroRefReady.value = { ...scaleZeroRefReady.value, [sideKey]: true }
    }
  }
}

function handleScaleCalNotification(event: Event): void {
  const target = event.target as BluetoothRemoteGATTCharacteristic
  if (target.value) {
    processScaleCalDataView(target.value)
  }
}

async function readConfig(): Promise<CalibrationConfigPacket | null> {
  if (!configChar) return null
  const { addLog } = useEventLog()
  try {
    const dv = await configChar.readValue()
    const cfg = decodeConfigPacket(dv)
    if (!cfg) {
      addLog('Config packet invalid or unsupported version.')
      return null
    }
    deviceConfig.value = cfg
    addLog(`Configuration loaded (mask: 0x${cfg.validMask.toString(16)}).`)
    return cfg
  } catch (err) {
    const msg = err instanceof Error ? err.message : String(err)
    addLog(`Failed to read configuration: ${msg}`)
    return null
  }
}

async function saveConfig(
  validMask: number,
  clearMask: number,
  scaleLeft: number,
  scaleRight: number,
  crankLengthMm: number
): Promise<boolean> {
  const { addLog, notify } = useEventLog()
  if (!configChar) {
    addLog('Cannot save configuration: config service not connected.')
    notify('Config service not connected', 'error')
    return false
  }
  const buf = encodeConfigPacket(validMask, clearMask, scaleLeft, scaleRight, crankLengthMm)
  try {
    await writeBleChar(configChar, buf)
    addLog(`Configuration saved (set=0x${validMask.toString(16)}, clear=0x${clearMask.toString(16)}).`)
    notify('Configuration saved', 'success')
    scheduleReadConfigFallback(350)
    return true
  } catch (err) {
    const msg = err instanceof Error ? err.message : String(err)
    addLog(`Failed to save configuration: ${msg}`)
    notify('Save failed', 'error')
    return false
  }
}

async function subscribeControlPoint(server: BluetoothRemoteGATTServer): Promise<void> {
  try {
    const cps = await server.getPrimaryService(CYCLING_POWER_SERVICE_UUID)
    controlPointChar = await cps.getCharacteristic(CYCLING_POWER_CP_CHAR_UUID)
    controlPointChar.addEventListener('characteristicvaluechanged', handleControlPointIndication)
    await controlPointChar.startNotifications()
    hasControlPoint.value = true
  } catch {
    controlPointChar = null
    hasControlPoint.value = false
  }
}

async function subscribeConfigService(server: BluetoothRemoteGATTServer): Promise<void> {
  try {
    const svc = await server.getPrimaryService(CONFIG_SERVICE_UUID)
    configChar = await svc.getCharacteristic(CONFIG_CHAR_UUID)
    configStatusChar = await svc.getCharacteristic(CONFIG_STATUS_CHAR_UUID)
    configStatusChar.addEventListener('characteristicvaluechanged', handleConfigStatusNotification)
    await configStatusChar.startNotifications()
    hasConfigService.value = true
    await readConfig()
    const stDv = await configStatusChar.readValue()
    processConfigStatusDataView(stDv)

    try {
      scaleCalChar = await svc.getCharacteristic(SCALE_CAL_CHAR_UUID)
      scaleCalChar.addEventListener('characteristicvaluechanged', handleScaleCalNotification)
      await scaleCalChar.startNotifications()
      hasScaleCalChar.value = true
      const scDv = await scaleCalChar.readValue()
      processScaleCalDataView(scDv)
    } catch {
      scaleCalChar = null
      hasScaleCalChar.value = false
      scaleCalStats.value = null
      lastScaleCalResult = ScaleCalResult.Idle
    }
  } catch {
    configChar = null
    configStatusChar = null
    scaleCalChar = null
    hasConfigService.value = false
    hasScaleCalChar.value = false
    configStatus.value = null
    scaleCalStats.value = null
    lastScaleCalResult = ScaleCalResult.Idle
  }
}

async function probeDebugRawChar(debugService: BluetoothRemoteGATTService | null): Promise<void> {
  if (!debugService) {
    debugRawChar = null
    hasDebugRawChar.value = false
    return
  }
  try {
    debugRawChar = await debugService.getCharacteristic(DEBUG_RAW_CHAR_UUID)
    hasDebugRawChar.value = true
    if (showCalDiagnostics.value) {
      try {
        await startDebugRawSubscription()
      } catch {
        // Do not fail connect if raw debug subscription fails
      }
    } else {
      try {
        await debugRawChar.stopNotifications()
      } catch {
        // ignore if not currently subscribed
      }
    }
  } catch {
    debugRawChar = null
    hasDebugRawChar.value = false
  }
}

async function attachCalibrationServices(
  server: BluetoothRemoteGATTServer,
  debugService: BluetoothRemoteGATTService | null
): Promise<void> {
  await probeDebugRawChar(debugService)
  await subscribeControlPoint(server)
  await subscribeConfigService(server)
}

function detachCalibrationServices(): void {
  if (controlPointChar) {
    controlPointChar.removeEventListener('characteristicvaluechanged', handleControlPointIndication)
  }
  if (configStatusChar) {
    configStatusChar.removeEventListener('characteristicvaluechanged', handleConfigStatusNotification)
  }
  if (scaleCalChar) {
    scaleCalChar.removeEventListener('characteristicvaluechanged', handleScaleCalNotification)
  }
  if (debugRawChar) {
    debugRawChar.removeEventListener('characteristicvaluechanged', handleDebugRawNotification)
  }
  controlPointChar = null
  configChar = null
  configStatusChar = null
  scaleCalChar = null
  debugRawChar = null
  debugRawSubscribed = false
  hasControlPoint.value = false
  hasConfigService.value = false
  hasScaleCalChar.value = false
  hasDebugRawChar.value = false
  configStatus.value = null
  scaleCalStats.value = null
  scaleZeroRefReady.value = { left: false, right: false }
  scaleZeroRefMeanRaw.value = { left: null, right: null }
  lastScaleCalResult = ScaleCalResult.Idle
  stopCalDebugCapture()
  clearPendingReadConfigTimer()
  clearZeroCalTimer()
  zeroCalPending.value = false
  rawClockSync.reset()
}

function ensureSideConnected(side: CrankSide, actionLabel: string): boolean {
  if (configStatus.value === null) return true
  const sideLabel = side === 'left' ? 'Left' : 'Right'
  const connFlag = side === 'left' ? CAL_FLAG_L_CONNECTED : CAL_FLAG_R_CONNECTED
  if ((configStatus.value.statusFlags & connFlag) === 0) {
    const { addLog, notify } = useEventLog()
    addLog(`${actionLabel} unavailable: ${sideLabel} is disconnected.`)
    notify(`${sideLabel} is disconnected`, 'warning')
    return false
  }
  return true
}

async function startZeroCalibration(): Promise<void> {
  if (!controlPointChar || zeroCalPending.value) return
  const { addLog, notify } = useEventLog()
  zeroCalPending.value = true

  const stFlags = configStatus.value?.statusFlags ?? 0
  const lConn = (stFlags & CAL_FLAG_L_CONNECTED) !== 0
  const rConn = (stFlags & CAL_FLAG_R_CONNECTED) !== 0
  const captureSide: CrankSide | 'both' =
    configStatus.value !== null && lConn && !rConn
      ? 'left'
      : configStatus.value !== null && !lConn && rConn
        ? 'right'
        : 'both'

  await beginCalDebugCapture('zero', captureSide)
  addLog('Zero-offset calibration started (keep crank still)...')

  clearZeroCalTimer()
  zeroCalTimer = window.setTimeout(() => {
    zeroCalTimer = null
    if (zeroCalPending.value) {
      zeroCalPending.value = false
      stopCalDebugCapture('zero')
      addLog('Zero-offset calibration: no response (timeout).')
      notify('Zeroing: timeout', 'warning')
    }
  }, 7000)

  try {
    await writeBleChar(controlPointChar, new Uint8Array([0x0c]))
  } catch (err) {
    clearZeroCalTimer()
    zeroCalPending.value = false
    stopCalDebugCapture('zero')
    const msg = err instanceof Error ? err.message : String(err)
    addLog(`Zero-offset calibration error: ${msg}`)
    notify('Zeroing failed', 'error')
  }
}

async function startNativeScaleZeroRef(): Promise<boolean> {
  const { addLog, notify } = useEventLog()
  if (!scaleCalChar) {
    addLog('Native scale calibration unavailable (update firmware).')
    notify('Scale calibration unavailable', 'error')
    return false
  }
  if (!ensureSideConnected(wizSide.value, '90° reference')) return false

  const sideLabel = wizSide.value === 'left' ? 'Left' : 'Right'
  scaleZeroRefReady.value = { ...scaleZeroRefReady.value, [wizSide.value]: false }
  scaleZeroRefMeanRaw.value = { ...scaleZeroRefMeanRaw.value, [wizSide.value]: null }
  await beginCalDebugCapture('scale', wizSide.value, 'zero-ref')
  try {
    addLog(`Starting 90° zero reference (${sideLabel}, unloaded)…`)
    await writeBleChar(scaleCalChar, encodeZeroRefScaleCalCommand(wizSide.value))
    return true
  } catch (err) {
    stopCalDebugCapture('scale')
    const msg = err instanceof Error ? err.message : String(err)
    addLog(`90° reference start failed: ${msg}`)
    notify('Start failed', 'error')
    return false
  }
}

async function startNativeScaleCalibration(massKg?: number): Promise<boolean> {
  const { addLog, notify } = useEventLog()
  if (!scaleCalChar) {
    addLog('Native scale calibration unavailable (update firmware).')
    notify('Scale calibration unavailable', 'error')
    return false
  }
  const refMass = massKg ?? wizMassKg.value
  if (!Number.isFinite(refMass) || refMass <= 0) {
    addLog('Please enter a valid reference weight [kg].')
    notify('Invalid reference weight', 'warning')
    return false
  }
  if (!ensureSideConnected(wizSide.value, 'Scale calibration')) return false

  const forceN = refMass * GRAVITY_M_S2
  const sideLabel = wizSide.value === 'left' ? 'Left' : 'Right'
  await beginCalDebugCapture('scale', wizSide.value, 'loaded')
  try {
    addLog(`Starting native scale calibration (${sideLabel}, ${refMass} kg = ${forceN.toFixed(2)} N)…`)
    await writeBleChar(scaleCalChar, encodeStartScaleCalCommand(wizSide.value, forceN))
    return true
  } catch (err) {
    stopCalDebugCapture('scale')
    const msg = err instanceof Error ? err.message : String(err)
    addLog(`Scale calibration start failed: ${msg}`)
    notify('Start failed', 'error')
    return false
  }
}

async function cancelNativeScaleCalibration(): Promise<void> {
  if (!scaleCalChar) return
  const { addLog } = useEventLog()
  try {
    await writeBleChar(scaleCalChar, encodeCancelScaleCalCommand())
    addLog('Scale calibration cancelled.')
  } catch (err) {
    const msg = err instanceof Error ? err.message : String(err)
    addLog(`Cancel failed: ${msg}`)
  } finally {
    scaleZeroRefReady.value = { left: false, right: false }
    stopCalDebugCapture('scale')
    scaleZeroRefMeanRaw.value = { left: null, right: null }
  }
}

export function useCalibrationBle() {
  return {
    zeroCalPending,
    hasControlPoint,
    hasConfigService,
    hasScaleCalChar,
    hasDebugRawChar,
    showCalDiagnostics,
    deviceConfig,
    configStatus,
    scaleCalStats,
    scaleZeroRefReady,
    scaleZeroRefMeanRaw,
    calDebugZero,
    calDebugScale,
    calDebugVersion,
    ledMeta,
    calibrationNeedsAttention,
    wizSide,
    wizMassKg,
    readConfig,
    saveConfig,
    startZeroCalibration,
    startNativeScaleZeroRef,
    startNativeScaleCalibration,
    cancelNativeScaleCalibration,
    clearCalDebugCapture,
    attachCalibrationServices,
    detachCalibrationServices
  }
}
