import { computed, ref } from 'vue'
import {
  BATTERY_CHAR_UUID,
  BATTERY_SERVICE_UUID,
  CONFIG_SERVICE_UUID,
  CPS_FLAG_OFFSET_INDICATOR,
  CYCLING_POWER_CHAR_UUID,
  CYCLING_POWER_SERVICE_UUID,
  DEBUG_CHAR_UUID,
  DEBUG_SAMPLE_SIZE,
  DEBUG_SERVICE_UUID,
  McuClockSync,
  decodeCyclingPacket,
  decodeDebugPacket,
  type AppMode,
  type ConnectionState,
  type CyclingPacket,
  type DebugPacket
} from '../ble/protocol'
import { useCalibrationBle } from './useCalibrationBle'
import { useEventLog } from './useEventLog'
import { useRecorder } from './useRecorder'
import { useWakeLock } from './useWakeLock'

const RECONNECT_DELAY_MS = 2500

const webBluetoothSupported = ref(typeof navigator !== 'undefined' && 'bluetooth' in navigator)
const mode = ref<AppMode>('cycling')
const modeSwitching = ref(false)
const connectionState = ref<ConnectionState>('disconnected')
const deviceName = ref<string | null>(null)
const batteryLevel = ref<number | null>(null)
const autoReconnect = ref(true)
const hasDebugService = ref(false)

const latestDebug = ref<DebugPacket | null>(null)
const latestCycling = ref<CyclingPacket | null>(null)
const crankRpm = ref(0)

const { configStatus, attachCalibrationServices, detachCalibrationServices, setDebugModeActive } =
  useCalibrationBle()
const { requestWakeLock, releaseWakeLock, bindWakeLockConnectionCheck } = useWakeLock()

bindWakeLockConnectionCheck(() => connectionState.value === 'connected')

const isConnected = computed(() => connectionState.value === 'connected')
const isConnecting = computed(() => connectionState.value === 'connecting')
const needsOffsetCompensation = computed(() => {
  if (configStatus.value?.ledStatusCode === 3) return true
  if (latestCycling.value && (latestCycling.value.flags & CPS_FLAG_OFFSET_INDICATOR) !== 0) {
    return true
  }
  return false
})

let device: BluetoothDevice | null = null
let gattServer: BluetoothRemoteGATTServer | null = null
let activeChar: BluetoothRemoteGATTCharacteristic | null = null
let batteryChar: BluetoothRemoteGATTCharacteristic | null = null

let userDisconnected = false
let reconnectTimer: number | null = null

let prevRevs: number | null = null
let prevCrankTs: number | null = null
let lastCrankEventWallS: number | null = null
let warnedPacketSize: number | null = null

const clockSync = new McuClockSync()

function resetCadence(): void {
  prevRevs = null
  prevCrankTs = null
  lastCrankEventWallS = null
  crankRpm.value = 0
}

function updateCrankCadence(revs: number | null, crankTs: number | null, wallS: number): number {
  if (revs === null || crankTs === null) return crankRpm.value
  if (prevRevs === null || prevCrankTs === null) {
    prevRevs = revs
    prevCrankTs = crankTs
    lastCrankEventWallS = wallS
    return crankRpm.value
  }
  const dRevs = (revs - prevRevs) & 0xffff
  const dTicks = (crankTs - prevCrankTs) & 0xffff
  if (dRevs > 0 && dTicks > 0) {
    crankRpm.value = (dRevs / (dTicks / 1024.0)) * 60.0
    prevRevs = revs
    prevCrankTs = crankTs
    lastCrankEventWallS = wallS
  } else if (lastCrankEventWallS !== null && wallS - lastCrankEventWallS > 3.0) {
    crankRpm.value = 0
  }
  return crankRpm.value
}

function clearReconnectTimer(): void {
  if (reconnectTimer !== null) {
    clearTimeout(reconnectTimer)
    reconnectTimer = null
  }
}

function handleMeasurementNotification(event: Event): void {
  const target = event.target as BluetoothRemoteGATTCharacteristic
  const dv = target.value
  if (!dv) return
  const recorder = useRecorder()
  const { addLog } = useEventLog()

  if (mode.value === 'debug') {
    const packets = decodeDebugPacket(dv, clockSync, (len) => {
      if (warnedPacketSize !== len) {
        warnedPacketSize = len
        addLog(`Unexpected debug packet size: ${len} B (expected multiple of ${DEBUG_SAMPLE_SIZE} B)`)
      }
    })
    if (packets.length === 0) return

    let lastRpm = crankRpm.value
    for (const pkt of packets) {
      lastRpm = updateCrankCadence(pkt.crankRevolutions, pkt.lastCrankTimestamp, pkt.timestamp)
    }
    crankRpm.value = lastRpm
    latestDebug.value = packets[packets.length - 1]!
    recorder.pushBatch('debug', packets, (pkt) => (pkt as DebugPacket).fLeft)
  } else {
    const pkt = decodeCyclingPacket(dv)
    if (!pkt) return
    const rpm = updateCrankCadence(pkt.crankRevolutions, pkt.lastCrankTimestamp, pkt.timestamp)
    latestCycling.value = pkt
    recorder.pushBatch('cycling', [pkt], () => rpm)
  }
}

function handleBatteryNotification(ev: Event): void {
  const ch = ev.target as BluetoothRemoteGATTCharacteristic
  if (ch.value) batteryLevel.value = ch.value.getUint8(0)
}

async function subscribeBattery(server: BluetoothRemoteGATTServer): Promise<void> {
  try {
    const svc = await server.getPrimaryService(BATTERY_SERVICE_UUID)
    batteryChar = await svc.getCharacteristic(BATTERY_CHAR_UUID)
    const val = await batteryChar.readValue()
    batteryLevel.value = val.getUint8(0)
    batteryChar.addEventListener('characteristicvaluechanged', handleBatteryNotification)
    await batteryChar.startNotifications()
  } catch {
    batteryChar = null
  }
}

async function unsubscribeActiveChar(): Promise<void> {
  if (!activeChar) return
  const prev = activeChar
  activeChar = null
  prev.removeEventListener('characteristicvaluechanged', handleMeasurementNotification)
  try {
    await prev.stopNotifications()
  } catch {
    // ignore if already disconnected or unsubscribed
  }
}

async function subscribeMeasurementMode(
  server: BluetoothRemoteGATTServer,
  targetMode: AppMode
): Promise<boolean> {
  await unsubscribeActiveChar()

  if (targetMode === 'debug' && !hasDebugService.value) {
    const { addLog, notify } = useEventLog()
    addLog('BLE Debug service is not active on this firmware.')
    notify('BLE Debug service inactive', 'warning')
    return false
  }

  const serviceUuid = targetMode === 'debug' ? DEBUG_SERVICE_UUID : CYCLING_POWER_SERVICE_UUID
  const charUuid = targetMode === 'debug' ? DEBUG_CHAR_UUID : CYCLING_POWER_CHAR_UUID

  const service = await server.getPrimaryService(serviceUuid)
  const nextChar = await service.getCharacteristic(charUuid)
  nextChar.addEventListener('characteristicvaluechanged', handleMeasurementNotification)
  clockSync.reset()
  warnedPacketSize = null
  await nextChar.startNotifications()
  activeChar = nextChar
  return true
}

async function connectToDevice(target: BluetoothDevice): Promise<void> {
  const { addLog, notify } = useEventLog()
  clearReconnectTimer()
  connectionState.value = 'connecting'
  deviceName.value = target.name || target.id
  addLog(`Connecting to ${deviceName.value} (${mode.value})...`)

  const server = await target.gatt!.connect()
  if (userDisconnected || device !== target) {
    try {
      server.disconnect()
    } catch {
      // ignore disconnect errors on aborted connect
    }
    return
  }
  gattServer = server

  // Probe Debug service availability WITHOUT subscribing to it
  let debugService: BluetoothRemoteGATTService | null = null
  try {
    debugService = await server.getPrimaryService(DEBUG_SERVICE_UUID)
    hasDebugService.value = true
  } catch {
    hasDebugService.value = false
  }

  // Never keep debug notifications active when starting in cycling mode
  if (debugService && mode.value === 'cycling') {
    try {
      const dbgChar = await debugService.getCharacteristic(DEBUG_CHAR_UUID)
      await dbgChar.stopNotifications()
    } catch {
      // ignore if not currently subscribed
    }
  }

  if (mode.value === 'debug' && !hasDebugService.value) {
    mode.value = 'cycling'
    addLog('BLE Debug service is not active — switched to Cycling (2A63).')
    notify('BLE Debug inactive — switched to Cycling (2A63)', 'warning')
  }

  await subscribeMeasurementMode(server, mode.value)
  await subscribeBattery(server)
  await attachCalibrationServices(server, debugService, mode.value === 'debug')

  if (userDisconnected || device !== target) {
    cleanupConnectionState()
    try {
      server.disconnect()
    } catch {
      // ignore disconnect errors on aborted connect
    }
    return
  }

  connectionState.value = 'connected'
  addLog(`Connected (${mode.value === 'debug' ? 'Debug' : 'Cycling 2A63'}).`)
  notify(`Connected to ${deviceName.value}`, 'success')

  const recorder = useRecorder()
  if (!recorder.isRecording.value) {
    recorder.ensureStarted()
    addLog('Recording started automatically.')
  }

  await requestWakeLock()
}

function scheduleReconnect(): void {
  if (userDisconnected || !autoReconnect.value || !device) return
  const { addLog } = useEventLog()
  clearReconnectTimer()
  connectionState.value = 'connecting'
  addLog(`Connection lost — retrying in ${RECONNECT_DELAY_MS / 1000} s.`)

  reconnectTimer = window.setTimeout(async () => {
    reconnectTimer = null
    if (userDisconnected || !device) return
    try {
      await connectToDevice(device)
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err)
      addLog(`Reconnect failed: ${msg}`)
      scheduleReconnect()
    }
  }, RECONNECT_DELAY_MS)
}

function cleanupConnectionState(): void {
  if (activeChar) {
    activeChar.removeEventListener('characteristicvaluechanged', handleMeasurementNotification)
  }
  if (batteryChar) {
    batteryChar.removeEventListener('characteristicvaluechanged', handleBatteryNotification)
  }
  activeChar = null
  gattServer = null
  batteryChar = null
  hasDebugService.value = false
  modeSwitching.value = false
  detachCalibrationServices()
  resetCadence()
  clockSync.reset()
  useRecorder().resetRate()
}

function onDisconnected(): void {
  cleanupConnectionState()

  if (userDisconnected || !autoReconnect.value || !device) {
    connectionState.value = 'disconnected'
    useEventLog().addLog('Disconnected.')
    void releaseWakeLock()
  } else {
    scheduleReconnect()
  }
}

async function connectOrDisconnect(): Promise<void> {
  const { addLog, notify } = useEventLog()
  if (connectionState.value !== 'disconnected' || reconnectTimer !== null) {
    userDisconnected = true
    clearReconnectTimer()
    const prevDevice = device
    device = null
    if (prevDevice) {
      prevDevice.removeEventListener('gattserverdisconnected', onDisconnected)
    }
    cleanupConnectionState()
    connectionState.value = 'disconnected'
    void releaseWakeLock()
    addLog('Disconnected.')
    if (prevDevice?.gatt?.connected) {
      try {
        prevDevice.gatt.disconnect()
      } catch {
        // ignore disconnect errors
      }
    }
    return
  }

  if (!webBluetoothSupported.value) return
  userDisconnected = false

  if (device) {
    device.removeEventListener('gattserverdisconnected', onDisconnected)
    device = null
  }

  try {
    device = await navigator.bluetooth.requestDevice({
      filters: [{ services: [CYCLING_POWER_SERVICE_UUID] }, { namePrefix: 'BikePowermeter' }],
      optionalServices: [
        CYCLING_POWER_SERVICE_UUID,
        DEBUG_SERVICE_UUID,
        BATTERY_SERVICE_UUID,
        CONFIG_SERVICE_UUID
      ]
    })
    device.addEventListener('gattserverdisconnected', onDisconnected)
    await connectToDevice(device)
  } catch (err) {
    connectionState.value = 'disconnected'
    if (err instanceof Error && err.name === 'NotFoundError') {
      addLog('Device selection cancelled.')
    } else {
      const msg = err instanceof Error ? err.message : String(err)
      addLog(`Connection error: ${msg}`)
      notify('Connection failed', 'error')
    }
  }
}

async function switchMode(nextMode: AppMode): Promise<boolean> {
  if (modeSwitching.value || mode.value === nextMode) return false
  const { addLog, notify } = useEventLog()

  setDebugModeActive(nextMode === 'debug')

  if (connectionState.value === 'connected' && gattServer?.connected) {
    if (nextMode === 'debug' && !hasDebugService.value) {
      addLog('BLE Debug service is not active on this firmware.')
      notify('BLE Debug service inactive', 'warning')
      return false
    }

    modeSwitching.value = true
    try {
      const prevMode = mode.value
      useRecorder().clearRecording()
      resetCadence()
      clockSync.reset()
      latestDebug.value = null
      latestCycling.value = null

      mode.value = nextMode
      const ok = await subscribeMeasurementMode(gattServer, nextMode)
      if (!ok) {
        mode.value = prevMode
        setDebugModeActive(prevMode === 'debug')
        await subscribeMeasurementMode(gattServer, prevMode)
        return false
      }

      const label = nextMode === 'debug' ? 'Debug' : 'Cycling (2A63)'
      addLog(`Mode switched: ${label} (connection kept alive).`)
      notify(`Mode: ${label}`, 'info')
      return true
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err)
      addLog(`Mode switch failed: ${msg}`)
      notify('Mode switch failed', 'error')
      return false
    } finally {
      modeSwitching.value = false
    }
  }

  mode.value = nextMode
  useRecorder().clearRecording()
  resetCadence()
  clockSync.reset()
  latestDebug.value = null
  latestCycling.value = null
  return true
}

export function usePowermeterBle() {
  return {
    webBluetoothSupported,
    mode,
    modeSwitching,
    connectionState,
    isConnected,
    isConnecting,
    deviceName,
    batteryLevel,
    autoReconnect,
    hasDebugService,
    latestDebug,
    latestCycling,
    crankRpm,
    needsOffsetCompensation,
    switchMode,
    connectOrDisconnect
  }
}
