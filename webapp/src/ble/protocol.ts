// =============================================================================
// BLE UUIDs & Protocol Constants
// 1:1 compatible with firmware (src/ble/*), tools/live_monitor.py & tools/analysis
// =============================================================================

export const CYCLING_POWER_SERVICE_UUID = 0x1818
export const CYCLING_POWER_CHAR_UUID = 0x2a63
export const CYCLING_POWER_CP_CHAR_UUID = 0x2a66
export const DEBUG_SERVICE_UUID = '6e400001-b0ec-4884-8fea-f66f43393e3f'
export const DEBUG_CHAR_UUID = '6e400002-b0ec-4884-8fea-f66f43393e3f'
export const DEBUG_RAW_CHAR_UUID = '6e400003-b0ec-4884-8fea-f66f43393e3f'
export const BATTERY_SERVICE_UUID = 0x180f
export const BATTERY_CHAR_UUID = 0x2a19
export const CONFIG_SERVICE_UUID = '6e400010-b0ec-4884-8fea-f66f43393e3f'
export const CONFIG_CHAR_UUID = '6e400011-b0ec-4884-8fea-f66f43393e3f'
export const CONFIG_STATUS_CHAR_UUID = '6e400012-b0ec-4884-8fea-f66f43393e3f'
export const SCALE_CAL_CHAR_UUID = '6e400013-b0ec-4884-8fea-f66f43393e3f'

export const CONFIG_PROTO_VERSION = 1

export const CAL_VALID_SCALE_L = 1 << 0
export const CAL_VALID_SCALE_R = 1 << 1
export const CAL_VALID_CRANK = 1 << 2

export const CAL_FLAG_L_CONNECTED = 1 << 0
export const CAL_FLAG_R_CONNECTED = 1 << 1
export const CAL_FLAG_L_OFFSET = 1 << 2
export const CAL_FLAG_R_OFFSET = 1 << 3
export const CAL_FLAG_L_SCALE = 1 << 4
export const CAL_FLAG_R_SCALE = 1 << 5
export const CAL_FLAG_CRANK = 1 << 6
export const CAL_FLAG_PARTIAL = 1 << 7

export const CPS_FLAG_BALANCE_PRESENT = 0x01
export const CPS_FLAG_CRANK_PRESENT = 0x20
export const CPS_FLAG_OFFSET_INDICATOR = 0x1000

export const DEBUG_SAMPLE_SIZE = 48
export const DEBUG_RAW_SAMPLE_SIZE = 20
export const DEBUG_RAW_UPDATED_LEFT = 1 << 0
export const DEBUG_RAW_UPDATED_RIGHT = 1 << 1
export const MCU_RESYNC_GAP_MS = 10000
export const GRAVITY_M_S2 = 9.80665

export const SCALE_CAL_OPCODE_START = 0x01
export const SCALE_CAL_OPCODE_CANCEL = 0x02
export const SCALE_CAL_OPCODE_ZERO = 0x03

export const ScaleCalResult = {
  Idle: 0,
  InProgress: 1,
  Success: 2,
  ErrNotConnected: 3,
  ErrNoOffset: 4,
  ErrInvalidParam: 5,
  ErrMoved: 6,
  ErrTimeout: 7,
  ErrUnstable: 8,
  ErrDeltaTooSmall: 9,
  ErrFlashWrite: 10,
  ZeroReady: 11
} as const

export interface ScaleCalResultMeta {
  text: string
  color: BadgeColor
}

export const SCALE_CAL_RESULT_META: Record<number, ScaleCalResultMeta> = {
  [ScaleCalResult.Idle]: { text: 'Ready', color: 'neutral' },
  [ScaleCalResult.InProgress]: { text: 'Measuring…', color: 'primary' },
  [ScaleCalResult.Success]: { text: 'Saved successfully', color: 'success' },
  [ScaleCalResult.ErrNotConnected]: { text: 'HX711 not connected', color: 'error' },
  [ScaleCalResult.ErrNoOffset]: { text: 'Measure 90° reference first', color: 'warning' },
  [ScaleCalResult.ErrInvalidParam]: { text: 'Invalid parameters', color: 'error' },
  [ScaleCalResult.ErrMoved]: { text: 'Aborted: Crank moved', color: 'error' },
  [ScaleCalResult.ErrTimeout]: { text: 'Aborted: Timeout', color: 'error' },
  [ScaleCalResult.ErrUnstable]: { text: 'Aborted: Unstable reading', color: 'error' },
  [ScaleCalResult.ErrDeltaTooSmall]: { text: 'Aborted: Load delta too small', color: 'error' },
  [ScaleCalResult.ErrFlashWrite]: { text: 'Storage write error', color: 'error' },
  [ScaleCalResult.ZeroReady]: { text: '90° reference ready', color: 'success' }
}

export function getScaleCalResultMeta(code: number): ScaleCalResultMeta {
  return SCALE_CAL_RESULT_META[code] ?? { text: `Code ${code}`, color: 'neutral' }
}

export const DEBUG_CSV_HEADER =
  'timestamp,omega,accAngle,crankAngle,fLeft,fRight,fLeftPrev,fLeftNext,torque,powerInstant,powerFiltered,crankRevolutions,lastCrankTimestamp'
export const CYCLING_CSV_HEADER =
  'timestamp,flags,instantaneousPower,pedalPowerBalance,crankRevolutions,lastCrankTimestamp'

export type AppMode = 'debug' | 'cycling'
export type CrankSide = 'left' | 'right'
export type ConnectionState = 'disconnected' | 'connecting' | 'connected'
export type BadgeColor = 'success' | 'warning' | 'error' | 'neutral' | 'primary'

export interface LedStatusMeta {
  code: number
  text: string
  shortText: string
  pattern: string
  meaning: string
  color: BadgeColor
}

export const LED_STATUS_LIST: LedStatusMeta[] = [
  {
    code: 0,
    text: 'OK (Green)',
    shortText: 'OK',
    pattern: '1× Green (30 ms / 4.0 s)',
    meaning: 'Normal operation: sensors, configuration, and offset valid.',
    color: 'success'
  },
  {
    code: 1,
    text: 'No Sensor (2× Red)',
    shortText: 'No Sensor',
    pattern: '2× Red (period 1.5 s)',
    meaning: 'No HX711 detected or timeout (> 500 ms). Power: 0 W.',
    color: 'error'
  },
  {
    code: 2,
    text: 'Config Missing (3× Red)',
    shortText: 'Config Missing',
    pattern: '3× Red (period 1.5 s)',
    meaning: 'Crank length or scale missing. Power: 0 W.',
    color: 'error'
  },
  {
    code: 3,
    text: 'Zero Required (1× Yellow)',
    shortText: 'Zero Required',
    pattern: '1× Yellow (100 ms / 1.5 s)',
    meaning: 'Configuration OK, but no valid zero offset (e.g. after cold start).',
    color: 'warning'
  },
  {
    code: 4,
    text: 'Partial Calibration (2× Yellow)',
    shortText: 'Fallback',
    pattern: '2× Yellow (period 2.0 s)',
    meaning: 'Both HX711 connected, but only one side has a valid scale (single-sided fallback).',
    color: 'warning'
  }
]

export function getLedStatusMeta(code: number): LedStatusMeta {
  return (
    LED_STATUS_LIST.find((item) => item.code === code) ?? {
      code,
      text: `Code ${code}`,
      shortText: `Code ${code}`,
      pattern: 'Unknown',
      meaning: 'Unknown status code.',
      color: 'neutral'
    }
  )
}

export interface DebugPacket {
  timestamp: number
  omega: number
  accAngle: number
  crankAngle: number
  fLeft: number
  fRight: number
  fLeftPrev: number
  fLeftNext: number
  torque: number
  powerInstant: number
  powerFiltered: number
  crankRevolutions: number
  lastCrankTimestamp: number
}

export interface CyclingPacket {
  timestamp: number
  flags: number
  instantaneousPower: number
  pedalPowerBalance: number | null
  crankRevolutions: number | null
  lastCrankTimestamp: number | null
}

export interface CalibrationConfigPacket {
  version: number
  validMask: number
  scaleLeft: number
  scaleRight: number
  crankLengthMm: number
}

export interface CalibrationStatusPacket {
  statusFlags: number
  ledStatusCode: number
}

export interface ScaleCalStatusPacket {
  result: number
  channel: number // 0 = Left, 1 = Right
  sampleCount: number
  targetSamples: number
  computedScale: number
}

export interface ChartSample {
  t: number
  power: number
  second: number
}

export type CalCaptureKind = 'zero' | 'scale'
export type CalScalePhase = 'zero-ref' | 'loaded'

export interface DebugRawPacket {
  timestamp: number
  rawLeft: number
  rawRight: number
  omega: number
  updatedMask: number
}

export interface CalDebugSample {
  t: number // seconds relative to capture start
  rawLeft: number | null
  rawRight: number | null
  omega: number
}

export interface CalChartPoint {
  t: number
  left: number | null
  right: number | null
}

export interface CalDebugCapture {
  kind: CalCaptureKind
  scalePhase?: CalScalePhase
  side: CrankSide | 'both'
  active: boolean
  samples: CalDebugSample[]
}

export interface CalDebugSeriesStats {
  count: number
  min: number
  max: number
  spread: number
  mean: number
  std: number
}

export function computeSeriesStats(values: number[]): CalDebugSeriesStats | null {
  const n = values.length
  if (n === 0) return null
  let min = Infinity
  let max = -Infinity
  let sum = 0
  for (const v of values) {
    if (v < min) min = v
    if (v > max) max = v
    sum += v
  }
  const mean = sum / n
  let sumSq = 0
  for (const v of values) {
    const d = v - mean
    sumSq += d * d
  }
  return {
    count: n,
    min,
    max,
    spread: max - min,
    mean,
    std: Math.sqrt(sumSq / n)
  }
}

export class McuClockSync {
  private anchorWallS: number | null = null
  private anchorMs: number | null = null
  private lastMs: number | null = null

  reset(): void {
    this.anchorWallS = null
    this.anchorMs = null
    this.lastMs = null
  }

  mapTimestamps(mcuMsList: number[], wallNowS: number): number[] {
    if (mcuMsList.length === 0) return []
    const firstMs = mcuMsList[0]! >>> 0
    const lastMs = mcuMsList[mcuMsList.length - 1]! >>> 0

    let needAnchor = this.anchorWallS === null || this.anchorMs === null || this.lastMs === null
    if (!needAnchor && this.lastMs !== null) {
      const dMcuMs = (firstMs - this.lastMs) >>> 0
      if (dMcuMs > 0x80000000 || dMcuMs > MCU_RESYNC_GAP_MS) {
        needAnchor = true
      }
    }
    if (needAnchor) {
      this.anchorMs = lastMs
      this.anchorWallS = wallNowS
    }
    this.lastMs = lastMs

    const anchorMs = this.anchorMs!
    const anchorWallS = this.anchorWallS!
    return mcuMsList.map((ms) => {
      const deltaMs = ((ms >>> 0) - anchorMs) | 0
      return anchorWallS + deltaMs / 1000.0
    })
  }
}

export function decodeDebugPacket(
  dv: DataView,
  clockSync: McuClockSync,
  onUnexpectedSize?: (byteLength: number) => void
): DebugPacket[] {
  const nBytes = dv.byteLength
  if (nBytes < DEBUG_SAMPLE_SIZE || nBytes % DEBUG_SAMPLE_SIZE !== 0) {
    onUnexpectedSize?.(nBytes)
    return []
  }

  const count = nBytes / DEBUG_SAMPLE_SIZE
  const nowS = Date.now() / 1000
  const mcuMsList: number[] = []
  for (let i = 0; i < count; i++) {
    mcuMsList.push(dv.getUint32(i * DEBUG_SAMPLE_SIZE + 44, true))
  }
  const timestamps = clockSync.mapTimestamps(mcuMsList, nowS)

  const packets: DebugPacket[] = []
  for (let i = 0; i < count; i++) {
    const base = i * DEBUG_SAMPLE_SIZE
    packets.push({
      timestamp: timestamps[i]!,
      omega: dv.getFloat32(base + 0, true),
      accAngle: dv.getFloat32(base + 4, true),
      crankAngle: dv.getFloat32(base + 8, true),
      fLeft: dv.getFloat32(base + 12, true),
      fRight: dv.getFloat32(base + 16, true),
      fLeftPrev: dv.getFloat32(base + 20, true),
      fLeftNext: dv.getFloat32(base + 24, true),
      torque: dv.getFloat32(base + 28, true),
      powerInstant: dv.getFloat32(base + 32, true),
      powerFiltered: dv.getFloat32(base + 36, true),
      crankRevolutions: dv.getUint16(base + 40, true),
      lastCrankTimestamp: dv.getUint16(base + 42, true)
    })
  }
  return packets
}

export function decodeDebugRawPacket(dv: DataView, clockSync: McuClockSync): DebugRawPacket[] {
  const nBytes = dv.byteLength
  if (nBytes < DEBUG_RAW_SAMPLE_SIZE || nBytes % DEBUG_RAW_SAMPLE_SIZE !== 0) {
    return []
  }

  const count = nBytes / DEBUG_RAW_SAMPLE_SIZE
  const nowS = Date.now() / 1000
  const mcuMsList: number[] = []
  for (let i = 0; i < count; i++) {
    mcuMsList.push(dv.getUint32(i * DEBUG_RAW_SAMPLE_SIZE + 12, true))
  }
  const timestamps = clockSync.mapTimestamps(mcuMsList, nowS)

  const packets: DebugRawPacket[] = []
  for (let i = 0; i < count; i++) {
    const base = i * DEBUG_RAW_SAMPLE_SIZE
    packets.push({
      timestamp: timestamps[i]!,
      rawLeft: dv.getInt32(base + 0, true),
      rawRight: dv.getInt32(base + 4, true),
      omega: dv.getFloat32(base + 8, true),
      updatedMask: dv.getUint8(base + 16)
    })
  }
  return packets
}

export function decodeCyclingPacket(dv: DataView): CyclingPacket | null {
  if (dv.byteLength < 8) return null
  const flags = dv.getUint16(0, true)
  const instantaneousPower = dv.getInt16(2, true)
  let offset = 4

  let pedalPowerBalance: number | null = null
  if ((flags & CPS_FLAG_BALANCE_PRESENT) !== 0 && dv.byteLength >= 9) {
    pedalPowerBalance = dv.getUint8(offset) * 0.5
    offset += 1
  }

  let crankRevolutions: number | null = null
  let lastCrankTimestamp: number | null = null
  if ((flags & CPS_FLAG_CRANK_PRESENT) !== 0 && dv.byteLength >= offset + 4) {
    crankRevolutions = dv.getUint16(offset, true)
    lastCrankTimestamp = dv.getUint16(offset + 2, true)
  }

  return {
    timestamp: Date.now() / 1000,
    flags,
    instantaneousPower,
    pedalPowerBalance,
    crankRevolutions,
    lastCrankTimestamp
  }
}

export function decodeConfigPacket(dv: DataView): CalibrationConfigPacket | null {
  if (dv.byteLength < 16 || dv.getUint8(0) !== CONFIG_PROTO_VERSION) {
    return null
  }
  return {
    version: dv.getUint8(0),
    validMask: dv.getUint8(1),
    scaleLeft: dv.getFloat32(4, true),
    scaleRight: dv.getFloat32(8, true),
    crankLengthMm: dv.getFloat32(12, true)
  }
}

export function encodeConfigPacket(
  validMask: number,
  clearMask: number,
  scaleLeft: number,
  scaleRight: number,
  crankLengthMm: number
): ArrayBuffer {
  const buf = new ArrayBuffer(16)
  const dv = new DataView(buf)
  dv.setUint8(0, CONFIG_PROTO_VERSION)
  dv.setUint8(1, validMask)
  dv.setUint8(2, clearMask)
  dv.setUint8(3, 0)
  dv.setFloat32(4, (validMask & CAL_VALID_SCALE_L) !== 0 ? scaleLeft : 0, true)
  dv.setFloat32(8, (validMask & CAL_VALID_SCALE_R) !== 0 ? scaleRight : 0, true)
  dv.setFloat32(12, (validMask & CAL_VALID_CRANK) !== 0 ? crankLengthMm : 0, true)
  return buf
}

export function decodeConfigStatusPacket(dv: DataView): CalibrationStatusPacket | null {
  if (dv.byteLength >= 20) {
    // Legacy 20-byte packet layout (origin/main firmware)
    return {
      statusFlags: dv.getUint8(16),
      ledStatusCode: dv.getUint8(17)
    }
  }
  if (dv.byteLength >= 2) {
    return {
      statusFlags: dv.getUint8(0),
      ledStatusCode: dv.getUint8(1)
    }
  }
  return null
}

export function encodeStartScaleCalCommand(side: CrankSide, referenceForceN: number): ArrayBuffer {
  const buf = new ArrayBuffer(8)
  const dv = new DataView(buf)
  dv.setUint8(0, SCALE_CAL_OPCODE_START)
  dv.setUint8(1, side === 'left' ? 0 : 1)
  dv.setUint16(2, 0, true)
  dv.setFloat32(4, referenceForceN, true)
  return buf
}

export function encodeZeroRefScaleCalCommand(side: CrankSide): ArrayBuffer {
  const buf = new ArrayBuffer(8)
  const dv = new DataView(buf)
  dv.setUint8(0, SCALE_CAL_OPCODE_ZERO)
  dv.setUint8(1, side === 'left' ? 0 : 1)
  return buf
}

export function encodeCancelScaleCalCommand(): ArrayBuffer {
  const buf = new ArrayBuffer(8)
  const dv = new DataView(buf)
  dv.setUint8(0, SCALE_CAL_OPCODE_CANCEL)
  return buf
}

export function decodeScaleCalStatusPacket(dv: DataView): ScaleCalStatusPacket | null {
  // Ignore stray write-echo notifications (8-byte command echoes)
  if (dv.byteLength < 12) return null
  return {
    result: dv.getUint8(0),
    channel: dv.getUint8(1),
    sampleCount: dv.getUint16(2, true),
    targetSamples: dv.getUint16(4, true),
    computedScale: dv.getFloat32(8, true)
  }
}

export function debugPacketToCsvLine(pkt: DebugPacket): string {
  return [
    pkt.timestamp,
    pkt.omega,
    pkt.accAngle,
    pkt.crankAngle,
    pkt.fLeft,
    pkt.fRight,
    pkt.fLeftPrev,
    pkt.fLeftNext,
    pkt.torque,
    pkt.powerInstant,
    pkt.powerFiltered,
    pkt.crankRevolutions,
    pkt.lastCrankTimestamp
  ].join(',')
}

export function cyclingPacketToCsvLine(pkt: CyclingPacket): string {
  return [
    pkt.timestamp,
    pkt.flags,
    pkt.instantaneousPower,
    pkt.pedalPowerBalance === null ? '' : pkt.pedalPowerBalance,
    pkt.crankRevolutions === null ? '' : pkt.crankRevolutions,
    pkt.lastCrankTimestamp === null ? '' : pkt.lastCrankTimestamp
  ].join(',')
}

export function formatDuration(ms: number): string {
  const totalSec = Math.max(0, Math.floor(ms / 1000))
  const min = Math.floor(totalSec / 60)
  const sec = totalSec % 60
  return `${String(min).padStart(2, '0')}:${String(sec).padStart(2, '0')}`
}

export function makeCsvFilename(mode: AppMode): string {
  const d = new Date()
  const p = (n: number) => String(n).padStart(2, '0')
  const stamp = `${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}`
  return `${stamp}_${mode}.csv`
}

export async function writeBleChar(
  char: BluetoothRemoteGATTCharacteristic,
  data: BufferSource
): Promise<void> {
  if (typeof char.writeValueWithResponse === 'function') {
    await char.writeValueWithResponse(data)
  } else {
    await char.writeValue(data)
  }
}
