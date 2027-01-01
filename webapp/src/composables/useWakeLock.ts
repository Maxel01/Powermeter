import { ref } from 'vue'
import { useEventLog } from './useEventLog'

const wakeLockEnabled = ref(true)

let wakeLock: WakeLockSentinel | null = null
let visibilityListenerAttached = false
let isConnectedCheck: () => boolean = () => false

function bindWakeLockConnectionCheck(fn: () => boolean): void {
  isConnectedCheck = fn
}

async function requestWakeLock(): Promise<void> {
  if (!wakeLockEnabled.value || !('wakeLock' in navigator) || wakeLock !== null) return
  try {
    wakeLock = await navigator.wakeLock.request('screen')
    wakeLock.addEventListener('release', () => {
      wakeLock = null
    })
  } catch (err) {
    const msg = err instanceof Error ? err.message : String(err)
    useEventLog().addLog(`Wake Lock inactive: ${msg}`)
  }
}

async function releaseWakeLock(): Promise<void> {
  if (wakeLock === null) return
  try {
    await wakeLock.release()
  } catch {
    // ignore release errors
  }
  wakeLock = null
}

function setWakeLockEnabled(enabled: boolean): void {
  wakeLockEnabled.value = enabled
  if (enabled && isConnectedCheck()) {
    void requestWakeLock()
  } else {
    void releaseWakeLock()
  }
}

function ensureVisibilityListener(): void {
  if (visibilityListenerAttached || typeof document === 'undefined') return
  visibilityListenerAttached = true
  document.addEventListener('visibilitychange', () => {
    if (document.visibilityState === 'visible' && isConnectedCheck() && wakeLockEnabled.value) {
      void requestWakeLock()
    }
  })
}

export function useWakeLock() {
  ensureVisibilityListener()
  return {
    wakeLockEnabled,
    requestWakeLock,
    releaseWakeLock,
    setWakeLockEnabled,
    bindWakeLockConnectionCheck
  }
}
