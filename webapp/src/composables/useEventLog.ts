import { ref } from 'vue'

export type NotifyColor = 'success' | 'warning' | 'error' | 'info'
export type NotifyFn = (title: string, color?: NotifyColor) => void

export interface LogEntry {
  time: string
  message: string
}

const MAX_LOG_LINES = 60

const eventLog = ref<LogEntry[]>([])
let notifyHandler: NotifyFn | null = null

function addLog(message: string): void {
  const time = new Date().toTimeString().slice(0, 8)
  eventLog.value = [...eventLog.value.slice(-(MAX_LOG_LINES - 1)), { time, message }]
}

function clearLog(): void {
  eventLog.value = []
}

function notify(title: string, color: NotifyColor = 'info'): void {
  notifyHandler?.(title, color)
}

export function useEventLog(notifier?: NotifyFn) {
  if (notifier) {
    notifyHandler = notifier
  }
  return {
    eventLog,
    addLog,
    clearLog,
    notify
  }
}
