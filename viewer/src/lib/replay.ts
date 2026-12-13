import type { Clue, MissionEvent, Pose, Replay, StateChange, Survivor } from './types'

export const dist = (a: { x: number; y: number }, b: { x: number; y: number }) => Math.hypot(a.x - b.x, a.y - b.y)

/** Map metres to map-image pixels (image row 0 is the map's largest y). */
export function toPixel(map: Replay['map'], x: number, y: number): [number, number] {
  return [(x - map.ox) / map.res, map.h - (y - map.oy) / map.res]
}

/** Robot pose at time t, linearly interpolated between recorded poses. */
export function robotAt(poses: Pose[], t: number): Pose | null {
  if (!poses.length) return null
  if (t <= poses[0].t) return poses[0]
  for (let i = 1; i < poses.length; i++) {
    const b = poses[i]
    if (b.t >= t) {
      const a = poses[i - 1]
      const f = (t - a.t) / Math.max(1e-6, b.t - a.t)
      return { t, x: a.x + f * (b.x - a.x), y: a.y + f * (b.y - a.y), yaw: f < 0.5 ? a.yaw : b.yaw }
    }
  }
  return poses[poses.length - 1]
}

export function withStart(states: StateChange[]): StateChange[] {
  return [{ t: 0, to: 'INITIALIZING' }, ...states]
}

/** The state the mission was in at time t. */
export function stateAt(states: StateChange[], t: number): StateChange {
  let cur = states[0]
  for (const s of states) if (s.t <= t) cur = s
  return cur
}

/** Survivor record status at time t, from SURVIVOR_STATUS events ("A -> B"). */
export function survivorStatusAt(events: MissionEvent[], s: Survivor, t: number): string {
  let status = 'UNVERIFIED'
  for (const e of events)
    if (e.type === 'SURVIVOR_STATUS' && e.id === s.id && e.t <= t) status = (e.detail.split('->')[1] ?? status).trim()
  return status
}

/** When the clue stopped being active (RESOLVED or UNRESOLVED), or Infinity. */
export function clueEnd(events: MissionEvent[], c: Clue): number {
  const e = events.find(ev => ev.type === 'CLUE_STATUS' && ev.id === c.id && /^(RESOLVED|UNRESOLVED)/.test(ev.detail))
  return e ? e.t : Infinity
}

export type Family = 'start' | 'explore' | 'survivor' | 'clue' | 'return' | 'done' | 'stop'
const FAMILY: Record<string, Family> = {
  EXPLORING: 'explore', WAITING_FOR_LANDMARK: 'explore', APPROACHING_SURVIVOR: 'survivor',
  VERIFYING_SURVIVOR: 'survivor', REQUESTING_RESCUE_CONFIRMATION: 'survivor', PROCESSING_CLUE: 'clue',
  REVISITING_LANDMARK: 'clue', SEARCHING_CLUE_REGION: 'clue', CLUE_AMBIGUOUS: 'clue', RETURNING_TO_BASE: 'return',
  MISSION_COMPLETE: 'done', SAFE_STOP: 'stop', MISSION_ABORTED: 'stop',
}
export const familyOf = (state: string): Family => FAMILY[state] ?? 'start'

const LOGGED = new Set(['STATE_TRANSITION', 'SURVIVOR_CANDIDATE', 'RESCUE_CONFIRMED', 'RESCUE_REJECTED', 'CLUE_RECEIVED',
  'CLUE_STATUS', 'LANDMARK_CONFIRMED', 'VERIFY_FAILED', 'ROUTE_BLOCKED', 'CLUE_AMBIGUOUS', 'EXPLORATION_DECISION',
  'SURVIVOR_RESEEN'])

/** Events worth showing in the log (drops the momentary RESOLVING_NEXT_TASK hops). */
export function logEvents(events: MissionEvent[]): MissionEvent[] {
  return events.filter(e => LOGGED.has(e.type)
    && !(e.type === 'STATE_TRANSITION' && /RESOLVING_NEXT_TASK/.test(e.detail.split('->')[1] ?? '')))
}

export type Tone = 'plain' | 'good' | 'bad'
export interface Described { head: string; body: string; tone: Tone }

export function describe(e: MissionEvent): Described {
  const human = (s: string) => s.toLowerCase().replace(/_/g, ' ')
  if (e.type === 'STATE_TRANSITION') {
    const m = e.detail.match(/->\s*(\S+):\s*(.*)$/)
    const to = m?.[1] ?? ''
    return { head: m ? human(to) : 'state', body: m ? m[2] : e.detail, tone: to === 'SAFE_STOP' || to === 'MISSION_ABORTED' ? 'bad' : 'plain' }
  }
  if (e.type === 'RESCUE_CONFIRMED') {
    try {
      const d = JSON.parse(e.detail) as { confirmation_id: string; reason: string }
      return { head: `${e.id} rescued`, body: `${d.confirmation_id}: ${d.reason}`, tone: 'good' }
    } catch { return { head: `${e.id} rescued`, body: e.detail, tone: 'good' } }
  }
  if (e.type === 'EXPLORATION_DECISION')
    return { head: 'frontier chosen', body: (e.detail.split(';')[0] ?? '').replace('chosen=', 'goal ').trim(), tone: 'plain' }
  const bad = /REJECTED|FAILED|BLOCKED|AMBIGUOUS/.test(e.type) || /^UNRESOLVED/.test(e.detail)
  const good = e.type === 'CLUE_STATUS' && /^RESOLVED/.test(e.detail)
  return { head: human(e.type) + (e.id ? ` ${e.id}` : ''), body: e.detail, tone: bad ? 'bad' : good ? 'good' : 'plain' }
}
