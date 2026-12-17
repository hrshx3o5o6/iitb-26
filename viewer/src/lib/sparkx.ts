import { FREE, OCCUPIED, UNKNOWN, type Grid, type SceneData, type SceneObject, type Region } from './scene'
// SparkX mission model: the topics published by sparkx_mac_demo/bus (SparkX names, rosbridge v2 JSON).
// Pure functions only, so the view stays a thin layer over this state.

export interface Pt { x: number; y: number }

export interface MissionStatus {
  state: string; time_left_s: number; time_limit_s: number; score: number; rescued: number; running: boolean
  finish?: string
}
export interface MissionEvent { t: number; source: 'referee' | 'team'; type: string; score_delta: number; description: string }
export interface Hint { hint_id: string; text: string; marker_id: number; marker_bearing_deg: number; marker_distance_m: number; relation: string }
export interface ClueEntry { hint_id: string; status: string; search_center?: Pt; search_radius_m?: number }
export interface SemanticObject { id: string; kind: 'survivor' | 'marker' | 'fire'; x: number; y: number; observations: number; status: string }
export interface GridMsg { rows: string[]; cell: number; x0: number; y0: number; n: number; m: number }
export interface TruthMsg {
  track: number[][]
  survivors: { id: string; x: number; y: number; rescued: boolean }[]
  mannequins: { id: string; x: number; y: number }[]
  heat_sources: { kind: string; x: number; y: number }[]
  fires: { x: number; y: number; radius: number }[]
  markers: { id: number; x: number; y: number }[]
  clues: { hint_id: string; target: string; released_by: string; relation: string; text: string }[]
  rects: number[][]
  time_limit_s: number
}
export interface Done { finish: string; score: number; rescued: number; rejected: number; clue_bonus: number; artefacts: string; map_score: number; record_score: number }

export interface SparkxState {
  status: MissionStatus | null
  state: string
  rover: Pt | null
  heading: number
  map: GridMsg | null
  semantic: SemanticObject[]
  clues: ClueEntry[]
  hints: Hint[]
  rgb: string | null
  thermal: string | null
  truth: TruthMsg | null
  events: MissionEvent[]
  done: Done | null
}

export const EMPTY: SparkxState = {
  status: null, state: '', rover: null, heading: 0, map: null, semantic: [], clues: [], hints: [],
  rgb: null, thermal: null, truth: null, events: [], done: null,
}

const MAX_EVENTS = 300

/** Apply one topic message. Returns a new state; never mutates. */
export function applyTopic(s: SparkxState, topic: string, msg: unknown): SparkxState {
  switch (topic) {
    case '/sparkx/mission/status': {
      const m = msg as MissionStatus & Partial<Done>
      const done = m.running === false && m.finish ? (m as Done) : s.done
      return { ...s, status: m, state: m.state ?? s.state, done }
    }
    case '/sparkx/mission/events': {
      const e = msg as MissionEvent
      return { ...s, events: [e, ...s.events].slice(0, MAX_EVENTS) }
    }
    case '/sparkx/mission/hints': {
      const h = msg as Hint
      return s.hints.some(x => x.hint_id === h.hint_id) ? s : { ...s, hints: [...s.hints, h] }
    }
    case '/team/behavior_state': {
      const b = msg as { state: string; target: Pt; heading_rad: number }
      return { ...s, state: b.state, rover: b.target, heading: b.heading_rad }
    }
    case '/team/clues': return { ...s, clues: (msg as { clues: ClueEntry[] }).clues }
    case '/team/semantic_map': return { ...s, semantic: (msg as { objects: SemanticObject[] }).objects }
    case '/map': return { ...s, map: msg as GridMsg }
    case '/camera/color/compressed': return { ...s, rgb: (msg as { data: string }).data }
    case '/thermal/compressed': return { ...s, thermal: (msg as { data: string }).data }
    case '/organiser/ground_truth': return { ...s, truth: msg as TruthMsg }
    default: return s
  }
}

// ---------- wording the page shows (no engineering names)
const STATE: Record<string, string> = {
  INITIALIZING: 'Starting up', EXPLORE: 'Exploring', LOOK: 'Scanning the area',
  INVESTIGATE: 'Approaching a person', DWELL: 'Holding still to report', RECOVER: 'Backing away',
  RETURN: 'Heading back to base', DONE: 'Mission finished',
}
export const humanState = (s: string): string => STATE[s] ?? s.toLowerCase().replace(/_/g, ' ')

export interface Line { tone: 'good' | 'bad' | 'warn' | 'plain'; text: string }
/** Plain-language line for an event. Null means routine noise that stays out of the feed. */
export function humanEvent(e: MissionEvent): Line | null {
  const d = e.description
  if (e.source === 'referee') {
    switch (e.type) {
      case 'RESCUE_CONFIRMED': return { tone: 'good', text: `Rescue confirmed: ${d.match(/S-\d+/)?.[0] ?? ''} (+${e.score_delta})` }
      case 'RESCUE_REJECTED': return { tone: 'bad', text: `Report rejected (${e.score_delta})` }
      case 'SURVIVOR_CONTACT': return { tone: 'bad', text: 'Touched a person or decoy (−50)' }
      case 'COLLISION': return { tone: 'warn', text: 'Bumped into an obstacle (−10)' }
      case 'IDLE': return { tone: 'warn', text: 'Not moving for a while (−10)' }
      case 'LATE_REPORT': return { tone: 'bad', text: 'Confirmation came too late (−20)' }
      case 'AFTERSHOCK': return { tone: 'warn', text: 'Aftershock: rubble blocks a street' }
      case 'RETURN_BONUS': return { tone: 'good', text: 'Back in base with a rescue (+100)' }
      case 'TIME_BONUS': return { tone: 'good', text: 'All rescued and home early' }
      case 'CLUE_BONUS': return { tone: 'good', text: `Clue-led rescue (+50): ${d}` }
      default: return null
    }
  }
  if (/^RESCUED cand-/.test(d)) return null                        // the referee's line says the same
  if (/-> EXPLORE/.test(d)) return null
  if (/-> INVESTIGATE/.test(d)) return { tone: 'plain', text: 'Spotted someone, approaching' }
  if (/-> LOOK/.test(d)) return { tone: 'plain', text: 'Scanning the area' }
  if (/-> RECOVER|stuck/.test(d)) return { tone: 'warn', text: 'Stuck, backing away' }
  if (/no route to base/.test(d)) return { tone: 'warn', text: 'No clear route home yet' }
  if (/RETURN -> DONE/.test(d)) return { tone: 'good', text: 'Back in base' }
  if (/-> RETURN/.test(d)) return { tone: 'plain', text: 'Heading back to base' }
  const clue = d.match(/^clue (C-\d+)(.*)$/)
  if (clue) {
    if (/received/.test(clue[2])) return { tone: 'plain', text: `New clue ${clue[1]}` }
    if (/search circle/.test(clue[2])) return { tone: 'plain', text: `Searching the area named by ${clue[1]}` }
    if (/RESOLVED/.test(clue[2])) return { tone: 'good', text: `Clue ${clue[1]} solved` }
    if (/UNRESOLVED/.test(clue[2])) return { tone: 'warn', text: `Clue ${clue[1]}: nobody found there` }
  }
  return null
}

export const clueWord: Record<string, string> = {
  PENDING: 'waiting', SEARCHING: 'searching', RESOLVED: 'solved', UNRESOLVED: 'not found',
}

export function mmss(seconds: number): string {
  const s = Math.max(0, Math.round(seconds))
  return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`
}

/** Decode the compact map: '0' unknown, '1' free, '2' wall. Rows are top (largest y) first. */
export function cellsOf(map: GridMsg): { i: number; j: number; v: number }[] {
  const out: { i: number; j: number; v: number }[] = []
  map.rows.forEach((row, j) => {
    for (let i = 0; i < row.length; i++) {
      const v = row.charCodeAt(i) - 48
      if (v !== 0) out.push({ i, j, v })
    }
  })
  return out
}

// ---------- 3D scenes (the same scene model the RESQ viewer draws in three.js)

/** The rover's grid: '0' unknown, '1' free, '2' wall, first row is the top (largest y). */
function gridFromRows(m: GridMsg): Grid {
  const w = m.n, h = m.m, cells = new Uint8Array(w * h)
  cells.fill(UNKNOWN)
  for (const { i, j, v } of cellsOf(m)) cells[j * w + i] = v === 1 ? FREE : OCCUPIED
  return { w, h, res: m.cell, ox: m.x0, oy: m.y0, cells }
}

/** The organiser's grid, rasterised from the true solid rectangles. */
function gridFromRects(rects: number[][], res = 0.5): Grid {
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity
  for (const [a, b, c, d] of rects) { x0 = Math.min(x0, a); y0 = Math.min(y0, b); x1 = Math.max(x1, c); y1 = Math.max(y1, d) }
  x0 -= 2; y0 -= 2; x1 += 2; y1 += 2
  const w = Math.ceil((x1 - x0) / res), h = Math.ceil((y1 - y0) / res)
  const cells = new Uint8Array(w * h).fill(FREE)
  for (const [a, b, c, d] of rects) {
    const i0 = Math.max(0, Math.floor((a - x0) / res)), i1 = Math.min(w - 1, Math.floor((c - x0) / res))
    const j0 = Math.max(0, Math.floor((b - y0) / res)), j1 = Math.min(h - 1, Math.floor((d - y0) / res))
    for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) cells[(h - 1 - j) * w + i] = OCCUPIED
  }
  return { w, h, res, ox: x0, oy: y0, cells }
}

export function roverScene(s: SparkxState): SceneData {
  const objects: SceneObject[] = []
  for (const o of s.semantic) {
    const key = `${o.kind}-${o.id}`
    if (o.kind === 'survivor') objects.push({ key, x: o.x, y: o.y, label: o.status === 'RESCUED' ? `${o.id} rescued` : `${o.id} located`, tone: o.status === 'RESCUED' ? 'blue' : 'red', shape: 'person' })
    else if (o.kind === 'marker') objects.push({ key, x: o.x, y: o.y, label: `marker ${o.id.replace('marker-', '')}`, tone: 'blue', shape: 'tank' })
    else objects.push({ key, x: o.x, y: o.y, label: 'fire', tone: 'red', shape: 'disk', radius: 2.5 })
  }
  const regions: Region[] = s.clues
    .filter(c => c.status === 'SEARCHING' && c.search_center && c.search_radius_m)
    .map(c => ({ key: c.hint_id, x: c.search_center!.x, y: c.search_center!.y, r: c.search_radius_m!, dashed: true, label: c.hint_id }))
  return {
    grid: s.map ? gridFromRows(s.map) : null,
    robot: s.rover ? { x: s.rover.x, y: s.rover.y, yaw: s.heading } : null,
    path: [], plan: [], scan: [], objects, regions, goals: [],
  }
}

export function organiserScene(s: SparkxState, t: TruthMsg): SceneData {
  const objects: SceneObject[] = []
  for (const p of t.survivors) objects.push({ key: p.id, x: p.x, y: p.y, label: p.rescued ? `${p.id} rescued` : p.id, tone: p.rescued ? 'blue' : 'red', shape: 'person' })
  for (const p of t.mannequins) objects.push({ key: p.id, x: p.x, y: p.y, label: `${p.id} (cold decoy)`, tone: 'mute', shape: 'person', ghost: true })
  t.heat_sources.forEach((h, k) => objects.push({ key: `heat-${k}`, x: h.x, y: h.y, label: `${h.kind} (heat source)`, tone: 'mute', shape: 'box' }))
  t.fires.forEach((f, k) => objects.push({ key: `fire-${k}`, x: f.x, y: f.y, label: 'fire', tone: 'red', shape: 'disk', radius: f.radius }))
  t.markers.forEach(m => objects.push({ key: `marker-${m.id}`, x: m.x, y: m.y, label: `marker ${m.id}`, tone: 'blue', shape: 'tank' }))
  const last = t.track[t.track.length - 1]
  const regions: Region[] = s.rover ? [{ key: 'estimate', x: s.rover.x, y: s.rover.y, r: 0.6, dashed: true, label: 'rover estimate' }] : []
  return {
    grid: gridFromRects(t.rects),
    robot: last ? { x: last[1], y: last[2], yaw: last[3] } : null,
    path: t.track.map(([, x, y]) => [x, y] as [number, number]),
    plan: [], scan: [], objects, regions, goals: [],
  }
}
