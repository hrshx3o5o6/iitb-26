import { clueEnd, robotAt, survivorStatusAt } from './replay'
import type { Replay } from './types'

export interface Pose2 { x: number; y: number; yaw: number }
export type XY = [number, number]

/** Occupancy grid in ROS layout: cells[r * w + c], row 0 at the origin (smallest y). 0 free, 1 occupied, 2 unknown. */
export interface Grid { w: number; h: number; res: number; ox: number; oy: number; cells: Uint8Array }
export const FREE = 0, OCCUPIED = 1, UNKNOWN = 2

export type Tone = 'red' | 'blue' | 'mute' | 'ink'
export type Shape = 'person' | 'tank' | 'box' | 'disk'
export interface SceneObject { key: string; x: number; y: number; label: string; tone: Tone; shape: Shape; ghost?: boolean; radius?: number }
export interface Region { key: string; x: number; y: number; r: number; dashed: boolean; label?: string }

export interface SceneData {
  grid: Grid | null
  robot: Pose2 | null
  path: XY[]
  plan: XY[]
  scan: XY[]
  objects: SceneObject[]
  regions: Region[]
  goals: { x: number; y: number; ok: boolean }[]
}

export const emptyScene = (): SceneData => ({ grid: null, robot: null, path: [], plan: [], scan: [], objects: [], regions: [], goals: [] })

/** Grid from a grey image whose first row is the top of the map (largest y), as in map_saver PNG/PGM files. */
export function gridFromGray(gray: ArrayLike<number>, w: number, h: number, res: number, ox: number, oy: number): Grid {
  const cells = new Uint8Array(w * h)
  for (let r = 0; r < h; r++) {
    const src = (h - 1 - r) * w
    for (let c = 0; c < w; c++) {
      const v = gray[src + c]
      cells[r * w + c] = v < 100 ? OCCUPIED : v > 230 ? FREE : UNKNOWN
    }
  }
  return { w, h, res, ox, oy, cells }
}

/** Cells to draw as walls, as world-frame centres. */
export function occupiedCentres(g: Grid): XY[] {
  const out: XY[] = []
  for (let r = 0; r < g.h; r++)
    for (let c = 0; c < g.w; c++)
      if (g.cells[r * g.w + c] === OCCUPIED) out.push([g.ox + (c + 0.5) * g.res, g.oy + (r + 0.5) * g.res])
  return out
}

/** World-frame bounds of the observed part of the grid: [cx, cy, span]. */
export function observedBounds(g: Grid): [number, number, number] {
  let c0 = g.w, c1 = -1, r0 = g.h, r1 = -1
  for (let r = 0; r < g.h; r++)
    for (let c = 0; c < g.w; c++)
      if (g.cells[r * g.w + c] !== UNKNOWN) { c0 = Math.min(c0, c); c1 = Math.max(c1, c); r0 = Math.min(r0, r); r1 = Math.max(r1, r) }
  if (c1 < 0) return [g.ox + (g.w * g.res) / 2, g.oy + (g.h * g.res) / 2, Math.max(g.w, g.h) * g.res]
  const x0 = g.ox + c0 * g.res, x1 = g.ox + (c1 + 1) * g.res, y0 = g.oy + r0 * g.res, y1 = g.oy + (r1 + 1) * g.res
  return [(x0 + x1) / 2, (y0 + y1) / 2, Math.max(x1 - x0, y1 - y0, 1)]
}

const human = (s: string) => s.toLowerCase().replace(/_/g, ' ')

export function landmarkShape(type: string): Shape {
  return /TANK|BARREL/.test(type) ? 'tank' : 'box'
}
export function landmarkTone(type: string): Tone {
  return /RED/.test(type) ? 'red' : /BLUE/.test(type) ? 'blue' : 'ink'
}

/** The replay at time t as a scene: what the robot knew then, plus true positions if asked. */
export function sceneFromReplay(r: Replay, grid: Grid | null, t: number, showTruth: boolean): SceneData {
  const robot = robotAt(r.poses, t)
  const path: XY[] = r.poses.filter(p => p.t <= t).map(p => [p.x, p.y])
  if (robot && t > 0) path.push([robot.x, robot.y])
  const objects: SceneObject[] = []
  for (const l of r.landmarks.filter(l => l.first <= t))
    objects.push({ key: l.id, x: l.x, y: l.y, label: `${l.id} ${human(l.type)}`, tone: landmarkTone(l.type), shape: landmarkShape(l.type) })
  for (const s of r.survivors.filter(s => s.first <= t)) {
    const st = survivorStatusAt(r.events, s, t)
    objects.push({ key: s.id, x: s.x, y: s.y, label: `${s.id} ${human(st)}`, tone: st === 'RESCUED' ? 'blue' : 'red', shape: 'person' })
  }
  if (showTruth)
    for (const o of r.truth)
      objects.push({ key: `truth ${o.name}`, x: o.x, y: o.y, label: `true ${o.name}`, tone: 'mute', ghost: true,
        shape: o.kind === 'PERSON' ? 'person' : landmarkShape(o.name.toUpperCase().replace(/ /g, '_')) })
  const regions: Region[] = []
  for (const c of r.clues) {
    if (c.x == null || c.y == null || c.resolved_at == null || t < c.resolved_at || t >= clueEnd(r.events, c)) continue
    regions.push({ key: c.id, x: c.x, y: c.y, r: c.radius, dashed: false, label: `clue ${c.id}: ${human(c.relation)} ${human(c.landmark_type)}` })
    for (const f of r.focus.filter(f => f.t <= t)) regions.push({ key: `${c.id} focus ${f.t}`, x: c.x, y: c.y, r: f.r, dashed: true })
  }
  const goals = r.goals.filter(g => g.t <= t && g.purpose !== 'RETURN').map(g => ({ x: g.x, y: g.y, ok: g.ok }))
  return { grid, robot, path, plan: [], scan: [], objects, regions, goals }
}
