import { describe as suite, expect, it } from 'vitest'
import { TfTree, compose, fromMemoryMarkers, gridFromOccupancy, scanPoints, validBridgeUrl, type MarkerMsg } from './live'
import { FREE, OCCUPIED, UNKNOWN, gridFromGray, observedBounds, occupiedCentres, sceneFromReplay } from './scene'
import type { Replay } from './types'

const q = (yaw: number) => ({ x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) })
const near = (a: number, b: number) => expect(a).toBeCloseTo(b, 6)

suite('grids', () => {
  it('flips image rows so row 0 is the bottom of the map', () => {
    // 2x2 image, top row: occupied, unknown; bottom row: free, free
    const g = gridFromGray([0, 205, 254, 254], 2, 2, 0.5, -1, -1)
    expect(Array.from(g.cells)).toEqual([FREE, FREE, OCCUPIED, UNKNOWN])
    expect(occupiedCentres(g)).toEqual([[-0.75, -0.25]])
  })
  it('reads OccupancyGrid values with -1 as unknown and >= 50 as occupied', () => {
    const g = gridFromOccupancy({ info: { resolution: 1, width: 4, height: 1, origin: { position: { x: 2, y: 3, z: 0 }, orientation: q(0) } }, data: [-1, 0, 49, 100] })
    expect(Array.from(g.cells)).toEqual([UNKNOWN, FREE, FREE, OCCUPIED])
    expect([g.ox, g.oy]).toEqual([2, 3])
  })
  it('bounds only the observed cells', () => {
    const g = gridFromOccupancy({ info: { resolution: 1, width: 4, height: 4, origin: { position: { x: 0, y: 0, z: 0 }, orientation: q(0) } },
      data: [-1, -1, -1, -1, -1, 0, 0, -1, -1, 0, 100, -1, -1, -1, -1, -1] })
    expect(observedBounds(g)).toEqual([2, 2, 2])
  })
})

suite('live transforms', () => {
  it('chains map -> odom -> base_footprint', () => {
    const tf = new TfTree()
    tf.update({ transforms: [{ header: { frame_id: 'map' }, child_frame_id: 'odom', transform: { translation: { x: 1, y: 0, z: 0 }, rotation: q(Math.PI / 2) } }] })
    tf.update({ transforms: [{ header: { frame_id: '/odom' }, child_frame_id: 'base_footprint', transform: { translation: { x: 2, y: 0, z: 0 }, rotation: q(0) } }] })
    const p = tf.lookup('map', 'base_footprint')!
    near(p.x, 1); near(p.y, 2); near(p.yaw, Math.PI / 2)
    expect(tf.lookup('map', 'camera_link')).toBeNull()
  })
  it('projects laser ranges into the map, skipping invalid returns', () => {
    const scan = { angle_min: 0, angle_increment: Math.PI / 2, range_min: 0.1, range_max: 10, ranges: [1, null, Infinity, 0.05] }
    const pts = scanPoints(scan, { x: 1, y: 1, yaw: Math.PI / 2 }, { x: 0, y: 0, yaw: 0 }, 1)
    expect(pts).toHaveLength(1)
    near(pts[0][0], 1); near(pts[0][1], 2)
    const c = compose({ x: 0, y: 0, yaw: Math.PI }, { x: 1, y: 0, yaw: 0 })
    near(c.x, -1)
  })
  it('turns memory markers into survivors, landmarks and the route', () => {
    const mk = (ns: string, id: number, type: number, x: number, text = '', points: { x: number; y: number; z: number }[] = []): MarkerMsg =>
      ({ ns, id, type, action: 0, pose: { position: { x, y: 0, z: 0 } }, scale: { x: 0.4, y: 0.4, z: 0.4 }, text, points })
    const { objects, route } = fromMemoryMarkers({ markers: [
      mk('', 0, 0, 0), mk('landmarks', 0, 3, 4, ''), mk('labels', 0, 9, 4, 'L-0001 RED_TANK (CONFIRMED)'),
      mk('survivors', 1, 2, 1), mk('labels', 1, 9, 1, 'S-0001 RESCUED'),
      mk('route', 2, 4, 0, '', [{ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 0 }]),
    ] })
    expect(objects).toEqual([
      expect.objectContaining({ key: 'L-0001', label: 'L-0001 red tank', tone: 'red', shape: 'tank' }),
      expect.objectContaining({ key: 'S-0001', label: 'S-0001 rescued', tone: 'blue', shape: 'person' }),
    ])
    expect(route).toEqual([[0, 0], [1, 1]])
  })
  it('accepts only websocket bridge addresses', () => {
    expect(validBridgeUrl('ws://localhost:9090')).toBe(true)
    expect(validBridgeUrl('http://localhost:9090')).toBe(false)
    expect(validBridgeUrl('javascript:alert(1)')).toBe(false)
  })
})

suite('replay scene', () => {
  const r = {
    poses: [{ t: 0, x: 0, y: 0, yaw: 0 }, { t: 10, x: 2, y: 0, yaw: 0 }],
    events: [{ t: 8, type: 'SURVIVOR_STATUS', id: 'S-0001', detail: 'AWAITING_CONFIRMATION -> RESCUED' },
      { t: 20, type: 'CLUE_STATUS', id: 'C-0001', detail: 'RESOLVED: done' }],
    survivors: [{ id: 'S-0001', x: 1, y: 1, first: 5, status: 'RESCUED', obs: 3, conf_id: 'X' }],
    landmarks: [{ id: 'L-0001', type: 'BLUE_CONTAINER', x: 3, y: 0, first: 2, status: 'CONFIRMED', obs: 4 }],
    clues: [{ id: 'C-0001', status: 'RESOLVED', relation: 'BESIDE', landmark_type: 'BLUE_CONTAINER', radius: 2, received: 9, resolved_at: 9,
      landmark: 'L-0001', predates: true, x: 3, y: 0 }],
    goals: [{ t: 3, purpose: 'EXPLORE', ok: true, x: 2, y: 0 }],
    focus: [{ t: 12, r: 3 }],
    truth: [{ name: 'survivor 1', kind: 'PERSON', x: 1.1, y: 1 }],
  } as unknown as Replay
  it('shows only what was known at time t', () => {
    const early = sceneFromReplay(r, null, 4, false)
    expect(early.objects.map(o => o.key)).toEqual(['L-0001'])
    expect(early.regions).toEqual([])
    expect(early.robot).toMatchObject({ x: 0.8 })
    const mid = sceneFromReplay(r, null, 15, true)
    expect(mid.objects.map(o => [o.key, o.tone])).toEqual([['L-0001', 'blue'], ['S-0001', 'blue'], ['truth survivor 1', 'mute']])
    expect(mid.regions.map(g => [g.r, g.dashed])).toEqual([[2, false], [3, true]])
    expect(sceneFromReplay(r, null, 25, false).regions).toEqual([])
  })
})
