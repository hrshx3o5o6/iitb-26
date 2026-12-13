import { describe as suite, expect, it } from 'vitest'
import { computeChecks } from './checks'
import { clueEnd, describe, logEvents, robotAt, stateAt, survivorStatusAt, toPixel, withStart } from './replay'
import type { Replay } from './types'

function replay(over: Partial<Replay> = {}): Replay {
  return {
    mission: 't', end: 100,
    summary: {
      final_state: 'MISSION_COMPLETE', elapsed_sec: 90, confirmed_rescues: ['S-0001'], survivors_handled: ['S-0001'],
      navigation: { succeeded: 3, failed: 0 }, return_reason: '', returned_to_base: true, final_distance_to_base_m: 0.2,
      revisit_evidence: { 'C-0001': { landmark_id: 'L-0001', landmark_predates_clue: true, revisit_reached: true } },
      revisit_requirement_satisfied: true,
    },
    states: [{ t: 5, from: 'INITIALIZING', to: 'EXPLORING', reason: 'start' }, { t: 50, from: 'EXPLORING', to: 'RETURNING_TO_BASE', reason: 'done' }],
    poses: [{ t: 0, x: 0, y: 0, yaw: 0 }, { t: 10, x: 2, y: 0, yaw: 1 }],
    events: [
      { t: 30, type: 'SURVIVOR_STATUS', id: 'S-0001', detail: 'UNVERIFIED -> APPROACHING' },
      { t: 40.004, type: 'SURVIVOR_STATUS', id: 'S-0001', detail: 'AWAITING_CONFIRMATION -> RESCUED' },
      { t: 40.0, type: 'CLUE_RECEIVED', id: 'C-0001', detail: 'BESIDE RED_TANK from S-0001' },
      { t: 40.0, type: 'RESCUE_CONFIRMED', id: 'S-0001', detail: '{"confirmation_id":"LOCAL-SIM-CONF-0001","reason":"SIMULATED: robot within assistance radius (0.98 m)"}' },
      { t: 60, type: 'CLUE_STATUS', id: 'C-0001', detail: 'RESOLVED: survivor S-0002 rescued' },
    ],
    survivors: [{ id: 'S-0001', x: 0.85, y: 3.8, first: 20, status: 'RESCUED', obs: 5, conf_id: 'LOCAL-SIM-CONF-0001' }],
    landmarks: [],
    clues: [{ id: 'C-0001', status: 'RESOLVED', relation: 'BESIDE', landmark_type: 'RED_TANK', radius: 2.5, received: 40,
      resolved_at: 40, landmark: 'L-0001', predates: true, x: 4.3, y: -0.4 }],
    goals: [], focus: [],
    truth: [{ name: 'survivor 1', kind: 'PERSON', x: 0.8, y: 3.9 }],
    map: { png: '', w: 100, h: 80, res: 0.05, ox: -1, oy: -2 },
    ...over,
  }
}

const byTitle = (r: Replay, start: string) => computeChecks(r).find(c => c.title.startsWith(start))!

suite('replay helpers', () => {
  it('interpolates the robot between poses and clamps at the ends', () => {
    const p = replay().poses
    expect(robotAt(p, 5)).toMatchObject({ x: 1, y: 0 })
    expect(robotAt(p, -1)).toMatchObject({ x: 0 })
    expect(robotAt(p, 99)).toMatchObject({ x: 2 })
    expect(robotAt([], 1)).toBeNull()
  })
  it('maps metres to image pixels with row 0 at the top', () => {
    expect(toPixel(replay().map, -1, -2)).toEqual([0, 80])
    expect(toPixel(replay().map, 0, 0)).toEqual([20, 40])
  })
  it('finds the state and survivor status at a time', () => {
    const r = replay()
    expect(stateAt(withStart(r.states), 2).to).toBe('INITIALIZING')
    expect(stateAt(withStart(r.states), 55).to).toBe('RETURNING_TO_BASE')
    expect(survivorStatusAt(r.events, r.survivors[0], 35)).toBe('APPROACHING')
    expect(survivorStatusAt(r.events, r.survivors[0], 45)).toBe('RESCUED')
    expect(clueEnd(r.events, r.clues[0])).toBe(60)
  })
  it('drops momentary next-task hops from the log and labels rescues', () => {
    const ev = [{ t: 1, type: 'STATE_TRANSITION', id: '', detail: 'X -> RESOLVING_NEXT_TASK: selecting next task' },
      { t: 2, type: 'STATE_TRANSITION', id: '', detail: 'X -> SAFE_STOP: cannot reach base' }]
    expect(logEvents(ev)).toHaveLength(1)
    expect(describe(ev[1])).toMatchObject({ head: 'safe stop', tone: 'bad' })
    expect(describe(replay().events[3])).toMatchObject({ head: 'S-0001 rescued', tone: 'good' })
  })
})

suite('checks', () => {
  it('passes a clean run', () => {
    expect(computeChecks(replay()).every(c => c.ok)).toBe(true)
  })
  it('allows millisecond skew between nodes but not a clue clearly before the rescue', () => {
    expect(byTitle(replay(), 'Clue released').ok).toBe(true)
    const early = replay()
    early.events = early.events.map(e => e.type === 'CLUE_RECEIVED' ? { ...e, t: 39.5 } : e)
    expect(byTitle(early, 'Clue released').ok).toBe(false)
  })
  it('flags a missed survivor and a survivor rescued twice against the true positions', () => {
    const missed = replay({ truth: [...replay().truth, { name: 'survivor 2', kind: 'PERSON', x: 5, y: -2.6 }] })
    expect(byTitle(missed, 'Each real survivor')).toMatchObject({ ok: false })
    expect(byTitle(missed, 'Each real survivor').evidence).toContain('survivor 2: not rescued')
    const twice = replay()
    twice.survivors = [...twice.survivors, { ...twice.survivors[0], id: 'S-0008', x: 1.2 }]
    expect(byTitle(twice, 'Each real survivor').evidence).toContain('rescued 2 times')
  })
  it('omits the truth check when no true positions were exported', () => {
    expect(computeChecks(replay({ truth: [] })).some(c => c.title.startsWith('Each real survivor'))).toBe(false)
  })
})
