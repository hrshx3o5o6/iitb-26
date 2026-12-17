import { describe, expect, it } from 'vitest'
import { EMPTY, applyTopic, cellsOf, humanEvent, humanState, mmss } from './sparkx'

describe('SparkX topic reducer', () => {
  it('keeps events newest first and caps the feed', () => {
    let s = EMPTY
    for (let k = 0; k < 400; k++) s = applyTopic(s, '/sparkx/mission/events', { t: k, source: 'team', type: 'TEAM', score_delta: 0, description: `e${k}` })
    expect(s.events.length).toBe(300)
    expect(s.events[0].t).toBe(399)
  })

  it('publishes each hint once', () => {
    const h = { hint_id: 'C-01', text: 'x', marker_id: 3, marker_bearing_deg: 0, marker_distance_m: 9, relation: 'NEAR' }
    let s = applyTopic(EMPTY, '/sparkx/mission/hints', h)
    s = applyTopic(s, '/sparkx/mission/hints', h)
    expect(s.hints.length).toBe(1)
  })

  it('takes the rover pose and heading from the behaviour topic', () => {
    const s = applyTopic(EMPTY, '/team/behavior_state', { state: 'EXPLORE', target: { x: 2, y: -3 }, heading_rad: 1.2 })
    expect(s.rover).toEqual({ x: 2, y: -3 })
    expect(s.heading).toBeCloseTo(1.2)
    expect(s.state).toBe('EXPLORE')
  })

  it('stores the final result when the mission reports running false', () => {
    const done = { state: 'DONE', running: false, finish: 'END_MISSION:COMPLETED (in base)', score: 500, rescued: 4,
      rejected: 0, clue_bonus: 50, map_score: 60, record_score: 30, artefacts: 'runs/x' }
    const s = applyTopic(EMPTY, '/sparkx/mission/status', done)
    expect(s.done?.score).toBe(500)
  })

  it('ignores unknown topics', () => {
    expect(applyTopic(EMPTY, '/nope', {})).toBe(EMPTY)
  })
})

describe('plain-language feed', () => {
  it('turns referee rescues into a sentence with the score change', () => {
    const line = humanEvent({ t: 1, source: 'referee', type: 'RESCUE_CONFIRMED', score_delta: 115, description: 'S-03 rescued, position error 0.25 m' })
    expect(line).toEqual({ tone: 'good', text: 'Rescue confirmed: S-03 (+115)' })
  })

  it('hides routine team transitions', () => {
    expect(humanEvent({ t: 1, source: 'team', type: 'TEAM', score_delta: 0, description: 'EXPLORE -> EXPLORE' })).toBeNull()
    expect(humanEvent({ t: 1, source: 'team', type: 'TEAM', score_delta: 0, description: 'LOOK -> EXPLORE' })).toBeNull()
  })

  it('names states without engineering names', () => {
    expect(humanState('INVESTIGATE')).toBe('Approaching a person')
    expect(humanState('SOMETHING_NEW')).toBe('something new')
  })
})

describe('map and time helpers', () => {
  it('decodes occupied and free cells from the compact grid', () => {
    const cells = cellsOf({ rows: ['012', '200'], cell: 1, x0: 0, y0: 0, n: 3, m: 2 })
    expect(cells).toEqual([{ i: 1, j: 0, v: 1 }, { i: 2, j: 0, v: 2 }, { i: 0, j: 1, v: 2 }])
  })

  it('formats mission time as m:ss', () => {
    expect(mmss(75)).toBe('1:15')
    expect(mmss(-4)).toBe('0:00')
  })
})
