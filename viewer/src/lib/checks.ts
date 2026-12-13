import { dist } from './replay'
import type { Replay } from './types'

export interface Check { title: string; ok: boolean; evidence: string }

/** Clue and rescue are stamped by different nodes (mission vs memory); their clocks differ by milliseconds. */
export const CROSS_NODE_TOLERANCE_S = 0.05
/** A rescued record within this distance of a real survivor counts as that survivor. */
export const MATCH_RADIUS_M = 1.0

const f = (v: number, n = 2) => v.toFixed(n)

function rescuedAt(r: Replay, id: string): number | null {
  const times = r.events
    .filter(e => e.id === id && (e.type === 'RESCUE_CONFIRMED' || (e.type === 'SURVIVOR_STATUS' && /->\s*RESCUED/.test(e.detail))))
    .map(e => e.t)
  return times.length ? Math.min(...times) : null
}

export function computeChecks(r: Replay): Check[] {
  const s = r.summary
  const rescued = r.survivors.filter(v => v.status === 'RESCUED')
  const confirmations = r.events.filter(e => e.type === 'RESCUE_CONFIRMED').map(e => {
    let reason = ''
    try { reason = (JSON.parse(e.detail) as { reason: string }).reason } catch { reason = e.detail }
    const m = reason.match(/\(([\d.]+) m\)/)
    return { id: e.id, within: /within assistance radius/.test(reason), d: m ? Number(m[1]) : null }
  })
  const checks: Check[] = [
    {
      title: 'Every rescue has a confirmation id',
      ok: rescued.length > 0 && rescued.every(v => !!v.conf_id),
      evidence: rescued.map(v => `${v.id}: ${v.conf_id ?? 'none'}`).join('; ') || 'no rescues',
    },
    {
      title: 'Confirmed only from within the assistance radius',
      ok: confirmations.length > 0 && confirmations.every(c => c.within),
      evidence: confirmations.map(c => `${c.id} at ${c.d != null ? f(c.d) + ' m' : '?'}`).join('; ') || 'no confirmations',
    },
  ]

  const clueRows = r.clues.map(c => {
    const rec = r.events.find(e => e.type === 'CLUE_RECEIVED' && e.id === c.id)
    const src = rec?.detail.match(/from (\S+)/)?.[1]
    const at = src ? rescuedAt(r, src) : null
    return { c, rec, src, at, ok: !!rec && at != null && rec.t >= at - CROSS_NODE_TOLERANCE_S }
  })
  checks.push({
    title: 'Clue released only after its survivor was rescued',
    ok: clueRows.length > 0 && clueRows.every(x => x.ok),
    evidence: clueRows.map(x => x.rec
      ? `${x.c.id} at ${f(x.rec.t, 3)} s; ${x.src} rescued at ${x.at != null ? f(x.at, 3) + ' s' : 'never'}`
      : `${x.c.id}: no release record`).join('; ')
      + (clueRows.length ? ` (stamps from different nodes, ${CROSS_NODE_TOLERANCE_S * 1000} ms tolerance)` : 'no clues'),
  })
  checks.push({
    title: 'Clue resolved from a landmark already in memory',
    ok: r.clues.length > 0 && r.clues.every(c => c.predates === true),
    evidence: r.clues.map(c => `${c.id} → ${c.landmark ?? 'none'}, seen before the clue: ${c.predates ? 'yes' : 'no'}`).join('; ') || 'no clues',
  })
  checks.push({
    title: 'Remembered landmark revisited',
    ok: !!s.revisit_requirement_satisfied,
    evidence: Object.entries(s.revisit_evidence ?? {}).map(([k, v]) => `${k}: revisit reached ${v.revisit_reached ? 'yes' : 'no'}`).join('; ') || 'no revisit',
  })
  checks.push({
    title: 'Returned to base',
    ok: !!s.returned_to_base,
    evidence: `final state ${s.final_state}, ${s.final_distance_to_base_m != null ? f(s.final_distance_to_base_m) + ' m' : 'unknown distance'} from base`,
  })

  const people = r.truth.filter(o => o.kind === 'PERSON')
  if (people.length) {
    const hits = people.map(p => rescued.filter(v => dist(v, p) <= MATCH_RADIUS_M))
    const stray = rescued.filter(v => people.every(p => dist(v, p) > MATCH_RADIUS_M))
    const parts = people.map((p, i) => hits[i].length === 0 ? `${p.name}: not rescued`
      : hits[i].length > 1 ? `${p.name}: rescued ${hits[i].length} times (${hits[i].map(v => v.id).join(', ')})`
      : `${p.name}: ${hits[i][0].id}, ${f(dist(hits[i][0], p))} m off`)
    parts.push(...stray.map(v => `${v.id}: ${f(Math.min(...people.map(p => dist(v, p))))} m from any real survivor`))
    checks.push({
      title: 'Each real survivor rescued exactly once (true positions, report only)',
      ok: hits.every(h => h.length === 1) && stray.length === 0,
      evidence: parts.join('; '),
    })
  }
  return checks
}
