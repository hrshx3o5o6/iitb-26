import { useEffect, useMemo, useRef } from 'react'
import type { Check } from '../lib/checks'
import { describe, familyOf, logEvents, stateAt, withStart, type Family } from '../lib/replay'
import type { Replay } from '../lib/types'

const FAMILY_COLOR: Record<Family, string> = {
  start: 'var(--line)', explore: 'var(--mute)', survivor: 'var(--red)', clue: 'var(--blue)',
  return: 'var(--ink)', done: 'var(--ink)', stop: 'var(--red)',
}
const LEGEND: [Family, string][] = [['explore', 'Frontier exploration'], ['survivor', 'Survivor approach and rescue'],
  ['clue', 'Clue search'], ['return', 'Return to base']]

export function Timeline({ replay, t, onSeek }: { replay: Replay; t: number; onSeek: (t: number) => void }) {
  const states = withStart(replay.states)
  const end = replay.end
  const segs = states.map((s, i) => ({ ...s, until: i + 1 < states.length ? states[i + 1].t : end })).filter(s => s.until > s.t)
  return (
    <>
      <div className="tl" role="slider" tabIndex={0} aria-label="State timeline" aria-valuemin={0} aria-valuemax={end}
        aria-valuenow={Math.round(t)}
        onClick={e => { const r = e.currentTarget.getBoundingClientRect(); onSeek(((e.clientX - r.left) / r.width) * end) }}
        onKeyDown={e => { if (e.key === 'ArrowRight') onSeek(t + 5); if (e.key === 'ArrowLeft') onSeek(t - 5) }}>
        <div className="row">
          {segs.map(s => <div key={`${s.t}-${s.to}`} className="seg" title={s.to}
            style={{ width: `${(100 * (s.until - s.t)) / end}%`, background: FAMILY_COLOR[familyOf(s.to)] }} />)}
        </div>
        <div className="cur" style={{ left: `calc(${(100 * Math.min(t, end)) / end}% - 1px)` }} />
      </div>
      <div className="legend">
        {LEGEND.map(([f, label]) => <span key={f}><i style={{ background: FAMILY_COLOR[f] }} />{label}</span>)}
      </div>
    </>
  )
}

export function EventLog({ replay, t, onSeek }: { replay: Replay; t: number; onSeek: (t: number) => void }) {
  const events = useMemo(() => logEvents(replay.events), [replay])
  const cur = events.reduce((acc, e, i) => (e.t <= t ? i : acc), -1)
  const listRef = useRef<HTMLOListElement>(null)
  const itemRefs = useRef<(HTMLLIElement | null)[]>([])
  useEffect(() => {
    const list = listRef.current
    const li = itemRefs.current[cur]
    if (list && li) list.scrollTop = li.offsetTop + li.offsetHeight / 2 - list.clientHeight / 2
  }, [cur])
  return (
    <ol className="log" ref={listRef}>
      {events.map((e, i) => {
        const d = describe(e)
        const body = d.body.length > 160 ? `${d.body.slice(0, 157)}…` : d.body
        return (
          <li key={`${e.t}-${i}`} ref={el => { itemRefs.current[i] = el }} tabIndex={0}
            className={[e.t > t ? 'later' : '', i === cur ? 'cur' : ''].join(' ')}
            onClick={() => onSeek(e.t + 0.05)}
            onKeyDown={ev => { if (ev.key === 'Enter' || ev.key === ' ') { ev.preventDefault(); onSeek(e.t + 0.05) } }}>
            <span className="t">{e.t.toFixed(1)} s</span>
            <div><div className={`k ${d.tone}`}>{d.head}</div><div>{body}</div></div>
          </li>
        )
      })}
    </ol>
  )
}

export function NowLine({ replay, t }: { replay: Replay; t: number }) {
  const s = stateAt(withStart(replay.states), t)
  return <p className="now">Now: <b>{s.to.toLowerCase().replace(/_/g, ' ')}</b>{s.reason ? ` — ${s.reason}` : ''}</p>
}

export function Checks({ checks }: { checks: Check[] }) {
  return (
    <div className="checks">
      {checks.map(c => (
        <div key={c.title} className={`check ${c.ok ? 'ok' : 'no'}`}>
          <span className="m" aria-label={c.ok ? 'pass' : 'fail'}>{c.ok ? '✓' : '✗'}</span>
          <div><p>{c.title}</p><p className="ev">{c.evidence}</p></div>
        </div>
      ))}
    </div>
  )
}
