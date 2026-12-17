import { Suspense, lazy, useEffect, useMemo, useState } from 'react'
import { MapView } from './components/MapView'
import { Checks, EventLog, NowLine, Timeline } from './components/Panels'
import { usePlayback, useReplayGrid } from './hooks'
import { computeChecks } from './lib/checks'
import { dist } from './lib/replay'
import { sceneFromReplay } from './lib/scene'
import type { Replay, RunIndexEntry } from './lib/types'

const SPEEDS = [5, 10, 25]
// three.js is about 1 MB: load it only when the 3D view or the Live tab is opened.
const Scene3D = lazy(() => import('./components/Scene3D').then(m => ({ default: m.Scene3D })))
const LiveView = lazy(() => import('./components/LiveView').then(m => ({ default: m.LiveView })))
const SparkxView = lazy(() => import('./components/SparkxView').then(m => ({ default: m.SparkxView })))
const loading3d = <p className="band">Loading 3D view…</p>
type Tab = 'replay' | 'live' | 'sparkx'
type MapMode = '2d' | '3d'

function isReplay(v: unknown): v is Replay {
  const r = v as Replay
  return !!r && typeof r.mission === 'string' && !!r.map?.png && Array.isArray(r.events) && Array.isArray(r.poses) && !!r.summary
}

async function fetchJson<T>(url: string): Promise<T> {
  const res = await fetch(url)
  if (!res.ok) throw new Error(`${url}: HTTP ${res.status}`)
  return res.json() as Promise<T>
}

export function App() {
  const [index, setIndex] = useState<RunIndexEntry[]>([])
  const [runId, setRunId] = useState('')
  const [replay, setReplay] = useState<Replay | null>(null)
  const [error, setError] = useState('')
  const [speed, setSpeed] = useState(10)
  const [showTruth, setShowTruth] = useState(true)
  const [tab, setTab] = useState<Tab>(() => (location.hash === '#live' ? 'live' : location.hash === '#sparkx' ? 'sparkx' : 'replay'))
  const [mapMode, setMapMode] = useState<MapMode>('2d')

  useEffect(() => {
    fetchJson<RunIndexEntry[]>('./runs/index.json').then(list => {
      setIndex(list)
      const fromHash = location.hash.slice(1)
      const done = list.filter(r => r.final_state === 'MISSION_COMPLETE')
      setRunId(list.some(r => r.id === fromHash) ? fromHash : (done.at(-1) ?? list.at(-1))?.id ?? '')
    }).catch(e => setError(`Could not load the run list (${String(e)}). Open a replay file instead.`))
  }, [])

  useEffect(() => {
    if (!runId || !index.some(r => r.id === runId)) return
    let alive = true
    fetchJson<unknown>(`./runs/${runId}.json`).then(d => {
      if (!alive) return
      if (isReplay(d)) { setReplay(d); setError('') } else setError(`${runId}.json is not a mission replay`)
    }).catch(e => alive && setError(String(e)))
    return () => { alive = false }
  }, [runId, index])

  useEffect(() => {
    const want = tab === 'live' ? 'live' : tab === 'sparkx' ? 'sparkx' : runId
    if (want && location.hash.slice(1) !== want) history.replaceState(null, '', `#${want}`)
  }, [tab, runId])

  useEffect(() => {
    const onHash = () => {
      const h = location.hash.slice(1)
      if (h === 'live') setTab('live')
      else if (h === 'sparkx') setTab('sparkx')
      else if (index.some(r => r.id === h)) { setTab('replay'); setRunId(h) }
      else if (/^[A-Za-z0-9_-]+$/.test(h))  // a run exported after this page loaded
        fetchJson<RunIndexEntry[]>('./runs/index.json').then(list => {
          if (list.some(r => r.id === h)) { setIndex(list); setTab('replay'); setRunId(h) }
        }).catch(() => undefined)
    }
    addEventListener('hashchange', onHash)
    return () => removeEventListener('hashchange', onHash)
  }, [index])

  const openFile = async (file: File | undefined) => {
    if (!file) return
    try {
      const d: unknown = JSON.parse(await file.text())
      if (!isReplay(d)) throw new Error('not a mission replay (export one with scripts/export_replay.py)')
      setReplay(d); setRunId(''); setError('')
    } catch (e) { setError(`${file.name}: ${e instanceof Error ? e.message : String(e)}`) }
  }

  return (
    <>
      <header className="band top">
        <nav className="tabs" aria-label="View">
          <button type="button" aria-pressed={tab === 'replay'} className={tab === 'replay' ? 'on' : ''} onClick={() => setTab('replay')}>Replay a run</button>
          <button type="button" aria-pressed={tab === 'live'} className={tab === 'live' ? 'on' : ''} onClick={() => setTab('live')}>Live</button>
          <button type="button" aria-pressed={tab === 'sparkx'} className={tab === 'sparkx' ? 'on' : ''} onClick={() => setTab('sparkx')}>SparkX mission</button>
        </nav>
        {tab === 'replay' && <div className="pick">
          <label htmlFor="run">Run</label>
          <select id="run" value={runId} onChange={e => setRunId(e.target.value)}>
            {!runId && <option value="">{replay ? `${replay.mission} (opened file)` : 'Choose a run'}</option>}
            {index.map(r => (
              <option key={r.id} value={r.id}>
                {r.folder !== r.id ? `${r.folder} (${r.id})` : r.id} — {r.rescues} rescue{r.rescues === 1 ? '' : 's'}, {Math.round(r.elapsed)} s, {r.final_state.toLowerCase().replace(/_/g, ' ')}
              </option>
            ))}
          </select>
          <label className="file">Open replay.json
            <input type="file" accept="application/json,.json" onChange={e => openFile(e.target.files?.[0])} />
          </label>
        </div>}
        {tab === 'replay' && error && <p className="err" role="alert">{error}</p>}
      </header>
      {tab === 'sparkx' ? <Suspense fallback={loading3d}><SparkxView /></Suspense>
        : tab === 'live' ? <Suspense fallback={loading3d}><LiveView /></Suspense>
        : replay ? <Report key={replay.mission + replay.end} replay={replay} speed={speed} setSpeed={setSpeed}
          showTruth={showTruth} setShowTruth={setShowTruth} mapMode={mapMode} setMapMode={setMapMode} />
        : !error && <p className="band">Loading mission replay…</p>}
    </>
  )
}

function Report({ replay, speed, setSpeed, showTruth, setShowTruth, mapMode, setMapMode }: {
  replay: Replay; speed: number; setSpeed: (v: number) => void; showTruth: boolean; setShowTruth: (v: boolean) => void
  mapMode: MapMode; setMapMode: (m: MapMode) => void
}) {
  const { t, playing, seek, toggle } = usePlayback(replay.end, speed)
  const grid = useReplayGrid(replay.map)
  const scene3d = useMemo(() => (mapMode === '3d' ? sceneFromReplay(replay, grid, t, showTruth) : null), [mapMode, replay, grid, t, showTruth])
  const checks = useMemo(() => computeChecks(replay), [replay])
  const s = replay.summary
  const rescued = s.confirmed_rescues ?? []
  const people = replay.truth.filter(o => o.kind === 'PERSON')
  const errs = replay.survivors.filter(v => v.status === 'RESCUED' && people.length)
    .map(v => Math.min(...people.map(p => dist(v, p))))
  const failed = checks.filter(c => !c.ok).length
  const finding = `${rescued.length} survivor${rescued.length === 1 ? '' : 's'} rescued in ${Math.round(s.elapsed_sec)} s`
    + (s.returned_to_base ? ', then back at base' : `; ended in ${s.final_state.toLowerCase().replace(/_/g, ' ')}`)
  const kpis: [string, string, boolean?][] = [
    [String(rescued.length), 'rescues confirmed', rescued.length > 0],
    [`${Math.round(s.elapsed_sec)} s`, 'mission time'],
    [s.final_distance_to_base_m != null ? `${s.final_distance_to_base_m.toFixed(2)} m` : '—', 'from base at the end', s.returned_to_base],
    [`${s.navigation.succeeded}/${s.navigation.succeeded + s.navigation.failed}`, 'navigation goals reached'],
    [`${checks.length - failed}/${checks.length}`, 'checks passed', failed === 0],
  ]
  if (errs.length) kpis.splice(4, 0, [`${Math.max(...errs).toFixed(2)} m`, 'worst rescued-survivor error vs truth'])

  return (
    <>
      <section className="band">
        <h1>{finding}</h1>
        <p className="sub">
          Run {replay.mission}. Unknown map at start; {replay.landmarks.length} landmark{replay.landmarks.length === 1 ? '' : 's'} remembered,
          {' '}{replay.survivors.length} survivor record{replay.survivors.length === 1 ? '' : 's'}
          {replay.clues.map(c => `, clue ${c.id} ${c.status.toLowerCase()}`).join('')}.
        </p>
        <div className="kpis">
          {kpis.map(([v, l, hit]) => <div key={l} className={`kpi${hit ? ' hit' : ''}`}><b>{v}</b><span>{l}</span></div>)}
        </div>
      </section>
      <main className="band plate">
        <figure>
          <div className="seg2" role="group" aria-label="Map view">
            {(['2d', '3d'] as const).map(m => (
              <button key={m} type="button" aria-pressed={mapMode === m} className={mapMode === m ? 'on' : ''} onClick={() => setMapMode(m)}>
                {m === '2d' ? '2D map' : '3D'}
              </button>
            ))}
          </div>
          {scene3d ? <Suspense fallback={loading3d}><Scene3D scene={scene3d} fitKey={replay.mission} height={540} /></Suspense> : <MapView replay={replay} t={t} showTruth={showTruth} />}
          <div className="ctl">
            <button type="button" onClick={toggle} className={playing ? 'on' : ''}>{playing ? 'Pause' : 'Play'}</button>
            <input type="range" id="time" aria-label="Mission time" min={0} max={replay.end} step={0.1} value={t}
              onChange={e => seek(Number(e.target.value))} />
            <span className="clock">{t.toFixed(1)} s</span>
            <select id="speed" aria-label="Playback speed" value={speed} onChange={e => setSpeed(Number(e.target.value))}>
              {SPEEDS.map(v => <option key={v} value={v}>{v}×</option>)}
            </select>
            <button type="button" aria-pressed={showTruth} className={showTruth ? 'on' : ''} onClick={() => setShowTruth(!showTruth)}>True positions</button>
          </div>
          <NowLine replay={replay} t={t} />
          <figcaption>
            The occupancy map the robot built with SLAM (dark = obstacle, light = free, grey = never seen); one grid square is 1 m.
            Path, detections and regions appear at the time they happened; crosses are navigation goals. Hollow dashed markers are the
            true object positions from the world file, shown only for comparison: the robot never reads them.
          </figcaption>
        </figure>
        <aside>
          <h2>What the robot decided</h2>
          <Timeline replay={replay} t={t} onSeek={seek} />
          <EventLog replay={replay} t={t} onSeek={seek} />
        </aside>
      </main>
      <section className="band">
        <h2>Checks from this run's records</h2>
        <Checks checks={checks} />
        <p className="fine">
          Computed from semantic_memory.json and mission_summary.json written by the mission (exported with scripts/export_replay.py).
          Rescue confirmation is the local simulation adapter (ids LOCAL-SIM-CONF-*), a labelled stand-in for the organizer's interface.
        </p>
      </section>
    </>
  )
}
