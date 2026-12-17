// SparkX mission view: the organiser dashboard of the competition kit, fed by the simulator's read-only bridge.
// Two lenses on one mission: what the rover knows (team view) and the organiser's ground truth.
import { Suspense, lazy, useEffect, useMemo, useRef, useState } from 'react'
import { RosBridge, type LinkStatus, validBridgeUrl } from '../lib/live'
import {
  EMPTY, applyTopic, cellsOf, clueWord, humanEvent, humanState, mmss, organiserScene, roverScene,
  type SparkxState, type TruthMsg,
} from '../lib/sparkx'

// three.js is about 1 MB: loaded only when the 3D view is shown.
const Scene3D = lazy(() => import('./Scene3D').then(m => ({ default: m.Scene3D })))

const TOPICS: { topic: string; type: string; throttle: number }[] = [
  { topic: '/sparkx/mission/status', type: 'sparkx/MissionStatus', throttle: 0 },
  { topic: '/sparkx/mission/events', type: 'sparkx/MissionEvent', throttle: 0 },
  { topic: '/sparkx/mission/hints', type: 'sparkx/Hint', throttle: 0 },
  { topic: '/team/behavior_state', type: 'sparkx/BehaviorState', throttle: 200 },
  { topic: '/team/clues', type: 'sparkx/ClueArray', throttle: 500 },
  { topic: '/team/semantic_map', type: 'sparkx/SemanticMap', throttle: 1000 },
  { topic: '/map', type: 'sparkx/CompactGrid', throttle: 1000 },
  { topic: '/camera/color/compressed', type: 'sensor_msgs/CompressedImage', throttle: 500 },
  { topic: '/thermal/compressed', type: 'sensor_msgs/CompressedImage', throttle: 500 },
  { topic: '/organiser/ground_truth', type: 'sparkx/GroundTruth', throttle: 500 },
]

const defaultUrl = () => `ws://${location.hostname && location.protocol !== 'file:' ? location.hostname : 'localhost'}:9091`

type Lens = 'rover' | 'organiser'

// ---------- drawing ----------------------------------------------------------
interface Frame { ctx: CanvasRenderingContext2D; w: number; h: number; X: (x: number) => number; Y: (y: number) => number; k: number }

function frameFor(canvas: HTMLCanvasElement, bounds: { x0: number; x1: number; y0: number; y1: number }): Frame {
  const r = canvas.getBoundingClientRect(), dpr = window.devicePixelRatio || 1
  canvas.width = Math.round(r.width * dpr); canvas.height = Math.round(r.height * dpr)
  const ctx = canvas.getContext('2d')!
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
  const pad = 10
  const k = Math.min((r.width - 2 * pad) / (bounds.x1 - bounds.x0), (r.height - 2 * pad) / (bounds.y1 - bounds.y0))
  const ox = (r.width - (bounds.x1 - bounds.x0) * k) / 2, oy = (r.height - (bounds.y1 - bounds.y0) * k) / 2
  return {
    ctx, w: r.width, h: r.height, k,
    X: x => ox + (x - bounds.x0) * k,
    Y: y => oy + (bounds.y1 - y) * k,
  }
}

const css = (name: string) => getComputedStyle(document.body).getPropertyValue(name).trim()

function drawRover(canvas: HTMLCanvasElement, s: SparkxState) {
  const m = s.map
  const bounds = m
    ? { x0: m.x0, x1: m.x0 + m.n * m.cell, y0: m.y0, y1: m.y0 + m.m * m.cell }
    : { x0: -45, x1: 45, y0: -45, y1: 45 }
  const f = frameFor(canvas, bounds), { ctx } = f
  ctx.fillStyle = css('--panel'); ctx.fillRect(0, 0, f.w, f.h)
  if (m) for (const { i, j, v } of cellsOf(m)) {
    ctx.fillStyle = v === 2 ? css('--ink') : css('--bg')
    const x = m.x0 + i * m.cell, y = m.y0 + (m.m - j) * m.cell
    ctx.fillRect(f.X(x), f.Y(y), m.cell * f.k + 0.5, m.cell * f.k + 0.5)
  }
  for (const o of s.semantic) {
    const x = f.X(o.x), y = f.Y(o.y)
    if (o.kind === 'fire') { ctx.fillStyle = 'rgba(255,90,99,.22)'; ctx.beginPath(); ctx.arc(x, y, 2.5 * f.k, 0, 7); ctx.fill() }
    if (o.kind === 'marker') { ctx.fillStyle = css('--blue'); ctx.beginPath(); ctx.moveTo(x, y - 6); ctx.lineTo(x - 5, y + 4); ctx.lineTo(x + 5, y + 4); ctx.fill() }
    if (o.kind === 'survivor') {
      const done = o.status === 'RESCUED'
      ctx.beginPath(); ctx.arc(x, y, 7, 0, 7)
      done ? (ctx.fillStyle = css('--blue'), ctx.fill()) : (ctx.strokeStyle = css('--red'), ctx.lineWidth = 2, ctx.stroke())
    }
  }
  for (const c of s.clues) if (c.status === 'SEARCHING' && c.search_center && c.search_radius_m) {
    ctx.setLineDash([6, 5]); ctx.strokeStyle = css('--blue'); ctx.lineWidth = 2
    ctx.beginPath(); ctx.arc(f.X(c.search_center.x), f.Y(c.search_center.y), c.search_radius_m * f.k, 0, 7); ctx.stroke(); ctx.setLineDash([])
  }
  drawBaseAndRover(f, s.rover, s.heading, css('--blue'))
}

function drawOrganiser(canvas: HTMLCanvasElement, s: SparkxState, t: TruthMsg) {
  const f = frameFor(canvas, { x0: -45, x1: 45, y0: -45, y1: 45 }), { ctx } = f
  ctx.fillStyle = css('--panel'); ctx.fillRect(0, 0, f.w, f.h)
  for (const [x0, y0, x1, y1] of t.rects) {
    ctx.fillStyle = css('--ink')
    ctx.fillRect(f.X(x0), f.Y(y1), (x1 - x0) * f.k, (y1 - y0) * f.k)
  }
  ctx.strokeStyle = css('--mute'); ctx.lineWidth = 1.5; ctx.beginPath()
  t.track.forEach(([, x, y], k) => (k ? ctx.lineTo(f.X(x), f.Y(y)) : ctx.moveTo(f.X(x), f.Y(y))))
  ctx.stroke()
  for (const z of t.fires) { ctx.fillStyle = 'rgba(255,90,99,.22)'; ctx.beginPath(); ctx.arc(f.X(z.x), f.Y(z.y), z.radius * f.k, 0, 7); ctx.fill() }
  for (const h of t.heat_sources) { ctx.fillStyle = '#d89b2b'; ctx.fillRect(f.X(h.x) - 4, f.Y(h.y) - 4, 8, 8) }
  for (const p of t.mannequins) { ctx.strokeStyle = css('--mute'); ctx.lineWidth = 2; const x = f.X(p.x), y = f.Y(p.y); ctx.beginPath(); ctx.moveTo(x - 5, y - 5); ctx.lineTo(x + 5, y + 5); ctx.moveTo(x + 5, y - 5); ctx.lineTo(x - 5, y + 5); ctx.stroke() }
  for (const m of t.markers) { ctx.fillStyle = css('--blue'); ctx.beginPath(); ctx.moveTo(f.X(m.x), f.Y(m.y) - 5); ctx.lineTo(f.X(m.x) - 4, f.Y(m.y) + 3); ctx.lineTo(f.X(m.x) + 4, f.Y(m.y) + 3); ctx.fill() }
  for (const p of t.survivors) {
    ctx.beginPath(); ctx.arc(f.X(p.x), f.Y(p.y), 7, 0, 7)
    if (p.rescued) { ctx.fillStyle = css('--blue'); ctx.fill() } else { ctx.strokeStyle = css('--red'); ctx.lineWidth = 2; ctx.stroke() }
  }
  const last = t.track[t.track.length - 1]
  // team's own estimate, to show drift against the truth
  if (s.rover) { ctx.setLineDash([3, 4]); ctx.strokeStyle = css('--mute'); ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(f.X(s.rover.x), f.Y(s.rover.y), 9, 0, 7); ctx.stroke(); ctx.setLineDash([]) }
  if (last) drawBaseAndRover(f, { x: last[1], y: last[2] }, last[3], css('--blue'))
}

function drawBaseAndRover(f: Frame, pos: { x: number; y: number } | null, heading: number, colour: string) {
  const { ctx } = f
  ctx.strokeStyle = css('--ink'); ctx.lineWidth = 1.5; ctx.setLineDash([3, 4])
  ctx.beginPath(); ctx.arc(f.X(0), f.Y(0), 3 * f.k, 0, 7); ctx.stroke(); ctx.setLineDash([])
  if (!pos) return
  const x = f.X(pos.x), y = f.Y(pos.y)
  ctx.fillStyle = colour; ctx.beginPath(); ctx.arc(x, y, 7, 0, 7); ctx.fill()
  ctx.strokeStyle = colour; ctx.lineWidth = 3; ctx.beginPath(); ctx.moveTo(x, y)
  ctx.lineTo(x + 16 * Math.cos(heading), y - 16 * Math.sin(heading)); ctx.stroke()
}

// ---------- component --------------------------------------------------------
export function SparkxView() {
  const [url, setUrl] = useState(defaultUrl)
  const [link, setLink] = useState<LinkStatus>('idle')
  const [detail, setDetail] = useState('')
  const [s, setS] = useState<SparkxState>(EMPTY)
  const [lens, setLens] = useState<Lens>('rover')
  const [dim, setDim] = useState<'3d' | '2d'>('3d')
  const bridge = useRef<RosBridge | null>(null)
  const canvas = useRef<HTMLCanvasElement>(null)

  const connect = () => {
    bridge.current?.close()
    setS(EMPTY)
    if (!validBridgeUrl(url)) { setDetail('Use a ws:// or wss:// address'); return }
    const b = new RosBridge(url, (st, d) => { setLink(st); setDetail(d ?? '') })
    for (const t of TOPICS) b.subscribe(t.topic, t.type, t.throttle, msg => setS(prev => applyTopic(prev, t.topic, msg)))
    b.connect()
    bridge.current = b
  }
  useEffect(() => () => bridge.current?.close(), [])

  const paint = () => {
    const c = canvas.current
    if (!c || dim === '3d') return
    if (lens === 'organiser' && s.truth) drawOrganiser(c, s, s.truth)
    else drawRover(c, s)
  }
  useEffect(paint, [s, lens, dim])
  useEffect(() => { window.addEventListener('resize', paint); return () => window.removeEventListener('resize', paint) })

  const feed = useMemo(() => s.events.flatMap(e => { const h = humanEvent(e); return h ? [{ e, h }] : [] }).slice(0, 80), [s.events])
  const st = s.status
  const timeLeft = st?.time_left_s ?? 0, limit = st?.time_limit_s ?? 1
  const elapsed = limit - timeLeft
  const done = s.done

  return (
    <section className="sx">
      <header className="sx-head">
        <img className="sx-brand" src="./brand/header_strip_on_dark.png" alt="SparkX partners: IIIT Allahabad, STEMLearn.AI, Airoot, IIT Bombay Techfest" />
        <div className="sx-title">
          <h2>Disaster Response Challenge</h2>
          <p className="sub">Live mission from the simulator. Read-only bridge.</p>
        </div>
        <div className="sx-link">
          <label htmlFor="sxurl" className="sr">Bridge address</label>
          <input id="sxurl" value={url} onChange={e => setUrl(e.target.value)} spellCheck={false} />
          <button type="button" onClick={connect}>{link === 'open' ? 'Reconnect' : 'Connect'}</button>
          <span className={`sx-pill ${link}`}>{link === 'open' ? 'Connected' : link === 'connecting' ? 'Connecting…' : link === 'closed' ? 'Disconnected' : 'Not connected'}</span>
        </div>
        {detail && <p className="err sx-detail" role="status">{detail}</p>}
      </header>

      <div className="sx-stats">
        <div className="sx-stat"><span>State</span><b>{st ? humanState(s.state || st.state) : '—'}</b></div>
        <div className="sx-stat"><span>Time</span><b>{st ? `${mmss(elapsed)} / ${mmss(limit)}` : '—'}</b>
          <div className="sx-bar"><i style={{ width: `${Math.min(100, (100 * elapsed) / limit)}%` }} /></div></div>
        <div className="sx-stat"><span>Rescued</span><b>{st?.rescued ?? 0}</b></div>
        <div className="sx-stat"><span>Score</span><b>{Math.round(st?.score ?? 0)}</b></div>
      </div>

      <div className="sx-body">
        <div className="sx-main">
          <div className="sx-tabs" role="group" aria-label="Map view">
            <button type="button" aria-pressed={lens === 'rover'} className={lens === 'rover' ? 'on' : ''} onClick={() => setLens('rover')}>What the rover knows</button>
            <button type="button" aria-pressed={lens === 'organiser'} className={lens === 'organiser' ? 'on' : ''} onClick={() => setLens('organiser')} disabled={!s.truth}>Organiser view (ground truth)</button>
          </div>
          <div className="sx-dim" role="group" aria-label="Dimension">
            <button type="button" aria-pressed={dim === '3d'} className={dim === '3d' ? 'on' : ''} onClick={() => setDim('3d')}>3D</button>
            <button type="button" aria-pressed={dim === '2d'} className={dim === '2d' ? 'on' : ''} onClick={() => setDim('2d')}>2D</button>
          </div>
          {dim === '3d'
            ? <Suspense fallback={<p className="band">Loading 3D view…</p>}>
                <Scene3D
                  scene={lens === 'organiser' && s.truth ? organiserScene(s, s.truth) : roverScene(s)}
                  fitKey={`${lens}-${s.truth ? 'truth' : 'team'}`}
                  height={Math.min(Math.round(window.innerHeight * 0.64), 640)} />
              </Suspense>
            : <canvas ref={canvas} className="sx-map" role="img" aria-label={lens === 'organiser' ? 'Ground truth map with the rover track' : 'The rover’s own map'} />}
          <div className="legend">
            <span><i className="k-blue" /> rescued / rover</span>
            <span><i className="k-red" /> located, not yet rescued</span>
            <span><i className="k-blue" /> marker (triangle)</span>
            <span><i className="k-cyan" /> clue search area</span>
            <span><i className="k-ink" /> wall</span>
          </div>
          {done && (
            <div className="sx-result" role="status">
              <b>{done.finish.includes('in base') ? 'Mission complete' : 'Mission ended'}</b>
              <span> · score {done.score} · rescued {done.rescued} · rejected {done.rejected} · map {Math.round(done.map_score)} · record {Math.round(done.record_score)}</span>
              <div className="sub">Saved to {done.artefacts}</div>
            </div>
          )}
        </div>

        <aside className="sx-side">
          <div className="sx-card">
            <h3>Cameras</h3>
            <div className="sx-cams">
              <figure>{s.rgb ? <img alt="colour camera" src={`data:image/jpeg;base64,${s.rgb}`} /> : <div className="empty">waiting…</div>}<figcaption>Colour</figcaption></figure>
              <figure>{s.thermal ? <img alt="thermal camera" src={`data:image/jpeg;base64,${s.thermal}`} /> : <div className="empty">waiting…</div>}<figcaption>Thermal, 290–330 K</figcaption></figure>
            </div>
          </div>

          <div className="sx-card">
            <h3>Clues</h3>
            {s.hints.length === 0 && <p className="sub">No clues released yet.</p>}
            <ul className="sx-list">
              {s.hints.map(h => {
                const c = s.clues.find(x => x.hint_id === h.hint_id)
                return <li key={h.hint_id}><span>{h.text}</span><span className="chip">{clueWord[c?.status ?? 'PENDING'] ?? c?.status}</span></li>
              })}
            </ul>
          </div>

          <div className="sx-card log">
            <h3>Event log</h3>
            {feed.length === 0 && <p className="sub">Events appear here as the mission runs.</p>}
            <ol>
              {feed.map(({ e, h }, k) => (
                <li key={k} className={h.tone}><span className="t">{mmss(e.t)}</span><span>{h.text}</span></li>
              ))}
            </ol>
          </div>

          <div className="sx-card">
            <h3>Scoring (RULES §3)</h3>
            <table className="sx-rules"><tbody>
              <tr><td>Confirmed rescue</td><td>+100 (+20 accuracy)</td></tr>
              <tr><td>Clue-led rescue</td><td>+50</td></tr>
              <tr><td>Back in base with a rescue</td><td>+100</td></tr>
              <tr><td>Rejected report</td><td>−25, then −50</td></tr>
              <tr><td>Touch a person or mannequin</td><td>−50</td></tr>
              <tr><td>Collision</td><td>−10 per 10 s, max −50</td></tr>
              <tr><td>Idle for 60 s</td><td>−10</td></tr>
              <tr><td>In a fire zone</td><td>−2 per s</td></tr>
            </tbody></table>
            <p className="sub small">Stack: simulated, not the locked competition stack. Scores are approximations where marked in the bridge notes.</p>
          </div>
        </aside>
      </div>
    </section>
  )
}
