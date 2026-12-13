import { useEffect, useState } from 'react'
import { cssVar, useThemeTick, useWidth } from '../hooks'
import { clueEnd, robotAt, survivorStatusAt, toPixel } from '../lib/replay'
import type { Replay } from '../lib/types'

const human = (s: string) => s.toLowerCase().replace(/_/g, ' ')

/** Recolour the trinary occupancy PNG (0 occupied, 254 free, 205 unknown) into the theme's colours. */
function useMapImage(map: Replay['map'], tick: number): string {
  const [href, setHref] = useState('')
  useEffect(() => {
    let alive = true
    const img = new Image()
    img.onload = () => {
      if (!alive) return
      const c = document.createElement('canvas')
      c.width = map.w
      c.height = map.h
      const ctx = c.getContext('2d')
      if (!ctx) return
      ctx.drawImage(img, 0, 0)
      const im = ctx.getImageData(0, 0, map.w, map.h)
      const probe = document.createElement('i')
      document.body.appendChild(probe)
      const rgb = (v: string) => { probe.style.color = v; return (getComputedStyle(probe).color.match(/\d+/g) ?? ['0', '0', '0']).map(Number) }
      const occ = rgb(cssVar('--ink')), free = rgb(cssVar('--bg')), unk = rgb(cssVar('--panel'))
      probe.remove()
      const d = im.data
      for (let i = 0; i < d.length; i += 4) {
        const col = d[i] < 100 ? occ : d[i] > 230 ? free : unk
        d[i] = col[0]; d[i + 1] = col[1]; d[i + 2] = col[2]; d[i + 3] = 255
      }
      ctx.putImageData(im, 0, 0)
      setHref(c.toDataURL())
    }
    img.src = `data:image/png;base64,${map.png}`
    return () => { alive = false }
  }, [map, tick])
  return href
}

export function MapView({ replay, t, showTruth }: { replay: Replay; t: number; showTruth: boolean }) {
  const tick = useThemeTick()
  const href = useMapImage(replay.map, tick)
  const [ref, width] = useWidth<SVGSVGElement>()
  const M = replay.map
  const k = M.w / Math.max(1, width)
  const fs = 13 * k
  const sw = 1.6 * k
  const P = (x: number, y: number) => toPixel(M, x, y)
  const perM = 1 / M.res
  const robot = robotAt(replay.poses, t)
  const path = replay.poses.filter(p => p.t <= t)
  if (robot && t > 0) path.push(robot)

  const label = (x: number, y: number, text: string, color: string, below = false) => (
    <text x={x + 8 * k} y={below ? y + 1.5 * fs : y - 0.5 * fs} fontSize={fs} fill={color}
      fontWeight={600} paintOrder="stroke" stroke="var(--bg)" strokeWidth={3 * k}>{text}</text>
  )

  const gridX: number[] = []
  for (let gx = Math.ceil(M.ox); gx < M.ox + M.w * M.res; gx++) gridX.push(P(gx, 0)[0])
  const gridY: number[] = []
  for (let gy = Math.ceil(M.oy); gy < M.oy + M.h * M.res; gy++) gridY.push(P(0, gy)[1])
  const [bx, by] = P(0, 0)

  return (
    <svg ref={ref} className="map" viewBox={`0 0 ${M.w} ${M.h}`} role="img"
      aria-label={`Map of run ${replay.mission} at ${t.toFixed(1)} s`}>
      {href && <image href={href} x={0} y={0} width={M.w} height={M.h} style={{ imageRendering: 'pixelated' }} />}
      {gridX.map(x => <line key={`gx${x}`} x1={x} x2={x} y1={0} y2={M.h} stroke="var(--mute)" strokeWidth={0.5 * k} opacity={0.35} />)}
      {gridY.map(y => <line key={`gy${y}`} x1={0} x2={M.w} y1={y} y2={y} stroke="var(--mute)" strokeWidth={0.5 * k} opacity={0.35} />)}

      <rect x={bx - 6 * k} y={by - 6 * k} width={12 * k} height={12 * k} fill="none" stroke="var(--ink)" strokeWidth={sw} />
      {label(bx, by, 'base', 'var(--ink)', true)}

      {replay.clues.filter(c => c.x != null && c.y != null && c.resolved_at != null && t >= c.resolved_at).map(c => {
        const [cx, cy] = P(c.x!, c.y!)
        const end = clueEnd(replay.events, c)
        const live = t < end
        return (
          <g key={c.id}>
            <circle cx={cx} cy={cy} r={c.radius * perM} fill="var(--blue)" fillOpacity={live ? 0.12 : 0.05} stroke="var(--blue)" strokeWidth={sw} />
            {replay.focus.filter(fo => t >= fo.t && live).map(fo => (
              <circle key={fo.t} cx={cx} cy={cy} r={fo.r * perM} fill="none" stroke="var(--blue)" strokeWidth={sw} strokeDasharray={`${6 * k} ${4 * k}`} />
            ))}
            {label(cx + c.radius * perM * 0.72, cy - c.radius * perM * 0.72,
              `clue ${c.id}: ${human(c.relation)} ${human(c.landmark_type)}, ${c.radius.toFixed(1)} m`, 'var(--blue)')}
          </g>
        )
      })}

      {path.length > 1 && <polyline points={path.map(p => P(p.x, p.y).join(',')).join(' ')} fill="none" stroke="var(--red)"
        strokeWidth={2.2 * k} strokeLinejoin="round" strokeLinecap="round" opacity={0.85} />}

      {replay.goals.filter(g => g.t <= t && g.purpose !== 'RETURN').map((g, i) => {
        const [x, y] = P(g.x, g.y)
        const s = 4 * k
        return <path key={`g${i}`} d={`M${x - s} ${y - s}L${x + s} ${y + s}M${x - s} ${y + s}L${x + s} ${y - s}`}
          stroke={g.ok ? 'var(--mute)' : 'var(--red)'} strokeWidth={sw} />
      })}

      {showTruth && replay.truth.map(o => {
        const [x, y] = P(o.x, o.y)
        return (
          <g key={o.name}>
            <circle cx={x} cy={y} r={7 * k} fill="none" stroke="var(--mute)" strokeWidth={sw} strokeDasharray={`${3 * k} ${3 * k}`} />
            <text x={x > M.w * 0.7 ? x - 9 * k : x + 9 * k} y={y + 1.5 * fs} textAnchor={x > M.w * 0.7 ? 'end' : 'start'}
              fontSize={fs * 0.85} fill="var(--mute)" paintOrder="stroke" stroke="var(--bg)" strokeWidth={2.5 * k}>true {o.name}</text>
          </g>
        )
      })}

      {replay.landmarks.filter(l => l.first <= t).map(l => {
        const [x, y] = P(l.x, l.y)
        return (
          <g key={l.id}>
            <rect x={x - 6 * k} y={y - 6 * k} width={12 * k} height={12 * k} fill="var(--red)" />
            {label(x, y, `${l.id} ${human(l.type)}`, 'var(--red)')}
          </g>
        )
      })}

      {replay.survivors.filter(s => s.first <= t).map(s => {
        const [x, y] = P(s.x, s.y)
        const st = survivorStatusAt(replay.events, s, t)
        const done = st === 'RESCUED'
        return (
          <g key={s.id}>
            <circle cx={x} cy={y} r={7 * k} fill={done ? 'var(--blue)' : 'var(--bg)'} stroke={done ? 'var(--blue)' : 'var(--red)'} strokeWidth={2.2 * k} />
            {label(x, y, `${s.id} ${human(st)}`, done ? 'var(--blue)' : 'var(--red)')}
          </g>
        )
      })}

      {robot && (() => {
        const [x, y] = P(robot.x, robot.y)
        const a = -robot.yaw
        const s = 9 * k
        const pt = (ang: number, r: number) => `${x + r * Math.cos(ang)} ${y + r * Math.sin(ang)}`
        return <path d={`M${pt(a, s)}L${pt(a + 2.4, s * 0.6)}L${pt(a - 2.4, s * 0.6)}Z`} fill="var(--ink)" stroke="var(--bg)" strokeWidth={k} />
      })()}
    </svg>
  )
}
