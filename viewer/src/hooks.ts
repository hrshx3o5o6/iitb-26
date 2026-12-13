import { useEffect, useRef, useState } from 'react'
import { gridFromGray, type Grid } from './lib/scene'

/** Changes whenever the viewer's light/dark theme changes, so canvas/SVG colours can be re-resolved. */
export function useThemeTick(): number {
  const [tick, setTick] = useState(0)
  useEffect(() => {
    const bump = () => setTick(t => t + 1)
    const obs = new MutationObserver(bump)
    obs.observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] })
    const mq = matchMedia('(prefers-color-scheme: dark)')
    mq.addEventListener('change', bump)
    return () => { obs.disconnect(); mq.removeEventListener('change', bump) }
  }, [])
  return tick
}

/** Rendered width of an element, tracked with a ResizeObserver. */
export function useWidth<T extends Element>(): [React.RefObject<T | null>, number] {
  const ref = useRef<T>(null)
  const [w, setW] = useState(0)
  useEffect(() => {
    const el = ref.current
    if (!el) return
    const ro = new ResizeObserver(([e]) => setW(e.contentRect.width))
    ro.observe(el)
    return () => ro.disconnect()
  }, [])
  return [ref, w]
}

/** Mission-time playback: advances t at `speed` × real time until `end`. */
export function usePlayback(end: number, speed: number) {
  const [t, setT] = useState(end)
  const [playing, setPlaying] = useState(false)
  useEffect(() => { setT(end); setPlaying(false) }, [end])
  useEffect(() => {
    if (!playing) return
    let last = 0
    let raf = 0
    const frame = (ts: number) => {
      setT(prev => {
        const next = last ? prev + ((ts - last) / 1000) * speed : prev
        if (next >= end) { setPlaying(false); return end }
        return next
      })
      last = ts
      raf = requestAnimationFrame(frame)
    }
    raf = requestAnimationFrame(frame)
    return () => cancelAnimationFrame(raf)
  }, [playing, speed, end])
  const seek = (v: number) => { setPlaying(false); setT(Math.max(0, Math.min(end, v))) }
  const toggle = () => { if (playing) setPlaying(false); else { if (t >= end) setT(0); setPlaying(true) } }
  return { t, playing, seek, toggle }
}

export const cssVar = (name: string) => getComputedStyle(document.body).getPropertyValue(name).trim()

export interface ThemeColors { ink: string; bg: string; panel: string; mute: string; line: string; red: string; blue: string }

/** The theme's colours as rgb() strings (light-dark() resolved), for WebGL materials. */
export function useThemeColors(): ThemeColors {
  const tick = useThemeTick()
  const [colors, setColors] = useState<ThemeColors>(() => resolveColors())
  useEffect(() => setColors(resolveColors()), [tick])
  return colors
}

function resolveColors(): ThemeColors {
  const probe = document.createElement('i')
  document.body.appendChild(probe)
  const get = (name: string) => { probe.style.color = `var(${name})`; return getComputedStyle(probe).color }
  const c = { ink: get('--ink'), bg: get('--bg'), panel: get('--panel'), mute: get('--mute'), line: get('--line'), red: get('--red'), blue: get('--blue') }
  probe.remove()
  return c
}

/** Decodes a replay's embedded map PNG into a scene grid (null until loaded). */
export function useReplayGrid(map: { png: string; w: number; h: number; res: number; ox: number; oy: number }): Grid | null {
  const [grid, setGrid] = useState<Grid | null>(null)
  useEffect(() => {
    let alive = true
    setGrid(null)
    const img = new Image()
    img.onload = () => {
      const c = document.createElement('canvas')
      c.width = map.w
      c.height = map.h
      const ctx = c.getContext('2d')
      if (!ctx || !alive) return
      ctx.drawImage(img, 0, 0)
      const rgba = ctx.getImageData(0, 0, map.w, map.h).data
      const gray = new Uint8Array(map.w * map.h)
      for (let i = 0; i < gray.length; i++) gray[i] = rgba[i * 4]
      setGrid(gridFromGray(gray, map.w, map.h, map.res, map.ox, map.oy))
    }
    img.src = `data:image/png;base64,${map.png}`
    return () => { alive = false }
  }, [map])
  return grid
}
