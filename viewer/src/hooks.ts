import { useEffect, useRef, useState } from 'react'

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
