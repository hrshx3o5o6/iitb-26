import { useEffect, useRef, useState } from 'react'
import {
  RosBridge, TfTree, fromMemoryMarkers, gridFromOccupancy, pathPoints, scanPoints, validBridgeUrl,
  type LaserScanMsg, type LinkStatus, type MarkerArrayMsg, type MissionEventMsg, type OccupancyGridMsg, type PathMsg, type TFMessage,
} from '../lib/live'
import { describe, logEvents } from '../lib/replay'
import { emptyScene, type Grid, type SceneData, type SceneObject, type XY } from '../lib/scene'
import type { MissionEvent } from '../lib/types'
import { Scene3D } from './Scene3D'

const MAX_EVENTS = 60
const defaultUrl = () => `ws://${location.hostname && location.protocol !== 'file:' ? location.hostname : 'localhost'}:9090`

interface Latest {
  tf: TfTree; grid: Grid | null; scan: LaserScanMsg | null; plan: XY[]; objects: SceneObject[]; route: XY[]
  state: string; events: MissionEvent[]; dirty: boolean; lastMsg: number
}
const freshLatest = (): Latest => ({ tf: new TfTree(), grid: null, scan: null, plan: [], objects: [], route: [], state: '', events: [], dirty: false, lastMsg: 0 })

export function LiveView() {
  const [url, setUrl] = useState(defaultUrl)
  const [link, setLink] = useState<{ status: LinkStatus; detail?: string }>({ status: 'idle' })
  const [scene, setScene] = useState<SceneData>(emptyScene)
  const [state, setState] = useState('')
  const [events, setEvents] = useState<MissionEvent[]>([])
  const [age, setAge] = useState<number | null>(null)
  const bridge = useRef<RosBridge | null>(null)
  const latest = useRef<Latest>(freshLatest())

  const disconnect = () => { bridge.current?.close(); bridge.current = null }
  useEffect(() => disconnect, [])

  // rosbridge is Python and shares the robot's CPU: subscriptions are throttled, and the view is rebuilt at 10 Hz at most.
  useEffect(() => {
    const id = setInterval(() => {
      const L = latest.current
      setAge(L.lastMsg ? (Date.now() - L.lastMsg) / 1000 : null)
      if (!L.dirty) return
      L.dirty = false
      const robot = L.tf.lookup('map', 'base_footprint')
      const path: XY[] = robot ? [...L.route, [robot.x, robot.y]] : L.route
      setScene({ grid: L.grid, robot, path, plan: L.plan, scan: robot && L.scan ? scanPoints(L.scan, robot) : [], objects: L.objects, regions: [], goals: [] })
      setState(L.state)
      setEvents(L.events)
    }, 100)
    return () => clearInterval(id)
  }, [])

  const connect = () => {
    if (!validBridgeUrl(url)) { setLink({ status: 'idle', detail: 'Enter a ws:// or wss:// address.' }); return }
    disconnect()
    latest.current = freshLatest()
    setScene(emptyScene())
    const b = new RosBridge(url, (status, detail) => setLink({ status, detail }))
    const L = () => latest.current
    const on = <T,>(f: (m: T) => void) => (m: unknown) => { f(m as T); L().dirty = true; L().lastMsg = Date.now() }
    b.subscribe('/tf', 'tf2_msgs/msg/TFMessage', 100, on<TFMessage>(m => L().tf.update(m)))
    b.subscribe('/map', 'nav_msgs/msg/OccupancyGrid', 3000, on<OccupancyGridMsg>(m => { L().grid = gridFromOccupancy(m) }))
    b.subscribe('/scan', 'sensor_msgs/msg/LaserScan', 250, on<LaserScanMsg>(m => { L().scan = m }))
    b.subscribe('/plan', 'nav_msgs/msg/Path', 500, on<PathMsg>(m => { L().plan = pathPoints(m) }))
    b.subscribe('/resq/markers', 'visualization_msgs/msg/MarkerArray', 500, on<MarkerArrayMsg>(m => {
      const { objects, route } = fromMemoryMarkers(m)
      L().objects = objects
      L().route = route
    }))
    b.subscribe('/resq/mission_state', 'std_msgs/msg/String', 0, on<{ data: string }>(m => { L().state = m.data }))
    b.subscribe('/resq/events', 'resq_interfaces/msg/MissionEvent', 0, on<MissionEventMsg>(m => {
      const e: MissionEvent = { t: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, type: m.event_type, id: m.entity_id, detail: m.detail }
      L().events = [...L().events, e].slice(-MAX_EVENTS)
    }))
    b.connect()
    bridge.current = b
  }

  const shown = logEvents(events).slice().reverse()
  const live = link.status === 'open'
  return (
    <>
      <section className="band">
        <h1>{live ? (state ? `Live: ${state.toLowerCase().replace(/_/g, ' ')}` : 'Live: connected, waiting for the mission') : 'Live 3D view of a running mission'}</h1>
        <p className="sub">
          Connects to the robot's rosbridge and draws the SLAM map as it grows, the robot from TF, the laser scan,
          Nav2's current plan, and what semantic memory holds. Start the stack with{' '}
          <code>scripts/launch_demo.sh &lt;id&gt; rosbridge:=true</code>; the bridge only lets the page subscribe.
        </p>
        <div className="ctl">
          <label htmlFor="bridge" className="sr">rosbridge address</label>
          <input id="bridge" className="url" value={url} onChange={e => setUrl(e.target.value)} spellCheck={false}
            onKeyDown={e => { if (e.key === 'Enter') connect() }} />
          {bridge.current
            ? <button type="button" onClick={() => { disconnect(); setLink({ status: 'idle' }) }}>Disconnect</button>
            : <button type="button" className="on" onClick={connect}>Connect</button>}
          <span className={`pill ${link.status}`}>
            {link.status === 'open' ? `connected${age != null ? `, last message ${age.toFixed(1)} s ago` : ''}` : link.status}
          </span>
        </div>
        {link.detail && <p className="err" role="status">{link.detail}</p>}
      </section>
      <main className="band plate">
        <figure>
          <Scene3D scene={scene} fitKey={scene.grid ? 'live' : ''} height={560} />
          <figcaption>
            Walls are the occupied cells of the live SLAM map. Red line: route semantic memory recorded; red dots: laser
            returns; dashed blue: Nav2's current plan. Survivors are red until rescued, then blue.
          </figcaption>
        </figure>
        <aside>
          <h2>Mission events, newest first</h2>
          {shown.length === 0
            ? <p className="sub">{live ? 'No events yet.' : 'Not connected.'}</p>
            : <ol className="log">
              {shown.map((e, i) => {
                const d = describe(e)
                return (
                  <li key={`${e.t}-${i}`}>
                    <span className="t">{e.t.toFixed(1)} s</span>
                    <div><div className={`k ${d.tone}`}>{d.head}</div><div>{d.body.length > 160 ? `${d.body.slice(0, 157)}…` : d.body}</div></div>
                  </li>
                )
              })}
            </ol>}
        </aside>
      </main>
    </>
  )
}
