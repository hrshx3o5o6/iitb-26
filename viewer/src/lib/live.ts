// Live view: rosbridge v2 JSON protocol client and conversions from ROS messages to the scene model.
import { FREE, OCCUPIED, UNKNOWN, landmarkShape, landmarkTone, type Grid, type Pose2, type SceneObject, type XY } from './scene'

interface Vec3 { x: number; y: number; z: number }
interface Quat { x: number; y: number; z: number; w: number }
interface Header { frame_id: string }
export interface TransformStamped { header: Header; child_frame_id: string; transform: { translation: Vec3; rotation: Quat } }
export interface TFMessage { transforms: TransformStamped[] }
export interface OccupancyGridMsg {
  info: { resolution: number; width: number; height: number; origin: { position: Vec3; orientation: Quat } }
  data: number[]
}
export interface LaserScanMsg { angle_min: number; angle_increment: number; range_min: number; range_max: number; ranges: (number | null)[] }
export interface PathMsg { poses: { pose: { position: Vec3 } }[] }
export interface MarkerMsg { ns: string; id: number; type: number; action: number; pose: { position: Vec3 }; scale: Vec3; text: string; points: Vec3[] }
export interface MarkerArrayMsg { markers: MarkerMsg[] }
export interface MissionEventMsg { header: { stamp: { sec: number; nanosec: number } }; event_type: string; entity_id: string; detail: string }

export const quatYaw = (q: Quat) => Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
const strip = (f: string) => f.replace(/^\/+/, '')

/** a ∘ b: pose b expressed in a's parent frame. */
export function compose(a: Pose2, b: Pose2): Pose2 {
  const c = Math.cos(a.yaw), s = Math.sin(a.yaw)
  return { x: a.x + c * b.x - s * b.y, y: a.y + s * b.x + c * b.y, yaw: a.yaw + b.yaw }
}

/** Keeps the latest planar transform per child frame and resolves a frame in a root frame. */
export class TfTree {
  private edges = new Map<string, { parent: string; pose: Pose2 }>()
  update(msg: TFMessage): void {
    for (const t of msg.transforms ?? []) {
      const { translation: p, rotation: q } = t.transform
      this.edges.set(strip(t.child_frame_id), { parent: strip(t.header.frame_id), pose: { x: p.x, y: p.y, yaw: quatYaw(q) } })
    }
  }
  lookup(root: string, frame: string): Pose2 | null {
    let pose: Pose2 = { x: 0, y: 0, yaw: 0 }
    let cur = frame
    for (let hop = 0; hop < 8; hop++) {
      if (cur === root) return pose
      const e = this.edges.get(cur)
      if (!e) return null
      pose = compose(e.pose, pose)
      cur = e.parent
    }
    return null
  }
}

/** OccupancyGrid (row 0 at the origin) to the scene grid. Assumes an unrotated origin, as SLAM Toolbox publishes. */
export function gridFromOccupancy(m: OccupancyGridMsg): Grid {
  const { width: w, height: h, resolution: res, origin } = m.info
  const cells = new Uint8Array(w * h)
  for (let i = 0; i < w * h; i++) {
    const v = m.data[i]
    cells[i] = v == null || v < 0 ? UNKNOWN : v >= 50 ? OCCUPIED : FREE
  }
  return { w, h, res, ox: origin.position.x, oy: origin.position.y, cells }
}

/** Laser returns as map-frame points. `laser` is the scanner's pose on the robot. */
export function scanPoints(scan: LaserScanMsg, robot: Pose2, laser: Pose2 = { x: 0.05, y: 0, yaw: 0 }, stride = 2): XY[] {
  const origin = compose(robot, laser)
  const out: XY[] = []
  for (let i = 0; i < scan.ranges.length; i += stride) {
    const r = scan.ranges[i]
    if (r == null || !Number.isFinite(r) || r < scan.range_min || r > scan.range_max) continue
    const p = compose(origin, { x: r * Math.cos(scan.angle_min + i * scan.angle_increment), y: r * Math.sin(scan.angle_min + i * scan.angle_increment), yaw: 0 })
    out.push([p.x, p.y])
  }
  return out
}

export const pathPoints = (m: PathMsg): XY[] => (m.poses ?? []).map(p => [p.pose.position.x, p.pose.position.y])

const SPHERE = 2, CYLINDER = 3, LINE_STRIP = 4, TEXT = 9

/** Semantic memory's /resq/markers (one complete snapshot per message) to scene objects and the remembered route. */
export function fromMemoryMarkers(m: MarkerArrayMsg): { objects: SceneObject[]; route: XY[] } {
  const labels = new Map<number, string>()
  for (const k of m.markers) if (k.type === TEXT && k.ns === 'labels') labels.set(k.id, k.text)
  const objects: SceneObject[] = []
  let route: XY[] = []
  for (const k of m.markers) {
    const { x, y } = k.pose.position
    const text = labels.get(k.id) ?? ''
    const [id = '', kind = '', status = ''] = text.split(' ')
    if (k.ns === 'survivors' && k.type === SPHERE)
      objects.push({ key: id || `s${k.id}`, x, y, label: text.toLowerCase().replace(/_/g, ' ').replace(/^s-/, 'S-'), tone: kind === 'RESCUED' ? 'blue' : 'red', shape: 'person' })
    else if (k.ns === 'landmarks' && k.type === CYLINDER)
      objects.push({ key: id || `l${k.id}`, x, y, label: `${id} ${kind.toLowerCase().replace(/_/g, ' ')}${status && status !== '(CONFIRMED)' ? ` ${status.toLowerCase()}` : ''}`,
        tone: status === '(CONFIRMED)' ? landmarkTone(kind) : 'mute', shape: landmarkShape(kind) })
    else if (k.ns === 'blocked' && k.type === CYLINDER)
      objects.push({ key: `blocked ${k.id}`, x, y, label: 'blocked', tone: 'red', shape: 'disk', radius: k.scale.x / 2 })
    else if (k.ns === 'route' && k.type === LINE_STRIP)
      route = (k.points ?? []).map(p => [p.x, p.y])
  }
  return { objects, route }
}

export type LinkStatus = 'idle' | 'connecting' | 'open' | 'closed'

/** Minimal rosbridge client: subscribe-only, resubscribes after reconnecting. */
export class RosBridge {
  private ws: WebSocket | null = null
  private subs = new Map<string, { type: string; throttle: number; cb: (msg: unknown) => void }>()
  private retry: ReturnType<typeof setTimeout> | null = null
  private stopped = false
  private backoff = 2000
  constructor(private url: string, private onStatus: (s: LinkStatus, detail?: string) => void) {}

  connect(): void {
    this.stopped = false
    this.onStatus('connecting')
    const ws = new WebSocket(this.url)
    this.ws = ws
    ws.onopen = () => {
      this.backoff = 2000
      this.onStatus('open')
      for (const [topic, s] of this.subs) this.send({ op: 'subscribe', id: `viewer:${topic}`, topic, type: s.type, throttle_rate: s.throttle, queue_length: 1 })
    }
    ws.onmessage = ev => {
      let m: { op?: string; topic?: string; msg?: unknown; level?: string; msg_text?: string }
      try { m = JSON.parse(String(ev.data)) } catch { return }
      if (m.op === 'publish' && m.topic) this.subs.get(m.topic)?.cb(m.msg)
      else if (m.op === 'status' && m.level === 'error') this.onStatus('open', String(m.msg ?? 'rosbridge error'))
    }
    ws.onclose = () => {
      if (this.ws !== ws) return
      this.ws = null
      this.onStatus('closed', this.stopped ? undefined : `no connection to ${this.url}; retrying in ${Math.round(this.backoff / 1000)} s`)
      if (!this.stopped) {
        this.retry = setTimeout(() => this.connect(), this.backoff)
        this.backoff = Math.min(this.backoff * 2, 15000)
      }
    }
  }

  subscribe(topic: string, type: string, throttle: number, cb: (msg: unknown) => void): void {
    this.subs.set(topic, { type, throttle, cb })
  }

  close(): void {
    this.stopped = true
    if (this.retry) clearTimeout(this.retry)
    const ws = this.ws
    this.ws = null
    ws?.close()
    this.onStatus('idle')
  }

  private send(o: object): void { if (this.ws?.readyState === WebSocket.OPEN) this.ws.send(JSON.stringify(o)) }
}

/** Only ws:// and wss:// URLs are accepted for the bridge address. */
export function validBridgeUrl(s: string): boolean {
  try { const u = new URL(s); return u.protocol === 'ws:' || u.protocol === 'wss:' } catch { return false }
}
