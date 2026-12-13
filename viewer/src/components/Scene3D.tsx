import { Line, OrbitControls } from '@react-three/drei'
import { Canvas, useFrame, useThree } from '@react-three/fiber'
import { useEffect, useLayoutEffect, useMemo, useRef } from 'react'
import * as THREE from 'three'
import { useThemeColors, type ThemeColors } from '../hooks'
import { FREE, OCCUPIED, observedBounds, occupiedCentres, type Grid, type SceneData, type SceneObject, type Tone, type XY } from '../lib/scene'

const WALL_H = 0.5
/** ROS (x fwd, y left, z up) to three.js (y up): the scene group applies this rotation. */
const ROS_TO_THREE: [number, number, number] = [-Math.PI / 2, 0, 0]
const rosToThree = (x: number, y: number, z: number) => new THREE.Vector3(x, z, -y)

function Walls({ grid, color }: { grid: Grid; color: string }) {
  const centres = useMemo(() => occupiedCentres(grid), [grid])
  const ref = useRef<THREE.InstancedMesh>(null)
  const invalidate = useThree(s => s.invalidate)
  useLayoutEffect(() => {
    const mesh = ref.current
    if (!mesh) return
    const m = new THREE.Matrix4()
    centres.forEach(([x, y], i) => mesh.setMatrixAt(i, m.makeTranslation(x, y, WALL_H / 2)))
    mesh.instanceMatrix.needsUpdate = true
    mesh.computeBoundingSphere()
    invalidate()
  }, [centres, invalidate])
  if (!centres.length) return null
  return (
    <instancedMesh key={centres.length} ref={ref} args={[undefined, undefined, centres.length]} castShadow={false}>
      <boxGeometry args={[grid.res, grid.res, WALL_H]} />
      <meshStandardMaterial color={color} roughness={0.85} />
    </instancedMesh>
  )
}

function Floor({ grid, c }: { grid: Grid; c: ThemeColors }) {
  const texture = useMemo(() => {
    const free = new THREE.Color(c.bg), unknown = new THREE.Color(c.panel), occ = new THREE.Color(c.ink)
    const data = new Uint8Array(grid.w * grid.h * 4)
    for (let i = 0; i < grid.w * grid.h; i++) {
      const col = grid.cells[i] === FREE ? free : grid.cells[i] === OCCUPIED ? occ : unknown
      data[i * 4] = col.r * 255; data[i * 4 + 1] = col.g * 255; data[i * 4 + 2] = col.b * 255; data[i * 4 + 3] = 255
    }
    const t = new THREE.DataTexture(data, grid.w, grid.h, THREE.RGBAFormat)
    t.magFilter = THREE.NearestFilter
    t.colorSpace = THREE.SRGBColorSpace
    t.needsUpdate = true
    return t
  }, [grid, c])
  useEffect(() => () => texture.dispose(), [texture])
  const W = grid.w * grid.res, H = grid.h * grid.res
  return (
    <mesh position={[grid.ox + W / 2, grid.oy + H / 2, 0]}>
      <planeGeometry args={[W, H]} />
      <meshBasicMaterial map={texture} toneMapped={false} />
    </mesh>
  )
}

function Robot({ x, y, yaw, c }: { x: number; y: number; yaw: number; c: ThemeColors }) {
  return (
    <group position={[x, y, 0]} rotation={[0, 0, yaw]}>
      <mesh position={[0, 0, 0.015]}><ringGeometry args={[0.36, 0.44, 48]} /><meshBasicMaterial color={c.red} /></mesh>
      <mesh position={[0, 0, 0.1]}><boxGeometry args={[0.42, 0.32, 0.14]} /><meshStandardMaterial color={c.red} /></mesh>
      <mesh position={[0.08, 0, 0.27]}><boxGeometry args={[0.06, 0.12, 0.2]} /><meshStandardMaterial color={c.mute} /></mesh>
      <mesh position={[0.3, 0, 0.12]} rotation={[0, 0, -Math.PI / 2]}><coneGeometry args={[0.07, 0.16, 12]} /><meshStandardMaterial color={c.ink} /></mesh>
      {[-1, 1].map(s => (
        <mesh key={s} position={[0, s * 0.19, 0.07]}><cylinderGeometry args={[0.07, 0.07, 0.05, 16]} /><meshStandardMaterial color={c.mute} /></mesh>
      ))}
    </group>
  )
}

const toneColor = (t: Tone, c: ThemeColors) => ({ red: c.red, blue: c.blue, mute: c.mute, ink: c.ink })[t]

function Thing({ o, c }: { o: SceneObject; c: ThemeColors }) {
  const col = toneColor(o.tone, c)
  const mat = <meshStandardMaterial color={col} transparent={!!o.ghost} opacity={o.ghost ? 0.28 : 1} wireframe={!!o.ghost} />
  return (
    <group position={[o.x, o.y, 0]}>
      {o.shape === 'person' && <>
        <mesh position={[0, 0, 0.7]} rotation={[Math.PI / 2, 0, 0]}><capsuleGeometry args={[0.2, 0.9, 4, 12]} />{mat}</mesh>
        <mesh position={[0, 0, 1.45]}><sphereGeometry args={[0.14, 16, 12]} />{mat}</mesh>
      </>}
      {o.shape === 'tank' && <mesh position={[0, 0, 0.45]} rotation={[Math.PI / 2, 0, 0]}><cylinderGeometry args={[0.3, 0.3, 0.9, 24]} />{mat}</mesh>}
      {o.shape === 'box' && <mesh position={[0, 0, 0.35]}><boxGeometry args={[0.7, 0.7, 0.7]} />{mat}</mesh>}
      {o.shape === 'disk' && <mesh position={[0, 0, 0.02]}><circleGeometry args={[o.radius ?? 0.3, 32]} /><meshBasicMaterial color={col} transparent opacity={0.25} /></mesh>}
    </group>
  )
}

function Ring({ x, y, r, dashed, color }: { x: number; y: number; r: number; dashed: boolean; color: string }) {
  const pts = useMemo(() => Array.from({ length: 97 }, (_, i) => {
    const a = (i / 96) * Math.PI * 2
    return [x + r * Math.cos(a), y + r * Math.sin(a), 0.03] as [number, number, number]
  }), [x, y, r])
  return (
    <group>
      {!dashed && <mesh position={[x, y, 0.01]}><circleGeometry args={[r, 64]} /><meshBasicMaterial color={color} transparent opacity={0.12} depthWrite={false} /></mesh>}
      <Line points={pts} color={color} lineWidth={2} dashed={dashed} dashSize={0.25} gapSize={0.15} />
    </group>
  )
}

function Polyline({ pts, color, width, z, dashed = false }: { pts: XY[]; color: string; width: number; z: number; dashed?: boolean }) {
  const p3 = useMemo(() => pts.map(([x, y]) => [x, y, z] as [number, number, number]), [pts, z])
  if (p3.length < 2) return null
  return <Line points={p3} color={color} lineWidth={width} dashed={dashed} dashSize={0.2} gapSize={0.12} />
}

function Scan({ pts, color }: { pts: XY[]; color: string }) {
  const geom = useMemo(() => {
    const g = new THREE.BufferGeometry()
    g.setAttribute('position', new THREE.Float32BufferAttribute(pts.flatMap(([x, y]) => [x, y, WALL_H + 0.04]), 3))
    return g
  }, [pts])
  useEffect(() => () => geom.dispose(), [geom])
  return <points geometry={geom}><pointsMaterial color={color} size={0.1} sizeAttenuation /></points>
}

interface Label { key: string; x: number; y: number; z: number; text: string; cls: string; below: boolean }

function labelsOf(scene: SceneData): Label[] {
  const out: Label[] = scene.objects.map(o => ({
    key: o.key, x: o.x, y: o.y, z: o.ghost ? 0 : o.shape === 'person' ? 1.75 : o.shape === 'disk' ? 0.2 : 1.1,
    text: o.label, cls: `lbl ${o.tone}${o.ghost ? ' ghost' : ''}`, below: !!o.ghost,
  }))
  for (const r of scene.regions)
    if (r.label) out.push({ key: `region ${r.key}`, x: r.x + r.r * 0.71, y: r.y + r.r * 0.71, z: 0.1, text: r.label, cls: 'lbl blue', below: false })
  if (scene.robot) out.push({ key: 'robot', x: scene.robot.x, y: scene.robot.y, z: 0.6, text: 'robot', cls: 'lbl ink', below: false })
  return out
}

/** Moves each label's DOM node to its projected screen position on every rendered frame. */
function LabelProjector({ labels, nodes }: { labels: Label[]; nodes: React.RefObject<Map<string, HTMLSpanElement>> }) {
  const invalidate = useThree(s => s.invalidate)
  const v = useMemo(() => new THREE.Vector3(), [])
  useEffect(() => invalidate(), [labels, invalidate])
  useFrame(({ camera, size }) => {
    for (const l of labels) {
      const el = nodes.current.get(l.key)
      if (!el) continue
      v.copy(rosToThree(l.x, l.y, l.z)).project(camera)
      const hidden = v.z > 1 || Math.abs(v.x) > 1.1 || Math.abs(v.y) > 1.1
      el.style.display = hidden ? 'none' : ''
      el.style.transform = `translate(${((v.x + 1) / 2) * size.width}px, ${((1 - v.y) / 2) * size.height}px) translate(-50%, ${l.below ? '6px' : 'calc(-100% - 4px)'})`
    }
  })
  return null
}

/** Frames the observed map once per `fitKey` (a new run, or the first live map), then leaves the camera to the user. */
function CameraFit({ grid, fitKey }: { grid: Grid | null; fitKey: string }) {
  const camera = useThree(s => s.camera)
  const controls = useThree(s => s.controls) as unknown as { target: THREE.Vector3; update(): void } | null
  const done = useRef('')
  useEffect(() => {
    if (!grid || !controls || done.current === fitKey) return
    done.current = fitKey
    const [cx, cy, span] = observedBounds(grid)
    camera.position.copy(rosToThree(cx - span * 0.15, cy - span * 0.85, span * 0.8))
    controls.target.copy(rosToThree(cx, cy, 0))
    controls.update()
  }, [grid, controls, camera, fitKey])
  return null
}

export function Scene3D({ scene, fitKey, height }: { scene: SceneData; fitKey: string; height: number }) {
  const c = useThemeColors()
  const labels = useMemo(() => labelsOf(scene), [scene])
  const nodes = useRef(new Map<string, HTMLSpanElement>())
  return (
    <div className="scene3d" style={{ height }}>
      <Canvas frameloop="demand" dpr={[1, 2]} camera={{ fov: 45, near: 0.05, far: 500, position: [0, 12, 12] }}
        fallback={<p className="band">3D view needs WebGL, which this browser has turned off. Use the 2D map.</p>}>
        <color attach="background" args={[c.panel]} />
        <hemisphereLight args={[c.bg, c.mute, 1.6]} />
        <directionalLight position={[6, 12, 4]} intensity={1.4} />
        <OrbitControls makeDefault enableDamping={false} maxPolarAngle={Math.PI / 2 - 0.05} minDistance={1} maxDistance={80} />
        <CameraFit grid={scene.grid} fitKey={fitKey} />
        <LabelProjector labels={labels} nodes={nodes} />
        <group rotation={ROS_TO_THREE}>
          {scene.grid && <Floor grid={scene.grid} c={c} />}
          {scene.grid && <Walls grid={scene.grid} color={c.ink} />}
          {scene.regions.map(r => <Ring key={r.key} x={r.x} y={r.y} r={r.r} dashed={r.dashed} color={c.blue} />)}
          <Polyline pts={scene.path} color={c.red} width={3} z={0.04} />
          <Polyline pts={scene.plan} color={c.blue} width={2} z={0.06} dashed />
          {scene.scan.length > 0 && <Scan pts={scene.scan} color={c.red} />}
          {scene.goals.map((g, i) => (
            <mesh key={i} position={[g.x, g.y, 0.05]} rotation={[0, 0, Math.PI / 4]}>
              <boxGeometry args={[0.18, 0.04, 0.02]} /><meshBasicMaterial color={g.ok ? c.mute : c.red} />
            </mesh>
          ))}
          {scene.objects.map(o => <Thing key={o.key} o={o} c={c} />)}
          {scene.robot && <Robot {...scene.robot} c={c} />}
        </group>
      </Canvas>
      <div className="labels" aria-hidden="true">
        {labels.map(l => (
          <span key={l.key} className={l.cls} style={{ display: 'none' }}
            ref={el => { if (el) nodes.current.set(l.key, el); else nodes.current.delete(l.key) }}>{l.text}</span>
        ))}
      </div>
      <p className="hint">Drag to orbit, right-drag to pan, scroll to zoom.</p>
    </div>
  )
}
