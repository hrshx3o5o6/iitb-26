// Shape of viewer/public/runs/<id>.json, written by scripts/export_replay.py.

export interface Pose { t: number; x: number; y: number; yaw: number }
export interface StateChange { t: number; from?: string; to: string; reason?: string }
export interface MissionEvent { t: number; type: string; id: string; detail: string }
export interface Survivor {
  id: string; x: number; y: number; first: number; status: string; obs: number; conf_id: string | null
}
export interface Landmark { id: string; type: string; x: number; y: number; first: number; status: string; obs: number }
export interface Clue {
  id: string; status: string; relation: string; landmark_type: string; radius: number
  received: number | null; resolved_at: number | null; landmark: string | null; predates: boolean | null
  x: number | null; y: number | null
}
export interface NavGoal { t: number; purpose: string; ok: boolean; x: number; y: number }
export interface Focus { t: number; r: number }
export interface TruthObject { name: string; kind: string; x: number; y: number }
export interface MapImage { png: string; w: number; h: number; res: number; ox: number; oy: number }

export interface RevisitEvidence { landmark_id: string; landmark_predates_clue: boolean; revisit_reached: boolean }
export interface Summary {
  final_state: string
  elapsed_sec: number
  confirmed_rescues: string[]
  survivors_handled: string[]
  navigation: { succeeded: number; failed: number }
  return_reason: string
  returned_to_base: boolean
  final_distance_to_base_m: number | null
  revisit_evidence: Record<string, RevisitEvidence>
  revisit_requirement_satisfied: boolean
}

export interface Replay {
  mission: string
  end: number
  summary: Summary
  states: StateChange[]
  poses: Pose[]
  events: MissionEvent[]
  survivors: Survivor[]
  landmarks: Landmark[]
  clues: Clue[]
  goals: NavGoal[]
  focus: Focus[]
  truth: TruthObject[]
  map: MapImage
}

export interface RunIndexEntry { id: string; folder: string; rescues: number; elapsed: number; final_state: string }
