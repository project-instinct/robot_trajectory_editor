import * as THREE from 'three'
import { OBJLoader } from 'three/examples/jsm/loaders/OBJLoader.js'
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import type { ObjectTrajectoryData } from '../state/Trajectory'

export interface ObjectTrajectoryNPZ extends ObjectTrajectoryData {
  framerate: number
}

export interface ObjectPose {
  /** World-frame origin translation [x, y, z] in meters (unmodified from object_pos_w). */
  position: [number, number, number]
  /** World-frame unit quaternion in Three.js (x, y, z, w) order (converted from wxyz). */
  quaternion: [number, number, number, number]
}

export interface ParsedObjectTrack {
  objectName: string
  poses: ObjectPose[]
}

export interface LoadedSceneObject {
  id: string
  objectName: string
  meshName: string
  trajectoryName: string
  frameCount: number
  embedded?: boolean
}

export const OBJECT_MESH_EXTENSIONS = ['.obj', '.stl', '.glb'] as const

const OBJECT_COLORS = [
  0xd98c4a,
  0x5ca8d6,
  0x6ec282,
  0xd66b8a,
  0xb58ce0,
  0xd9c357,
]

/**
 * Parse a unified Object Trajectory (`.npz` standalone or embedded inside `*_retargeted.npz`)
 * into per-object tracks.
 *
 * Pre-scaled meshes are loaded at 1:1 (scale = 1.0) and transformed into world space via:
 *   v_world = R(object_quat_w[t, i]) @ v_local + object_pos_w[t, i]
 *
 * `object_pos_w` and `object_quat_w` are NEVER scaled or modified.
 */
export function parseObjectTrajectory(data: ObjectTrajectoryData): ParsedObjectTrack[] {
  const { object_names, object_pos_w, object_quat_w } = data

  if (!Array.isArray(object_names) || object_names.length === 0) {
    throw new Error("'object_names' must be a non-empty array of object identifiers.")
  }
  const numObjects = object_names.length
  for (let i = 0; i < numObjects; i++) {
    if (typeof object_names[i] !== 'string' || !object_names[i].trim()) {
      throw new Error(`Invalid object_names[${i}]: expected a non-empty string.`)
    }
  }

  if (!Array.isArray(object_pos_w) || object_pos_w.length === 0) {
    throw new Error("'object_pos_w' must be a non-empty (T, num_objects, 3) array.")
  }
  if (!Array.isArray(object_quat_w) || object_quat_w.length !== object_pos_w.length) {
    throw new Error("'object_quat_w' frame count must match 'object_pos_w'.")
  }

  const T = object_pos_w.length
  const tracks: ParsedObjectTrack[] = object_names.map((objectName) => ({
    objectName,
    poses: new Array<ObjectPose>(T),
  }))

  for (let t = 0; t < T; t++) {
    const framePos = object_pos_w[t]
    const frameQuat = object_quat_w[t]
    if (!Array.isArray(framePos) || framePos.length !== numObjects) {
      throw new Error(`Invalid object_pos_w[${t}]: expected ${numObjects} objects.`)
    }
    if (!Array.isArray(frameQuat) || frameQuat.length !== numObjects) {
      throw new Error(`Invalid object_quat_w[${t}]: expected ${numObjects} objects.`)
    }
    for (let i = 0; i < numObjects; i++) {
      const p = framePos[i]
      if (!Array.isArray(p) || p.length !== 3 || !p.every(v => typeof v === 'number' && Number.isFinite(v))) {
        throw new Error(`Invalid object_pos_w[${t}][${i}]: expected [x, y, z] finite numbers.`)
      }
      const q = frameQuat[i]
      if (!Array.isArray(q) || q.length !== 4 || !q.every(v => typeof v === 'number' && Number.isFinite(v))) {
        throw new Error(`Invalid object_quat_w[${t}][${i}]: expected [w, x, y, z] finite numbers.`)
      }
      const [qw, qx, qy, qz] = q
      const norm = Math.hypot(qw, qx, qy, qz)
      if (!(norm > 0)) {
        throw new Error(`Invalid object_quat_w[${t}][${i}]: zero-norm quaternion.`)
      }
      // Store position verbatim (unmodified world frame) and unit quaternion in Three.js (x, y, z, w) order.
      tracks[i].poses[t] = {
        position: [p[0], p[1], p[2]],
        quaternion: [qx / norm, qy / norm, qz / norm, qw / norm],
      }
    }
  }

  return tracks
}

/**
 * Resolve `objectName` against user-selected client mesh files (`.obj`, `.stl`, `.glb`).
 * Priority order when multiple extensions exist: `.obj` > `.stl` > `.glb`.
 */
export function matchClientMeshFile(objectName: string, files: File[]): File | null {
  const lower = objectName.trim().toLowerCase()
  if (!lower) return null
  const hasExt = OBJECT_MESH_EXTENSIONS.some(ext => lower.endsWith(ext))
  const expectedStem = hasExt ? lower.slice(0, lower.lastIndexOf('.')) : lower
  const extPriority = new Map<string, number>(OBJECT_MESH_EXTENSIONS.map((e, i) => [e, i]))

  const matches: { priority: number; relPath: string; file: File }[] = []
  for (const file of files) {
    const base = (file.name.split(/[\\/]/).pop() ?? file.name).toLowerCase()
    const relPath = (file.webkitRelativePath || file.name).toLowerCase()
    if (hasExt) {
      if (base === lower) {
        matches.push({ priority: 0, relPath, file })
      }
    } else {
      const dot = base.lastIndexOf('.')
      if (dot > 0) {
        const stem = base.slice(0, dot)
        const ext = base.slice(dot)
        const priority = extPriority.get(ext)
        if (stem === expectedStem && priority !== undefined) {
          matches.push({ priority, relPath, file })
        }
      }
    }
  }

  if (matches.length === 0) return null
  matches.sort((a, b) => a.priority - b.priority || a.relPath.localeCompare(b.relPath))
  return matches[0].file
}

/**
 * Load a pre-scaled object mesh (`.obj`, `.stl`, or `.glb`) at 1:1 (scale = 1.0).
 *
 * World vertices transform as `v_world = R(object_quat_w) @ v_local + object_pos_w`.
 */
export async function loadObjectMesh(
  data: ArrayBuffer | string,
  filename: string,
  colorIndex = 0,
): Promise<THREE.Group> {
  const ext = `.${(filename.toLowerCase().split('.').pop() ?? '')}`
  const color = OBJECT_COLORS[Math.abs(colorIndex) % OBJECT_COLORS.length]
  const defaultMaterial = () => new THREE.MeshStandardMaterial({
    color,
    roughness: 0.55,
    metalness: 0.1,
    side: THREE.DoubleSide,
  })

  let group: THREE.Group
  if (ext === '.obj') {
    const text = typeof data === 'string' ? data : new TextDecoder().decode(data)
    group = new OBJLoader().parse(text)
  } else if (ext === '.stl') {
    const buf = typeof data === 'string' ? new TextEncoder().encode(data).buffer as ArrayBuffer : data
    const geometry = new STLLoader().parse(buf)
    if (!geometry.getAttribute('position') || geometry.getAttribute('position').count === 0) {
      throw new Error(`Object mesh '${filename}' contains no renderable geometry.`)
    }
    if (!geometry.getAttribute('normal')) {
      geometry.computeVertexNormals()
    }
    group = new THREE.Group()
    group.add(new THREE.Mesh(geometry, defaultMaterial()))
  } else if (ext === '.glb') {
    const buf = typeof data === 'string' ? new TextEncoder().encode(data).buffer as ArrayBuffer : data
    const gltf = await new Promise<{ scene: THREE.Group }>((resolve, reject) => {
      new GLTFLoader().parse(buf, '', resolve, reject)
    })
    group = gltf.scene
  } else {
    throw new Error(`Unsupported object mesh format '${filename}' (expected .obj, .stl, or .glb).`)
  }

  let meshCount = 0
  group.traverse((obj) => {
    if ((obj as THREE.Mesh).isMesh) {
      meshCount += 1
      const mesh = obj as THREE.Mesh
      if (mesh.geometry && !mesh.geometry.getAttribute('normal')) {
        mesh.geometry.computeVertexNormals()
      }
      if (ext === '.obj' || !mesh.material) {
        mesh.material = defaultMaterial()
      }
      mesh.castShadow = true
      mesh.receiveShadow = true
    }
  })

  if (meshCount === 0) {
    throw new Error(`Object mesh '${filename}' contains no renderable geometry.`)
  }

  group.scale.set(1, 1, 1)
  return group
}

const _qA = new THREE.Quaternion()
const _qB = new THREE.Quaternion()

/**
 * Apply the object world pose (`object_pos_w`, `object_quat_w`) at a (possibly fractional)
 * frame position. Out-of-range positions clamp gracefully to `[0, poses.length - 1]`.
 *
 * Always keeps `group.scale` at 1:1 (never modifies scale).
 */
export function applyObjectPoseAtPosition(group: THREE.Group, poses: ObjectPose[], position: number): void {
  if (poses.length === 0) return
  const last = poses.length - 1
  const clamped = Math.min(Math.max(position, 0), last)
  const before = Math.floor(clamped)
  const after = Math.min(before + 1, last)
  const t = clamped - before
  const a = poses[before]

  if (t === 0 || before === after) {
    group.position.set(a.position[0], a.position[1], a.position[2])
    group.quaternion.set(a.quaternion[0], a.quaternion[1], a.quaternion[2], a.quaternion[3])
    return
  }

  const b = poses[after]
  group.position.set(
    a.position[0] + (b.position[0] - a.position[0]) * t,
    a.position[1] + (b.position[1] - a.position[1]) * t,
    a.position[2] + (b.position[2] - a.position[2]) * t,
  )
  _qA.set(a.quaternion[0], a.quaternion[1], a.quaternion[2], a.quaternion[3])
  _qB.set(b.quaternion[0], b.quaternion[1], b.quaternion[2], b.quaternion[3])
  group.quaternion.copy(_qA).slerp(_qB, t)
}

/** Dispose GPU geometries and materials owned by an object mesh group. */
export function disposeObjectGroup(group: THREE.Group): void {
  group.traverse((obj) => {
    if ((obj as THREE.Mesh).isMesh) {
      const mesh = obj as THREE.Mesh
      mesh.geometry?.dispose()
      if (Array.isArray(mesh.material)) {
        for (const m of mesh.material) m.dispose()
      } else {
        mesh.material?.dispose()
      }
    }
  })
}
