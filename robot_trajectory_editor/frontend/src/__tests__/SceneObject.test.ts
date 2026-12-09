import { describe, expect, it } from 'vitest'
import * as THREE from 'three'
import {
  applyObjectPoseAtPosition,
  loadObjectMesh,
  matchClientMeshFile,
  parseObjectTrajectory,
} from '../three/SceneObject'

const SIMPLE_OBJ = 'v 1 0.5 -0.25\nv 0 0 0\nv 0 1 0\nf 1 2 3\n'

describe('SceneObject', () => {
  it('parses multi-object NPZ data at 1:1 scale and matches R @ v_local + object_pos_w', async () => {
    // 90 deg rotation around +Z in wxyz: [cos(pi/4), 0, 0, sin(pi/4)]
    const c = Math.SQRT1_2
    const tracks = parseObjectTrajectory({
      object_names: ['crate', 'table'],
      object_pos_w: [
        [[1, 2, 3], [10, 20, 30]],
        [[4, 5, 6], [11, 21, 31]],
      ],
      object_quat_w: [
        [[c, 0, 0, c], [1, 0, 0, 0]],
        [[1, 0, 0, 0], [1, 0, 0, 0]],
      ],
    })

    expect(tracks).toHaveLength(2)
    expect(tracks[0].objectName).toBe('crate')
    expect(tracks[1].objectName).toBe('table')

    // object_pos_w must be preserved verbatim
    expect(tracks[0].poses[0].position).toEqual([1, 2, 3])
    expect(tracks[1].poses[0].position).toEqual([10, 20, 30])

    const group = await loadObjectMesh(SIMPLE_OBJ, 'crate.obj', 0)
    expect(group.scale.toArray()).toEqual([1, 1, 1])

    applyObjectPoseAtPosition(group, tracks[0].poses, 0)
    group.updateMatrixWorld(true)

    expect(group.scale.toArray()).toEqual([1, 1, 1])
    expect(group.position.toArray()).toEqual([1, 2, 3])

    const vLocal = new THREE.Vector3(1, 0.5, -0.25)
    const vWorld = vLocal.clone().applyMatrix4(group.matrixWorld)
    // Expected: R_z(90) @ [1, 0.5, -0.25] + [1, 2, 3] = [-0.5, 1, -0.25] + [1, 2, 3] = [0.5, 3, 2.75]
    expect(vWorld.x).toBeCloseTo(0.5, 6)
    expect(vWorld.y).toBeCloseTo(3, 6)
    expect(vWorld.z).toBeCloseTo(2.75, 6)
  })

  it('interpolates fractional positions and clamps out-of-range frames at 1:1 scale', async () => {
    const tracks = parseObjectTrajectory({
      object_names: ['box'],
      object_pos_w: [
        [[0, 0, 0]],
        [[2, 4, 6]],
      ],
      object_quat_w: [
        [[1, 0, 0, 0]],
        [[1, 0, 0, 0]],
      ],
    })

    const group = await loadObjectMesh(SIMPLE_OBJ, 'box.obj', 0)
    applyObjectPoseAtPosition(group, tracks[0].poses, 0.5)
    expect(group.position.toArray()).toEqual([1, 2, 3])
    expect(group.scale.toArray()).toEqual([1, 1, 1])

    applyObjectPoseAtPosition(group, tracks[0].poses, 99)
    expect(group.position.toArray()).toEqual([2, 4, 6])

    applyObjectPoseAtPosition(group, tracks[0].poses, -5)
    expect(group.position.toArray()).toEqual([0, 0, 0])
  })

  it('loads valid OBJ and ASCII STL meshes at 1:1 and rejects empty or unsupported files', async () => {
    const objGroup = await loadObjectMesh(SIMPLE_OBJ, 'crate.obj', 0)
    expect(objGroup.children.length).toBeGreaterThan(0)
    expect(objGroup.scale.toArray()).toEqual([1, 1, 1])

    const asciiStl = [
      'solid tri',
      'facet normal 0 0 1',
      '  outer loop',
      '    vertex 0 0 0',
      '    vertex 1 0 0',
      '    vertex 0 1 0',
      '  endloop',
      'endfacet',
      'endsolid tri',
    ].join('\n')
    const stlGroup = await loadObjectMesh(asciiStl, 'tri.stl', 1)
    expect(stlGroup.scale.toArray()).toEqual([1, 1, 1])

    await expect(loadObjectMesh('# empty\n', 'empty.obj')).rejects.toThrow(/no renderable geometry/i)
    await expect(loadObjectMesh('data', 'mesh.ply')).rejects.toThrow(/unsupported object mesh format/i)
  })

  it('matches client mesh files by object_name with .obj > .stl > .glb priority', () => {
    const glb = new File(['a'], 'crate.glb')
    const stl = new File(['b'], 'crate.STL')
    const obj = new File(['c'], 'crate.obj')
    const other = new File(['d'], 'chair.glb')

    expect(matchClientMeshFile('crate', [glb, stl, obj, other])).toBe(obj)
    expect(matchClientMeshFile('crate', [glb, stl, other])).toBe(stl)
    expect(matchClientMeshFile('chair', [glb, other])).toBe(other)
    expect(matchClientMeshFile('missing', [glb, other])).toBeNull()
  })

  it('rejects malformed object trajectory arrays', () => {
    expect(() => parseObjectTrajectory({
      object_names: [],
      object_pos_w: [],
      object_quat_w: [],
    })).toThrow()

    expect(() => parseObjectTrajectory({
      object_names: ['crate'],
      object_pos_w: [[[0, 0, 0]]],
      object_quat_w: [[[0, 0, 0, 0]]],
    })).toThrow(/zero-norm/i)
  })
})
