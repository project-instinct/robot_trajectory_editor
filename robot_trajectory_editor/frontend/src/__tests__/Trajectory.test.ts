import { describe, it, expect } from 'vitest'
import { Trajectory, type ChannelKind } from '../state/Trajectory'

function makeTrajectory(frameCount = 10, jointCount = 3): Trajectory {
  const jointNames = Array.from({ length: jointCount }, (_, i) => `joint_${i}`)
  const jointPos = new Float32Array(frameCount * jointCount)
  const basePoseW = new Float32Array(frameCount * 3)
  const baseQuatW = new Float32Array(frameCount * 4)

  for (let f = 0; f < frameCount; f++) {
    for (let j = 0; j < jointCount; j++) {
      jointPos[f * jointCount + j] = f * 0.1 + j * 0.01
    }
    basePoseW[f * 3] = f * 0.01
    basePoseW[f * 3 + 1] = 0
    basePoseW[f * 3 + 2] = 1.0
    baseQuatW[f * 4] = 1
  }

  return new Trajectory(30, jointNames, jointPos, basePoseW, baseQuatW)
}

describe('Trajectory', () => {
  it('should create empty trajectory', () => {
    const t = Trajectory.empty()
    expect(t.frameCount).toBe(0)
    expect(t.jointCount).toBe(0)
  })

  it('should roundtrip JSON', () => {
    const t = makeTrajectory(5, 2)
    const json = t.toJSON()
    expect(json.framerate).toBe(30)
    expect(json.joint_names.length).toBe(2)
    expect(json.joint_pos.length).toBe(5)

    const t2 = Trajectory.fromJSON(json)
    expect(t2.framerate).toBe(t.framerate)
    expect(t2.frameCount).toBe(t.frameCount)
    expect(t2.jointCount).toBe(t.jointCount)
    for (let i = 0; i < t.jointPos.length; i++) {
      expect(t2.jointPos[i]).toBeCloseTo(t.jointPos[i])
    }
  })

  it('should get and set frame', () => {
    const t = makeTrajectory(5, 2)
    t.setJointValue(2, 0, 0.5)
    const frame = t.getFrame(2)
    expect(frame.jointPos[0]).toBeCloseTo(0.5)
    expect(frame.basePoseW[0]).toBeCloseTo(0.02)
  })

  it('should set base pose', () => {
    const t = makeTrajectory(5, 1)
    t.setBasePose(1, new Float32Array([1, 2, 3]), new Float32Array([0, 0, 0, 1]))
    const frame = t.getFrame(1)
    expect(frame.basePoseW[0]).toBeCloseTo(1)
    expect(frame.basePoseW[1]).toBeCloseTo(2)
    expect(frame.basePoseW[2]).toBeCloseTo(3)
  })

  it('should smooth range with keyframes', () => {
    const t = makeTrajectory(10, 1)
    t.insertKeyframe(0)
    t.insertKeyframe(5)
    t.insertKeyframe(9)
    t.setJointValue(0, 0, 0)
    t.setJointValue(5, 0, 1.57)
    t.setJointValue(9, 0, 0)

    const channel: ChannelKind = { kind: 'joint', index: 0 }
    t.smoothRange(0, 9, channel)

    for (let f = 0; f < 10; f++) {
      const v = t.jointPos[f]
      expect(isNaN(v)).toBe(false)
      expect(isFinite(v)).toBe(true)
    }

    expect(t.jointPos[0]).toBeCloseTo(0)
    expect(t.jointPos[9]).toBeCloseTo(0)
    // keyframe anchor preserved
    expect(t.jointPos[5]).toBeCloseTo(1.57)
  })

  it('should remove high-frequency jitter but keep the low-frequency trend', () => {
    const t = makeTrajectory(60, 1)
    for (let f = 0; f < 60; f++) {
      // linear trend + frame-to-frame (Nyquist) jitter
      t.setJointValue(f, 0, f * 0.01 + (f % 2 === 0 ? 0.1 : -0.1))
    }

    const channel: ChannelKind = { kind: 'joint', index: 0 }
    t.smoothRange(0, 59, channel)

    // away from the tapered edges the jitter is gone and the trend is intact
    for (let f = 8; f < 52; f++) {
      expect(t.jointPos[f]).toBeCloseTo(f * 0.01, 2)
    }
  })

  it('should preserve the segment shape instead of interpolating between endpoints', () => {
    const t = makeTrajectory(10, 1)
    t.setJointValue(0, 0, 0)
    t.setJointValue(9, 0, 1)
    for (let f = 1; f < 9; f++) t.setJointValue(f, 0, 42) // constant interior offset

    const channel: ChannelKind = { kind: 'joint', index: 0 }
    t.smoothRange(0, 9, channel)

    expect(t.jointPos[0]).toBeCloseTo(0)
    expect(t.jointPos[9]).toBeCloseTo(1)
    // interior stays near its original value (42) — the old buggy behavior
    // replaced it with a start-to-end interpolation (~0.44 at frame 4)
    expect(t.jointPos[4]).toBeGreaterThan(40)
  })

  it('should only smooth the selected segment and channel', () => {
    const t = makeTrajectory(20, 2)
    for (let f = 0; f < 20; f++) {
      t.setJointValue(f, 0, f % 2 === 0 ? 1 : -1) // jitter on joint 0
      t.setJointValue(f, 1, f * 0.05)             // reference data on joint 1
    }
    const joint0Before = Array.from({ length: 20 }, (_, f) => t.jointPos[f * 2])
    const joint1Before = Array.from({ length: 20 }, (_, f) => t.jointPos[f * 2 + 1])

    t.smoothRange(2, 17, { kind: 'joint', index: 0 })

    // frames outside the segment and the segment endpoints are untouched
    for (const f of [0, 1, 2, 17, 18, 19]) {
      expect(t.jointPos[f * 2]).toBeCloseTo(joint0Before[f])
    }
    // fully-smoothed interior (past the edge taper): jitter essentially gone
    expect(Math.abs(t.jointPos[9 * 2])).toBeLessThan(0.05)
    expect(Math.abs(t.jointPos[10 * 2])).toBeLessThan(0.05)
    // the other channel is untouched everywhere
    for (let f = 0; f < 20; f++) {
      expect(t.jointPos[f * 2 + 1]).toBeCloseTo(joint1Before[f])
    }
  })

  it('should keep unit quaternions when smoothing base orientation', () => {
    const t = makeTrajectory(10, 1)
    for (let f = 0; f < 10; f++) {
      // alternate hemispheres to test continuity handling
      const s = f % 2 === 0 ? 1 : -1
      t.setBasePose(f, new Float32Array([0, 0, 1]), new Float32Array([s, 0, 0, 0]))
    }
    const channel: ChannelKind = { kind: 'baseQuat', axis: 2 }
    t.smoothRange(0, 9, channel)
    for (let f = 0; f < 10; f++) {
      const q = t.getFrame(f).baseQuatW
      const n = Math.hypot(q[0], q[1], q[2], q[3])
      expect(n).toBeCloseTo(1, 3)
    }
  })

  it('should derive frame count from base data when there are no joints', () => {
    const t = new Trajectory(
      30,
      [],
      new Float32Array(0),
      new Float32Array([0, 0, 1, 1, 0, 1]),
      new Float32Array([1, 0, 0, 0, 1, 0, 0, 0]),
    )
    expect(t.frameCount).toBe(2)
    expect(t.jointCount).toBe(0)
  })

  it('should slice a frame range and remap keyframes', () => {
    const t = makeTrajectory(10, 2)
    t.insertKeyframe(3)
    t.insertKeyframe(7)
    t.insertKeyframe(9)

    const sliced = t.slice(3, 7)
    expect(sliced.framerate).toBe(30)
    expect(sliced.frameCount).toBe(5)
    expect(sliced.jointCount).toBe(2)
    // Source frame 3 becomes slice frame 0; source frame 7 becomes slice frame 4.
    expect(sliced.getChannelValue(0, { kind: 'joint', index: 0 })).toBeCloseTo(0.3)
    expect(sliced.getChannelValue(4, { kind: 'joint', index: 0 })).toBeCloseTo(0.7)
    expect(sliced.getChannelValue(0, { kind: 'basePos', axis: 0 })).toBeCloseTo(0.03)
    expect(sliced.hasKeyframe(0)).toBe(true)
    expect(sliced.hasKeyframe(4)).toBe(true)
    // A keyframe outside the range is dropped.
    expect(sliced.hasKeyframe(6)).toBe(false)
  })

  it('should slice base-only trajectories and normalize reversed ranges', () => {
    const t = new Trajectory(
      30,
      [],
      new Float32Array(0),
      new Float32Array([0, 0, 1, 1, 0, 1, 2, 0, 1, 3, 0, 1]),
      new Float32Array([1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0]),
    )
    const sliced = t.slice(3, 1)
    expect(sliced.frameCount).toBe(3)
    expect(sliced.jointCount).toBe(0)
    expect(sliced.basePoseW[0]).toBeCloseTo(1)
    expect(sliced.basePoseW[6]).toBeCloseTo(3)
  })

  it('should set a single channel value', () => {
    const t = makeTrajectory(5, 2)
    t.setChannelValue(2, { kind: 'joint', index: 1 }, 0.75)
    expect(t.jointPos[2 * 2 + 1]).toBeCloseTo(0.75)
    t.setChannelValue(2, { kind: 'basePos', axis: 2 }, 1.5)
    expect(t.basePoseW[2 * 3 + 2]).toBeCloseTo(1.5)
  })

  it('should fill only the selected channel over the range', () => {
    const t = makeTrajectory(5, 2)
    t.fillChannelRange(1, 3, { kind: 'joint', index: 0 }, 9.99)

    for (let f = 1; f <= 3; f++) {
      expect(t.jointPos[f * 2]).toBeCloseTo(9.99)
      // other channels untouched
      expect(t.jointPos[f * 2 + 1]).toBeCloseTo(f * 0.1 + 0.01)
      expect(t.basePoseW[f * 3]).toBeCloseTo(f * 0.01)
    }
    // frames outside the range untouched
    expect(t.jointPos[0]).toBeCloseTo(0)
    expect(t.jointPos[4 * 2]).toBeCloseTo(0.4)
  })

  it('should fill one base-orientation axis while preserving the others', () => {
    const t = makeTrajectory(4, 1)
    t.setQuatEuler(2, 0.3, -0.2, 0.1)
    t.fillChannelRange(1, 2, { kind: 'baseQuat', axis: 1 }, 0.5)

    for (const f of [1, 2]) {
      const [roll, pitch, yaw] = t.getQuatEuler(f)
      expect(pitch).toBeCloseTo(0.5)
      // roll/yaw keep their per-frame values
      expect(roll).toBeCloseTo(f === 2 ? 0.3 : 0)
      expect(yaw).toBeCloseTo(f === 2 ? 0.1 : 0)
      const q = t.getFrame(f).baseQuatW
      expect(Math.hypot(q[0], q[1], q[2], q[3])).toBeCloseTo(1)
    }
  })

  it('should linearly interpolate only the selected channel between endpoints', () => {
    const t = makeTrajectory(5, 2)
    t.setJointValue(0, 0, 1)
    t.setJointValue(4, 0, 3)
    for (let frame = 1; frame < 4; frame++) t.setJointValue(frame, 0, 99)

    t.interpolateChannelRange(0, 4, { kind: 'joint', index: 0 })

    expect(Array.from(t.getChannelValues({ kind: 'joint', index: 0 }))).toEqual([1, 1.5, 2, 2.5, 3])
    for (let frame = 0; frame < 5; frame++) {
      expect(t.getChannelValue(frame, { kind: 'joint', index: 1 })).toBeCloseTo(frame * 0.1 + 0.01)
    }
  })

  it('should interpolate a range selected from right to left', () => {
    const t = makeTrajectory(5, 1)
    t.setChannelValue(1, { kind: 'basePos', axis: 2 }, 1)
    t.setChannelValue(3, { kind: 'basePos', axis: 2 }, 3)
    t.setChannelValue(2, { kind: 'basePos', axis: 2 }, 99)

    t.interpolateChannelRange(3, 1, { kind: 'basePos', axis: 2 })

    expect(t.getChannelValue(2, { kind: 'basePos', axis: 2 })).toBeCloseTo(2)
  })

  it('should preserve keyframes', () => {
    const t = makeTrajectory(5, 1)
    t.insertKeyframe(2)
    expect(t.hasKeyframe(2)).toBe(true)
    expect(t.hasKeyframe(0)).toBe(false)
    t.removeKeyframe(2)
    expect(t.hasKeyframe(2)).toBe(false)
  })

  it('should translate the whole base sequence without touching joints or keyframes', () => {
    const t = makeTrajectory(5, 2)
    t.insertKeyframe(3)
    const jointsBefore = Array.from(t.jointPos)
    const quatsBefore = Array.from(t.baseQuatW)

    t.transformBase(1, -0.5, 2, 0, 0, 0, [0, 0, 1])

    for (let f = 0; f < 5; f++) {
      expect(t.basePoseW[f * 3]).toBeCloseTo(f * 0.01 + 1)
      expect(t.basePoseW[f * 3 + 1]).toBeCloseTo(-0.5)
      expect(t.basePoseW[f * 3 + 2]).toBeCloseTo(3)
    }
    // identity rotation leaves the orientations intact
    expect(Array.from(t.baseQuatW)).toEqual(quatsBefore)
    // joints and keyframes are untouched
    expect(Array.from(t.jointPos)).toEqual(jointsBefore)
    expect(t.hasKeyframe(3)).toBe(true)
  })

  it('should rotate positions about the origin and premultiply orientations', () => {
    const t = makeTrajectory(3, 1)
    t.setBasePose(0, [1, 0, 0], [1, 0, 0, 0])
    t.setBasePose(1, [2, 0, 0], [1, 0, 0, 0])
    t.setBasePose(2, [0, 2, 0], [1, 0, 0, 0])

    // yaw by 90 degrees about the world origin
    t.transformBase(0, 0, 0, 0, 0, Math.PI / 2, [0, 0, 0])

    // (1,0,0) -> (0,1,0); (2,0,0) -> (0,2,0); (0,2,0) -> (-2,0,0)
    expect(t.basePoseW[0]).toBeCloseTo(0)
    expect(t.basePoseW[1]).toBeCloseTo(1)
    expect(t.basePoseW[3]).toBeCloseTo(0)
    expect(t.basePoseW[4]).toBeCloseTo(2)
    expect(t.basePoseW[6]).toBeCloseTo(-2)
    expect(t.basePoseW[7]).toBeCloseTo(0)
    // identity orientations rotate to a 90-degree yaw quaternion (w,z) = (√2/2, √2/2)
    for (let f = 0; f < 3; f++) {
      const q = t.getFrame(f).baseQuatW
      expect(q[0]).toBeCloseTo(Math.SQRT1_2, 5)
      expect(q[3]).toBeCloseTo(Math.SQRT1_2, 5)
      expect(Math.hypot(q[0], q[1], q[2], q[3])).toBeCloseTo(1)
    }
  })

  it('should keep orientations unit and compose with existing base orientation', () => {
    const t = makeTrajectory(2, 1)
    t.setBasePose(0, [0, 0, 0], [Math.SQRT1_2, 0, 0, Math.SQRT1_2]) // yaw 90 deg
    t.transformBase(0, 0, 0, 0, 0, Math.PI / 2, [0, 0, 0])
    // 90 + 90 = 180 deg yaw -> (w,z) = (0,1)
    const [roll, pitch, yaw] = t.getQuatEuler(0)
    expect(roll).toBeCloseTo(0, 5)
    expect(pitch).toBeCloseTo(0, 5)
    expect(yaw).toBeCloseTo(Math.PI, 5)
    const q = t.getFrame(0).baseQuatW
    expect(Math.hypot(q[0], q[1], q[2], q[3])).toBeCloseTo(1)
  })

  it('should be a no-op with an identity transform and on an empty trajectory', () => {
    const t = makeTrajectory(3, 1)
    const posBefore = Array.from(t.basePoseW)
    const quatBefore = Array.from(t.baseQuatW)
    t.transformBase(0, 0, 0, 0, 0, 0, [0, 0, 1])
    expect(Array.from(t.basePoseW)).toEqual(posBefore)
    expect(Array.from(t.baseQuatW)).toEqual(quatBefore)

    const empty = Trajectory.empty()
    empty.transformBase(1, 0, 0, 0, 0, 0, [0, 0, 0])
    expect(empty.frameCount).toBe(0)
  })

  it('should copy base arrays from another trajectory, leaving joints intact', () => {
    const t = makeTrajectory(4, 2)
    const source = makeTrajectory(4, 2)
    source.setBasePose(1, [9, 8, 7], [1, 0, 0, 0])
    const jointsBefore = Array.from(t.jointPos)
    t.copyBaseFrom(source)
    expect(t.basePoseW[3]).toBeCloseTo(9)
    expect(t.basePoseW[4]).toBeCloseTo(8)
    expect(t.basePoseW[5]).toBeCloseTo(7)
    expect(Array.from(t.jointPos)).toEqual(jointsBefore)
  })

  it('should preserve embedded object trajectory fields across fromJSON, clone, slice, and toJSON', () => {
    const base = makeTrajectory(4, 2).toJSON()
    const withObj = {
      ...base,
      object_names: ['crate', 'chair'],
      object_pos_w: [
        [[1, 2, 3], [4, 5, 6]],
        [[1.1, 2.1, 3.1], [4.1, 5.1, 6.1]],
        [[1.2, 2.2, 3.2], [4.2, 5.2, 6.2]],
        [[1.3, 2.3, 3.3], [4.3, 5.3, 6.3]],
      ],
      object_quat_w: [
        [[1, 0, 0, 0], [1, 0, 0, 0]],
        [[1, 0, 0, 0], [1, 0, 0, 0]],
        [[1, 0, 0, 0], [1, 0, 0, 0]],
        [[1, 0, 0, 0], [1, 0, 0, 0]],
      ],
    }

    const t = Trajectory.fromJSON(withObj)
    expect(t.objectTrajectory?.object_names).toEqual(['crate', 'chair'])
    expect(t.toJSON().object_pos_w).toEqual(withObj.object_pos_w)
    expect(t.clone().toJSON().object_quat_w).toEqual(withObj.object_quat_w)

    const sliced = t.slice(1, 2).toJSON()
    expect(sliced.object_names).toEqual(['crate', 'chair'])
    expect(sliced.object_pos_w).toEqual(withObj.object_pos_w.slice(1, 3))
    expect(sliced.object_quat_w).toEqual(withObj.object_quat_w.slice(1, 3))
  })
})
