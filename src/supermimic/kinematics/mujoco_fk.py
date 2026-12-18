"""Differentiable batched forward kinematics for arbitrary MuJoCo trees."""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np
import torch

from supermimic.kinematics.rotations import (
    quat_apply,
    quat_from_angle_axis,
    quat_mul,
    quat_normalize,
)


@dataclass(frozen=True)
class _Link:
    body_id: int
    parent: int
    joint_type: int
    qpos_adr: int
    dof_adr: int


class MuJoCoKinematics:
    """FK for a single free-root MuJoCo tree with fixed and hinge bodies."""

    def __init__(self, model: mujoco.MjModel, device="cpu", dtype=torch.float32):
        self.device, self.dtype = torch.device(device), dtype
        self.nbody, self.nq, self.nv = model.nbody - 1, model.nq, model.nv
        self.body_names = [
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i) for i in range(1, model.nbody)
        ]
        self.joint_names = [
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(1, model.njnt)
        ]
        links = []
        for b in range(1, model.nbody):
            parent = int(model.body_parentid[b])
            p = -1 if parent == 0 else parent - 1
            n = int(model.body_jntnum[b])
            if n == 0:
                links.append(_Link(b, p, -1, -1, -1))
                continue
            if n != 1:
                raise ValueError(f"body {b} has {n} joints; expected <=1")
            j = int(model.body_jntadr[b])
            jt = int(model.jnt_type[j])
            if jt not in (mujoco.mjtJoint.mjJNT_FREE, mujoco.mjtJoint.mjJNT_HINGE):
                raise ValueError(f"unsupported joint type {jt}")
            links.append(_Link(b, p, jt, int(model.jnt_qposadr[j]), int(model.jnt_dofadr[j])))
        roots = [
            i
            for i, l in enumerate(links)
            if l.parent < 0 and l.joint_type == mujoco.mjtJoint.mjJNT_FREE
        ]
        if roots != [0] or any(l.parent < 0 for l in links[1:]):
            raise ValueError("model must be one tree whose first body is the free root")
        self.links = links
        t = lambda x: torch.as_tensor(np.asarray(x), dtype=dtype, device=self.device)
        self.body_pos = t(model.body_pos[1:])
        self.body_quat = t(model.body_quat[1:])
        jp = np.zeros((self.nbody, 3))
        ja = np.zeros((self.nbody, 3))
        q0 = np.zeros(self.nbody)
        for i, l in enumerate(links):
            if l.joint_type == mujoco.mjtJoint.mjJNT_HINGE:
                j = int(model.body_jntadr[l.body_id])
                jp[i] = model.jnt_pos[j]
                ja[i] = model.jnt_axis[j]
                q0[i] = model.qpos0[l.qpos_adr]
        self.jnt_pos = t(jp)
        self.jnt_axis = t(ja)
        self.qpos0 = t(q0)
        self.hinge_body_idx = [
            i for i, l in enumerate(links) if l.joint_type == mujoco.mjtJoint.mjJNT_HINGE
        ]

    def body_index(self, name):
        return self.body_names.index(name)

    def body_indices(self, names):
        return torch.tensor(
            [self.body_index(n) for n in names], dtype=torch.long, device=self.device
        )

    def forward(self, qpos, qvel=None):
        batch = qpos.shape[:-1]
        pos = [None] * self.nbody
        quat = [None] * self.nbody
        lin = [None] * self.nbody
        ang = [None] * self.nbody
        pos[0] = qpos[..., 0:3]
        quat[0] = quat_normalize(qpos[..., 3:7])
        vel = qvel is not None
        if vel:
            lin[0] = qvel[..., 0:3]
            ang[0] = quat_apply(quat[0], qvel[..., 3:6])
        for i in range(1, self.nbody):
            l = self.links[i]
            p = l.parent
            pq = quat[p]
            pp = pos[p]
            bpos = pp + quat_apply(pq, self.body_pos[i].expand(*batch, 3))
            bquat = quat_mul(pq, self.body_quat[i].expand(*batch, 4))
            if l.joint_type == mujoco.mjtJoint.mjJNT_HINGE:
                anchor = bpos + quat_apply(bquat, self.jnt_pos[i].expand(*batch, 3))
                axis = quat_apply(bquat, self.jnt_axis[i].expand(*batch, 3))
                qloc = quat_from_angle_axis(
                    qpos[..., l.qpos_adr] - self.qpos0[i], self.jnt_axis[i].expand(*batch, 3)
                )
                bquat = quat_mul(bquat, qloc)
                bpos = anchor - quat_apply(bquat, self.jnt_pos[i].expand(*batch, 3))
                if vel:
                    wj = axis * qvel[..., l.dof_adr, None]
                    ang[i] = ang[p] + wj
                    lin[i] = (
                        lin[p]
                        + torch.cross(ang[p], bpos - pp, dim=-1)
                        + torch.cross(wj, bpos - anchor, dim=-1)
                    )
            elif vel:
                ang[i] = ang[p]
                lin[i] = lin[p] + torch.cross(ang[p], bpos - pp, dim=-1)
            pos[i], quat[i] = bpos, bquat
        out = {"pos": torch.stack(pos, -2), "quat": torch.stack(quat, -2)}
        if vel:
            out.update(lin_vel=torch.stack(lin, -2), ang_vel=torch.stack(ang, -2))
        return out

    __call__ = forward
