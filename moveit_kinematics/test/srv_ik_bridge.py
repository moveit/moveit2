#!/usr/bin/env python3
# Software License Agreement (BSD License)
#
# Copyright (c) 2026, MoveIt contributors
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Standalone GetPositionIK service for srv_kinematics_plugin/SrvKinematicsPlugin.

Serves moveit_msgs/srv/GetPositionIK for a single serial chain described by the
URDF in the robot_description parameter (or a URDF file). Depends only on the
Python standard library, NumPy and ROS 2 (rclpy, moveit_msgs).

Poses must be expressed in the chain base frame: requests whose
pose_stamped.header.frame_id is neither empty nor the base link (a leading '/'
is ignored, like KinematicsBase does) fail with FRAME_TRANSFORM_FAILURE.
Requests with constraints fail closed with GOAL_CONSTRAINTS_VIOLATED because
this service has no planning scene to evaluate them against. avoid_collisions
is accepted but ignored (with a warning): SrvKinematicsPlugin hardcodes it to
true in every request, and in the MoveIt pipeline the collision check runs on
the caller side through the solution callback of searchPositionIK().

Example:
  ros2 run ... srv_ik_bridge.py --ros-args -p service_name:=/srv_ik \\
      -p base_link:=panda_link0 -p tip_link:=panda_link8 \\
      -p robot_description:="$(cat panda.urdf)"
"""

import argparse
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

# moveit_msgs/msg/MoveItErrorCodes values used by this service
SUCCESS = 1
TIMED_OUT = -6
GOAL_CONSTRAINTS_VIOLATED = -14
INVALID_ROBOT_STATE = -17
INVALID_LINK_NAME = -18
FRAME_TRANSFORM_FAILURE = -21
GOAL_STATE_INVALID = -27
NO_IK_SOLUTION = -31

MOVABLE = ("revolute", "continuous", "prismatic")


# --------------------------------------------------------------------------- URDF
def _floats(text, default):
    if text is None:
        return np.array(default, dtype=float)
    return np.array([float(v) for v in text.split()], dtype=float)


def rpy_to_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (
        np.cos(r),
        np.sin(r),
        np.cos(p),
        np.sin(p),
        np.cos(y),
        np.sin(y),
    )
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def axis_angle_to_matrix(axis, angle):
    x, y, z = axis
    c, s, t = np.cos(angle), np.sin(angle), 1.0 - np.cos(angle)
    return np.array(
        [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ]
    )


def quat_xyzw_to_matrix(q):
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    if not np.isfinite(n) or n < 1e-12:
        raise ValueError(f"invalid orientation quaternion {q.tolist()}")
    x, y, z, w = q / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def rotation_error(r_target, r_current):
    """Rotation vector (in the base frame) taking r_current to r_target."""
    r = r_target @ r_current.T
    cos_t = np.clip((np.trace(r) - 1.0) / 2.0, -1.0, 1.0)
    v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    sin_t = 0.5 * np.linalg.norm(v)
    angle = np.arctan2(sin_t, cos_t)
    if sin_t > 1e-9:
        return v * (angle / (2.0 * sin_t))
    if cos_t > 0:
        return 0.5 * v
    # angle ~ pi: axis from the symmetric part
    w, vec = np.linalg.eigh((r + np.eye(3)) / 2.0)
    axis = vec[:, np.argmax(w)]
    if np.dot(axis, v) < 0:
        axis = -axis
    return axis * angle


class Chain:
    """Serial kinematic chain extracted from a URDF string."""

    def __init__(self, urdf, base_link=None, tip_link=None):
        root = ET.fromstring(urdf)
        links, child_links = set(), set()
        for link in root.findall("link"):
            links.add(link.get("name"))
        by_child, by_name = {}, {}
        for j in root.findall("joint"):
            parent = j.find("parent").get("link")
            child = j.find("child").get("link")
            origin = j.find("origin")
            xyz = _floats(origin.get("xyz") if origin is not None else None, [0, 0, 0])
            rpy = _floats(origin.get("rpy") if origin is not None else None, [0, 0, 0])
            axis_el = j.find("axis")
            axis = _floats(
                axis_el.get("xyz") if axis_el is not None else None, [1, 0, 0]
            )
            norm = np.linalg.norm(axis)
            axis = axis / norm if norm > 1e-12 else np.array([1.0, 0.0, 0.0])
            lim = j.find("limit")
            jtype = j.get("type")
            if jtype == "continuous" or lim is None:
                lower, upper = -np.inf, np.inf
            else:
                lower = float(lim.get("lower", "-inf"))
                upper = float(lim.get("upper", "inf"))
            mimic = j.find("mimic")
            by_child[child] = dict(
                name=j.get("name"),
                type=jtype,
                parent=parent,
                child=child,
                origin_xyz=xyz,
                origin_rot=rpy_to_matrix(rpy),
                axis=axis,
                lower=lower,
                upper=upper,
                mimic=(
                    None
                    if mimic is None
                    else (
                        mimic.get("joint"),
                        float(mimic.get("multiplier", 1.0)),
                        float(mimic.get("offset", 0.0)),
                    )
                ),
            )
            by_name[j.get("name")] = by_child[child]
            child_links.add(child)
        if base_link is None:
            roots = sorted(links - child_links)
            if len(roots) != 1:
                raise ValueError("cannot infer base link")
            base_link = roots[0]
        if tip_link is None:
            parents = {j["parent"] for j in by_child.values()}
            leaves = sorted(links - parents)
            if len(leaves) != 1:
                raise ValueError("cannot infer tip link")
            tip_link = leaves[0]
        if base_link not in links or tip_link not in links:
            raise ValueError(f"unknown link in chain {base_link} -> {tip_link}")
        path, link = [], tip_link
        while link != base_link:
            if link not in by_child:
                raise ValueError(f"no chain from {base_link} to {tip_link}")
            path.append(by_child[link])
            link = by_child[link]["parent"]
        path.reverse()
        for s in path:
            if s["type"] not in MOVABLE and s["type"] != "fixed":
                raise ValueError(f"unsupported joint type {s['type']}")
        self.base_link, self.tip_link = base_link, tip_link
        self.segments = path
        self.joint_names = [
            s["name"] for s in path if s["type"] in MOVABLE and s["mimic"] is None
        ]
        index = {n: i for i, n in enumerate(self.joint_names)}
        self._index = index
        lower = np.array([s["lower"] for s in path if s["name"] in index], dtype=float)
        upper = np.array([s["upper"] for s in path if s["name"] in index], dtype=float)
        # Resolve every mimic joint on the path to an independent chain joint
        # (following chained mimics) and fold its limits into that joint's bounds,
        # so solutions never drive a mimic joint outside its own limits.
        self._mimic = {}
        for s in path:
            if s["type"] not in MOVABLE or s["mimic"] is None:
                continue
            idx, mult, off = self._resolve_mimic(s, by_name, index)
            self._mimic[s["name"]] = (idx, mult, off)
            lo, hi = s["lower"], s["upper"]
            if mult == 0.0:
                if not lo <= off <= hi:
                    raise ValueError(
                        f"mimic joint {s['name']} is fixed at {off}, outside its limits"
                    )
                continue
            qa, qb = (lo - off) / mult, (hi - off) / mult
            if mult < 0.0:
                qa, qb = qb, qa
            lower[idx] = max(lower[idx], qa)
            upper[idx] = min(upper[idx], qb)
        if np.any(lower > upper):
            bad = [self.joint_names[i] for i in np.nonzero(lower > upper)[0]]
            raise ValueError(
                f"inconsistent joint limits after applying mimic limits: {bad}"
            )
        self.lower, self.upper = lower, upper
        self._prepare()

    @staticmethod
    def _resolve_mimic(seg, by_name, index):
        """Resolve a (possibly chained) mimic to (index, multiplier, offset) of an independent chain joint."""
        mult, off = 1.0, 0.0
        src, seen = seg, {seg["name"]}
        while src["mimic"] is not None:
            src_name, m, b = src["mimic"]
            off += mult * b
            mult *= m
            if src_name in seen:
                raise ValueError(f"mimic cycle at joint {seg['name']}")
            seen.add(src_name)
            if src_name not in by_name:
                raise ValueError(f"joint {seg['name']} mimics unknown joint {src_name}")
            src = by_name[src_name]
        if src["name"] not in index:
            raise ValueError(
                f"joint {seg['name']} mimics {src['name']}, which is not an independent chain joint"
            )
        return index[src["name"]], mult, off

    @property
    def dof(self):
        return len(self.joint_names)

    def _prepare(self):
        """Flatten segments into arrays for a fast forward-kinematics loop."""
        self._segs = []
        for s in self.segments:
            if s["type"] == "fixed":
                kind, idx, mult, off = 0, -1, 0.0, 0.0
            else:
                if s["mimic"] is not None:
                    idx, mult, off = self._mimic[s["name"]]
                else:
                    idx, mult, off = self._index[s["name"]], 1.0, 0.0
                kind = 1 if s["type"] == "prismatic" else 2
            self._segs.append(
                (s["origin_xyz"], s["origin_rot"], s["axis"], kind, idx, mult, off)
            )

    def fk(self, q, jacobian=False):
        """Return (position, rotation) of tip in base; optionally the 6xN geometric Jacobian."""
        rot = _EYE
        pos = _ZERO
        cols = []
        for origin_xyz, origin_rot, axis, kind, idx, mult, off in self._segs:
            pos = pos + rot @ origin_xyz
            rot = rot @ origin_rot
            if kind == 0:
                continue
            value = mult * q[idx] + off
            a = rot @ axis
            if jacobian:
                cols.append((kind, idx, mult, a, pos))
            if kind == 1:
                pos = pos + a * value
            else:
                c, sn, t = np.cos(value), np.sin(value), 1.0 - np.cos(value)
                x, y, z = axis
                rot = rot @ np.array(
                    [
                        [t * x * x + c, t * x * y - sn * z, t * x * z + sn * y],
                        [t * x * y + sn * z, t * y * y + c, t * y * z - sn * x],
                        [t * x * z - sn * y, t * y * z + sn * x, t * z * z + c],
                    ]
                )
        if not jacobian:
            return pos, rot
        jac = np.zeros((6, self.dof))
        for kind, idx, mult, a, origin in cols:
            # d(value)/d(q[idx]) = mult, so mimic joints scale their column by it
            if kind == 1:
                jac[:3, idx] += mult * a
            else:
                d = pos - origin
                jac[0, idx] += mult * (a[1] * d[2] - a[2] * d[1])
                jac[1, idx] += mult * (a[2] * d[0] - a[0] * d[2])
                jac[2, idx] += mult * (a[0] * d[1] - a[1] * d[0])
                jac[3:, idx] += mult * a
        return pos, rot, jac


_EYE = np.eye(3)
_ZERO = np.zeros(3)


# --------------------------------------------------------------------------- IK
def solve_ik(
    chain,
    target_pos,
    target_rot,
    q_seed=None,
    timeout=0.1,
    pos_tol=1e-6,
    rot_tol=1e-5,
    max_iters=150,
    rng=None,
):
    """Damped-least-squares 6-DOF pose IK with joint-limit clamping and random restarts.

    Returns (success, q, position_error, orientation_error)."""
    rng = rng or np.random.default_rng(0)
    lo = np.where(np.isfinite(chain.lower), chain.lower, -np.pi)
    hi = np.where(np.isfinite(chain.upper), chain.upper, np.pi)
    start = time.monotonic()
    if q_seed is None:
        q_seed = np.clip(np.zeros(chain.dof), chain.lower, chain.upper)
    q_seed = np.clip(np.asarray(q_seed, dtype=float), chain.lower, chain.upper)
    best_q, best_pe, best_re, best_cost = q_seed.copy(), np.inf, np.inf, np.inf
    eye6 = np.eye(6)
    attempt = 0
    while True:
        if attempt == 0:
            q = q_seed.copy()
        elif attempt == 1:
            q = np.clip(0.5 * (lo + hi), chain.lower, chain.upper)
        elif attempt % 3 == 0 and np.isfinite(best_cost):
            # local perturbation of the best candidate so far
            q = np.clip(
                best_q + rng.normal(0.0, 0.3, chain.dof), chain.lower, chain.upper
            )
        else:
            q = rng.uniform(lo, hi)
        attempt += 1
        lam = 1e-2
        prev_cost = np.inf
        stall = 0
        for _ in range(max_iters):
            pos, rot, jac = chain.fk(q, jacobian=True)
            ep = target_pos - pos
            er = rotation_error(target_rot, rot)
            pe, re = np.linalg.norm(ep), np.linalg.norm(er)
            cost = pe + re
            if cost < best_cost:
                best_q, best_pe, best_re, best_cost = q.copy(), pe, re, cost
            if pe <= pos_tol and re <= rot_tol:
                return True, q.copy(), pe, re
            if time.monotonic() - start > timeout:
                return False, best_q, best_pe, best_re
            if prev_cost - cost < 1e-10:
                stall += 1
                if stall >= 8:
                    break
            else:
                stall = 0
            prev_cost = cost
            err = np.concatenate([ep, er])
            accepted = False
            for _trial in range(6):
                dq = jac.T @ np.linalg.solve(jac @ jac.T + (lam * lam) * eye6, err)
                step = np.max(np.abs(dq))
                if step > 0.5:
                    dq *= 0.5 / step
                q_new = np.clip(q + dq, chain.lower, chain.upper)
                pos2, rot2 = chain.fk(q_new)
                new_cost = np.linalg.norm(target_pos - pos2) + np.linalg.norm(
                    rotation_error(target_rot, rot2)
                )
                if new_cost < cost:
                    q, lam, accepted = q_new, max(lam * 0.5, 1e-6), True
                    break
                lam *= 4.0
                if np.linalg.norm(q_new - q) < 1e-14 and lam > 1e3:
                    break
            if not accepted:
                break


# --------------------------------------------------------------------------- ROS 2 node
class IKService:
    def __init__(self, node, chain, pos_tol=1e-5, rot_tol=1e-4, default_timeout=0.1):
        self.node, self.chain = node, chain
        self.pos_tol, self.rot_tol = pos_tol, rot_tol
        self.default_timeout = default_timeout
        self.calls = 0
        self.warned_avoid_collisions = False

    def _seed(self, request):
        js = request.ik_request.robot_state.joint_state
        table = dict(zip(js.name, js.position))
        if not any(n in table for n in self.chain.joint_names):
            return None, table
        return np.array([table.get(n, 0.0) for n in self.chain.joint_names]), table

    def _validate(self, ik, target_pos, quat, seed):
        """Return SUCCESS or the MoveItErrorCodes value rejecting this request."""
        link = ik.ik_link_name
        if link and link != self.chain.tip_link:
            return INVALID_LINK_NAME
        # No TF is available: accept only poses already in the chain base frame
        # (KinematicsBase strips leading '/' from frames, so do the same).
        frame = ik.pose_stamped.header.frame_id.lstrip("/")
        if frame and frame != self.chain.base_link:
            return FRAME_TRANSFORM_FAILURE
        c = ik.constraints
        if (
            c.joint_constraints
            or c.position_constraints
            or c.orientation_constraints
            or c.visibility_constraints
        ):
            # Fail closed: without a planning scene constraints cannot be checked.
            return GOAL_CONSTRAINTS_VIOLATED
        if ik.avoid_collisions and not self.warned_avoid_collisions:
            # SrvKinematicsPlugin hardcodes avoid_collisions=true; the collision
            # check runs caller-side via its solution callback, so keep solving.
            self.warned_avoid_collisions = True
            self.node.get_logger().warning(
                "avoid_collisions requested, but this service has no planning scene; "
                "solutions are only checked against joint limits"
            )
        if not (np.all(np.isfinite(target_pos)) and np.all(np.isfinite(quat))):
            return GOAL_STATE_INVALID
        if seed is not None and not np.all(np.isfinite(seed)):
            return INVALID_ROBOT_STATE
        return SUCCESS

    def handle(self, request, response):
        self.calls += 1
        ik = request.ik_request
        link = ik.ik_link_name
        q = None
        p = ik.pose_stamped.pose.position
        o = ik.pose_stamped.pose.orientation
        target_pos = np.array([p.x, p.y, p.z])
        quat = np.array([o.x, o.y, o.z, o.w])
        seed, _ = self._seed(request)
        code = self._validate(ik, target_pos, quat, seed)
        if code == SUCCESS:
            try:
                target_rot = quat_xyzw_to_matrix(quat)
            except ValueError:
                code = GOAL_STATE_INVALID
        if code == SUCCESS:
            timeout = ik.timeout.sec + ik.timeout.nanosec * 1e-9
            if timeout <= 0.0:
                timeout = self.default_timeout
            t0 = time.monotonic()
            ok, q, pe, re = solve_ik(
                self.chain,
                target_pos,
                target_rot,
                seed,
                timeout=timeout,
                pos_tol=self.pos_tol * 0.1,
                rot_tol=self.rot_tol * 0.1,
            )
            if not (ok or (pe <= self.pos_tol and re <= self.rot_tol)):
                code = NO_IK_SOLUTION
            self.node.get_logger().info(
                f"GetPositionIK #{self.calls}: link='{link}' code={code} "
                f"pos_err={pe * 1e3:.3e} mm rot_err={np.degrees(re):.3e} deg "
                f"time={(time.monotonic() - t0) * 1e3:.2f} ms"
            )
        names, positions = [], []
        if code == SUCCESS:
            names = list(self.chain.joint_names)
            positions = [float(v) for v in q]
            js = ik.robot_state.joint_state
            for n, v in zip(js.name, js.position):
                if n not in names:
                    names.append(n)
                    positions.append(float(v))
        response.solution.joint_state.name = names
        response.solution.joint_state.position = positions
        response.solution.is_diff = code != SUCCESS
        response.error_code.val = code
        if code != SUCCESS:
            self.node.get_logger().info(
                f"GetPositionIK #{self.calls}: link='{link}' code={code}"
            )
        return response


def main(argv=None):
    import rclpy
    from rclpy.node import Node
    from moveit_msgs.srv import GetPositionIK

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--urdf", default=None, help="URDF file (default: robot_description parameter)"
    )
    args, ros_args = parser.parse_known_args(argv)

    rclpy.init(args=ros_args)
    node = Node("srv_ik_bridge")
    node.declare_parameter("robot_description", "")
    node.declare_parameter("base_link", "")
    node.declare_parameter("tip_link", "")
    node.declare_parameter("service_name", "solve_ik")
    node.declare_parameter("position_tolerance", 1e-5)
    node.declare_parameter("orientation_tolerance", 1e-4)
    urdf = (
        open(args.urdf).read()
        if args.urdf
        else node.get_parameter("robot_description").value
    )
    if not urdf:
        node.get_logger().error(
            "no URDF: set --urdf or the robot_description parameter"
        )
        return 1
    chain = Chain(
        urdf,
        node.get_parameter("base_link").value or None,
        node.get_parameter("tip_link").value or None,
    )
    service_name = node.get_parameter("service_name").value
    handler = IKService(
        node,
        chain,
        node.get_parameter("position_tolerance").value,
        node.get_parameter("orientation_tolerance").value,
    )
    node.create_service(GetPositionIK, service_name, handler.handle)
    node.get_logger().info(
        f"GetPositionIK service '{service_name}' ready: {chain.base_link} -> {chain.tip_link}, "
        f"joints {chain.joint_names}"
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
