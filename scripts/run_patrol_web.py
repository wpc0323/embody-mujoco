#!/usr/bin/env python3
"""Interactive MuJoCo dashboard: dispatch LIMO to a labeled waypoint from a webpage.

Normal patrol remains in ``run_patrol.py``.  This optional entry point starts a
local HTTP control panel on 127.0.0.1 and a live MuJoCo simulation.  Type a
waypoint label/name or click a label button and the robot plans a fresh A* leg
from its current simulated pose to that point using the same MPC controller.
After arriving it stops (zero wheels) and waits for the next request.

Examples
--------
    .venv/bin/python scripts/run_patrol_web.py \
        --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml \
        --realtime-factor 0.8
    # automated headless multi-stop smoke test; exits after the last label
    .venv/bin/python scripts/run_patrol_web.py --headless \
        --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml \
        --sequence 起点 北侧走廊 --report reports/web_control_demo.json
"""
from __future__ import annotations

import base64
import json
import math
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from control.mpc_casadi import MPCController  # noqa: E402
from env.limo_env import LimoEnv  # noqa: E402
from scripts.run_patrol import (  # noqa: E402
    PatrolRunner,
    _auto_default,
    _trajectory_reference,
    build_arg_parser,
)
from utils.utils import wrap_pi  # noqa: E402


class UnknownWaypoint(LookupError):
    pass


class InteractiveControl:
    """Thread-safe bridge between the HTTP server thread and simulation thread."""

    def __init__(self, waypoints):
        self.waypoints = [dict(w) for w in waypoints]
        self._by_name = {w["name"]: w for w in self.waypoints}
        self.lock = threading.RLock()
        self.changed = threading.Condition(self.lock)
        self.revision = 0
        self.request = None
        self.closing = False
        self.status = "initializing"
        self.message = "正在初始化"
        self.current_target = None
        self.pose = None
        self.sim_time = 0.0
        self.last_result = None
        self.history = []
        self.started_wall = time.time()

    def find_waypoint(self, query):
        text = " ".join(str(query or "").split())
        if not text:
            raise ValueError("请输入过程点标签或点名（例如：起点、充电点、W1）")
        if len(text) > 64:
            raise ValueError("查询文本过长")
        key = text.casefold()
        hits = [w for w in self.waypoints
                if w["name"].casefold() == key or w["label"].casefold() == key]
        if not hits:
            labels = "、".join(f"{w['label']}（{w['name']}）" for w in self.waypoints)
            raise UnknownWaypoint(f"找不到“{text}”。已标定的标签：{labels}")
        if len(hits) > 1:
            raise ValueError(f"“{text}”同时匹配多个过程点，请先在标定页改为唯一标签")
        return dict(hits[0])

    def submit_goto(self, query):
        wp = self.find_waypoint(query)
        with self.changed:
            if self.closing:
                raise RuntimeError("会话正在关闭，不再接收指令")
            self.revision += 1
            self.request = {"action": "goto", "revision": self.revision,
                            "name": wp["name"], "label": wp["label"],
                            "query": str(query), "created_wall": time.time()}
            self.status = "queued"
            self.message = f"已接收：前往 {wp['name']}「{wp['label']}」"
            self.changed.notify_all()
            return self.snapshot()

    def submit_stop(self):
        with self.changed:
            if self.closing:
                return self.snapshot()
            self.revision += 1
            self.request = {"action": "stop", "revision": self.revision,
                            "created_wall": time.time()}
            self.status = "stopping"
            self.message = "收到停止指令：立即下发零速"
            self.changed.notify_all()
            return self.snapshot()

    def request_shutdown(self):
        with self.changed:
            if not self.closing:
                self.closing = True
                self.revision += 1
                self.request = {"action": "stop", "revision": self.revision,
                                "created_wall": time.time()}
                self.status = "closing"
                self.message = "正在关闭控制会话"
                self.changed.notify_all()
            return self.snapshot()

    def take_pending(self, handled_revision):
        with self.lock:
            req = self.request
            if req is not None and int(req["revision"]) > int(handled_revision):
                return dict(req)
            return None

    def wait_for_change(self, timeout=0.05):
        with self.changed:
            self.changed.wait(timeout)

    def supersedes(self, active_revision):
        with self.lock:
            return self.request is not None and int(self.request["revision"]) > int(active_revision)

    def is_closing(self):
        with self.lock:
            return self.closing

    def update_pose(self, pose, sim_time):
        with self.lock:
            self.pose = [float(pose[0]), float(pose[1]), float(pose[2])]
            self.sim_time = float(sim_time)

    def set_state(self, status=None, message=None, current_target=...):
        with self.changed:
            if status is not None:
                self.status = status
            if message is not None:
                self.message = message
            if current_target is not ...:
                self.current_target = current_target
            self.changed.notify_all()

    def record_result(self, result):
        with self.changed:
            self.history.append(result)
            self.last_result = result
            if result.get("superseded"):
                # A newer request already set status/message. Keep it.
                return
            if result.get("success"):
                self.status = "arrived"
                self.message = (f"已到达 {result['target']}「{result['target_label']}」："
                                f"位置误差 {result['arrival_distance_m']:.4f} m，"
                                f"航向误差 {result['heading_error_deg']:+.2f}°")
            else:
                self.status = "failed"
                self.message = f"未到达 {result['target']}「{result['target_label']}」：{result.get('failure_reason', 'unknown')}"
            self.changed.notify_all()

    def snapshot(self):
        with self.lock:
            return {
                "status": self.status,
                "message": self.message,
                "revision": self.revision,
                "closing": self.closing,
                "current_target": self.current_target,
                "pose": None if self.pose is None else list(self.pose),
                "sim_time_s": self.sim_time,
                "last_result": self.last_result,
                "history": list(self.history[-20:]),
                "waypoints": [{
                    "name": w["name"], "label": w["label"], "x": w["x"], "y": w["y"],
                    **({"kind": w["kind"]} if w.get("kind") else {}),
                    **({"clearance_m": w["clearance_m"]} if w.get("clearance_m") is not None else {}),
                } for w in self.waypoints],
            }


def _run_to_waypoint(runner, env, state, viewer, goal_wp, request, control):
    """Plan from the current pose and track one dispatched waypoint; cancellable."""
    args = runner.args
    active_rev = int(request["revision"])
    goal_name, goal_label = goal_wp["name"], goal_wp["label"]
    goal = np.array([goal_wp["x"], goal_wp["y"]], dtype=float)
    initial_pose = [float(state[0]), float(state[1]), float(state[2])]

    def result(ok, **extra):
        base = {
            "command_id": active_rev, "requested_query": request.get("query"),
            "target": goal_name, "target_label": goal_label,
            "from": initial_pose,
            "final_state": [float(state[0]), float(state[1]), float(state[2])],
            "sim_time_after_s": float(env.sim_time),
            "success": bool(ok), "superseded": False,
            "collision_steps": 0, "replans": 0,
        }
        base.update(extra)
        return base

    if viewer is not None:
        # Re-anchor wall-clock pacing after arbitrary idle periods.
        env.set_realtime_factor(args.realtime_factor)

    total_collisions = 0
    plan_count_before = runner.plan_counter

    def check_abort():
        return control.supersedes(active_rev) or control.is_closing()

    # If the robot already stands inside the braking radius of this same tag.
    dist_now = float(np.linalg.norm(goal - state[:2]))
    if dist_now <= args.arrival_radius:
        desired = float(goal_wp.get("yaw", state[2]))
        err_now = float(wrap_pi(desired - state[2]))
        if abs(err_now) > math.radians(args.max_heading_error_deg):
            # Behave like the normal controller: realign toward an explicit
            # goal yaw if one was supplied. With no explicit yaw, staying put
            # already satisfies the heading rule because err_now is zero.
            return result(False, failure_reason="already inside arrival radius but heading outside goal yaw tolerance",
                          arrival_distance_m=dist_now, heading_error_deg=math.degrees(err_now),
                          total_time_s=0.0)
        n_dwell = max(1, int(round(args.dwell / env.dt)))
        for _ in range(n_dwell):
            if check_abort():
                return result(False, superseded=True, failure_reason="superseded")
            state, collided = env.step((0.0, 0.0))
            total_collisions += int(bool(collided))
            runner.collision_free = runner.collision_free and not collided
            runner.total_collision_steps += int(bool(collided))
            control.update_pose(state, env.sim_time)
        dist_final = float(np.linalg.norm(goal - state[:2]))
        final_heading = float(goal_wp.get("yaw", state[2]))
        herr = float(wrap_pi(state[2] - final_heading))
        return result(bool(dist_final <= args.acceptance_radius), arrival_distance_m=dist_final,
                      heading_error_deg=math.degrees(herr), arrival_time_s=args.dwell,
                      total_time_s=args.dwell, reference_length_m=0.0,
                      collision_steps=total_collisions, already_at_target=True,
                      failure_reason="arrival tolerance not met" if dist_final > args.acceptance_radius else None)

    try:
        traj = runner.plan_and_trajectory(tuple(float(v) for v in state[:2]), tuple(goal))
    except RuntimeError as exc:
        return result(False, failure_reason=str(exc), collision_steps=total_collisions)

    if viewer is not None:
        for idx in range(0, len(traj.xy), max(1, int(0.06 / traj.ds))):
            p = traj.xy[idx]
            try:
                viewer.draw_point([p[0], p[1], 0.018], size=0.010,
                                  rgba=np.array([0.1, 0.55, 1.0, 1.0]))
                viewer.draw_point([p[0], p[1], 0.025], size=0.006,
                                  rgba=np.array([0.1, 0.55, 1.0, 1.0]))
            except Exception:
                break

    mpc = MPCController(
        state, np.zeros((2, args.horizon)), horizon=args.horizon,
        dt=env.dt, Q=np.diag([args.q_x, args.q_y, args.q_theta]),
        R=np.diag([args.r_v, args.r_w]), max_v=args.mpc_max_v,
        max_w=args.mpc_max_w, can_backward=False,
    )
    prev_idx = 0
    goal_tol = args.arrival_radius
    no_progress = 0.0
    seg_time = 0.0
    seg_collisions = 0
    replans = 0
    best_progress = 0.0
    arrived = False
    failure_reason = None
    arrival_dist = None
    heading_err = None
    final_heading_ref = None
    pivot_info = {"steps": 0, "time_s": 0.0, "heading_error_deg": 0.0}

    # In-place alignment with cancellation checks every physics control step.
    p_steps, p_time = 0, 0.0
    max_w = float(min(args.pivot_max_w, env.robot.max_w))
    while p_time < args.pivot_timeout:
        if check_abort():
            runner.total_collision_steps += seg_collisions
            return result(False, superseded=True, failure_reason="superseded",
                          collision_steps=total_collisions + seg_collisions,
                          replans=replans, pivot=pivot_info)
        perr = float(wrap_pi(float(traj.yaw[0]) - state[2]))
        if abs(perr) <= math.radians(args.pivot_tol_deg):
            break
        raw = math.copysign(min(max_w, args.pivot_min_w + args.pivot_kp * abs(perr)), perr)
        state, collided = env.step((0.0, raw))
        seg_collisions += int(bool(collided))
        control.update_pose(state, env.sim_time)
        p_steps += 1
        p_time += env.dt
        if viewer is not None:
            try:
                viewer.draw_point([state[0], state[1], 0.02], size=0.009,
                                  rgba=np.array([0.95, 0.15, 0.1, 1.0]))
                if viewer.is_running():
                    viewer.viewer.sync()
                else:
                    raise RuntimeError("viewer closed")
            except Exception:
                control.set_state(message="MuJoCo 窗口已关闭，仿真控制暂停")
                control.request_shutdown()
                runner.total_collision_steps += seg_collisions
                return result(False, superseded=True, failure_reason="viewer closed",
                              collision_steps=total_collisions + seg_collisions, replans=replans)
    p_err = float(math.degrees(wrap_pi(float(traj.yaw[0]) - state[2])))
    pivot_info = {"steps": int(p_steps), "time_s": float(p_time), "heading_error_deg": float(p_err)}
    seg_time += p_time
    if abs(p_err) > args.pivot_tol_deg + 0.5:
        failure_reason = "pivot timeout"

    while failure_reason is None and seg_time < args.max_segment_time:
        if check_abort():
            runner.total_collision_steps += seg_collisions
            return result(False, superseded=True, failure_reason="superseded",
                          collision_steps=total_collisions + seg_collisions,
                          replans=replans, total_time_s=seg_time, pivot=pivot_info,
                          reference_length_m=float(traj.length),
                          reference_points=int(len(traj.xy)), planning_method=traj.planning_method)
        control.update_pose(state, env.sim_time)
        idx, nearest_dist = runner._nearest_progress(traj, state[:2], prev_idx)
        prev_idx = idx
        progress_m = float(traj.arclength[idx])
        dist_goal = float(np.linalg.norm(goal - state[:2]))
        final_heading_ref = float(traj.yaw[-1])
        heading_err = float(wrap_pi(state[2] - final_heading_ref))
        if goal_wp.get("yaw") is not None:
            heading_err = float(wrap_pi(state[2] - goal_wp["yaw"]))
            final_heading_ref = float(goal_wp["yaw"])
        if dist_goal <= goal_tol and abs(heading_err) <= math.radians(args.max_heading_error_deg):
            arrived = True
            arrival_dist = dist_goal
            break

        ref, terminal = _trajectory_reference(
            traj, idx, state[2], args.speed, args.horizon, env.dt, args.w_feedforward_scale,
        )
        terminal[:2] = goal
        terminal[2] = goal_wp.get("yaw", float(traj.yaw[-1]))
        terminal[2] = float(state[2] + wrap_pi(terminal[2] - state[2]))
        v_mpc, w_mpc = mpc.step(state, ref, terminal)
        if not (np.isfinite(v_mpc) and np.isfinite(w_mpc)):
            failure_reason = "MPC returned non-finite control"
            break
        v_app = float(np.clip(v_mpc * args.v_gain, 0.0, env.robot.max_v))
        w_boost = args.w_boost * math.tanh(w_mpc / max(1e-6, args.w_boost_scale))
        w_app = float(np.clip(args.w_gain * w_mpc + w_boost, -env.robot.max_w, env.robot.max_w))
        state, collided = env.step((v_app, w_app))
        seg_time += env.dt
        seg_collisions += int(bool(collided))
        control.update_pose(state, env.sim_time)
        if args.log_commands:
            runner.commands_log.append([float(state[0]), float(state[1]), float(state[2]),
                                        float(v_mpc), float(w_mpc), v_app, w_app,
                                        float(dist_goal), "mpc"])
        if viewer is not None:
            try:
                viewer.draw_point([state[0], state[1], 0.02], size=0.009,
                                  rgba=np.array([0.95, 0.15, 0.1, 1.0]))
                if viewer.is_running():
                    viewer.viewer.sync()
                else:
                    raise RuntimeError("viewer closed")
            except Exception:
                runner.total_collision_steps += seg_collisions
                control.request_shutdown()
                return result(False, superseded=True, failure_reason="viewer closed",
                              collision_steps=total_collisions + seg_collisions,
                              replans=replans, total_time_s=seg_time, pivot=pivot_info)
        if progress_m > best_progress + 0.04:
            best_progress = progress_m
            no_progress = 0.0
        else:
            no_progress += env.dt

        bad_tracking = nearest_dist > args.max_deviation_m
        stalled = no_progress >= args.stuck_timeout and dist_goal > goal_tol * 0.6
        if (stalled or bad_tracking) and seg_time < args.max_segment_time:
            replans += 1
            if replans > args.max_replans:
                failure_reason = "stuck/off-path after repeated replans"
                break
            try:
                traj = runner.plan_and_trajectory(tuple(float(v) for v in state[:2]), tuple(goal))
            except RuntimeError as exc:
                failure_reason = str(exc)
                break
            # Reset local progress and optimizer at measured state.
            prev_idx, best_progress, no_progress = 0, 0.0, 0.0
            mpc = MPCController(
                state, np.zeros((2, args.horizon)), horizon=args.horizon,
                dt=env.dt, Q=np.diag([args.q_x, args.q_y, args.q_theta]),
                R=np.diag([args.r_v, args.r_w]), max_v=args.mpc_max_v,
                max_w=args.mpc_max_w, can_backward=False,
            )
            continue
        if seg_collisions > 0:
            failure_reason = "collision with ob_* geometry"
            break
        if seg_time >= args.max_segment_time:
            failure_reason = f"segment timeout ({args.max_segment_time:.1f}s)"
            break

    if arrived:
        n_dwell = max(1, int(round(args.dwell / env.dt)))
        for _ in range(n_dwell):
            if check_abort():
                runner.total_collision_steps += seg_collisions
                return result(False, superseded=True, failure_reason="superseded",
                              collision_steps=total_collisions + seg_collisions,
                              replans=replans, total_time_s=seg_time, pivot=pivot_info)
            state, collided = env.step((0.0, 0.0))
            seg_collisions += int(bool(collided))
            control.update_pose(state, env.sim_time)
            if viewer is not None:
                try:
                    if viewer.is_running():
                        viewer.viewer.sync()
                    else:
                        raise RuntimeError("viewer closed")
                except Exception:
                    control.request_shutdown()
                    break
        arrival_dist = float(np.linalg.norm(goal - state[:2]))
        heading_ref = float(goal_wp.get("yaw", final_heading_ref if final_heading_ref is not None else traj.yaw[-1]))
        heading_err = float(wrap_pi(state[2] - heading_ref))
        ok = bool(arrival_dist <= args.acceptance_radius
                  and abs(heading_err) <= math.radians(args.max_heading_error_deg))
        if not ok:
            failure_reason = "arrival tolerance not met"
    else:
        ok = False

    runner.total_collision_steps += seg_collisions
    if seg_collisions:
        runner.collision_free = False
    return result(
        ok, arrival_distance_m=float(arrival_dist if arrival_dist is not None else np.linalg.norm(goal - state[:2])),
        heading_error_deg=None if heading_err is None else float(math.degrees(heading_err)),
        arrival_time_s=float(seg_time), total_time_s=float(seg_time + args.dwell if ok else seg_time),
        reference_length_m=float(traj.length), reference_points=int(len(traj.xy)),
        planned_astar_points=int(traj.raw_points), planning_method=traj.planning_method,
        astar_grid=getattr(traj, "planning_grid", "base"),
        replans=int(replans), collision_steps=int(seg_collisions), pivot=pivot_info,
        failure_reason=failure_reason, planned_steps=int(runner.plan_counter - plan_count_before),
    )


DASHBOARD_HTML = r"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>LIMO 标签导航控制台</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#0f151d;color:#e7edf4;font:14px/1.55 system-ui,"Microsoft YaHei",sans-serif}
header{padding:14px 20px;background:#152231;border-bottom:1px solid #2b4054;display:flex;align-items:center;gap:14px;flex-wrap:wrap}
header h1{font-size:19px;margin:0}header .sub{color:#93a6b8;font-size:12px}
main{display:flex;gap:18px;padding:16px;flex-wrap:wrap;align-items:flex-start}.left{flex:1 1 560px;max-width:900px}.right{flex:1 1 360px;max-width:560px;display:flex;flex-direction:column;gap:12px}
.card{background:#17212d;border:1px solid #2b3d50;border-radius:10px;padding:12px 14px}
h2{font-size:14px;margin:0 0 8px;color:#bcd0e4;letter-spacing:.02em}
canvas{width:100%;height:auto;display:block;background:#1b2733;border:1px solid #304459;border-radius:8px}
.bar{display:flex;gap:8px;margin:9px 0;align-items:center}.bar input{flex:1;background:#0b131c;border:1px solid #3e566e;color:#eef4fa;border-radius:7px;padding:10px 12px;font-size:14px}
.bar input:focus{outline:2px solid #2d9cdb;border-color:#2d9cdb}
button{border:0;border-radius:7px;padding:9px 13px;font-weight:650;font-size:13px;cursor:pointer;color:#fff}
button.primary{background:#1d8fcf}button.primary:hover{background:#2a9fe0}button.stop{background:#a63c3c}button.stop:hover{background:#c44b4b}
button:disabled{opacity:.5;cursor:not-allowed}
.ways{display:flex;flex-wrap:wrap;gap:8px}.way{background:#214c65;border:1px solid #32789d;text-align:left;padding:7px 10px;line-height:1.3}.way:hover{background:#2b6788}.way.active{background:#0e8c58;border-color:#37d693}.way small{display:block;color:#c6d9e8;font-weight:400;font-size:11px}
.badge{display:inline-block;border-radius:999px;padding:2px 11px;font-weight:700;font-size:12px;background:#3c4e61}.badge.moving,.badge.queued{background:#a86612}.badge.arrived{background:#137b4e}.badge.failed{background:#923434}.badge.stopped,.badge.closed,.badge.ready,.badge.idle{background:#365a78}
#statusLine{font-size:15px;font-weight:600;margin:6px 0}.muted{color:#95a8bb}.mono{font-family:ui-monospace,Consolas,monospace}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:6px 14px}.kv{display:flex;justify-content:space-between;border-bottom:1px dashed #2a3b4d;padding:3px 0}.kv span{color:#93a8bc}.kv b{font-weight:600}
table{width:100%;border-collapse:collapse;font-size:12px}th,td{padding:4px 5px;border-bottom:1px solid #28394b;text-align:right}th:first-child,td:first-child,th:nth-child(2),td:nth-child(2){text-align:left}th{color:#94a9bd;font-weight:600}
.legend{font-size:12px;color:#a4b6c7;margin-top:6px}.dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin:0 4px 0 10px;vertical-align:-1px}
#msg{min-height:20px;color:#ffd38a;margin:4px 0 0}
</style></head><body>
<header><h1>LIMO 标签导航控制台</h1><span class="sub">MuJoCo 实时仿真 · 点击或输入已标定标签，让小车从当前位置自动前往</span></header>
<main>
 <div class="left">
  <div class="card"><h2>地图与实时位置</h2><canvas id="cv"></canvas>
   <div class="legend"><i class="dot" style="background:#18c980"></i>过程点 <i class="dot" style="background:#ffb020"></i>转弯点 <i class="dot" style="background:#2e9bff"></i>当前目标环 <i class="dot" style="background:#ff5a4f"></i>LIMO 位置/朝向</div>
  </div>
  <div class="card"><h2>按标签派发</h2>
   <div class="bar"><input id="query" list="labels" maxlength="64" placeholder="输入标签或点名，例如：起点 / W1" autocomplete="off"><datalist id="labels"></datalist><button class="primary" id="goBtn">前往</button><button class="stop" id="stopBtn">立即停止</button></div>
   <div class="muted">也可直接点击下面任一标签按钮。到达后自动零速等待下一条指令；行驶中再点其他标签会从当前位姿重新规划。</div>
   <div id="ways" class="ways" style="margin-top:10px"></div>
   <div id="msg"></div>
  </div>
 </div>
 <div class="right">
  <div class="card"><h2>会话状态</h2><span id="badge" class="badge">连接中</span><div id="statusLine">正在连接本地仿真服务…</div>
   <div class="grid"><div class="kv"><span>当前位置 x</span><b id="px">—</b></div><div class="kv"><span>当前位置 y</span><b id="py">—</b></div><div class="kv"><span>航向 yaw</span><b id="yaw">—</b></div><div class="kv"><span>仿真时间</span><b id="simt">—</b></div></div>
  </div>
  <div class="card"><h2>最近一次导航结果</h2><div id="result" class="muted">尚未执行指令。</div></div>
  <div class="card"><h2>历史记录</h2><div id="hist" class="muted">暂无。</div></div>
  <div class="card"><h2>控制会话</h2><button class="stop" id="closeBtn">结束会话</button><div class="muted" style="margin-top:6px">结束会关闭 MuJoCo 仿真窗口和本网页服务；终端会保存本次会话记录。</div></div>
 </div>
</main>
<script>
const INIT=__DASHBOARD_DATA__;
const cv=document.getElementById('cv'),ctx=cv.getContext('2d'),msg=document.getElementById('msg');
const W=INIT.width,H=INIT.height,res=INIT.resolution,ox=INIT.origin[0],oy=INIT.origin[1];
const PADL=46,PADT=12,PADR=12,PADB=34;
let S=Math.max(2,Math.min(6,Math.floor(Math.min(760/W,560/H))));
cv.width=Math.round(W*S+PADL+PADR);cv.height=Math.round(H*S+PADT+PADB);
const raw=Uint8Array.from(atob(INIT.occ_b64),c=>c.charCodeAt(0));
const off=document.createElement('canvas');off.width=W;off.height=H;const offctx=off.getContext('2d');
const img=offctx.createImageData(W,H);
for(let i=0;i<W*H;i++){const v=raw[i];const rgb=v===1?[28,36,44]:v===0?[237,241,245]:[92,114,119];img.data[i*4]=rgb[0];img.data[i*4+1]=rgb[1];img.data[i*4+2]=rgb[2];img.data[i*4+3]=255}
offctx.putImageData(img,0,0);
const esc=v=>String(v).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const toPx=(x,y)=>[PADL+(x-ox)/res*S,PADT+(oy+H*res-y)/res*S];
const stateEls={badge:document.getElementById('badge'),line:document.getElementById('statusLine'),px:document.getElementById('px'),py:document.getElementById('py'),yaw:document.getElementById('yaw'),simt:document.getElementById('simt'),result:document.getElementById('result'),hist:document.getElementById('hist')};
let state=null,busy=false;
function drawMap(){
 ctx.clearRect(0,0,cv.width,cv.height);ctx.fillStyle='#13202c';ctx.fillRect(0,0,cv.width,cv.height);ctx.imageSmoothingEnabled=false;ctx.drawImage(off,PADL,PADT,W*S,H*S);
 ctx.font='10px sans-serif';ctx.fillStyle='#a7bacb';ctx.textAlign='center';ctx.textBaseline='top';
 for(let xm=Math.ceil(ox);xm<=ox+W*res+1e-9;xm++){const px=PADL+(xm-ox)/res*S;ctx.strokeStyle='rgba(140,170,195,.14)';ctx.beginPath();ctx.moveTo(px,PADT);ctx.lineTo(px,PADT+H*S);ctx.stroke();ctx.fillText(String(xm),px,PADT+H*S+6)}
 ctx.textAlign='right';ctx.textBaseline='middle';
 for(let ym=Math.ceil(oy);ym<=oy+H*res+1e-9;ym++){const py=PADT+(oy+H*res-ym)/res*S;ctx.strokeStyle='rgba(140,170,195,.14)';ctx.beginPath();ctx.moveTo(PADL,py);ctx.lineTo(PADL+W*S,py);ctx.stroke();ctx.fillText(String(ym),PADL-6,py)}
 const target=state&&state.current_target?state.current_target.name:null;
 for(const p of INIT.waypoints){const [px,py]=toPx(p.x,p.y);if(target===p.name){ctx.beginPath();ctx.arc(px,py,13,0,Math.PI*2);ctx.strokeStyle='#2e9bff';ctx.lineWidth=3;ctx.stroke()}
  ctx.beginPath();ctx.arc(px,py,7,0,Math.PI*2);ctx.fillStyle=p.kind==='start'?'#18c980':p.kind==='turn'?'#ffb020':'#4da3ff';ctx.fill();ctx.lineWidth=1.5;ctx.strokeStyle='#071015';ctx.stroke();
  ctx.font='bold 12px "Microsoft YaHei",sans-serif';ctx.textAlign='left';ctx.textBaseline='bottom';ctx.lineWidth=3;ctx.strokeStyle='rgba(7,16,21,.9)';ctx.fillStyle='#eaf6ff';const lab=p.name+' '+p.label;ctx.strokeText(lab,px+9,py-5);ctx.fillText(lab,px+9,py-5)}
 if(state&&state.pose){const [rx,ry,th]=state.pose;const [px,py]=toPx(rx,ry);ctx.save();ctx.translate(px,py);ctx.rotate(-th);ctx.beginPath();ctx.moveTo(16,0);ctx.lineTo(-10,9);ctx.lineTo(-6,0);ctx.lineTo(-10,-9);ctx.closePath();ctx.fillStyle='#ff5a4f';ctx.fill();ctx.lineWidth=2;ctx.strokeStyle='#fff';ctx.stroke();ctx.restore()}
}
function render(){
 if(!state)return;drawMap();stateEls.badge.textContent=state.status;stateEls.badge.className='badge '+state.status;stateEls.line.textContent=state.message||'';
 const pose=state.pose||[NaN,NaN,NaN];stateEls.px.textContent=isFinite(pose[0])?pose[0].toFixed(3)+' m':'—';stateEls.py.textContent=isFinite(pose[1])?pose[1].toFixed(3)+' m':'—';stateEls.yaw.textContent=isFinite(pose[2])?(((pose[2]*180/Math.PI)%360+360)%360).toFixed(1)+'°':'—';stateEls.simt.textContent=(state.sim_time_s||0).toFixed(2)+' s';
 const r=state.last_result;if(!r){stateEls.result.innerHTML='<span class="muted">尚未执行指令。</span>'}else{const ok=r.success;let why=r.superseded?'已被新指令接管':(r.failure_reason||'');stateEls.result.innerHTML=`<div class="kv"><span>目标</span><b>${esc(r.target)}「${esc(r.target_label)}」</b></div><div class="kv"><span>结果</span><b style="color:${ok?'#68e3a5':'#ff9a8f'}">${ok?'到达':esc(why||'未成功')}</b></div><div class="kv"><span>终到位置误差</span><b>${r.arrival_distance_m==null?'—':(+r.arrival_distance_m).toFixed(4)+' m'}</b></div><div class="kv"><span>终到航向误差</span><b>${r.heading_error_deg==null?'—':(+r.heading_error_deg).toFixed(2)+'°'}</b></div><div class="kv"><span>本段仿真时间</span><b>${(+r.total_time_s||0).toFixed(2)} s</b></div><div class="kv"><span>碰撞步数 / 重规划</span><b>${r.collision_steps} / ${r.replans}</b></div>`}
 const hs=state.history||[];stateEls.hist.innerHTML=hs.length?`<table><tr><th>目标</th><th>结果</th><th>误差</th><th>用时</th></tr>`+hs.slice().reverse().map(h=>`<tr><td>${esc(h.target)}「${esc(h.target_label)}」</td><td>${h.success?'到达':(h.superseded?'被接管':'失败')}</td><td>${h.arrival_distance_m==null?'—':(+h.arrival_distance_m).toFixed(3)+' m'}</td><td>${(+h.total_time_s||0).toFixed(1)} s</td></tr>`).join('')+`</table>`:'<span class="muted">暂无。</span>';
 document.querySelectorAll('.way').forEach(b=>b.classList.toggle('active',state.current_target&&b.dataset.name===state.current_target.name));
 document.getElementById('goBtn').disabled=!!state.closing;document.getElementById('stopBtn').disabled=!!state.closing;document.getElementById('closeBtn').disabled=!!state.closing;document.getElementById('query').disabled=!!state.closing;
}
async function request(path,body){if(busy)return;busy=true;try{const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body||{})});const j=await r.json();if(!r.ok){msg.textContent=j.message||('HTTP '+r.status);msg.style.color='#ff9a8f'}else{msg.textContent=j.message||'';msg.style.color='#ffd38a';state=j}render()}catch(e){msg.textContent='请求失败：'+e;msg.style.color='#ff9a8f'}finally{busy=false}}
function submitQuery(q){q=String(q||'').trim();if(!q){msg.textContent='请先输入或点击一个标签';return}request('/api/goto',{query:q})}
for(const p of INIT.waypoints){const b=document.createElement('button');b.className='way';b.dataset.name=p.name;b.innerHTML=`<b>${esc(p.label)}</b><small>${esc(p.name)} · (${(+p.x).toFixed(2)}, ${(+p.y).toFixed(2)})</small>`;b.onclick=()=>submitQuery(p.label);document.getElementById('ways').appendChild(b);const opt=document.createElement('option');opt.value=p.label;document.getElementById('labels').appendChild(opt)}
 document.getElementById('goBtn').onclick=()=>submitQuery(document.getElementById('query').value);
 document.getElementById('query').addEventListener('keydown',e=>{if(e.key==='Enter')submitQuery(e.target.value)});
 document.getElementById('stopBtn').onclick=()=>request('/api/stop');
 document.getElementById('closeBtn').onclick=()=>{if(confirm('结束本次 MuJoCo 控制会话？'))request('/api/shutdown')};
 async function poll(){try{const r=await fetch('/api/state',{cache:'no-store'});if(r.ok){state=await r.json();render()}}catch(e){stateEls.badge.textContent='已断开';stateEls.badge.className='badge failed';stateEls.line.textContent='无法连接本地控制服务（会话可能已结束）'}}
 drawMap();poll();setInterval(poll,300);
</script></body></html>
"""


def make_handler(html_text, control):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *a):
            pass

        def _send(self, code, body, content_type):
            raw = body if isinstance(body, bytes) else body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(raw)

        def _json(self, payload, code=200):
            self._send(code, json.dumps(payload, ensure_ascii=False), "application/json; charset=utf-8")

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._send(200, html_text, "text/html; charset=utf-8")
            elif self.path == "/api/state":
                self._json(control.snapshot())
            else:
                self._send(404, "not found", "text/plain; charset=utf-8")

        def do_POST(self):
            try:
                n = int(self.headers.get("Content-Length", "0"))
                if n > 1000000:
                    raise ValueError("body too large")
                body = json.loads(self.rfile.read(n) or b"{}")
                if self.path == "/api/goto":
                    query = body.get("query", body.get("label", body.get("name", "")))
                    self._json(control.submit_goto(query))
                elif self.path == "/api/stop":
                    self._json(control.submit_stop())
                elif self.path == "/api/shutdown":
                    self._json(control.request_shutdown())
                else:
                    self._json({"ok": False, "message": "unknown endpoint"}, 404)
            except UnknownWaypoint as exc:
                self._json({"ok": False, "message": str(exc)}, 404)
            except (ValueError, RuntimeError) as exc:
                self._json({"ok": False, "message": str(exc)}, 400)
            except Exception as exc:
                self._json({"ok": False, "message": f"{type(exc).__name__}: {exc}"}, 500)

    return Handler


def build_web_arg_parser():
    p = build_arg_parser()
    p.description = "Interactive web-labeled navigation for LIMO MuJoCo (same planner/controller, dispatch by label)"
    p.add_argument("--web-port", type=int, default=8766, help="local dashboard port (default 8766; auto increments if busy)")
    p.add_argument("--no-browser", action="store_true", help="do not auto-open browser")
    p.add_argument("--sequence", nargs="+", default=None,
                   help="optional labels/names to dispatch in order and exit (headless regression/demo mode)")
    return p


def _build_dashboard_html(runner, dashboard_waypoints):
    occ = runner.occupancy
    disp = np.full(occ.shape, 2, dtype=np.uint8)
    disp[occ == 0] = 0
    disp[occ == 1] = 1
    data = {
        "width": int(occ.shape[1]), "height": int(occ.shape[0]),
        "resolution": float(runner.info["resolution"]), "origin": runner.info["origin"][:2],
        "occ_b64": base64.b64encode(disp.tobytes()).decode("ascii"),
        "waypoints": dashboard_waypoints,
        "map": Path(runner.map_yaml).name,
    }
    return DASHBOARD_HTML.replace("__DASHBOARD_DATA__", json.dumps(data, ensure_ascii=False).replace("</", "<\\/"))


def main(argv=None):
    args = build_web_arg_parser().parse_args(argv)
    if args.realtime_factor <= 0:
        raise SystemExit("--realtime-factor must be positive")
    if not (0.0 < args.arrival_radius <= args.acceptance_radius < 0.20):
        raise SystemExit("--arrival-radius must be >0 and <= --acceptance-radius, which must be <0.20 m")
    if args.map_yaml is None:
        args.map_yaml = str(_auto_default("my_map.yaml", "demo_map.yaml"))
    if args.waypoints is None:
        args.waypoints = str(_auto_default("waypoints.yaml", "demo_waypoints.yaml"))
    if args.sequence is not None and not args.sequence:
        raise SystemExit("--sequence needs at least one label/name")
    started = time.time()
    runner = PatrolRunner(args)
    wps = runner.route["waypoints"]
    first = wps[0]
    for wp in wps:
        if not runner.gridmap.is_free_world(wp["x"], wp["y"]):
            raise SystemExit(f"[web_patrol] waypoint {wp['name']}「{wp['label']}」 is blocked in inflated grid.")
    control = InteractiveControl(wps)
    if args.sequence:
        try:
            control.submit_goto(args.sequence[0])
        except (ValueError, UnknownWaypoint) as exc:
            print(f"[web_patrol] {exc}", flush=True)
            return 2

    # Fail fast on invalid labels before opening a GUI/browser.
    summary = {
        "service": "LIMO label dispatch", "map_yaml": str(runner.map_yaml),
        "waypoints_yaml": str(runner.waypoints_path), "frame_id": "map",
        "waypoints": [{"name": w["name"], "label": w["label"], "x": w["x"], "y": w["y"]} for w in wps],
    }
    env = LimoEnv(runner.scene_xml, dt=args.control_dt, render=False,
                  max_v=args.robot_max_v, max_w=args.robot_max_w)
    init_yaw = float(first.get("yaw", math.atan2(wps[1]["y"] - first["y"], wps[1]["x"] - first["x"])))
    state = env.reset([first["x"], first["y"], init_yaw])
    control.update_pose(state, 0.0)
    viewer = None
    if not args.headless:
        viewer = runner._make_viewer(env, wps, None)
        if viewer is not None:
            # Start paused until user dispatch; realtime pacing anchored at start.
            env.set_realtime_factor(args.realtime_factor)
        else:
            env.viewer = None
    if args.sequence:
        control.set_state(message="自动序列已排队：" + " → ".join(args.sequence))
    else:
        control.set_state(status="ready", message="等待标签指令：输入标签或点击按钮，小车将从当前位置自主前往", current_target=None)

    html_text = _build_dashboard_html(runner, control.snapshot()["waypoints"])
    Handler = make_handler(html_text, control)
    server = None
    port = args.web_port
    while server is None:
        try:
            server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        except OSError:
            port += 1
            if port > args.web_port + 30:
                raise
    url = f"http://127.0.0.1:{port}/"
    server_thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.15}, daemon=True)
    server_thread.start()
    print(f"[web_patrol] map={runner.map_yaml.name} waypoints={runner.waypoints_path.name} scene_sites={runner.scene_stats.get('waypoint_sites', 0)}", flush=True)
    print("[web_patrol] 标签目录：" + "，".join(f"{w['name']}→{w['label']}" for w in wps), flush=True)
    print(f"[web_patrol] 网页控制台：{url}", flush=True)
    if viewer is not None:
        print(f"[web_patrol] MuJoCo 实时窗口已打开；播放倍率 --realtime-factor={args.realtime_factor}", flush=True)
    else:
        print("[web_patrol] headless 模式：无 MuJoCo 窗口，后台加速运行；按 Ctrl+C 结束。", flush=True)
    if args.sequence:
        print(f"[web_patrol] 自动派发序列：{args.sequence}", flush=True)
    if not args.no_browser:
        try:
            webbrowser.open(url, new=2)
        except Exception:
            pass

    handled_rev = 0
    seq_index = 0
    seq_failed = False
    interrupted = False
    try:
        while True:
            if control.is_closing():
                handled = control.take_pending(handled_rev)
                if handled is not None:
                    handled_rev = handled["revision"]
                    env.zero_control()
                control.set_state(status="closed", message="会话已结束，零速停车")
                break
            if viewer is not None and not viewer.is_running():
                control.request_shutdown()
                continue
            req = control.take_pending(handled_rev)
            if req is None:
                if viewer is not None:
                    try:
                        if not viewer.is_running():
                            raise RuntimeError("viewer closed")
                        viewer.viewer.sync()
                    except Exception:
                        control.request_shutdown()
                        continue
                control.wait_for_change(0.05)
                continue
            handled_rev = int(req["revision"])
            if req["action"] == "stop":
                env.zero_control()
                control.update_pose(env.get_state(), env.sim_time)
                if req.get("revision") == control.revision:
                    control.set_state(status="stopped", message="已下发零速并停车，等待下一条标签指令", current_target=None)
                continue
            goal_wp = control.find_waypoint(req["name"])
            control.set_state(status="moving", message=f"正在前往 {goal_wp['name']}「{goal_wp['label']}」…",
                              current_target={"name": goal_wp["name"], "label": goal_wp["label"]})
            state = env.get_state()
            result = _run_to_waypoint(runner, env, state, viewer, goal_wp, req, control)
            control.record_result(result)
            state = result.get("final_state", state)
            print(f"[web_patrol] {'到达' if result.get('success') else ('被接管' if result.get('superseded') else '失败')} "
                  f"{goal_wp['name']}「{goal_wp['label']}」 dist={result.get('arrival_distance_m')} "
                  f"success={result.get('success')} collisions={result.get('collision_steps')} "
                  f"replans={result.get('replans')} sim_time={env.sim_time:.2f}s", flush=True)
            if args.sequence:
                if result.get("success") and not result.get("superseded"):
                    seq_index += 1
                    if seq_index < len(args.sequence):
                        try:
                            control.submit_goto(args.sequence[seq_index])
                        except (ValueError, UnknownWaypoint) as exc:
                            print(f"[web_patrol] 序列标签错误：{exc}", flush=True)
                            seq_failed = True
                            break
                    else:
                        break
                elif not result.get("superseded"):
                    seq_failed = True
                    break
    except KeyboardInterrupt:
        interrupted = True
        print("\n[web_patrol] 收到 Ctrl+C，正在停车并关闭…", flush=True)
    finally:
        try:
            env.zero_control()
        except Exception:
            pass
        try:
            env.close()
        except Exception:
            pass
        try:
            server.shutdown()
            server.server_close()
        except Exception:
            pass
        server_thread.join(timeout=1.0)

    report = dict(summary)
    report.update({
        "mode": "interactive_label_dispatch", "sequence": args.sequence,
        "success": bool(not seq_failed and (args.sequence is None or len(control.history) >= len(args.sequence) and all(h.get("success") for h in control.history))),
        "interrupted": interrupted, "total_sim_time_s": float(env.sim_time),
        "total_control_steps": int(round(env.sim_time / env.dt)),
        "collision_free": bool(runner.collision_free and runner.total_collision_steps == 0),
        "collision_steps": int(runner.total_collision_steps), "plans_total": int(runner.plan_counter),
        "commands": control.history, "wall_time_s": float(time.time() - started),
    })
    if args.log_commands:
        report["commands_log"] = runner.commands_log
    report_path = Path(args.report).expanduser().resolve()
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[web_patrol] report={report_path} commands={len(control.history)} total_sim_time={env.sim_time:.2f}s", flush=True)
    if args.sequence:
        return 1 if seq_failed else 0
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
