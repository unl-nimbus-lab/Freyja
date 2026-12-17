#!/usr/bin/env python3
"""Minimal multirotor model that closes the loop around Freyja (headless demo).

Subscribes:  /rpyt_command   (freyja_msgs/CtrlCommand: roll, pitch [rad], yaw-rate [rad/s], thrust [N])
             /reference_state (freyja_msgs/ReferenceState, only used for metrics)
Publishes:   <~vicon_topic>  (geometry_msgs/TransformStamped, ENU), like a motion-capture system

Dynamics (NED, yaw kept as Freyja defines it):
    attitude: first-order lag (time constant ~tau) towards the commanded roll/pitch
    a = g*e3 - (T/m) * R(roll, pitch, yaw) e3 - drag*v + wind_force/m
The vehicle rests on the ground (pd = 0) until thrust exceeds its weight.

After ~duration seconds it prints a METRICS line, writes a CSV trace and shuts down
(the node is `required` in the launch file, so the whole launch ends with it).
"""
import csv
import math
import os

import numpy as np
import rospy
from freyja_msgs.msg import CtrlCommand, ReferenceState
from geometry_msgs.msg import TransformStamped

G = 9.81


class Sim:
    def __init__(self):
        p = rospy.get_param
        self.scenario = p("~scenario", "demo")
        self.mass = float(p("~mass", 0.95))
        self.tau = float(p("~attitude_tau", 0.08))
        self.drag = float(p("~drag", 0.05))
        self.wind = np.array([float(p("~wind_n", 0.0)), float(p("~wind_e", 0.0)), 0.0])
        self.noise = float(p("~pos_noise", 0.002))
        self.rate = float(p("~rate", 200.0))
        self.vicon_div = int(p("~vicon_divider", 2))  # 200 Hz / 2 = 100 Hz mocap
        self.duration = float(p("~duration", 30.0))
        self.settle = float(p("~settle", 10.0))
        self.goal = p("~goal", [])  # optional fixed target [pn, pe, pd] for the final error
        self.out_dir = p("~out_dir", "")
        self.rng = np.random.default_rng(int(p("~seed", 0)))

        self.pos = np.zeros(3)
        self.vel = np.zeros(3)
        self.roll = self.pitch = self.yaw = 0.0
        self.cmd = None
        self.cmd_time = None
        self.ref = None
        self.samples = []  # t, true pos, ref pos, cmd thrust

        self.pub = rospy.Publisher(p("~vicon_topic", "/vicon/SIM/SIM"), TransformStamped, queue_size=1)
        rospy.Subscriber("/rpyt_command", CtrlCommand, self.cmd_cb, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber("/reference_state", ReferenceState, self.ref_cb, queue_size=1)

    def cmd_cb(self, msg):
        self.cmd = msg
        self.cmd_time = rospy.get_time()

    def ref_cb(self, msg):
        self.ref = np.array([msg.pn, msg.pe, msg.pd])

    def step(self, dt):
        now = rospy.get_time()
        if self.cmd is not None and now - self.cmd_time < 0.5:
            r_c, p_c, yr_c, thrust = self.cmd.roll, self.cmd.pitch, self.cmd.yaw, self.cmd.thrust
        else:
            r_c = p_c = yr_c = 0.0
            thrust = 0.0
        k = dt / (self.tau + dt)
        self.roll += k * (r_c - self.roll)
        self.pitch += k * (p_c - self.pitch)
        self.yaw += yr_c * dt
        cr, sr = math.cos(self.roll), math.sin(self.roll)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        # body z-axis in NED (ZYX convention), consistent with Freyja's roll/pitch extraction
        bz = np.array([cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr])
        acc = np.array([0.0, 0.0, G]) - (thrust / self.mass) * bz - self.drag * self.vel
        on_ground = self.pos[2] >= 0.0
        if not on_ground:
            acc = acc + self.wind / self.mass
        self.vel += acc * dt
        self.pos += self.vel * dt
        if self.pos[2] > 0.0:  # ground contact
            self.pos[2] = 0.0
            self.vel[:] = 0.0

    def publish(self):
        meas = self.pos + self.rng.normal(0.0, self.noise, 3)
        msg = TransformStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "world"
        msg.child_frame_id = "sim"
        # Freyja's state_manager maps ENU -> NED as (n, e, d) = (y, x, -z) and yaw -> -yaw
        msg.transform.translation.x = meas[1]
        msg.transform.translation.y = meas[0]
        msg.transform.translation.z = -meas[2]
        msg.transform.rotation.z = math.sin(-self.yaw / 2.0)
        msg.transform.rotation.w = math.cos(-self.yaw / 2.0)
        self.pub.publish(msg)

    def run(self):
        rate = rospy.Rate(self.rate)
        t0 = rospy.get_time()
        last = t0
        i = 0
        while not rospy.is_shutdown():
            now = rospy.get_time()
            dt = min(max(now - last, 1e-4), 0.02)
            last = now
            self.step(dt)
            if i % self.vicon_div == 0:
                self.publish()
            i += 1
            t = now - t0
            if self.ref is not None:
                thr = self.cmd.thrust if self.cmd is not None else 0.0
                self.samples.append([t, *self.pos, *self.ref, thr])
            if t >= self.duration:
                break
            rate.sleep()
        self.report()
        rospy.signal_shutdown("simulation finished")

    def report(self):
        arr = np.array(self.samples) if self.samples else np.zeros((0, 8))
        out = self.out_dir or "."
        os.makedirs(out, exist_ok=True)
        path = os.path.join(out, "trace_%s.csv" % self.scenario)
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "pn", "pe", "pd", "ref_pn", "ref_pe", "ref_pd", "thrust_cmd"])
            w.writerows(arr.tolist())
        sel = arr[arr[:, 0] >= self.settle] if len(arr) else arr
        if len(sel) == 0:
            print("[sim] METRICS scenario=%s samples=0" % self.scenario, flush=True)
            return
        err = np.linalg.norm(sel[:, 1:4] - sel[:, 4:7], axis=1)
        rms = float(np.sqrt(np.mean(err ** 2)))
        goal = np.array(self.goal, dtype=float) if len(self.goal) == 3 else sel[-1, 4:7]
        final = float(np.linalg.norm(np.mean(arr[-50:, 1:4], axis=0) - goal))
        mean_off = np.mean(sel[:, 1:4] - sel[:, 4:7], axis=0)
        print("[sim] METRICS scenario=%s samples=%d rms=%.4f max=%.4f final=%.4f "
              "mean_err_ned=%.4f,%.4f,%.4f alt=%.3f trace=%s"
              % (self.scenario, len(sel), rms, float(err.max()), final,
                 mean_off[0], mean_off[1], mean_off[2], -float(arr[-1, 3]), path), flush=True)


if __name__ == "__main__":
    rospy.init_node("freyja_sim")
    Sim().run()
