import math
import os
import json
import csv
import numpy as np
from scipy.spatial.transform import Rotation
from pathlib import Path
import time

import rclpy
from rclpy.time import Time
from std_msgs.msg import Float32, Float32MultiArray, String

from track3_controller_v848 import Track3ControllerV2


class ContinuousV2(Track3ControllerV2):

    def __init__(self, warmup=False):

        super().__init__()

        self.max_speed = 4.00
        self.emergency_speed = 1.25
        self.max_throttle = 0.022
        self.ff_speed = 0.030
        self.kp_speed = 0.010
        self.test_steering = math.radians(18)
        self.steering_rate = math.radians(18)

        self.st = "/autodrive/f1tenth_1/steering_command"
        self.tt = "/autodrive/f1tenth_1/throttle_command"

        self.live_steer = None
        self.live_throttle = None
        if not warmup:
            self.live_steer = self.create_publisher(Float32,self.st,10)
            self.live_throttle = self.create_publisher(Float32,self.tt,10)

        self.idx = 232
        self.recovering = True
        self.recovery_start = 0.0

        self.recovery_initial_error = None
        self.recovery_checked = False
        self.recovery_count = 0

        self.normal_cte_limit = 0.05
        self.recovery_cte_limit = 0.08
        self.recovery_exit_error = 0.04
        self.recovery_max_distance = 0.75

        self.start_idx = None
        self.last_idx = None

        self.lap_steps = 0
        self.best_steps = 0

        self.lap_length = float(self.ds.sum())
        self.finish_idx = 25
        self.finish_steps = self.n
        self.finish_crossed = False
        self.finish_prev = None
        self.finish_stop_budget = 0.08
        self.lap_progress = 0.0

        self.last_progress_time = time.monotonic()
        self.last_pose = None
        self.cut_distance = 0.0

        self.phase = "WARMUP" if warmup else "DRY_RUN"
        self.result_pass = False
        self.created = time.monotonic()
        self.phase_start = self.created

        self.clear_since = None
        self.scan_stamps = set()
        self.settled = None

        self.origin = None
        self.distance = 0.0
        self.peak = 0.0

        self.blocked = None
        self.proposed = None

        self.held_steer = 0.0
        self.last_print = 0.0

        self.finish_reason = ""
        self.normal_cut = False

        self.endurance_dir=Path(os.environ['TRACK3_ENDURANCE_RUN'])
        self.endurance_times=[]
        self.endurance_start_ns=None
        self.endurance_last_ns=None
        self.endurance_prev_stamp=None
        self.endurance_pause_base=0
        self.endurance_recovery_base=0
        self.endurance_events=self.create_publisher(String,'/track3/endurance/events',10)
        self.endurance_commands=self.create_publisher(Float32MultiArray,'/track3/endurance/command_copy',10)
        self.endurance_csv=(self.endurance_dir/'lap_times.csv').open('x',newline='')
        self.endurance_writer=csv.writer(self.endurance_csv)
        self.endurance_writer.writerow(['lap','lap_seconds','total_seconds','best_seconds','crossing_stamp_ns','sensor_pauses','path_recoveries'])
        self.endurance_csv.flush()
        self.sync_log=(self.endurance_dir/'telemetry.csv').open('x',newline='')
        self.sync_writer = csv.writer(self.sync_log)
        self.sync_writer.writerow(["phase","stamp1_ns","stamp2_ns","dt","x","y","yaw_deg","left_velocity","right_velocity","encoder_velocity","tf_velocity","velocity_error","applied_throttle","actual_steering_rad"])
        self.brake_faults = set()
        self.sync_pause_count = 0
        self.sync_resume_count = 0
        self.pause_faults = []
        self.pause_limit = 8
        self.pause_total_budget = 45.0
        self.pause_total_elapsed = 0.0
        self.pause_timeout = 8.0
        self.pause_max_travel = 0.40
        self.max_cte = 0.0
        print("V848 ENDURANCE STABLE READY | target cap=4.00 m/s | throttle cap=0.022", flush=True)

    def activate_handover(self, acquisition):
        # Called only between callbacks by the single-thread executor.
        if self.phase!="WARMUP" or acquisition.phase!="DONE" or acquisition._arc_number!=2:
            raise RuntimeError("HANDOVER STATE INVALID")
        idx,x,y,yaw=acquisition.validated_join
        stamp=acquisition.validated_join_stamp
        if (not isinstance(idx,int) or not 0<=idx<40 or not isinstance(stamp,int)
                or not all(math.isfinite(z) for z in (x,y,yaw))):
            raise RuntimeError("HANDOVER JOIN INVALID")
        if not (acquisition.count_publishers(acquisition.st)==1
                and acquisition.count_publishers(acquisition.tt)==1
                and acquisition.live_steer.get_subscription_count()==1
                and acquisition.live_throttle.get_subscription_count()==1):
            raise RuntimeError("HANDOVER OWNERSHIP INVALID")
        acquisition.send(acquisition.held_steer,0.0)
        self.live_steer=acquisition.live_steer
        self.live_throttle=acquisition.live_throttle
        self.idx=idx
        self._join_pose=(x,y,yaw)
        self._join_idx=idx
        self._join_stamp=stamp
        self.held_steer=acquisition.held_steer
        self.created=self.phase_start=time.monotonic()
        self.clear_since=None
        self.settled=None
        self.scan_stamps.clear()
        self.phase="DRY_RUN"
        print(f"V848 HOT HANDOVER | WP={idx} | same command publishers | fresh global validation",flush=True)

    def endurance_torque_limit(self, target):
        # Unity-only conservative envelope; never raises any baseline command.
        if not math.isfinite(target) or target <= 0.0:
            return 0.0
        idx = int(self.idx) % self.n
        cap = min(self.max_throttle, max(0.0, (target - 0.08) / 43.0))
        # Begin slowing well before the failed WP144. Smooth spatial shoulders.
        for start, left, right, end, ceiling in ((100,118,155,175,0.0185),
                                                (605,620,650,665,0.0185)):
            if start <= idx <= end:
                w = max(0.0, min(1.0, (idx-start)/(left-start), (end-idx)/(end-right)))
                w = w*w*(3.0-2.0*w)
                cap = min(cap, self.max_throttle + (ceiling-self.max_throttle)*w)
        return max(0.0, cap)

    def update_longitudinal(self, v, target, now):
        super().update_longitudinal(v, target, now)
        # Keep all V848 braking and sensor checks. This is reduction-only.
        cap = self.endurance_torque_limit(target) if self.phase == "DRIVE" else 0.0
        if not math.isfinite(self.throttle):
            self.throttle = 0.0
            self.last_speed_update = now
        elif self.throttle > cap:
            self.throttle = cap
            self.last_speed_update = now

    def publish(self):

        # Capture Controller V2 output.
        # Parent topics remain dry-run only.

        self.proposed = (
            float(self.steer),
            float(self.throttle)
        )

        super().publish()

    def stop(self, reason):

        self.blocked = reason

        super().stop(reason)

    def send(self, steering, throttle):

        steering = max(
            -self.max_steering,
            min(self.max_steering, steering)
        )

        throttle = max(
            0.0, min(self.max_throttle, throttle)
        )

        sm = Float32(
            data=float(steering/self.max_steering)
        )

        tm = Float32(data=float(throttle))

        if throttle == 0.0:
            self.live_throttle.publish(tm)
            self.live_steer.publish(sm)
        else:
            self.live_steer.publish(sm)
            self.live_throttle.publish(tm)

        # Copy only, never subscribe to or republish onto actuator topics.
        self.endurance_commands.publish(Float32MultiArray(data=[sm.data,tm.data]))

    # Transport faults and bounded motion disagreement can trigger a braked pause.
    # Severe/reverse/invalid feedback, obstacles and ownership faults remain terminal.
    TRANSIENT = frozenset({
        "SYNC NOT READY", "INVALID SYNC INTERVAL", "STALE MATCHED PACKET",
        "STALE PACKET RECEIPT", "STALE ACTUATOR FEEDBACK",
        "ENCODER NOT READY", "STALE SENSOR FEEDBACK", "STALE TF",
        "STALE SCAN TIMESTAMP", "STALE AFTER PREDICTION",
        "RECOVERABLE SPEED FEEDBACK MISMATCH"
    })

    def owns_commands(self):
        return (self.count_publishers(self.st)==1
                and self.count_publishers(self.tt)==1
                and self.live_steer.get_subscription_count()==1
                and self.live_throttle.get_subscription_count()==1)

    def reset_pause_ready(self):
        self.pause_ready_since = None
        self.pause_samples.clear()

    def begin_sensor_pause(self, reason):
        self.send(self.held_steer, 0.0)
        self.throttle = 0.0
        self.last_speed_update = time.monotonic()
        self.sync_pause_count += 1
        self.pause_start = time.monotonic()
        self.pause_start_ns = self.get_clock().now().nanoseconds
        self.pause_origin = tuple(self.last_pose)
        self.pause_last_pose = tuple(self.last_pose)
        self.pause_travel = 0.0
        self.pause_last_stamp = None
        self.pause_samples = set()
        self.pause_ready_since = None
        self.pause_aligned = False
        self.pause_last_fault = None
        self._v848_observed_ns = self.pause_start_ns
        self._v848_observed_pose = None
        self._v848_observed_at = None
        self._v848_quiet_pairs = 0
        self.pause_faults.append(str(reason))
        self.phase = "SENSOR_PAUSE"
        print(f"SAFE PAUSE STARTED | Reason={reason} | WP={self.idx} | Count={self.sync_pause_count}", flush=True)

    def pause_abort(self, reason):
        print("SAFE RESUME REJECTED:", reason, flush=True)
        self.pause_faults.append(str(reason))
        return self.brake("SENSOR RECOVERY: "+str(reason))

    def v848_pause_budget(self, now):
        # Recent sparse observations authorize waiting ONLY, never propulsion.
        if (self._v848_quiet_pairs >= 2
                and self._v848_observed_at is not None
                and 0 <= now-self._v848_observed_at <= 2.5):
            return 20.0
        return self.pause_timeout

    def v848_observe_braked_pose(self, now):
        # Independent observation of a fresh single matched packet. No velocity
        # estimate, no aligned data injection, no change to resume readiness.
        if self.phase != "SENSOR_PAUSE":
            return None
        common = (set(self.sync_left) & set(self.sync_right)
                  & set(self.sync_pose) & set(self.sync_scan))
        if not common:
            return None
        t = max(common)
        if t <= self.pause_start_ns or t <= self._v848_observed_ns:
            return None
        l,lt = self.sync_left[t]
        r,rt = self.sync_right[t]
        raw,pt = self.sync_pose[t]
        scan,st = self.sync_scan[t]
        receipts = (lt,rt,pt,st,self.steer_time,self.throttle_time)
        age = (self.get_clock().now().nanoseconds-t)/1e9
        if (not -0.1 <= age <= 0.35
                or not all(self.pause_start <= z <= now and now-z <= 0.35
                           for z in receipts)):
            return None
        if not all(math.isfinite(z) for z in (l,r,self.actual_throttle,self.actual_steering)):
            return "INVALID ALIGNED DATA"
        # Same static map transform as read_measurements, without modifying it.
        static = self.buffer.lookup_transform("track3_map","map",Time())
        sp,sq = static.transform.translation,static.transform.rotation
        rot = Rotation.from_quat([sq.x,sq.y,sq.z,sq.w])
        p,q = raw.transform.translation,raw.transform.rotation
        pos = rot.apply([p.x,p.y,p.z])+np.array([sp.x,sp.y,sp.z])
        quat = (rot*Rotation.from_quat([q.x,q.y,q.z,q.w])).as_quat()
        x,y = float(pos[0]),float(pos[1])
        yaw = math.atan2(2*(quat[3]*quat[2]+quat[0]*quat[1]),
                         1-2*(quat[1]**2+quat[2]**2))
        if not all(math.isfinite(z) for z in (x,y,yaw)):
            return "INVALID ALIGNED DATA"
        stamp = t/1e9
        if stamp != self.pause_last_stamp:
            movement = math.hypot(x-self.pause_last_pose[0],y-self.pause_last_pose[1])
            self.pause_travel += movement
            self.distance += movement
            self.pause_last_pose = (x,y)
            self.last_pose = (x,y)
            self.pause_last_stamp = stamp
        if self.pause_travel > self.pause_max_travel:
            return "STOPPING TRAVEL LIMIT"
        if not self.footprint_safe(x,y,yaw):
            return "MAP FOOTPRINT"
        ranges = np.asarray(scan.ranges)
        angles = scan.angle_min+np.arange(len(ranges))*scan.angle_increment
        valid = np.isfinite(ranges)&(ranges>=scan.range_min)&(ranges<=scan.range_max)
        known = valid|np.isposinf(ranges)
        zone = np.abs(angles)<=math.radians(110)
        lx = 0.2733+ranges[valid]*np.cos(angles[valid])
        ly = ranges[valid]*np.sin(angles[valid])
        if zone.sum()<10 or known[zone].mean()<0.90:
            return "INVALID LIDAR"
        if np.any((lx>=-self.rear)&(lx<=self.front)&(np.abs(ly)<=self.half_width)):
            return "LIDAR FOOTPRINT HIT"
        prev = self._v848_observed_pose
        quiet = (prev is not None and abs(self.actual_throttle)<0.001
                 and abs(prev[5])<0.001
                 and 0 < (t-self._v848_observed_ns)/1e9 <= 2.5
                 and math.hypot(x-prev[0],y-prev[1])<=0.005
                 and abs((yaw-prev[2]+math.pi)%(2*math.pi)-math.pi)<=math.radians(0.5)
                 and self.wheel_radius*max(abs(l-prev[3]),abs(r-prev[4]))<=0.005)
        self._v848_quiet_pairs = self._v848_quiet_pairs+1 if quiet else 0
        self._v848_observed_pose = (x,y,yaw,l,r,self.actual_throttle)
        self._v848_observed_ns = t
        self._v848_observed_at = now
        if self._v848_quiet_pairs == 2:
            print("V848 BRAKE GRACE | 3 fresh observations, small observed drift | MaxWait=20.0s",flush=True)
        return None

    def sensor_pause_control(self):
        # Zero throttle throughout pause, including exceptions and invalid samples.
        self.send(self.held_steer, 0.0)
        self.throttle = 0.0
        now = time.monotonic()
        if not self.owns_commands():
            return self.pause_abort("COMMAND CONNECTION LOST")
        if self.pause_total_elapsed + now-self.pause_start >= self.pause_total_budget:
            return self.pause_abort("CUMULATIVE PAUSE TIMEOUT")
        if now-self.pause_start>=20.0:
            return self.pause_abort("TIMEOUT")
        if (self.actual_throttle is not None
                and math.isfinite(self.actual_throttle)
                and now-self.throttle_time <= 0.35
                and abs(self.actual_throttle)>=0.001):
            self._v848_quiet_pairs = 0
        try:
            fault = self.v848_observe_braked_pose(now)
        except Exception as e:
            return self.pause_abort("BRAKE OBSERVATION: "+str(e))
        if fault is not None:
            return self.pause_abort(fault)
        budget = self.v848_pause_budget(now)
        if now-self.pause_start>=budget:
            print(f"V848 RECOVERY TIMEOUT | Budget={budget:.1f} | QuietPairs={self._v848_quiet_pairs} | Travel={self.pause_travel:.4f}",flush=True)
            return self.pause_abort("TIMEOUT")
        try:
            x,y,yaw,ve,vt,v,stamp,scan_stamp = self.read_measurements()
        except Exception as e:
            reason = str(e)
            if reason not in self.TRANSIENT:
                return self.pause_abort(reason)
            self.reset_pause_ready()
            if self.pause_last_fault != reason:
                print("SAFE PAUSE WAIT:",reason,flush=True)
                self.pause_faults.append(reason)
                self.pause_last_fault = reason
            return
        self.pause_last_fault = None
        if stamp != self.pause_last_stamp:
            movement = math.hypot(x-self.pause_last_pose[0],y-self.pause_last_pose[1])
            self.pause_travel += movement
            self.distance += movement
            self.pause_last_pose = (x,y)
            self.last_pose = (x,y)
            self.pause_last_stamp = stamp
        self.peak = max(self.peak,v)
        if self.pause_travel>self.pause_max_travel:
            return self.pause_abort("STOPPING TRAVEL LIMIT")
        if v>=self.emergency_speed:
            return self.pause_abort("SPEED LIMIT")
        feedback_fault = self.v848_feedback_fault(ve,vt)
        if feedback_fault not in (None,"RECOVERABLE SPEED FEEDBACK MISMATCH"):
            return self.pause_abort(feedback_fault)
        # Validate current footprint, including during braking. The unobserved
        # interval cannot be retrospectively proven collision-free.
        if not self.footprint_safe(x,y,yaw):
            return self.pause_abort("MAP FOOTPRINT")
        ranges = np.asarray(self.scan.ranges)
        angles = self.scan.angle_min+np.arange(len(ranges))*self.scan.angle_increment
        valid = np.isfinite(ranges)&(ranges>=self.scan.range_min)&(ranges<=self.scan.range_max)
        known = valid|np.isposinf(ranges)
        zone = np.abs(angles)<=math.radians(110)
        lx = 0.2733+ranges[valid]*np.cos(angles[valid])
        ly = ranges[valid]*np.sin(angles[valid])
        if zone.sum()<10 or known[zone].mean()<0.90:
            return self.pause_abort("INVALID LIDAR")
        if np.any((lx>=-self.rear)&(lx<=self.front)&(np.abs(ly)<=self.half_width)):
            return self.pause_abort("LIDAR FOOTPRINT HIT")
        if feedback_fault is not None:
            # Still validate the footprint above. No velocity from a mismatched
            # packet can count toward stationarity or resume readiness.
            self._v848_quiet_pairs = 0
            self.reset_pause_ready()
            self.pause_aligned = False
            if now-self.pause_start>=2.5:
                return self.pause_abort("PERSISTENT SPEED FEEDBACK MISMATCH")
            if self.pause_last_fault != feedback_fault:
                print("V848 BRAKED MISMATCH WAIT | "+feedback_fault,flush=True)
                self.pause_last_fault = feedback_fault
            return
        if v>=0.01 or abs(self.actual_throttle)>=0.001:
            self._v848_quiet_pairs = 0
            if now-self.pause_start>=self.pause_timeout:
                return self.pause_abort("MOTION DURING EXTENDED WAIT")
            self.reset_pause_ready()
            self.pause_aligned = False
            return
        # Require only post-pause matched packets for readiness.
        if int(round(stamp*1e9))<=self.pause_start_ns:
            self.reset_pause_ready()
            return
        self.blocked = None
        self.proposed = None
        # Start steering from measured angle after the stop, not a stale command.
        if not self.pause_aligned:
            self.steer = self.actual_steering
            self.pause_aligned = True
        try:
            super().control()  # Full dynamic horizon (not stationary shortcut).
        except Exception as e:
            return self.pause_abort("PREDICTION EXCEPTION: "+str(e))
        if self.blocked is not None:
            if str(self.blocked) in self.TRANSIENT:
                self.reset_pause_ready()
                return
            return self.pause_abort(self.blocked)
        if self.proposed is None or not all(math.isfinite(a) for a in self.proposed):
            return self.pause_abort("INVALID CONTROLLER OUTPUT")
        if abs(self.path_cte)>self.normal_cte_limit or abs(self.path_heading_error)>math.radians(10):
            return self.pause_abort("PATH TRACKING ERROR")
        self.max_cte = max(self.max_cte,abs(self.path_cte))
        desired = float(self.proposed[0])
        self.held_steer = desired
        self.throttle = 0.0
        self.last_speed_update = time.monotonic()
        self.send(desired,0.0)
        if (self.get_clock().now().nanoseconds/1e9-stamp>self.sensor_timeout
                or time.monotonic()-self.throttle_time>self.sensor_timeout
                or time.monotonic()-self.steer_time>self.sensor_timeout):
            self.reset_pause_ready()
            return
        if abs(self.actual_steering-desired)>math.radians(0.5):
            self.reset_pause_ready()
            return
        now = time.monotonic()
        if self.pause_ready_since is None:
            self.pause_ready_since = now
        self.pause_samples.add(scan_stamp)
        if len(self.pause_samples)<5 or now-self.pause_ready_since<1.0:
            return
        if not self.owns_commands():
            return self.pause_abort("COMMAND CONNECTION LOST")
        # Account for the observed movement while braking exactly once.
        delta = (self.idx-self.last_idx+self.n//2)%self.n-self.n//2
        if not 0<=delta<=10:
            return self.pause_abort("WAYPOINT JUMP OR REVERSE PROGRESS")
        arc = sum(float(self.ds[(self.last_idx+j)%self.n]) for j in range(delta))
        # A small allowance covers waypoint discretization and last-cycle update.
        if arc>self.pause_travel+0.10:
            return self.pause_abort("INCONSISTENT PATH PROGRESS")
        self.lap_steps += delta
        self.lap_progress += arc
        self.last_idx = self.idx
        self.best_steps = max(self.best_steps,self.lap_steps)
        self.last_progress_time = now
        self.pause_total_elapsed += max(0.0,now-self.pause_start)
        self.sync_resume_count += 1
        self.finish_prev=None
        self.endurance_prev_stamp=None
        self.phase = "DRIVE"
        self.throttle = 0.0
        self.last_speed_update = now-self.speed_update_period
        print(f"SAFE RESUME: PASS | WP={self.idx} | Progress={(100.0 if self.finish_crossed else self.endurance_progress()):.2f}% | Travel={self.pause_travel:.3f} m | Pause={now-self.pause_start:.2f} s",flush=True)
        # Positive throttle is possible only on a subsequent checked DRIVE cycle.

    def brake(self, reason, normal=False):
        if (self.phase == "DRIVE" and not normal
                and str(reason) in self.TRANSIENT and self.last_pose is not None
                and self.last_idx is not None):
            if (self.sync_pause_count<self.pause_limit
                    and self.pause_total_elapsed<self.pause_total_budget):
                return self.begin_sensor_pause(reason)
            reason = "SENSOR PAUSE LIMIT: "+str(reason)

        if self.phase == "BRAKE" and not normal:

            self.normal_cut = False
            self.settled = None
            self.scan_stamps.clear()
            self.brake_faults.add(str(reason))

        if self.phase != "BRAKE":

            print(
                "CONTINUOUS THROTTLE CUT:",
                reason,
                flush=True
            )

            self.phase = "BRAKE"
            self.phase_start = time.monotonic()

            self.finish_reason = reason
            self.normal_cut = normal
            self.cut_distance = self.distance
            self.scan_stamps.clear()
            self.settled = None

        self.send(self.held_steer, 0.0)

    def endurance_event(self, kind, **fields):
        data = dict(event=kind, gate_wp=self.finish_idx, **fields)
        self.endurance_events.publish(String(data=json.dumps(data, allow_nan=False)))

    def endurance_crossing(self, x, y):
        # One geometrically verified crossing per target, at distinct aligned stamps.
        stamp = self.sync_last_stamp
        if not isinstance(stamp,int):
            raise RuntimeError('INVALID ENDURANCE STAMP')
        prior_stamp = self.endurance_prev_stamp
        if prior_stamp is not None and stamp <= prior_stamp:
            if stamp < prior_stamp:
                raise RuntimeError('REVERSED ENDURANCE STAMP')
            return False
        prior = self.finish_prev
        self.endurance_prev_stamp = stamp
        if not self.check_finish_crossing(x,y):
            return False
        if prior is None or prior_stamp is None or not 0 < stamp-prior_stamp <= 350_000_000:
            raise RuntimeError('UNVERIFIED GATE CROSSING INTERVAL')
        side0=prior[2]; side1=self.finish_prev[2]
        crossing_ns=prior_stamp+round((stamp-prior_stamp)*(-side0)/(side1-side0))
        if self.endurance_start_ns is None:
            self.endurance_start_ns=crossing_ns
            self.endurance_last_ns=crossing_ns
            self.endurance_pause_base=self.sync_pause_count
            self.endurance_recovery_base=self.recovery_count
            print('ENDURANCE START | WP=25 | Lap=1/10 | 10 FULL CLOSED LOOPS',flush=True)
            self.endurance_event('START', stamp_ns=crossing_ns, laps=10)
        else:
            elapsed=(crossing_ns-self.endurance_last_ns)/1e9
            if elapsed<=0 or len(self.endurance_times)>=10:
                raise RuntimeError('INVALID LAP TIMING')
            self.endurance_times.append(elapsed)
            count=len(self.endurance_times)
            total=(crossing_ns-self.endurance_start_ns)/1e9
            best=min(self.endurance_times)
            pauses=self.sync_pause_count-self.endurance_pause_base
            rec=self.recovery_count-self.endurance_recovery_base
            self.endurance_writer.writerow([count,f'{elapsed:.6f}',f'{total:.6f}',f'{best:.6f}',crossing_ns,pauses,rec])
            self.endurance_csv.flush()
            self.endurance_last_ns=crossing_ns
            self.endurance_pause_base=self.sync_pause_count
            self.endurance_recovery_base=self.recovery_count
            print(f'LAP COMPLETED {count}/10 | LapTime={elapsed:.2f} s | BestLap={best:.2f} s | Total={total:.2f} s | Pauses={pauses} | Recoveries={rec}',flush=True)
            self.endurance_event('LAP',lap=count,lap_seconds=elapsed,best_seconds=best,total_seconds=total,stamp_ns=crossing_ns,pauses=pauses,recoveries=rec)
            if count==10:
                return True
        # Never stop or reset propulsion, steering, waypoint history or planner here.
        self.finish_steps += self.n
        return False

    def endurance_status(self):
        if self.endurance_start_ns is None:
            return 'Approach=WP25 | Lap=0/10 | LapTime=-- | BestLap=-- | '
        stamp=self.sync_last_stamp
        elapsed=max(0.0,(stamp-self.endurance_last_ns)/1e9) if isinstance(stamp,int) else 0.0
        best=f'{min(self.endurance_times):.2f} s' if self.endurance_times else '--'
        return f'Lap={min(10,len(self.endurance_times)+1)}/10 | LapTime={elapsed:.2f} s | BestLap={best} | '

    def endurance_progress(self):
        if self.start_idx is None or self.endurance_start_ns is None:
            return 0.0
        return min(100.0,max(0.0,100*(self.lap_steps-(self.finish_idx-self.start_idx))/(10*self.n)))

    def check_finish_crossing(self, x, y):

        fx,fy = self.xy[self.finish_idx]
        nx,ny = self.xy[(self.finish_idx+1)%self.n]

        tx = float(nx-fx)
        ty = float(ny-fy)

        length = math.hypot(tx,ty)

        if length<=1e-8:
            raise RuntimeError("INVALID FINISH GEOMETRY")

        tx /= length
        ty /= length

        side = (x-fx)*tx+(y-fy)*ty
        lateral = -(x-fx)*ty+(y-fy)*tx

        previous = self.finish_prev

        self.finish_prev = (
            x,y,side,lateral,self.lap_steps
        )

        if previous is None:
            return False

        px,py,old_side,old_lateral,old_steps = previous

        if not (
            self.finish_steps-1
            <=self.lap_steps
            <=self.finish_steps+5
            and self.finish_steps-6
            <=old_steps
            <=self.finish_steps+1
            and self.lap_steps>=old_steps
        ):
            return False

        if not old_side<0.0<=side:
            return False

        if not 0.0<math.hypot(x-px,y-py)<=0.30:
            return False

        alpha = -old_side/(side-old_side)

        crossing_lateral = (
            old_lateral+
            alpha*(lateral-old_lateral)
        )

        return abs(crossing_lateral)<=0.10

    def v848_finish_transient(self, now, ve, vt, v):
        # Only consider the brief, braked, post-finish wheel/pose disagreement.
        # Never use it to authorize propulsion or count a moving sample as stopped.
        wheels=(self.enc_speed['left'],self.enc_speed['right'])
        stamp=self.sync_last_stamp
        if not (self.phase=='BRAKE' and self.finish_crossed and self.normal_cut
                and self.finish_reason=='FINISH LINE WP25 CROSSED'
                and not self.brake_faults and isinstance(stamp,int)
                and all(math.isfinite(z) for z in (*wheels,ve,vt,v,self.velocity_error,self.actual_throttle))
                and 0.0<=now-self.phase_start<=0.65
                and abs(self.actual_throttle)<0.001
                and max(abs(z) for z in wheels)<=0.02
                and abs(ve)<=0.02 and 0.0<=vt<=0.30 and 0.0<=v<=0.30
                and 0.15<self.velocity_error<=0.30):
            return False
        seen=getattr(self,'_v848_finish_transient_stamps',set())
        if stamp not in seen:
            seen.add(stamp)
            self._v848_finish_transient_stamps=seen
            print(f'V848 POST-FINISH TRANSIENT MISMATCH | Encoder={ve:.4f} | TF={vt:.4f} | Error={self.velocity_error:.4f} | waiting for confirmed stop',flush=True)
        return True

    def v848_preflight_steer(self, now, x, y, yaw, v, clear):
        # Overlap steering preparation with existing stationary preflight.
        # The PRE_STEER phase still rechecks position, steering and fresh data.
        if not (clear and v<0.01 and abs(self.actual_throttle)<0.001):
            self.settled=None
            self._v848_preflight_origin=None
            self.send(0.0,0.0)
            return False
        origin=getattr(self,'_v848_preflight_origin',None)
        if origin is None:
            origin=(x,y,yaw)
            self._v848_preflight_origin=origin
        if (math.hypot(x-origin[0],y-origin[1])>0.005
                or abs((yaw-origin[2]+math.pi)%(2*math.pi)-math.pi)>math.radians(0.5)):
            self.settled=None
            self._v848_preflight_origin=None
            self.send(0.0,0.0)
            return False
        steering,_=self.proposed
        self.held_steer=steering
        self.send(steering,0.0)
        if abs(self.actual_steering-steering)<=math.radians(0.5):
            if self.settled is None:
                self.settled=now
        else:
            self.settled=None
        return True

    def v848_preflight_ready(self, now):
        if self.clear_since is None or len(self.scan_stamps)<5:
            return False
        if now-self.clear_since>=1.0:
            return True
        return (now-self.clear_since>=0.60 and self.settled is not None
                and now-self.settled>=0.60
                and max(self.scan_stamps)-min(self.scan_stamps)>=0.60-1e-6)

    def control(self):

        if self.phase == "WARMUP":
            return

        if self.phase == "SENSOR_PAUSE":
            return self.sensor_pause_control()

        now = time.monotonic()

        connected = (
            self.count_publishers(self.st)==1
            and self.count_publishers(self.tt)==1
            and self.live_steer.get_subscription_count()==1
            and self.live_throttle.get_subscription_count()==1
        )

        if self.phase == "DONE":

            self.send(self.held_steer,0.0)
            return

        if (
            self.phase == "BRAKE"
            and now-self.phase_start>5.0
        ):

            self.send(self.held_steer,0.0)

            print("FULL LAP: NOT PASSED")
            print("Reason: STOP CONFIRMATION TIMEOUT")
            print("Brake faults:", sorted(self.brake_faults))

            self.phase = "DONE"
            return

        if (
            self.phase == "DRY_RUN"
            and now-self.created>15.0
        ):

            self.send(0.0,0.0)

            print("FULL LAP: PREFLIGHT FAILED")

            self.phase = "DONE"
            return

        if not connected:

            if self.phase != "DRY_RUN":
                self.brake("COMMAND CONNECTION LOST")

            else:
                self.clear_since=None
                self.scan_stamps.clear()
                self.settled=None
                self._v848_preflight_origin=None
                self.send(0.0,0.0)
                if now-self.created>15:
                    print("PREFLIGHT FAIL: COMMAND CONNECTION")
                    self.phase = "DONE"
            return

        self.blocked = None
        self.proposed = None
        try:
            x,y,yaw,ve,vt,v,stamp,scan_stamp = self.read_measurements()
        except Exception as e:
            if self.phase == "DRY_RUN":
                self.clear_since = None
                self.scan_stamps.clear()
                self.settled = None
                self._v848_preflight_origin = None
                self.send(0.0,0.0)
            else:
                if self.phase == "BRAKE":
                    self.brake_faults.add(str(e))
                    self.scan_stamps.clear()
                self.brake(str(e))
            return

        if (self.phase=="DRY_RUN" and hasattr(self,"_join_stamp")
                and self.sync_last_stamp<=self._join_stamp):
            self.send(self.held_steer,0.0)
            return

        finish_transient = False
        if self.phase != "BRAKE":
            if self.phase == "DRIVE" and v>=self.emergency_speed:
                self.blocked = "SPEED LIMIT"
            else:
                super().control()
        else:
            # Brake remains latched. Do not re-run moving-path prediction or
            # use a rejected velocity to claim the car is stopped.
            if self.velocity_error>0.15:
                finish_transient = self.v848_finish_transient(now,ve,vt,v)
                if not finish_transient:
                    self.brake_faults.add("ALIGNED ENCODER-TF MISMATCH")
                    self.normal_cut = False
                self.settled = None
                self.scan_stamps.clear()
            if not self.footprint_safe(x,y,yaw):
                self.brake_faults.add("MAP FOOTPRINT DURING BRAKE")
                self.normal_cut = False
            ranges = np.asarray(self.scan.ranges)
            angles = self.scan.angle_min+np.arange(len(ranges))*self.scan.angle_increment
            valid = np.isfinite(ranges)&(ranges>=self.scan.range_min)&(ranges<=self.scan.range_max)
            known = valid|np.isposinf(ranges)
            zone = np.abs(angles)<=math.radians(110)
            lx = 0.2733+ranges[valid]*np.cos(angles[valid])
            ly = ranges[valid]*np.sin(angles[valid])
            if zone.sum()<10 or known[zone].mean()<0.90 or np.any((lx>=-self.rear)&(lx<=self.front)&(np.abs(ly)<=self.half_width)):
                self.brake_faults.add("LIDAR INVALID OR FOOTPRINT HIT DURING BRAKE")
                self.normal_cut = False
            self.proposed = (self.held_steer,0.0)

        now = time.monotonic()

        clear = (
            self.blocked is None
            and self.proposed is not None
            and all(
                math.isfinite(z)
                for z in self.proposed
            )
        )

        if self.origin is not None:

            if self.phase == "PRE_STEER":

                self.distance = math.hypot(
                    x-self.origin[0],
                    y-self.origin[1]
                )

            elif self.last_pose is not None:

                movement = math.hypot(
                    x-self.last_pose[0],
                    y-self.last_pose[1]
                )

                self.distance += movement

            self.last_pose = (x,y)

            self.peak = max(self.peak,v)

        # ==============================
        # Phase 1: Dry-run verification
        # ==============================

        if self.phase == "DRY_RUN":

            if clear and (
                not getattr(self,"_join_idx",232)-2 <= self.idx <= getattr(self,"_join_idx",233)+2
                or math.hypot(
                    x-getattr(self,"_join_pose",(-0.2295,7.6864,0))[0],
                    y-getattr(self,"_join_pose",(-0.2295,7.6864,0))[1]
                )>0.025
                or abs(self.path_cte)>0.08
                or abs(
                    (self.yaw[self.idx]-yaw+math.pi)
                    %(2*math.pi)-math.pi
                )>math.radians(10)
            ):

                self.send(0.0,0.0)
                print("PREFLIGHT FAIL: WRONG POSITION")
                self.phase = "DONE"
                return

            if self.v848_preflight_steer(now,x,y,yaw,v,clear):

                if self.clear_since is None:
                    self.clear_since = now

                self.scan_stamps.add(scan_stamp)

            else:

                self.clear_since = None
                self.scan_stamps.clear()

            if now-self.last_print>=0.5:

                self.last_print = now

                print(
                    f"Preflight | CLEAR={clear} | "
                    f"WP={self.idx} | "
                    f"FreshScans={len(self.scan_stamps)} | "
                    f"Reason={self.blocked}",
                    flush=True
                )

            if self.v848_preflight_ready(now):

                print("DRY RUN PREFLIGHT: PASS")

                self.phase = "PRE_STEER"
                self.phase_start = now
                self.origin = (x,y,yaw)

            elif now-self.created>15:

                print("DRY RUN PREFLIGHT: FAIL")
                self.phase = "DONE"

            if self.phase != "PRE_STEER":
                return

        # ==============================
        # Phase 2: Steering preparation
        # ==============================

        if self.phase == "PRE_STEER":

            if not clear:
                return self.brake(
                    self.blocked or "NO CONTROLLER OUTPUT"
                )

            steering,throttle = self.proposed

            if (
                v>0.01
                or self.distance>0.01
                or abs(self.actual_throttle)>0.001
            ):
                return self.brake("STATIONARY DRIFT")

            self.held_steer = steering

            self.send(steering,0.0)

            if abs(
                self.actual_steering-steering
            ) <= math.radians(0.5):

                if self.settled is None:
                    self.settled = now

                if now-self.settled>=0.60:

                    self.throttle = 0.0

                    entry_cte = abs(self.path_cte)

                    entry_heading = abs(
                        (self.yaw[self.idx]-yaw+math.pi)
                        %(2*math.pi)-math.pi
                    )

                    if (
                        entry_cte<=0.020
                        and entry_heading<=math.radians(3.0)
                    ):

                        self.recovering = False

                        # Permit the first normal,
                        # rate-limited throttle update
                        # after full moving-path validation.

                        self.last_speed_update = (
                            now-self.speed_update_period
                        )

                        print(
                            "SMART LAUNCH: NORMAL TRACKING",
                            flush=True
                        )

                    else:

                        self.recovering = True
                        self.last_speed_update = now

                        print(
                            "SMART LAUNCH: RECOVERY REQUIRED",
                            flush=True
                        )

                    print(
                        f"EntryCTE={entry_cte:.4f} m | "
                        f"EntryHeading={math.degrees(entry_heading):.2f} deg",
                        flush=True
                    )

                    self.phase = "DRIVE"
                    self.phase_start = now

                    self.origin = (x,y,yaw)
                    self.distance = 0.0
                    self.peak = 0.0

                    self.start_idx = self.idx if hasattr(self,"_join_idx") else 30

                    if not (
                        0<=self.start_idx
                        <self.finish_idx<self.n
                    ):
                        return self.brake(
                            "INVALID FINISH CONFIGURATION"
                        )

                    self.finish_steps = (
                        self.finish_idx-self.start_idx
                    )

                    self.lap_length = float(
                        self.ds[
                            self.start_idx:self.finish_idx
                        ].sum()+10*self.ds.sum()
                    )

                    self.finish_crossed = False
                    self.finish_prev = None

                    print(
                        "RACE MODE: V848 ENDURANCE - 10 FULL CLOSED LAPS",
                        flush=True
                    )

                    print(
                        "TIMING / FINISH GATE: WP25",
                        flush=True
                    )
                    self.last_idx = self.idx
                    self.last_pose = (x,y)

                    self.origin = (x,y,yaw) if hasattr(self,"_join_idx") else (2.5015,0.1634,yaw)

                    self.lap_steps = (
                        self.idx-self.start_idx
                    )%self.n

                    self.best_steps = self.lap_steps

                    self.lap_progress = float(sum(
                        self.ds[(self.start_idx+j)%self.n]
                        for j in range(self.lap_steps)
                    ))

                    self.distance = 0.0 if hasattr(self,"_join_idx") else 10.0670
                    self.peak = 0.0 if hasattr(self,"_join_idx") else 0.150
                    self.recovery_start = self.distance
                    self.recovery_initial_error = abs(
                        self.path_cte
                    )
                    self.recovery_checked = False

                    print("STARTING NEW AUTONOMOUS LAP" if hasattr(self,"_join_idx") else "RESUMING ORIGINAL LAP")
                    print("Current waypoint:",self.idx)
                    print(
                        f"Resume progress: "
                        f"{(100.0 if self.finish_crossed else self.endurance_progress()):.2f}%"
                    )

                    self.last_progress_time = now

                    print("FULL LAP DRIVE STARTED")
                    print("Starting waypoint:",self.start_idx)
                    print("Total waypoints:",self.n)
                    print(f"Lap length: {self.lap_length:.3f} m")

            else:

                self.settled = None

            if (
                self.phase == "PRE_STEER"
                and now-self.phase_start>4
            ):
                self.brake("STEERING TIMEOUT")

            return

        # ==============================
        # Phase 3: Continuous driving
        # ==============================

        if self.phase == "DRIVE":

            if not clear:
                return self.brake(
                    self.blocked or "NO CONTROLLER OUTPUT"
                )

            if v>=self.emergency_speed:
                return self.brake("SPEED LIMIT")

            steering,throttle = self.proposed

            if abs(
                self.actual_steering-steering
            )>math.radians(5):

                return self.brake("STEERING TRACKING ERROR")

            idx = self.idx



            cte = self.path_cte
            head = self.path_heading_error

            error = abs(cte)
            self.max_cte = max(self.max_cte,error)

            # Hard safety limits remain active.

            if error > self.recovery_cte_limit:
                return self.brake(
                    "MAXIMUM CROSS TRACK ERROR"
                )

            if abs(head) > math.radians(12):
                return self.brake(
                    "MAXIMUM HEADING ERROR"
                )

            # Automatically enter recovery whenever
            # normal tracking tolerance is exceeded.

            if (
                not self.recovering
                and error > self.normal_cte_limit
            ):

                self.recovering = True

                self.recovery_start = self.distance
                self.recovery_initial_error = error
                self.recovery_checked = False

                self.recovery_count += 1

                print(
                    f"AUTO RECOVERY START | "
                    f"WP={idx} | "
                    f"CTE={cte:+.4f} m | "
                    f"Recovery={self.recovery_count}",
                    flush=True
                )

            if self.recovering:

                recovery_distance = (
                    self.distance-self.recovery_start
                )

                # Exit recovery without stopping.

                if error <= self.recovery_exit_error:

                    self.recovering = False

                    print(
                        f"PATH RECOVERY: PASS | "
                        f"WP={idx} | "
                        f"CTE={cte:+.4f} m | "
                        f"Distance={recovery_distance:.3f} m",
                        flush=True
                    )

                elif (
                    recovery_distance
                    >= self.recovery_max_distance
                ):

                    return self.brake(
                        "RECOVERY DISTANCE LIMIT"
                    )

                # Check whether the controller is
                # actually reducing tracking error.

                elif (
                    recovery_distance >= 0.30
                    and not self.recovery_checked
                ):

                    improvement = (
                        self.recovery_initial_error-error
                    )

                    if improvement < 0.005:

                        return self.brake(
                            "RECOVERY NOT IMPROVING"
                        )

                    self.recovery_checked = True

                    print(
                        f"RECOVERY IMPROVING | "
                        f"Error reduction={improvement:.4f} m",
                        flush=True
                    )

            # Signed cyclic waypoint progress

            delta = (
                (idx-self.last_idx+self.n//2)
                %self.n-self.n//2
            )

            # At most five samples of the 0.05 m path, and consistent with pose movement.
            arc_jump = sum(float(self.ds[(self.last_idx+j)%self.n]) for j in range(delta)) if delta>=0 else sum(float(self.ds[(idx+j)%self.n]) for j in range(-delta))
            if abs(delta)>5 or arc_jump>movement+0.10:
                return self.brake("WAYPOINT JUMP")

            if delta>0:

                for j in range(delta):
                    self.lap_progress += self.ds[
                        (self.last_idx+j)%self.n
                    ]

            elif delta<0:

                for j in range(-delta):
                    self.lap_progress -= self.ds[
                        (self.last_idx-j-1)%self.n
                    ]

            self.lap_steps += delta
            self.last_idx = idx

            if self.lap_steps>self.best_steps:

                self.best_steps = self.lap_steps
                self.last_progress_time = now

            if now-self.last_progress_time>15.0:
                return self.brake("NO PATH PROGRESS")

            # Flying finish checked after safety validation

            # Emergency runtime limit, not a short driving test

            if now-self.phase_start>=1800:
                return self.brake("LAP TIMEOUT")

            if self.recovering and self.speed_target>0.10:
                throttle = 0.0
                self.throttle = 0.0
                self.last_speed_update = now
            # Do not publish positive throttle if path prediction took too long.
            if (self.get_clock().now().nanoseconds/1e9-stamp>self.sensor_timeout
                    or time.monotonic()-self.throttle_time>self.sensor_timeout
                    or time.monotonic()-self.steer_time>self.sensor_timeout):
                print(
                    f"PREDICTION TIMING FAULT | "
                    f"Compute={getattr(self,'prediction_ms',0.0):.2f} ms | "
                    f"Checks={getattr(self,'prediction_checks',0)} | "
                    f"PacketAge={1000*(self.get_clock().now().nanoseconds/1e9-stamp):.2f} ms | "
                    f"Speed={v:.3f} m/s",
                    flush=True
                )
                return self.brake("STALE AFTER PREDICTION")
            self.held_steer = steering

            if not self.owns_commands():
                return self.brake("COMMAND CONNECTION LOST")
            try:
                crossed = self.endurance_crossing(x,y)
            except RuntimeError as e:
                return self.brake(str(e))

            if crossed:

                self.finish_crossed = True

                # No advance slowdown. Cut propulsion
                # only after the finish crossing.
                self.throttle = 0.0

                # Bounded post-finish stopping allowance.
                # This does not alter sensor recovery.
                self.finish_stop_budget = min(
                    0.40,
                    self.stopping_horizon(v+0.18)
                )

                self.brake(
                    "FINISH LINE WP25 CROSSED",
                    True
                )

                print(
                    "FINISH LINE CROSSED | WP=25 | LAPS=10/10",
                    flush=True
                )

                print(
                    f"Finish crossing velocity: {v:.3f} m/s",
                    flush=True
                )

                return

            if self.lap_steps>self.finish_steps+5:
                return self.brake("MISSED FINISH CROSSING")

            self.send(steering,throttle)

            if now-self.last_print>=0.20:

                self.last_print = now

                print(
                    self.endurance_status()+
                    f"Mode={'RECOVERY' if self.recovering else 'TRACKING'} | "
                    f"Progress={(100.0 if self.finish_crossed else self.endurance_progress()):.2f}% | "
                    f"WP={idx}/{self.n} | "
                    f"PathDistance={self.lap_progress:.2f} m | "
                    f"X={x:.4f} | Y={y:.4f} | "
                    f"CTE={cte:+.3f} | "
                    f"Velocity={v:.3f} m/s | "
                    f"Target={self.speed_target:.3f} | Horizon={self.horizon:.2f} | "
                    f"Steer={math.degrees(steering):+.2f} | "
                    f"Throttle={throttle:.4f} | "
                    f"Applied={self.actual_throttle:.3f} | "
                    f"Distance={self.distance:.4f} | "
                    f"PlanCap={self.profile_target:.3f} | "
                    f"GuardReduction={max(0.0,self.profile_target-self.speed_target):.3f} | "
                    f"GovReference={getattr(self,'governor_reference',0.0):.3f} | "
                    f"GovLimit={getattr(self,'governor_limit',0.0):.4f} | "
                    f"SectionCap={self.section_throttle_cap():.4f} | "
                    f"SteerGap={math.degrees(getattr(self,'steering_sync_gap',0.0)):.2f} deg | "
                    f"SteerCap={self.steering_throttle_cap():.4f} | "
                    f"Boost={getattr(self,'racing_boost',False)} | "
                    f"HighSpeed={getattr(self,'high_speed_section',False)} | "
                    f"PredictMs={getattr(self,'prediction_ms',0.0):.2f} | "
                    f"Checks={getattr(self,'prediction_checks',0)}",
                    flush=True
                )

            return

        # ==============================
        # Phase 4: Stop confirmation
        # ==============================

        if self.phase == "BRAKE":

            self.send(self.held_steer,0.0)

            if (
                self.distance-self.cut_distance>(
                    self.finish_stop_budget
                    if self.finish_crossed
                    else 0.08
                )
                or v>self.emergency_speed
                or not clear
                or (self.velocity_error>0.15 and not finish_transient)
            ):
                self.normal_cut = False

            if (
                v<0.01
                and self.velocity_error<=0.15
                and abs(self.actual_throttle)<0.001
            ):

                self.scan_stamps.add(scan_stamp)
                if self.settled is None:
                    self.settled = now

                if (
                    len(self.scan_stamps)>=5
                    and now-self.phase_start>=1.2
                    and now-self.settled>=0.60
                ):

                    print("\n===== FULL LAP RESULT =====")

                    print("Stop reason:",self.finish_reason)
                    print("Starting waypoint:",self.start_idx)
                    print("Automatic recoveries:",self.recovery_count)
                    print(
                        "Automatic sensor pauses:",
                        getattr(self,"sync_pause_count",0)
                    )
                    print("Successful sensor resumes:",self.sync_resume_count)
                    print("Sensor pause faults:",self.pause_faults)
                    print("Finish waypoint:",self.finish_idx)
                    print("Finish crossed:",self.finish_crossed)
                    print("Completed waypoints:",self.lap_steps)
                    print(
                        f"{'Post-finish' if self.finish_crossed else 'Emergency'} stopping distance: "
                        f"{self.distance-self.cut_distance:.3f} m"
                    )
                    print(f"Lap progress: {(100.0 if self.finish_crossed else self.endurance_progress()):.2f}%")
                    print(f"Path distance: {self.lap_progress:.3f} m")
                    print(f"Final WP: {self.idx}")
                    print(f"Final X: {x:.4f}")
                    print(f"Final Y: {y:.4f}")
                    print(f"Final yaw: {math.degrees(yaw):.3f}")
                    print(f"Distance: {self.distance:.4f} m")
                    print(f"Peak velocity: {self.peak:.3f} m/s")
                    print(f"Final velocity: {v:.3f} m/s")
                    print(f"Applied throttle: {self.actual_throttle:.3f}")
                    print(f"Maximum CTE: {self.max_cte:.4f} m")
                    print(f"Maximum prediction horizon: {self.max_horizon_seen:.3f} m")
                    print("Post-finish transient mismatch samples:",len(getattr(self,"_v848_finish_transient_stamps",set())))
                    print("Brake faults:", sorted(self.brake_faults))

                    if (
                        self.normal_cut
                        and self.finish_crossed
                        and len(self.endurance_times)==10
                        and self.lap_steps>=self.finish_steps-1
                        and clear
                        and not self.brake_faults
                        and self.distance-self.cut_distance
                            <=self.finish_stop_budget
                    ):

                        self.result_pass = True
                        print("FULL LAP COMPLETED: PASS")

                    else:

                        print("FULL LAP COMPLETED: NOT PASSED")

                    print(f'ENDURANCE RESULT | Completed={len(self.endurance_times)}/10 | Result={"PASS" if self.result_pass else "NOT PASSED"}',flush=True)
                    self.endurance_event('RESULT',completed=len(self.endurance_times),passed=self.result_pass,pauses=self.sync_pause_count,recoveries=self.recovery_count)
                    self.phase = "DONE"

            else:

                self.settled = None
                self.scan_stamps.clear()

            if (
                self.phase == "BRAKE"
                and now-self.phase_start>5
            ):

                print("STOP CONFIRMATION FAILED")
                self.phase = "DONE"



if __name__ == "__main__":
    rclpy.init()
    node = ContinuousV2()

    try:

        while rclpy.ok() and node.phase != "DONE":
            rclpy.spin_once(node,timeout_sec=0.05)

        print("FULL LAP CONTROLLER FINISHED",flush=True)

    except KeyboardInterrupt:

        pass

    finally:

        if rclpy.ok():

            for _ in range(10):

                node.send(node.held_steer,0.0)
                time.sleep(0.05)

        if node.sync_log is not None:
            node.sync_log.close()
        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()
