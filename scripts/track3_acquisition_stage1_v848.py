import math
import time
import numpy as np
import rclpy

from rclpy.time import Time
from std_msgs.msg import Float32

from track3_controller_v2 import Track3ControllerV2


class FirstManeuver(Track3ControllerV2):

    def __init__(self):

        super().__init__()

        prefix = "/autodrive/f1tenth_1/"

        self.st = prefix+"steering_command"
        self.tt = prefix+"throttle_command"

        self.live_steer = self.create_publisher(
            Float32,self.st,10
        )

        self.live_throttle = self.create_publisher(
            Float32,self.tt,10
        )

        self.target = math.radians(-12)

        # Temporary startup core envelope.
        # Original V2 controller remains unchanged.

        self.front = 0.40
        self.rear = 0.15
        self.half_width = 0.15

        xx,yy = np.meshgrid(
            np.arange(-0.15,0.401,0.01),
            np.arange(-0.15,0.151,0.01)
        )

        self.local_x = xx.ravel()
        self.local_y = yy.ravel()

        self.phase = "WAIT"
        self.created = time.monotonic()
        self.phase_start = self.created

        self.origin = None
        self.settled = None

        self.peak_speed = 0.0
        self.max_distance = 0.0
        self.last_print = 0.0

        self.held_steer = 0.0
        self.goal = 0.560
        self.pulse_origin = 0.0
        self.pulse_count = 1
        self.stage_start = None
        self._v848_pause = None
        self._v848_last_good = None
        self._v848_last_brake_stopped = False
        self._v848_recoveries = 0
        self._v848_tf_stamp = None


        print("FIRST MANEUVER READY",flush=True)

    def send(self,steering,throttle):

        self.live_steer.publish(Float32(
            data=float(steering/math.radians(30))
        ))

        self.live_throttle.publish(Float32(
            data=float(throttle)
        ))

    def abort(self,reason):

        if self.phase != "ABORT":

            print(
                "MANEUVER ABORT:",reason,
                flush=True
            )

        self.phase = "ABORT"
        self.send(self.held_steer,0.0)

    def footprint_safe(self,x,y,yaw):

        c,s = math.cos(yaw),math.sin(yaw)

        gx = x+c*self.local_x-s*self.local_y
        gy = y+s*self.local_x+c*self.local_y

        cols = np.floor(
            (gx-self.ox)/self.res
        ).astype(int)

        rows = self.h-1-np.floor(
            (gy-self.oy)/self.res
        ).astype(int)

        inside = (
            (rows>=0)&(rows<self.h)
            &(cols>=0)&(cols<self.w)
        )

        if not inside.all():
            return False

        return bool(
            self.clearance[rows,cols].min()
            >= 0.10-1e-8
        )

    def snapshot(self):

        now = time.monotonic()

        if any(
            side not in self.enc_speed
            or now-self.enc_time.get(side,0)>0.35
            for side in ("left","right")
        ):
            raise RuntimeError("STALE ENCODER")

        if (
            self.scan is None
            or now-self.scan_time>0.35
            or self.actual_steering is None
            or self.actual_throttle is None
            or now-self.steer_time>0.35
            or now-self.throttle_time>0.35
        ):
            raise RuntimeError("STALE SENSOR")

        tf = self.buffer.lookup_transform(
            "track3_map","f1tenth_1",Time()
        )

        stamp = Time.from_msg(
            tf.header.stamp
        ).nanoseconds/1e9

        ros_now = (
            self.get_clock().now().nanoseconds/1e9
        )

        if not -0.1<=ros_now-stamp<=0.35:
            raise RuntimeError("STALE TF")

        p = tf.transform.translation
        q = tf.transform.rotation

        x,y = p.x,p.y

        yaw = math.atan2(
            2*(q.w*q.z+q.x*q.y),
            1-2*(q.y*q.y+q.z*q.z)
        )

        if self.tf_previous is not None:

            px,py,pt = self.tf_previous
            dt = stamp-pt

            if dt>=0.03:

                self.tf_speed = (
                    math.hypot(x-px,y-py)/dt
                )

                self.tf_previous = (x,y,stamp)

        else:
            self.tf_previous = (x,y,stamp)

        v_encoder = 0.5*(
            self.enc_speed["left"]
            +self.enc_speed["right"]
        )

        if not all(math.isfinite(v) for v in [
            x,y,yaw,v_encoder,self.tf_speed,
            self.actual_steering,self.actual_throttle
        ]):
            raise RuntimeError("INVALID FEEDBACK")

        if v_encoder < -0.02:
            raise RuntimeError("REVERSE MOVEMENT")

        v = max(abs(v_encoder),self.tf_speed)

        scan = self.scan

        scan_stamp = (
            scan.header.stamp.sec
            +scan.header.stamp.nanosec/1e9
        )

        if not -0.1<=ros_now-scan_stamp<=0.35:
            raise RuntimeError("STALE LIDAR")

        if abs(scan_stamp-stamp)>0.20:
            raise RuntimeError("TF-LIDAR TIME MISMATCH")

        r = np.asarray(scan.ranges)

        angles = (
            scan.angle_min
            +np.arange(len(r))*scan.angle_increment
        )

        valid = (
            np.isfinite(r)
            &(r>=scan.range_min)
            &(r<=scan.range_max)
        )

        known = valid | np.isposinf(r)

        zone = np.abs(angles)<=math.radians(110)

        if zone.sum()<10 or known[zone].mean()<0.90:
            raise RuntimeError("INVALID LIDAR")

        points = np.column_stack([
            0.2733+r[valid]*np.cos(angles[valid]),
            r[valid]*np.sin(angles[valid])
        ])

        self._v848_tf_stamp = stamp
        return x,y,yaw,v,points


    # V8.1.5 BRAKE SENSOR RECOVERY

    def v848_sensor_key(self):

        return (
            self.enc_time["left"],
            self.enc_time["right"],
            self._v848_tf_stamp,
            self.scan.header.stamp.sec*1000000000
                +self.scan.header.stamp.nanosec,
            self.scan_time,
            self.steer_time,
            self.throttle_time
        )

    def v848_recovery_timeout(self, now, hold, reason):
        if now-hold["start"] < hold["budget"]:
            return False
        print(f"V848 RECOVERY TIMEOUT | Reason={reason} | "
              f"Arc={getattr(self,'_arc_number',1)} | Pulse={self.pulse_count} | "
              f"Elapsed={now-hold['start']:.3f} | Budget={hold['budget']:.1f} | "
              f"FreshSets={hold['samples']} | ObservedTravel={hold['travel']:.4f} | "
              f"LeftAge={now-self.enc_time.get('left',0):.3f} | "
              f"RightAge={now-self.enc_time.get('right',0):.3f} | "
              f"ScanAge={now-self.scan_time:.3f} | SteerAge={now-self.steer_time:.3f} | "
              f"ThrottleAge={now-self.throttle_time:.3f}",flush=True)
        self.abort("ACQ SENSOR RECOVERY TIMEOUT")
        return True

    def v848_sensor_pause(self, now, reason):

        self.send(self.held_steer, 0.0)

        if self.phase != "BRAKE":
            return self.abort(reason)

        if getattr(self, "_steering_hold", None) is not None:
            return self.abort("CONCURRENT STEERING SENSOR FAULT")

        hold = self._v848_pause

        if hold is None:

            if reason != "STALE ENCODER":
                return self.abort(reason)

            if self._v848_last_good is None:
                return self.abort("NO VERIFIED PRE-PAUSE POSE")

            if self._v848_recoveries >= 3:
                return self.abort("ACQ SENSOR RECOVERY LIMIT")

            self._v848_recoveries += 1

            x,y,yaw,key = self._v848_last_good

            hold = {
                "start": now,
                "budget": 8.0 if self._v848_last_brake_stopped else 4.0,
                "xy": (x,y),
                "travel": 0.0,
                "key": key,
                "stable": None,
                "pose": None,
                "samples": 0
            }

            self._v848_pause = hold
            print(f"V848 RECOVERY WAIT | Budget={hold['budget']:.1f} s | "
                  f"LastBrakeStopped={self._v848_last_brake_stopped}",flush=True)

            print(
                f"ACQ SENSOR DIAGNOSTIC | Reason={reason} | "
                f"Phase={self.phase} | Pulse={self.pulse_count} | "
                f"LeftAge={now-self.enc_time.get('left',0):.3f} | "
                f"RightAge={now-self.enc_time.get('right',0):.3f} | "
                f"ScanAge={now-self.scan_time:.3f} | "
                f"SteerAge={now-self.steer_time:.3f} | "
                f"ThrottleAge={now-self.throttle_time:.3f}",
                flush=True
            )

            print(
                f"BRAKE SENSOR PAUSE "
                f"{self._v848_recoveries}/3: START",
                flush=True
            )

        hold["stable"] = None
        hold["pose"] = None
        hold["samples"] = 0
        self.settled = None

        if self.v848_recovery_timeout(now,hold,reason):
            return

        if (
            self.stage_start is not None
            and now-self.stage_start > 150
        ):
            return self.abort("STAGE TIMEOUT")

    def v848_recover_brake(self, now, x, y, yaw, v):

        self.send(self.held_steer, 0.0)

        hold = self._v848_pause

        if self.v848_recovery_timeout(now,hold,"FRESH SNAPSHOT / SETTLING"):
            return

        px,py = hold["xy"]

        hold["travel"] += math.hypot(x-px,y-py)
        hold["xy"] = (x,y)

        if hold["travel"] > 0.08:
            return self.abort("ACQ RECOVERY TRAVEL LIMIT")

        if abs(self.actual_steering-self.target)>math.radians(0.5):
            return self.abort("ACQ RECOVERY STEERING ERROR")

        wheels = [
            self.enc_speed["left"],
            self.enc_speed["right"]
        ]

        if not all(math.isfinite(w) for w in wheels):
            return self.abort("INVALID RECOVERY WHEEL SPEED")

        if (
            now-hold["start"] > 0.75
            and abs(self.actual_throttle)>0.001
        ):
            return self.abort("ACQ RECOVERY THROTTLE NOT ZERO")

        key = self.v848_sensor_key()

        stopped = (
            v < 0.01
            and max(abs(w) for w in wheels)<0.01
            and abs(self.tf_speed)<0.01
            and abs(self.actual_throttle)<0.001
        )

        if not stopped:

            # Revoke the extended wait if new valid data indicates motion.
            hold["budget"] = 4.0
            if self.v848_recovery_timeout(now,hold,"MOTION OBSERVED"):
                return
            hold["stable"] = None
            hold["pose"] = None
            hold["samples"] = 0

            hold["key"] = tuple(
                max(a,b)
                for a,b in zip(key,hold["key"])
            )

            return

        if hold["pose"] is not None:

            sx,sy,syaw = hold["pose"]

            drift = math.hypot(x-sx,y-sy)

            yaw_drift = abs(
                (yaw-syaw+math.pi)%(2*math.pi)-math.pi
            )

            if drift>0.005 or yaw_drift>math.radians(0.5):

                hold["stable"] = None
                hold["pose"] = None
                hold["samples"] = 0

        if min(key[0],key[1],key[4],key[5],key[6])<=hold["start"]:
            return

        if not all(a>b for a,b in zip(key,hold["key"])):
            return

        hold["key"] = key

        if hold["stable"] is None:
            hold["stable"] = now
            hold["pose"] = (x,y,yaw)

        hold["samples"] += 1
        # Two advancing, stationary feedback sets permit extra BRAKE wait.
        # Never reset the absolute start time or relax resume criteria.
        if hold["samples"] >= 2 and hold["budget"] == 4.0:
            hold["budget"] = 8.0
            print("V848 RECOVERY WAIT EXTENDED | Fresh stationary sets >= 2 | Budget=8.0 s",flush=True)

        if (
            now-hold["stable"]>=0.60
            and hold["samples"]>=4
        ):

            print(
                f"BRAKE SENSOR RECOVERY: PASS | "
                f"FreshSets={hold['samples']} | "
                f"ObservedTravel={hold['travel']:.4f} m | "
                f"PauseTime={now-hold['start']:.3f} s",
                flush=True
            )

            self._v848_pause = None
            self.phase = "BRAKE"
            self.phase_start = now
            self.settled = None

        return

    # V848: verify independent fresh feedback before shortening a brake hold.
    def v848_brake_ready(self, now, x, y, yaw, v, final_pulse):
        wheels = (self.enc_speed["left"], self.enc_speed["right"])
        stopped = (
            all(math.isfinite(z) for z in (*wheels, v, self.tf_speed,
                                           self.actual_throttle, self.actual_steering))
            and 0.0 <= v < 0.01
            and max(abs(z) for z in wheels) < 0.01
            and abs(self.tf_speed) < 0.01
            and abs(self.actual_throttle) < 0.001
            and abs(self.actual_steering-self.target) <= math.radians(0.5)
        )
        if not stopped:
            self.settled = None
            self._v848_settle = None
            return False

        key = self.v848_sensor_key()
        # snapshot() has already checked freshness and current geometry.
        if not all(math.isfinite(z) for z in key):
            self.settled = None
            self._v848_settle = None
            return False
        if min(key[i] for i in (0,1,4,5,6)) <= self.phase_start:
            self.settled = None
            self._v848_settle = None
            return False

        state = getattr(self, "_v848_settle", None)
        if self.settled is None or state is None or state["phase"] != self.phase_start:
            self.settled = now
            self._v848_settle = {"phase": self.phase_start, "key": key,
                                 "first": key, "pose": (x,y,yaw), "count": 1}
            return False

        px,py,pyaw = state["pose"]
        if (math.hypot(x-px,y-py)>0.005
                or abs((yaw-pyaw+math.pi)%(2*math.pi)-math.pi)>math.radians(0.5)
                or any(a<b for a,b in zip(key,state["key"]))):
            self.settled = None
            self._v848_settle = None
            return False
        if not all(a>b for a,b in zip(key,state["key"])):
            return False
        state["key"] = key
        state["count"] += 1
        minimum = 0.95 if final_pulse else 0.90
        if (now-self.phase_start < minimum or now-self.settled < 0.60
                or state["count"] < 4):
            return False
        # Require a sustained time span in both independent source clocks.
        if (key[2]-state["first"][2] < 0.60-1e-6
                or (key[3]-state["first"][3])/1e9 < 0.60-1e-6):
            return False
        print(f"V848 BRAKE READY | Pulse={self.pulse_count} | "
              f"Brake={now-self.phase_start:.3f} | Stable={now-self.settled:.3f} | "
              f"FreshSets={state['count']} | Final={final_pulse}", flush=True)
        return True

    # V848 experimental bounded motion, only on the early part of each arc.
    # The caller has already passed snapshot, footprint, steering and trajectory checks.
    def v848_extended_throttle(self, arc):
        # Far from endpoint only. Near approach uses the original command.
        # Reduce propulsion before reaching the pulse speed guard.
        # Both arcs use this method, including the BRAKE-to-DRIVE transition.
        guard = max(abs(self.enc_speed['left']),abs(self.enc_speed['right']),abs(self.tf_speed))
        # Allow for actuator response before the next distance-dependent speed guard.
        # Reduction only: the previous throttle policy remains an upper bound.
        if self.goal-arc <= 0.18:
            # Maintain a little propulsion while still far from the stop.
            # Original hard speed guard, endpoint and braking remain unchanged.
            left,right=self.enc_speed['left'],self.enc_speed['right']
            if (self.goal-arc>0.115 and guard<0.100
                    and all(math.isfinite(z) for z in (left,right,self.tf_speed,self.actual_throttle))
                    and min(left,right)>=0.0 and abs(left-right)<=0.025
                    and abs(abs((left+right)/2)-self.tf_speed)<=0.012
                    and 0<=self.actual_throttle<=0.005000001):
                return 0.005
            return 0.004
        remaining = self.goal-arc-max(0.04,min(0.10,0.02+0.45*guard))
        # Faster only in the early part of each arc. Hysteresis uses applied feedback.
        # Keep the .007 launch, but avoid jumping straight from .007 to .004
        # when speed approaches the far-zone guard. No change to approach zone.
        if remaining > 0.24:
            if guard < 0.135:
                return 0.007
            if guard < 0.158:
                return 0.006
            if guard < 0.172:
                return 0.005
            return 0.004
        # V848: use low-speed headroom in the middle of the arc, but retain
        # the original 18 cm approach zone and all measured speed guards.
        if (self.goal-arc > 0.23 and remaining > 0.15 and guard < 0.115
                and 0 <= self.actual_throttle <= 0.006000001
                and min(self.enc_speed['left'],self.enc_speed['right'])>=-0.02
                and abs(abs((self.enc_speed['left']+self.enc_speed['right'])/2)-self.tf_speed)<=0.02):
            return 0.006
        # Mid-arc torque before the original 18 cm approach zone.
        # Preserve every measured speed, pose and endpoint guard.
        raw_remaining=self.goal-arc
        if (raw_remaining>0.25 and guard<0.128
                and 0<=self.actual_throttle<=0.006000001):
            return 0.006
        if (raw_remaining>0.19 and guard<0.105
                and 0<=self.actual_throttle<=0.005000001):
            return 0.005
        if remaining > 0.18 and guard < 0.155:
            return 0.006
        if remaining > 0.12 and guard < 0.130:
            return 0.005
        return 0.004

    def v848_extended_pulse(self, now, arc, v, position_error, yaw_error):
        if self.goal-self.pulse_origin < 0.045:
            return False, None
        left = self.enc_speed["left"]
        right = self.enc_speed["right"]
        values = (now,arc,v,position_error,yaw_error,left,right,
                  self.tf_speed,self.actual_throttle,self.actual_steering)
        if not all(math.isfinite(z) for z in values):
            return True, "INVALID FEEDBACK"
        if min(left,right) < -0.02 or abs(abs((left+right)/2)-self.tf_speed)>0.04:
            return True, "MOTION DISAGREEMENT"
        speed_guard = 0.200 if self.goal-arc > 0.24 else 0.185 if self.goal-arc > 0.16 else 0.145 if self.goal-arc > 0.09 else 0.130
        if max(abs(left),abs(right),abs(self.tf_speed),v)>=speed_guard:
            print(f"V848 ACQ SPEED GUARD | Remaining={self.goal-arc:.4f} | "
                  f"Guard={max(abs(left),abs(right),abs(self.tf_speed),v):.4f} | "
                  f"Limit={speed_guard:.4f} | Applied={self.actual_throttle:.9f}",flush=True)
            return True, "SPEED GUARD"
        if position_error>0.010 or yaw_error>math.radians(1.5):
            return True, "TRAJECTORY GUARD"
        if abs(self.actual_steering-self.target)>math.radians(0.5):
            return True, "STEERING GUARD"
        # ROS Float32 feedback requires a representation tolerance at the command cap.
        # Allow only representation error, not additional commanded torque.
        if not -0.001000001 <= self.actual_throttle <= 0.007000001:
            print(f"V848 ACTUATOR GUARD | Applied={self.actual_throttle:.12f}",flush=True)
            return True, "ACTUATOR GUARD"
        # Brake earlier at higher measured speed, later when slow.
        # Allow up to 70 mm at higher speed; retain the hard overrun guard.
        guard = max(abs(left),abs(right),abs(self.tf_speed),v)
        approach = max(0.025,min(0.090,0.012+0.35*guard))
        # V848: delay the low-speed endpoint brake by at most 5 mm.
        # No relaxation at high speed, or when wheel/TF feedback disagrees.
        if (0.0<=guard<=0.115 and abs(left-right)<=0.025
                and abs(abs((left+right)/2)-self.tf_speed)<=0.012
                and position_error<=0.005 and yaw_error<=math.radians(1.0)
                and 0<=self.actual_throttle<=0.004000001):
            approach = max(0.025,approach-0.005)
            if (getattr(self,'_arc_number',1)==2 and guard<=0.105
                    and position_error<=0.003 and yaw_error<=math.radians(1.0)):
                approach=max(0.025,approach-0.007)
        if self.goal-arc <= approach:
            return True, "APPROACH ZONE"
        if arc-self.pulse_origin >= 0.58:
            return True, "ARC BUDGET"
        if now-self.phase_start >= 9.00:
            return True, "TIME BUDGET"
        return True, None

    def control(self):

        now = time.monotonic()

        if self.phase in ("DONE","ABORT"):

            self.send(self.held_steer,0.0)
            return

        if (
            self.count_publishers(self.st)!=1
            or self.count_publishers(self.tt)!=1
            or self.live_steer.get_subscription_count()!=1
            or self.live_throttle.get_subscription_count()!=1
        ):

            if self.phase!="WAIT" or now-self.created>15:
                return self.abort("COMMAND CONNECTION")

            self.send(0.0,0.0)
            return

        try:

            x,y,yaw,v,points = self.snapshot()

        except Exception as e:

            reason = str(e)

            transient = reason in (
                "STALE ENCODER",
                "STALE SENSOR",
                "STALE TF",
                "STALE LIDAR",
                "TF-LIDAR TIME MISMATCH"
            )

            if self.phase=="BRAKE" and (
                reason=="STALE ENCODER"
                or (self._v848_pause is not None and transient)
            ):
                return self.v848_sensor_pause(now,reason)

            if self.phase!="WAIT" or now-self.created>15:
                return self.abort(reason)

            self.send(0.0,0.0)

            if hasattr(self,"_ready_scans"):
                self._ready_scans.clear()
                self._ready_since = None

            return

        if not self.footprint_safe(x,y,yaw):
            return self.abort("CORE MAP CLEARANCE")

        core_hit = np.any(
            (points[:,0]>=-self.rear)
            &(points[:,0]<=self.front)
            &(np.abs(points[:,1])<=self.half_width)
        )

        if core_hit:
            return self.abort("CURRENT LIDAR COLLISION")

        if self._v848_pause is None:
            self._v848_last_good = (
                x,y,yaw,self.v848_sensor_key()
            )
            self._v848_last_brake_stopped = (
                self.phase == "BRAKE"
                and 0.0 <= v < 0.01
                and max(abs(self.enc_speed[s]) for s in ("left","right")) < 0.01
                and abs(self.tf_speed) < 0.01
                and abs(self.actual_throttle) < 0.001
                and abs(self.actual_steering-self.target) <= math.radians(0.5)
            )

        if self.phase=="WAIT":

            self.send(0.0,0.0)

            # V7.8 adaptive acquisition readiness

            if not hasattr(self,"_ready_scans"):
                self._ready_scans = set()
                self._ready_since = None

            if (
                v<=0.01
                and abs(self.actual_throttle)<=0.001
            ):

                if self._ready_since is None:
                    self._ready_since = now

                scan_ns = (
                    self.scan.header.stamp.sec*1000000000
                    +self.scan.header.stamp.nanosec
                )

                self._ready_scans.add(scan_ns)

            else:

                self._ready_scans.clear()
                self._ready_since = None

            if now-self.created>8.0:
                return self.abort("ACQUISITION READINESS TIMEOUT")

            if (
                self._ready_since is None
                or now-self._ready_since<1.00
                or len(self._ready_scans)<5
            ):
                return

            if math.hypot(x-2.700,y-1.658)>0.015:
                return self.abort("WRONG SPAWN")

            if abs(yaw+math.pi/2)>math.radians(1):
                return self.abort("WRONG HEADING")

            if v>0.01 or abs(self.actual_throttle)>0.001:
                return self.abort("VEHICLE NOT STOPPED")

            self.origin = (x,y,yaw)

            self.phase = "STEER"
            self.phase_start = now

            print("PHASE 1: PRE-STEERING -12 DEG")

        distance = math.hypot(
            x-self.origin[0],y-self.origin[1]
        )

        dyaw = (
            (yaw-self.origin[2]+math.pi)
            %(2*math.pi)-math.pi
        )

        self.peak_speed = max(self.peak_speed,v)

        self.max_distance = max(
            self.max_distance,distance
        )

        throttle = 0.0
        self.held_steer = self.target

        if self.phase=="STEER":

            if distance>0.015 or v>0.02:
                return self.abort("STATIONARY DRIFT")

            if abs(self.actual_throttle)>0.001:
                return self.abort("UNEXPECTED THROTTLE")

            # V8.1.2 ROBUST PRE-STEERING

            steering_elapsed = (
                now-self.phase_start
            )

            steering_error = abs(
                self.actual_steering-self.target
            )

            last_report = getattr(
                self,
                "_presteer_report_time",
                -float("inf")
            )

            if now-last_report>=0.5:

                print(
                    f"PRE-STEERING | "
                    f"Target={math.degrees(self.target):+.3f} deg | "
                    f"Actual={math.degrees(self.actual_steering):+.3f} deg | "
                    f"Error={math.degrees(steering_error):.3f} deg | "
                    f"Speed={v:.4f} m/s | "
                    f"Applied={self.actual_throttle:.4f} | "
                    f"Elapsed={steering_elapsed:.2f} s",
                    flush=True
                )

                self._presteer_report_time = now

            if steering_elapsed>8.0:

                print(
                    f"STEERING TIMEOUT DETAILS | "
                    f"Target={math.degrees(self.target):+.3f} deg | "
                    f"Actual={math.degrees(self.actual_steering):+.3f} deg | "
                    f"Error={math.degrees(steering_error):.3f} deg | "
                    f"Speed={v:.4f} m/s | "
                    f"Applied={self.actual_throttle:.4f}",
                    flush=True
                )

                return self.abort("STEERING TIMEOUT")

            if abs(
                self.actual_steering-self.target
            )<=math.radians(0.5):

                if self.settled is None:
                    self.settled = now

                if now-self.settled>=0.60:

                    if not self.predicted_safe(
                        x,y,yaw,self.target,points
                    ):
                        return self.abort(
                            "STARTUP TRAJECTORY BLOCKED"
                        )

                    self.phase = "DRIVE"
                    self.phase_start = now

                    print("PHASE 2: THROTTLE PULSE")

            else:
                self.settled = None


        # Arc-length and trajectory error

        kappa = math.tan(self.target)/self.wheelbase

        arc = (
            2*math.asin(
                min(1.0,abs(kappa)*distance/2)
            )/abs(kappa)
        )

        h = kappa*arc

        dx = math.sin(h)/kappa
        dy = (1-math.cos(h))/kappa

        ox,oy,oyaw = self.origin

        expected_x = (
            ox+math.cos(oyaw)*dx
            -math.sin(oyaw)*dy
        )

        expected_y = (
            oy+math.sin(oyaw)*dx
            +math.cos(oyaw)*dy
        )

        position_error = math.hypot(
            x-expected_x,y-expected_y
        )

        yaw_error = abs(
            (dyaw-h+math.pi)%(2*math.pi)-math.pi
        )

        if self.phase in ("DRIVE","BRAKE"):

            if self.stage_start is None:
                self.stage_start = now

            if now-self.stage_start > 150:
                return self.abort("STAGE TIMEOUT")

            if arc > self.goal+0.025:
                return self.abort("DISTANCE OVERRUN")

            if position_error > 0.020:
                return self.abort("TRAJECTORY DEVIATION")

            if yaw_error > math.radians(2):
                return self.abort("HEADING DEVIATION")

            if v > 0.21:
                return self.abort("OVERSPEED")

            if self._v848_pause is not None:
                return self.v848_recover_brake(now,x,y,yaw,v)

            # ROBUST_ACQUISITION_V2

            steering_error = abs(
                self.actual_steering-self.target
            )

            hold = getattr(
                self,"_steering_hold",None
            )

            if steering_error > math.radians(0.5) or hold is not None:

                # Cut propulsion immediately.
                # Continue commanding the intended steering.

                self.send(self.target,0.0)

                if hold is None:

                    print(
                        f"STEERING MISMATCH | "
                        f"Phase={self.phase} | "
                        f"Target={math.degrees(self.target):+.3f} deg | "
                        f"Actual={math.degrees(self.actual_steering):+.3f} deg | "
                        f"Error={math.degrees(steering_error):.3f} deg | "
                        f"Speed={v:.4f} m/s | "
                        f"Applied={self.actual_throttle:.4f}",
                        flush=True
                    )

                    # Never retry a steering fault
                    # while the vehicle is moving.

                    if v > 0.01 or abs(self.actual_throttle)>0.001:
                        return self.abort("STEERING ERROR")

                    recoveries = getattr(
                        self,"_steering_recoveries",0
                    )

                    if recoveries >= 3:
                        return self.abort(
                            "STEERING RECOVERY LIMIT"
                        )

                    self._steering_recoveries = recoveries+1

                    hold = {
                        "start":now,
                        "x":x,
                        "y":y,
                        "yaw":yaw,
                        "stable_since":None,
                        "last_scan":None,
                        "fresh_scans":0
                    }

                    self._steering_hold = hold
                    self.settled = None

                    print(
                        f"STEERING RECOVERY "
                        f"{self._steering_recoveries}/3: START",
                        flush=True
                    )

                # Verify the vehicle remains stationary.

                drift = math.hypot(
                    x-hold["x"],
                    y-hold["y"]
                )

                yaw_drift = abs(
                    (yaw-hold["yaw"]+math.pi)
                    %(2*math.pi)-math.pi
                )

                if (
                    v > 0.01
                    or abs(self.actual_throttle)>0.001
                    or drift > 0.005
                    or yaw_drift > math.radians(0.5)
                ):
                    return self.abort(
                        "STEERING RECOVERY DRIFT"
                    )

                if now-hold["start"]>4.0:
                    return self.abort(
                        "STEERING RECOVERY TIMEOUT"
                    )

                # Require stable steering and distinct
                # LiDAR timestamps after normal validation.

                scan_stamp = (
                    self.scan.header.stamp.sec*1000000000
                    +self.scan.header.stamp.nanosec
                )

                if steering_error <= math.radians(0.5):

                    if hold["stable_since"] is None:
                        hold["stable_since"] = now
                        hold["last_scan"] = scan_stamp
                        hold["fresh_scans"] = 1

                    elif scan_stamp > hold["last_scan"]:
                        hold["fresh_scans"] += 1
                        hold["last_scan"] = scan_stamp

                    if (
                        now-hold["stable_since"]>=0.60
                        and hold["fresh_scans"]>=4
                    ):

                        self._steering_hold = None
                        self.settled = None
                        self.phase_start = now

                        # If a pulse has already moved
                        # the vehicle, use the original
                        # BRAKE phase for pulse accounting.

                        if (
                            self.phase=="DRIVE"
                            and arc-self.pulse_origin>0.003
                        ):
                            self.phase = "BRAKE"

                        print(
                            "STEERING RECOVERY: PASS | "
                            f"Actual={math.degrees(self.actual_steering):+.3f} deg | "
                            f"FreshScans={hold['fresh_scans']}",
                            flush=True
                        )

                else:

                    hold["stable_since"] = None
                    hold["last_scan"] = None
                    hold["fresh_scans"] = 0

                # No throttle during recovery.
                # Resume existing logic next callback.

                return

        # Short motor pulse

        if self.phase=="DRIVE":

            if not self.predicted_safe(
                x,y,yaw,self.actual_steering,points
            ):
                return self.abort("PREDICTED COLLISION")

            extended, extended_stop = self.v848_extended_pulse(
                now,arc,v,position_error,yaw_error
            )
            if extended and extended_stop is not None:
                print(f"V848 EXTENDED PULSE END | Pulse={self.pulse_count} | "
                      f"Reason={extended_stop} | Arc={arc-self.pulse_origin:.4f} | "
                      f"Remaining={self.goal-arc:.4f} | Speed={v:.4f}",flush=True)

            if (extended and extended_stop is not None) or (not extended and (
                now-self.phase_start >= (
                    0.42 if self.goal-arc>0.24 and v<0.10
                    else 0.30 if self.goal-arc>0.18 and v<0.10
                    else 0.26 if self.goal-arc>0.12
                    else 0.20
                )
                or arc-self.pulse_origin >= (
                    0.045 if self.goal-arc>0.24
                    else 0.025
                )
                or (
                    self.goal-arc>0.24
                    and v>=0.12
                )
                or arc >= self.goal-0.015
            )):

                self.phase = "BRAKE"
                self.phase_start = now
                self.settled = None

                print(
                    f"PULSE {self.pulse_count}: BRAKING",
                    flush=True
                )

            else:
                throttle = self.v848_extended_throttle(arc) if extended else (0.006 if self.goal-distance>0.24 and v<0.085 else 0.005 if self.goal-distance>0.18 and v<0.10 else 0.004)

        # Confirm vehicle has stopped

        if self.phase=="BRAKE":

            if now-self.phase_start > 4:
                return self.abort("STOP TIMEOUT")

            if self.v848_brake_ready(
                now,x,y,yaw,v,arc >= self.goal-0.015
            ):


                progress = arc-self.pulse_origin

                print(
                    f"Pulse={self.pulse_count} | "
                    f"Progress={progress:.4f} m | "
                    f"TotalArc={arc:.4f} m | "
                    f"Remaining={self.goal-arc:.4f} m | "
                    f"PathError={position_error:.4f} m | "
                    f"YawError={math.degrees(yaw_error):.3f} deg",
                    flush=True
                )

                if arc >= self.goal-0.015:

                    # Verify expanded safety footprint

                    xx,yy = np.meshgrid(
                        np.arange(-0.20,0.451,0.01),
                        np.arange(-0.20,0.201,0.01)
                    )

                    gx = (
                        x+math.cos(yaw)*xx
                        -math.sin(yaw)*yy
                    )

                    gy = (
                        y+math.sin(yaw)*xx
                        +math.cos(yaw)*yy
                    )

                    cols = np.floor(
                        (gx-self.ox)/self.res
                    ).astype(int)

                    rows = self.h-1-np.floor(
                        (gy-self.oy)/self.res
                    ).astype(int)

                    inside = (
                        (rows>=0)&(rows<self.h)
                        &(cols>=0)&(cols<self.w)
                    )

                    if not inside.all():
                        return self.abort("OUTSIDE MAP")

                    outer = float(
                        self.clearance[rows,cols].min()
                    )

                    lidar_hit = np.any(
                        (points[:,0]>=-0.20)
                        &(points[:,0]<=0.45)
                        &(np.abs(points[:,1])<=0.20)
                    )

                    print("\n===== STAGE 1 RESULT =====")
                    print(f"Arc distance: {arc:.4f} m")
                    print(f"Peak speed: {self.peak_speed:.3f} m/s")
                    print(f"Final X: {x:.4f}")
                    print(f"Final Y: {y:.4f}")
                    print(f"Final yaw: {math.degrees(yaw):.3f} deg")
                    print(f"Path error: {position_error:.4f} m")
                    print(f"Heading error: {math.degrees(yaw_error):.3f} deg")
                    print(f"Outer clearance: {outer:.3f} m")

                    if outer <= self.res or lidar_hit:
                        return self.abort(
                            "OUTER FOOTPRINT NOT CLEAR"
                        )

                    print("STAGE 1: PASS")

                    self._arc1_end = (x,y,yaw)
                    self.phase = "DONE"

                else:

                    if progress < 0.003:
                        return self.abort("NO PROGRESS")

                    if self.pulse_count >= 60:
                        return self.abort("PULSE LIMIT")

                    if not self.predicted_safe(
                        x,y,yaw,self.target,points
                    ):
                        return self.abort(
                            "NEXT PULSE BLOCKED"
                        )

                    self.pulse_count += 1
                    self.pulse_origin = arc

                    self.phase = "DRIVE"
                    self.phase_start = now
                    self.settled = None

                    extended, extended_stop = self.v848_extended_pulse(
                        now,arc,v,position_error,yaw_error
                    )
                    if extended:
                        throttle = self.v848_extended_throttle(arc) if extended_stop is None else 0.0
                    else:
                        throttle = (0.006 if self.goal-distance>0.24 and v<0.085 else 0.005 if self.goal-distance>0.18 and v<0.10 else 0.004)

        self.send(self.held_steer,throttle)

        if now-self.last_print>=0.20:

            self.last_print = now

            print(
                f"Phase={self.phase} | "
                f"X={x:.4f} | Y={y:.4f} | "
                f"Yaw={math.degrees(yaw):.3f} | "
                f"Speed={v:.3f} | "
                f"Distance={distance:.4f} | "
                f"Steer={math.degrees(self.actual_steering):+.2f} | "
                f"Throttle={throttle:.3f} | "
                f"Applied={self.actual_throttle:.3f}",
                flush=True
            )



class UnifiedAcquisition(FirstManeuver):
    def __init__(self):
        self._arc_number = 1
        super().__init__()

    def control(self):
        if self._arc_number == 1:
            super().control()
            if self.phase == "DONE":
                self.start_second_arc()
        else:
            self.control_arc2()

    def start_second_arc(self):
        # Arc 1 already passed final stationary, fresh-set, map and LiDAR tests.
        # Reuse the same ROS subscriptions, publishers and sensor history.
        self.send(self.held_steer,0.0)
        self.target = math.radians(12)
        self.front,self.rear,self.half_width = 0.45,0.20,0.20
        xx,yy = np.meshgrid(np.arange(-0.20,0.451,0.01),np.arange(-0.20,0.201,0.01))
        self.local_x,self.local_y = xx.ravel(),yy.ravel()
        self.goal = 0.470
        self.created = time.monotonic()
        self.phase_start = self.created
        self.origin = None
        self.settled = None
        self.peak_speed = 0.0
        self.max_distance = 0.0
        self.last_print = 0.0
        self.pulse_origin = 0.0
        self.pulse_count = 1
        self.stage_start = None
        self._v848_pause = None
        self._v848_last_good = None
        self._v848_last_brake_stopped = False
        self._v848_recoveries = 0
        self._v848_settle = None
        self._steering_hold = None
        self._steering_recoveries = 0
        self._ready_scans = set()
        self._ready_since = None
        self._presteer_report_time = -float("inf")
        self._arc_number = 2
        self._v848_transition_key = self.v848_sensor_key()
        self.phase = "WAIT"
        print("V848 ACQUISITION ARC TRANSITION | Same ROS node | Stationary revalidation",flush=True)

    def v848_arc2_fast_ready(self, x,y,yaw,v):
        old = getattr(self,"_v848_transition_key",None)
        if old is None:
            return False
        key = self.v848_sensor_key()
        wheels = (self.enc_speed["left"],self.enc_speed["right"])
        if not all(math.isfinite(z) for z in (*key,*old,*wheels,x,y,yaw,v,self.tf_speed,self.actual_throttle)):
            self._v848_transition_key=None
            return False
        if (math.hypot(x-self._arc1_end[0],y-self._arc1_end[1])>0.005
                or abs((yaw-self._arc1_end[2]+math.pi)%(2*math.pi)-math.pi)>math.radians(0.5)
                or not 0<=v<0.01 or max(abs(z) for z in wheels)>=0.01
                or abs(self.tf_speed)>=0.01 or abs(self.actual_throttle)>=0.001
                or any(a<b for a,b in zip(key,old))):
            self._v848_transition_key=None
            return False
        return all(a>b for a,b in zip(key,old))

    def footprint_safe(self,x,y,yaw):
        if self._arc_number==1:
            return super().footprint_safe(x,y,yaw)
        return self.footprint_safe_arc2(x,y,yaw)

    def predicted_safe(self,x,y,yaw,steer,points,horizon=0.30):
        if self._arc_number==1:
            return super().predicted_safe(x,y,yaw,steer,points)
        return self.predicted_safe_arc2(x,y,yaw,steer,points,horizon)

    def footprint_safe_arc2(self,x,y,yaw):

        c,s = math.cos(yaw),math.sin(yaw)

        gx = x+c*self.local_x-s*self.local_y
        gy = y+s*self.local_x+c*self.local_y

        cols = np.floor(
            (gx-self.ox)/self.res
        ).astype(int)

        rows = self.h-1-np.floor(
            (gy-self.oy)/self.res
        ).astype(int)

        inside = (
            (rows>=0)&(rows<self.h)
            &(cols>=0)&(cols<self.w)
        )

        if not inside.all():
            return False

        return bool(
            self.clearance[rows,cols].min()
            > self.res
        )

    def predicted_safe_arc2(self, x, y, yaw, steer, points, horizon=0.30):

        c = math.cos(yaw)
        s = math.sin(yaw)

        kappa = math.tan(steer)/self.wheelbase

        for distance in np.linspace(0, horizon, math.ceil(horizon/0.01)+1):

            heading_change = kappa*distance

            if abs(kappa) < 1e-6:
                dx = distance
                dy = 0.0
            else:
                dx = math.sin(heading_change)/kappa
                dy = (
                    1-math.cos(heading_change)
                )/kappa

            gx = x+c*dx-s*dy
            gy = y+s*dx+c*dy

            if not self.footprint_safe(
                gx, gy, yaw+heading_change
            ):
                return False

            cp = math.cos(heading_change)
            sp = math.sin(heading_change)

            px = points[:,0]-dx
            py = points[:,1]-dy

            lx = cp*px+sp*py
            ly = -sp*px+cp*py

            hit = (
                (lx >= -self.rear)
                & (lx <= self.front)
                & (np.abs(ly) <= self.half_width)
            )

            if hit.any():
                return False

        return True

    def control_arc2(self):

        now = time.monotonic()

        if self.phase in ("DONE","ABORT"):

            self.send(self.held_steer,0.0)
            return

        if (
            self.count_publishers(self.st)!=1
            or self.count_publishers(self.tt)!=1
            or self.live_steer.get_subscription_count()!=1
            or self.live_throttle.get_subscription_count()!=1
        ):

            if self.phase!="WAIT" or now-self.created>15:
                return self.abort("COMMAND CONNECTION")

            self._v848_transition_key=None
            self.send(0.0,0.0)
            return

        try:

            x,y,yaw,v,points = self.snapshot()

        except Exception as e:

            reason = str(e)

            transient = reason in (
                "STALE ENCODER",
                "STALE SENSOR",
                "STALE TF",
                "STALE LIDAR",
                "TF-LIDAR TIME MISMATCH"
            )

            if self.phase=="BRAKE" and (
                reason=="STALE ENCODER"
                or (self._v848_pause is not None and transient)
            ):
                return self.v848_sensor_pause(now,reason)

            if self.phase!="WAIT" or now-self.created>15:
                return self.abort(reason)

            self._v848_transition_key=None
            self.send(0.0,0.0)

            if hasattr(self,"_ready_scans"):
                self._ready_scans.clear()
                self._ready_since = None

            return

        if not self.footprint_safe(x,y,yaw):
            return self.abort("CORE MAP CLEARANCE")

        core_hit = np.any(
            (points[:,0]>=-self.rear)
            &(points[:,0]<=self.front)
            &(np.abs(points[:,1])<=self.half_width)
        )

        if core_hit:
            return self.abort("CURRENT LIDAR COLLISION")

        if self._v848_pause is None:
            self._v848_last_good = (
                x,y,yaw,self.v848_sensor_key()
            )
            self._v848_last_brake_stopped = (
                self.phase == "BRAKE"
                and 0.0 <= v < 0.01
                and max(abs(self.enc_speed[s]) for s in ("left","right")) < 0.01
                and abs(self.tf_speed) < 0.01
                and abs(self.actual_throttle) < 0.001
                and abs(self.actual_steering-self.target) <= math.radians(0.5)
            )

        if self.phase=="WAIT":

            # Overlap stationary steering preparation with readiness; never propel here.
            at_join = (math.hypot(x-self._arc1_end[0],y-self._arc1_end[1])<=0.015
                and abs((yaw-self._arc1_end[2]+math.pi)%(2*math.pi)-math.pi)<=math.radians(1.0))
            if at_join and v<=0.01 and abs(self.actual_throttle)<=0.001:
                self.send(self.target,0.0)
            else:
                self.send(0.0,0.0)

            # V7.8 adaptive acquisition readiness

            if not hasattr(self,"_ready_scans"):
                self._ready_scans = set()
                self._ready_since = None

            if (
                v<=0.01
                and abs(self.actual_throttle)<=0.001
            ):

                if self._ready_since is None:
                    self._ready_since = now

                scan_ns = (
                    self.scan.header.stamp.sec*1000000000
                    +self.scan.header.stamp.nanosec
                )

                self._ready_scans.add(scan_ns)

            else:

                self._ready_scans.clear()
                self._ready_since = None

            if now-self.created>8.0:
                return self.abort("ACQUISITION READINESS TIMEOUT")

            fast_ready = self.v848_arc2_fast_ready(x,y,yaw,v)
            if not fast_ready and (
                self._ready_since is None
                or now-self._ready_since<1.00
                or len(self._ready_scans)<5
            ):
                return
            if fast_ready:
                print("V848 ARC2 FAST READY | prior stop verified; all fresh keys advanced",flush=True)
            self._v848_transition_key=None

            if math.hypot(x-self._arc1_end[0],y-self._arc1_end[1])>0.015:
                return self.abort("WRONG STAGE 1 END POSITION")

            if abs((yaw-self._arc1_end[2]+math.pi)%(2*math.pi)-math.pi)>math.radians(1.0):
                return self.abort("WRONG HEADING")

            if v>0.01 or abs(self.actual_throttle)>0.001:
                return self.abort("VEHICLE NOT STOPPED")

            self.origin = (x,y,yaw)

            self.phase = "STEER"
            self.phase_start = now

            print("PHASE 1: PRE-STEERING +12 DEG")

        distance = math.hypot(
            x-self.origin[0],y-self.origin[1]
        )

        dyaw = (
            (yaw-self.origin[2]+math.pi)
            %(2*math.pi)-math.pi
        )

        self.peak_speed = max(self.peak_speed,v)

        self.max_distance = max(
            self.max_distance,distance
        )

        throttle = 0.0
        self.held_steer = self.target

        if self.phase=="STEER":

            if distance>0.015 or v>0.02:
                return self.abort("STATIONARY DRIFT")

            if abs(self.actual_throttle)>0.001:
                return self.abort("UNEXPECTED THROTTLE")

            # V8.1.2 ROBUST PRE-STEERING

            steering_elapsed = (
                now-self.phase_start
            )

            steering_error = abs(
                self.actual_steering-self.target
            )

            last_report = getattr(
                self,
                "_presteer_report_time",
                -float("inf")
            )

            if now-last_report>=0.5:

                print(
                    f"PRE-STEERING | "
                    f"Target={math.degrees(self.target):+.3f} deg | "
                    f"Actual={math.degrees(self.actual_steering):+.3f} deg | "
                    f"Error={math.degrees(steering_error):.3f} deg | "
                    f"Speed={v:.4f} m/s | "
                    f"Applied={self.actual_throttle:.4f} | "
                    f"Elapsed={steering_elapsed:.2f} s",
                    flush=True
                )

                self._presteer_report_time = now

            if steering_elapsed>8.0:

                print(
                    f"STEERING TIMEOUT DETAILS | "
                    f"Target={math.degrees(self.target):+.3f} deg | "
                    f"Actual={math.degrees(self.actual_steering):+.3f} deg | "
                    f"Error={math.degrees(steering_error):.3f} deg | "
                    f"Speed={v:.4f} m/s | "
                    f"Applied={self.actual_throttle:.4f}",
                    flush=True
                )

                return self.abort("STEERING TIMEOUT")

            if abs(
                self.actual_steering-self.target
            )<=math.radians(0.5):

                if self.settled is None:
                    self.settled = now

                if now-self.settled>=0.60:

                    if not self.predicted_safe(
                        x,y,yaw,self.target,points,
                        horizon=self.goal+0.04
                    ):
                        return self.abort(
                            "STARTUP TRAJECTORY BLOCKED"
                        )

                    self.phase = "DRIVE"
                    self.phase_start = now

                    print("PHASE 2: THROTTLE PULSE")

            else:
                self.settled = None


        # Arc-length and trajectory error

        kappa = math.tan(self.target)/self.wheelbase

        arc = (
            2*math.asin(
                min(1.0,abs(kappa)*distance/2)
            )/abs(kappa)
        )

        h = kappa*arc

        dx = math.sin(h)/kappa
        dy = (1-math.cos(h))/kappa

        ox,oy,oyaw = self.origin

        expected_x = (
            ox+math.cos(oyaw)*dx
            -math.sin(oyaw)*dy
        )

        expected_y = (
            oy+math.sin(oyaw)*dx
            +math.cos(oyaw)*dy
        )

        position_error = math.hypot(
            x-expected_x,y-expected_y
        )

        yaw_error = abs(
            (dyaw-h+math.pi)%(2*math.pi)-math.pi
        )

        if self.phase in ("DRIVE","BRAKE"):

            if self.stage_start is None:
                self.stage_start = now

            if now-self.stage_start > 150:
                return self.abort("STAGE TIMEOUT")

            if arc > self.goal+0.025:
                return self.abort("DISTANCE OVERRUN")

            if position_error > 0.020:
                return self.abort("TRAJECTORY DEVIATION")

            if yaw_error > math.radians(2):
                return self.abort("HEADING DEVIATION")

            if v > 0.21:
                return self.abort("OVERSPEED")

            if self._v848_pause is not None:
                return self.v848_recover_brake(now,x,y,yaw,v)

            # ROBUST_ACQUISITION_V2

            steering_error = abs(
                self.actual_steering-self.target
            )

            hold = getattr(
                self,"_steering_hold",None
            )

            if steering_error > math.radians(0.5) or hold is not None:

                # Cut propulsion immediately.
                # Continue commanding the intended steering.

                self.send(self.target,0.0)

                if hold is None:

                    print(
                        f"STEERING MISMATCH | "
                        f"Phase={self.phase} | "
                        f"Target={math.degrees(self.target):+.3f} deg | "
                        f"Actual={math.degrees(self.actual_steering):+.3f} deg | "
                        f"Error={math.degrees(steering_error):.3f} deg | "
                        f"Speed={v:.4f} m/s | "
                        f"Applied={self.actual_throttle:.4f}",
                        flush=True
                    )

                    # Never retry a steering fault
                    # while the vehicle is moving.

                    if v > 0.01 or abs(self.actual_throttle)>0.001:
                        return self.abort("STEERING ERROR")

                    recoveries = getattr(
                        self,"_steering_recoveries",0
                    )

                    if recoveries >= 3:
                        return self.abort(
                            "STEERING RECOVERY LIMIT"
                        )

                    self._steering_recoveries = recoveries+1

                    hold = {
                        "start":now,
                        "x":x,
                        "y":y,
                        "yaw":yaw,
                        "stable_since":None,
                        "last_scan":None,
                        "fresh_scans":0
                    }

                    self._steering_hold = hold
                    self.settled = None

                    print(
                        f"STEERING RECOVERY "
                        f"{self._steering_recoveries}/3: START",
                        flush=True
                    )

                # Verify the vehicle remains stationary.

                drift = math.hypot(
                    x-hold["x"],
                    y-hold["y"]
                )

                yaw_drift = abs(
                    (yaw-hold["yaw"]+math.pi)
                    %(2*math.pi)-math.pi
                )

                if (
                    v > 0.01
                    or abs(self.actual_throttle)>0.001
                    or drift > 0.005
                    or yaw_drift > math.radians(0.5)
                ):
                    return self.abort(
                        "STEERING RECOVERY DRIFT"
                    )

                if now-hold["start"]>4.0:
                    return self.abort(
                        "STEERING RECOVERY TIMEOUT"
                    )

                # Require stable steering and distinct
                # LiDAR timestamps after normal validation.

                scan_stamp = (
                    self.scan.header.stamp.sec*1000000000
                    +self.scan.header.stamp.nanosec
                )

                if steering_error <= math.radians(0.5):

                    if hold["stable_since"] is None:
                        hold["stable_since"] = now
                        hold["last_scan"] = scan_stamp
                        hold["fresh_scans"] = 1

                    elif scan_stamp > hold["last_scan"]:
                        hold["fresh_scans"] += 1
                        hold["last_scan"] = scan_stamp

                    if (
                        now-hold["stable_since"]>=0.60
                        and hold["fresh_scans"]>=4
                    ):

                        self._steering_hold = None
                        self.settled = None
                        self.phase_start = now

                        # If a pulse has already moved
                        # the vehicle, use the original
                        # BRAKE phase for pulse accounting.

                        if (
                            self.phase=="DRIVE"
                            and arc-self.pulse_origin>0.003
                        ):
                            self.phase = "BRAKE"

                        print(
                            "STEERING RECOVERY: PASS | "
                            f"Actual={math.degrees(self.actual_steering):+.3f} deg | "
                            f"FreshScans={hold['fresh_scans']}",
                            flush=True
                        )

                else:

                    hold["stable_since"] = None
                    hold["last_scan"] = None
                    hold["fresh_scans"] = 0

                # No throttle during recovery.
                # Resume existing logic next callback.

                return

        # Short motor pulse

        if self.phase=="DRIVE":

            if not self.predicted_safe(
                x,y,yaw,self.actual_steering,points,
                horizon=min(
                    0.30,max(0.06,self.goal-arc+0.04)
                )
            ):
                return self.abort("PREDICTED COLLISION")

            extended, extended_stop = self.v848_extended_pulse(
                now,arc,v,position_error,yaw_error
            )
            if extended and extended_stop is not None:
                print(f"V848 EXTENDED PULSE END | Pulse={self.pulse_count} | "
                      f"Reason={extended_stop} | Arc={arc-self.pulse_origin:.4f} | "
                      f"Remaining={self.goal-arc:.4f} | Speed={v:.4f}",flush=True)

            if (extended and extended_stop is not None) or (not extended and (
                now-self.phase_start >= (
                    0.48 if self.goal-arc>0.24 and v<0.10
                    else 0.30 if self.goal-arc>0.18 and v<0.10
                    else 0.26 if self.goal-arc>0.12
                    else 0.20
                )
                or arc-self.pulse_origin >= (
                    0.050 if self.goal-arc>0.24
                    else 0.025
                )
                or (
                    self.goal-arc>0.24
                    and v>=0.12
                )
                or arc >= self.goal-0.015
            )):

                self.phase = "BRAKE"
                self.phase_start = now
                self.settled = None

                print(
                    f"PULSE {self.pulse_count}: BRAKING",
                    flush=True
                )

            else:
                throttle = self.v848_extended_throttle(arc) if extended else (0.006 if self.goal-distance>0.24 and v<0.085 else 0.005 if self.goal-distance>0.18 and v<0.10 else 0.004)

        # Confirm vehicle has stopped

        if self.phase=="BRAKE":

            if now-self.phase_start > 4:
                return self.abort("STOP TIMEOUT")

            if self.v848_brake_ready(
                now,x,y,yaw,v,arc >= self.goal-0.015
            ):


                progress = arc-self.pulse_origin

                print(
                    f"Pulse={self.pulse_count} | "
                    f"Progress={progress:.4f} m | "
                    f"TotalArc={arc:.4f} m | "
                    f"Remaining={self.goal-arc:.4f} m | "
                    f"PathError={position_error:.4f} m | "
                    f"YawError={math.degrees(yaw_error):.3f} deg",
                    flush=True
                )

                if arc >= self.goal-0.015:

                    # Verify expanded safety footprint

                    xx,yy = np.meshgrid(
                        np.arange(-0.20,0.451,0.01),
                        np.arange(-0.20,0.201,0.01)
                    )

                    gx = (
                        x+math.cos(yaw)*xx
                        -math.sin(yaw)*yy
                    )

                    gy = (
                        y+math.sin(yaw)*xx
                        +math.cos(yaw)*yy
                    )

                    cols = np.floor(
                        (gx-self.ox)/self.res
                    ).astype(int)

                    rows = self.h-1-np.floor(
                        (gy-self.oy)/self.res
                    ).astype(int)

                    inside = (
                        (rows>=0)&(rows<self.h)
                        &(cols>=0)&(cols<self.w)
                    )

                    if not inside.all():
                        return self.abort("OUTSIDE MAP")

                    outer = float(
                        self.clearance[rows,cols].min()
                    )

                    lidar_hit = np.any(
                        (points[:,0]>=-0.20)
                        &(points[:,0]<=0.45)
                        &(np.abs(points[:,1])<=0.20)
                    )

                    print("\n===== STAGE 2 RESULT =====")
                    print(f"Arc distance: {arc:.4f} m")
                    print(f"Peak speed: {self.peak_speed:.3f} m/s")
                    print(f"Final X: {x:.4f}")
                    print(f"Final Y: {y:.4f}")
                    print(f"Final yaw: {math.degrees(yaw):.3f} deg")
                    print(f"Path error: {position_error:.4f} m")
                    print(f"Heading error: {math.degrees(yaw_error):.3f} deg")
                    print(f"Outer clearance: {outer:.3f} m")

                    if outer <= self.res or lidar_hit:
                        return self.abort(
                            "OUTER FOOTPRINT NOT CLEAR"
                        )


                    ids = np.arange(min(40,self.n))

                    errors = np.linalg.norm(
                        self.xy[ids]-[x,y],
                        axis=1
                    )

                    idx = int(
                        ids[np.argmin(errors)]
                    )

                    wp_error = float(errors.min())

                    dx,dy = (
                        np.array([x,y])-self.xy[idx]
                    )

                    path_yaw = self.yaw[idx]

                    cte = (
                        -math.sin(path_yaw)*dx
                        +math.cos(path_yaw)*dy
                    )

                    head = (
                        (path_yaw-yaw+math.pi)
                        %(2*math.pi)-math.pi
                    )

                    print("\n===== GLOBAL PATH JOIN =====")

                    print(f"Join waypoint: {idx}")
                    print(f"Waypoint error: {wp_error:.4f} m")
                    print(f"Cross-track error: {cte:+.4f} m")
                    print(f"Heading error: {math.degrees(head):+.3f} deg")

                    if (
                        wp_error > 0.05
                        or abs(head)>math.radians(5)
                    ):
                        return self.abort(
                            "GLOBAL PATH JOIN ERROR"
                        )

                    print("STAGE 2: PASS")
                    print("GLOBAL PATH ACQUISITION: PASS")
                    self.validated_join = (idx, x, y, yaw)
                    self.validated_join_stamp = self.v848_sensor_key()[3]


                    self.phase = "DONE"

                else:

                    if progress < 0.003:
                        return self.abort("NO PROGRESS")

                    if self.pulse_count >= 60:
                        return self.abort("PULSE LIMIT")

                    if not self.predicted_safe(
                        x,y,yaw,self.target,points,
                        horizon=min(
                            0.30,max(
                                0.06,self.goal-arc+0.04
                            )
                        )
                    ):
                        return self.abort(
                            "NEXT PULSE BLOCKED"
                        )

                    self.pulse_count += 1
                    self.pulse_origin = arc

                    self.phase = "DRIVE"
                    self.phase_start = now
                    self.settled = None

                    extended, extended_stop = self.v848_extended_pulse(
                        now,arc,v,position_error,yaw_error
                    )
                    if extended:
                        throttle = self.v848_extended_throttle(arc) if extended_stop is None else 0.0
                    else:
                        throttle = (0.006 if self.goal-distance>0.24 and v<0.085 else 0.005 if self.goal-distance>0.18 and v<0.10 else 0.004)

        self.send(self.held_steer,throttle)

        if now-self.last_print>=0.20:

            self.last_print = now

            print(
                f"Phase={self.phase} | "
                f"X={x:.4f} | Y={y:.4f} | "
                f"Yaw={math.degrees(yaw):.3f} | "
                f"Speed={v:.3f} | "
                f"Distance={distance:.4f} | "
                f"Steer={math.degrees(self.actual_steering):+.2f} | "
                f"Throttle={throttle:.3f} | "
                f"Applied={self.actual_throttle:.3f}",
                flush=True
            )


if __name__ == "__main__":
    rclpy.init()
    node = UnifiedAcquisition()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        if rclpy.ok():

            for _ in range(10):
                node.send(node.held_steer,0.0)
                time.sleep(0.05)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()
