import math
import csv
from copy import deepcopy
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
import time
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data

from tf2_ros import Buffer, TransformListener
from std_msgs.msg import Float32
from sensor_msgs.msg import LaserScan, JointState


def wrap(a):
    return (a + math.pi) % (2*math.pi) - math.pi


class Track3ControllerV2(Node):

    def __init__(self):
        super().__init__("track3_controller_v6")

        root = Path.home() / "autodrive_ws"
        prefix = "/autodrive/f1tenth_1/"

        # ==============================
        # Vehicle parameters
        # ==============================

        self.wheelbase = 0.324
        self.wheel_radius = 0.059

        self.max_steering = math.radians(30)
        self.test_steering = math.radians(8)

        self.max_speed = 0.15
        self.max_throttle = 0.004

        self.steering_rate = math.radians(18)

        self.kp_speed = 0.015
        self.ff_speed = 0.008

        self.speed_update_period = 0.40
        self.sensor_timeout = 0.35

        # ==============================
        # Global path
        # ==============================

        profile = np.genfromtxt(
            root / "waypoints/"
            "Track3_FBX_Corrected_Velocity_Profile.csv",
            delimiter=",",
            names=True
        )

        self.xy = np.column_stack([
            profile["x"], profile["y"]
        ])

        self.yaw = profile["yaw"]
        self.curvature = profile["curvature"]
        self.velocity = profile["velocity"]

        self.n = len(self.xy)

        self.ds = np.linalg.norm(
            np.roll(self.xy, -1, axis=0)-self.xy,
            axis=1
        )

        self.idx = None

        # ==============================
        # Map and vehicle footprint
        # ==============================

        grid = np.load(
            root / "maps/Track3_FBX_Planning_Loop.npz"
        )

        self.res = float(grid["resolution"])
        self.ox, self.oy = grid["origin"]

        img = np.array(Image.open(
            root / "maps/Track3_FBX_Map_candidate.pgm"
        ))

        free = img >= 250

        self.h, self.w = free.shape

        self.clearance = distance_transform_edt(
            np.pad(free, 1, constant_values=False)
        )[1:-1, 1:-1] * self.res

        # Vehicle envelope including safety margin
        self.front = 0.45
        self.rear = 0.20
        self.half_width = 0.20

        xx, yy = np.meshgrid(
            np.arange(-self.rear, self.front+0.001, 0.01),
            np.arange(-self.half_width,
                      self.half_width+0.001, 0.01)
        )

        self.local_x = xx.ravel()
        self.local_y = yy.ravel()

        # ==============================
        # Feedback
        # ==============================

        self.buffer = Buffer()
        self.listener = TransformListener(
            self.buffer, self
        )

        self.enc_prev = {}
        self.enc_speed = {}
        self.enc_time = {}

        self.scan = None
        self.scan_time = 0.0

        self.actual_steering = None
        self.actual_throttle = None

        self.steer_time = 0.0
        self.throttle_time = 0.0

        self.tf_previous = None
        self.tf_speed = 0.0

        self.create_subscription(
            JointState,
            prefix+"left_encoder",
            lambda m: self.encoder_callback(m, "left"),
            qos_profile_sensor_data
        )

        self.create_subscription(
            JointState,
            prefix+"right_encoder",
            lambda m: self.encoder_callback(m, "right"),
            qos_profile_sensor_data
        )

        self.create_subscription(
            LaserScan,
            prefix+"lidar",
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Float32,
            prefix+"steering",
            self.steering_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Float32,
            prefix+"throttle",
            self.throttle_callback,
            qos_profile_sensor_data
        )

        # DRY RUN ONLY - no vehicle commands

        self.steer_pub = self.create_publisher(
            Float32,
            "/track3/v2/dry_run/steering",
            10
        )

        self.throttle_pub = self.create_publisher(
            Float32,
            "/track3/v2/dry_run/throttle",
            10
        )

        self.steer = 0.0
        self.throttle = 0.0

        self.last_speed_update = 0.0
        self.last_log = 0.0

        # Shared-stamp telemetry histories; no change to bridge or sensor rates.
        self.sync_left = {}
        self.sync_right = {}
        self.sync_pose = {}
        self.sync_scan = {}
        self.aligned_tf = None
        self.sync_last_stamp = None
        self.sync_count = 0
        self.sync_log = None
        self.sync_writer = None
        self.velocity_error = float('inf')
        self.guard_speed = 0.0
        self.horizon = 0.30
        self.speed_target = 0.0
        self.max_horizon_seen = 0.30
        self.sync_tf_sub = self.create_subscription(
            TFMessage, '/tf', self.sync_tf_callback,
            QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=256,
                       reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(0.10, self.control)

        self.get_logger().info(
            f"TRACK3 V2 DRY RUN | "
            f"Waypoints={self.n}"
        )

    # ==============================
    # Sensor callbacks
    # ==============================

    @staticmethod
    def stamp_ns(header):

        return (
            header.stamp.sec*1000000000
            + header.stamp.nanosec
        )

    @staticmethod
    def store_packet(history,stamp,value):

        history[stamp] = value

        while len(history)>64:
            del history[min(history)]

    def encoder_callback(self,msg,side):

        if not msg.position:
            return

        angle = float(msg.position[0])

        if not math.isfinite(angle):
            return

        stamp = self.stamp_ns(msg.header)

        history = (
            self.sync_left if side=="left"
            else self.sync_right
        )

        self.store_packet(
            history,stamp,
            (angle,time.monotonic())
        )

    def scan_callback(self,msg):

        self.store_packet(
            self.sync_scan,
            self.stamp_ns(msg.header),
            (msg,time.monotonic())
        )

    def sync_tf_callback(self,msg):

        for tf in msg.transforms:

            if (
                tf.header.frame_id=="map"
                and tf.child_frame_id=="f1tenth_1"
            ):

                self.store_packet(
                    self.sync_pose,
                    self.stamp_ns(tf.header),
                    (tf,time.monotonic())
                )

    def historical_motion_candidates(
        self,t2,low,high
    ):

        # The historical sample is used only
        # for aligned motion estimation.

        motion_common = (
            set(self.sync_left)
            &set(self.sync_right)
            &set(self.sync_pose)
        )

        return sorted(
            t for t in motion_common
            if t<t2
            and low<=(t2-t)/1e9<=high
        )


    def sync_diagnostics_v848(
        self,reason,common
    ):

        now = time.monotonic()

        previous = getattr(
            self,"_v848_last_sync_report",
            -float("inf")
        )

        if now-previous<1.0:
            return

        self._v848_last_sync_report = now

        ros_now = (
            self.get_clock().now().nanoseconds/1e9
        )

        def latest_age(history):

            if not history:
                return "N/A"

            return (
                f"{ros_now-max(history)/1e9:.3f}s"
            )

        matched_age = (
            f"{ros_now-common[-1]/1e9:.3f}s"
            if common else "N/A"
        )

        matched_gap = (
            f"{(common[-1]-common[-2])/1e9:.3f}s"
            if len(common)>=2 else "N/A"
        )

        motion_common = (
            set(self.sync_left)
            &set(self.sync_right)
            &set(self.sync_pose)
        )

        print(
            f"SYNC DIAGNOSTIC | "
            f"Reason={reason} | "
            f"WP={getattr(self,'idx',None)} | "
            f"LeftAge={latest_age(self.sync_left)} | "
            f"RightAge={latest_age(self.sync_right)} | "
            f"TFAge={latest_age(self.sync_pose)} | "
            f"LiDARAge={latest_age(self.sync_scan)} | "
            f"MatchedAge={matched_age} | "
            f"MatchedGap={matched_gap} | "
            f"CompletePackets={len(common)} | "
            f"MotionPackets={len(motion_common)}",
            flush=True
        )

    def read_measurements(self):

        now = time.monotonic()

        common = sorted(
            set(self.sync_left)
            & set(self.sync_right)
            & set(self.sync_pose)
            & set(self.sync_scan)
        )

        if not common:

            self.sync_diagnostics_v848(
                "SYNC NOT READY",common
            )

            raise RuntimeError("SYNC NOT READY")

        t2 = common[-1]

        candidates = [
            t for t in common[:-1]
            if 0.03 <= (t2-t)/1e9 <= 0.35
        ]

        if not candidates:

            candidates = self.historical_motion_candidates(
                t2,0.03,0.35
            )

            if not candidates:

                reason = (
                    "SYNC NOT READY"
                    if len(common)<2
                    else "INVALID SYNC INTERVAL"
                )

                self.sync_diagnostics_v848(
                    reason,common
                )

                raise RuntimeError(reason)

            self.sync_diagnostics_v848(
                "VALID HISTORICAL MOTION FALLBACK",
                common
            )

        t1 = candidates[-1]

        dt = (t2-t1)/1e9

        stamp = t2/1e9

        ros_now = (
            self.get_clock().now().nanoseconds/1e9
        )

        if not -0.1<=ros_now-stamp<=0.35:
            self.sync_diagnostics_v848(
                "STALE MATCHED PACKET",common
            )

            raise RuntimeError("STALE MATCHED PACKET")

        l1,_ = self.sync_left[t1]
        r1,_ = self.sync_right[t1]

        l2,lt = self.sync_left[t2]
        r2,rt = self.sync_right[t2]

        raw1,_ = self.sync_pose[t1]
        raw2,tf_time = self.sync_pose[t2]

        scan,scan_time = self.sync_scan[t2]

        if any(
            now-t>0.35
            for t in (lt,rt,tf_time,scan_time)
        ):
            raise RuntimeError("STALE PACKET RECEIPT")

        if (
            self.actual_steering is None
            or self.actual_throttle is None
            or now-self.steer_time>0.35
            or now-self.throttle_time>0.35
        ):
            raise RuntimeError("STALE ACTUATOR FEEDBACK")

        # Apply the existing static map alignment.

        static = self.buffer.lookup_transform(
            "track3_map","map",Time()
        )

        sp = static.transform.translation
        sq = static.transform.rotation

        rotation = Rotation.from_quat([
            sq.x,sq.y,sq.z,sq.w
        ])

        translation = np.array([
            sp.x,sp.y,sp.z
        ])

        def transform_pose(raw):

            p = raw.transform.translation
            q = raw.transform.rotation

            position = (
                rotation.apply([p.x,p.y,p.z])
                + translation
            )

            orientation = (
                rotation *
                Rotation.from_quat([
                    q.x,q.y,q.z,q.w
                ])
            ).as_quat()

            return position,orientation

        p1,_ = transform_pose(raw1)
        p2,q2 = transform_pose(raw2)

        x,y = float(p2[0]),float(p2[1])

        yaw = math.atan2(
            2*(q2[3]*q2[2]+q2[0]*q2[1]),
            1-2*(q2[1]**2+q2[2]**2)
        )

        # Exactly the same interval for all velocities.

        vl = self.wheel_radius*(l2-l1)/dt
        vr = self.wheel_radius*(r2-r1)/dt

        ve = (vl+vr)/2

        vt = float(
            np.linalg.norm(p2[:2]-p1[:2])/dt
        )

        if not all(math.isfinite(a) for a in (
            x,y,yaw,vl,vr,ve,vt,
            self.actual_steering,
            self.actual_throttle
        )):
            raise RuntimeError("INVALID ALIGNED DATA")

        error = abs(abs(ve)-vt)

        v = max(abs(vl),abs(vr),vt)

        # Preserve all samples, including mismatch; never treat a locked wheel as a stationary car.
        self.velocity_error = error
        self.guard_speed = v
        if t2 != self.sync_last_stamp:
            self.sync_last_stamp = t2
            self.sync_count += 1
            if self.sync_writer is not None:
                self.sync_writer.writerow([
                    getattr(self, 'phase', 'CHECK'),t1,t2,dt,
                    x,y,math.degrees(yaw),vl,vr,ve,vt,error,
                    self.actual_throttle,self.actual_steering])
                self.sync_log.flush()
            if error>0.15:
                print(f"ALIGNED MISMATCH | Encoder={ve:.4f} | TF={vt:.4f} | Error={error:.4f}",flush=True)

        # Both motor test and parent controller use
        # the same accepted telemetry packet.

        tf = deepcopy(raw2)

        tf.header.frame_id = "track3_map"

        tf.transform.translation.x = float(p2[0])
        tf.transform.translation.y = float(p2[1])
        tf.transform.translation.z = float(p2[2])

        tf.transform.rotation.x = float(q2[0])
        tf.transform.rotation.y = float(q2[1])
        tf.transform.rotation.z = float(q2[2])
        tf.transform.rotation.w = float(q2[3])

        self.aligned_tf = tf

        self.enc_speed["left"] = vl
        self.enc_speed["right"] = vr

        self.enc_time["left"] = lt
        self.enc_time["right"] = rt

        self.scan = scan
        self.scan_time = scan_time

        self.tf_previous = (x,y,stamp)
        self.tf_speed = vt

        self.have_velocity = True
        self.measured_tf_speed = vt

        return x,y,yaw,ve,vt,v,stamp,stamp

    def steering_callback(self, msg):
        self.actual_steering = float(msg.data)
        self.steer_time = time.monotonic()

    def throttle_callback(self, msg):
        self.actual_throttle = float(msg.data)
        self.throttle_time = time.monotonic()

    def publish(self):
        self.steer_pub.publish(Float32(
            data=float(self.steer/self.max_steering)
        ))

        self.throttle_pub.publish(Float32(
            data=float(self.throttle)
        ))

    def stop(self, reason):

        self.steer = 0.0
        self.throttle = 0.0

        self.publish()

        now = time.monotonic()

        if now-self.last_log >= 0.5:
            self.last_log = now
            self.get_logger().warn(
                f"SAFETY STOP: {reason}"
            )

    # ==============================
    # Path tracking
    # ==============================

    def nearest_index(self, x, y):

        if self.idx is None:
            ids = np.arange(self.n)
        else:
            ids = (
                self.idx + np.arange(-20, 41)
            ) % self.n

        d = np.linalg.norm(
            self.xy[ids]-[x,y],
            axis=1
        )

        return int(ids[np.argmin(d)])

    def ahead(self, idx, distance):

        traveled = 0.0
        j = idx

        while traveled < distance:
            traveled += self.ds[j]
            j = (j+1) % self.n

        return j

    # ==============================
    # Map footprint verification
    # ==============================

    def footprint_safe(self, x, y, yaw):

        c = math.cos(yaw)
        s = math.sin(yaw)

        gx = x+c*self.local_x-s*self.local_y
        gy = y+s*self.local_x+c*self.local_y

        cols = np.floor(
            (gx-self.ox)/self.res
        ).astype(int)

        rows = self.h-1-np.floor(
            (gy-self.oy)/self.res
        ).astype(int)

        inside = (
            (rows >= 0) & (rows < self.h)
            & (cols >= 0) & (cols < self.w)
        )

        if not inside.all():
            return False

        return bool(
            self.clearance[rows,cols].min()
            > self.res
        )

    # ==============================
    # Predictive collision check
    # ==============================

    def predicted_safe(self, x, y, yaw, steer, points):

        if not all(math.isfinite(z) for z in (
            x,y,yaw,steer,self.horizon
        )):
            return False

        if self.horizon<=0.0:
            return False

        if not np.isfinite(points).all():
            return False

        # Static map integral image.
        # Every unsafe grid cell is retained.

        if not hasattr(self,"_prediction_integral"):

            unsafe = ~(
                self.clearance>self.res
            )

            self._prediction_integral = np.pad(
                unsafe.astype(np.int64),
                ((1,0),(1,0))
            ).cumsum(axis=0).cumsum(axis=1)

        integral = self._prediction_integral

        # Preserve every original trajectory sample,
        # including the final horizon endpoint.

        distances = np.linspace(
            0.0,
            self.horizon,
            math.ceil(self.horizon/0.02)+1
        )

        kappa = math.tan(steer)/self.wheelbase
        heading = kappa*distances

        c = math.cos(yaw)
        s = math.sin(yaw)

        if abs(kappa)<1e-6:

            dx = distances
            dy = np.zeros_like(distances)

        else:

            dx = np.array([
                math.sin(h)/kappa
                for h in heading
            ])

            dy = np.array([
                (1-math.cos(h))/kappa
                for h in heading
            ])

        gx = x+c*dx-s*dy
        gy = y+s*dx+c*dy
        headings = yaw+heading

        # Bounding rectangle of the complete
        # original footprint.

        xmin = float(self.local_x.min())
        xmax = float(self.local_x.max())
        ymin = float(self.local_y.min())
        ymax = float(self.local_y.max())

        corner_x = np.array([
            xmin,xmin,xmax,xmax
        ])

        corner_y = np.array([
            ymin,ymax,ymin,ymax
        ])

        cy = np.array([
            math.cos(h) for h in headings
        ])[:,None]

        sy = np.array([
            math.sin(h) for h in headings
        ])[:,None]

        wx = (
            gx[:,None]
            +cy*corner_x
            -sy*corner_y
        )

        wy = (
            gy[:,None]
            +sy*corner_x
            +cy*corner_y
        )

        # Add one grid cell on all sides
        # for a conservative fast check.

        col0 = np.floor(
            (wx.min(axis=1)-self.ox)/self.res
        ).astype(int)-1

        col1 = np.floor(
            (wx.max(axis=1)-self.ox)/self.res
        ).astype(int)+1

        row0 = self.h-1-np.floor(
            (wy.max(axis=1)-self.oy)/self.res
        ).astype(int)-1

        row1 = self.h-1-np.floor(
            (wy.min(axis=1)-self.oy)/self.res
        ).astype(int)+1

        inside = (
            (col0>=0)&(col1<self.w)
            &(row0>=0)&(row1<self.h)
        )

        clear = np.zeros(
            len(distances),
            dtype=bool
        )

        ids = np.flatnonzero(inside)

        if len(ids):

            a = row0[ids]
            b = row1[ids]+1
            l = col0[ids]
            r = col1[ids]+1

            blocked_cells = (
                integral[b,r]
                -integral[a,r]
                -integral[b,l]
                +integral[a,l]
            )

            clear[ids] = blocked_cells==0

        # If the bounding rectangle cannot prove
        # clearance, use the original exact check.

        for i in np.flatnonzero(~clear):

            if not self.footprint_safe(
                gx[i],gy[i],headings[i]
            ):
                return False

        # Vectorized LiDAR checks.
        # Bounded batches keep memory use low.

        for first in range(
            0,len(distances),16
        ):

            last = min(
                first+16,len(distances)
            )

            h = heading[first:last]

            cp = np.array([
                math.cos(z) for z in h
            ])[:,None]

            sp = np.array([
                math.sin(z) for z in h
            ])[:,None]

            px = (
                points[None,:,0]
                -dx[first:last,None]
            )

            py = (
                points[None,:,1]
                -dy[first:last,None]
            )

            lx = cp*px+sp*py
            ly = -sp*px+cp*py

            hit = (
                (lx>=-self.rear)
                &(lx<=self.front)
                &(np.abs(ly)<=self.half_width)
            )

            if hit.any():
                return False

        return True


    # ==============================
    # Main control loop
    # ==============================

    @staticmethod
    def stopping_horizon(speed):
        # Provisional simulator model: 0.75 s response+observation budget,
        # 0.7 m/s^2 assumed braking, 0.12 m margin. Not a certified bound.
        v = max(0.0, float(speed))
        return max(0.30, 0.75*v + v*v/(2*0.7) + 0.12)

    def v848_curve_entry_cap(self, idx, v):
        # Reduction-only preview for sustained sharp curvature, both signs.
        # Start reducing before steering lag and actuator delay accumulate.
        # This is a simulator trial, not a replacement for collision prediction.
        if not math.isfinite(v) or v < 0:
            return 0.0
        cap = self.max_speed
        d = 0.0
        response = 0.75*(v+0.18)+0.12
        for offset in range(self.n):
            j = (idx+offset)%self.n
            k = abs(float(self.curvature[j]))
            ds = float(self.ds[j])
            if not math.isfinite(k) or not math.isfinite(ds) or ds<=0:
                return 0.0
            if k>0.48:
                w = min(1.0,max(0.0,(k-0.48)/0.17))
                w = w*w*(3.0-2.0*w)
                local = 1.25-0.35*w
                cap = min(cap,math.sqrt(local*local+0.60*max(0.0,d-response)))
            d += ds
            if d >= max(1.80,self.stopping_horizon(v+0.18)):
                break
        return cap

    def v848_tracking_approach_cap(self, idx, v):
        # Track3-specific trial around the V835 tracking failure. The original
        # path and all stopping-horizon checks remain in force. Smooth spatial
        # ramps keep the limit from jumping at the boundary.
        if not math.isfinite(v) or v < 0 or self.n != 714:
            return 0.0
        cap = self.max_speed
        d = 0.0
        response = 0.75*(v+0.18)+0.12
        for offset in range(self.n):
            j = (idx+offset)%self.n
            if 550 <= j <= 620:
                w = min(1.0,(j-550)/22.0,(620-j)/10.0)
                w = w*w*(3.0-2.0*w)
                local = 1.25-0.21*w
                cap = min(cap,math.sqrt(local*local+0.60*max(0.0,d-response)))
            ds = float(self.ds[j])
            if not math.isfinite(ds) or ds<=0:
                return 0.0
            d += ds
            if d >= max(1.80,self.stopping_horizon(v+0.18)):
                break
        return cap

    def v848_tracking_torque_cap(self, v, target, demand):
        # Reduction only. Do not permit a lagging steering actuator to be
        # compensated by higher propulsion. No change to hard tracking limits.
        if getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False):
            return demand
        if not all(math.isfinite(z) for z in (v,target,demand,self.path_cte,
                self.path_heading_error,self.steering_sync_gap)):
            return 0.0
        c = abs(self.path_cte)
        h = abs(math.degrees(self.path_heading_error))
        g = abs(math.degrees(self.steering_sync_gap))
        weight = min(1.0,max(0.0,(c-0.012)/0.028,(h-2.5)/5.5,(g-1.5)/2.0))
        if weight<=1e-9:
            return demand
        # Absolute cap, not cumulative subtraction on repeated callbacks.
        # Empirical low-speed holding estimate, not a stopping-distance model.
        cap = min(demand,(0.65-0.30*weight)/28.0)
        if (not 230<=int(self.idx)<=460 and not 550<=int(self.idx)<=650
                and c<=0.008 and h<=1.5 and 1.5<g<2.2
                and all(math.isfinite(z) for z in (self.velocity_error,self.profile_target,
                    self.actual_throttle,self.throttle))
                and 0<=self.velocity_error<=0.035
                and 0<=self.profile_target-target<=0.001
                and target-v>=0.30
                and 0<=self.actual_throttle<=self.max_throttle+1e-6
                and 0<=self.throttle<=self.max_throttle
                and self.actual_throttle<=self.throttle+0.001):
            confidence=min(1.0,max(0.0,(2.2-g)/0.7),
                           max(0.0,(target-v-0.30)/0.15),
                           max(0.0,(0.008-c)/0.004))
            cap=min(demand,cap+0.006*confidence)
        if (not 140<=int(self.idx)<=252 and not 290<=int(self.idx)<=400
                and not 550<=int(self.idx)<=650
                and 0.25<=v<=0.70 and c<=0.006 and h<=1.5 and 1.5<g<2.05
                and all(math.isfinite(z) for z in (self.velocity_error,self.profile_target,
                    self.actual_throttle,self.throttle))
                and 0<=self.velocity_error<=0.025
                and 0<=self.profile_target-target<=0.001 and target-v>=0.35
                and 0<=self.actual_throttle<=self.max_throttle+1e-6
                and 0<=self.throttle<=self.max_throttle
                and abs(self.actual_throttle-self.throttle)<=0.001):
            w=max(0.0,min(1.0,(2.05-g)/0.55,(0.006-c)/0.004,
                            (1.5-h)/1.0,(target-v-0.35)/0.12))
            retained=min(demand,cap+0.004*w,self.throttle,self.actual_throttle,
                         max(0.0,target-0.18)/38.0)
            cap=max(cap,retained)
        # In clear, well-tracked bends, retain some acknowledged torque rather
        # than jumping directly from unrestricted demand to the low-speed cap.
        # Never use this extra hold to increase propulsion or bypass later caps.
        if (40<=int(self.idx)<695 and not 140<=int(self.idx)<=252
                and not 290<=int(self.idx)<=400 and not 550<=int(self.idx)<=650
                and 0.25<=v<=0.80 and c<=0.006 and h<=1.5 and 1.5<g<2.4
                and all(math.isfinite(z) for z in (self.velocity_error,self.profile_target,
                    self.actual_throttle,self.throttle))
                and 0<=self.velocity_error<=0.025
                and 0<=self.profile_target-target<=0.001 and target-v>=0.32
                and 0<=self.actual_throttle<=self.max_throttle+1e-6
                and 0<=self.throttle<=self.max_throttle
                and abs(self.actual_throttle-self.throttle)<=0.001
                and isinstance(getattr(self,'sync_last_stamp',None),int)
                and getattr(self,'_v848_guard_state',None) is None):
            w=max(0.0,min(1.0,(2.4-g)/0.9,(0.006-c)/0.004,
                          (1.5-h)/1.0,(target-v-0.32)/0.10))
            retained=min(demand,cap+0.006*w,self.throttle,self.actual_throttle,
                         max(0.0,min(1.18,target-0.04)-0.10)/40.0)
            cap=max(cap,retained)
        stamp = getattr(self,'sync_last_stamp',None)
        last = getattr(self,'_v848_tracking_log',None)
        if cap < demand and isinstance(stamp,int) and (last is None or stamp-last>=500000000):
            print(f"V848 TRACKING TORQUE | WP={self.idx} | CTE={c:.4f} | "
                  f"Heading={h:.2f} | Gap={g:.2f} | Speed={v:.4f} | "
                  f"Demand={demand:.4f} | Cap={cap:.4f}",flush=True)
            self._v848_tracking_log=stamp
        return cap

    def planned_speed(self, idx):
        # Retain original clearance/curvature speed profile; preview 0.65 m.
        distance = 0.0
        j = idx
        target = self.max_speed
        for _ in range(self.n):
            curve = max(abs(float(self.curvature[j])), 1e-6)
            local = self.expanded_local_speed(
                float(self.velocity[j]),
                curve
            )
            approach = self.approach_velocity_v70(
                local,
                distance,
                self.guard_speed
            )

            target = min(target,approach)
            distance += float(self.ds[j])
            if distance >= max(
                0.65,
                self.stopping_horizon(
                    self.guard_speed+0.18
                )
            ):
                break
            j = (j+1)%self.n
        target = min(target,self.v848_curve_entry_cap(idx,self.guard_speed),
                     self.v848_tracking_approach_cap(idx,self.guard_speed))
        if getattr(self, 'recovering', False):
            target = min(target, 0.10)
        return max(0.0, target)

    def choose_safe_speed(self, x, y, yaw, candidate, points, v, target):

        started = time.monotonic()
        checks = 0

        angles = np.linspace(
            self.actual_steering,
            candidate,
            3
        )

        # Cache only within the current sensor packet.
        cache = {}

        def safe(horizon):

            nonlocal checks

            self.horizon = horizon

            if horizon not in cache:

                checks += 1

                cache[horizon] = all(
                    self.predicted_safe(
                        x,y,yaw,a,points
                    )
                    for a in angles
                )

            return cache[horizon]

        try:

            # Original stationary preparation.
            if (
                getattr(self,"phase","DRY_RUN")
                in ("DRY_RUN","PRE_STEER")
                and v<0.01
                and abs(self.actual_throttle)<0.001
            ):
                return target if safe(0.30) else None

            # Never reduce the measured-speed
            # stopping horizon.

            floor = self.stopping_horizon(
                v+0.18
            )

            levels = [target]

            while levels[-1]>0.10+1e-8:

                levels.append(
                    max(0.10,levels[-1]-0.05)
                )

            def horizon_at(i):

                return max(
                    floor,
                    self.stopping_horizon(
                        levels[i]+0.18
                    )
                )

            # Test the requested speed first.

            if safe(horizon_at(0)):

                chosen = 0

            # If even the lowest level fails,
            # authorize no propulsion.

            elif not safe(
                horizon_at(len(levels)-1)
            ):

                self.horizon = floor
                print(f"V848 STOPPING HORIZON REJECTED | WP={self.idx} | "
                      f"Speed={v:.4f} | Target={target:.4f} | Floor={floor:.4f} | "
                      f"CTE={self.path_cte:.4f} | ActualSteer={math.degrees(self.actual_steering):.3f} | "
                      f"CandidateSteer={math.degrees(candidate):.3f} | Applied={self.actual_throttle:.4f}",flush=True)
                return None

            else:

                # Search between the rejected
                # and verified safe levels.

                bad = 0
                good = len(levels)-1

                while good-bad>1:

                    mid = (bad+good)//2

                    if safe(horizon_at(mid)):
                        good = mid
                    else:
                        bad = mid

                chosen = good

            self.horizon = horizon_at(chosen)

            # Return only an explicitly checked level.

            assert cache[self.horizon]

            self.max_horizon_seen = max(
                self.max_horizon_seen,
                self.horizon
            )

            return levels[chosen]

        finally:

            self.prediction_ms = (
                time.monotonic()-started
            )*1000.0

            self.prediction_checks = checks


    def expanded_local_speed(self, base, curve):

        if not all(math.isfinite(z) for z in (base,curve)):
            return 0.0

        if base <= 0.0:
            return 0.0

        curve = max(abs(curve),1e-6)

        # Only boost sections with a high original
        # velocity profile and low curvature.

        profile_factor = min(
            1.0,
            max(0.0,(base-0.85)/0.15)
        )

        straight_factor = min(
            1.0,
            max(0.0,(0.18-curve)/0.08)
        )

        boost = (
            0.75
            *profile_factor
            *straight_factor
        )

        return min(
            self.max_speed,
            2.10*base+boost,
            math.sqrt(0.56/curve)
        )

    def approach_velocity_v70(self, local_cap, distance, v):

        if not all(math.isfinite(z) for z in (
            local_cap,distance,v
        )):
            return 0.0

        if local_cap <= 0.0:
            return 0.0

        # Preserve response-distance reserve.

        response_distance = (
            0.75*(max(0.0,v)+0.18)+0.12
        )

        available = max(
            0.0,
            distance-response_distance
        )

        # Provisional approach regulation model.
        # Does not replace the collision guard.

        approach = math.sqrt(
            local_cap**2
            +2.0*0.30*available
        )

        # Small bounded allowance for distant
        # low-speed sections.

        return min(
            self.max_speed,
            1.75,
            local_cap+0.15,
            approach
        )

    def racing_boost_allowed(self, v, target):

        if getattr(
            self,"steering_sync_gap",
            float("inf")
        )>math.radians(1.5):
            return False


        if not all(math.isfinite(z) for z in (
            v,target,self.path_cte,
            self.path_heading_error,
            self.profile_target
        )):
            return False

        if getattr(self,"phase","")!="DRIVE":
            return False

        if getattr(self,"recovering",False):
            return False

        # Preserve the previously validated
        # protection around the problem section.

        if 270<=int(self.idx)<=420:
            return False

        return (
            0.0<=v<0.75
            and target>=0.55
            and target-v>=0.18
            and abs(self.path_cte)<=0.020
            and abs(self.path_heading_error)
                <=math.radians(3.0)
            and max(
                0.0,self.profile_target-target
            )<=0.025
        )

    def governor_cap(self, v, target):

        if not all(math.isfinite(z) for z in (v,target)):
            return 0.0

        if target <= 0.0:
            return 0.0

        # Preserve stable low-speed acquisition,
        # recovery and final approach.

        if target <= 0.25:
            self.governor_reference = target
            self.governor_limit = min(
                self.max_throttle,0.028
            )
            return self.governor_limit

        # Fixed forward preview based on maximum
        # authorized speed and existing safety model.

        preview = self.stopping_horizon(
            max(1.0,v)+0.18
        )

        distance = 0.0
        j = int(self.idx)
        upcoming_cap = target

        for _ in range(self.n):

            curve = abs(float(self.curvature[j]))
            local_velocity = float(self.velocity[j])
            ds = float(self.ds[j])

            if (
                not all(math.isfinite(z) for z in (
                    curve,local_velocity,ds
                ))
                or ds <= 0.0
                or local_velocity < 0.0
            ):
                return 0.0

            local_cap = self.expanded_local_speed(
                local_velocity,
                curve
            )

            approach_cap = self.approach_velocity_v70(
                local_cap,
                distance,
                v
            )

            upcoming_cap = min(
                upcoming_cap,approach_cap
            )

            if distance >= preview:
                break

            distance += ds
            j = (j+1)%self.n

        # Keep propulsion below the speed ceiling.
        # This is a provisional throttle model,
        # not a replacement for collision protection.

        reference = max(
            0.0,upcoming_cap-0.10
        )

        # Higher propulsion is permitted only
        # when the complete preview and the
        # collision guard permit higher speed.

        boost = self.racing_boost_allowed(
            v,target
        )

        self.racing_boost = boost

        if upcoming_cap >= 1.05 and target >= 1.05:

            section_limit = min(
                self.max_throttle,
                0.040 if boost else 0.036
            )

        else:

            section_limit = min(
                self.max_throttle,
                0.028
            )

        governor_ratio = (
            24.0 if boost
            else 26.0 if section_limit > 0.028
            else 30.0
        )

        if (boost and not 230<=int(self.idx)<=460
                and math.isfinite(self.actual_throttle)
                and math.isfinite(self.throttle)
                and abs(self.actual_throttle-self.throttle)<=0.001
                and reference-v>=0.16):
            governor_ratio = 23.0

        limit = min(
            section_limit,
            reference/governor_ratio
        )

        self.high_speed_section = (
            section_limit > 0.028
        )

        # Further reduce torque if approaching
        # the reference speed.

        limit -= 0.010*max(
            0.0,v-reference
        )

        # Bounded normal-running governor uplift, not a speed authorization.
        # Preserve the protected section throttle cap and all collision checks.
        if (getattr(self,'phase','') == 'DRIVE'
                and not getattr(self,'recovering',False)
                and all(math.isfinite(z) for z in (self.path_cte,
                    self.path_heading_error,self.steering_sync_gap,
                    self.profile_target,self.throttle,self.actual_throttle))
                and abs(self.path_cte)<=0.015
                and abs(self.path_heading_error)<=math.radians(2.5)
                and 0<=self.steering_sync_gap<=math.radians(1.5)
                and max(0.0,self.profile_target-target)<=0.025
                and 0<=self.actual_throttle<=self.max_throttle+0.001
                and abs(self.actual_throttle-self.throttle)<=0.002
                and reference-v>=0.075 and target-v>=0.175):
            # Performance trial: bounded extra propulsion on clear, stable tracking.
            # Do not increase section or steering caps, or the hard speed cutoff.
            candidate = min(section_limit,reference/21.5)
            limit = max(limit,min(candidate,limit+0.004))
            # Extra corner/straight torque only with substantial checked speed headroom.
            # Section and steering caps are still applied later, independently.
            if (not 230<=int(self.idx)<=460 and target>=0.75
                    and upcoming_cap>=0.75 and reference-v>=0.13
                    and target-v>=0.20 and abs(float(self.curvature[int(self.idx)]))<=0.45
                    and upcoming_cap >= self.expanded_local_speed(
                        float(self.velocity[int(self.idx)]),abs(float(self.curvature[int(self.idx)])))-0.035):
                candidate = min(self.max_throttle,0.042,reference/21.0)
                limit = max(limit,min(candidate,limit+0.008))
        # V848: extra propulsion in stable clear tracking, only with a checked
        # speed margin. The section, steering and predictive caps still apply.
        if (self.v848_torque_ready(v,target,reference)
                and not 550<=int(self.idx)<=650):
            extra_ceiling = 0.042 if upcoming_cap>=1.05 else 0.034
            candidate = min(self.max_throttle,extra_ceiling,reference/22.0)
            limit = max(limit,min(candidate,limit+0.005))
        limit = max(0.0,limit)

        self.governor_reference = reference
        self.governor_limit = limit

        return limit

    def v848_torque_ready(self,v,target,reference):
        if (getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False)
                or not isinstance(getattr(self,'sync_last_stamp',None),int)):
            return False
        if not all(math.isfinite(z) for z in (v,target,reference,self.path_cte,
                self.path_heading_error,self.steering_sync_gap,self.velocity_error,
                self.throttle,self.actual_throttle)):
            return False
        return (0.0<=v<0.95 and target-v>=0.30 and reference-v>=0.20
                and abs(self.path_cte)<=0.010
                and abs(self.path_heading_error)<=math.radians(2.0)
                and 0<=self.steering_sync_gap<=math.radians(1.25)
                and 0<=self.velocity_error<=0.035
                and 0<=self.throttle<=self.max_throttle
                and 0<=self.actual_throttle<=self.max_throttle+1e-6
                and self.actual_throttle<=self.throttle+0.001)

    def v848_section_torque_cap(self,v,target):
        base=self.section_throttle_cap()
        idx=int(self.idx)
        if (not 290<=idx<=400 or target<1.05
                or not self.v848_torque_ready(v,target,self.governor_reference)):
            return base
        # Only the low-curvature stretch within the old protected section.
        # Look ahead one metre; preserve existing caps on approaching curves.
        j=idx; d=0.0; kmax=0.0
        for _ in range(self.n):
            k=abs(float(self.curvature[j])); ds=float(self.ds[j])
            if not math.isfinite(k) or not math.isfinite(ds) or ds<=0:
                return base
            kmax=max(kmax,k); d+=ds
            if d>=1.0: break
            j=(j+1)%self.n
        weight=min(1.0,max(0.0,(0.28-kmax)/0.12),
                   max(0.0,(target-v-0.30)/0.20),
                   max(0.0,(self.governor_reference-v-0.20)/0.15),
                   max(0.0,(idx-290)/20),max(0.0,(400-idx)/20))
        cap=min(self.max_throttle,0.040,base+0.014*weight)
        if cap>base+0.001:
            stamp=self.sync_last_stamp
            last=getattr(self,'_v848_section_log',None)
            if last is None or stamp-last>=500000000:
                print(f"V848 STRAIGHT TORQUE | WP={idx} | V={v:.4f} | Target={target:.4f} | Cap={cap:.4f}",flush=True)
                self._v848_section_log=stamp
        return max(base,cap)

    def section_throttle_cap(self):

        idx = int(self.idx)

        # Gradually remove the extra boost
        # before entering the protected section.

        blend = min(
            1.0,
            max(
                0.0,
                (270-idx)/40.0,
                (idx-420)/40.0
            )
        )

        blend = blend*blend*(3.0-2.0*blend)

        normal_cap = min(
            self.max_throttle,
            0.036+0.006*blend
        )
        restricted_cap = min(
            normal_cap,0.026
        )

        # Smooth transition into the section
        # associated with previous failures.

        if 270 <= idx < 310:

            weight = (idx-270)/40.0

        elif 310 <= idx <= 380:

            weight = 1.0

        elif 380 < idx <= 420:

            weight = (420-idx)/40.0

        else:

            weight = 0.0

        # Smoothstep prevents abrupt changes
        # at the section boundaries.

        weight = (
            weight*weight*(3.0-2.0*weight)
        )

        cap = (
            normal_cap
            -weight*(normal_cap-restricted_cap)
        )

        return max(
            0.0,min(normal_cap,cap)
        )

    def v848_original_acceleration_interval(self, v, target):

        # Keep the original acceleration interval
        # during recovery or restricted sections.

        normal = self.speed_update_period

        if getattr(self,"recovering",False):
            return normal

        if getattr(self,"phase","")!="DRIVE":
            return normal

        # Only accelerate more frequently while
        # tracking accurately at low velocity.

        if not all(math.isfinite(z) for z in (
            v,target,self.throttle,self.actual_throttle
        )):
            return normal

        if (
            0.0<=v<0.55
            and target>=0.45
            and abs(self.path_cte)<=0.025
            and abs(self.path_heading_error)<=math.radians(5)
            and abs(self.actual_throttle-self.throttle)<=0.001
            and self.section_throttle_cap()>=0.028
        ):
            if self.racing_boost_allowed(
                v,target
            ):

                return min(normal,0.20)

            if v<0.35:
                return min(normal,0.30)

        return normal

    # V848: shorten only the normal low-speed entry ramp, not any safety cap.
    def v848_entry_interval(self, v, target, normal):
        idx = getattr(self,"idx",None)
        start = getattr(self,"start_idx",None)
        if (getattr(self,"phase","") != "DRIVE"
                or getattr(self,"recovering",False)
                or start != 20 or idx is None or not 20 <= idx <= 40):
            return normal
        gap = getattr(self,"steering_sync_gap",float("inf"))
        if not all(math.isfinite(z) for z in (
            v,target,self.throttle,self.actual_throttle,self.path_cte,
            self.path_heading_error,gap,self.profile_target)):
            return normal
        if (0.0 <= v < 0.35 and 0.35 <= target <= 0.85
                and target-v >= 0.18
                and abs(self.path_cte) <= 0.020
                and abs(self.path_heading_error) <= math.radians(3.0)
                and 0.0 <= gap <= math.radians(1.5)
                and abs(self.actual_throttle-self.throttle) <= 0.001
                and 0.0 <= self.throttle <= 0.020
                and 0.0 <= self.actual_throttle <= 0.020
                and max(0.0,self.profile_target-target) <= 0.25
                and self.section_throttle_cap() >= 0.028):
            result = min(normal,0.16)
            if result < normal:
                if not getattr(self,"_v848_entry_reported",False):
                    print(f"V848 ENTRY RAMP | WP={idx} | Speed={v:.3f} | "
                          f"Target={target:.3f} | Interval={result:.2f}",flush=True)
                    self._v848_entry_reported = True
            return result
        return normal

    def v848_fast_rise(self, v, target):
        # Faster ramp only after the normal holding controller has authorized
        # a fresh-packet increase; never raise any upstream throttle cap.
        idx = getattr(self,'idx',None)
        stamp = getattr(self,'sync_last_stamp',None)
        if (getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False)
                or not getattr(self,'_v848_hold_active',False)
                or not getattr(self,'_v848_allow_rise',False)
                or not isinstance(stamp,int) or idx is None
                or not 0<=int(idx)<self.n or 230<=int(idx)<=460 or 550<=int(idx)<=650
                or getattr(self,'_v848_fast_rise_stamp',None)==stamp):
            return False
        if not all(math.isfinite(z) for z in (v,target,self.path_cte,
                self.path_heading_error,self.steering_sync_gap,self.velocity_error,
                self.profile_target,self.actual_throttle,self.throttle,self.governor_reference)):
            return False
        if not (0.15<=v<0.75 and target>=0.65 and target-v>=0.25
                and self.governor_reference-v>=0.16
                and abs(self.path_cte)<=0.010
                and abs(self.path_heading_error)<=math.radians(2.0)
                and 0<=self.steering_sync_gap<=math.radians(1.25)
                and 0<=self.velocity_error<=0.035
                and 0<=self.profile_target-target<=0.001
                and 0<=self.throttle<=self.max_throttle
                and 0<=self.actual_throttle<=self.max_throttle
                and abs(self.actual_throttle-self.throttle)<=0.001):
            return False
        profile=getattr(self,'_v848_corner_profile',None)
        if profile is None or len(profile)!=self.n:
            return False
        j=int(idx); d=0.0; local=float(profile[j])
        if not math.isfinite(local) or local<v+0.20:
            return False
        for _ in range(self.n):
            k=abs(float(self.curvature[j])); p=float(profile[j]); ds=float(self.ds[j])
            if (not all(math.isfinite(z) for z in (k,p,ds)) or ds<=0
                    or k>0.35 or p<local-0.025 or p<v+0.20):
                return False
            d+=ds
            if d>=0.65:
                return True
            j=(j+1)%self.n
        return False

    def v848_original_ramp_ready(self,v,target):
        idx=int(self.idx)
        stamp=getattr(self,'sync_last_stamp',None)
        return (not 550<=idx<=650 and not 205<=idx<=280
                and (not 280<idx<=460 or 310<=idx<=370)
                and 0.10<=v<0.75
                and self.v848_torque_ready(v,target,self.governor_reference)
                and abs(self.actual_throttle-self.throttle)<=0.001
                and getattr(self,'_v848_extra_ramp_stamp',None)!=stamp
                and (not self._v848_hold_active or self._v848_allow_rise))

    def v848_prior_ramp_ready(self,v,target):
        if self.v848_original_ramp_ready(v,target):
            return True
        # Recover cruising speed in clean, already checked curves, including
        # the previously excluded sections. No change to any torque ceiling.
        stamp=getattr(self,'sync_last_stamp',None)
        if (not isinstance(stamp,int) or getattr(self,'_v848_extra_ramp_stamp',None)==stamp
                or not getattr(self,'_v848_hold_active',False)
                or not getattr(self,'_v848_allow_rise',False)
                or getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False)
                or not all(math.isfinite(z) for z in (v,target,self.profile_target,
                    self.governor_reference,self.path_cte,self.path_heading_error,
                    self.steering_sync_gap,self.velocity_error,self.throttle,self.actual_throttle))):
            return False
        if not (0.15<=v<0.55 and target>=0.65 and target-v>=0.25
                and self.governor_reference-v>=0.15
                and abs(self.path_cte)<=0.006 and abs(self.path_heading_error)<=math.radians(1.5)
                and 0<=self.steering_sync_gap<=math.radians(1.0)
                and 0<=self.velocity_error<=0.025 and 0<=self.profile_target-target<=0.001
                and 0<=self.throttle<=self.max_throttle
                and 0<=self.actual_throttle<=self.max_throttle+1e-6
                and abs(self.actual_throttle-self.throttle)<=0.001):
            return False
        return self.v848_flat_preview(v,target,0.55,0.035)

    def v848_ramp_ready(self,v,target):
        if self.v848_prior_ramp_ready(v,target):
            return True
        stamp=getattr(self,'sync_last_stamp',None)
        if (not isinstance(stamp,int) or getattr(self,'_v848_extra_ramp_stamp',None)==stamp
                or getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False)
                or not getattr(self,'_v848_hold_active',False)
                or not getattr(self,'_v848_allow_rise',False)
                or not all(math.isfinite(z) for z in (v,target,self.profile_target,
                    self.governor_reference,self.path_cte,self.path_heading_error,
                    self.steering_sync_gap,self.velocity_error,self.throttle,self.actual_throttle))):
            return False
        # Fresh aligned packet, normal tracking, acknowledged torque, stable
        # upcoming profile. No increase over existing demand and governor caps.
        return (0.15<=v<0.75 and target-v>=0.27 and self.governor_reference-v>=0.18
                and abs(self.path_cte)<=0.006 and abs(self.path_heading_error)<=math.radians(1.5)
                and 0<=self.steering_sync_gap<=math.radians(1.0)
                and 0<=self.velocity_error<=0.025 and 0<=self.profile_target-target<=0.001
                and 0<=self.throttle<=self.max_throttle
                and 0<=self.actual_throttle<=self.max_throttle+1e-6
                and abs(self.actual_throttle-self.throttle)<=0.001
                and self.v848_flat_preview(v,target,0.70,0.025))

    def v848_flat_preview(self,v,target,horizon,drop):
        profile=getattr(self,'_v848_corner_profile',None)
        if profile is None or len(profile)!=self.n:
            return False
        j=int(self.idx)%self.n; d=0.0; local=float(profile[j])
        if not math.isfinite(local): return False
        for _ in range(self.n):
            p=float(profile[j]); ds=float(self.ds[j]); k=abs(float(self.curvature[j]))
            if (not all(math.isfinite(z) for z in (p,ds,k)) or ds<=0
                    or k>0.68 or p<local-drop or p<v+0.20): return False
            d+=ds
            if d>=horizon: return True
            j=(j+1)%self.n
        return False

    def v848_observe_ramp(self,v,target):
        # Distinct accepted samples only; no interpolation or stale propulsion.
        stamp=getattr(self,'sync_last_stamp',None)
        if (getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False)
                or not isinstance(stamp,int) or not all(math.isfinite(z) for z in
                    (v,target,self.profile_target,self.velocity_error,self.path_cte,
                     self.path_heading_error,self.steering_sync_gap,self.throttle,self.actual_throttle))
                or not (0<=v<0.75 and 0<=self.profile_target-target<=0.001
                    and 0<=self.velocity_error<=0.025 and abs(self.path_cte)<=0.008
                    and abs(self.path_heading_error)<=math.radians(1.5)
                    and 0<=self.steering_sync_gap<=math.radians(1.0)
                    and 0<=self.throttle<=self.max_throttle
                    and 0<=self.actual_throttle<=self.max_throttle+1e-6
                    and abs(self.throttle-self.actual_throttle)<=0.001)):
            self._v848_ramp_evidence=None
            return
        prev=getattr(self,'_v848_ramp_evidence',None)
        if prev is not None and stamp==prev[0]:
            if target<prev[2]-0.001 or abs(v-prev[1])>0.001:
                self._v848_ramp_evidence=None
            return
        count=1
        if prev is not None and 0.03<=(stamp-prev[0])/1e9<=0.35:
            # Do not amplify a rising velocity spike or falling speed target.
            if target>=prev[2]-0.025 and v<=prev[1]+0.07:
                count=min(3,prev[3]+1)
        self._v848_ramp_evidence=(stamp,v,target,count)

    def v848_extra_ramp(self,v,target):
        # Extra step only; existing governor, dynamic guard and all demand caps
        # still bound the command. Gain 40 is empirical, not a plant guarantee.
        stamp=getattr(self,'sync_last_stamp',None)
        evidence=getattr(self,'_v848_ramp_evidence',None)
        if (evidence is None or not isinstance(stamp,int) or evidence[0]!=stamp
                or evidence[3]<2 or getattr(self,'_v848_perf_rise_stamp',None)==stamp
                or getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False)
                or getattr(self,'_v848_guard_state',None) is not None
                or not all(math.isfinite(z) for z in (v,target,self.profile_target,
                    self.governor_reference,self.path_cte,self.path_heading_error,
                    self.steering_sync_gap,self.velocity_error,self.throttle,self.actual_throttle))):
            return 0.0
        i=int(self.idx)
        if (not 40<=i<695 or 140<=i<=252 or 310<=i<=390
                or not (0.18<=v<=0.65 and target-v>=0.34
                    and self.governor_reference-v>=0.22
                    and abs(self.path_cte)<=0.008
                    and abs(self.path_heading_error)<=math.radians(1.5)
                    and 0<=self.steering_sync_gap<=math.radians(1.0)
                    and 0<=self.velocity_error<=0.025
                    and 0<=self.profile_target-target<=0.001
                    and 0<=self.throttle<=self.max_throttle
                    and 0<=self.actual_throttle<=self.max_throttle+1e-6
                    and abs(self.actual_throttle-self.throttle)<=0.001)
                or not self.v848_flat_preview(v,target,0.70,0.025)):
            return 0.0
        curve=abs(float(self.curvature[i]))
        if not math.isfinite(curve): return 0.0
        max_step=0.006 if curve<=0.18 else 0.005
        if 550<=i<=650: max_step=min(max_step,0.005)
        cutoff=min(1.18,max(0.04,target-0.04))
        envelope=max(0.0,cutoff-0.10)/40.0
        return max(0.0,min(max_step,envelope-max(self.throttle,self.actual_throttle)))

    def acceleration_interval(self, v, target):
        normal = self.v848_original_acceleration_interval(v,target)
        normal = self.v848_entry_interval(v,target,normal)
        if self.v848_extra_ramp(v,target)>0.004:
            return min(normal,0.10)
        if self.v848_fast_rise(v,target) or self.v848_ramp_ready(v,target):
            return min(normal,0.12)
        return normal

    def synchronized_steering(self, candidate):

        if getattr(self,"phase","")!="DRIVE":
            self.steering_sync_gap = 0.0
            return float(candidate)

        actual = float(self.actual_steering)
        previous = float(self.held_steer)

        if not all(math.isfinite(z) for z in (
            actual,previous,candidate
        )):
            raise RuntimeError("INVALID STEERING FEEDBACK")

        old_gap = abs(previous-actual)

        # Preserve the hard steering safety limit.
        if old_gap>math.radians(5.0):

            raise RuntimeError(
                "STEERING TRACKING ERROR"
            )

        # Prevent a new command from getting
        # too far ahead of actuator feedback.

        if (
            abs(candidate-actual)>math.radians(3.0)
            and abs(candidate-actual)>old_gap
        ):
            candidate = previous

        self.steering_sync_gap = max(
            old_gap,
            abs(candidate-actual)
        )

        return float(candidate)


    def steering_throttle_cap(self):

        gap = getattr(
            self,"steering_sync_gap",
            float("inf")
        )

        if not math.isfinite(gap):
            return 0.0

        deg = math.degrees(gap)

        if deg<=1.5:
            return self.max_throttle

        weight = min(
            1.0,max(0.0,(deg-1.5)/3.0)
        )

        weight = (
            weight*weight*(3.0-2.0*weight)
        )

        cap = (
            self.max_throttle
            -weight*(self.max_throttle-0.020)
        )

        if deg>=2.5:
            cap = min(
                cap,
                max(0.0,self.throttle)
            )

        return max(
            0.0,min(self.max_throttle,cap)
        )

    # V848: anticipate a speed cut using distinct accepted motion samples.
    # This is a reduction-only heuristic, not a replacement for the hard cutoff.
    def v848_predictive_demand(self, v, target, demand):
        stamp = getattr(self,"sync_last_stamp",None)
        cutoff = max(0.04,target-0.04)
        if (getattr(self,"phase","")!="DRIVE" or getattr(self,"recovering",False)
                or not isinstance(stamp,int)
                or not all(math.isfinite(z) for z in (v,target,demand))):
            self._v848_trend = None
            return demand
        previous = getattr(self,"_v848_trend",None)
        closing = 0.0
        if previous is not None:
            pt,pv,pc,old_closing = previous
            dt = (stamp-pt)/1e9
            if 0.03 <= dt <= 0.35:
                closing = max(0.0,(v-pv)/dt)+max(0.0,(pc-cutoff)/dt)
            elif stamp == pt:
                # Do not differentiate a repeated packet or create new evidence.
                closing = old_closing
        if previous is None or stamp != previous[0]:
            self._v848_trend = (stamp,v,cutoff,closing)
        if not (0.25 <= v < cutoff and target>=0.35 and demand>0.0
                and cutoff-v <= 0.16 and self.actual_throttle>0.005):
            return demand
        # Limit the projection to 0.12 m/s; no claim of calibrated plant dynamics.
        predicted = v+min(0.12,0.20*closing)
        margin = cutoff-predicted
        if margin >= 0.08:
            return demand
        factor = 0.65+0.35*max(0.0,margin)/0.08
        reduced = min(demand,max(0.0,self.throttle),demand*factor)
        last = getattr(self,"_v848_last_taper_stamp",None)
        if reduced < demand-1e-6 and (last is None or stamp-last>=500000000):
            print(f"V848 PREDICTIVE TAPER | WP={self.idx} | Speed={v:.4f} | "
                  f"Target={target:.4f} | Projected={predicted:.4f} | "
                  f"Demand={demand:.4f} | Limited={reduced:.4f}",flush=True)
            self._v848_last_taper_stamp=stamp
        return reduced

    # V848: stationary, spatially smooth propulsion reference. The existing
    # dynamic planner and collision-checked target remain authoritative.
    def v848_build_corner_profile(self):
        n = int(self.n)
        if n < 3 or not math.isfinite(self.max_speed) or self.max_speed <= 0:
            raise ValueError("Invalid profile size or speed cap")
        ds = [float(z) for z in self.ds]
        if len(ds) != n or any(not math.isfinite(z) or z <= 0 for z in ds):
            raise ValueError("Invalid profile spacing")
        local = []
        for b,k in zip(self.velocity,self.curvature):
            b,k = float(b),float(k)
            if not (math.isfinite(b) and math.isfinite(k) and b > 0):
                raise ValueError("Invalid local profile")
            local.append(self.expanded_local_speed(b,abs(k)))
        if len(local)!=n or any(not math.isfinite(z) or z <= 0 for z in local):
            raise ValueError("Invalid expanded profile")
        # Same approach function as V818, at a fixed representative speed.
        nominal = 0.75
        horizon = max(0.65,self.stopping_horizon(nominal+0.18))
        raw = []
        for i in range(n):
            d,cap = 0.0,self.max_speed
            for offset in range(n):
                j = (i+offset)%n
                cap = min(cap,self.approach_velocity_v70(local[j],d,nominal))
                d += ds[j]
                if d >= horizon:
                    break
            raw.append(cap)
        # Circular backward/forward squared-speed envelope. Never raise raw caps.
        q = [z*z for z in raw]
        for _ in range(n):
            previous = q[:]
            for i in range(n-1,-1,-1):
                q[i] = min(q[i],q[(i+1)%n]+2*0.30*ds[i])
            for i in range(n):
                j = (i+1)%n
                q[j] = min(q[j],q[i]+2*0.45*ds[i])
            if max(abs(a-b) for a,b in zip(q,previous)) < 1e-12:
                break
        else:
            raise ValueError("Profile envelope did not converge")
        profile = tuple(math.sqrt(max(0.0,z)) for z in q)
        return tuple(raw),profile

    def v848_corner_demand(self, v, target, demand):
        # Fallback preserves the V818 taper when tracking or collision clearance
        # is marginal, during recovery, or when the new reference is unavailable.
        stamp = getattr(self,"sync_last_stamp",None)
        gap = getattr(self,"steering_sync_gap",float("inf"))
        idx = getattr(self,"idx",None)
        eligible = (getattr(self,"phase","")=="DRIVE"
            and not getattr(self,"recovering",False)
            and isinstance(stamp,int) and idx is not None
            and all(math.isfinite(z) for z in (v,target,demand,gap,
                self.path_cte,self.path_heading_error,self.profile_target,
                self.actual_throttle,self.throttle))
            and 0 <= int(idx) < self.n
            and abs(self.path_cte)<=0.020
            and abs(self.path_heading_error)<=math.radians(3.0)
            and 0<=gap<=math.radians(1.5)
            and max(0.0,self.profile_target-target)<=0.025
            and 0<=self.actual_throttle<=self.max_throttle+0.001
            and 0<=v and target>=0.35 and demand>=0)
        if not eligible:
            self._v848_corner_trend = None
            return self.v848_predictive_demand(v,target,demand)
        if not hasattr(self,"_v848_corner_profile"):
            try:
                raw,profile = self.v848_build_corner_profile()
                self._v848_corner_profile = profile
                print(f"V848 SMOOTH PROFILE | Points={len(profile)} | "
                      f"Min={min(profile):.4f} | Max={max(profile):.4f}",flush=True)
            except (ValueError,TypeError,OverflowError):
                self._v848_corner_trend = None
                return self.v848_predictive_demand(v,target,demand)
        reference = min(target,self._v848_corner_profile[int(idx)])
        ref_cut = max(0.04,reference-0.04)
        previous = getattr(self,"_v848_corner_trend",None)
        closing = 0.0
        if previous is not None:
            pt,pv,pc,old_closing = previous
            dt = (stamp-pt)/1e9
            if 0.03 <= dt <= 0.35:
                instantaneous = max(0.0,(v-pv)/dt)+max(0.0,(pc-ref_cut)/dt)
                closing = 0.5*old_closing+0.5*min(2.0,instantaneous)
            elif stamp == pt:
                closing = old_closing
        if previous is None or stamp != previous[0]:
            self._v848_corner_trend = (stamp,v,ref_cut,closing)
        if v < 0.25 or self.actual_throttle <= 0.005 or demand <= 0:
            return demand
        projected = v+min(0.10,0.25*closing)
        margin = ref_cut-projected
        # Continuous smoothstep; no minimum positive throttle is imposed.
        w = min(1.0,max(0.0,(margin-0.015)/0.145))
        factor = 0.72+0.28*w*w*(3.0-2.0*w)
        reduced = demand*factor
        last = getattr(self,"_v848_last_corner_log",None)
        if reduced < demand-1e-6 and (last is None or stamp-last>=500000000):
            print(f"V848 CORNER TAPER | WP={idx} | Speed={v:.4f} | "
                  f"Target={target:.4f} | SmoothRef={reference:.4f} | "
                  f"Projected={projected:.4f} | Demand={demand:.4f} | "
                  f"Limited={reduced:.4f}",flush=True)
            self._v848_last_corner_log=stamp
        return reduced

    # V848: bounded equilibrium propulsion, with explicit actuator acknowledgement.
    # No positive throttle floor. Never overrides governor or safety limits.
    def v848_continuous_demand(self, v, target, demand):
        self._v848_hold_active = False
        self._v848_speed_gain = 0.0
        self._v848_allow_rise = False
        stamp = getattr(self, "sync_last_stamp", None)
        gap = getattr(self, "steering_sync_gap", float("inf"))
        idx = getattr(self, "idx", None)
        eligible = (getattr(self,"phase","")=="DRIVE"
            and not getattr(self,"recovering",False)
            and isinstance(stamp,int) and idx is not None
            and 0 <= int(idx) < self.n
            and all(math.isfinite(z) for z in (v,target,demand,gap,
                self.path_cte,self.path_heading_error,self.profile_target,
                self.actual_throttle,self.throttle,self.governor_reference))
            and abs(self.path_cte)<=0.020
            and abs(self.path_heading_error)<=math.radians(3.0)
            and 0<=gap<=math.radians(1.5)
            and max(0.0,self.profile_target-target)<=0.025
            and 0<=self.actual_throttle<=self.max_throttle+0.001
            and 0<=v and target>=0.35 and demand>=0)
        if not eligible:
            self._v848_hold_state = None
            return self.v848_corner_demand(v,target,demand)
        if not hasattr(self,"_v848_corner_profile"):
            try:
                _, self._v848_corner_profile = self.v848_build_corner_profile()
                print(f"V848 SMOOTH PROFILE | Points={self.n}",flush=True)
            except (ValueError,TypeError,OverflowError):
                self._v848_hold_state = None
                return self.v848_corner_demand(v,target,demand)
        # Spatial reserve also covers approaching lower-speed segments. No special
        # slow-down zone at the finish; the original flying-finish logic is intact.
        j = int(idx)
        distance = 0.0
        ref = min(target,self.governor_reference+0.10)
        local_ref = min(ref,self._v848_corner_profile[j])
        curve_max = 0.0
        for _ in range(self.n):
            ref = min(ref,self._v848_corner_profile[j])
            curve_max = max(curve_max,abs(float(self.curvature[j])))
            distance += float(self.ds[j])
            if distance >= 0.35:
                break
            j = (j+1)%self.n

        # Reduce redundant preview conservatism by at most 0.025 m/s.
        # Never exceed the current smooth local reference or dynamic target.
        ref = min(local_ref,ref+0.025)
        ceiling = min(max(0.04,target-0.04),max(0.04,ref-0.04))
        reference = max(0.0,ceiling-0.045)
        previous = getattr(self,"_v848_hold_state",None)
        closing = 0.0
        new_packet = previous is None or stamp != previous[0]
        if previous is not None:
            pt,pv,pc,old_closing = previous
            dt = (stamp-pt)/1e9
            if 0.03 <= dt <= 0.35:
                instant = max(0.0,(v-pv)/dt)+max(0.0,(pc-ceiling)/dt)
                closing = 0.5*old_closing+0.5*min(2.0,instant)
            elif stamp == pt:
                closing = old_closing
        if new_packet:
            self._v848_hold_state = (stamp,v,ceiling,closing)
        # Provisional plant gain, NOT an independently validated speed bound.
        # Use modest feedback, not the boost/taper cycling of V819.
        equilibrium = reference/20.0
        # Raise only the experimental hold cap, never the existing governor.
        # Fade extra propulsion on a falling profile; disable it in protected zone.
        drop = max(0.0,local_ref-ref)
        flat = max(0.0,1.0-drop/0.025)
        curve_weight = max(0.0,1.0-curve_max/0.35)
        gain = flat*(0.5+curve_weight) if not 230<=int(idx)<=460 else 0.0
        # Small extra hold headroom only on non-falling, non-protected profiles.
        # Both steering signs use the same absolute curvature.
        if not 230<=int(idx)<=460 and curve_max<=0.35:
            gain += flat*(0.50+0.50*curve_weight)
        ratio = 23.5-gain-0.75*flat*curve_weight if not 230<=int(idx)<=460 else 24.5-gain
        reserve = max(0.0,ceiling-0.035)/ratio
        self._v848_speed_gain = gain
        hold = max(0.0,equilibrium+0.004*(reference-v))
        projected = v+min(0.12,0.30*closing+24.0*abs(self.throttle-self.actual_throttle))
        # V848: bounded headroom only when the checked target is stable and
        # the vehicle has room to accelerate. All later taper layers remain.
        if (not 230<=int(idx)<=460 and not 550<=int(idx)<=650
                and abs(self.path_cte)<=0.008
                and abs(self.path_heading_error)<=math.radians(1.5)
                and gap<=math.radians(1.0)
                and 0<=self.profile_target-target<=0.001
                and 0<=self.velocity_error<=0.035
                and abs(self.throttle-self.actual_throttle)<=0.001
                and closing<=0.20 and curve_max<=0.28 and drop<=0.010
                and v>=0.25 and ceiling-projected>=0.20):
            confidence = min(1.0,max(0.0,(ceiling-projected-0.20)/0.10),
                             max(0.0,(0.28-curve_max)/0.12),
                             max(0.0,(0.010-drop)/0.010))
            extra = 0.002*confidence
            reserve += extra
            hold += extra
        limited = min(demand,reserve,hold)
        margin = ceiling-projected
        # Begin a modest reduction before a falling reference can trigger a hard cut.
        if (v>=0.45 and target-v<0.28 and target-ref>0.03
                and self.actual_throttle>0.020):
            limited = min(limited,self.actual_throttle-0.002)
        if v>=0.20 and margin<0.075:
            weight = min(1.0,max(0.0,(0.075-margin)/0.075))
            # Based on feedback, not repeated subtraction from last command.
            # Avoid excessive feedback cuts well below the actual checked limit.
            hard_margin = max(0.04,target-0.04)-projected
            decrement = 0.0015 if v < reference and hard_margin >= 0.14 else 0.003
            limited = min(limited,max(0.0,self.actual_throttle-decrement*weight))
        # Earlier reduction near the real hard cutoff; never bypass that cutoff.
        hard_margin = max(0.04,target-0.04)-projected
        if v>=0.25 and hard_margin<0.09:
            w = min(1.0,max(0.0,(0.09-hard_margin)/0.09))
            limited = min(limited,max(0.0,self.actual_throttle-0.004*w))
        self._v848_hold_active = True
        self._v848_allow_rise = (new_packet
            and abs(self.actual_throttle-self.throttle)<=0.001
            and margin>=0.075)
        last = getattr(self,"_v848_last_hold_log",None)
        if new_packet and (last is None or stamp-last>=500000000):
            print(f"V848 HOLD | WP={idx} | Speed={v:.4f} | Target={target:.4f} | "
                  f"Reference={reference:.4f} | Projected={projected:.4f} | "
                  f"Cap={limited:.4f} | Applied={self.actual_throttle:.4f} | "
                  f"Rise={self._v848_allow_rise} | Gain={gain:.3f} | Curve={curve_max:.4f}",flush=True)
            self._v848_last_hold_log=stamp
        return limited

    def v848_original_anticipate_cut(self, v, target, demand):
        # Reduction-only layer, also applied to the fallback controller.
        # Use distinct aligned samples; never infer acceleration from duplicate data.
        stamp = getattr(self,"sync_last_stamp",None)
        if (getattr(self,"phase","")!="DRIVE" or not isinstance(stamp,int)
                or not all(math.isfinite(z) for z in (v,target,demand,self.actual_throttle,self.throttle))
                or v<0 or demand<0 or self.actual_throttle<0):
            self._v848_cut_trend=None
            return demand
        cutoff=min(1.18,max(0.04,target-0.04))
        old=getattr(self,"_v848_cut_trend",None)
        if old is not None and stamp==old[0]:
            cap=getattr(self,"_v848_cut_cap",None)
            return demand if cap is None else min(demand,cap)
        self._v848_cut_cap=None
        closing=0.0
        if old is not None:
            pt,pv,pc,pr=old
            if stamp==pt:
                closing=pr
            elif 0.03<=(stamp-pt)/1e9<=0.35:
                dt=(stamp-pt)/1e9
                closing=min(1.5,max(0.0,(v-pv)/dt)+max(0.0,(pc-cutoff)/dt))
        if old is None or stamp!=old[0]:
            self._v848_cut_trend=(stamp,v,cutoff,closing)
        # Account for a pending increase and measured closing rate. Do not
        # count already-commanded reductions as guaranteed deceleration.
        pending=max(0.0,self.throttle-self.actual_throttle)
        projected=v+min(0.20,0.30*closing+22.0*pending)
        margin=cutoff-projected
        if v<0.40 or self.actual_throttle<0.012 or margin>=0.12 or self.throttle<=0.0:
            return demand
        weight=max(0.0,min(1.0,(0.12-margin)/0.12))
        # Do not let delayed actuator feedback authorize a rise while tapering.
        # No positive throttle floor overrides any earlier demand or safety cap.
        base=min(self.throttle,self.actual_throttle)
        self._v848_cut_cap=min(base,max(0.004,base-0.004*weight))
        reduced=min(demand,self._v848_cut_cap)
        if reduced<demand-0.0005 and (old is None or stamp!=old[0]):
            print(f"V848 PRE-CUT TAPER | WP={self.idx} | V={v:.4f} | Cutoff={cutoff:.4f} | Projected={projected:.4f} | Demand={demand:.4f} | Cap={reduced:.4f}",flush=True)
        return reduced

    def v848_anticipate_cut(self,v,target,demand):
        previous=getattr(self,'_v848_cut_trend',None)
        base=self.v848_original_anticipate_cut(v,target,demand)
        stamp=getattr(self,'sync_last_stamp',None)
        # A stable actuator at low torque may be unnecessarily tapered by
        # a single positive velocity derivative. Use the measured peak
        # steady gain (31.05) rounded up to 32, plus a speed reserve.
        # This is a simulator tuning heuristic, not a certified plant bound.
        if (previous is None or not isinstance(stamp,int) or previous[0]>=stamp
                or not 0.03<=(stamp-previous[0])/1e9<=0.35
                or getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False)
                or not all(math.isfinite(z) for z in (v,target,demand,base,self.profile_target,
                    self.path_cte,self.path_heading_error,self.steering_sync_gap,self.velocity_error,
                    self.throttle,self.actual_throttle))): return base
        cutoff=min(1.18,max(0.04,target-0.04))
        if not (0.25<=v<0.85 and target-v>=0.20 and previous[2]<=cutoff+0.015
                and 0<=self.profile_target-target<=0.001
                and abs(self.path_cte)<=0.006 and abs(self.path_heading_error)<=math.radians(1.5)
                and 0<=self.steering_sync_gap<=math.radians(1.0) and 0<=self.velocity_error<=0.025
                and 0<=self.actual_throttle<=self.max_throttle+1e-6
                and 0<=self.throttle<=self.max_throttle
                and abs(self.actual_throttle-self.throttle)<=0.001
                and max(v,32.0*max(self.actual_throttle,self.throttle))<=cutoff-0.09
                and self.v848_flat_preview(v,target,0.60,0.025)):
            return base
        # Never raise upstream demand, never authorize a rise here: only
        # retain already acknowledged torque rather than subtracting again.
        cap=min(demand,self.throttle,self.actual_throttle,max(0.0,cutoff-0.09)/32.0)
        result=max(base,cap)
        if result>base:
            self._v848_cut_cap=result
        if result>base+0.0005:
            last=getattr(self,'_v848_stable_taper_log',None)
            if last is None or stamp-last>=500000000:
                print(f"V848 STEADY TORQUE | WP={self.idx} | V={v:.4f} | Old={base:.4f} | Cap={result:.4f}",flush=True)
                self._v848_stable_taper_log=stamp
        return result

    def v848_guard_transition(self,v,target,demand):
        # WP208 cut was triggered while the collision-checked target was
        # falling. Reduce earlier, only inside this problematic approach.
        if (getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False)
                or not 180<=int(self.idx)<=230
                or not all(math.isfinite(z) for z in (v,target,demand,self.profile_target))
                or v<0.40 or self.profile_target-target<0.045): return demand
        return min(demand,max(0.0,target-0.16)/32.0)

    def v848_soft_band(self, v, target):
        # Only use the already collision-checked nominal speed headroom.
        # Never change the hard cutoff in a guard-reduced or degraded state.
        return (getattr(self,'phase','')=='DRIVE'
            and not getattr(self,'recovering',False)
            and isinstance(getattr(self,'sync_last_stamp',None),int)
            and all(math.isfinite(z) for z in (v,target,self.path_cte,
                self.path_heading_error,self.steering_sync_gap,self.profile_target,
                self.velocity_error,self.throttle,self.actual_throttle))
            and 0.40<=target and 0<=v<min(target,1.18)
            and 0<=self.profile_target-target<=0.001
            and abs(self.path_cte)<=0.020
            and abs(self.path_heading_error)<=math.radians(3)
            and 0<=self.steering_sync_gap<=math.radians(1.5)
            and 0<=self.velocity_error<=0.08
            and 0<self.throttle<=self.max_throttle
            and 0<=self.actual_throttle<=self.max_throttle+0.000001)

    def v848_soft_band_cap(self, target, demand):
        # Reduction only; never restart a zero command from this band.
        return max(0.0,min(demand,self.throttle,self.actual_throttle,
            0.85*self.throttle,max(0.0,target-0.08)/30.0))

    def v848_forward_torque_cap(self, v, target, demand):
        # Probe the existing planner ahead of the current waypoint. This
        # is nominal preview only and can never raise checked demand.
        if (getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False)
                or not isinstance(getattr(self,'sync_last_stamp',None),int)
                or not all(math.isfinite(z) for z in (v,target,demand,self.throttle,self.actual_throttle))
                or v<0.25 or target<=0 or demand<=0):
            return demand
        j=int(self.idx)%self.n
        distance=0.0
        future=target
        probe=0.45
        for _ in range(self.n):
            ds=float(self.ds[j])
            if not math.isfinite(ds) or ds<=0:
                return demand
            distance+=ds
            j=(j+1)%self.n
            if distance>=probe:
                planned=self.planned_speed(j)
                if not math.isfinite(planned) or planned<=0:
                    return 0.0
                future=min(future,planned)
                if probe>=0.90:
                    break
                probe=0.90
        if not math.isfinite(future) or future<=0:
            return demand
        if target-future<0.035:
            return demand
        # High transient gain is an empirical trial bound, not a safety model.
        potential=max(v+0.12,32.0*max(self.actual_throttle,self.throttle,demand))
        if potential<future-0.04:
            return demand
        return min(demand,max(0.0,future-0.055)/32.0)

    def v848_transition_preview(self, v, target, demand):
        # Reduction only before the falling target near the V838 WP246 cut.
        # Use the existing planner with current measured guard speed.
        if (getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False)
                or not 205<=int(self.idx)<=260 or v<0.40
                or not isinstance(getattr(self,'sync_last_stamp',None),int)
                or not all(math.isfinite(z) for z in (v,target,demand,self.throttle,self.actual_throttle))
                or target<=0 or demand<=0):
            return demand
        j=int(self.idx); distance=0.0; future=target; probe=0.60
        for _ in range(self.n):
            ds=float(self.ds[j])
            if not math.isfinite(ds) or ds<=0:
                return 0.0
            distance+=ds; j=(j+1)%self.n
            if distance>=probe:
                p=self.planned_speed(j)
                if not math.isfinite(p) or p<=0:
                    return 0.0
                future=min(future,p)
                if probe>=1.35:
                    break
                probe=1.35 if probe>=1.0 else 1.0
        if target-future<0.035 or max(v+0.10,30.0*max(self.throttle,self.actual_throttle,demand))<future-0.04:
            return demand
        cap=min(demand,max(0.0,future-0.065)/30.0)
        if cap<demand-0.0005:
            stamp=self.sync_last_stamp
            last=getattr(self,'_v848_transition_log',None)
            if last is None or stamp-last>=500000000:
                print(f"V848 TRANSITION PREVIEW | WP={self.idx} | Target={target:.4f} | Future={future:.4f} | Demand={demand:.4f} | Cap={cap:.4f}",flush=True)
                self._v848_transition_log=stamp
        return cap

    def v848_wp160_torque(self, demand):
        # Unity-only regression mitigation. Smooth absolute cap, never add torque.
        if not math.isfinite(demand):
            return 0.0
        if getattr(self,"phase","") != "DRIVE" or getattr(self,"recovering",False):
            return demand
        i=int(self.idx)
        if not 140 <= i <= 180:
            return demand
        w=max(0.0,min(1.0,(i-140)/10.0,(180-i)/14.0))
        w=w*w*(3.0-2.0*w)
        ceiling=self.max_throttle+(min(self.max_throttle,0.026)-self.max_throttle)*w
        result=min(demand,ceiling)
        stamp=getattr(self,"sync_last_stamp",None)
        last=getattr(self,"_v848_wp160_log",None)
        if result<demand and isinstance(stamp,int) and (last is None or stamp-last>=500000000):
            print(f"V848 WP160 TORQUE | WP={i} | Demand={demand:.4f} | Cap={result:.4f}",flush=True)
            self._v848_wp160_log=stamp
        return result

    def v848_wp240_torque(self, demand):
        # Unity simulator only. Early reduction before the observed WP240 overshoot.
        # No changes to hard cut, collision checks, or sensor validity.
        if not math.isfinite(demand):
            return 0.0
        if getattr(self,"phase","") != "DRIVE" or getattr(self,"recovering",False):
            return demand
        i=int(self.idx)
        if not 220 <= i <= 252:
            return demand
        w=max(0.0,min(1.0,(i-220)/12.0,(252-i)/10.0))
        w=w*w*(3.0-2.0*w)
        ceiling=self.max_throttle+(min(self.max_throttle,0.023)-self.max_throttle)*w
        result=min(demand,ceiling)
        stamp=getattr(self,"sync_last_stamp",None)
        last=getattr(self,"_v848_wp240_log",None)
        if result<demand and isinstance(stamp,int) and (last is None or stamp-last>=500000000):
            print(f"V848 WP240 TORQUE | WP={i} | Demand={demand:.4f} | Cap={result:.4f}",flush=True)
            self._v848_wp240_log=stamp
        return result

    def v848_wp352_torque(self, v, target, demand):
        # Simulator-only, reduction-only envelope before observed horizon rejection.
        # Do not allow a high section-cap pulse just before the checked target falls.
        if not all(math.isfinite(z) for z in (v,target,demand)):
            return 0.0
        if getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False):
            return demand
        i=int(self.idx)
        if not 310<=i<=390:
            return demand
        w=max(0.0,min(1.0,(i-310)/15.0,(390-i)/20.0))
        w=w*w*(3.0-2.0*w)
        ceiling=min(0.028,max(0.0,target-0.14)/34.0)
        cap=self.max_throttle+(ceiling-self.max_throttle)*w
        result=min(demand,cap)
        stamp=getattr(self,'sync_last_stamp',None)
        last=getattr(self,'_v848_wp352_log',None)
        if result<demand and isinstance(stamp,int) and (last is None or stamp-last>=500000000):
            print(f"V848 WP352 TORQUE | WP={i} | Demand={demand:.4f} | Cap={result:.4f}",flush=True)
            self._v848_wp352_log=stamp
        return result

    def v848_dynamic_guard_torque(self,v,target,demand):
        # Unity simulator tuning only. Never change the checked speed or horizon.
        # A recent constrained target remains relevant while torque is in flight.
        # A new restriction acts immediately; relaxation requires fresh packets.
        if getattr(self,'phase','')!='DRIVE' or getattr(self,'recovering',False):
            self._v848_guard_state=None
            return demand
        if not all(math.isfinite(z) for z in (v,target,demand,self.profile_target,
                self.actual_throttle,self.throttle,self.max_throttle)) or min(v,target,demand)<0:
            self._v848_guard_state=None
            return 0.0
        stamp=getattr(self,'sync_last_stamp',None)
        if not isinstance(stamp,int):
            self._v848_guard_state=None
            return 0.0
        # Keep the carefully validated stationary launch behavior unchanged.
        if int(self.idx)<40:
            self._v848_guard_state=None
            return demand
        state=getattr(self,'_v848_guard_state',None)
        constrained=self.profile_target-target>=0.045
        if state is not None and stamp<state[0]:
            self._v848_guard_state=None
            return 0.0
        if state is not None and stamp-state[0]>350000000:
            state=None
        if constrained:
            reference=min(target,1.18)
            if state is not None:
                dt=(stamp-state[0])/1e9
                reference=min(reference,state[1]+0.35*dt)
            last_restricted=stamp
        elif state is not None and stamp-state[2]<=650000000:
            dt=(stamp-state[0])/1e9
            reference=min(target,1.18,state[1]+0.35*dt)
            last_restricted=state[2]
        else:
            self._v848_guard_state=None
            return demand
        self._v848_guard_state=(stamp,reference,last_restricted)
        # Observed V846 peak sample gain 1.1574/.032=36.17, not a plant bound.
        # Use 38 and .12 m/s reserve as a provisional empirical torque envelope.
        cap=min(self.max_throttle,max(0.0,reference-0.12)/38.0)
        result=min(demand,cap)
        last=getattr(self,'_v848_dynamic_log',None)
        if result<demand-0.0005 and (last is None or stamp-last>=500000000):
            print(f"V848 DYNAMIC GUARD TORQUE | WP={self.idx} | V={v:.4f} | Target={target:.4f} | Ref={reference:.4f} | Demand={demand:.4f} | Cap={result:.4f}",flush=True)
            self._v848_dynamic_log=stamp
        return result

    def update_longitudinal(self, v, target, now):

        soft_cutoff = max(0.04, target-0.04)
        soft_band = (all(math.isfinite(z) for z in (v,target))
                     and v>=soft_cutoff and self.v848_soft_band(v,target))
        cutoff = target if soft_band else soft_cutoff

        # Safety braking has absolute priority.

        if (not all(math.isfinite(z) for z in
                    (v, target, self.actual_throttle, self.throttle))
                or getattr(self, "phase", "DRY_RUN") != "DRIVE"
                or target <= 0.0 or v >= cutoff):

            if self.throttle > 0.0:
                if (getattr(self, "phase", "DRY_RUN") == "DRIVE"
                        and math.isfinite(v) and math.isfinite(target)
                        and target > 0.0 and v >= cutoff):
                    print(
                        f"V848 SPEED CUT | WP={self.idx} | "
                        f"Guard={v:.4f} | Target={target:.4f} | "
                        f"Cutoff={cutoff:.4f} | "
                        f"Previous={self.throttle:.4f} | "
                        f"Applied={self.actual_throttle:.4f}", flush=True
                    )
                self.last_speed_update = now

            self.throttle = 0.0
            self._v848_trend = None
            self._v848_corner_trend = None
            self._v848_hold_state = None
            self._v848_cut_trend = None
            self._v848_guard_state = None
            self._v848_ramp_evidence = None
            return

        self.v848_observe_ramp(v,target)

        # Feedforward + proportional speed control.

        demand = max(0.0, min(
            self.max_throttle,
            self.ff_speed*target
            + self.kp_speed*(target-v)
        ))

        # Reduce throttle immediately.

        demand = min(
            demand,
            min(
                self.governor_cap(v,target),
                self.v848_section_torque_cap(v,target)
            )
        )

        if getattr(self,"phase","")=="DRIVE":

            demand = min(
                demand,
                self.steering_throttle_cap()
            )

        demand = self.v848_continuous_demand(v,target,demand)
        demand = self.v848_anticipate_cut(v,target,demand)
        demand = self.v848_forward_torque_cap(v,target,demand)
        demand = self.v848_transition_preview(v,target,demand)
        demand = self.v848_guard_transition(v,target,demand)
        demand = self.v848_tracking_torque_cap(v,target,demand)
        demand = self.v848_wp160_torque(demand)
        demand = self.v848_wp240_torque(demand)
        demand = self.v848_wp352_torque(v,target,demand)
        demand = self.v848_dynamic_guard_torque(v,target,demand)
        if soft_band:
            stamp=self.sync_last_stamp
            if getattr(self,'_v848_soft_stamp',None)==stamp:
                # Reuse this packet's reduction. Respect any tighter upstream
                # cap and newer actuator feedback; never increase the command.
                demand=min(demand,self.throttle,self.actual_throttle,self._v848_soft_cap)
            else:
                demand=self.v848_soft_band_cap(target,demand)
                self._v848_soft_stamp=stamp
                self._v848_soft_cap=demand
                print(f"V848 SOFT SPEED BAND | WP={self.idx} | V={v:.4f} | Target={target:.4f} | Cap={demand:.4f}",flush=True)
            self.throttle=min(self.throttle,demand)
            self.last_speed_update=now
            return

        if demand < self.throttle:

            self.throttle = demand
            self.last_speed_update = now

        # Increase throttle gradually, using actuator feedback.

        elif (now-self.last_speed_update >= self.acceleration_interval(v,target)
                and self.actual_throttle <= self.throttle+0.001
                and (not self._v848_hold_active or self._v848_allow_rise)):

            step = 0.004
            if self._v848_hold_active and not (v<0.15 and self.throttle<0.008):
                step = 0.002
                if 20<=int(self.idx)<=60 and v<0.30 and target-v>=0.22:
                    step = 0.003
                if (self._v848_speed_gain>=1.0 and target>=1.05
                        and self.high_speed_section):
                    step = 0.003
            if self.v848_fast_rise(v,target):
                step = max(step,0.003)
                self._v848_fast_rise_stamp = self.sync_last_stamp
                last = getattr(self,'_v848_fast_rise_log',None)
                if last is None or self.sync_last_stamp-last>=500000000:
                    print(f"V848 FAST RAMP | WP={self.idx} | V={v:.4f} | Target={target:.4f} | Step={step:.4f}",flush=True)
                    self._v848_fast_rise_log=self.sync_last_stamp
            if self.v848_ramp_ready(v,target):
                step=max(step,0.004)
                self._v848_extra_ramp_stamp=self.sync_last_stamp
                last=getattr(self,'_v848_ramp_log',None)
                if last is None or self.sync_last_stamp-last>=500000000:
                    print(f"V848 RESPONSIVE RAMP | WP={self.idx} | V={v:.4f} | Target={target:.4f} | Step={step:.4f}",flush=True)
                    self._v848_ramp_log=self.sync_last_stamp
            extra = self.v848_extra_ramp(v,target)
            if extra>step:
                step=extra
                last=getattr(self,'_v848_performance_log',None)
                if last is None or self.sync_last_stamp-last>=500000000:
                    print(f"V848 PERFORMANCE RAMP | WP={self.idx} | V={v:.4f} | Target={target:.4f} | Step={step:.4f}",flush=True)
                    self._v848_performance_log=self.sync_last_stamp
            # Even if a later callback sees the same packet, no additional
            # performance ramp may be authorized from that packet.
            self._v848_perf_rise_stamp=self.sync_last_stamp
            limit = min(
                demand,
                self.throttle+step,
                max(0.0,self.actual_throttle)+step
            )

            self.throttle = max(
                self.throttle,limit
            )

            self.last_speed_update = now

    def v848_feedback_fault(self, ve, vt):
        # Never authorize propulsion from inconsistent motion feedback.
        if not all(math.isfinite(z) for z in (ve,vt,self.velocity_error,self.guard_speed)):
            return "INVALID FEEDBACK"
        if ve < -0.03 or vt < 0.0:
            return "SPEED FEEDBACK MISMATCH"
        if self.velocity_error > 0.15 or abs(ve-vt) > 0.20:
            if (self.velocity_error <= 0.35 and abs(ve-vt) <= 0.35
                    and self.guard_speed < 1.25):
                return "RECOVERABLE SPEED FEEDBACK MISMATCH"
            return "SPEED FEEDBACK MISMATCH"
        return None

    def control(self):

        now = time.monotonic()

        if any(
            side not in self.enc_speed
            or now-self.enc_time.get(side,0)
            > self.sensor_timeout
            for side in ("left","right")
        ):
            return self.stop("ENCODER NOT READY")

        if (
            self.scan is None
            or now-self.scan_time > self.sensor_timeout
            or self.actual_steering is None
            or self.actual_throttle is None
            or now-self.steer_time > self.sensor_timeout
            or now-self.throttle_time > self.sensor_timeout
        ):
            return self.stop("STALE SENSOR FEEDBACK")

        try:
            tf = self.aligned_tf
        except Exception:
            return self.stop("TF UNAVAILABLE")

        stamp = Time.from_msg(
            tf.header.stamp
        ).nanoseconds*1e-9

        ros_now = (
            self.get_clock().now().nanoseconds*1e-9
        )

        if not -0.1 <= ros_now-stamp <= self.sensor_timeout:
            return self.stop("STALE TF")

        p = tf.transform.translation
        q = tf.transform.rotation

        x, y = p.x, p.y

        yaw = math.atan2(
            2*(q.w*q.z+q.x*q.y),
            1-2*(q.y*q.y+q.z*q.z)
        )

        v_encoder = 0.5*(
            self.enc_speed["left"]
            + self.enc_speed["right"]
        )

        if not all(math.isfinite(v) for v in [
            x,y,yaw,v_encoder,self.tf_speed,
            self.actual_steering,self.actual_throttle
        ]):
            return self.stop("INVALID FEEDBACK")

        feedback_fault = self.v848_feedback_fault(v_encoder,self.tf_speed)
        if feedback_fault is not None:
            print(f"V848 MOTION FAULT | WP={self.idx} | Encoder={v_encoder:.4f} | TF={self.tf_speed:.4f} | Error={self.velocity_error:.4f} | Guard={self.guard_speed:.4f} | Applied={self.actual_throttle:.4f} | Reason={feedback_fault}",flush=True)
            return self.stop(feedback_fault)

        v = self.guard_speed


        # Adaptive Pure Pursuit V3

        idx = self.nearest_index(x,y)
        self.idx = idx

        # Find the closest projection on nearby path segments

        ids = (idx+np.arange(-2,3))%self.n

        a = self.xy[ids]
        b = self.xy[(ids+1)%self.n]

        segments = b-a

        t = np.clip(
            np.sum(
                (np.array([x,y])-a)*segments,
                axis=1
            ) / np.maximum(
                np.sum(segments*segments,axis=1),
                1e-12
            ),
            0.0,1.0
        )

        projections = a+t[:,None]*segments

        nearest = int(np.argmin(
            np.linalg.norm(
                projections-[x,y],
                axis=1
            )
        ))

        segment_idx = int(ids[nearest])
        fraction = float(t[nearest])

        projection = projections[nearest]

        path_yaw = wrap(
            self.yaw[segment_idx]
            +fraction*wrap(
                self.yaw[(segment_idx+1)%self.n]
                -self.yaw[segment_idx]
            )
        )

        dx,dy = np.array([x,y])-projection

        cte = (
            -math.sin(path_yaw)*dx
            +math.cos(path_yaw)*dy
        )

        heading_error = wrap(path_yaw-yaw)

        self.path_cte = float(cte)
        self.path_heading_error = heading_error

        if (
            abs(cte)>0.08
            or abs(heading_error)>math.radians(15)
        ):
            return self.stop("PATH TRACKING ERROR")

        # Adaptive lookahead

        lookahead = float(np.clip(
            0.40+0.60*v,
            0.40,0.50
        ))

        remaining = lookahead
        j = segment_idx
        f = fraction

        # Interpolate the target point by arc length

        for _ in range(self.n):

            available = (1.0-f)*self.ds[j]

            if remaining<=available:

                alpha = f+remaining/self.ds[j]

                target = (
                    self.xy[j]
                    +alpha*(
                        self.xy[(j+1)%self.n]
                        -self.xy[j]
                    )
                )

                break

            remaining -= available
            j = (j+1)%self.n
            f = 0.0

        else:
            return self.stop("INVALID LOOKAHEAD")

        # Target in rear axle coordinate system

        dx,dy = target-[x,y]

        lx = (
            math.cos(yaw)*dx
            +math.sin(yaw)*dy
        )

        ly = (
            -math.sin(yaw)*dx
            +math.cos(yaw)*dy
        )

        if lx<=0.0:
            return self.stop("TARGET BEHIND VEHICLE")

        # Ackermann Pure Pursuit steering

        target_steering = math.atan2(
            2.0*self.wheelbase*ly,
            lx*lx+ly*ly
        )

        target_steering = np.clip(
            target_steering,
            -self.test_steering,
            self.test_steering
        )

        # Steering rate limiter

        max_step = self.steering_rate*0.10

        candidate_steer = self.steer+np.clip(
            target_steering-self.steer,
            -max_step,max_step
        )


        try:
            candidate_steer = (
                self.synchronized_steering(
                    candidate_steer
                )
            )

        except RuntimeError as e:

            print(
                f"STEERING FAULT | "
                f"WP={self.idx} | "
                f"Actual={math.degrees(self.actual_steering):+.3f} deg | "
                f"Sent={math.degrees(self.held_steer):+.3f} deg",
                flush=True
            )

            return self.stop(str(e))


        # LiDAR verification

        scan = self.scan

        scan_stamp = (
            scan.header.stamp.sec
            +scan.header.stamp.nanosec*1e-9
        )

        if not -0.1 <= ros_now-scan_stamp <= self.sensor_timeout:
            return self.stop("STALE SCAN TIMESTAMP")

        r = np.asarray(scan.ranges)

        angles = (
            scan.angle_min
            +np.arange(len(r))*scan.angle_increment
        )

        valid = (
            np.isfinite(r)
            &(r >= scan.range_min)
            &(r <= scan.range_max)
        )

        known = valid | np.isposinf(r)

        zone = np.abs(angles) <= math.radians(110)

        if zone.sum() < 10 or known[zone].mean() < 0.90:
            return self.stop("INVALID LIDAR")

        # LiDAR frame -> rear axle frame

        points = np.column_stack([
            0.2733+r[valid]*np.cos(angles[valid]),
            r[valid]*np.sin(angles[valid])
        ])

        target = self.planned_speed(idx)
        self.profile_target = target
        v_target = self.choose_safe_speed(x,y,yaw,candidate_steer,points,v,target)
        if v_target is None:
            return self.stop("PREDICTED COLLISION AT STOPPING HORIZON")
        self.speed_target = v_target
        self.steer = float(candidate_steer)

        # Zero throttle actively brakes. Cut early and rate-limit reapplication.
        # Never allow the parent's old fixed 0.25 m/s cutoff to defeat this controller.
        self.update_longitudinal(v, v_target, now)

        self.publish()

        if now-self.last_log >= 0.5:

            self.last_log = now

            self.get_logger().info(
                f"Status=CLEAR | WP={idx} | "
                f"CTE={cte:+.3f} m | "
                f"Heading={math.degrees(heading_error):+.2f} deg | "
                f"Lookahead={lookahead:.2f} m | "
                f"Steer={math.degrees(self.steer):+.2f} deg | "
                f"Encoder={v_encoder:.3f} m/s | "
                f"TF={self.tf_speed:.3f} m/s | "
                f"Target={v_target:.3f} m/s | Horizon={self.horizon:.2f} m | "
                f"Throttle={self.throttle:.4f}"
            )


