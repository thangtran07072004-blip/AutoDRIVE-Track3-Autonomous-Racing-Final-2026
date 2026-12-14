import math
import time
import numpy as np
import rclpy

from rclpy.time import Time
from track3_controller_v2 import Track3ControllerV2


class InitialAcquisition(Track3ControllerV2):

    def __init__(self):
        super().__init__()
        self.done = False

    def clearance(self, x, y, yaw, front, rear, half):

        xx, yy = np.meshgrid(
            np.arange(-rear, front+0.001, 0.01),
            np.arange(-half, half+0.001, 0.01)
        )

        c = math.cos(yaw)
        s = math.sin(yaw)

        gx = x+c*xx-s*yy
        gy = y+s*xx+c*yy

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
            return 0.0

        return float(
            self.clearance_grid[rows,cols].min()
        )

    def control(self):

        if self.done or self.scan is None:
            return

        if time.monotonic()-self.scan_time > 0.35:
            return

        try:
            tf = self.buffer.lookup_transform(
                "track3_map", "f1tenth_1", Time()
            )
        except Exception:
            return

        now = self.get_clock().now().nanoseconds/1e9

        stamp = Time.from_msg(
            tf.header.stamp
        ).nanoseconds/1e9

        if not -0.1 <= now-stamp <= 0.35:
            return

        scan = self.scan

        scan_stamp = (
            scan.header.stamp.sec
            + scan.header.stamp.nanosec/1e9
        )

        if not -0.1 <= now-scan_stamp <= 0.35:
            return

        p = tf.transform.translation
        q = tf.transform.rotation

        x, y = p.x, p.y

        yaw = math.atan2(
            2*(q.w*q.z+q.x*q.y),
            1-2*(q.y*q.y+q.z*q.z)
        )

        self.clearance_grid = self.clearance

        # The parent class uses self.clearance as an array.
        clearance_fn = InitialAcquisition.clearance

        print("\n===== START POSITION =====")

        print(f"X={x:.4f}")
        print(f"Y={y:.4f}")
        print(f"Yaw={math.degrees(yaw):.3f}")

        offset = math.hypot(
            x-2.700, y-1.658
        )

        heading_offset = abs(
            (yaw+math.pi/2+math.pi)
            % (2*math.pi)-math.pi
        )

        print(f"Spawn offset={offset:.4f} m")

        if offset > 0.02 or heading_offset > math.radians(3):
            print("WRONG START POSITION")
            self.done = True
            return

        print("\n===== INITIAL CLEARANCE =====")

        core = clearance_fn(
            self,x,y,yaw,0.40,0.15,0.15
        )

        outer = clearance_fn(
            self,x,y,yaw,0.45,0.20,0.20
        )

        print(f"Core clearance={core:.3f} m")
        print(f"Safety clearance={outer:.3f} m")

        r = np.asarray(scan.ranges)

        angles = (
            scan.angle_min
            + np.arange(len(r))*scan.angle_increment
        )

        valid = (
            np.isfinite(r)
            & (r >= scan.range_min)
            & (r < scan.range_max)
        )

        zone = np.abs(angles) <= math.radians(110)
        known = valid | np.isposinf(r) | (
            np.isfinite(r) & (r == scan.range_max)
        )

        if zone.sum() == 0 or known[zone].mean() < 0.90:
            print("INVALID LIDAR")
            self.done = True
            return

        points = np.column_stack([
            0.2733+r[valid]*np.cos(angles[valid]),
            r[valid]*np.sin(angles[valid])
        ])

        c = math.cos(yaw)
        s = math.sin(yaw)

        print("\n===== RIGHT TURN TRAJECTORIES =====")


        # ===================================
        # Two-stage acquisition optimization
        # ===================================

        global_points = np.column_stack([
            x+c*points[:,0]-s*points[:,1],
            y+s*points[:,0]+c*points[:,1]
        ])

        def advance(pose, deg, distance):

            px,py,heading = pose

            kappa = (
                math.tan(math.radians(deg))
                / self.wheelbase
            )

            h = kappa*distance

            if abs(kappa) < 1e-8:
                dx,dy = distance,0.0
            else:
                dx = math.sin(h)/kappa
                dy = (1-math.cos(h))/kappa

            ch = math.cos(heading)
            sh = math.sin(heading)

            return (
                px+ch*dx-sh*dy,
                py+sh*dx+ch*dy,
                heading+h
            )

        def check(pose):

            px,py,heading = pose

            core = clearance_fn(
                self,px,py,heading,
                0.40,0.15,0.15
            )

            outer = clearance_fn(
                self,px,py,heading,
                0.45,0.20,0.20
            )

            ch = math.cos(heading)
            sh = math.sin(heading)

            dx = global_points[:,0]-px
            dy = global_points[:,1]-py

            lx = ch*dx+sh*dy
            ly = -sh*dx+ch*dy

            core_hit = np.any(
                (lx>=-0.15)
                &(lx<=0.40)
                &(np.abs(ly)<=0.15)
            )

            outer_hit = np.any(
                (lx>=-0.20)
                &(lx<=0.45)
                &(np.abs(ly)<=0.20)
            )

            core_ok = (
                core >= 0.10-1e-8
                and not core_hit
            )

            outer_ok = (
                outer > self.res
                and not outer_hit
            )

            return core_ok,outer_ok,core

        def path_error(pose):

            px,py,heading = pose

            # Restrict matching to the initial path section

            ids = np.arange(min(40,self.n))

            distances = np.linalg.norm(
                self.xy[ids]-[px,py],
                axis=1
            )

            i = int(ids[np.argmin(distances)])

            dx,dy = (
                np.array([px,py])-self.xy[i]
            )

            cte = (
                -math.sin(self.yaw[i])*dx
                +math.cos(self.yaw[i])*dy
            )

            heading_error = (
                (self.yaw[i]-heading+math.pi)
                %(2*math.pi)-math.pi
            )

            return (
                i,
                float(distances.min()),
                float(cte),
                math.degrees(heading_error)
            )

        start = (x,y,yaw)

        candidates = []
        near_misses = []

        print("\n===== TWO-STAGE OPTIMIZATION =====")

        for length1 in np.arange(
            0.36,0.601,0.04
        ):

            safe = True
            cleared = False
            min_core = float("inf")

            # Stage 1: right turn

            for n in range(
                round(length1/0.01)+1
            ):

                pose = advance(
                    start,-12.0,n*0.01
                )

                core_ok,outer_ok,core = check(pose)

                min_core = min(min_core,core)

                if not core_ok:
                    safe = False
                    break

                if cleared and not outer_ok:
                    safe = False
                    break

                cleared = cleared or outer_ok

            if not safe or not cleared:
                continue

            pose1 = advance(
                start,-12.0,length1
            )

            # Stage 2: counter steering

            for angle2 in [4,8,12,16,20]:

                minimum = min_core

                for n in range(1,71):

                    length2 = n*0.01

                    pose2 = advance(
                        pose1,angle2,length2
                    )

                    core_ok,outer_ok,core = check(
                        pose2
                    )

                    minimum = min(minimum,core)

                    if not core_ok or not outer_ok:
                        break

                    if length2 < 0.10:
                        continue

                    idx,error,cte,head = path_error(
                        pose2
                    )

                    score = (
                        error
                        +0.005*abs(head)
                        +0.01*(length1+length2)
                    )

                    result = (
                        score,
                        float(length1),
                        angle2,
                        length2,
                        idx,error,cte,head,
                        minimum,
                        pose2
                    )

                    near_misses.append(result)

                    if (
                        error <= 0.05
                        and abs(head) <= 5.0
                    ):
                        candidates.append(result)

        print("Valid candidates:",len(candidates))

        def show(result):

            (
                score,l1,a2,l2,
                idx,error,cte,head,
                minimum,pose
            ) = result

            print("Stage 1 steering: -12.0 deg")
            print(f"Stage 1 distance: {l1:.3f} m")
            print(f"Stage 2 steering: {a2:+.1f} deg")
            print(f"Stage 2 distance: {l2:.3f} m")
            print(f"Total distance: {l1+l2:.3f} m")
            print(f"Join waypoint: {idx}")
            print(f"Waypoint error: {error:.4f} m")
            print(f"Cross-track error: {cte:+.4f} m")
            print(f"Heading error: {head:+.3f} deg")
            print(f"Minimum core clearance: {minimum:.3f} m")
            print(f"Final X: {pose[0]:.4f}")
            print(f"Final Y: {pose[1]:.4f}")
            print(
                f"Final yaw: "
                f"{math.degrees(pose[2]):.3f} deg"
            )
            print(f"Score: {score:.5f}")

        if candidates:

            candidates.sort(key=lambda r:r[0])

            print("\n===== BEST INITIAL TRAJECTORY =====")

            show(candidates[0])

            print("\nINITIAL TRAJECTORY: PASS")

        else:

            print("\nINITIAL TRAJECTORY: NO SAFE MATCH")

            if near_misses:

                near_misses.sort(key=lambda r:r[0])

                print("\n===== BEST NEAR MATCH =====")

                show(near_misses[0])

        print("\nINITIAL ACQUISITION ANALYSIS COMPLETE")

        self.done = True


rclpy.init()
node = InitialAcquisition()

try:

    deadline = time.monotonic()+15

    while not node.done and time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=0.10)

    if not node.done:
        print("DIAGNOSIS TIMEOUT")

finally:

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
