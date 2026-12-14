import sys
import time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from track3_acquisition_stage1_v848 import UnifiedAcquisition
from track3_full_lap_v848 import ContinuousV2


def main():
    if len(sys.argv)!=1:
        raise RuntimeError("Reset simulator to original spawn before running V848")
    rclpy.init()
    executor=SingleThreadedExecutor()
    acq=lap=None
    try:
        # Preload both maps and subscription sets before any vehicle motion.
        # WARMUP has no live command publishers and its control callback is inert.
        lap=ContinuousV2(warmup=True)
        acq=UnifiedAcquisition()
        executor.add_node(lap)
        executor.add_node(acq)
        print("INITIAL ACQUISITION STAGE 1",flush=True)
        print("V848 UNIFIED ACQUISITION: START",flush=True)
        deadline=time.monotonic()+360
        while rclpy.ok() and acq.phase not in ("DONE","ABORT") and time.monotonic()<deadline:
            executor.spin_once(timeout_sec=0.05)
        if not rclpy.ok() or acq.phase!="DONE" or not hasattr(acq,"validated_join"):
            raise RuntimeError("ACQUISITION FAILED OR TIMEOUT")
        # No further acquisition callback can run after removal. Keep its node
        # alive solely as owner of the original live publishers until final stop.
        executor.remove_node(acq)
        print("FULL LAP",flush=True)
        lap.activate_handover(acq)
        deadline=time.monotonic()+1900
        while rclpy.ok() and lap.phase!="DONE" and time.monotonic()<deadline:
            executor.spin_once(timeout_sec=0.05)
        if not lap.result_pass:
            raise RuntimeError("FULL LAP FAILED OR TIMEOUT")
        print("FULL LAP CONTROLLER FINISHED",flush=True)
        print("INTEGRATED AUTONOMOUS SYSTEM: PASS",flush=True)
        print("INITIAL ACQUISITION: PASS",flush=True)
        print("GLOBAL PATH TRACKING: PASS",flush=True)
        print("FULL LAP: PASS",flush=True)
    finally:
        try:
            if rclpy.ok() and acq is not None:
                steer=lap.held_steer if lap is not None and lap.live_steer is not None else acq.held_steer
                for _ in range(10):
                    acq.send(steer,0.0)
                    time.sleep(0.05)
        finally:
            executor.shutdown()
            if lap is not None:
                lap.sync_log.close()
                lap.destroy_node()
            if acq is not None:
                acq.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

if __name__=="__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("INTEGRATED CONTROLLER CANCELLED",flush=True)
        sys.exit(130)
    except Exception as e:
        print("INTEGRATED AUTONOMOUS SYSTEM: FAIL",flush=True)
        print("REASON:",e,flush=True)
        sys.exit(1)
