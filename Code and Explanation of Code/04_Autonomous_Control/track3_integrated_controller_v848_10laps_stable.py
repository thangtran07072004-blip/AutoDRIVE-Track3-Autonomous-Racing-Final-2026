#!/usr/bin/env python3
import sys, os, time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Float32MultiArray
from track3_acquisition_stage1_v848 import UnifiedAcquisition
from track3_full_lap_v848_10laps_stable import ContinuousV2

class RecordedAcquisition(UnifiedAcquisition):
    def __init__(self):
        super().__init__()
        self.command_copy=self.create_publisher(Float32MultiArray,'/track3/endurance/command_copy',10)
    def send(self,steering,throttle):
        super().send(steering,throttle)
        if hasattr(self,'command_copy'):
            import math
            self.command_copy.publish(Float32MultiArray(data=[float(steering/math.radians(30)),float(throttle)]))

def main():
    if len(sys.argv)!=1 or not os.environ.get('TRACK3_ENDURANCE_RUN'):
        raise RuntimeError('Use run_track3_v848_10laps_stable.py')
    rclpy.init()
    executor=SingleThreadedExecutor()
    acq=lap=None
    try:
        lap=ContinuousV2(warmup=True)
        acq=RecordedAcquisition()
        executor.add_node(lap)
        # Do not spin acquisition until the recorder has discovered both copy topics.
        deadline=time.monotonic()+12
        while rclpy.ok() and time.monotonic()<deadline:
            if lap.endurance_events.get_subscription_count()>=1 and acq.command_copy.get_subscription_count()>=1 and lap.endurance_commands.get_subscription_count()>=1:
                break
            executor.spin_once(timeout_sec=0.05)
        else:
            raise RuntimeError('ROSBAG EVENT/COMMAND COPY SUBSCRIPTION NOT READY')
        # Recorder discovery happens before the acquisition WAIT clock begins.
        acq.created=acq.phase_start=time.monotonic()
        executor.add_node(acq)
        print('INITIAL ACQUISITION STAGE 1',flush=True)
        lap.endurance_event('ACQUISITION_START')
        deadline=time.monotonic()+360
        while rclpy.ok() and acq.phase not in ('DONE','ABORT') and time.monotonic()<deadline:
            executor.spin_once(timeout_sec=0.05)
        if not rclpy.ok() or acq.phase!='DONE' or not hasattr(acq,'validated_join'):
            raise RuntimeError('ACQUISITION FAILED OR TIMEOUT')
        executor.remove_node(acq)
        lap.activate_handover(acq)
        deadline=time.monotonic()+1900
        while rclpy.ok() and lap.phase!='DONE' and time.monotonic()<deadline:
            executor.spin_once(timeout_sec=0.05)
        if not lap.result_pass or len(lap.endurance_times)!=10:
            raise RuntimeError('ENDURANCE FAILED OR TIMEOUT')
        print('10 LAPS COMPLETED: PASS',flush=True)
        print(f'CONTINUITY | SensorPauses={lap.sync_pause_count} | PathRecoveries={lap.recovery_count}',flush=True)
        print(f'FASTEST LAP: {min(lap.endurance_times):.2f} s | TOTAL: {sum(lap.endurance_times):.2f} s',flush=True)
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
                lap.endurance_csv.close()
                lap.destroy_node()
            if acq is not None: acq.destroy_node()
            if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__':
    try: main()
    except KeyboardInterrupt:
        print('ENDURANCE CANCELLED',flush=True); sys.exit(130)
    except Exception as exc:
        print('ENDURANCE FAILED:',exc,flush=True); sys.exit(1)
