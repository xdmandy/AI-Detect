from pymavlink import mavutil
import time
import serial

vehicle = mavutil.mavlink_connection('tcp:127.0.0.1:5762') # Connecting through SITL
# vehicle = mavutil.mavlink_connection('/dev/ttyACM0')  # Connecting through USB

def condition_yaw(heading, relative=True, rotation=1):
    is_relative = 1 if relative else 0
    vehicle.mav.command_long_send(
        vehicle.target_system,
        vehicle.target_component,
        mavutil.mavlink.MAV_CMD_CONDITION_YAW,
        0,
        heading,
        0,
        rotation,
        is_relative,
        0, 0, 0
    )

def AltControl(vehicle, direction):
    Vertical_distance = 0.5

    print("Matching Altitude")
    vehicle.mav.set_position_target_local_ned_send(
        0,
        vehicle.target_system,
        vehicle.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        0b0000111111110000,
        0,
        0,
        (direction* Vertical_distance),
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
    )

def follow(vehicle):
    forward_distance = 2
    print("Approaching Target")
    vehicle.mav.set_position_target_local_ned_send(
        0,
        vehicle.target_system,
        vehicle.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        0b0000111111110000,
        forward_distance,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
    )

def attack(vehicle, Fd, Dd):
    # print("Approaching Target")
    vehicle.mav.set_position_target_local_ned_send(
        0,
        vehicle.target_system,
        vehicle.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        0b0000111111110000,
        Fd,
        0,
        -Dd,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
    )

def read_rc_channel_8():
    global TrackingEnabled
    TrackingEnabled = False
    while not TrackingEnabled:
        try:
            vehicle.mav.request_data_stream_send(vehicle.target_system, vehicle.target_component, mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, 1, 1)
            message = vehicle.recv_match(type='RC_CHANNELS', blocking=True, timeout=1)
            if message:
                rc_channel_8 = message.chan8_raw
                if 1800 <= rc_channel_8 <= 2000:
                    print("RC channel 8 is high, tracking enabled.")
                    TrackingEnabled = True
                    break
                elif 1000 <= rc_channel_8 <= 1200:
                    print("RC channel 8 is low, tracking disabled.")
                    TrackingEnabled = False
                time.sleep(0.1)
        except Exception as e:
            print(f"Error: {e}")

def read_rc_channel_10():
    global AttackEnabled
    AttackEnabled = False
    while not AttackEnabled:
        try:
            vehicle.mav.request_data_stream_send(vehicle.target_system, vehicle.target_component, mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, 1, 1)
            message = vehicle.recv_match(type='RC_CHANNELS', blocking=True, timeout=1)
            if message:
                rc_channel_10 = message.chan8_raw
                if 1800 <= rc_channel_10 <= 2000:
                    print("RC channel 10 is high, attack enabled.")
                    AttackEnabled = True
                    break
                elif 1000 <= rc_channel_10 <= 1200:
                    print("RC channel 10 is low, attack disabled.")
                    AttackEnabled = False
                # time.sleep(0.1)
        except Exception as e:
            print(f"Error: {e}")
    return AttackEnabled