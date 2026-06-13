#!/usr/bin/python3
import rospy
import math
from collections import deque
from std_srvs.srv import Empty, EmptyResponse
from std_msgs.msg import Bool
from std_msgs.msg import Float64
from ackermann_msgs.msg import AckermannDriveStamped

# Flag for emergency brake mode
emergency_brake_active = False
vehicle_scale = 1.0
command_lag_enabled = True
speed_time_constant = 0.10
steering_time_constant = 0.15
speed_command_delay = 0.0
steering_command_delay = 0.0
steering_rate_limit = 0.0
steering_deadband = 0.0
filtered_speed = 0.0
filtered_steering_angle = 0.0
rate_limited_steering_angle = 0.0
last_command_time = None
speed_command_history = deque()
steering_command_history = deque()


def set_brake_state(active, reason):
    global emergency_brake_active

    if emergency_brake_active == active:
        return

    emergency_brake_active = active
    if active:
        rospy.logwarn("Emergency brake activated by %s", reason)
    else:
        rospy.logwarn("Emergency brake released by %s", reason)


def collision_stop_callback(msg):
    set_brake_state(bool(msg.data), "collision monitor")


def first_order_filter(current_value, target_value, dt, time_constant):
    if not command_lag_enabled or time_constant <= 0.0 or dt <= 0.0:
        return target_value

    alpha = 1.0 - math.exp(-dt / time_constant)
    return current_value + alpha * (target_value - current_value)


def delayed_command(history, now, target_value, delay):
    if not command_lag_enabled or delay <= 0.0:
        history.clear()
        return target_value

    now_sec = now.to_sec()
    history.append((now_sec, target_value))
    cutoff = now_sec - delay

    while len(history) > 1 and history[1][0] <= cutoff:
        history.popleft()

    return history[0][1]


def apply_rate_limit(current_value, target_value, dt, rate_limit):
    if not command_lag_enabled or rate_limit <= 0.0 or dt <= 0.0:
        return target_value

    max_delta = rate_limit * dt
    delta = max(-max_delta, min(target_value - current_value, max_delta))
    return current_value + delta


def apply_deadband(value, deadband):
    if not command_lag_enabled or deadband <= 0.0:
        return value
    if abs(value) < deadband:
        return 0.0
    return value


def set_throttle_steer(data):
    global emergency_brake_active, vehicle_scale
    global filtered_speed, filtered_steering_angle, rate_limited_steering_angle, last_command_time

    pub_vel_left_rear_wheel = rospy.Publisher('left_rear_wheel_velocity_controller/command', Float64, queue_size=1)
    pub_vel_right_rear_wheel = rospy.Publisher('right_rear_wheel_velocity_controller/command', Float64, queue_size=1)
    pub_vel_left_front_wheel = rospy.Publisher('left_front_wheel_velocity_controller/command', Float64, queue_size=1)
    pub_vel_right_front_wheel = rospy.Publisher('right_front_wheel_velocity_controller/command', Float64, queue_size=1)

    pub_pos_left_steering_hinge = rospy.Publisher('left_steering_hinge_position_controller/command', Float64, queue_size=1)
    pub_pos_right_steering_hinge = rospy.Publisher('right_steering_hinge_position_controller/command', Float64, queue_size=1)
    
    if not emergency_brake_active:
        now = rospy.Time.now()
        if last_command_time is None:
            dt = 0.0
        else:
            dt = max((now - last_command_time).to_sec(), 0.0)
        last_command_time = now

        delayed_speed = delayed_command(
            speed_command_history,
            now,
            data.drive.speed,
            speed_command_delay,
        )
        delayed_steering_angle = delayed_command(
            steering_command_history,
            now,
            data.drive.steering_angle,
            steering_command_delay,
        )

        filtered_speed = first_order_filter(
            filtered_speed,
            delayed_speed,
            dt,
            speed_time_constant,
        )
        filtered_steering_angle = first_order_filter(
            filtered_steering_angle,
            delayed_steering_angle,
            dt,
            steering_time_constant,
        )
        rate_limited_steering_angle = apply_rate_limit(
            rate_limited_steering_angle,
            filtered_steering_angle,
            dt,
            steering_rate_limit,
        )
        rate_limited_steering_angle = apply_deadband(
            rate_limited_steering_angle,
            steering_deadband,
        )

        # calculate the throttle (ackermann speed) from joint angular velocity
        wheel_radius = 0.032 * vehicle_scale
        throttle = filtered_speed / wheel_radius
        steering_angle = rate_limited_steering_angle

        # calculate the right and left steering angle. 
        wheelbase = 0.265 * vehicle_scale
        track_width = 0.13 * vehicle_scale
        wheel_width = 0.18 * vehicle_scale
        hinge_length = 0.025 * vehicle_scale
        tan_steer = math.tan(steering_angle)
        left_steer = math.atan2(wheelbase*tan_steer, wheelbase-track_width*tan_steer/2)
        right_steer = math.atan2(wheelbase*tan_steer, wheelbase+track_width*tan_steer/2)
        
        v_lr = v_rr = v_lf = v_rf =  throttle

        # # calculate the linear velocity for each wheel
        # # seems no obvious difference
        
        # angular_velocity = throttle*tan_steer/wheelbase
        # if abs(steering_angle) > 0.0001:    
        #     # rear using wheel width
        #     v_lr = throttle - angular_velocity*wheel_width/2
        #     v_rr = throttle + angular_velocity*wheel_width/2
        #     # front
        #     v_lf = (wheelbase/math.sin(left_steer) - hinge_length) * angular_velocity
        #     v_rf = (wheelbase/math.sin(right_steer) + hinge_length) * angular_velocity
        # else:
        #     v_lr = v_rr = v_lf = v_rf =  throttle
        
        # print(throttle, v_lf,v_lr,v_rf,v_rr)

    # Check if emergency brake is active
    else:
        # Set all wheel velocities and steering angles to zero for emergency brake
        filtered_speed = 0.0
        filtered_steering_angle = 0.0
        rate_limited_steering_angle = 0.0
        last_command_time = None
        speed_command_history.clear()
        steering_command_history.clear()
        v_lr = v_rr = v_lf = v_rf = 0.0
        left_steer = right_steer = 0.0

    # Publish calculated or emergency brake values
    pub_vel_left_rear_wheel.publish(v_lr)
    pub_vel_right_rear_wheel.publish(v_rr)
    pub_vel_left_front_wheel.publish(v_lf)
    pub_vel_right_front_wheel.publish(v_rf)
    pub_pos_left_steering_hinge.publish(left_steer)
    pub_pos_right_steering_hinge.publish(right_steer)

def emergency_brake(req):
    if emergency_brake_active:
        set_brake_state(False, "emergency_brake service")
        return EmptyResponse()
    else:
        set_brake_state(True, "emergency_brake service")
        rospy.loginfo("The default command is : rosservice call /tianracer/emergency_brake")
        return EmptyResponse()
    
def servo_commands():
    global vehicle_scale, command_lag_enabled, speed_time_constant, steering_time_constant
    global speed_command_delay, steering_command_delay, steering_rate_limit, steering_deadband

    rospy.init_node('servo_commands', anonymous=True)
    vehicle_scale = rospy.get_param("~vehicle_scale", 1.0)
    command_lag_enabled = rospy.get_param("~command_lag/enabled", True)
    speed_time_constant = rospy.get_param("~command_lag/speed_time_constant", 0.10)
    steering_time_constant = rospy.get_param("~command_lag/steering_time_constant", 0.15)
    speed_command_delay = rospy.get_param("~command_lag/speed_command_delay", 0.0)
    steering_command_delay = rospy.get_param("~command_lag/steering_command_delay", 0.0)
    steering_rate_limit = rospy.get_param("~command_lag/steering_rate_limit", 0.0)
    steering_deadband = rospy.get_param("~command_lag/steering_deadband", 0.0)
    rospy.loginfo("Servo geometry scale: %.3f", vehicle_scale)
    rospy.loginfo(
        (
            "Servo command lag: enabled=%s speed_tau=%.3f steering_tau=%.3f "
            "speed_delay=%.3f steering_delay=%.3f steering_rate_limit=%.3f "
            "steering_deadband=%.3f"
        ),
        command_lag_enabled,
        speed_time_constant,
        steering_time_constant,
        speed_command_delay,
        steering_command_delay,
        steering_rate_limit,
        steering_deadband,
    )
    rospy.Subscriber("ackermann_cmd_stamped", AckermannDriveStamped, set_throttle_steer)
    rospy.Subscriber("collision_stop", Bool, collision_stop_callback, queue_size=1)

    # Advertise emergency brake service
    rospy.Service('emergency_brake', Empty, emergency_brake)

    # spin() simply keeps python from exiting until this node is stopped
    rospy.spin()

if __name__ == '__main__':
    try:
        servo_commands()
    except rospy.ROSInterruptException:
        pass
