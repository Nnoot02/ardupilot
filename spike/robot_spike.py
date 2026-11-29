#!/usr/bin/env python3
'''
example vehicles using pyBullet
'''

import argparse
import json
import math
import os
import random
import socket
import struct
import sys
import time

import pybullet as p
import pybullet_data

from pymavlink.quaternion import Quaternion
from pymavlink.rotmat import Vector3
from plant_model import PlantModel

# --- Argument parsing ---
parser = argparse.ArgumentParser(description="pybullet robot (no pyrobolearn)")
parser.add_argument("--vehicle", required=True, choices=['racecar', 'iris'], default='iris', help="vehicle type")
parser.add_argument("--fps", type=float, default=1200.0, help="physics frame rate")
parser.add_argument("--stadium", default=False, action='store_true', help="use stadium for world")
parser.add_argument("--nogui", default=False, action='store_true', help="disable GUI")
parser.add_argument("--seed", type=int, default=0, help="disturbance/noise seed")
parser.add_argument("--wind-n", type=float, default=0.0, help="constant lateral wind force, N")
parser.add_argument("--wind-dir-deg", type=float, default=0.0, help="wind force direction, degrees")
parser.add_argument("--payload-kg", type=float, default=0.0, help="extra payload mass, kg")
parser.add_argument("--imu-noise", type=float, default=0.0, help="gyro noise sigma, rad/s")
parser.add_argument("--mass-kg", type=float, default=0.0, help="override total mass, kg")
parser.add_argument("--ixx", type=float, default=0.0, help="override Ixx, kg m^2")
parser.add_argument("--iyy", type=float, default=0.0, help="override Iyy, kg m^2")
parser.add_argument("--izz", type=float, default=0.0, help="override Izz, kg m^2")
parser.add_argument("--truth-port", type=int, default=9010, help="UDP port for ground-truth JSON (0 disables)")
parser.add_argument("--truth-hz", type=float, default=100.0, help="ground-truth stream rate")
parser.add_argument("--plant", choices=["linear", "f450"], default="linear",
                    help="thrust/drag plant: legacy linear or F450 propulsion model")
parser.add_argument("--wind-mps", type=float, default=0.0,
                    help="wind speed for the F450 plant model, m/s")
args = parser.parse_args()

# --- Constants ---
RATE_HZ = args.fps
TIME_STEP = 1.0 / RATE_HZ
GRAVITY_MSS = 9.80665

# --- PyBullet initialization ---
physicsClient = p.connect(p.DIRECT if args.nogui else p.GUI)
p.setTimeStep(TIME_STEP)
p.setGravity(0, 0, -GRAVITY_MSS)
p.setRealTimeSimulation(0)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# --- Load environment ---
if args.stadium:
    p.loadSDF("stadium.sdf")
else:
    p.loadURDF("plane.urdf")

script_dir = os.path.dirname(os.path.abspath(__file__))

# --- State ---
time_now = 0.0
last_velocity = None
vehicle = None
robot_id = None


def constrain(v, min_v, max_v):
    '''constrain a value to a range'''
    return max(min_v, min(v, max_v))


class Iris(object):
    '''Iris quadcopter'''
    def __init__(self, seed=0, wind_n=0.0, wind_dir_deg=0.0, payload_kg=0.0, imu_noise=0.0,
                 mass_kg=0.0, ixx=0.0, iyy=0.0, izz=0.0, plant_name="linear", wind_mps=0.0):
        global robot_id
        random.seed(seed)
        self.seed = seed
        self.wind_n = wind_n
        self.wind_dir_deg = wind_dir_deg
        self.payload_kg = payload_kg
        self.imu_noise = imu_noise
        self.wind_mps = wind_mps
        self.plant = PlantModel() if plant_name == "f450" else None
        self.plant_name = plant_name
        iris_path = os.path.join(script_dir, "models/iris/iris.urdf")
        robot_id = p.loadURDF(iris_path, [0, 0, 0.2])
        if mass_kg > 0:
            # Root link is an empty dummy (Bullet gives it mass 1); the fixed
            # base_link_inertia child carries 1.5 kg. Move all mass to the child.
            p.changeDynamics(robot_id, -1, mass=0.001)
            p.changeDynamics(robot_id, 0, mass=mass_kg,
                             localInertiaDiagonal=[ixx, iyy, izz])
            self.mass_kg = mass_kg
            self.inertia = [ixx, iyy, izz]
            print(f"Mass override {mass_kg} kg, inertia {self.inertia}")

        self.motor_indices = [1, 2, 3, 4]
        self.motor_dir = [1, 1, -1, -1]
        self.motor_speed = 5 # visual speed
        self.thrust_scale = 0.01

        # positive for CCW, negative for CW (quad-X layout)
        self.rotor_torque_dirs = [1, 1, -1, -1]
        self.torque_coef = 0.001  # Nm per unit thrust (tunable)

        # physical layout
        L = 0.2  # arm length
        self.rotor_positions = [
            [L, -L, 0],   # motor 1, Front-Right
            [-L, L, 0],   # motor 2, Rear-Left
            [L, L, 0],   # motor 3, Front-Left
            [-L, -L, 0],   # motor 4, Rear-Right
        ]
        self.reset()
        print("Created Iris vehicle")

    def update(self, pwm):
        '''update Iris simulation'''
        num_motors = 4
        motors = pwm[:num_motors]

        if self.plant is not None:
            # Body-frame velocity for drag; PyBullet world FLU -> body FLU -> FRD.
            _, orn = p.getBasePositionAndOrientation(robot_id)
            lin_vel, _ = p.getBaseVelocity(robot_id)
            inv_orn = p.invertTransform([0, 0, 0], orn)[1]
            v_flu = p.rotateVector(inv_orn, lin_vel)
            v_frd = (v_flu[0], -v_flu[1], -v_flu[2])

            if self.wind_mps:
                w_world = [self.wind_mps * math.cos(math.radians(self.wind_dir_deg)),
                           self.wind_mps * math.sin(math.radians(self.wind_dir_deg)),
                           0.0]
                w_flu = p.rotateVector(inv_orn, w_world)
                w_frd = (w_flu[0], -w_flu[1], -w_flu[2])
            else:
                w_frd = (0.0, 0.0, 0.0)

            out = self.plant.step(motors, TIME_STEP,
                                  velocity_body=v_frd, wind_body=w_frd)

            for i, thrust in enumerate(out.thrust_n):
                p.applyExternalForce(
                    objectUniqueId=robot_id,
                    linkIndex=self.motor_indices[i],
                    forceObj=[0.0, 0.0, thrust],
                    posObj=[0.0, 0.0, 0.0],
                    flags=p.LINK_FRAME,
                )

            p.applyExternalTorque(
                objectUniqueId=robot_id,
                linkIndex=-1,
                torqueObj=[0.0, 0.0, -out.yaw_torque_nm],
                flags=p.LINK_FRAME,
            )

            dx, dy, dz = out.drag_body_n
            if dx or dy or dz:
                p.applyExternalForce(
                    objectUniqueId=robot_id,
                    linkIndex=-1,
                    forceObj=[dx, -dy, -dz],
                    posObj=[0.0, 0.0, 0.0],
                    flags=p.LINK_FRAME,
                )

            if self.payload_kg:
                base_pos, _ = p.getBasePositionAndOrientation(robot_id)
                p.applyExternalForce(robot_id, -1,
                                     [0.0, 0.0, -self.payload_kg * GRAVITY_MSS],
                                     base_pos, p.WORLD_FRAME)
        else:
            # Legacy linear plant: T = (pwm-1000)*0.01 N per motor.
            thrusts = [constrain(p - 1000, 0, 1000) * self.thrust_scale for p in motors]
            total_yaw_torque = 0.0
            for i in range(num_motors):
                force = [0, 0, thrusts[i]]
                p.applyExternalForce(
                    objectUniqueId=robot_id,
                    linkIndex=self.motor_indices[i],
                    forceObj=force,
                    posObj=[0, 0, 0],
                    flags=p.LINK_FRAME
                )
                total_yaw_torque += self.rotor_torque_dirs[i] * thrusts[i] * self.torque_coef

            p.applyExternalTorque(
                objectUniqueId=robot_id,
                linkIndex=-1,
                torqueObj=[0, 0, -total_yaw_torque],
                flags=p.LINK_FRAME
            )

            # Disturbance force: constant lateral wind plus optional payload weight.
            fx = fy = 0.0
            if self.wind_n:
                fx = self.wind_n * math.cos(math.radians(self.wind_dir_deg))
                fy = self.wind_n * math.sin(math.radians(self.wind_dir_deg))
            fz = -self.payload_kg * GRAVITY_MSS if self.payload_kg else 0.0
            if fx or fy or fz:
                base_pos, _ = p.getBasePositionAndOrientation(robot_id)
                p.applyExternalForce(robot_id, -1, [fx, fy, fz], base_pos, p.WORLD_FRAME)

        # animate motor spinning
        for i in range(num_motors):
            speed = constrain(motors[i] - 1000.0, 0, 1000) * self.motor_dir[i] * self.motor_speed
            p.setJointMotorControl2(robot_id, self.motor_indices[i], p.VELOCITY_CONTROL, targetVelocity=speed)

    def reset(self):
        '''reset time and location'''
        p.resetBasePositionAndOrientation(robot_id, [0, 0, 0.2], [0, 0, 0, 1])
        if getattr(self, "plant", None) is not None:
            self.plant.reset()


class RaceCar(object):
    '''racing car'''
    def __init__(self):
        global robot_id
        robot_id = p.loadURDF("racecar/racecar.urdf", [0, 0, 0.2])

        self.steering_joints = [4, 6]
        self.wheel_joints = [2, 3, 5, 7]
        self.steer_max = 45.0
        self.throttle_max = 200.0

        self.reset()

        print("Created RaceCar vehicle")

    def update(self, pwm):
        '''update RaceCar simulation'''
        steering = constrain((pwm[0] - 1500.0)/500.0, -1, 1) * math.radians(self.steer_max) * -1
        throttle = constrain((pwm[2] - 1500.0)/500.0, -1, 1) * self.throttle_max

        for joint in self.wheel_joints:
            p.setJointMotorControl2(robot_id, joint,
                                    p.VELOCITY_CONTROL,
                                    targetVelocity=throttle)
        for joint in self.steering_joints:
            p.setJointMotorControl2(robot_id, joint,
                                    p.POSITION_CONTROL,
                                    targetPosition=steering)

    def reset(self):
        '''reset time and location'''
        p.resetBasePositionAndOrientation(robot_id, [0, 0, 0.2], [0, 0, 0, 1])


def vector_to_AP(vec):
    return Vector3(vec[0], -vec[1], -vec[2])


def to_tuple(v3):
    return (v3.x, v3.y, v3.z)


def quaternion_to_AP(q):
    '''convert pybullet quaternion to ArduPilot quaternion'''
    return Quaternion([q[3], q[0], -q[1], -q[2]])


def physics_step(pwm_in):
    global time_now, last_velocity
    vehicle.update(pwm_in)
    p.stepSimulation()
    time_now += TIME_STEP

    pos, orn = p.getBasePositionAndOrientation(robot_id)
    lin_vel, ang_vel = p.getBaseVelocity(robot_id)

    q_ap = quaternion_to_AP(orn)
    roll, pitch, yaw = q_ap.euler
    velocity = vector_to_AP(lin_vel)
    position = vector_to_AP(pos)

    dcm = q_ap.dcm
    gyro = dcm.transposed() * vector_to_AP(ang_vel)

    if last_velocity is None:
        last_velocity = velocity

    accel = (velocity - last_velocity) * (1.0 / TIME_STEP)
    last_velocity = velocity
    accel.z -= GRAVITY_MSS
    accel = dcm.transposed() * accel

    noise = getattr(vehicle, 'imu_noise', 0.0)
    if noise:
        gyro = Vector3(gyro.x + random.gauss(0, noise),
                       gyro.y + random.gauss(0, noise),
                       gyro.z + random.gauss(0, noise))
        accel = Vector3(accel.x + random.gauss(0, noise * 5),
                        accel.y + random.gauss(0, noise * 5),
                        accel.z + random.gauss(0, noise * 5))

    return time_now, to_tuple(gyro), to_tuple(accel), to_tuple(position), (roll, pitch, yaw), to_tuple(velocity)


# --- UDP communication setup ---
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(('', 9002))
sock.settimeout(0.1)

last_SITL_frame = -1
connected = False
frame_count = 0
frame_time = time.monotonic()
sim_start_wall = None
print_frame_count = 200
last_truth_time = -1.0
truth_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if args.truth_port else None

vehicles = {
    "iris" : Iris,
    "racecar" : RaceCar
}

if args.vehicle not in vehicles:
    print(f"Unknown vehicle {args.vehicle}")
    sys.exit(1)
if args.vehicle == "iris":
    vehicle = Iris(seed=args.seed, wind_n=args.wind_n, wind_dir_deg=args.wind_dir_deg,
                   payload_kg=args.payload_kg, imu_noise=args.imu_noise,
                   mass_kg=args.mass_kg, ixx=args.ixx, iyy=args.iyy, izz=args.izz,
                   plant_name=args.plant, wind_mps=args.wind_mps)
else:
    vehicle = vehicles[args.vehicle]()

# show the joints
print("Vehicle joints:")
number_of_joints = p.getNumJoints(robot_id)
for joint_number in range(number_of_joints):
    info = p.getJointInfo(robot_id, joint_number)
    print(" %s : %s" % (info[0], info[1]))

# --- Main loop ---
while True:
    try:
        data, address = sock.recvfrom(100)
    except OSError:
        time.sleep(0.01)
        continue

    parse_format = 'HHI16H'
    if len(data) != struct.calcsize(parse_format):
        print(f"Bad packet size: {len(data)}")
        continue

    decoded = struct.unpack(parse_format, data)
    magic = 18458
    if decoded[0] != magic:
        print(f"Incorrect magic: {decoded[0]}")
        continue

    frame_rate_hz = decoded[1]
    frame_number = decoded[2]
    pwm = decoded[3:]

    if frame_rate_hz != RATE_HZ:
        RATE_HZ = frame_rate_hz
        TIME_STEP = 1.0 / RATE_HZ
        p.setTimeStep(TIME_STEP)
        print(f"Updated rate to {RATE_HZ} Hz")

    if frame_number < last_SITL_frame:
        vehicle.reset()
        time_now = 0.0
        print("Controller reset")
    elif frame_number != last_SITL_frame + 1 and connected:
        print(f"Missed {frame_number - last_SITL_frame - 1} frames")

    last_SITL_frame = frame_number

    if not connected:
        connected = True
        sim_start_wall = time.monotonic()
        print(f"Connected to {address}")

    frame_count += 1

    phys_time, gyro, accel, pos, euler, velo = physics_step(pwm)

    json_data = {
        "timestamp": phys_time,
        "imu": {
            "gyro": gyro,
            "accel_body": accel
        },
        "position": pos,
        "attitude": euler,
        "velocity": velo
    }

    sock.sendto((json.dumps(json_data, separators=(',', ':')) + "\n").encode("ascii"), address)

    if truth_sock is not None and args.truth_hz > 0:
        if last_truth_time < 0 or time_now - last_truth_time >= 1.0 / args.truth_hz:
            truth = {
                "timestamp": phys_time,
                "position": pos,
                "attitude": euler,
                "velocity": velo,
            }
            truth_sock.sendto(
                (json.dumps(truth, separators=(',', ':')) + "\n").encode("ascii"),
                ("127.0.0.1", args.truth_port),
            )
            last_truth_time = time_now

    if frame_count % print_frame_count == 0:
        now = time.monotonic()
        total_time = now - frame_time
        wall_elapsed = now - sim_start_wall if sim_start_wall else 0.0
        ratio = time_now / wall_elapsed if wall_elapsed > 0 else 0.0
        print(f"{print_frame_count/total_time:.2f} fps T={time_now:.3f} "
              f"wall={wall_elapsed:.2f} ratio={ratio:.2f}x "
              f"pwm={pwm[:4]}", flush=True)
        frame_time = now
