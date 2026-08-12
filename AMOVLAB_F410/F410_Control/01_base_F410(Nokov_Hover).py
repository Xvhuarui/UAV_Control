# -*- coding: utf-8 -*-
"""
Created on Fri Jul 17 17:25:42 2026
@author: XHR
"""
# =============================== 库导入 ===============================
# ---------- 常规库导入 ----------
import asyncio
import logging
import math
import sys
import time
import numpy as np
import os
from dataclasses import dataclass
from pathlib import Path
from threading import Lock
import matplotlib.pyplot as plt
# ---------- 动捕库导入 ----------
from nokov.nokovsdk import *

nokovIp = '10.1.1.198'
nokov_client = PySDKClient()
ret = nokov_client.Initialize(bytes(nokovIp, encoding="utf8"))
# ---------- MAVSDK库导入 ----------
from mavsdk import System
from mavsdk.mocap import AttitudePositionMocap, Covariance, PositionBody, Quaternion
from mavsdk.offboard import PositionNedYaw

CONNECTION_URL = "udpin://0.0.0.0:14540"
RIGID_BODY_INDEX = 0
# ---------- 个人库导入 ----------
from Utilities.utils_plot import UAVPlotter
from Utilities.utils_data import DataLoggerIdeal

logging.basicConfig(level=logging.INFO)
plotter = UAVPlotter()
logger_dir = r'E:\test\AMOVLAB_F410\Simulation_Data\GroundEffect_Nokov\Hover\RecordData'
logger = DataLoggerIdeal(output_dir=logger_dir)
# =============================== 参数设置 ===============================
# ---------- 物理与实验参数 ----------
last_mocap_time = 0.0
mocap_debug_counter = 0

R = 0.127
D = 2 * R
mass = 1.478

MOCAP_SendRate_Hz = 50.0

Control_freq = 100.0
Data_freq = 20.0

dt = 1.0 / Control_freq
ControlTime_in_ms = dt * 1000

step = 6000
start_step = 300
takeoff_step = 200
end_step = 500
land_step = step - end_step

MOCAP_REQUIRED_WARMUP_FRAMES = 30

z_func = 0.5
xhr = 1
# ---------- 数据模型与全局变量 ----------
@dataclass(frozen=True)
class MocapSample:
    timestamp_s: float
    north_m: float
    east_m: float
    down_m: float
    quat_w: float
    quat_x: float
    quat_y: float
    quat_z: float


latest_mocap_sample = None
latest_mocap_lock = Lock()
sent_mocap_frames = 0


class DroneStateCache:
    def __init__(self):
        # 实际状态 (NED)
        self.x = self.y = self.z = 0.0
        self.v_x = self.v_y = self.v_z = 0.0
        self.phi = self.theta = self.psi = 0.0
        self.v_phi = self.v_theta = self.v_psi = 0.0
        self.acc_x = self.acc_y = self.acc_z = 0.0
        self.m1 = self.m2 = self.m3 = self.m4 = 0.0
        self.vbat = 0.0
        self.bat_percent = 0.0
        self.thrust_sp = 0.0


global_drone_state = DroneStateCache()
recorded_data = []

# 用于生成阶跃响应的全局期望目标
global_initial_x = 0.0
global_initial_y = 0.0
global_initial_z = 0.0

global_initial_phi = 0.0
global_initial_theta = 0.0

global_target_z = 0.0
global_target_yaw = 0.0


# =============================== 坐标转换与动捕函数 ===============================
def nokov_to_mavsdk_callback(pFrameOfMocapData, pUserData):
    # 动捕数据接收回调：完成坐标系转换(NWU->NED)并更新全局缓存
    global latest_mocap_sample, last_mocap_time, mocap_debug_counter
    if pFrameOfMocapData is None:
        return

    # 频率节流 (限制在约 50Hz，减轻 asyncio 发送压力)
    current_time = time.time()
    if current_time - last_mocap_time < 0.02:
        return
    last_mocap_time = current_time

    frameData = pFrameOfMocapData.contents

    if frameData.nRigidBodies > RIGID_BODY_INDEX:
        body = frameData.RigidBodies[RIGID_BODY_INDEX]

        # 1. 位置转换: mm -> m, NWU (北西天) -> NED (北东地)
        # 三维换算
        nokov_x = body.x / 1000.0
        nokov_y = body.y / 1000.0
        nokov_z = body.z / 1000.0

        # 变量映射
        f410_x = nokov_x
        f410_y = - nokov_y
        f410_z = - nokov_z

        # 2. 姿态转换 (四元数同步取反 Y 和 Z)
        w, x_quat, y_quat, z_quat = body.qw, body.qx, -body.qy, -body.qz
        norm = math.sqrt(w * w + x_quat * x_quat + y_quat * y_quat + z_quat * z_quat)

        # 3. 组装 MocapSample，存入全局共享内存，供 mocap_sender 任务异步发送
        with latest_mocap_lock:
            latest_mocap_sample = MocapSample(
                timestamp_s=time.monotonic(),
                north_m=f410_x, east_m=f410_y, down_m=f410_z,
                quat_w=w / norm, quat_x=x_quat / norm, quat_y=y_quat / norm, quat_z=z_quat / norm
            )

        # 4. 调试打印 (每 50 帧打印一次，约 1 秒)
        mocap_debug_counter += 1
        if mocap_debug_counter % 50 == 0:
            print(f"[Nokov Debug] 已解析动捕帧 -> NED_X:{f410_x:.4f}m, NED_Y:{f410_y:.4f}m, NED_Z:{f410_z:.4f}m")


# =============================== MAVSDK 后台监听与核心任务 ===============================
# ---------- 原生通讯传输 ----------
async def mocap_sender(f410, stop_event):
    global sent_mocap_frames
    while not stop_event.is_set():
        with latest_mocap_lock:
            sample = latest_mocap_sample
        if sample:
            msg = AttitudePositionMocap(0,
                                        Quaternion(sample.quat_w, sample.quat_x, sample.quat_y, sample.quat_z),
                                        PositionBody(sample.north_m, sample.east_m, sample.down_m),
                                        Covariance([math.nan]))
            await f410.mocap.set_attitude_position_mocap(msg)
            sent_mocap_frames += 1
        await asyncio.sleep(1.0 / MOCAP_SendRate_Hz)


# ---------- 原生通讯监听 ----------
async def update_pos_vel(f410, stop_event):
    try:
        async for pos_vel in f410.telemetry.position_velocity_ned():
            if stop_event.is_set(): break
            global_drone_state.x = pos_vel.position.north_m
            global_drone_state.y = pos_vel.position.east_m
            global_drone_state.z = pos_vel.position.down_m
            global_drone_state.v_x = pos_vel.velocity.north_m_s
            global_drone_state.v_y = pos_vel.velocity.east_m_s
            global_drone_state.v_z = pos_vel.velocity.down_m_s
    except:
        pass


async def update_attitude(f410, stop_event):
    try:
        async for att in f410.telemetry.attitude_euler():
            if stop_event.is_set(): break
            global_drone_state.phi = att.roll_deg
            global_drone_state.theta = att.pitch_deg
            global_drone_state.psi = att.yaw_deg
    except:
        pass


async def update_angular_vel(f410, stop_event):
    try:
        async for ang_vel in f410.telemetry.attitude_angular_velocity_body():
            if stop_event.is_set(): break
            global_drone_state.v_phi = math.degrees(ang_vel.roll_rad_s)
            global_drone_state.v_theta = math.degrees(ang_vel.pitch_rad_s)
            global_drone_state.v_psi = math.degrees(ang_vel.yaw_rad_s)
    except:
        pass


async def update_battery(f410, stop_event):
    try:
        async for bat in f410.telemetry.battery():
            if stop_event.is_set(): break
            global_drone_state.vbat = bat.voltage_v
            global_drone_state.bat_percent = bat.remaining_percent
    except:
        pass


async def update_actuator_target(f410, stop_event):
    try:
        # 获取底层混控器的目标输入
        async for act_tar in f410.telemetry.actuator_control_target():
            if stop_event.is_set(): break
            # 抓取第 4 个通道（通常是总推力）的标准化值
            if len(act_tar.controls) >= 4:
                global_drone_state.thrust_sp = act_tar.controls[3]
    except:
        pass


async def update_actuator(f410, stop_event):
    try:
        async for act in f410.telemetry.actuator_output_status():
            if stop_event.is_set(): break
            if len(act.actuator) >= 4:
                global_drone_state.m1 = act.actuator[0]
                global_drone_state.m2 = act.actuator[1]
                global_drone_state.m3 = act.actuator[2]
                global_drone_state.m4 = act.actuator[3]
    except:
        pass


async def update_imu(f410, stop_event):
    try:
        async for imu in f410.telemetry.imu():
            if stop_event.is_set(): break
            global_drone_state.acc_x = imu.acceleration_frd.forward_m_s2
            global_drone_state.acc_y = imu.acceleration_frd.right_m_s2
            global_drone_state.acc_z = imu.acceleration_frd.down_m_s2
    except:
        pass


async def request_high_rates(f410):
    print(f">>> 正在请求 {int(Data_freq)}Hz 原生遥测数据流...")
    methods = [
        'set_rate_position_velocity_ned',
        'set_rate_attitude_euler',
        'set_rate_actuator_output_status',
        'set_rate_imu',
        'set_rate_actuator_control_target'
    ]
    for m in methods:
        if hasattr(f410.telemetry, m):
            try:
                await getattr(f410.telemetry, m)(Data_freq)
            except Exception:
                pass


# =============================== 数据记录器与期望生成器 ===============================
async def data_logger_100hz(stop_event):
    start_time = time.time()
    next_time = start_time

    # --- 直接应用 PX4 底层实际的串级 PID 调参数据 ---
    MPC_XY_P = 0.95
    MPC_Z_P = 1.00
    MPC_XY_VEL_P_ACC = 1.80
    MPC_XY_VEL_I_ACC = 0.400

    vel_x_integral = 0.0
    vel_y_integral = 0.0

    for i in range(step):
        if stop_event.is_set():
            break

        current_time = time.time() - start_time

        # 获取实际的 NWU 坐标状态
        x_act_pid = global_drone_state.x - global_initial_x
        y_act_pid = -global_drone_state.y - global_initial_y
        z_act_pid = -global_drone_state.z
        v_x_act_pid = global_drone_state.v_x
        v_y_act_pid = -global_drone_state.v_y
        v_z_act_pid = -global_drone_state.v_z

        # 1. 模拟位置环：生成期望速度 Target Velocity
        # 悬停时 XY 期望定点为 0
        x_tar_pid = 0.0
        y_tar_pid = 0.0
        z_tar_pid = global_target_z

        x_err_pid = x_tar_pid - x_act_pid
        y_err_pid = y_tar_pid - y_act_pid
        z_err_pid = z_tar_pid - z_act_pid

        # 误差 * 真实位置 P 并加上合理限幅 (最大水平 2m/s, 最大垂直 1m/s)
        v_x_tar_pid = np.clip(MPC_XY_P * x_err_pid, -2.0, 2.0)
        v_y_tar_pid = np.clip(MPC_XY_P * y_err_pid, -2.0, 2.0)
        v_z_tar_pid = np.clip(MPC_Z_P * z_err_pid, -1.0, 1.0)

        # 2. 模拟速度环：生成期望姿态 Target Attitude

        v_x_err_pid = v_x_tar_pid - v_x_act_pid
        v_y_err_pid = v_y_tar_pid - v_y_act_pid
        v_z_err_pid = v_z_tar_pid - v_z_act_pid

        # 计算加速度指令 (误差 * 真实速度 P)
        vel_x_integral = (vel_x_integral * 0.998) + (v_x_err_pid * dt)
        vel_y_integral = (vel_y_integral * 0.998) + (v_y_err_pid * dt)

        # 2. 计算纯积分指令
        acc_x_i_cmd = MPC_XY_VEL_I_ACC * vel_x_integral
        acc_y_i_cmd = MPC_XY_VEL_I_ACC * vel_y_integral

        # 3. 积分限幅 (Anti-windup)
        acc_x_i_cmd = np.clip(acc_x_i_cmd, -2.0, 2.0)
        acc_y_i_cmd = np.clip(acc_y_i_cmd, -2.0, 2.0)

        # 4. 最终加速度指令 = P项 + I项
        acc_x_cmd = (MPC_XY_VEL_P_ACC * v_x_err_pid) + acc_x_i_cmd
        acc_y_cmd = (MPC_XY_VEL_P_ACC * v_y_err_pid) + acc_y_i_cmd

        # 依据 NWU (北西天) 坐标系进行姿态逆解映射
        # 向正 X(北) 加速，需要低头 (负 Pitch)
        tar_pitch_rad = np.clip(acc_x_cmd / 9.81, -0.4, 0.4)

        # 向正 Y(西) 加速，需要向左压坡度。左倾在标准欧拉角中是 (负 Roll)
        tar_roll_rad = np.clip(-acc_y_cmd / 9.81, -0.4, 0.4)

        tar_pitch_deg = math.degrees(tar_pitch_rad)
        tar_roll_deg = math.degrees(tar_roll_rad)

        psi_tar_pid = global_target_yaw  # 保持起飞瞬间的航向

        if global_drone_state.m1 > 0:
            avg_pwm = (
                                  global_drone_state.m1 + global_drone_state.m2 + global_drone_state.m3 + global_drone_state.m4) / 4.0
            actual_thrust_cmd = np.clip((avg_pwm - 1000.0) / 1000.0, 0.0, 1.0)
        else:
            actual_thrust_cmd = 0.0

        # --- 数据装载入库 ---
        downsample_ratio = int(Control_freq / Data_freq)
        if i % downsample_ratio == 0:
            recorded_data.append({
                'time': current_time,

                # --- 真实数据 (NWU) ---
                'x': x_act_pid,
                'y': y_act_pid,
                'z': z_act_pid,
                'v_x': v_x_act_pid,
                'v_y': v_y_act_pid,
                'v_z': v_z_act_pid,
                'phi': global_drone_state.phi - global_initial_phi,
                'theta': -global_drone_state.theta - global_initial_theta,
                'psi': -global_drone_state.psi,
                'v_phi': global_drone_state.v_phi,
                'v_theta': -global_drone_state.v_theta,
                'v_psi': -global_drone_state.v_psi,

                'V_bat': global_drone_state.vbat,
                'bat_percent': global_drone_state.bat_percent,

                # --- 合成期望数据 (Target Reference Model) ---
                'x_tar': x_tar_pid,
                'y_tar': y_tar_pid,
                'z_tar': z_tar_pid,
                'v_x_tar': v_x_tar_pid,
                'v_y_tar': v_y_tar_pid,
                'v_z_tar': v_z_tar_pid,

                # 使用生成的 NWU 严格映射目标姿态
                'phi_tar': tar_roll_deg,
                'theta_tar': tar_pitch_deg,
                'psi_tar': psi_tar_pid,

                'T_sp': global_drone_state.thrust_sp,  # 飞控【期望】总推力
                'T_act': actual_thrust_cmd,
                'm1': global_drone_state.m1,
                'm2': global_drone_state.m2,
                'm3': global_drone_state.m3,
                'm4': global_drone_state.m4,

                'acc_x': global_drone_state.acc_x,
                'acc_y': -global_drone_state.acc_y,
                'acc_z': -global_drone_state.acc_z
            })
        next_time += dt
        sleep_time = next_time - time.time()
        if sleep_time > 0:
            await asyncio.sleep(sleep_time)
        else:
            await asyncio.sleep(0)

    print(f"✅ 记录器已完成 {step} 步数据采集，发送终止信号！")
    stop_event.set()


# =============================== 飞控状态机 ===============================
async def wait_ready_for_external_position(drone):
    print("Waiting for PX4 to align Mocap data and become Armable...")
    async for health in drone.telemetry.health():
        if health.is_local_position_ok and health.is_armable:
            print("✅ PX4 is fully ready and Armable!")
            return
        await asyncio.sleep(1.0)


async def fly_takeoff_hover_land():
    global global_initial_x, global_initial_y, global_initial_z, global_initial_phi, global_initial_theta
    global global_target_z, global_target_yaw

    nokov_client.PySetDataCallback(nokov_to_mavsdk_callback, None)

    drone = System()
    stop_event = asyncio.Event()

    print(f"Connecting MAVSDK: {CONNECTION_URL}")
    await drone.connect(system_address=CONNECTION_URL)

    tasks = [asyncio.create_task(mocap_sender(drone, stop_event)),
             asyncio.create_task(update_pos_vel(drone, stop_event)),
             asyncio.create_task(update_attitude(drone, stop_event)),
             asyncio.create_task(update_angular_vel(drone, stop_event)),
             asyncio.create_task(update_battery(drone, stop_event)),
             asyncio.create_task(update_actuator(drone, stop_event)),
             asyncio.create_task(update_actuator_target(drone, stop_event)),
             asyncio.create_task(update_imu(drone, stop_event)), ]

    await request_high_rates(drone)

    print("Waiting for fresh Nokov mocap frames...")
    while sent_mocap_frames < MOCAP_REQUIRED_WARMUP_FRAMES:
        await asyncio.sleep(0.5)

    await wait_ready_for_external_position(drone)

    # 锁定起飞点
    global_initial_x = global_drone_state.x
    global_initial_y = -global_drone_state.y
    global_initial_z = -global_drone_state.z
    global_target_yaw = -global_drone_state.psi
    print(f"✅ 已锁定起飞原点: X={global_initial_x:.3f}m, Y={global_initial_y:.3f}m, Z={global_initial_z:.3f}m")

    global_initial_phi = global_drone_state.phi
    global_initial_theta = -global_drone_state.theta
    print(f"✅ 姿态基准零偏已消除: Roll_Bias={global_initial_phi:.3f}°, Pitch_Bias={global_initial_theta:.3f}°")

    # 启动记录器 (注意：不再需要 offboard_heartbeat 了)
    tasks.append(asyncio.create_task(data_logger_100hz(stop_event)))

    print("等待记录器到达起飞步数...")
    await asyncio.sleep(start_step * dt)

    print("准备进入 Offboard 模式...")
    curr_n = global_drone_state.x
    curr_e = global_drone_state.y
    curr_d = global_drone_state.z
    curr_yaw = global_drone_state.psi

    # 准备初始悬停坐标
    sp = PositionNedYaw(curr_n, curr_e, curr_d, curr_yaw)

    # === 终极鲁棒的 Offboard 暴力切入机制 ===
    offboard_started = False
    for attempt in range(5):
        print(f"尝试进入 Offboard (第 {attempt + 1} 次)...")
        try:
            # 连续发送 5 次，强制刷新底层 C++ 状态机
            for _ in range(5):
                await drone.offboard.set_position_ned(sp)
                await asyncio.sleep(0.1)

            # 紧接着立刻 Start
            await drone.offboard.start()
            offboard_started = True
            print("✅ 成功切入 Offboard 模式！")
            break
        except Exception as e:
            print(f"⚠️ 切入失败: {e}，正在重试...")
            await asyncio.sleep(0.5)

    if not offboard_started:
        print("❌ 经过多次尝试仍无法进入 Offboard 模式，安全退出。请检查地面站端口占用！")
        stop_event.set()
        for t in tasks: t.cancel()
        return
    # ==========================================

    print("解锁并开始平滑起飞...")
    await drone.action.arm()

    # 平滑爬升，并将心跳发送直接写在主循环里，绝对安全
    print(f"爬升至: {z_func:.2f} m")
    global_target_yaw = -global_drone_state.psi

    final_target_z_ned = -z_func
    for i in range(takeoff_step):
        progress = (i + 1) / takeoff_step
        target_z = curr_d + (final_target_z_ned - curr_d) * progress
        sp = PositionNedYaw(curr_n, curr_e, target_z, curr_yaw)
        await drone.offboard.set_position_ned(sp)
        await asyncio.sleep(dt)

    # 爬升完毕，固定最终目标高度
    global_target_z = z_func
    sp = PositionNedYaw(curr_n, curr_e, final_target_z_ned, curr_yaw)

    print(f"悬停中...")
    hover_steps = land_step - start_step - takeoff_step
    for _ in range(hover_steps):
        # 主循环自己充当心跳发送器，维持 Offboard 链路不断
        await drone.offboard.set_position_ned(sp)
        await asyncio.sleep(dt)

    print("降落中... ")
    global_target_z = 0.0

    # 退出 Offboard 交还给飞控自动降落
    try:
        await drone.offboard.stop()
    except:
        pass
    await drone.action.land()

    print(f"等待记录完成 (直到 {step} 步)...")
    await stop_event.wait()

    # 安全清理
    try:
        await drone.offboard.stop()
    except:
        pass
    for t in tasks: t.cancel()


if __name__ == "__main__":
    print(f"项目名称: Crazyflie——{os.path.basename(__file__)}")
    print(f"时间步长: {ControlTime_in_ms} ms")
    print(f"总飞行步数: {step} 步")
    print(f"总飞行时间: {ControlTime_in_ms * step / 1000.0} s")
    print("=" * 100)
    # ---------------- 1. 运行核心控制循环 ----------------
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    try:
        loop.run_until_complete(fly_takeoff_hover_land())
    except Exception as e:
        print(f"❗ 飞行过程中止，原因: {e}")

    # ---------------- 2. 数据处理与出图保存 ----------------
    if len(recorded_data) > 0:
        print("=" * 100)
        print(f"正在生成结果图表... 共记录 {len(recorded_data)} 条数据")

        plot_len = len(recorded_data)


        def extract(key):
            return np.array([d.get(key, 0.0) for d in recorded_data])


        plot_data_for_record = {
            'time': extract('time'),
            'dt': np.full(plot_len, dt),
            'Control_freq': np.full(plot_len, Control_freq),
            'rotor_radius': np.full(plot_len, R),
            'rotor_diameter': np.full(plot_len, D),
            'mass': np.full(plot_len, mass),

            'x': extract('x'),
            'y': extract('y'),
            'z': extract('z'),
            'phi': extract('phi'),
            'theta': extract('theta'),
            'psi': extract('psi'),
            'v_x': extract('v_x'),
            'v_y': extract('v_y'),
            'v_z': extract('v_z'),
            'v_phi': extract('v_phi'),
            'v_theta': extract('v_theta'),
            'v_psi': extract('v_psi'),

            'height': extract('z'),
            'heightR': extract('z') / R,
            'heightD': extract('z') / D,

            'x_tar': extract('x_tar'),
            'y_tar': extract('y_tar'),
            'z_tar': extract('z_tar'),
            'phi_tar': extract('phi_tar'),
            'theta_tar': extract('theta_tar'),
            'psi_tar': extract('psi_tar'),
            'v_x_tar': extract('v_x_tar'),
            'v_y_tar': extract('v_y_tar'),
            'v_z_tar': extract('v_z_tar'),

            'T_tar': extract('T_sp'),
            'T': extract('T_act'),
            'm1': extract('m1'),
            'm2': extract('m2'),
            'm3': extract('m3'),
            'm4': extract('m4'),
            'acc_x': extract('acc_x'),
            'acc_y': extract('acc_y'),
            'acc_z': extract('acc_z'),

            'V_bat': extract('V_bat'),
            'bat_percent': extract('bat_percent'),
            'Sensor': np.full(plot_len, 'Nokov'),

            'err_x': extract('x_tar') - extract('x'),
            'err_y': extract('y_tar') - extract('y'),
            'err_z': extract('z_tar') - extract('z'),
            'err_v_x': extract('v_x_tar') - extract('v_x'),
            'err_v_y': extract('v_y_tar') - extract('v_y'),
            'err_v_z': extract('v_z_tar') - extract('v_z')
        }

        plotter.create_comprehensive_plot(plot_data_for_record)
        plt.show()

        filename_record = f'F410_(PID)_data_z{int(z_func * 1000)}_Hover{int(xhr)}.csv'
        logger.save_to_csv(plot_data_for_record, filename_record)
        print(f"全量实验数据已保存至: {filename_record}")
    else:
        print("未记录到有效数据，可能是起飞立即被中断。")

    os._exit(0)