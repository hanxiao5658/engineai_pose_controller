#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T800 ROS2 Humble 速度适配器：人工授权、导航心跳柔性暂停、手动接管。

运行在 Docker3，保留原来的 Topic 与 ROS2 可执行入口 main()。

订阅：
  /my_ros1/motion/body_vel_cmd              geometry_msgs/msg/Twist
  /my_ros1/navigation/controller_heartbeat std_msgs/msg/String
  /hardware/gamepad_keys                   interface_protocol/msg/GamepadKeys

发布：
  /motion/body_vel_cmd                     interface_protocol/msg/BodyVelCmd
  /my_ros2/controller/status               std_msgs/msg/String

重要：
  1. 节点启动 DISARMED；手柄连续三击 Y 且全部输入健康才可 ARMED。
  2. 心跳超过 0.5s：ARMED 保留，发送零速度；超过 2s：DISARMED。
  3. motion_allowed=0：保持 ARMED，仅发送零速度；enabled=0：DISARMED。
  4. 手柄三击 X：进入 MANUAL_CONTROL，先立即发送一次零速度；
     手柄摇杆第一次越过阈值后，本节点不再发布 /motion/body_vel_cmd，
     即使摇杆之后回中也保持停止发布，直到人工再次三击 Y 退出手动模式。
  5. 保留三击 A 停止、摇杆越界撤销自动授权、手柄失联保护和 Twist 超时保护。
  6. 上游速度的数值与范围不作合法性检查或限幅（与原始脚本一致）。
     真机须依靠上游导航器与厂商底层执行器落实限幅、看门狗与物理急停。

特别提示：原上传的 (8).py 虽有“已启用”注释，但真正的 vendor Publisher
及其 publish() 仍被注释。本版为满足“向 /motion/body_vel_cmd 发布零速度”的
要求，默认将真实速度发布开关设为 True。测试时务必确保机器人周围安全。
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from interface_protocol.msg import BodyVelCmd, GamepadKeys
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSHistoryPolicy,
    QoSReliabilityPolicy,
    QoSDurabilityPolicy,
)
from std_msgs.msg import String


# ============================================================
# 用户容易调整的常量
# ============================================================
HEARTBEAT_SOFT_TIMEOUT_S = 0.5   # 心跳间隔超过该值：ARMED 保留、持续发送零速度
HEARTBEAT_HARD_TIMEOUT_S = 2.0   # 心跳间隔超过该值：撤销 ARMED，需要再次三击 Y
ENABLE_VENDOR_PUBLISH = True    # 本版本实际向 /motion/body_vel_cmd 发布速度！

# 保留原脚本的其他默认安全参数
TWIST_TIMEOUT_S = 0.5
GAMEPAD_TIMEOUT_S = 0.5
STICK_THRESHOLD = 0.3
TRIPLE_PRESS_WINDOW_S = 2.5
KEY_DEBOUNCE_S = 0.12
OUTPUT_RATE_HZ = 10.0

ZERO_VELOCITY = (0.0, 0.0, 0.0)


class SafetyGate:
    """纯 Python 安全状态机，不依赖 ROS 时钟；便于离线单元测试。"""

    def __init__(self, *, heartbeat_timeout=HEARTBEAT_SOFT_TIMEOUT_S,
                 heartbeat_hard_timeout=HEARTBEAT_HARD_TIMEOUT_S,
                 cmd_timeout=TWIST_TIMEOUT_S,
                 gamepad_timeout=GAMEPAD_TIMEOUT_S,
                 stick_threshold=STICK_THRESHOLD,
                 stick_indices=(2, 3, 4, 5),
                 triple_window=TRIPLE_PRESS_WINDOW_S,
                 key_debounce=KEY_DEBOUNCE_S):
        if min(heartbeat_timeout, heartbeat_hard_timeout, cmd_timeout,
               gamepad_timeout, triple_window) <= 0:
            raise ValueError('timeout 和 triple_window 必须大于 0')
        if heartbeat_hard_timeout <= heartbeat_timeout:
            raise ValueError('heartbeat_hard_timeout 必须大于 heartbeat_timeout')
        if not (0.0 < stick_threshold <= 1.0):
            raise ValueError('stick_threshold 必须在 (0, 1]')
        if not (0 <= key_debounce < triple_window):
            raise ValueError('key_debounce 必须在 [0, triple_window)')
        if not stick_indices or any(i not in range(6) for i in stick_indices):
            raise ValueError('stick_indices 必须来自 0..5')

        self.heartbeat_timeout = float(heartbeat_timeout)
        self.heartbeat_hard_timeout = float(heartbeat_hard_timeout)
        self.cmd_timeout = float(cmd_timeout)
        self.gamepad_timeout = float(gamepad_timeout)
        self.stick_threshold = float(stick_threshold)
        self.stick_indices = tuple(int(i) for i in stick_indices)
        self.triple_window = float(triple_window)
        self.key_debounce = float(key_debounce)

        # 软件导航授权；与机器人底层硬件急停并非同一个状态。
        self.armed = False
        self.armed_since = None
        self.reason = 'STARTUP_DISARMED'
        self.last_disarm_reason = 'STARTUP_DISARMED'

        # 手动接管是一个锁存模式；一旦摇杆被拨动，自动速度 Publisher
        # 停止发布，不能因摇杆重新回中就自动重新发送零速度去覆盖手柄。
        self.manual_control = False
        self.manual_output_suppressed = False
        self.manual_zero_pending = False

        self.last_hb_time = None
        self.last_hb_seq = None
        self.enabled = False
        self.motion_allowed = False
        self.cmd = None
        self.last_cmd_time = None

        # 在短时心跳中断 / motion_allowed=0 恢复之后，必须收到一条新 Twist。
        # 这样不会把暂停前的旧速度重新发送到机器人。
        self._soft_pause_seen = False
        self._resume_at = None

        self.last_pad_time = None
        self.pad_connected = False
        self.sticks_neutral = False
        self.have_pad_baseline = False
        self.prev_y = False
        self.prev_a = False
        self.prev_x = False
        self.last_edge_time = {'Y': None, 'A': None, 'X': None}
        self.clicks = {'Y': 0, 'A': 0, 'X': 0}
        self.first_click_time = {'Y': None, 'A': None, 'X': None}

    def reset_clicks(self):
        for key in ('Y', 'A', 'X'):
            self.clicks[key] = 0
            self.first_click_time[key] = None

    def disarm(self, reason):
        """撤销导航授权；手动模式是否退出由具体操作决定。"""
        was_armed = self.armed
        self.armed = False
        self.armed_since = None
        self.reason = reason
        self.last_disarm_reason = reason
        self._soft_pause_seen = False
        self._resume_at = None
        self.reset_clicks()
        return was_armed

    def enter_manual_control(self):
        """人工三击 X：先撤销自动授权，再由调用者立即发一次零速度。"""
        self.disarm('TRIPLE_X_MANUAL_CONTROL')
        self.manual_control = True
        self.manual_output_suppressed = False
        self.manual_zero_pending = True
        self.reason = 'MANUAL_CONTROL'

    def _gamepad_health(self, now):
        if self.last_pad_time is None or now - self.last_pad_time > self.gamepad_timeout:
            return False, 'GAMEPAD_TIMEOUT'
        if not self.pad_connected:
            return False, 'HARDWARE_GAMEPAD_DISCONNECTED'
        if not self.sticks_neutral:
            return False, 'JOYSTICK_TAKEOVER'
        return True, 'OK'

    def on_heartbeat(self, data, now):
        """只接受 seq 有变化的新心跳；enabled 和 motion_allowed 分别处理。"""
        try:
            fields = dict(part.split('=', 1) for part in data.split('|'))
            seq = int(fields['seq'])
            if (seq < 0 or fields['enabled'] not in ('0', '1')
                    or fields['motion_allowed'] not in ('0', '1')
                    or not fields['state']):
                raise ValueError('invalid heartbeat values')
        except (ValueError, KeyError):
            self.enabled = False
            self.motion_allowed = False
            self.disarm('INVALID_HEARTBEAT')
            return

        # 重复 seq 不能刷新时间，也不能修改授权状态（防桥接重放）。
        if self.last_hb_seq is not None and seq == self.last_hb_seq:
            return

        # 避免这样一个漏洞：Master/桥接中断 > 2s，而计时器尚未执行，
        # 恰好收到新心跳，若先更新时间戳便会漏掉硬超时撤销授权。
        if (self.last_hb_time is not None
                and now - self.last_hb_time > self.heartbeat_hard_timeout):
            self.disarm('HEARTBEAT_TIMEOUT_2_DISARMED')
        elif (self.last_hb_time is not None
              and now - self.last_hb_time > self.heartbeat_timeout):
            self._soft_pause_seen = True

        if self.last_hb_seq is not None and seq < self.last_hb_seq:
            self.disarm('HEARTBEAT_SEQ_RESTART')

        self.last_hb_seq = seq
        self.last_hb_time = now
        self.enabled = fields['enabled'] == '1'
        self.motion_allowed = fields['motion_allowed'] == '1'

        # enabled=0 是硬禁止：与 motion_allowed=0 的柔性停车不同。
        if not self.enabled:
            self.disarm('NAVIGATION_DISABLED')
        elif not self.motion_allowed:
            # 保留 ARMED，只按零速度输出；重新允许时不需要三击 Y。
            self._soft_pause_seen = True
            self.reason = 'MOTION_NOT_ALLOWED_REST_SPEED'

    def on_twist(self, vx, vy, wz, other, now):
        """继续沿用原版：只缓存 vx/vy/wz，不做速度合法性检查。"""
        self.cmd = (float(vx), float(vy), float(wz))
        self.last_cmd_time = now

    def _click(self, key, now):
        """三击检测：2.5s 窗口 + 0.12s 消抖，不允许不同按键混合计数。"""
        for other in ('Y', 'A', 'X'):
            if other != key:
                self.clicks[other] = 0
                self.first_click_time[other] = None
        previous = self.last_edge_time[key]
        if previous is not None and now - previous < self.key_debounce:
            return
        self.last_edge_time[key] = now
        start = self.first_click_time[key]
        if start is None or now - start > self.triple_window:
            self.first_click_time[key] = now
            self.clicks[key] = 1
        else:
            self.clicks[key] += 1
        self.reason = '{}_PRESS_{}/3'.format(key, self.clicks[key])

    def _input_health_for_arming(self, now):
        """三击 Y 授权检查保持严格：不允许靠柔性暂停状态完成授权。"""
        ok, problem = self._gamepad_health(now)
        if not ok:
            return False, problem
        if (self.last_hb_time is None
                or now - self.last_hb_time > self.heartbeat_timeout):
            return False, 'HEARTBEAT_TIMEOUT'
        if not self.enabled:
            return False, 'NAVIGATION_DISABLED'
        if not self.motion_allowed:
            return False, 'NAVIGATION_NOT_ALLOWED'
        if (self.cmd is None or self.last_cmd_time is None
                or now - self.last_cmd_time > self.cmd_timeout):
            return False, 'TWIST_TIMEOUT'
        return True, 'OK'

    def on_gamepad(self, digital, analog, hardware_connected, now,
                   y_index=5, a_index=2, x_index=4):
        """处理手柄消息，返回事件名；TRIPLE_X 事件由 ROS 节点立即发零速度。"""
        try:
            valid = (len(digital) >= 12 and len(analog) >= 6
                     and all(math.isfinite(float(v)) and abs(float(v)) <= 1.05
                             for v in analog))
        except (TypeError, ValueError, OverflowError):
            valid = False
        if not valid:
            self.pad_connected = False
            self.disarm('INVALID_GAMEPAD')
            return 'INVALID_GAMEPAD'

        self.last_pad_time = now
        self.pad_connected = bool(hardware_connected)
        self.sticks_neutral = all(
            abs(float(analog[i])) <= self.stick_threshold
            for i in self.stick_indices
        )

        y_down = bool(digital[y_index])
        a_down = bool(digital[a_index])
        x_down = bool(digital[x_index])

        # 第一帧仅设置边沿基准，不可用“开机时按住”的状态触发三击。
        if not self.have_pad_baseline:
            self.have_pad_baseline = True
            self.prev_y, self.prev_a, self.prev_x = y_down, a_down, x_down
            return None

        y_edge = y_down and not self.prev_y
        a_edge = a_down and not self.prev_a
        x_edge = x_down and not self.prev_x
        self.prev_y, self.prev_a, self.prev_x = y_down, a_down, x_down

        if not self.pad_connected:
            self.disarm('HARDWARE_GAMEPAD_DISCONNECTED')
            return 'HARDWARE_GAMEPAD_DISCONNECTED'

        if not self.sticks_neutral:
            if self.manual_control:
                # 只有在确认已发送手动切换零速度后，才能停止 Topic 发布。
                if not self.manual_zero_pending:
                    self.manual_output_suppressed = True
                self.reason = 'MANUAL_CONTROL_STICK_ACTIVE_NO_PUBLISH'
                return 'MANUAL_STICK_ACTIVE'
            self.disarm('JOYSTICK_TAKEOVER')
            return 'JOYSTICK_TAKEOVER'

        # 防止同时按下两个控制键被当成操作；原版 Y+A 安全撤销保留。
        if y_down and a_down:
            self.disarm('SIMULTANEOUS_Y_A')
            return 'SIMULTANEOUS_Y_A'
        if sum((int(y_down), int(a_down), int(x_down))) > 1:
            self.reset_clicks()
            return 'MULTIPLE_CONTROL_KEYS'

        if a_edge:
            self._click('A', now)
            if self.clicks['A'] == 3:
                self.disarm('TRIPLE_A_STOP')
                self.manual_control = False
                self.manual_output_suppressed = False
                self.manual_zero_pending = False
                return 'TRIPLE_A_STOP'
        elif x_edge:
            # ARMED / DISARMED 均可主动切换到手动控制。
            self._click('X', now)
            if self.clicks['X'] == 3:
                self.enter_manual_control()
                return 'TRIPLE_X_MANUAL_CONTROL'
        elif y_edge:
            if not self.armed:
                self._click('Y', now)
                if self.clicks['Y'] == 3:
                    ok, problem = self._input_health_for_arming(now)
                    if ok:
                        # 三击 Y 是退出手动模式/恢复自动导航的唯一授权方式。
                        self.manual_control = False
                        self.manual_output_suppressed = False
                        self.manual_zero_pending = False
                        self.armed = True
                        self.armed_since = now
                        self._soft_pause_seen = False
                        self._resume_at = None
                        self.reason = 'TRIPLE_Y_ARMED'
                        self.reset_clicks()
                        return 'TRIPLE_Y_ARMED'
                    self.disarm('ARM_REJECTED_' + problem)
                    return 'ARM_REJECTED_' + problem
        return None

    def output(self, now):
        """返回 (velocity_tuple, reason, should_publish)。

        should_publish=False 表示**不调用**厂商 Publisher.publish()，并非发送零速。
        手动模式第一次摇杆超阈值后，此标志会一直为 False，直到三击 Y/A。
        """
        # 手动模式最先检查，以免导航心跳/Twist 的变化抢回速度控制权。
        if self.manual_control:
            # 手柄超时或断线仍然撤销自动授权，但不解除手动模式锁存。
            ok, problem = self._gamepad_health(now)
            if not ok and problem != 'JOYSTICK_TAKEOVER':
                if self.reason != problem:
                    self.disarm(problem)
            if self.manual_zero_pending:
                return ZERO_VELOCITY, 'MANUAL_CONTROL_INITIAL_ZERO', True
            if self.manual_output_suppressed:
                return ZERO_VELOCITY, 'MANUAL_CONTROL_NO_PUBLISH', False
            return ZERO_VELOCITY, 'MANUAL_CONTROL_ZERO', True

        # 保留原来手柄连接、新鲜度、居中三项立即撤销授权机制。
        ok, problem = self._gamepad_health(now)
        if not ok:
            self.disarm(problem)
            return ZERO_VELOCITY, problem, True

        # 从未收到心跳，不能 ARM，也不转发任何非零速度。
        if self.last_hb_time is None:
            return ZERO_VELOCITY, 'HEARTBEAT_NOT_RECEIVED', True

        hb_age = now - self.last_hb_time
        if hb_age > self.heartbeat_hard_timeout:
            self.disarm('HEARTBEAT_TIMEOUT_2_DISARMED')
            return ZERO_VELOCITY, 'HEARTBEAT_TIMEOUT_2_DISARMED', True

        # enabled=0 是导航禁用；立即 DISARMED 并持续零速度。
        if not self.enabled:
            self.disarm('NAVIGATION_DISABLED')
            return ZERO_VELOCITY, 'NAVIGATION_DISABLED', True

        # 0.5s < 心跳间隔 <= 2s：不撤销授权，保持零速。
        # 在这段柔性暂停期间，故意不因为 Twist 同时过期而撤销授权：
        # ROS1 控制器心跳中断时，速度指令也可能一起短暂中断。
        if hb_age > self.heartbeat_timeout:
            self._soft_pause_seen = True
            return ZERO_VELOCITY, 'HEARTBEAT_TIMEOUT_1_REST_SPEED', True

        # motion_allowed=0：本周期只输出零速，但不撤销 ARMED。
        if not self.motion_allowed:
            self._soft_pause_seen = True
            return ZERO_VELOCITY, 'MOTION_NOT_ALLOWED_REST_SPEED', True

        if not self.armed:
            return ZERO_VELOCITY, 'DISARMED_INPUTS_OK', True

        # 心跳恢复或 motion_allowed 恢复：要求恢复之后的新 Twist。
        # 防止桥接恢复后把休眠期内缓存的旧速度原样重放。
        if self._soft_pause_seen:
            self._soft_pause_seen = False
            self._resume_at = now

        if self._resume_at is not None:
            if self.last_cmd_time is None or self.last_cmd_time <= self._resume_at:
                if now - self._resume_at > self.cmd_timeout:
                    self.disarm('TWIST_TIMEOUT')
                    return ZERO_VELOCITY, 'TWIST_TIMEOUT', True
                return ZERO_VELOCITY, 'WAIT_NEW_TWIST_AFTER_PAUSE', True
            self._resume_at = None

        # 保留原版 ARMED 后必须收到更新的 Twist，禁止旧速度瞬时恢复。
        if (self.armed_since is None or self.last_cmd_time is None
                or self.last_cmd_time <= self.armed_since):
            return ZERO_VELOCITY, 'WAIT_NEW_TWIST_AFTER_ARM', True

        # Twist 本身超时仍然是独立的硬撤销条件。
        if now - self.last_cmd_time > self.cmd_timeout:
            self.disarm('TWIST_TIMEOUT')
            return ZERO_VELOCITY, 'TWIST_TIMEOUT', True

        return self.cmd, 'ARMED', True


class BodyVelTwistToVendor(Node):
    """ROS2 包装层：单线程 spin，按状态机结果决定是否发布厂商速度。"""

    def __init__(self):
        super().__init__('body_vel_twist_to_vendor')
        self.declare_parameter('input_topic', '/my_ros1/motion/body_vel_cmd')
        self.declare_parameter('heartbeat_topic', '/my_ros1/navigation/controller_heartbeat')
        self.declare_parameter('gamepad_topic', '/hardware/gamepad_keys')
        self.declare_parameter('output_topic', '/motion/body_vel_cmd')
        self.declare_parameter('heartbeat_timeout', HEARTBEAT_SOFT_TIMEOUT_S)
        self.declare_parameter('heartbeat_hard_timeout', HEARTBEAT_HARD_TIMEOUT_S)
        self.declare_parameter('twist_timeout', TWIST_TIMEOUT_S)
        self.declare_parameter('gamepad_timeout', GAMEPAD_TIMEOUT_S)
        self.declare_parameter('stick_threshold', STICK_THRESHOLD)
        self.declare_parameter('stick_indices', [2, 3, 4, 5])
        self.declare_parameter('triple_press_window', TRIPLE_PRESS_WINDOW_S)
        self.declare_parameter('key_debounce', KEY_DEBOUNCE_S)
        self.declare_parameter('output_rate_hz', OUTPUT_RATE_HZ)
        param = lambda name: self.get_parameter(name).value
        rate = float(param('output_rate_hz'))
        if rate <= 0:
            raise ValueError('output_rate_hz 必须 > 0')

        self.gate = SafetyGate(
            heartbeat_timeout=float(param('heartbeat_timeout')),
            heartbeat_hard_timeout=float(param('heartbeat_hard_timeout')),
            cmd_timeout=float(param('twist_timeout')),
            gamepad_timeout=float(param('gamepad_timeout')),
            stick_threshold=float(param('stick_threshold')),
            stick_indices=tuple(int(x) for x in param('stick_indices')),
            triple_window=float(param('triple_press_window')),
            key_debounce=float(param('key_debounce')),
        )
        self.output_topic = str(param('output_topic'))
        self.last_logged_reason = None
        self.last_logged_arm_state = None
        self.last_rx_twist = None
        self.last_rx_twist_time = None

        # QoS 保持与原版相同：BEST_EFFORT 兼容 ROS1 Bridge 的发布情况。
        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.twist_sub = self.create_subscription(
            Twist, str(param('input_topic')), self._on_twist, qos)
        self.hb_sub = self.create_subscription(
            String, str(param('heartbeat_topic')), self._on_heartbeat, qos)
        self.pad_sub = self.create_subscription(
            GamepadKeys, str(param('gamepad_topic')), self._on_gamepad, qos)

        self.status_publisher = self.create_publisher(
            String, '/my_ros2/controller/status', 10)

        # ============================================================
        # 真正的厂商速度发布。原 (8).py 两行是注释，本版本已按需求开启。
        # 若需要无动作离线调试，将脚本顶部 ENABLE_VENDOR_PUBLISH 改 False。
        # ============================================================
        self.vendor_publisher = None
        if ENABLE_VENDOR_PUBLISH:
            self.vendor_publisher = self.create_publisher(
                BodyVelCmd, self.output_topic, 10)

        self.timer = self.create_timer(1.0 / rate, self._tick)
        self.get_logger().warning(
            'Vendor speed publish=%s, output=%s, HB soft=%.2fs hard=%.2fs'
            % ('ENABLED' if ENABLE_VENDOR_PUBLISH else 'DRY_RUN',
               self.output_topic,
               self.gate.heartbeat_timeout,
               self.gate.heartbeat_hard_timeout)
        )

    def _build_vendor_message(self, vx, vy, wz):
        msg = BodyVelCmd()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'body'
        msg.linear_velocity = [float(vx), float(vy)]
        msg.yaw_velocity = float(wz)
        return msg

    def _publish_vendor_velocity(self, velocity):
        """当且仅当启用真实 Publisher 时发布；返回是否实际发布。"""
        if self.vendor_publisher is None:
            return False
        self.vendor_publisher.publish(self._build_vendor_message(*velocity))
        return True

    def _on_twist(self, msg):
        now = time.monotonic()
        self.last_rx_twist = (
            float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))
        self.last_rx_twist_time = now
        self.gate.on_twist(msg.linear.x, msg.linear.y, msg.angular.z,
                           (msg.linear.z, msg.angular.x, msg.angular.y), now)

    def _on_heartbeat(self, msg):
        self.gate.on_heartbeat(msg.data, time.monotonic())

    def _on_gamepad(self, msg):
        event = self.gate.on_gamepad(
            msg.digital_states,
            msg.analog_states,
            msg.hardware_connected,
            time.monotonic(),
            y_index=GamepadKeys.Y,
            a_index=GamepadKeys.A,
            x_index=GamepadKeys.X,
        )
        if event == 'TRIPLE_X_MANUAL_CONTROL':
            # 立即发零，不依赖下一次 10Hz tick（避免迅速拨杆时漏发零速度）。
            self._publish_vendor_velocity(ZERO_VELOCITY)
            self.gate.manual_zero_pending = False
            self.get_logger().warning(
                'MANUAL_CONTROL activated: zero sent; '
                'no more vendor messages once a stick exceeds threshold')
        elif event == 'TRIPLE_A_STOP':
            # A 三击强制撤销导航授权，立即发零速度。
            self._publish_vendor_velocity(ZERO_VELOCITY)

    def _tick(self):
        now = time.monotonic()
        velocity, reason, should_publish = self.gate.output(now)
        actual_published = False
        if should_publish:
            actual_published = self._publish_vendor_velocity(velocity)

        arm_state = 'ARMED' if self.gate.armed else 'DISARMED'
        control_mode = 'MANUAL_CONTROL' if self.gate.manual_control else 'AUTO_GATE'

        if (reason != self.last_logged_reason
                or arm_state != self.last_logged_arm_state):
            self.get_logger().info(
                '[STATE] %s | mode=%s | reason=%s | last_disarm=%s'
                % (arm_state, control_mode, reason,
                   self.gate.last_disarm_reason)
            )
            self.last_logged_reason = reason
            self.last_logged_arm_state = arm_state

        if self.last_rx_twist is None or self.last_rx_twist_time is None:
            rx_text = 'RX Twist: NONE'
            twist_age_text = 'N/A'
        else:
            vx_in, vy_in, wz_in = self.last_rx_twist
            rx_text = 'RX Twist: vx={:.3f} vy={:.3f} wz={:.3f}'.format(
                vx_in, vy_in, wz_in)
            twist_age_text = '{:.3f}s'.format(
                now - self.last_rx_twist_time)

        tx_text = 'TX {}: vx={:.3f} vy={:.3f} wz={:.3f}'.format(
            self.output_topic, velocity[0], velocity[1], velocity[2])
        pub_label = ('PUBLISHED' if actual_published else
                     ('DRY_RUN' if should_publish else 'NO_PUBLISH'))

        print('[{}] {} | mode={} | reason={} | {} | twist_age={} | {}'.format(
            pub_label, arm_state, control_mode, reason,
            rx_text, twist_age_text, tx_text), flush=True)

        # 向已有 API 提供兼容的标准 String 诊断消息。
        # 扩展字段不会破坏原有的 state/reason/motion_allowed 等解析逻辑。
        status_msg = String()
        status_msg.data = (
            'state={}|reason={}|event={}|last_disarm={}|'
            'mode={}|enabled={}|motion_allowed={}|'
            'gamepad_connected={}|sticks_neutral={}|'
            'vendor_publishing={}|manual_control={}|'
            '{}|twist_age={}|{}'.format(
                arm_state, reason, self.gate.reason,
                self.gate.last_disarm_reason,
                control_mode, int(self.gate.enabled),
                int(self.gate.motion_allowed),
                int(self.gate.pad_connected),
                int(self.gate.sticks_neutral),
                int(actual_published),
                int(self.gate.manual_control),
                rx_text, twist_age_text, tx_text)
        )
        self.status_publisher.publish(status_msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BodyVelTwistToVendor()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
