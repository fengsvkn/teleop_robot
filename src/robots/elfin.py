import numpy as np
from typing import Tuple

from .base import RobotBase


import socket
import logging
import time
from typing import List, Sequence


class TCPClient(object):
    """TCP客户端"""

    def __init__(self, host: str, port: int, timeout: int = 10):
        """
        Parameters
        ----------
        port : int
            端口
        host : str
            IP地址
        """
        self.port = port
        self.host = host

        self.client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.timeout = timeout  # 超时时间

    def connect(self) -> bool:
        """
        连接socket

        Returns
        -------
        bool
            是否连接成功
        """
        try:
            self.client.connect((self.host, self.port))
            self.client.settimeout(self.timeout)
            return True
        except Exception as e:
            logging.error(f"socket连接错误: {e}")
            return False

    def send(self, data: str) -> bool:
        """
        发送数据

        Parameters
        ----------
        data: str
            发送的数据
        """
        try:
            self.client.send(data.encode("utf-8"))
            return True
        except Exception as e:
            logging.error(f"socket发送数据错误: {e}")
            return False

    def recv(self) -> Tuple[bool, str]:
        """
        接收数据

        Returns
        -------
        str
        """
        try:
            response = self.client.recv(1024)
            return True, response.decode("utf-8")
        except socket.timeout:
            logging.error("socket接收数据超时。")
            return True, ""
        except ConnectionRefusedError as e:
            logging.error(f"socket连接错误: {e}")
            return False, ""

    def close(self):
        """关闭socket连接"""
        if self.client:
            try:
                self.client.close()
            except Exception:
                pass

    def send_recv(self, msg="") -> Tuple[bool, str]:
        """
        发送数据并接收返回

        Parameters
        ----------
        msg : str, optional
        """
        succeed = self.send(msg)
        if not succeed:
            return False, ""

        return self.recv()


class RobotControlClient(object):
    def __init__(self, host: str, port: int):
        self.tcp_client = TCPClient(host, port)

    def connnect(self) -> bool:
        return self.tcp_client.connect()

    def disconnect(self):
        self.stop()
        self.tcp_client.close()

    def send_recv(self, command: str) -> Tuple[bool, Sequence[str]]:
        succeed, res = self.tcp_client.send_recv(command)
        parts = res.split(",")
        if not succeed:
            return False, parts

        if len(parts) < 3:
            logging.error("机器人返回数据错误。")
            return False, parts

        if parts[0] == "errorcmd":
            logging.error(f"机器人指令不支持: {command}")
            return False, parts

        if parts[1] == "Fail":
            logging.error(f"调用机器人指令失败: {command}, 错误码={parts[2]}")
            return False, parts

        return True, parts[2:-1]

    def read_tcp_by_name(self, tcp_name: str) -> Tuple[bool, Sequence[str]]:
        command = "ReadTCPByName,0,"
        command += tcp_name + ",;"
        return self.send_recv(command)

    def forward_kinematics(
        self, raw_acs_points: Sequence[float], tcp_points: Sequence[float], ucs_points: Sequence[float]
    ):
        """正运动学求解。

        @param raw_pcs_points: 需要计算正解的关节坐标
        @param tcp_points: 工具坐标
        @param ucs_points: 用户坐标
        @return result[0-5] : 目标迪卡尔坐标
        """
        command = "ACS2PCS,0,"
        for i in range(0, 6):
            command += str(raw_acs_points[i]) + ","
        for i in range(0, 6):
            command += str(tcp_points[i]) + ","
        for i in range(0, 6):
            command += str(ucs_points[i]) + ","
        command += ";"

        succeed, result = self.send_recv(command)
        if not succeed:
            return False, []

        return True, list(map(float, result))

    def inverse_kinematics(
        self,
        raw_pcs_points: Sequence[float],
        raw_acs_points: Sequence[float],
        tcp_points: Sequence[float],
        ucs_points: Sequence[float],
    ) -> Tuple[bool, List[float]]:
        """逆运动学求解。

        @param raw_pcs_points: 需要计算逆解的目标迪卡尔位置
        @param raw_acs_points: 参考关节坐标,逆解出现多个解时需要根据参考关节坐标选取最终解
        @param tcp_points: 工具坐标
        @param ucs_points: 用户坐标
        @return result[0-5] : 用户坐标
        """
        command = "PCS2ACS,0,"
        for i in range(0, 6):
            command += str(raw_pcs_points[i]) + ","
        for i in range(0, 6):
            command += str(raw_acs_points[i]) + ","
        for i in range(0, 6):
            command += str(tcp_points[i]) + ","
        for i in range(0, 6):
            command += str(ucs_points[i]) + ","
        command += ";"

        succeed, result = self.send_recv(command)
        if not succeed:
            return False, []

        return True, list(map(float, result))

    def waypoint_rel(
        self,
        target_points: Sequence[float],
        move_type: int = 0,
        rel_move_type: int = 0,
        tcp_name: str = "TCP",
        ucs_name: str = "Base",
        axis_mask: Sequence[int] = [1, 1, 1, 1, 1, 1],
        velocity: int = 180,
        acc: int = 360,
        radius: int = 0,
        is_joint: int = 0,
        is_seek: int = 0,
        bit: int = 0,
        state: int = 0,
        cmd_id: int = 1,
        use_point_list: int = 0,
        pcs_points: Sequence[float] = [0, 0, 0, 0, 0, 0],
        acs_points: Sequence[float] = [0, 0, 0, 0, 0, 0],
    ):
        """
        @brief: 路点相对运动

        @param move_type : 运动类型, MoveJ:0, MoveL:1
        @param rel_move_type : 相对运动类型, 0为绝对值，1为相对值
        @param tcp_name : 工具坐标系名称
        @param ucs_name : 用户坐标系名称
        @param target_points : 运动距离
        @param axis_mask : 各轴是否运动
        @param acc: 运动加速度,速度单位是毫米每秒,度每秒
        @param radius: 是过渡半径,单位毫米
        @param is_joint: 是否使用关节角度作为目标点,如果type==0,则is_joint有起作用
        @param is_seek,bit,state: 探寻参数,当isSeek为1,则开启探寻,这时电箱的DO bit位为state时,就停止运动,否则运动到目标点再停止
        @param cmd_id: 当前路点ID,可以自定义,也可以按顺序设置为“1”,“2”,“3”
        @param use_point_list: 是否使用点位列表点位, 使用时pcs_points和acs_points生效
        @param pcs_points : 使用点位列表点位的空间位置, 默认全为0
        @param acs_points : 使用点位列表点位的关节位置, 默认全为0
        """

        command = "WayPointRel,0,"
        command += str(move_type) + ","
        command += str(use_point_list) + ","
        for i in range(0, 6):
            command += str(pcs_points[i]) + ","
        for i in range(0, 6):
            command += str(acs_points[i]) + ","
        command += str(rel_move_type) + ","
        for i in range(0, 6):
            command += str(axis_mask[i]) + ","
        for i in range(0, 6):
            command += str(target_points[i]) + ","
        command += str(tcp_name) + ","
        command += str(ucs_name) + ","
        command += str(velocity) + ","
        command += str(acc) + ","
        command += str(radius) + ","
        command += str(is_joint) + ","
        command += str(is_seek) + ","
        command += str(bit) + ","
        command += str(state) + ","
        command += str(cmd_id) + ","
        command += ";"

        status, res = self.send_recv(command)
        if status:
            self.wait_movement_done()

        return status, res

    def move_J(
        self,
        target_points: List[float],
        rel_move_type: int = 0,
        tcp_name: str = "TCP",
        ucs_name: str = "Base",
        axis_mask: List[int] = [1, 1, 1, 1, 1, 1],
        velocity: int = 80,
        acc: int = 100,
        radius: int = 0,
        is_joint: int = 0,
        is_seek: int = 0,
        bit: int = 0,
        state: int = 0,
        cmd_id: int = 1,
        use_point_list: int = 0,
        pcs_points: List[float] = [0, 0, 0, 0, 0, 0],
        acs_points: List[float] = [0, 0, 0, 0, 0, 0],
    ):
        """按关节角的路点相对运动。"""
        return self.waypoint_rel(
            target_points,
            move_type=0,
            rel_move_type=rel_move_type,
            tcp_name=tcp_name,
            ucs_name=ucs_name,
            axis_mask=axis_mask,
            velocity=velocity,
            acc=acc,
            radius=radius,
            is_joint=is_joint,
            is_seek=is_seek,
            bit=bit,
            state=state,
            cmd_id=cmd_id,
            use_point_list=use_point_list,
            pcs_points=pcs_points,
            acs_points=acs_points,
        )

    def move_L(
        self,
        target_points: List[float],
        rel_move_type: int = 0,
        tcp_name: str = "TCP",
        ucs_name: str = "Base",
        axis_mask: List[int] = [1, 1, 1, 1, 1, 1],
        velocity: int = 80,
        acc: int = 100,
        radius: int = 0,
        is_joint: int = 0,
        is_seek: int = 0,
        bit: int = 0,
        state: int = 0,
        cmd_id: int = 1,
        use_point_list: int = 0,
        pcs_points: List[float] = [0, 0, 0, 0, 0, 0],
        acs_points: List[float] = [0, 0, 0, 0, 0, 0],
    ):
        """直线路点相对运动。"""
        return self.waypoint_rel(
            target_points,
            move_type=1,
            rel_move_type=rel_move_type,
            tcp_name=tcp_name,
            ucs_name=ucs_name,
            axis_mask=axis_mask,
            velocity=velocity,
            acc=acc,
            radius=radius,
            is_joint=is_joint,
            is_seek=is_seek,
            bit=bit,
            state=state,
            cmd_id=cmd_id,
            use_point_list=use_point_list,
            pcs_points=pcs_points,
            acs_points=acs_points,
        )

    def read_current_act_pos(self) -> Tuple[bool, List[float]]:
        command = "ReadActPos,0,;"
        succeed, result = self.send_recv(command)
        if not succeed:
            return False, []

        return True, list(map(float, result))

    def read_current_joints(self) -> Tuple[bool, List[float]]:
        succeed, result = self.read_current_act_pos()
        if not succeed:
            return False, []

        return True, result[:6]

    def read_current_cartesian(self) -> Tuple[bool, List[float]]:
        succeed, result = self.read_current_act_pos()
        if not succeed:
            return False, []

        return True, result[6:12]

    def wait_movement_done(self) -> None:
        while True:
            command = "ReadCurFSM,0,;"
            succeed, result = self.send_recv(command)
            if not succeed:
                break

            if int(result[0]) != 25:
                break

            time.sleep(0.1)

    def start_servo(self, servo_time: float, lookahead_time: float) -> bool:
        command = "StartServo,0,"
        command += str(servo_time) + "," + str(lookahead_time) + ",;"
        succeed, _ = self.send_recv(command)
        if not succeed:
            return False

        return True

    def set_speed(self, speed: float):
        command = "SetOverride,0,"
        command += str(speed) + ",;"
        succeed, _ = self.send_recv(command)
        if not succeed:
            return False

        return True

    def push_servoP(self, target_points: List[float], tcp_points: List[float], ucs_points: List[float]):
        command = "PushServoP,0,"
        for i in range(0, 6):
            command += f"{target_points[i]:.3f},"
        for i in range(0, 6):
            command += f"{ucs_points[i]:0d},"
        for i in range(0, 6):
            command += f"{tcp_points[i]:0d},"
        command += ";"

        succeed, _ = self.send_recv(command)
        if not succeed:
            return False

        return True

    def push_servoJ(self, target_points: List[float]):
        command = "PushServoJ,0,"
        for i in range(0, 6):
            command += str(target_points[i]) + ","
        command += ";"

        succeed, _ = self.send_recv(command)
        if not succeed:
            return False

        return True

    def stop(self) -> None:
        command = "GrpStop,0,;"
        self.send_recv(command)


class Elfin3Robot(RobotBase):
    def __init__(
        self,
        host: str,
        port: int,
        tcp_name: str = "TCP",
        ucs_name: str = "Base",
        velocity: int = 80,
        acc: int = 100,
        servo_time: float = 0.04,
        lookahead_time: float = 0.2,
    ):
        super().__init__()

        self.host = host
        self.port = port
        self.tcp_name = tcp_name
        self.ucs_name = ucs_name
        self.velocity = velocity
        self.acc = acc
        self.servo_time = servo_time
        self.lookahead_time = lookahead_time
        self.client = RobotControlClient(host, port)

    def connect(self) -> bool:
        return self.client.connnect()

    def start_servo(self) -> bool:
        """开启伺服模式。"""
        return self.client.start_servo(self.servo_time, self.lookahead_time)

    def set_speed(self, speed: float):
        return self.client.set_speed(speed)

    def write_joints_servo(self, joints_rad: np.ndarray) -> bool:
        joints = np.rad2deg(joints_rad)
        return self.client.push_servoJ(joints)

    def write_joints(self, joints_rad: np.ndarray) -> bool:
        joints = np.rad2deg(joints_rad)
        succeed, res = self.client.move_J(
            joints, tcp_name=self.tcp_name, ucs_name=self.ucs_name, velocity=self.velocity, acc=self.acc
        )
        if not succeed:
            print("写入关节角失败: ", res)
            return False

        self.client.wait_movement_done()
        return True

    def read_joints(self) -> Tuple[bool, List[float]]:
        return self.client.read_current_joints()

    def disconnect(self):
        self.client.disconnect()

    def fk(self, target_joints: np.ndarray) -> Tuple[bool, np.ndarray]:
        target_joints = np.rad2deg(target_joints)

        # 获取工具TCP坐标
        succeed, tcp_points = self.client.read_tcp_by_name(self.tcp_name)
        if not succeed:
            print("读取机械臂TCP坐标错误。")
            return False, np.empty(0)

        ucs_points = [0, 0, 0, 0, 0, 0]  # 用户坐标系
        succeed, cartesian = self.client.forward_kinematics(target_joints, tcp_points, ucs_points)
        if not succeed:
            return succeed, cartesian

        # 大族机械臂坐标单位为mm，转换到m
        cartesian = np.array(cartesian, dtype=float)
        cartesian[:3] /= 1000
        # 角度转换为弧度
        cartesian[3:] = np.deg2rad(cartesian[3:])

        return succeed, cartesian

    def ik(self, ref_joints_rad: np.ndarray, target_cartesian: np.ndarray) -> Tuple[bool, np.ndarray]:
        # 获取工具TCP坐标
        succeed, tcp_points = self.client.read_tcp_by_name(self.tcp_name)
        if not succeed:
            print("读取机械臂TCP坐标错误。")
            return False, np.empty(0)

        target_cartesian = target_cartesian.copy()
        target_cartesian[:3] *= 1000
        # 角度转换为弧度
        target_cartesian[3:] = np.rad2deg(target_cartesian[3:])

        ref_joints = np.rad2deg(ref_joints_rad)

        ucs_points = [0, 0, 0, 0, 0, 0]  # 用户坐标系
        succeed, target_joints = self.client.inverse_kinematics(target_cartesian, ref_joints, tcp_points, ucs_points)  # type: ignore
        if not succeed:
            return succeed, target_joints  # type: ignore

        target_joints_rad = np.deg2rad(target_joints)
        succeed = self._validate_joint_motion(ref_joints_rad, target_joints_rad)

        return succeed, target_joints_rad
