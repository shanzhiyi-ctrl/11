import json
import os
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple
from enum import Enum


def pretty_print_map_summary(map_payload: Dict[str, Any]) -> None:
    extent = map_payload.get("extent") or [None, None, None, None]
    slots = map_payload.get("slots") or []
    occupied = map_payload.get("occupied_idx") or []
    free_slots = len(slots) - sum(1 for v in occupied if v)
    print("[algo] map extent :", extent)
    print("[algo] total slots:", len(slots), "/ free:", free_slots)
    stationary = map_payload.get("grid", {}).get("stationary")
    if stationary:
        rows = len(stationary)
        cols = len(stationary[0]) if stationary else 0
        print("[algo] grid size  :", rows, "x", cols)


class ParkingStage(Enum):
    STAGE_1_TO_CORRIDOR = 1
    STAGE_2_IN_CORRIDOR = 2
    STAGE_3_PARKING = 3
    COMPLETED = 4


@dataclass
class PlannerSkeleton:
    map_data: Optional[Dict[str, Any]] = None
    map_extent: Optional[Tuple[float, float, float, float]] = None
    cell_size: float = 0.5
    stationary_grid: Optional[List[List[float]]] = None
    waypoints: List[Tuple[float, float, float]] = field(default_factory=list)  # (x, y, yaw)

    # 泊车状态
    current_stage: ParkingStage = ParkingStage.STAGE_1_TO_CORRIDOR
    target_slot: Optional[List[float]] = None
    target_slot_center: Optional[Tuple[float, float]] = None

    # 阶段目标点
    stage1_target_y: float = 0.0  # 走廊入口y坐标
    stage2_target_x: float = 0.0  # 泊车走廊x坐标
    is_front_in: bool = True  # 是否front_in（车头先进）
    expected_orientation: str = "front_in"  # 预期入库方式

    # 路径跟踪
    current_waypoint_idx: int = 0

    def __post_init__(self) -> None:
        pass

    def set_map(self, map_payload: Dict[str, Any]) -> None:
        self.map_data = map_payload
        self.map_extent = tuple(
            map(float, map_payload.get("extent", (0.0, 0.0, 0.0, 0.0)))
        )
        self.cell_size = float(map_payload.get("cellSize", 0.5))
        self.stationary_grid = map_payload.get("grid", {}).get("stationary")
        pretty_print_map_summary(map_payload)

        # 重置状态
        self.waypoints.clear()
        self.current_stage = ParkingStage.STAGE_1_TO_CORRIDOR
        self.current_waypoint_idx = 0
        self.target_slot = None

    def update_target_slot(self, obs: Dict[str, Any]) -> None:
        target_slot = obs.get("target_slot")
        if target_slot and len(target_slot) >= 4:
            self.target_slot = target_slot
            slot_x_min, slot_x_max, slot_y_min, slot_y_max = target_slot
            center_x = (slot_x_min + slot_x_max) / 2.0
            center_y = (slot_y_min + slot_y_max) / 2.0
            self.target_slot_center = (center_x, center_y)

            if self.map_data:
                self.expected_orientation = self.map_data.get("expected_orientation", "front_in")
            else:
                self.expected_orientation = "front_in"

            self.is_front_in = (self.expected_orientation == "front_in")

            # 判断阶段1目标
            if center_y < 15:
                self.stage1_target_y = 15.0
            elif center_y < 30:
                self.stage1_target_y = 30.0
            else:
                self.stage1_target_y = 35.0

            # 判断阶段2目标x位置
            if self.is_front_in:
                self.stage2_target_x = center_x - 3.0
            else:
                self.stage2_target_x = center_x + 6.0

    def compute_path(self, obs: Dict[str, Any]) -> None:
        if not self.target_slot:
            return

        state = obs.get("state", {})
        x, y, yaw = state.get("x", 0), state.get("y", 0), state.get("yaw", 0)

        if self.current_stage == ParkingStage.STAGE_1_TO_CORRIDOR:
            self._plan_stage1(x, y, yaw)
        elif self.current_stage == ParkingStage.STAGE_2_IN_CORRIDOR:
            self._plan_stage2(x, y, yaw)
        elif self.current_stage == ParkingStage.STAGE_3_PARKING:
            self._plan_stage3(x, y, yaw)

    def _plan_stage1(self, x: float, y: float, yaw: float) -> None:
        """阶段1"""
        self.waypoints.clear()
        self.waypoints.append((x, self.stage1_target_y, math.pi / 2))

    def _plan_stage2(self, x: float, y: float, yaw: float) -> None:
        """阶段2"""
        self.waypoints.clear()

        if not self.target_slot_center:
            return

        center_x, center_y = self.target_slot_center

        # 横向移动到目标x位置，保持在走廊中
        # front_in: 左侧; rear_in: 右侧
        self.waypoints.append((self.stage2_target_x, self.stage1_target_y, math.pi / 2))

    def _plan_stage3(self, x: float, y: float, yaw: float) -> None:
        """阶段3"""
        if not self.target_slot_center:
            return

        self.waypoints.clear()
        center_x, center_y = self.target_slot_center

        # 根据expected_orientation和泊车位行决定入库方向
        is_top_row = (center_y >= 30)

        if self.is_front_in:
            if is_top_row:
                target_yaw = math.pi / 2
                mid_y = center_y - 2.0
            else:
                target_yaw = -math.pi / 2
                mid_y = center_y + 2.0
        else:
            if is_top_row:
                target_yaw = -math.pi / 2
                mid_y = center_y - 2.0
            else:
                target_yaw = math.pi / 2
                mid_y = center_y + 2.0

        self.waypoints.append((center_x, mid_y, target_yaw))
        self.waypoints.append((center_x, center_y, target_yaw))

    def compute_control(self, obs: Dict[str, Any]) -> Dict[str, float]:

        self.update_target_slot(obs)

        # 获取当前状态
        state = obs.get("state", {})
        x = float(state.get("x", 0.0))
        y = float(state.get("y", 0.0))
        yaw = float(state.get("yaw", 0.0))
        v = float(state.get("v", 0.0))

        limits = obs.get("limits", {})
        max_steer = float(limits.get("maxSteer", 0.6))
        L = float(limits.get("L", 2.6))  # 轴距

        self._check_stage_transition(x, y, yaw, v)

        if self.current_stage == ParkingStage.COMPLETED:
            return {"steer": 0.0, "accel": 0.0, "brake": 1.0, "gear": "D"}

        # 计算路径
        self.compute_path(obs)

        if not self.waypoints:
            return {"steer": 0.0, "accel": 0.0, "brake": 1.0, "gear": "D"}

        # 获取当前目标点
        target_x, target_y, target_yaw = self.waypoints[self.current_waypoint_idx]

        # Pure Pursuit 控制
        dx = target_x - x
        dy = target_y - y
        distance = math.sqrt(dx ** 2 + dy ** 2)

        # 检查是否到达当前路径点
        if distance < 0.8 and self.current_waypoint_idx < len(self.waypoints) - 1:
            self.current_waypoint_idx += 1
            target_x, target_y, target_yaw = self.waypoints[self.current_waypoint_idx]
            dx = target_x - x
            dy = target_y - y
            distance = math.sqrt(dx ** 2 + dy ** 2)

        # 计算目标航向角
        target_angle = math.atan2(dy, dx)

        if self.current_stage in [ParkingStage.STAGE_1_TO_CORRIDOR, ParkingStage.STAGE_2_IN_CORRIDOR]:
            yaw_to_east = abs(self._normalize_angle(yaw - 0))
            if yaw_to_east < 0.05:
                # 保持直线，不再调整转向
                target_yaw = 0.0  # 正东方向
                yaw_diff = self._normalize_angle(target_yaw - yaw)
                steer = max(-max_steer, min(max_steer, yaw_diff * 0.3))  # 微调保持直线
                gear = "D"

                # 速度控制
                if distance < 2.0:
                    target_speed = 1.0
                else:
                    target_speed = 2.5

                if abs(v) < target_speed - 0.1:
                    accel = 0.4
                    brake = 0.0
                elif abs(v) > target_speed + 0.3:
                    accel = 0.0
                    brake = 0.6
                else:
                    accel = 0.15
                    brake = 0.0

                cmd = {
                    "steer": steer,
                    "accel": accel,
                    "brake": brake,
                    "gear": gear
                }
                return cmd

        if self.current_stage == ParkingStage.STAGE_3_PARKING:
            if self.target_slot_center:
                center_x, center_y = self.target_slot_center
                is_top_row = (center_y >= 30)

                # 根据入库方式和行决定应该的朝向
                if self.is_front_in:
                    expected_yaw = math.pi / 2 if is_top_row else -math.pi / 2
                else:
                    expected_yaw = -math.pi / 2 if is_top_row else math.pi / 2

                yaw_diff_to_target = abs(self._normalize_angle(yaw - expected_yaw))
                if yaw_diff_to_target < 0.05:
                    yaw_diff = self._normalize_angle(expected_yaw - yaw)
                    steer = max(-max_steer, min(max_steer, yaw_diff * 0.3))

                    if self.is_front_in:
                        gear = "D"
                    else:
                        gear = "R"
                        steer = -steer  # 倒车时转向取反

                    # 速度控制
                    target_speed = 0.5
                    if distance < 0.5:
                        target_speed = 0.3

                    if abs(v) < target_speed - 0.1:
                        accel = 0.4
                        brake = 0.0
                    elif abs(v) > target_speed + 0.3:
                        accel = 0.0
                        brake = 0.6
                    else:
                        accel = 0.15
                        brake = 0.0

                    cmd = {
                        "steer": steer,
                        "accel": accel,
                        "brake": brake,
                        "gear": gear
                    }
                    return cmd

        # 根据阶段决定前进还是倒车
        if self.current_stage == ParkingStage.STAGE_3_PARKING:
            if self.is_front_in:
                # Front-in: 车头先进，使用D档
                gear = "D"
                angle_diff = self._normalize_angle(target_angle - yaw)
            else:
                # Rear-in: 车尾先进，使用R档
                gear = "R"
                angle_diff = self._normalize_angle(target_angle - yaw + math.pi)
        else:
            gear = "D"
            angle_diff = self._normalize_angle(target_angle - yaw)

        # 计算转向角
        look_ahead = max(2.0, abs(v) * 0.8)
        if distance > 0.1:
            alpha = math.atan2(2 * L * math.sin(angle_diff), look_ahead)
            # 倒车时转向角需要取反
            if gear == "R":
                steer = max(-max_steer, min(max_steer, -alpha))
            else:
                steer = max(-max_steer, min(max_steer, alpha))
        else:
            yaw_diff = self._normalize_angle(target_yaw - yaw)
            if gear == "R":
                steer = max(-max_steer, min(max_steer, -yaw_diff * 0.5))
            else:
                steer = max(-max_steer, min(max_steer, yaw_diff * 0.5))

        # 速度控制
        if self.current_stage == ParkingStage.STAGE_3_PARKING:

            target_speed = 0.5
            if distance < 0.5:
                target_speed = 0.3
        elif distance < 2.0:

            target_speed = 1.0
        else:

            target_speed = 2.5

        if abs(v) < target_speed - 0.1:
            accel = 0.4
            brake = 0.0
        elif abs(v) > target_speed + 0.3:
            accel = 0.0
            brake = 0.6
        else:
            accel = 0.15
            brake = 0.0

        cmd = {
            "steer": steer,
            "accel": accel,
            "brake": brake,
            "gear": gear
        }

        return cmd

    def _check_stage_transition(self, x: float, y: float, yaw: float, v: float) -> None:
        if self.current_stage == ParkingStage.COMPLETED:
            return

        if self.current_stage == ParkingStage.STAGE_1_TO_CORRIDOR:
            if abs(y - self.stage1_target_y) < 1.5:
                self.current_stage = ParkingStage.STAGE_2_IN_CORRIDOR
                self.waypoints.clear()
                self.current_waypoint_idx = 0

        elif self.current_stage == ParkingStage.STAGE_2_IN_CORRIDOR:
            if abs(x - self.stage2_target_x) < 2.0:
                self.current_stage = ParkingStage.STAGE_3_PARKING
                self.waypoints.clear()
                self.current_waypoint_idx = 0

        elif self.current_stage == ParkingStage.STAGE_3_PARKING:
            if self.target_slot_center:
                center_x, center_y = self.target_slot_center
                is_top_row = (center_y >= 30)

                if self.is_front_in:
                    if is_top_row:
                        parking_done = y > center_y
                    else:
                        parking_done = y < center_y
                else:
                    if is_top_row:
                        parking_done = y > center_y
                    else:
                        parking_done = y < center_y

                if parking_done:
                    self.current_stage = ParkingStage.COMPLETED

    @staticmethod
    def _normalize_angle(angle: float) -> float:

        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle


# 전역 planner 인스턴스 (통신 모듈이 이 객체를 사용합니다.)
planner = PlannerSkeleton()


def handle_map_payload(map_payload: Dict[str, Any]) -> None:
    """통신 모듈에서 맵 패킷을 받을 때 호출됩니다."""

    planner.set_map(map_payload)


    try:
        os.makedirs("map_data", exist_ok=True)
        map_file_path = os.path.join("map_data", "parking_map.json")
        with open(map_file_path, "w", encoding="utf-8") as f:
            json.dump(map_payload, f, ensure_ascii=False, indent=2)
    except Exception as e:
        print(f"保存地图数据失败: {e}")


def planner_step(obs: Dict[str, Any]) -> Dict[str, Any]:
    """통신 모듈에서 매 스텝 호출하여 명령을 생성합니다."""

    try:
        if "target_slot" in obs:
            try:
                os.makedirs("map_data", exist_ok=True)
                obs_file_path = os.path.join("map_data", "latest_observation.json")
                with open(obs_file_path, "w", encoding="utf-8") as f:
                    json.dump(obs, f, ensure_ascii=False, indent=2)
            except Exception as e:
                print(f"保存观测数据失败: {e}")

        return planner.compute_control(obs)
    except Exception as exc:
        print(f"[algo] planner_step error: {exc}")
        return {"steer": 0.0, "accel": 0.0, "brake": 0.5, "gear": "D"}











