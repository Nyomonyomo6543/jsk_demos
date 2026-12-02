#!/usr/bin/env python3

from dataclasses import dataclass
from typing import Optional
from enum import Enum, auto

#変数関連をまとめるpythonファイル

class StepType(Enum):
    ARM = auto()
    HAND = auto()
    WAIT = auto()
    BASE = auto()

class SequenceStep:
    NEAR_APPROACH_SEQUENCE = [
    (StepType.HAND, "right", "open"),
    (StepType.HAND, "left", "open"),
    (StepType.ARM, 0),
    ]

    GRASP_SEQUENCE = [
        (StepType.ARM, 1),
        (StepType.HAND, "right", "close"),
        (StepType.WAIT, 1.0),
        (StepType.ARM, 2),
        (StepType.WAIT, 1.0),
        (StepType.HAND, "left", "close"),
        (StepType.WAIT, 1.0),
        (StepType.ARM, 3),
        (StepType.WAIT, 1.0),
        (StepType.HAND, "right", "open"),
        (StepType.WAIT, 1.0),
        (StepType.HAND, "left", "open"),
        (StepType.WAIT, 10.0),
        (StepType.ARM, 4),
    ]
    STABLE_SEQUENCE = [
        (StepType.HAND, "right", "close"),
        (StepType.HAND, "left", "close"),
        (StepType.ARM, 4),
    ]
    ARM_CHECK_SEQUENCE = [
        (StepType.HAND, "right", "open"),
        (StepType.HAND, "left", "open"),
        (StepType.ARM, 0),
        (StepType.WAIT, 3.0),
        (StepType.ARM, 1),
        (StepType.HAND, "right", "close"),
        (StepType.WAIT, 1.0),
        (StepType.ARM, 2),
        (StepType.WAIT, 1.0),
        (StepType.HAND, "left", "close"),
        (StepType.WAIT, 1.0),
        (StepType.ARM, 3),
        (StepType.WAIT, 1.0),
        (StepType.BASE, -0.8, 1.0),
        (StepType.WAIT, 2.0),
        (StepType.HAND, "right", "open"),
        (StepType.WAIT, 1.0),
        (StepType.HAND, "left", "open"),
        (StepType.WAIT, 10.0),
        (StepType.ARM, 4),
    ]

class RobotStatus(Enum):
    SEARCH = auto()
    BAG_APPROACH = auto()
    ALIGN = auto()
    APPROACH = auto()
    NEAR_APPROACH = auto()
    FINAL_APPROACH = auto()
    #RAISE_HAND = auto()
    GRASP = auto()
    DONE = auto()
    ERROR = auto()

@dataclass
class StatusParameter:
    align_pixel: int = 40
    approarch_distance: float = 0.9
    target_distance: float = 0.65
    # 追加
    approach_hysteresis: float = 0.1
    align_hysteresis_pixel: int = 5

    #near_approach_threshold: int = 5
    near_approach_end_threshold: int = 5
    status_change_timer_interval:float = 0.2


@dataclass
class RealRobotConfig:
    move_hand: bool = True
    move_arm: bool = True
    move_base: bool = True
    get_camera: bool = True
    show_debug: bool = False
    get_rosbag: bool = False
    sim: bool = False
    debug_mode: bool = False
    speak_mode: bool = False
    debug_camera_id: int = 0   
    status_execute_timer_interval: float = 0.5

@dataclass
class DebugConfig:
    gift_distance: float = 2.0
    bag_distance: float = 2.0
    arm_duration: float = 1.5
    hand_duration: float = 0.5

@dataclass
class RecogRobotConfig:
    recog_model_path: str ='/home/mech-user/semi_ws/best.pt'
    recog_min_confidence: float = 0.6
    camera_image_info_topic: str ='/head_camera/d435/color/camera_info'
    camera_image_topic: str='/head_camera/d435/color/image_raw/compressed'
    camera_depth_topic: str='/head_camera/d435/depth/image_rect_raw'
    recog_interval: float = 0.2
    depth_min_distance: float = 100 #[mm]
    depth_max_distance: float = 3000 #[mm]
    pixel_smoothing_threshold: int = 60
    pixel_average_count: int = 10
    tracker: str = 'tracktrack.yaml'
    camera_timeout_sec: float = 3.0
    depth_timeout_sec: float = 3.0
    camera_info_timeout_sec: float = 3.0

@dataclass
class HandRobotConfig:
    hand_RIGHT_JOINTS = [
        "R_thumb_proximal_yaw_joint",
        "R_thumb_proximal_pitch_joint",
        "R_index_proximal_joint",
        "R_middle_proximal_joint",
        "R_ring_proximal_joint",
        "R_pinky_proximal_joint",
    ]
    hand_LEFT_JOINTS = [
        "L_thumb_proximal_yaw_joint",
        "L_thumb_proximal_pitch_joint",
        "L_index_proximal_joint",
        "L_middle_proximal_joint",
        "L_ring_proximal_joint",
        "L_pinky_proximal_joint",
    ]
    hand_OPEN_POSITIONS = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    hand_CLOSED_POSITIONS = [0.3, 0.6, 1.7, 1.7, 1.7, 1.7]
    right_action_topic: str ="/right_hand_controller/follow_joint_trajectory"
    left_action_topic: str ="/left_hand_controller/follow_joint_trajectory"
    move_time: float=0.5
    server_timeout_sec: float=10.0
    interval: float = 0.05
    action_timeout_sec: float = 10.0

@dataclass
class ArmRobotConfig:
    arm_JOINT_NAMES = [
        "waist_yaw_joint",
        "waist_roll_joint",
        "waist_pitch_joint",
        "left_shoulder_pitch_joint",
        "left_shoulder_roll_joint",
        "left_shoulder_yaw_joint",
        "left_elbow_joint",
        "left_wrist_roll_joint",
        "left_wrist_pitch_joint",
        "left_wrist_yaw_joint",
        "right_shoulder_pitch_joint",
        "right_shoulder_roll_joint",
        "right_shoulder_yaw_joint",
        "right_elbow_joint",
        "right_wrist_roll_joint",
        "right_wrist_pitch_joint",
        "right_wrist_yaw_joint",
    ]
    interval: float= 0.05
    controller_topic_real: str = "gear_sonic_controller" #実機
    controller_topic_sim: str = "upper_body_controller"
    time_out_sec:float = 5.0
    action_timeout_sec:float = 10.0
    arm_move_time:float = 3.0
    alltarget = []
    #手先が机に当たらないように最初に上げる位置
    alltarget.append({"waist_yaw_joint" :-0.00,"waist_roll_joint" :0.00,"waist_pitch_joint" :0.00,"left_shoulder_pitch_joint" :-0.59,"left_shoulder_roll_joint" :0.15,"left_shoulder_yaw_joint" :0.69,"left_elbow_joint" :0.41,"left_wrist_roll_joint" :-1.55,"left_wrist_pitch_joint" :0.52,"left_wrist_yaw_joint" :0.22,"right_shoulder_pitch_joint" :-0.18,"right_shoulder_roll_joint" :-0.25,"right_shoulder_yaw_joint" :-0.23,"right_elbow_joint" :0.78,"right_wrist_roll_joint" :0.24,"right_wrist_pitch_joint" :-0.54,"right_wrist_yaw_joint" :0.35})

    #取る直前姿勢
    alltarget.append({"waist_yaw_joint" :0.00,"waist_roll_joint" :0.00,"waist_pitch_joint" :0.00,"left_shoulder_pitch_joint" :-0.71,"left_shoulder_roll_joint" :0.18,"left_shoulder_yaw_joint" :0.73,"left_elbow_joint" :0.23,"left_wrist_roll_joint" :-1.65,"left_wrist_pitch_joint" :0.51,"left_wrist_yaw_joint" :0.55,"right_shoulder_pitch_joint" :-0.15,"right_shoulder_roll_joint" :-0.46,"right_shoulder_yaw_joint" :-0.26,"right_elbow_joint" :1.03,"right_wrist_roll_joint" :0.52,"right_wrist_pitch_joint" :-0.68,"right_wrist_yaw_joint" :1.21})

    #右手は閉じる
    #左手は前に向ける
    alltarget.append({"waist_yaw_joint" :-0.00,"waist_roll_joint" :0.00,"waist_pitch_joint" :0.00,"left_shoulder_pitch_joint" :0.01,"left_shoulder_roll_joint" :-0.03,"left_shoulder_yaw_joint" :1.24,"left_elbow_joint" :-0.07,"left_wrist_roll_joint" :-1.97,"left_wrist_pitch_joint" :1.23,"left_wrist_yaw_joint" :0.04,"right_shoulder_pitch_joint" :0.09,"right_shoulder_roll_joint" :-0.09,"right_shoulder_yaw_joint" :-0.49,"right_elbow_joint" :1.17,"right_wrist_roll_joint" :0.34,"right_wrist_pitch_joint" :-1.18,"right_wrist_yaw_joint" :0.82})
    #左手はバッグを掴む
    #ものを入れる状態にする
    alltarget.append({"waist_yaw_joint" :0.00,"waist_roll_joint" :0.00,"waist_pitch_joint" :-0.00,"left_shoulder_pitch_joint" :-0.59,"left_shoulder_roll_joint" :0.72,"left_shoulder_yaw_joint" :-0.36,"left_elbow_joint" :0.84,"left_wrist_roll_joint" :-1.24,"left_wrist_pitch_joint" :1.41,"left_wrist_yaw_joint" :-0.66,"right_shoulder_pitch_joint" :-1.82,"right_shoulder_roll_joint" :-0.85,"right_shoulder_yaw_joint" :2.43,"right_elbow_joint" :-0.23,"right_wrist_roll_joint" :-0.15,"right_wrist_pitch_joint" :-0.25,"right_wrist_yaw_joint" :-0.84})
    #右手を開放する
    #左手も離す
    #初期状態へ
    alltarget.append({"waist_yaw_joint" :0.00,"waist_roll_joint" :0.00,"waist_pitch_joint" :-0.00,"left_shoulder_pitch_joint" :0.15,"left_shoulder_roll_joint" :0.42,"left_shoulder_yaw_joint" :-0.49,"left_elbow_joint" :1.14,"left_wrist_roll_joint" :-0.54,"left_wrist_pitch_joint" :0.11,"left_wrist_yaw_joint" :-0.21,"right_shoulder_pitch_joint" :0.14,"right_shoulder_roll_joint" :-0.24,"right_shoulder_yaw_joint" :-0.37,"right_elbow_joint" :1.25,"right_wrist_roll_joint" :-0.37,"right_wrist_pitch_joint" :0.14,"right_wrist_yaw_joint" :0.36})

@dataclass
class RecogData:
    gift_position: float = None
    bag_position: float = None
    pixel_average: float = None
    last_see_direction: float = None

@dataclass
class BaseRobotConfig:
    rotate_speed: float = 0.3
    walk_speed: float = 0.6
    rotate_speed_max: float = 0.5
    walk_speed_max: float = 1.2
    interval: float = 0.05
