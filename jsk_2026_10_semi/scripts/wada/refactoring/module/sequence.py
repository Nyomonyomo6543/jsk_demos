#!/usr/bin/env python3

import time
from .config import RobotStatus,ArmRobotConfig,StepType,SequenceStep
from enum import Enum, auto

class SequenceManager:
    def __init__(self, arm_controller, hand_controller,base_controller,show_log):
        show_log("StatusManagerを初期化します")
        self.show_log = show_log
        self.arm = arm_controller
        self.hand = hand_controller
        self.base = base_controller

        self.steps =[]

        show_log("StatusManagerの初期化が終了しました")
        self.index = 0
        self.started = False
        self.finished = False
        self.failed = False
        self.wait_until = 0.0
        
    def reset(self):
        self.index = 0
        self.started = False
        self.finished = False
        self.failed = False
        self.wait_until = 0.0

    def set_sequence(self, steps):
        if self.started:
            raise RuntimeError("実行中のシーケンスは変更できません")
        self.steps = list(steps)
        self.reset()

    def update(self):
        if self.finished or self.failed:
            return

        if self.index >= len(self.steps):
            self.finished = True
            self.show_log("腕系の運動はすべて終了しています")
            return

        step = self.steps[self.index]
        step_type = step[0]

        self.show_log(f"腕系のStatus:{step_type}")

        if step_type == StepType.WAIT:
            if not self.started:
                self.wait_until = time.monotonic() + step[1]
                self.started = True
            if time.monotonic() > self.wait_until:
                self.next_step()
            return

        if step_type == StepType.ARM:
            if not self.started:
                sent = self.arm.upper_body_callback(ArmRobotConfig.alltarget[step[1]])
                if sent:
                    self.started = True
                return
            if not self.arm.is_moving:
                if self.arm.last_success is True:
                    self.next_step()
                elif self.arm.last_success is False:
                    self.fail("アームの動きに失敗しました")
            return

        if step_type == StepType.HAND:
            side, action = step[1], step[2]

            if not self.started:
                sent = self.hand.timer_callback(side,action)
                if sent:
                    self.started = True
                return
            if not self.hand.is_moving[side]:
                if self.hand.last_success[side] is True:
                    self.next_step()
                elif self.hand.last_success[side] is False:
                    self.fail("ハンドの動きに失敗しました")

        if step_type == StepType.BASE:
            velocity = step[1]
            duration = step[2]
            if not self.started:
                self.wait_until = time.monotonic() + duration
                self.started = True
                self.show_log("Baseの移動を開始します", "info")
            if time.monotonic() >= self.wait_until:
                self.base.stop()
                self.next_step()
                return
            # 動作中は速度指令を繰り返し送信
            self.base.move(velocity, 0.0, 0.0, 0.0, 0.0, 0.0)
            return

    def next_step(self):
        self.index += 1
        self.started = False

    def fail(self, reason):
        self.base.stop()
        self.failed = True
        self.show_log(reason,"error")
