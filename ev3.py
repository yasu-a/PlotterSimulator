import random
from abc import abstractmethod, ABC

import cv2
import numpy as np


class Motor:
    def __init__(self):
        self._current_angle = 0
        self._current_speed = 0

    def set_speed(self, speed: float) -> None:
        self._current_speed = speed

    def get_angle(self) -> float:
        return self._current_angle

    def update(self, dt: float) -> None:
        self._current_angle += self._current_speed * dt


class NoisyMotor(Motor):
    def __init__(self, noise_factor_angle: float):
        super().__init__()
        self._noise_factor_angle = noise_factor_angle

    def update(self, dt: float) -> None:
        super().update(dt)
        self._current_angle += random.gauss(0, self._noise_factor_angle)


class EV3:
    def __init__(self):
        self._motors = {}

    def add_motor(self, port: str, motor: Motor) -> None:
        self._motors[port] = motor

    def get_motor(self, port: str) -> Motor:
        assert port in self._motors, f"port {port} is not found"
        return self._motors[port]

    def update(self, dt: float) -> None:
        for motor in self._motors.values():
            motor.update(dt)


class AbstractMoveModel(ABC):
    def __init__(self, ev3: EV3, motor_x_port: str, motor_y_port: str, x_ratio: float,
                 y_ratio: float):
        self._ev3 = ev3
        self._motor_x_port = motor_x_port
        self._motor_y_port = motor_y_port
        self._x_ratio = x_ratio
        self._y_ratio = y_ratio

    @abstractmethod
    def loop(self, current_x_angle: float, current_y_angle: float, target_x_angle: float,
             target_y_angle: float):
        raise NotImplementedError()


class PlotterEnvironment:
    def __init__(self, ev3: EV3, motor_x_port: str, motor_y_port: str, x_ratio: float,
                 y_ratio: float) -> None:
        self._ev3 = ev3
        self._pen_state = "up"
        self._motor_x_port = motor_x_port
        self._motor_y_port = motor_y_port
        self._x_ratio = x_ratio  # angle / pixel
        self._y_ratio = y_ratio  # angle / pixel

        self._plot_result = np.zeros((420, 600), np.uint8)  # height, width

        self._move_model = None
        self._target_x_angle = 0
        self._target_y_angle = 0

    def set_move_model(self, move_model: AbstractMoveModel) -> None:
        self._move_model = move_model

    def command_up(self) -> None:
        self._pen_state = "up"

    def command_down(self) -> None:
        self._pen_state = "down"

    def command_move(self, x_pixel: int, y_pixel: int) -> None:
        self._target_x_angle = x_pixel * self._x_ratio
        self._target_y_angle = y_pixel * self._y_ratio

    def get_pen_xy(self) -> tuple[int, int]:
        x = self._ev3.get_motor(self._motor_x_port).get_angle() / self._x_ratio
        y = self._ev3.get_motor(self._motor_y_port).get_angle() / self._y_ratio
        return int(x + 0.5), int(y + 0.5)

    def update(self, dt: float) -> None:
        self._ev3.update(dt)
        self._move_model.loop(
            self._ev3.get_motor(self._motor_x_port).get_angle(),
            self._ev3.get_motor(self._motor_y_port).get_angle(),
            self._target_x_angle,
            self._target_y_angle,
        )
        if self._pen_state == "down":
            x, y = self.get_pen_xy()
            # 行(y)は高さ、列(x)は幅に対応
            if y < 0 or y >= self._plot_result.shape[0] or x < 0 or x >= self._plot_result.shape[1]:
                raise IndexError(
                    f"x: {x}, y: {y} is out of range: 0 <= y < {self._plot_result.shape[0]}, 0 <= x < {self._plot_result.shape[1]}")
            self._plot_result[y, x] = 255

    def is_at_target(self) -> bool:
        dx = abs(self._ev3.get_motor(self._motor_x_port).get_angle() - self._target_x_angle)
        dy = abs(self._ev3.get_motor(self._motor_y_port).get_angle() - self._target_y_angle)
        norm = np.sqrt(dx * dx + dy * dy)
        return norm < 0.1

    def get_plot_result(self) -> np.ndarray:
        return self._plot_result

    def get_plot_result_with_pen(self) -> np.ndarray:
        im_result = self._plot_result.copy()
        im_result = cv2.cvtColor(im_result, cv2.COLOR_GRAY2BGR)
        # ペンの位置を太い円＋白い縁で描画
        x, y = self.get_pen_xy()
        radius = 2  # ペンの太さ
        outline_radius = radius + 1  # 白い縁の太さ
        if self._pen_state == "down":
            # (x, y) を (列, 行) の順で指定
            cv2.circle(im_result, (x, y), outline_radius, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.circle(im_result, (x, y), radius, (0, 0, 255), -1, cv2.LINE_AA)
        if self._pen_state == "up":
            cv2.circle(im_result, (x, y), outline_radius, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.circle(im_result, (x, y), radius, (0, 255, 0), -1, cv2.LINE_AA)
        return im_result
