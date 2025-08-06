from ev3 import AbstractMoveModel

import cv2
import numpy as np
from ev3 import EV3, Motor, PlotterEnvironment


def clip(x, abs_max):
    if x > abs_max:
        return abs_max
    if x < -abs_max:
        return -abs_max
    return x


class SimpleMoveModel(AbstractMoveModel):
    def loop(self, current_x_angle: float, current_y_angle: float, target_x_angle: float, target_y_angle: float):
        gain = 10
        dx = (target_x_angle - current_x_angle) * gain
        dy = (target_y_angle - current_y_angle) * gain

        abs_dx = abs(dx)
        abs_dy = abs(dy)
        sgn_dx = 1 if dx >= 0 else -1
        sgn_dy = 1 if dy >= 0 else -1

        if abs_dx > abs_dy:
            abs_x_speed = 10
            abs_y_speed = abs_dy / abs_dx * abs_x_speed
        else:
            abs_y_speed = 10
            abs_x_speed = abs_dx / abs_dy * abs_y_speed

        x_speed = sgn_dx * abs_x_speed
        y_speed = sgn_dy * abs_y_speed

        self._ev3.get_motor(self._motor_x_port).set_speed(x_speed)
        self._ev3.get_motor(self._motor_y_port).set_speed(y_speed)


# 以下にcv2を使ったシミュレーション実行のコードを追加します
def run_simulation(commands, callback=None):
    # シミュレーションパラメータ（変更しない）
    dt = 0.01
    threshold = 0.1

    ev3 = EV3()
    ev3.add_motor('A', Motor())
    ev3.add_motor('B', Motor())
    x_ratio = 1.0
    y_ratio = 1.0
    env = PlotterEnvironment(
        ev3=ev3,
        motor_x_port='A',
        motor_y_port='B',
        x_ratio=x_ratio,
        y_ratio=y_ratio,
    )
    env.set_move_model(
        SimpleMoveModel(
            ev3=ev3,
            motor_x_port='A',
            motor_y_port='B',
            x_ratio=x_ratio,
            y_ratio=y_ratio,
        )
    )
    try:
        for cmd in commands:
            print(cmd)
            action = cmd[0]
            if action == 'down':
                env.command_down()
            elif action == 'up':
                env.command_up()
            elif action == 'move':
                _, x, y = cmd
                env.command_move(x, y)
                frame_count = 0
                while not env.is_at_target():
                    env.update(dt)
                    cx = ev3.get_motor('A').get_angle()
                    cy = ev3.get_motor('B').get_angle()
                    if abs(cx - env._target_x_angle) < threshold and abs(cy - env._target_y_angle) < threshold:
                        break

                    frame_count += 1
                    if callback is not None:
                        callback(env, frame_count)
    finally:
        cv2.imwrite('result.png', env.get_plot_result_with_pen())
    return env


def run_simulation_with_plot(commands, display_interval=5):
    def plot_callback(env, frame_count):
        if frame_count % display_interval == 0:
            cv2.imshow('Simulated Plot', env.get_plot_result_with_pen())
            cv2.waitKey(1)

    cv2.namedWindow('Simulated Plot')
    try:
        env = run_simulation(commands, callback=plot_callback)
    finally:
        # 完了後キー待ち・ウィンドウ破棄
        cv2.imshow('Simulated Plot', env.get_plot_result_with_pen())
        cv2.waitKey(0)
        cv2.destroyAllWindows()


if __name__ == '__main__':
    from planner import plan_commands_from_image
    cmds = plan_commands_from_image('test.bmp')
    # cmds = [
    #     ('move', 50, 100),
    #     ('down',),
    #     ('move', 100, 100),
    #     ('up',),
    # ]
    run_simulation_with_plot(cmds)
