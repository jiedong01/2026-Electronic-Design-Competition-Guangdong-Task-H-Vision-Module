"""钢珠像素位置换算和低延时 Alpha-Beta 滤波。

本文件不依赖 MaixPy 硬件 API，可以单独在电脑上测试几何换算。
坐标约定由 main.py 传入：摆杆中点为 0，左侧为负，右侧为正。
"""

import math


def project_onto_axis(point, axis_start, axis_end):
    """把图像点投影到标定轴线上。

    返回：
        ratio: 轴向比例，0 对应起点，1 对应终点。
        distance: 点到轴线的垂直像素距离。
    """

    px, py = point
    x0, y0 = axis_start
    x1, y1 = axis_end

    dx = x1 - x0
    dy = y1 - y0
    length_squared = dx * dx + dy * dy
    if length_squared <= 0:
        raise ValueError("calibration endpoints must be different")

    ratio = ((px - x0) * dx + (py - y0) * dy) / float(length_squared)
    projected_x = x0 + ratio * dx
    projected_y = y0 + ratio * dy
    distance = math.hypot(px - projected_x, py - projected_y)
    return ratio, distance


def axis_point(ratio, axis_start, axis_end):
    """根据轴向比例返回轴线上的像素坐标。"""

    x0, y0 = axis_start
    x1, y1 = axis_end
    return (
        x0 + ratio * (x1 - x0),
        y0 + ratio * (y1 - y0),
    )


def position_from_pixel(
    point,
    axis_start,
    axis_end,
    start_position_cm,
    end_position_cm,
):
    """把钢珠图像中心换算成沿摆杆方向的厘米位置。"""

    if start_position_cm == end_position_cm:
        raise ValueError("physical calibration positions must be different")

    ratio, distance = project_onto_axis(point, axis_start, axis_end)
    position_cm = start_position_cm + ratio * (
        end_position_cm - start_position_cm
    )
    return position_cm, ratio, distance


def select_tracking_candidate(
    objects,
    axis_start,
    axis_end,
    predicted_point=None,
    max_axis_distance_px=24.0,
    max_track_error_px=48.0,
):
    """从 YOLO 候选中选择最接近标定轴和预测位置的目标。

    当前混合跟踪器有自己的时序候选选择逻辑，本函数保留用于兼容原项目，
    也便于后续需要严格限制目标必须靠近摆杆轴线时直接使用。
    """

    best_object = None
    best_quality = None

    for obj in objects:
        center_x = obj.x + obj.w * 0.5
        center_y = obj.y + obj.h * 0.5
        axis_ratio, axis_distance = project_onto_axis(
            (center_x, center_y), axis_start, axis_end
        )

        if (
            axis_ratio < 0.0
            or axis_ratio > 1.0
            or axis_distance > max_axis_distance_px
        ):
            continue

        track_error = 0.0
        if predicted_point is not None:
            track_error = math.hypot(
                center_x - predicted_point[0],
                center_y - predicted_point[1],
            )
            if track_error > max_track_error_px:
                continue

        quality = obj.score - track_error / max_track_error_px * 0.15
        if best_quality is None or quality > best_quality:
            best_object = obj
            best_quality = quality

    return best_object


class AdaptiveAlphaBetaFilter:
    """带速度估计的自适应位置滤波器。

    误差较小时使用较低 alpha/beta，降低抖动；误差较大时自动提高参数，
    减少快速运动时的跟随延迟。vx/vy 的单位是 pixel/s。
    """

    def __init__(
        self,
        alpha_slow=0.20,
        alpha_fast=0.95,
        beta_slow=0.01,
        beta_fast=0.12,
        fast_error_px=10.0,
        reset_ms=250,
    ):
        self.alpha_slow = alpha_slow
        self.alpha_fast = alpha_fast
        self.beta_slow = beta_slow
        self.beta_fast = beta_fast
        self.fast_error_px = fast_error_px
        self.reset_ms = reset_ms
        self.reset()

    def reset(self):
        self.x = None
        self.y = None
        self.vx = 0.0
        self.vy = 0.0
        self.last_ms = None

    def predict(self, now_ms, max_age_ms=80):
        """返回短时间预测位置；轨迹过旧时返回 None。"""

        if (
            self.x is None
            or self.last_ms is None
            or now_ms - self.last_ms > max_age_ms
        ):
            return None

        dt = max(0.005, min(0.100, (now_ms - self.last_ms) * 0.001))
        return self.x + self.vx * dt, self.y + self.vy * dt

    def update(self, measured_x, measured_y, now_ms):
        if self.x is None:
            self.x = float(measured_x)
            self.y = float(measured_y)
            self.last_ms = now_ms
            return self.x, self.y

        dt = max(0.005, min(0.100, (now_ms - self.last_ms) * 0.001))

        predicted_x = self.x + self.vx * dt
        predicted_y = self.y + self.vy * dt
        error_x = measured_x - predicted_x
        error_y = measured_y - predicted_y
        error = math.hypot(error_x, error_y)

        motion = min(1.0, error / self.fast_error_px) ** 2
        alpha = self.alpha_slow + (
            self.alpha_fast - self.alpha_slow
        ) * motion
        beta = self.beta_slow + (
            self.beta_fast - self.beta_slow
        ) * motion

        self.x = predicted_x + alpha * error_x
        self.y = predicted_y + alpha * error_y
        self.vx += beta * error_x / dt
        self.vy += beta * error_y / dt
        self.last_ms = now_ms
        return self.x, self.y

    def mark_missing(self, now_ms):
        """短暂丢帧时保留速度；超时后再彻底重置。"""

        if (
            self.last_ms is not None
            and now_ms - self.last_ms >= self.reset_ms
        ):
            self.reset()


def validate_calibration(
    axis_start,
    axis_end,
    start_position_cm,
    end_position_cm,
    width,
    height,
):
    """检查图像尺寸、标定点和物理坐标是否合法。"""

    if width <= 0 or height <= 0:
        raise ValueError("image dimensions must be positive")

    for name, point in (("start", axis_start), ("end", axis_end)):
        if not (0 <= point[0] < width and 0 <= point[1] < height):
            raise ValueError(
                "{} calibration point is outside the image".format(name)
            )

    # 同时检查两个像素端点、两个物理端点是否互不相同。
    position_from_pixel(
        axis_start,
        axis_start,
        axis_end,
        start_position_cm,
        end_position_cm,
    )