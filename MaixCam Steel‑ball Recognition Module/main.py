"""MaixCAM / MaixCAM-Pro 混合钢珠识别与 MSPM0G3507 / RET6 坐标发送。

识别顺序：
    Y：原图 YOLO26
    T：局部模板跟踪
    E：亮度归一化后的 YOLO26 复检
    G：低频全画面模板重定位

坐标约定：摆杆中间为 0，左负、右正（沿凹槽轴向厘米，不是图像欧氏距离）。

串口协议（兼容 26ds7.31-version2 / MSPM0 ParseXCoordinate）：
    检测到：X:<-300~300>\r\n
    丢失：  lost\r\n
    注意：帧内只能有 X 和数字，不能带 ",T:..."，否则下位机整帧丢弃。
    单位：-300~300 对应全杆 -12.5cm~+12.5cm；+5cm≈120，-5cm≈-120。

第三问目标切换由下位机 fun3 自己做，视觉只发当前球位 X。
本机 TASK3 状态机仅用于屏幕预览，默认关闭。

本版本没有 WebRTC/RTSP/JPEG 图传代码，也没有 camera.add_channel()。
本地屏幕可视化由 display.Display() + disp.show(frame) 完成。
"""

from maix import app, camera, display, err, image, nn, pinmap, sys, time, uart

from ball_position import (
    AdaptiveAlphaBetaFilter,
    axis_point,
    position_from_pixel,
    validate_calibration,
)
from hybrid_tracker import HybridBallTracker


# =====================================================================
# 功能开关
# =====================================================================

DEBUG_LOG = False
DRAW_DEBUG = True
SHOW_FPS = True
LOCAL_DISPLAY_ENABLE = True

# True -> dual_buff=False，检测结果对应当前传入帧，适合闭环控制。
LOW_LATENCY_MODE = True

LENS_CORR_ENABLE = False
LENS_CORR_STRENGTH = 0.6


# =====================================================================
# 摆杆标定：中心为 0，左负、右正
# =====================================================================

AXIS_SIDE_MARGIN_PX = 5
AXIS_VERTICAL_OFFSET_PX = 0

ROD_LENGTH_CM = 25.0
AXIS_START_CM = -ROD_LENGTH_CM * 0.5
AXIS_END_CM = ROD_LENGTH_CM * 0.5


# =====================================================================
# 第三问：O -> +5cm -> -5cm
# =====================================================================

# True：本机生成 ±5cm 目标并与球位一并下发；False：目标固定为 0（第五问中心稳定）。
TASK3_ENABLE = True

TASK3_PLUS_CM = 5.0
TASK3_MINUS_CM = -5.0

# 判定“到达”后切下一目标；题目 ±5cm 允许误差 1cm，这里用略紧一点避免过早折返。
TASK3_ARRIVE_CM = 0.8
TASK3_ARRIVE_HOLD_MS = 80

# 启动时球需先靠近中心，避免上电瞬间目标直接跳到 +5。
TASK3_START_NEAR_ZERO_CM = 1.5
TASK3_START_HOLD_MS = 200


# =====================================================================
# MSPM0G3507 / RET6 UART 协议
# =====================================================================

UART_ENABLE = True
UART_DEVICE = "/dev/ttyS1"
UART_BAUD = 115200
UART_TX_PIN = "A19"
UART_RX_PIN = "A18"
UART_TX_FUNCTION = "UART1_TX"
UART_RX_FUNCTION = "UART1_RX"

# 屏幕厘米值保留 3 位小数。
POSITION_SCALE = 1000.0

# 发送给下位机的整数范围：对应 AXIS_START_CM ~ AXIS_END_CM。
UART_POSITION_MIN = -300
UART_POSITION_MAX = 300


def debug_print(message):
    if DEBUG_LOG:
        print(message)


def init_position_uart():
    """初始化 MaixCAM UART1：A19(TX)、A18(RX)。"""

    if not UART_ENABLE:
        return None

    err.check_raise(
        pinmap.set_pin_function(UART_TX_PIN, UART_TX_FUNCTION),
        "failed to map UART TX pin",
    )
    err.check_raise(
        pinmap.set_pin_function(UART_RX_PIN, UART_RX_FUNCTION),
        "failed to map UART RX pin",
    )
    return uart.UART(UART_DEVICE, UART_BAUD)


def quantize_position_cm(position_cm):
    """把厘米位置量化到 0.001 cm，用于三位小数显示。"""

    position_q = int(round(position_cm * POSITION_SCALE))
    return max(-32768, min(32767, position_q))


def map_cm_to_uart_position(position_cm):
    """把轴向厘米位置映射到 -300~300。"""

    span_cm = AXIS_END_CM - AXIS_START_CM
    if span_cm == 0:
        return 0
    ratio = (position_cm - AXIS_START_CM) / span_cm
    clamped_ratio = max(0.0, min(1.0, ratio))
    return int(
        round(
            UART_POSITION_MIN
            + clamped_ratio * (UART_POSITION_MAX - UART_POSITION_MIN)
        )
    )


def map_axis_ratio_to_uart_position(axis_ratio):
    """把轴向比例 0~1 映射到 -300~300。"""

    clamped_ratio = max(0.0, min(1.0, axis_ratio))
    return int(
        round(
            UART_POSITION_MIN
            + clamped_ratio * (UART_POSITION_MAX - UART_POSITION_MIN)
        )
    )


def send_position_packet(serial_dev, ball_uart, target_uart):
    """发送球绝对位置 + 目标绝对位置：X:<球>,T:<目标>\\r\\n。"""

    if serial_dev is not None:
        serial_dev.write_str(
            "X:{},T:{}\r\n".format(int(ball_uart), int(target_uart))
        )


def send_lost_packet(serial_dev):
    """丢失：lost\\r\\n。"""

    if serial_dev is not None:
        serial_dev.write_str("lost\r\n")


class Task3TargetPlanner:
    """第三问目标规划：中心确认后 +5cm，到达后折返到 -5cm 并保持。"""

    STATE_WAIT_CENTER = "WAIT"
    STATE_TO_PLUS = "P5"
    STATE_TO_MINUS = "M5"
    STATE_DONE = "DONE"

    def __init__(self):
        self.enabled = TASK3_ENABLE
        self.state = self.STATE_WAIT_CENTER
        self.target_cm = 0.0
        self._near_since_ms = None
        self._arrive_since_ms = None

    def reset(self):
        self.state = self.STATE_WAIT_CENTER
        self.target_cm = 0.0
        self._near_since_ms = None
        self._arrive_since_ms = None

    def update(self, ball_cm, now_ms):
        if not self.enabled:
            self.target_cm = 0.0
            self.state = self.STATE_DONE
            return self.target_cm, self.state

        if self.state == self.STATE_WAIT_CENTER:
            self.target_cm = 0.0
            if abs(ball_cm) <= TASK3_START_NEAR_ZERO_CM:
                if self._near_since_ms is None:
                    self._near_since_ms = now_ms
                elif now_ms - self._near_since_ms >= TASK3_START_HOLD_MS:
                    self.state = self.STATE_TO_PLUS
                    self.target_cm = TASK3_PLUS_CM
                    self._arrive_since_ms = None
            else:
                self._near_since_ms = None
            return self.target_cm, self.state

        if self.state == self.STATE_TO_PLUS:
            self.target_cm = TASK3_PLUS_CM
            if abs(ball_cm - self.target_cm) <= TASK3_ARRIVE_CM:
                if self._arrive_since_ms is None:
                    self._arrive_since_ms = now_ms
                elif now_ms - self._arrive_since_ms >= TASK3_ARRIVE_HOLD_MS:
                    self.state = self.STATE_TO_MINUS
                    self.target_cm = TASK3_MINUS_CM
                    self._arrive_since_ms = None
            else:
                self._arrive_since_ms = None
            return self.target_cm, self.state

        # TO_MINUS / DONE：目标保持 -5cm，供下位机继续稳球。
        self.target_cm = TASK3_MINUS_CM
        if abs(ball_cm - self.target_cm) <= TASK3_ARRIVE_CM:
            if self._arrive_since_ms is None:
                self._arrive_since_ms = now_ms
            elif now_ms - self._arrive_since_ms >= TASK3_ARRIVE_HOLD_MS:
                self.state = self.STATE_DONE
        else:
            self._arrive_since_ms = None
            if self.state != self.STATE_DONE:
                self.state = self.STATE_TO_MINUS
        return self.target_cm, self.state


# =====================================================================
# 模型
# =====================================================================

MAIXCAM_MODEL_PATH = (
    "models/yolo26_all_maixcam_yolo26_480_160/yolo26_all.mud"
)


def model_path_for_device(device_name):
    """当前目录只包含 MaixCAM / MaixCAM-Pro 的 480x160 模型。"""

    normalized = device_name.strip().lower()
    if normalized in ("maixcam", "maixcam-pro", "maixcam_pro"):
        return MAIXCAM_MODEL_PATH
    if normalized == "maixcam2":
        raise ValueError(
            "MaixCAM2 model is not present in this project; "
            "please add its model and path first"
        )
    raise ValueError("unsupported device: {}".format(device_name))


model_path = model_path_for_device(sys.device_name())
detector = nn.YOLO26(
    model=model_path,
    dual_buff=not LOW_LATENCY_MODE,
)

FRAME_WIDTH = detector.input_width()
FRAME_HEIGHT = detector.input_height()

axis_y = FRAME_HEIGHT // 2 + AXIS_VERTICAL_OFFSET_PX
AXIS_START_PX = (AXIS_SIDE_MARGIN_PX, axis_y)
AXIS_END_PX = (FRAME_WIDTH - AXIS_SIDE_MARGIN_PX, axis_y)

validate_calibration(
    AXIS_START_PX,
    AXIS_END_PX,
    AXIS_START_CM,
    AXIS_END_CM,
    FRAME_WIDTH,
    FRAME_HEIGHT,
)


# =====================================================================
# 摄像头、屏幕、串口、跟踪器
#
# 注意：这里没有 WebRTC、RTSP、JPEG、camera.add_channel()。
# =====================================================================

cam = camera.Camera(FRAME_WIDTH, FRAME_HEIGHT, detector.input_format())
disp = display.Display() if LOCAL_DISPLAY_ENABLE else None
position_uart = init_position_uart()
tracker = HybridBallTracker(detector, FRAME_WIDTH, FRAME_HEIGHT)
position_filter = AdaptiveAlphaBetaFilter()
task3_planner = Task3TargetPlanner()


# =====================================================================
# 可视化颜色
# =====================================================================

AXIS_COLOR = image.Color.from_rgb(0, 220, 255)
ZERO_COLOR = image.Color.from_rgb(255, 220, 0)
PANEL_COLOR = image.Color.from_rgb(0, 0, 0)
PROJECTION_COLOR = image.Color.from_rgb(255, 220, 0)

SOURCE_COLORS = {
    "Y": image.COLOR_GREEN,                  # 原图 YOLO
    "T": image.Color.from_rgb(255, 220, 0), # 局部模板
    "E": image.Color.from_rgb(0, 220, 255), # 增强图 YOLO
    "G": image.Color.from_rgb(255, 140, 0), # 全画面模板
}


def draw_calibration_axis(frame):
    """绘制摆杆轴、两端标定点和中间 0 点。"""

    frame.draw_line(
        AXIS_START_PX[0],
        AXIS_START_PX[1],
        AXIS_END_PX[0],
        AXIS_END_PX[1],
        AXIS_COLOR,
        2,
    )
    frame.draw_cross(
        AXIS_START_PX[0], AXIS_START_PX[1], AXIS_COLOR, 7, 2
    )
    frame.draw_cross(
        AXIS_END_PX[0], AXIS_END_PX[1], AXIS_COLOR, 7, 2
    )

    zero_x, zero_y = axis_point(0.5, AXIS_START_PX, AXIS_END_PX)
    zero_x = int(round(zero_x))
    zero_y = int(round(zero_y))
    frame.draw_circle(zero_x, zero_y, 4, ZERO_COLOR, -1)
    frame.draw_cross(zero_x, zero_y, ZERO_COLOR, 8, 2)
    frame.draw_string(
        zero_x + 7,
        zero_y - 18,
        "0",
        color=ZERO_COLOR,
        scale=0.9,
        thickness=1,
    )


def draw_fps(frame, loop_cost_ms):
    if not SHOW_FPS:
        return

    fps = 0 if loop_cost_ms <= 0 else int(1000 / loop_cost_ms)
    text = "FPS:{}".format(fps)
    text_width = image.string_size(text, scale=1.0, thickness=1).width()
    frame.draw_string(
        FRAME_WIDTH - text_width - 5,
        5,
        text,
        color=image.COLOR_GREEN,
        scale=1.0,
        thickness=1,
    )


def draw_target_marker(frame, target_cm):
    """在标定轴上画出当前目标点。"""

    span_cm = AXIS_END_CM - AXIS_START_CM
    if span_cm == 0:
        return
    ratio = (target_cm - AXIS_START_CM) / span_cm
    tx, ty = axis_point(ratio, AXIS_START_PX, AXIS_END_PX)
    tx = int(round(tx))
    ty = int(round(ty))
    target_color = image.Color.from_rgb(255, 80, 80)
    frame.draw_circle(tx, ty, 5, target_color, -1)
    frame.draw_cross(tx, ty, target_color, 8, 2)


def draw_detected_result(
    frame,
    ball,
    debug,
    filtered_x,
    filtered_y,
    projected_x,
    projected_y,
    shown_position_cm,
    target_cm,
    task_state,
    ball_uart,
    target_uart,
    detect_cost_ms,
):
    """绘制检测框、球位/目标/误差和 Y/T/E/G 调试信息。"""

    source = ball["source"]
    box_color = SOURCE_COLORS.get(source, image.COLOR_GREEN)
    error_cm = shown_position_cm - target_cm

    draw_x = max(0, int(ball["x"]))
    draw_y = max(0, int(ball["y"]))
    draw_w = max(1, min(FRAME_WIDTH - draw_x, int(ball["w"])))
    draw_h = max(1, min(FRAME_HEIGHT - draw_y, int(ball["h"])))

    frame.draw_rect(draw_x, draw_y, draw_w, draw_h, box_color, 2)
    frame.draw_cross(
        int(round(filtered_x)), int(round(filtered_y)), box_color, 9, 2
    )
    frame.draw_cross(
        int(round(projected_x)),
        int(round(projected_y)),
        PROJECTION_COLOR,
        6,
        2,
    )
    draw_target_marker(frame, target_cm)

    # 顶部：球位厘米 + 目标/状态 + 串口 X/T。
    frame.draw_string(
        8,
        2,
        "B{:+.2f} T{:+.1f} E{:+.2f} {}".format(
            shown_position_cm, target_cm, error_cm, source
        ),
        color=image.COLOR_WHITE,
        scale=1.0,
        thickness=2,
    )
    frame.draw_string(
        8,
        22,
        "X:{} T:{} {}".format(ball_uart, target_uart, task_state),
        color=image.COLOR_WHITE,
        scale=0.95,
        thickness=1,
    )

    if DRAW_DEBUG:
        debug_text = "{} Q{:.2f} Y{} T{:.2f} {}ms".format(
            source,
            ball["score"],
            debug["raw_objects"],
            debug["template_score"],
            detect_cost_ms,
        )
        text_y = min(FRAME_HEIGHT - 16, draw_y + draw_h + 2)
        text_x = max(0, min(draw_x, FRAME_WIDTH - 205))
        frame.draw_string(
            text_x,
            text_y,
            debug_text,
            color=box_color,
            scale=0.75,
            thickness=1,
        )


def draw_lost_result(frame, debug, detect_cost_ms):
    frame.draw_string(
        8,
        5,
        "BALL LOST",
        color=image.COLOR_RED,
        scale=1.25,
        thickness=2,
    )

    if DRAW_DEBUG:
        debug_text = "Y{} E{} T{:.2f} G{:.2f} {}ms".format(
            debug["raw_objects"],
            debug["enhanced_objects"],
            debug["template_score"],
            debug["global_template_score"],
            detect_cost_ms,
        )
        frame.draw_string(
            8,
            42,
            debug_text,
            color=image.Color.from_rgb(255, 170, 0),
            scale=0.75,
            thickness=1,
        )


print(
    "Hybrid detector MSPM0 task3 v1.1: {}x{}, model={}".format(
        FRAME_WIDTH,
        FRAME_HEIGHT,
        model_path,
    )
)
print("UART: {} @ {}, TX={}, RX={}".format(
    UART_DEVICE, UART_BAUD, UART_TX_PIN, UART_RX_PIN
))
print(
    "Protocol: X:<ball>,T:<target>  unit=-300..300  "
    "(+5cm=120, -5cm=-120); lost"
)
print(
    "Task3: {}  sequence O -> {:+.1f}cm -> {:+.1f}cm".format(
        "ON" if TASK3_ENABLE else "OFF(target=0)",
        TASK3_PLUS_CM,
        TASK3_MINUS_CM,
    )
)
print("Network video streaming: OFF")


# =====================================================================
# 主循环
# =====================================================================

last_loop_ms = time.ticks_ms()

while not app.need_exit():
    loop_start_ms = time.ticks_ms()
    loop_cost_ms = loop_start_ms - last_loop_ms
    last_loop_ms = loop_start_ms

    frame = cam.read()
    if LENS_CORR_ENABLE:
        frame = frame.lens_corr(strength=LENS_CORR_STRENGTH)

    detect_start_ms = time.ticks_ms()
    now_ms = time.ticks_ms()
    ball, debug = tracker.process(frame, now_ms)
    detect_cost_ms = time.ticks_ms() - detect_start_ms

    if LOCAL_DISPLAY_ENABLE:
        draw_calibration_axis(frame)
        # 46 px 高度可容纳坐标两行；不会影响实际识别，因为检测已完成。
        frame.draw_rect(0, 0, FRAME_WIDTH, 46, PANEL_COLOR, -1)

    if ball is not None:
        filtered_x, filtered_y = position_filter.update(
            ball["cx"], ball["cy"], now_ms
        )

        position_cm, axis_ratio, _axis_distance = position_from_pixel(
            (filtered_x, filtered_y),
            AXIS_START_PX,
            AXIS_END_PX,
            AXIS_START_CM,
            AXIS_END_CM,
        )
        projected_x, projected_y = axis_point(
            axis_ratio, AXIS_START_PX, AXIS_END_PX
        )

        # 屏幕厘米坐标保持三位小数。
        position_q = quantize_position_cm(position_cm)
        shown_position_cm = position_q / POSITION_SCALE

        # 第三问：本机算目标 ±5cm；下位机用 E=X-T 做有符号位置闭环。
        target_cm, task_state = task3_planner.update(shown_position_cm, now_ms)
        ball_uart = map_axis_ratio_to_uart_position(axis_ratio)
        target_uart = map_cm_to_uart_position(target_cm)
        send_position_packet(position_uart, ball_uart, target_uart)

        if LOCAL_DISPLAY_ENABLE:
            draw_detected_result(
                frame,
                ball,
                debug,
                filtered_x,
                filtered_y,
                projected_x,
                projected_y,
                shown_position_cm,
                target_cm,
                task_state,
                ball_uart,
                target_uart,
                detect_cost_ms,
            )
    else:
        position_filter.mark_missing(now_ms)
        send_lost_packet(position_uart)

        if LOCAL_DISPLAY_ENABLE:
            draw_lost_result(frame, debug, detect_cost_ms)

    debug_print(
        "source={} detect={}ms loop={}ms".format(
            debug["source"], detect_cost_ms, loop_cost_ms
        )
    )

    if LOCAL_DISPLAY_ENABLE:
        draw_fps(frame, loop_cost_ms)
        disp.show(frame)