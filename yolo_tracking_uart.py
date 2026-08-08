# -*- coding: utf-8 -*-
"""
===============================================================================
脚本名称: 17.yolo_tracking_uart.py
Script Name: 17.yolo_tracking_uart.py

功能说明 / Description:
    目标检测 + 追踪 + 模式切换 + 串口偏差输出

    【核心功能】
    1. YOLOv8 目标检测（仅检测屏幕中间 1/3 区域，用绿线标出）
    2. 按键切换模式: Mode:1（检测校准）↔ Mode:2（追踪）
    3. Mode:1 - 倒计时标定 → 锁定目标 → 记录起始点
    4. Mode:2 - 追踪目标 → 实时计算与起始点的偏差 → 串口输出
    5. 串口终端同时显示即将发送的数据

    【串口数据帧格式】（与 16 号脚本兼容）
        使用功能 ID=14，复用协议结构：
        $<len>,14,0,1,<cx>,<cy>,<dx>,<dy>,<conf>,<state>#
        其中:
        cx, cy = 目标中心当前坐标
        dx, dy = 与起始点的偏差
        conf   = 置信度 (0-100)
        state  = "init"(标定中) / "track"(追踪中) / "lost"(丢失)

    【按键说明】
        使用 ybUtils.YbKey，每次按下切换模式。
        模式显示在屏幕左上角。

    【UART 优化说明】
        使用官方 ybUtils.YbUart 库替代自定义 YbUart 类。
        官方库已正确处理 FPIOA 引脚配置(TX=GPIO9, RX=GPIO10)，
        且支持 read() 方法，更稳定可靠。

===============================================================================
"""

import os
import gc
import sys
import time
import nncase_runtime as nn
import ulab.numpy as np
import image
import aidemo

from media.sensor import Sensor
from media.display import Display
from media.media import MediaManager
from libs.PipeLine import PipeLine, ScopedTiming
from libs.AIBase import AIBase
from libs.AI2D import Ai2d
from libs.Utils import *

# ---- ALIGN_UP 工具函数（后备定义，某些 CanMV 版本中 libs.Utils 可能不包含此函数）----
def ALIGN_UP(x, align):
    """向上对齐到 align 的整数倍（如 ALIGN_UP(123, 16) = 128）"""
    return ((x + align - 1) // align) * align


# ---- 按键库 ----
# ---- 官方 UART 库 + 按键库 ----
# YbUart: Yahboom 官方库，内部正确处理 FPIOA 配置(UART1: TX=GPIO9, RX=GPIO10)，
#         在这块板子上被反复验证稳定可用，比手动 set_function 更可靠。
# YbKey:  官方按键库
from ybUtils.YbUart import YbUart
from ybUtils.YbKey import YbKey


# ---- 极简协议类（只传水平偏差 dx）----
# 帧格式: $<len>,16,<dx>#
#   dx = 球心与目标位置的水平偏差(像素)，正=偏右，负=偏左
#   每帧仅 ~10 字节，115200bps 下传输约 0.1ms
class YbProtocol:
    """极简追踪协议：只发送水平偏差 dx"""
    PTO_HEAD = 0x24   # '$'
    PTO_TAIL = 0x23   # '#'
    PTO_FUNC_ID = 16   # 追踪偏差功能 ID

    @staticmethod
    def get_tracking_deviation(dx):
        """构建追踪偏差数据帧"""
        payload = f"{YbProtocol.PTO_FUNC_ID},{dx}"
        est = 1 + 2 + 1 + len(payload) + 1
        total_len = 1 + len(str(est)) + 1 + len(payload) + 1
        if len(str(total_len)) != len(str(est)):
            total_len = 1 + len(str(total_len)) + 1 + len(payload) + 1
        frame = f"${total_len},{payload}#"
        return frame.encode('utf-8')


# ============================================================================
#  模块级全局变量（供 _update_tracked_position / _do_tracking 使用）
# ============================================================================
tracked_cx = 0       # 当前追踪中心 x
tracked_cy = 0       # 当前追踪中心 y
is_tracking = False  # 是否正在追踪

# Mode:2 步进序列状态
mode2_target_index = 0
mode2_settle_count = 0
mode2_done = False
mode2_current_target_x = 0
mode2_step_phase = 0
_mode2_stable_since = 0   # 稳定模式开始时间戳，0=未进入稳定


# ============================================================================
#  全局常量配置
# ============================================================================

KMODEL_PATH = "/data/best.kmodel"          # 模型路径（与16号相同）
LABELS      = ["iron_ball"]                # 类别名称
RGB888P_SIZE = [224, 224]                  # 模型输入尺寸
CONFIDENCE_THRESHOLD = 0.5                 # 置信度阈值
NMS_THRESHOLD = 0.4                        # NMS 阈值
MAX_BOXES_NUM = 50                         # 最大检测框数

DISPLAY_MODE = "lcd"
if DISPLAY_MODE == "hdmi":
    DISPLAY_SIZE = [1920, 1080]
else:
    DISPLAY_SIZE = [640, 480]

UART_BAUDRATE = 115200                     # 串口波特率
FONT_SIZE = 24                             # 字体大小
TEXT_COLOR = (255, 255, 255)               # 文字颜色（白）

# 追踪参数
CALIBRATION_SECONDS = 8                    # 标定倒计时秒数（与08一致）

# 【Mode:2 目标步进序列】相对起始位置的水平目标像素偏移列表
# ★ 目标点: +130（右）和 -130（左），到达后立即切换
MODE2_TARGETS = [290, -145]              # ←←← 目标点（像素偏移）

# 稳定判定参数
SETTLE_FRAMES = 5                        # 连续N帧满足到达条件即切换
STABLE_DX_PX = 200                        # 到达判定：|dx| <= 25 视为已到达目标

# 上方 1/2 区域（横向：屏幕高度上方 1/2）
REGION_START = 0                          # 区域上边界 y（屏幕顶部）
REGION_END   = DISPLAY_SIZE[1] // 2       # 区域下边界 y（屏幕高度 1/2 处）
REGION_COLOR = (0, 255, 0)                 # 区域分界线颜色（绿）


# ============================================================================
#  YOLOv8 检测器（与16号相同）
# ============================================================================

class YOLOv8Detector(AIBase):
    """YOLOv8 目标检测器"""

    def __init__(self, kmodel_path, labels, model_input_size, max_boxes_num,
                 confidence_threshold=0.5, nms_threshold=0.2,
                 rgb888p_size=[224, 224], display_size=[640, 480],
                 debug_mode=0):
        super().__init__(kmodel_path, model_input_size, rgb888p_size, debug_mode)
        self.kmodel_path = kmodel_path
        self.labels = labels
        self.model_input_size = model_input_size
        self.confidence_threshold = confidence_threshold
        self.nms_threshold = nms_threshold
        self.max_boxes_num = max_boxes_num
        self.rgb888p_size = [ALIGN_UP(rgb888p_size[0], 16), rgb888p_size[1]]
        self.display_size = [ALIGN_UP(display_size[0], 16), display_size[1]]
        self.debug_mode = debug_mode
        self.color_palette = get_colors(len(self.labels))

        self.ai2d = Ai2d(debug_mode)
        self.ai2d.set_ai2d_dtype(
            nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT,
            np.uint8, np.uint8
        )

    def config_preprocess(self, input_image_size=None):
        with ScopedTiming("set preprocess config", self.debug_mode > 0):
            ai2d_input_size = input_image_size if input_image_size else self.rgb888p_size
            top, bottom, left, right, self.scale = letterbox_pad_param(
                self.rgb888p_size, self.model_input_size
            )
            self.ai2d.pad([0, 0, 0, 0, top, bottom, left, right],
                          0, [128, 128, 128])
            self.ai2d.resize(
                nn.interp_method.tf_bilinear,
                nn.interp_mode.half_pixel
            )
            self.ai2d.build(
                [1, 3, ai2d_input_size[1], ai2d_input_size[0]],
                [1, 3, self.model_input_size[1], self.model_input_size[0]]
            )

    def preprocess(self, input_np):
        with ScopedTiming("preprocess", self.debug_mode > 0):
            return [nn.from_numpy(input_np)]

    def postprocess(self, results):
        with ScopedTiming("postprocess", self.debug_mode > 0):
            new_result = results[0][0].transpose()
            det_res = aidemo.yolov8_det_postprocess(
                new_result.copy(),
                [self.rgb888p_size[1], self.rgb888p_size[0]],
                [self.model_input_size[1], self.model_input_size[0]],
                [self.display_size[1], self.display_size[0]],
                len(self.labels),
                self.confidence_threshold,
                self.nms_threshold,
                self.max_boxes_num
            )
            return det_res


# ============================================================================
#  主程序
# ============================================================================

def main():
    """主函数"""

    # ---------- 1. 初始化 PipeLine（摄像头+显示）----------
    # 摄像头/显示驱动初始化时可能重配 FPIOA 引脚，先初始化避免冲突
    print("[INFO] 初始化 PipeLine...")
    pl = PipeLine(
        rgb888p_size=RGB888P_SIZE,
        display_size=DISPLAY_SIZE,
        display_mode=DISPLAY_MODE
    )
    pl.create()

    # ---------- 2. 初始化按键 ----------
    print("[INFO] 初始化按键...")
    key = YbKey()

    # ---------- 3. 初始化串口（官方 YbUart: UART1, TX=GPIO9, RX=GPIO10）----------
    # 官方库内部处理 FPIOA，构造时自动打开，无需 open()
    print("[INFO] 初始化串口...")
    uart = YbUart(baudrate=UART_BAUDRATE)
    pto = YbProtocol()

    # ---------- 4. 初始化 YOLOv8 检测器 ----------
    print(f"[INFO] 加载模型: {KMODEL_PATH}")
    detector = YOLOv8Detector(
        kmodel_path=KMODEL_PATH,
        labels=LABELS,
        model_input_size=RGB888P_SIZE,
        max_boxes_num=MAX_BOXES_NUM,
        confidence_threshold=CONFIDENCE_THRESHOLD,
        nms_threshold=NMS_THRESHOLD,
        rgb888p_size=RGB888P_SIZE,
        display_size=DISPLAY_SIZE,
        debug_mode=0
    )
    detector.config_preprocess()
    print("[INFO] 启动成功！")

    # ---------- 5. 状态变量 ----------
    display_mode = 1              # 屏幕显示的 Mode 编号
    last_key_state = False        # 上次按键状态

    # 标定
    calib_start_time = 0
    is_calibrating = False
    calibration_done = False
    start_cx = 0                  # 起始点（标定后确定）
    start_cy = 0

    # 追踪
    global tracked_cx, tracked_cy, is_tracking
    tracked_cx = 0
    tracked_cy = 0
    is_tracking = False

    # 【Mode:2 步进序列】状态
    global mode2_target_index, mode2_settle_count, mode2_done
    global mode2_current_target_x, mode2_step_phase, _mode2_stable_since
    mode2_target_index = 0
    mode2_settle_count = 0
    mode2_done = False
    mode2_current_target_x = 0
    mode2_step_phase = 0
    _mode2_stable_since = 0

    # ---------- 6. 主循环 ----------
    try:
        while True:
            with ScopedTiming("total", 0):
                # ===== 1. 按键（仅切换显示）=====
                key_pressed = key.is_pressed()
                if key_pressed and not last_key_state:
                    display_mode = 2 if display_mode == 1 else 1
                    print(f"[KEY] Mode:{display_mode}")
                    if display_mode == 2:
                        # 进入 Mode:2 时初始化步进序列
                        mode2_target_index = 0
                        mode2_settle_count = 0
                        mode2_done = False
                        mode2_step_phase = 0
                        if len(MODE2_TARGETS) > 0:
                            mode2_current_target_x = start_cx + MODE2_TARGETS[0]
                            print(f"[MODE2] 步骤 1: 目标={MODE2_TARGETS[0]}px, 绝对={mode2_current_target_x}")
                        else:
                            mode2_done = True
                last_key_state = key_pressed

                # ===== 2. 获取帧 & 推理 =====
                img = pl.get_frame()
                det_result = detector.run(img)

                boxes = []
                if det_result and len(det_result[0]) > 0:
                    for i in range(len(det_result[0])):
                        x, y, w, h = map(lambda v: int(round(v, 0)), det_result[0][i])
                        conf = float(det_result[2][i])
                        boxes.append((x, y, w, h, conf))

                # ===== 3. OSD & 分界线 =====
                pl.osd_img.clear()
                pl.osd_img.draw_line(
                    0, REGION_START, DISPLAY_SIZE[0], REGION_START,
                    color=REGION_COLOR, thickness=2
                )
                pl.osd_img.draw_line(
                    0, REGION_END, DISPLAY_SIZE[0], REGION_END,
                    color=REGION_COLOR, thickness=2
                )

                # 筛选区域
                region_boxes = []
                for box in boxes:
                    cy = box[1] + box[3] // 2
                    if REGION_START <= cy <= REGION_END:
                        region_boxes.append(box)

                # ===== 4. 更新追踪位置 =====
                _update_tracked_position(region_boxes)
                # 不使用预测/滤波，直接用当前追踪位置
                predict_cx = tracked_cx
                predict_cy = tracked_cy

                # ===== 5. 根据是否标定完成执行不同逻辑 =====
                if not calibration_done:
                    # ---------- 标定阶段 ----------
                    if not is_calibrating:
                        if region_boxes:
                            is_calibrating = True
                            calib_start_time = time.ticks_ms() // 1000
                            box = region_boxes[0]
                            tracked_cx = box[0] + box[2] // 2
                            tracked_cy = box[1] + box[3] // 2
                            start_cx = tracked_cx
                            start_cy = tracked_cy
                            print("[CALIB] 检测到目标，开始标定...")
                        else:
                            pl.osd_img.draw_string_advanced(
                                0, FONT_SIZE + 4, FONT_SIZE,
                                "等待目标进入检测区域", color=TEXT_COLOR
                            )

                    if is_calibrating:
                        now = time.ticks_ms() // 1000
                        calib_countdown = CALIBRATION_SECONDS - (now - calib_start_time)
                        if calib_countdown > 0:
                            pl.osd_img.draw_rectangle(
                                tracked_cx - 30, tracked_cy - 30, 60, 60,
                                color=(255, 0, 255), thickness=4
                            )
                            pl.osd_img.draw_string_advanced(
                                0, FONT_SIZE + 4, FONT_SIZE,
                                f"标定倒计时: {calib_countdown}s", color=TEXT_COLOR
                            )
                        else:
                            is_calibrating = False
                            calibration_done = True
                            start_cx = tracked_cx
                            start_cy = tracked_cy
                            is_tracking = True
                            print("=" * 40)
                            print(f"[CALIB] 起始点: ({start_cx}, {start_cy})")
                            print("[TRACK] 开始追踪 → 回到起始位置")
                            print("=" * 40)

                else:
                    # ---------- 追踪阶段 ----------
                    if display_mode == 1:
                        # Mode:1 — 持续将球拉回起始位置
                        _do_track_to_start(
                            pl, uart, pto, region_boxes,
                            start_cx, start_cy, predict_cx, predict_cy
                        )

                    else:
                        # Mode:2 — 步进到多个目标位置
                        _do_track_to_targets(
                            pl, uart, pto, region_boxes,
                            start_cx, start_cy, predict_cx, predict_cy
                        )

                # ===== 7. 左上角 Mode 文字 =====
                pl.osd_img.draw_string_advanced(
                    0, 0, FONT_SIZE, f"Mode:{display_mode}", color=TEXT_COLOR
                )

                # ===== 8. 显示 =====
                pl.show_image()
                gc.collect()

    except KeyboardInterrupt:
        print("[INFO] 用户中断程序")
    except Exception as e:
        print(f"[ERROR] {e}")
        sys.print_exception(e)
    finally:
        print("[INFO] 清理资源...")
        detector.deinit()
        pl.destroy()
        print("[INFO] 程序已退出")


def _uart_send_dx(uart, pto, dx):
    """发送 dx 并打印到终端"""
    pto_data = pto.get_tracking_deviation(int(dx))
    tx_msg = f"[UART TX] {pto_data.decode('utf-8')}"
    print(tx_msg)
    uart.send(pto_data)


def _update_tracked_position(region_boxes):
    """更新追踪位置（最近邻匹配）"""
    global tracked_cx, tracked_cy
    if region_boxes:
        best_box = None
        best_dist = float('inf')
        for box in region_boxes:
            cx = box[0] + box[2] // 2
            cy = box[1] + box[3] // 2
            dist = (cx - tracked_cx) ** 2 + (cy - tracked_cy) ** 2
            if dist < best_dist and dist < 20000:
                best_dist = dist
                best_box = box
        if best_box:
            tracked_cx = best_box[0] + best_box[2] // 2
            tracked_cy = best_box[1] + best_box[3] // 2


def _do_track_to_start(pl, uart, pto, region_boxes,
                       start_cx, start_cy, predict_cx, predict_cy):
    """
    Mode:1 — 将球拉回起始位置

    用预测位置计算偏差，提前发送给 MSPM0，让步进电机及时纠正。
    框红色，显示预测偏差。
    """
    global is_tracking

    if not region_boxes:
        if is_tracking:
            is_tracking = False
            print("[TRACK] 目标丢失！")
            _uart_send_dx(uart, pto, 9999)
        return

    is_tracking = True

    # 用预测位置算偏差（而不是当前位置）
    predict_dx = predict_cx - start_cx
    current_dx = tracked_cx - start_cx

    # 画红色追踪框
    _find_and_draw_box(pl, region_boxes, start_cx, start_cy, predict_dx, current_dx)

    # 发送预测偏差
    _uart_send_dx(uart, pto, predict_dx)


def _do_track_to_targets(pl, uart, pto, region_boxes,
                         start_cx, start_cy, predict_cx, predict_cy):
    """
    Mode:2 — 步进到多个目标位置

    自动遍历 MODE2_TARGETS 列表：
      ① 以 start_cx 为基准，当前目标 = start_cx + MODE2_TARGETS[当前索引]
      ② 发送预测偏差驱动电机旋转
      ③ 球稳定在目标位置一段时间后，切换到下一个目标
      ④ 全部完成后停止
    """
    global is_tracking, mode2_target_index, mode2_settle_count
    global mode2_done, mode2_current_target_x, mode2_step_phase, _mode2_stable_since

    if mode2_done:
        # 所有步骤完成 → 持续发送偏差，保持小球停在最后一个目标点
        last_target_x = start_cx + MODE2_TARGETS[len(MODE2_TARGETS) - 1]
        hold_predict_dx = predict_cx - last_target_x
        hold_current_dx = tracked_cx - last_target_x
        pl.osd_img.draw_string_advanced(
            0, FONT_SIZE + 4, FONT_SIZE,
            "Mode:2 完成，保持位置...", color=(0, 255, 0)
        )
        if region_boxes:
            _find_and_draw_box(pl, region_boxes, last_target_x, start_cy,
                               hold_current_dx, hold_predict_dx,
                               box_color=(0, 255, 0))
            _uart_send_dx(uart, pto, hold_predict_dx)
        else:
            _uart_send_dx(uart, pto, 9999)
        return

    if not region_boxes:
        if is_tracking:
            is_tracking = False
            print("[TRACK] 目标丢失！")
            _uart_send_dx(uart, pto, 9999)
        return

    is_tracking = True

    # 当前目标
    target_x = start_cx + MODE2_TARGETS[mode2_target_index]
    mode2_current_target_x = target_x

    # 偏差（用预测位置）
    predict_dx = predict_cx - target_x
    current_dx = tracked_cx - target_x

    # 画框（蓝色=运动中，绿色=已达到）
    if mode2_step_phase == 1:
        color = (0, 255, 0)  # 已稳定 → 绿框
    else:
        color = (255, 128, 0)  # 运动中 → 橙框

    _find_and_draw_box(pl, region_boxes, target_x, start_cy, predict_dx, current_dx,
                       box_color=color)

    # 显示目标信息
    pl.osd_img.draw_string_advanced(
        0, FONT_SIZE + 4, FONT_SIZE,
        f"步{ mode2_target_index + 1}/{len(MODE2_TARGETS)}: 目标偏差={MODE2_TARGETS[mode2_target_index]}",
        color=TEXT_COLOR
    )

    # 稳定判断
    if abs(current_dx) <= STABLE_DX_PX:
        mode2_settle_count += 1
        if mode2_settle_count >= SETTLE_FRAMES:
            # 球已稳定在当前目标 → 立即切下一个，不等
            mode2_step_phase = 1
            pl.osd_img.draw_string_advanced(
                0, FONT_SIZE * 2 + 8, FONT_SIZE,
                f"已到达! (dx={current_dx})", color=(0, 255, 0)
            )

            # 立即切换到下一个目标
            _mode2_stable_since = 0
            mode2_target_index += 1
            mode2_settle_count = 0
            mode2_step_phase = 0

            if mode2_target_index >= len(MODE2_TARGETS):
                mode2_done = True
                print("[MODE2] 所有目标完成！")
                return
            else:
                target_x = start_cx + MODE2_TARGETS[mode2_target_index]
                mode2_current_target_x = target_x
                print(f"[MODE2] 步骤 {mode2_target_index + 1}: 目标={MODE2_TARGETS[mode2_target_index]}px")
        else:
            _mode2_stable_since = 0
    else:
        mode2_settle_count = 0
        mode2_step_phase = 0
        _mode2_stable_since = 0

    # 发送预测偏差
    _uart_send_dx(uart, pto, predict_dx)


def _find_and_draw_box(pl, region_boxes, target_cx, target_cy,
                       predict_dx, current_dx, box_color=(255, 0, 0)):
    """找对应的检测框并绘制"""
    global tracked_cx, tracked_cy

    display_box = None
    for box in region_boxes:
        cx = box[0] + box[2] // 2
        cy = box[1] + box[3] // 2
        if abs(cx - tracked_cx) < 15 and abs(cy - tracked_cy) < 15:
            display_box = box
            break

    if display_box:
        pl.osd_img.draw_rectangle(
            display_box[0], display_box[1],
            display_box[2], display_box[3],
            color=box_color, thickness=4
        )
        pl.osd_img.draw_string_advanced(
            display_box[0], max(display_box[1] - 36, 0), FONT_SIZE,
            f"dX:{int(current_dx):+d} P:{int(predict_dx):+d}", color=box_color
        )
    else:
        pl.osd_img.draw_cross(tracked_cx, tracked_cy,
                              color=box_color, thickness=2)

    # 目标位置十字 + TGT 标签
    pl.osd_img.draw_cross(int(target_cx), int(target_cy),
                          color=(0, 255, 0), thickness=2)
    pl.osd_img.draw_string_advanced(
        int(target_cx) + 10, int(target_cy) - 10, FONT_SIZE,
        "TGT", color=(0, 255, 0)
    )


if __name__ == "__main__":
    main()
