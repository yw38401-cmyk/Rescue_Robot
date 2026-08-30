from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER, TA_JUSTIFY, TA_LEFT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    BaseDocTemplate,
    Flowable,
    Frame,
    KeepTogether,
    PageBreak,
    PageTemplate,
    Paragraph,
    Spacer,
    Table,
    TableStyle,
)
from reportlab.platypus.tableofcontents import TableOfContents


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "output" / "pdf" / "智能救援小车软件系统设计说明_排版优化版.pdf"
PAGE_W, PAGE_H = A4
NAVY = colors.HexColor("#17324D")
BLUE = colors.HexColor("#2F6F9F")
LIGHT_BLUE = colors.HexColor("#EAF3F8")
LIGHT_GRAY = colors.HexColor("#F2F4F6")
MID_GRAY = colors.HexColor("#D8DEE4")
TEXT = colors.HexColor("#202A33")
GREEN = colors.HexColor("#27815E")
AMBER = colors.HexColor("#B56A00")
RED = colors.HexColor("#A63D40")


def register_fonts():
    candidates = [
        (Path(r"C:\Windows\Fonts\msyh.ttc"), Path(r"C:\Windows\Fonts\msyhbd.ttc")),
        (Path(r"C:\Windows\Fonts\simsun.ttc"), Path(r"C:\Windows\Fonts\simhei.ttf")),
    ]
    for regular_path, bold_path in candidates:
        if regular_path.exists() and bold_path.exists():
            pdfmetrics.registerFont(TTFont("CN", str(regular_path), subfontIndex=0))
            pdfmetrics.registerFont(TTFont("CN-Bold", str(bold_path), subfontIndex=0))
            return
    raise FileNotFoundError("未找到可用中文字体")


class DesignDoc(BaseDocTemplate):
    def __init__(self, filename, **kwargs):
        super().__init__(filename, **kwargs)
        self._bookmark_seq = 0

    def afterFlowable(self, flowable):
        if isinstance(flowable, Paragraph):
            level = getattr(flowable.style, "toc_level", None)
            if level is not None:
                text = flowable.getPlainText()
                key = f"h{self._bookmark_seq}"
                self._bookmark_seq += 1
                self.canv.bookmarkPage(key)
                self.canv.addOutlineEntry(text, key, level=level, closed=False)
                self.notify("TOCEntry", (level, text, self.page, key))


class ArchitectureDiagram(Flowable):
    def __init__(self, width=165 * mm, height=75 * mm):
        super().__init__()
        self.width = width
        self.height = height

    def _box(self, c, x, y, w, h, title, lines, fill):
        c.setFillColor(fill)
        c.setStrokeColor(NAVY)
        c.roundRect(x, y, w, h, 3 * mm, fill=1, stroke=1)
        c.setFillColor(NAVY)
        c.setFont("CN-Bold", 10)
        c.drawCentredString(x + w / 2, y + h - 7 * mm, title)
        c.setFont("CN", 7.5)
        c.setFillColor(TEXT)
        ty = y + h - 13 * mm
        for line in lines:
            c.drawCentredString(x + w / 2, ty, line)
            ty -= 4.2 * mm

    def draw(self):
        c = self.canv
        w = 49 * mm
        gap = 9 * mm
        y = 22 * mm
        self._box(c, 0, y, w, 42 * mm, "感知与决策层", ["RDK X5 + GS130W", "YOLO / StereoNet", "任务与语义动作"], LIGHT_BLUE)
        self._box(c, w + gap, y, w, 42 * mm, "统一通信层", ["robot_gateway.py", "UART4 V1 / CRC", "租约、超时、遥测"], colors.HexColor("#EEF3E9"))
        self._box(c, 2 * (w + gap), y, w, 42 * mm, "实时执行与安全层", ["STM32F405RGT6", "四轮闭环 / IMU", "舵机与故障停车"], colors.HexColor("#FFF4E6"))
        c.setStrokeColor(BLUE)
        c.setFillColor(BLUE)
        c.setLineWidth(1.3)
        for x1, x2 in [(w, w + gap), (2 * w + gap, 2 * (w + gap))]:
            c.line(x1 + 1 * mm, y + 21 * mm, x2 - 1 * mm, y + 21 * mm)
            c.line(x2 - 3 * mm, y + 23 * mm, x2 - 1 * mm, y + 21 * mm)
            c.line(x2 - 3 * mm, y + 19 * mm, x2 - 1 * mm, y + 21 * mm)
        c.setFillColor(NAVY)
        c.setFont("CN", 7)
        c.drawCentredString(w + gap / 2, y + 25 * mm, "Unix Socket")
        c.drawCentredString(2 * w + 1.5 * gap, y + 25 * mm, "115200 8N1")
        c.setStrokeColor(MID_GRAY)
        c.line(3 * mm, 14 * mm, self.width - 3 * mm, 14 * mm)
        c.setFont("CN", 7.5)
        c.setFillColor(TEXT)
        c.drawCentredString(self.width / 2, 8 * mm, "语义命令向下，状态与故障向上；任何上层命令均不能绕过 STM32 本地安全保护")


def styles():
    base = getSampleStyleSheet()
    normal = ParagraphStyle(
        "CNNormal", parent=base["Normal"], fontName="CN", fontSize=9.2,
        leading=14.2, textColor=TEXT, alignment=TA_JUSTIFY, spaceAfter=3 * mm,
        wordWrap="CJK",
    )
    h1 = ParagraphStyle(
        "H1", parent=normal, fontName="CN-Bold", fontSize=17, leading=23,
        textColor=NAVY, spaceBefore=3.5 * mm, spaceAfter=5 * mm, keepWithNext=False,
    )
    h1.toc_level = 0
    h2 = ParagraphStyle(
        "H2", parent=normal, fontName="CN-Bold", fontSize=13, leading=19,
        textColor=BLUE, spaceBefore=3.5 * mm, spaceAfter=2.5 * mm, keepWithNext=False,
    )
    h2.toc_level = 1
    h3 = ParagraphStyle(
        "H3", parent=normal, fontName="CN-Bold", fontSize=10.5, leading=16,
        textColor=NAVY, spaceBefore=3 * mm, spaceAfter=2 * mm, keepWithNext=False,
    )
    h3.toc_level = 2
    bullet = ParagraphStyle(
        "Bullet", parent=normal, leftIndent=5 * mm, firstLineIndent=-3 * mm,
        bulletIndent=1 * mm, spaceAfter=1.2 * mm,
    )
    small = ParagraphStyle("Small", parent=normal, fontSize=7.6, leading=11, spaceAfter=1.5 * mm)
    # 表格必须使用独立段落样式。若直接复用正文样式，段后距会被算入
    # 每个单元格，既挤压正文，也容易把整张表推到下一页。
    table_body = ParagraphStyle(
        "TableBody", parent=normal, fontSize=8.4, leading=11.5,
        alignment=TA_LEFT, spaceBefore=0, spaceAfter=0,
    )
    table_small = ParagraphStyle(
        "TableSmall", parent=table_body, fontSize=7.2, leading=9.4,
    )
    table_header = ParagraphStyle(
        "TableHeader", parent=table_body, fontName="CN-Bold",
        textColor=colors.white,
    )
    table_header_small = ParagraphStyle(
        "TableHeaderSmall", parent=table_small, fontName="CN-Bold",
        textColor=colors.white,
    )
    caption = ParagraphStyle("Caption", parent=small, alignment=TA_CENTER, textColor=colors.HexColor("#5A6670"))
    callout = ParagraphStyle(
        "Callout", parent=normal, leftIndent=5 * mm, rightIndent=5 * mm,
        borderColor=BLUE, borderWidth=0.8, borderPadding=4 * mm,
        backColor=LIGHT_BLUE, spaceBefore=2 * mm, spaceAfter=5 * mm,
    )
    cover_title = ParagraphStyle("CoverTitle", parent=h1, fontSize=25, leading=34, alignment=TA_CENTER, textColor=NAVY)
    cover_sub = ParagraphStyle("CoverSub", parent=normal, fontSize=14, leading=22, alignment=TA_CENTER, textColor=BLUE)
    return {
        "n": normal, "h1": h1, "h2": h2, "h3": h3, "b": bullet,
        "s": small, "c": caption, "call": callout, "ct": cover_title,
        "cs": cover_sub, "tb": table_body, "ts": table_small,
        "th": table_header, "ths": table_header_small,
    }


S = None


def P(text, style="n"):
    return Paragraph(text, S[style])


def bullets(items):
    return [P("• " + item, "b") for item in items]


def table(rows, widths=None, header=True, small=False):
    body_style = "ts" if small else "tb"
    header_style = "ths" if small else "th"
    data = []
    for row_index, row in enumerate(rows):
        cell_style = header_style if header and row_index == 0 else body_style
        data.append([P(str(cell), cell_style) for cell in row])
    t = Table(
        data,
        colWidths=widths,
        repeatRows=1 if header else 0,
        hAlign="LEFT",
        splitByRow=1,
        splitInRow=1,
        spaceBefore=1.2 * mm,
        spaceAfter=3.2 * mm,
    )
    cmd = [
        ("VALIGN", (0, 0), (-1, -1), "TOP"),
        ("GRID", (0, 0), (-1, -1), 0.45, colors.HexColor("#AEB8C2")),
        ("LEFTPADDING", (0, 0), (-1, -1), 2.2 * mm),
        ("RIGHTPADDING", (0, 0), (-1, -1), 2.2 * mm),
        ("TOPPADDING", (0, 0), (-1, -1), 1.35 * mm),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 1.35 * mm),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, LIGHT_GRAY]),
    ]
    if header:
        cmd += [("BACKGROUND", (0, 0), (-1, 0), NAVY), ("TEXTCOLOR", (0, 0), (-1, 0), colors.white)]
    t.setStyle(TableStyle(cmd))
    return t


def heading(text, level=1):
    return P(text, {1: "h1", 2: "h2", 3: "h3"}[level])


def cover(canvas, doc):
    canvas.saveState()
    # 封面按赛事参考文件采用纯白底、四段居中的正式文档样式。
    # 项目名称保留当前四轮底盘的真实表述，不沿用参考件中的旧三轮标题。
    canvas.setFillColor(colors.black)
    canvas.setFont("CN", 16)
    canvas.drawCentredString(
        PAGE_W / 2,
        PAGE_H - 73 * mm,
        "2027 年第十届中国大学生工程实践与创新能力大赛",
    )
    canvas.setFont("CN", 15)
    canvas.drawCentredString(PAGE_W / 2, PAGE_H - 86 * mm, "智能+工程创新赛道")
    canvas.setFont("CN-Bold", 28)
    canvas.drawCentredString(PAGE_W / 2, PAGE_H - 111 * mm, "智能救援小车")
    canvas.setFont("CN-Bold", 27)
    canvas.drawCentredString(PAGE_W / 2, PAGE_H - 137 * mm, "软件系统设计说明")
    canvas.restoreState()


def body_page(canvas, doc):
    canvas.saveState()
    canvas.setStrokeColor(MID_GRAY)
    canvas.line(18 * mm, PAGE_H - 15 * mm, PAGE_W - 18 * mm, PAGE_H - 15 * mm)
    canvas.setFont("CN", 7.5)
    canvas.setFillColor(colors.HexColor("#607080"))
    canvas.drawString(18 * mm, PAGE_H - 11 * mm, "智能救援小车软件系统设计说明")
    canvas.drawRightString(PAGE_W - 18 * mm, 10 * mm, f"第 {doc.page - 1} 页")
    canvas.drawString(18 * mm, 10 * mm, "版本 V1.0 · 2026-08-29")
    canvas.restoreState()


def build_story():
    story = []
    # 封面文字由 cover() 精确绘制；这里仅占满首帧并换页。
    story += [Spacer(1, PAGE_H - 55 * mm), PageBreak()]

    story += [heading("文档控制", 1)]
    story += [table([
        ["项目", "内容"],
        ["正式 STM32 工程", "stm32_firmware/"],
        ["RDK 视觉", "rdk_vision/"],
        ["RDK 统一控制", "rdk_control/；robot_gateway.py 唯一打开 /dev/ttyS1"],
        ["正式通信协议", "docs/protocol.md（V1 唯一依据）"],
        ["现状与测试依据", "docs/current_development_status.md、docs/test_record.md"],
    ], [45 * mm, 115 * mm])]
    story += [heading("状态标记", 2)]
    story += [table([
        ["标记", "含义"], ["已实现", "已进入正式代码，并有构建、主机测试或实车证据"],
        ["待实车冻结", "接口存在，但机械、电气或现场参数仍需实测"],
        ["未完成", "不得作为比赛功能或验收能力宣传"],
        ["TODO", "缺少可靠实物数据，本文不猜测具体数值"],
    ], [38 * mm, 122 * mm])]
    story += [heading("修订记录", 2), table([
        ["版本", "日期", "说明"],
        ["V1.0", "2026-08-29", "按四轮 65 mm 底盘、统一网关、板载 IMU、触发式视觉接近和正式 V1 安全链建立首版。"],
    ], [25 * mm, 32 * mm, 103 * mm])]
    story += [PageBreak(), heading("目录", 1)]
    story += [table([
        ["章节", "内容"],
        ["1", "项目概述"],
        ["2", "系统总体架构"],
        ["3", "STM32 下位机软件设计（含两路舵机）"],
        ["4", "RDK 上位机软件设计"],
        ["5", "UART4 V1 通信协议"],
        ["6", "视觉与目标接近"],
        ["7", "完整比赛策略与主状态机草案"],
        ["8", "安全与故障处理"],
        ["9", "数据、日志与诊断"],
        ["10", "测试与验收"],
        ["11", "工程管理与代码规范"],
        ["12", "当前完成度与后续计划"],
        ["13", "异常时安全停止"],
        ["附录", "关键冻结值、TODO 与依据文件"],
    ], [28 * mm, 132 * mm]), PageBreak()]

    story += [heading("1. 项目概述", 1), heading("1.1 项目背景与目标", 2)]
    story += [P("本项目面向智能救援赛项。机器人应在无人遥控条件下完成目标搜索、识别、接近、围捕拖拽、转运和返回，并在通信失联、低电压、传感器异常、堵转与程序失控时进入安全状态。软件采用上层感知决策与下层实时执行分层结构，以可验证、可限幅、可停车为设计核心。")]
    story += [heading("1.2 设计目标", 2)] + bullets([
        "建立 RDK X5 与 STM32F405RGT6 的明确职责边界，RDK 不直接产生电机 PWM。",
        "建立四轮滑移转向底盘的编码器速度闭环、IMU 角速度环、相对航向环和定距离执行。",
        "通过唯一 UART4 网关统一遥控、自主、底盘标定和舵机标定，避免多进程争用串口。",
        "实现版本化帧协议、CRC、双看门狗、急停、低电压、堵转、IMU 新鲜度和 IWDG 保护。",
        "将视觉识别、深度测量与运动控制通过可审计的语义接口连接，逐步完成比赛状态机。",
    ])
    story += [heading("1.3 适用范围与边界", 2), P("本文描述当前软件设计及开发状态，不替代机械图纸、电气原理图、赛项规则或实车标定记录。本文中的 65 mm 轮参数基于当前正式工程；48 mm 轮历史数据不得继续用于当前底盘。完整自主比赛任务、两路舵机实物标定和多距离双目走廊仍未完成，因此当前系统不是比赛完成版。")]

    story += [heading("2. 系统总体架构", 1), ArchitectureDiagram(), P("图 2-1 软件系统分层与数据方向", "c")]
    story += [heading("2.1 分层设计", 2), table([
        ["层级", "平台/模块", "主要职责"],
        ["感知层", "RDK X5 + GS130W", "图像采集、YOLO 目标识别、StereoNet 深度、中心范围对准"],
        ["决策与模式层", "rdk_vision / rdk_control/modes", "目标选择、任务编排、语义速度/距离/机构命令"],
        ["统一通信层", "robot_gateway.py", "独占 UART4、V1 编解码、租约、超时、握手和遥测分发"],
        ["实时控制层", "STM32F405RGT6", "四轮闭环、板载 IMU、舵机、状态机与安全保护"],
        ["执行层", "MG310 ×4、舵机 ×2", "车辆运动、方框围捕、相机云台"],
    ], [28 * mm, 45 * mm, 87 * mm])]
    story += [heading("2.2 硬件与软件基线", 2), table([
        ["对象", "当前基线"],
        ["底盘", "四轮滑移转向；左前 M3、右前 M4、左后 M1、右后 M2；65 mm 天然橡胶轮"],
        ["电机与编码器", "MG310 霍尔编码减速电机；13 PPR、约 20.409:1；逐轮计数与滚动周长以实测为准"],
        ["下位机", "STM32F405RGT6；HAL/CubeMX；板载 LSM6DS3TR-C，不使用外接 JY901P"],
        ["上位机", "RDK X5；GS130W 双目；YOLO/BPU 与 StereoNet"],
        ["通信", "UART4，115200 bit/s，8N1，固定 16 字节 V1 帧"],
        ["供电", "整车 3S 基线；舵机必须经独立 BEC/降压并与控制器共地"],
    ], [42 * mm, 118 * mm])]
    story += [heading("2.3 坐标、符号与控制约定", 2)] + bullets([
        "车辆前进为线速度正方向；V1 角速度逆时针为正。",
        "正式 V1 不接受线速度为 0、角速度非 0 的原地旋转；当前使用四轮同向滚动转向。",
        "视觉角度偏左为负、偏右为正，RDK 在发送车体角速度前显式做符号转换。",
        "所有方向、状态、故障码和协议枚举必须显式定义，不用隐含正负号或枚举自增表达硬件语义。",
    ])

    story += [heading("3. STM32 下位机软件设计", 1), heading("3.1 功能与模块", 2)]
    story += [table([
        ["模块", "职责", "状态"],
        ["robot_app / 安全门控", "上电停车、自检、握手、运行许可、故障锁止", "已实现"],
        ["motor / encoder", "四电机方向与 PWM、四路编码器一致快照", "已实现"],
        ["chassis_control", "前馈、四轮速度 PI、yaw 角速度 PI、相对 yaw P、距离动作", "已实现"],
        ["imu_lsm6ds3", "板载 IMU 读取、零偏、积分、新鲜度", "已实现"],
        ["uart4_protocol", "CRC、长度/版本检查、重同步、非阻塞收发", "已实现"],
        ["servo", "两路语义角度与速率接口、限幅", "接口已接入，实物待标定"],
        ["mission", "完整搜索—围捕—转运—返回状态机", "未完成"],
    ], [38 * mm, 87 * mm, 35 * mm])]
    story += [heading("3.2 调度与并发", 2), P("系统采用 HAL_GetTick() 驱动的非阻塞周期任务。UART 中断或回调只接收字节、写入有界队列并重新挂接接收；CRC、协议校验和业务处理在主循环完成。共享索引、计数器和标志采用 volatile、临界区或单生产者/单消费者规则。中断中禁止 HAL_Delay、阻塞式串口、日志和整帧解析。")]
    story += [heading("3.3 四轮速度控制", 2), P("四个车轮分别建立速度 PI，目标先经过分方向前馈与限幅，再由 PI 修正。当前 65 mm 轮冻结基线包含最低稳定速度、PWM 上限、正反向前馈和滚动转向锚点。积分项、PWM、速度目标及变化率均有限幅；换向前必须先停车并完成安全死区。左右侧速度由同侧前后轮融合，若 M3/M1 或 M4/M2 差异越过阈值，应判定里程无效并上报同步误差，不能用平均值掩盖单轮异常。")]
    story += [heading("3.4 IMU 三环结构", 2), table([
        ["环路", "输入", "输出/作用"],
        ["四轮速度 PI 内环", "各轮目标与编码器速度", "各轮 PWM 修正"],
        ["yaw 角速度 PI 中环", "目标角速度与陀螺仪 z 轴角速度", "左右侧速度差修正"],
        ["相对 yaw 角度 P 外环", "动作目标航向与积分相对航向", "生成/修正角速度目标"],
    ], [45 * mm, 58 * mm, 57 * mm])]
    story += [P("板载 LSM6DS3TR-C 完成静止零偏校准、动态有界零偏和相对航向积分。IMU 样本过期时，依赖航向的动作必须停止并按故障策略处理。由于系统没有绝对航向源，长时间航向仍会漂移，比赛级全局定位需由 RDK 感知或外部场地约束校正。", "call")]
    story += [heading("3.5 距离与滚动转向执行", 2)] + bullets([
        "DISTANCE_MOVE_CMD 执行有界正向距离动作，采用 S 形启停、减速停车和动作取消。",
        "转向使用 v/|ω| 形成目标半径，并由冻结的左右、前后分方向实测锚点推导内外轮目标。",
        "当前前进左右最小可靠半径约 422.55/420.85 mm；倒车最小可靠锚点约 401.25 mm，低于锚点由下位机钳位。",
        "精确转角语义、动作完成事件和在线参数提交尚未进入正式协议，禁止在 RDK 用计时角速度冒充精确转角。",
    ])
    story += [heading("3.6 按钮、蜂鸣器与舵机资源", 2), table([
        ["资源", "电气/软件约定"],
        ["PB3", "一键启动，上拉输入，按下接地"],
        ["PB4", "红方选择，上拉输入，按下接地"],
        ["PB5", "蓝方选择，上拉输入，按下接地；不是急停键"],
        ["PA10", "蜂鸣器；低压锁止时持续长鸣"],
        ["PC0 / JP307", "下方围捕方框舵机；角度、脉宽、方向与软限位待实物标定"],
        ["PC1 / JP308", "摄像头云台舵机；角度、脉宽、方向与软限位待实物标定"],
    ], [45 * mm, 115 * mm])]
    story += [heading("3.7 两路舵机控制设计", 2), P("方框舵机与云台舵机均由 STM32 接收语义角度和最大速率，不接受 RDK 直接下发脉宽。STM32 负责角度到脉宽映射、变化率限制、软限位、输出关闭和故障锁止。具体角度、脉宽和方向必须在舵机脱杆、机构无负载条件下逐项标定，本文只定义状态与接口，不猜测机械极限。")]
    story += [table([
        ["机构", "建议软件状态", "动作与互锁"],
        ["方框舵机", "DISABLED / STOWED / READY / LOWERING / CAPTURE / HOLD / RELEASE / FAULT", "底盘高速或换向时保持收纳；围捕前底盘必须停车；动作超时、角度越界或疑似堵转立即关闭脉冲并停车"],
        ["云台舵机", "DISABLED / HOME / SCANNING / TRACKING / LOCKED / FAULT", "搜索时按标定视角分段扫描；车辆运动时限制扫速；深度测量前锁定视角，禁止运动中突变"],
    ], [34 * mm, 55 * mm, 71 * mm], small=True)]
    story += [heading("3.7.1 舵机命令与轨迹", 3)] + bullets([
        "ACTUATOR_CMD 指定机构、目标角度和最大角速度；目标值先做协议范围检查，再做该机构标定软限位检查。",
        "使用非阻塞斜坡逐步逼近目标角度；每周期变化量受最大速率和控制周期共同限制，不允许一次跳到终点。",
        "到达判定采用角度误差阈值与最短稳定时间；没有位置反馈时只能称为命令到位，不能冒充机械到位。",
        "机构动作期间持续监视 RDK 心跳、低压、急停和底盘状态；任何高优先级安全事件立即关闭舵机脉冲。",
        "servo-test 只允许底盘零速；模式退出、客户端断开或租约释放时两路脉冲均关闭。",
    ])
    story += [heading("3.7.2 方框机构动作草案", 3), table([
        ["动作", "前置条件", "目标行为", "失败处理"],
        ["STOW", "任意非锁止状态", "平滑回收至安全收纳角 TODO", "超时则关闭脉冲并上报 0x0040"],
        ["READY", "底盘低速或停车", "移动到不碰地且不遮挡相机的预备角 TODO", "禁止继续接近"],
        ["CAPTURE", "底盘已停车、目标位于围捕区", "按标定方向降下方框至捕获角 TODO", "停车、关闭脉冲、进入 RECOVERY/FAULT"],
        ["HOLD", "捕获验证通过", "以最小必要保持策略维持，避免长期堵转", "检测异常则立即停止转运"],
        ["RELEASE", "安全区内且底盘停车", "移动到释放角 TODO，确认目标离开", "限次重试，失败进入人工可恢复故障"],
    ], [26 * mm, 42 * mm, 57 * mm, 35 * mm], small=True)]
    story += [P("硬件尚无舵机电流和角度反馈的已确认接口。正式比赛前建议至少增加 BEC 电流/电压诊断或机构到位传感器；在此之前，软件只能用命令时序、底盘静止和视觉结果间接验证，风险必须保留。", "call")]

    story += [heading("4. RDK 上位机软件设计", 1), heading("4.1 目录与职责", 2), table([
        ["目录/进程", "职责"],
        ["rdk_vision/", "物资识别、StereoNet 深度、中心范围对准；不直接控制 PWM"],
        ["rdk_control/robot_gateway.py", "唯一 UART4 所有者；V1、租约、握手、超时、遥测"],
        ["rdk_control/gateway_client.py", "模式到网关的语义 JSON 客户端"],
        ["rdk_control/modes/", "remote、gamepad、materials-approach、autonomous、标定模式"],
        ["pc_remote_control/", "Windows UI 与历史回退资料；不得直接打开 /dev/ttyS1"],
    ], [56 * mm, 104 * mm])]
    story += [heading("4.2 统一网关与租约", 2), P("robot_gateway.py 是后续唯一允许打开 /dev/ttyS1 的进程。所有模式通过 Unix Socket 发送语义 JSON，同一时刻只有一个模式持有控制租约；第二个模式会被拒绝。模式退出、Socket 断开或切换时，网关立即建立零速并关闭两路舵机脉冲。高频状态允许以最新值覆盖，急停、故障和握手消息必须具有更高发送优先级。")]
    story += [heading("4.3 模式设计", 2), table([
        ["模式", "用途", "安全边界"],
        ["remote", "Windows UI 底盘与舵机联调", "400/500 ms 死手停车；短断可恢复，不锁存通信故障"],
        ["gamepad", "RDK 本地 Xbox 制式手柄", "RB 持续死手；拔出、无遥测、双扳机均停车"],
        ["chassis-test", "仅底盘标定", "拒绝舵机命令"],
        ["servo-test", "仅舵机脱杆标定", "拒绝非零底盘命令；退出关闭脉冲"],
        ["materials-approach", "有人值守的最近物资对准与接近", "复用 remote；视觉过期/目标丢失/故障先取消并零速"],
        ["autonomous", "完整比赛任务", "当前任务文件 enabled=false，安全拒绝运行"],
    ], [32 * mm, 58 * mm, 70 * mm])]
    story += [heading("4.4 配置与部署", 2)] + bullets([
        "网关与模式使用 systemd 服务管理；部署后用 robot-mode 切换 remote、gamepad、materials-approach、autonomous、test、stop。",
        "遥控口令、视觉 URL、手柄轴号和模式使能写入 /etc/rescue-robot/robot_modes.env，不把密钥写入仓库。",
        "使用 fuser /dev/ttyS1 验证串口只能由 robot_gateway.py 一个进程占用。",
        "自主任务文件当前明确禁用，场地感知和完整任务状态机完成后方可开放。",
    ])

    story += [heading("5. UART4 V1 通信协议", 1), heading("5.1 物理链路与帧", 2), P("RDK X5 与 STM32 通过 UART4 以 115200 bit/s、8N1 通信。正式 V1 为固定 16 字节二进制帧，包含帧头、版本、消息类型、序号、长度、8 字节载荷和 CRC。接收端检查帧头、版本、长度、枚举、保留位和 CRC，并能在噪声、漏字节、粘连和跨块帧中重新同步。诊断 12 字节帧不得与正式 16 字节协议在同一会话混用。")]
    story += [heading("5.2 主要消息", 2), table([
        ["方向", "消息", "用途"],
        ["RDK→STM32", "HEARTBEAT", "状态、模式、boot_id；唯一刷新通信看门狗的消息"],
        ["RDK→STM32", "TEAM_CONFIRM / START_ACK", "启动握手确认"],
        ["RDK→STM32", "VELOCITY_CMD", "车体线速度与角速度；刷新运动看门狗"],
        ["RDK→STM32", "DISTANCE_MOVE_CMD", "有界距离动作；刷新运动看门狗"],
        ["RDK→STM32", "ACTUATOR_CMD / CANCEL / EMERGENCY_STOP", "机构目标、取消动作、锁存急停"],
        ["STM32→RDK", "STATUS / ODOMETRY / DIAGNOSTICS", "状态、融合里程、电池原始诊断"],
        ["STM32→RDK", "TEAM_SELECTED / START_REQUEST", "阵营和启动请求重发"],
        ["STM32→RDK", "FAULT_EVENT / ACK_NACK", "故障与处理结果"],
    ], [31 * mm, 55 * mm, 74 * mm], small=True)]
    story += [heading("5.3 启动握手", 2), P("上电后 STM32 保持四路 PWM 为 0。RDK 合法心跳达到 READY 后，人员选择红方或蓝方；STM32 周期发送 TEAM_SELECTED，收到 boot_id、selection_epoch 和阵营均匹配的 TEAM_CONFIRM 后，启动按钮才可生成 START_REQUEST；收到匹配 START_ACK 且自检与供电无故障后进入 RUNNING。进入运行态后阵营和启动锁定。任一确认超时只继续停车重发，不可自动开放运动。")]
    story += [heading("5.4 周期与超时", 2), table([
        ["项目", "当前值", "响应"],
        ["HEARTBEAT", "100 ms 周期；400 ms 超时", "remote 立即停车并撤权；autonomous 停车并锁止"],
        ["remote 运动帧", "20 ms 周期；500 ms 超时", "立即停车，不锁存 0x0003"],
        ["autonomous 运动帧", "200 ms 超时", "立即停车并故障锁止"],
        ["STATUS", "100 ms", "状态与故障遥测"],
        ["ODOMETRY", "建议 50 ms", "左右融合速度、航向与有效性"],
    ], [46 * mm, 48 * mm, 66 * mm])]

    story += [heading("6. 视觉与目标接近", 1), heading("6.1 感知链路", 2), P("RDK 视觉使用四类别 YOLOv5 BPU 模型识别普通物资、核心物资、伤员和安全区。SEARCH 阶段以单目图像完成目标身份与中心范围对准，不运行 StereoNet；停车确认后，DEPTH 阶段短时转发 6 帧并用 StereoNet 获取深度。视觉只输出 alignment.json 等观测，不发送电机 PWM。")]
    story += [heading("6.2 触发式深度与停车握手", 2), table([
        ["阶段", "关键动作", "安全门槛"],
        ["searching", "识别候选目标并锁定身份", "目标新鲜、类别可搬运、非安全区"],
        ["planning", "停车采集 3 个不同序号角度样本", "remote 就绪、无本地故障"],
        ["aligning", "300 mm/s 滚动弧线对准", "±60°/s 上限、S 形角速度、15 s 硬上限"],
        ["settling", "当周期 cancel 并创建停车请求", "不得用固定等待替代物理停车"],
        ["measuring", "STM32 连续 3 次左右轮速≤10 mm/s 后放行 6 帧深度", "YOLO 身份与深度目标一致"],
        ["approaching", "3 个稳定深度样本中值生成一次距离动作", "保留 300 mm 现有停距"],
        ["complete/fault", "确认零速或取消并退出", "任何过期、丢失、超时、故障先停车"],
    ], [28 * mm, 75 * mm, 57 * mm], small=True)]
    story += [heading("6.3 当前实测结论与限制", 2)] + bullets([
        "2026-08-28 已跑通一个 0.712 m 深度样本和 377 mm 正向接近，最终轮速 0、故障 0；这只是当前单距离样本。",
        "旧双目深度走廊与实际目标中轴存在约 124 px 偏差；临时走廊已撤销并恢复原始配置。",
        "当前必须分别标定单目 SEARCH 与双目 DEPTH 的近、中、远距离区域，不能把单次成功当成比赛参数冻结。",
        "固定相机视野尚不等于完整搜索；未实现盲目巡航、未经标定的云台扫描或全场任务规划。",
        "15 FPS 现场尝试因 BPU 竞争下降到约 7.1 FPS，当前默认继续使用约 10 FPS；优化需重构为只保留最新帧的异步流水线。",
    ])

    story += [heading("7. 任务状态机设计", 1), heading("7.1 本地启动与安全状态", 2), P("STM32 状态机负责上电安全、阵营选择、握手、运行许可、取消、急停与故障锁止。RDK 负责比赛任务语义，不直接控制 PWM。remote 模式由网关在心跳中声明并自动进入可恢复遥控运行态；比赛 autonomous 模式必须走三按钮完整握手。")]
    story += [heading("7.2 完整比赛策略草案", 2), P("以下策略用于评审和后续实现，不代表当前代码已经完成。总体原则是先保证可交付的高置信目标，再逐步扩大搜索范围；所有移动均由 RDK 发送有界语义动作，STM32 保留最终运动许可和停车权。")]
    story += [heading("7.2.1 任务优先级与目标选择", 3)] + bullets([
        "初始化后根据红/蓝阵营加载对应场地图、出发区、安全区和禁入边界；阵营与 boot_id 必须经正式握手确认。",
        "候选目标按任务价值、识别置信度、距离、路径风险、剩余时间和当前载荷综合评分；安全区和危险物不进入可搬运目标队列。",
        "优先选择近、无遮挡、深度稳定且路径可行的目标；同分时优先减少转向和机构动作次数。",
        "每个目标记录 identity、首次/最近观测、位置估计、失败次数和冷却时间，避免对同一失败目标无限重试。",
        "剩余时间低于返航阈值时停止寻找新目标；若已携带目标，优先交付后返回，否则直接返回。具体阈值为 TODO，必须依据正式赛时冻结。",
    ])
    story += [heading("7.2.2 搜索策略", 3), P("SEARCH 使用“固定视野观察—云台分段扫描—车体滚动转向补盲—沿安全走廊前进”的分级策略。云台先在标定角度集合内扫描；只有固定位置无法覆盖时才允许车体滚动转向。每次移动后先停车并等待图像与 IMU 稳定，再更新候选目标。全程维护已搜索扇区、边界距离和最近安全停车点，禁止原地旋转和无视觉盲动。")]
    story += [heading("7.2.3 单目标处理流程", 3), table([
        ["阶段", "策略动作", "通过门槛"],
        ["VERIFY", "连续观测目标类别、颜色/身份、覆盖率与新鲜度", "身份一致、非危险物、至少 N 帧 TODO"],
        ["COARSE_APPROACH", "以滚动弧线完成中轴对准，必要时短距后退再前进", "角度/覆盖率满足现有 90% 连续 2 帧门槛"],
        ["DEPTH", "取消运动，确认连续 3 次左右轮速≤10 mm/s，触发 6 帧 StereoNet", "3 个稳定深度样本且身份一致"],
        ["FINAL_APPROACH", "按停距发送一次有界距离动作", "动作完成、零速、目标仍在围捕区"],
        ["CAPTURE", "方框从 READY 平滑到 CAPTURE，必要时做一次极短补偿动作", "命令到位、视觉目标被围捕/位置变化符合预期"],
        ["VERIFY_CAPTURE", "小幅安全退让或静止复核目标随车关系", "目标未掉落且机构无异常"],
        ["TRANSPORT", "规划到本方安全区，限制速度与转弯半径", "到达释放姿态且路径无危险"],
        ["RELEASE", "停车，方框到 RELEASE，必要时限次退让", "视觉确认目标留在安全区"],
    ], [30 * mm, 78 * mm, 52 * mm], small=True)]
    story += [heading("7.3 比赛主状态机草案", 2), table([
        ["主状态", "子状态/主要动作", "正常转移"],
        ["BOOT", "四轮 PWM0、两路舵机关闭、初始化外设", "SELF_CHECK"],
        ["SELF_CHECK", "电池、IMU、编码器静态、UART、配置版本检查", "TEAM_WAIT；失败→FAULT"],
        ["TEAM_WAIT", "等待红/蓝选择并发送 TEAM_SELECTED", "TEAM_CONFIRMED"],
        ["START_WAIT", "等待启动键与匹配 START_ACK", "MISSION_INIT"],
        ["MISSION_INIT", "加载阵营地图、清空目标表、方框 STOW、云台 HOME", "SEARCH"],
        ["SEARCH", "固定视野/云台/车体分级搜索，维护安全走廊", "TARGET_VERIFY；时间不足→RETURN"],
        ["TARGET_VERIFY", "身份、深度可测性、路径与失败历史检查", "APPROACH；拒绝→SEARCH"],
        ["APPROACH", "规划、弧线对准、停车测深、最终距离动作", "CAPTURE_PREP；异常→RECOVERY"],
        ["CAPTURE_PREP", "底盘零速、方框 READY、再次确认目标", "CAPTURE"],
        ["CAPTURE", "方框降下并进入 HOLD", "VERIFY_CAPTURE"],
        ["VERIFY_CAPTURE", "视觉/运动关系复核", "PLAN_DELIVERY；失败→RECOVERY"],
        ["PLAN_DELIVERY", "规划到本方安全区的低风险路线", "TRANSPORT"],
        ["TRANSPORT", "限速转运、持续监视目标和机构", "SAFEZONE_ALIGN；掉落→RECOVERY"],
        ["SAFEZONE_ALIGN", "对准释放姿态并停车", "RELEASE"],
        ["RELEASE", "方框释放并视觉确认", "TASK_EVALUATE；失败→RECOVERY"],
        ["TASK_EVALUATE", "检查剩余时间、目标与规则", "SEARCH / RETURN / COMPLETE"],
        ["RETURN", "返回指定区域或最近安全终点", "COMPLETE"],
        ["RECOVERY", "停车、评估原因、执行一次有界后退/重新对准/机构复位", "原状态或 SEARCH；超限→FAULT"],
        ["COMPLETE", "四轮停车、方框 STOW、云台 HOME、保持遥测", "人工复位"],
        ["FAULT/ESTOP", "四轮停车、机构安全处置、上报并锁止", "人工排故和复位"],
    ], [36 * mm, 78 * mm, 46 * mm], small=True)]
    story += [heading("7.4 状态机统一转移规则", 2)] + bullets([
        "EMERGENCY_STOP、低电压、严重堵转、关键 IMU 故障或内部错误可从任何状态直接进入 FAULT/ESTOP。",
        "autonomous 通信或运动指令超时从任何运动状态进入锁止故障；remote 短断只停车撤权。",
        "目标丢失、深度无效或路径暂不可行进入 RECOVERY 或 SEARCH，不允许继续按旧观测运动。",
        "RECOVERY 动作必须限定距离、时间和重试次数；同一目标连续失败达到阈值后进入冷却并选择其他目标。",
        "任何舵机动作前确认底盘满足对应静止/低速互锁；任何底盘换向前确认方框处于安全角度。",
        "所有状态进入、退出、原因、目标 identity、动作编号和故障码写入日志；关键事件通过 ACK/NACK 保证幂等。",
    ])
    story += [P("完整策略仍缺少正式赛场几何、计分细则、目标数量、允许时长、机构实测角度和可靠定位误差。相关条件未冻结前均保留为 TODO；实现时应先做单目标闭环，再逐项开放多目标、转运和返航。", "call")]

    story += [heading("8. 安全与故障处理", 1), heading("8.1 安全原则", 2)] + bullets([
        "上电、复位、RDK 失联、传感器异常和故障状态默认停车。",
        "STM32 本地保护优先于任何 RDK 命令，协议不能关闭或放宽限幅、低压、堵转、看门狗和机构软限位。",
        "普通零速用于可恢复停车；EMERGENCY_STOP、低压、严重堵转和关键传感器故障进入锁止。",
        "故障锁止后必须确认现场安全、排除原因并复位 STM32，再重新完成启动握手。",
    ])
    story += [heading("8.2 低电压与采样故障", 2), P("PC3 已按整车主电源入口 10.85～12.60 V 实物标定。ADC 原始值低于 1190（对应 3S 10.50 V、单节 3.50 V）连续 500 ms 锁止；高于 1800 判为采样故障；静态诊断换算使用实测等效 10.950:1 倍率。低压监视上电即运行，不依赖 RDK、按钮或运动许可。锁止后四轮停车且 PA10 持续长鸣，电压恢复不会自动解除。")]
    story += [heading("8.3 堵转、碰撞与脱困", 2), P("本车不安装物理碰撞开关。碰撞风险由机械缓冲、视觉障碍/边界检测、编码器堵转、同侧轮同步误差、速度和持续时间限制共同承担。当前正式固件具备堵转停车；有限时间自动脱困尚未完成。任何脱困动作都必须限制距离、时间、重试次数，并在视觉盲区、持续打滑或机构受力异常时停止。")]
    story += [heading("8.4 程序失控与 IWDG", 2), P("STM32 已接入约 2 s 独立看门狗。主循环只有在关键周期任务正常完成后喂狗；若程序卡死触发复位，上电路径仍保持电机默认关闭并重新执行握手。IWDG 不能替代外部总电源断电，现场必须始终安排人员守在总电源处。")]
    story += [heading("8.5 故障码摘要", 2), table([
        ["范围", "含义"], ["0x0001～0x0005", "协议不兼容、通信/运动超时、急停、UART 持续错误"],
        ["0x0010", "低电压"], ["0x0020～0x0023", "M1～M4 堵转或编码器异常"],
        ["0x0024～0x0025", "左右侧前后轮同步误差或疑似打滑"], ["0x0030", "IMU 关键故障"],
        ["0x0040", "舵机或机构安全故障"], ["0x00F0", "STM32 内部不可恢复错误"],
    ], [42 * mm, 118 * mm])]

    story += [heading("9. 数据、日志与诊断", 1)]
    story += [P("RDK 网关集中记录协议状态、租约、模式切换与遥测；视觉服务记录帧率、推理耗时、目标身份、覆盖率、深度有效点和状态阶段。诊断消息不能刷新正式通信或运动看门狗，也不能改变阵营、启动、速度、舵机或任务状态。比赛构建可禁用有人值守诊断接口。")]
    story += [table([
        ["诊断对象", "最少记录项"],
        ["UART4", "版本、序号、CRC/长度错误、溢出计数、最大帧间隔"],
        ["底盘", "四轮目标/实测速度、PWM、左右融合速度、yaw、动作编号"],
        ["安全", "状态、主故障码、detail、故障前状态、锁止严重度"],
        ["电池", "PC3 原始 ADC、电池状态、标定标志、诊断电压"],
        ["视觉", "帧序号、单调时间、类别/身份、角度、覆盖率、深度样本、阶段"],
    ], [42 * mm, 118 * mm])]

    story += [heading("10. 测试与验收", 1), heading("10.1 已有证据", 2)]
    story += [table([
        ["项目", "当前证据"],
        ["STM32 构建", "Keil 0 Error / 0 Warning；正式 HEX 已生成并记录 SHA-256"],
        ["安全链", "正式 V1、双看门狗、低压、堵转、IMU 新鲜度、急停、IWDG 已接入"],
        ["低压", "10.50 V 边界无误锁；约 10.45 V 锁止并持续长鸣；恢复 12 V 不自动解锁"],
        ["控制", "65 mm 轮前馈、PI、距离、滚动转向和冻结锚点已有实车/联调记录"],
        ["视觉接近", "单次 0.712 m 深度、377 mm 接近成功；原始多距离配置仍待重标定"],
    ], [43 * mm, 117 * mm])]
    story += [heading("10.2 主机与台架测试", 2)] + bullets([
        "协议正常编解码、小端序、CRC 已知向量、单比特破坏、非法长度/版本/枚举/保留位。",
        "随机噪声、漏字节、重复字节、粘连帧、跨块帧头、序号回绕和关键事件幂等。",
        "断开电机动力与舵机 BEC 后验证握手；START_ACK 前四路 PWM 必须为 0。",
        "remote 分别中断心跳和速度帧，确认 400/500 ms 内停车且链路恢复可重新运行。",
        "autonomous 中断心跳或速度帧，确认 400/200 ms 内停车并锁止。",
        "发送急停后继续发送速度命令，确认不能恢复，必须复位和重新握手。",
    ])
    story += [heading("10.3 实车分阶段验收", 2), table([
        ["阶段", "步骤", "通过标准"],
        ["1 静态", "轮离地、舵机断电、网关唯一占串口", "PWM0、无故障、按钮与握手正确"],
        ["2 架空低速", "逐轮方向、编码器符号、remote 死手、急停", "方向一致、超时停车、无持续积分"],
        ["3 底盘落地", "直线、距离、左右/前后滚动转向", "误差进入冻结标准、无异常温升/打滑"],
        ["4 舵机脱杆", "servo-test 下测零点、方向、脉宽、速率", "不碰机械限位，退出关闭脉冲"],
        ["5 视觉接近", "近/中/远、左右偏置、丢目标、过期、深度失败", "先停车后测深，失败零速，停距可复现"],
        ["6 全任务", "搜索、围捕、转运、交付、返回与故障注入", "自主完成且所有故障安全停车"],
    ], [25 * mm, 77 * mm, 58 * mm], small=True)]
    story += [P("每一阶段的实车现象、固件/脚本版本、供电、地面、载荷、测试次数和异常必须写入 docs/test_record.md。仅有编译或主机测试不等于硬件功能完成。", "call")]

    story += [heading("11. 工程管理与代码规范", 1)] + bullets([
        "CubeMX 自动生成区只做必要修改，应用代码写入 USER CODE 区或独立模块；优先通过 .ioc 调整外设。",
        "模块单一职责，使用清晰 if/else、明确枚举与中间变量；复杂位运算需写明输入、输出和示例。",
        "不得在 saved_versions/、根目录旧 main.c 或旧 app_config.h 中继续开发正式功能。",
        "不提交 Keil 对象、链接产物、日志、IDE 私有状态或临时截图；大型整改拆成可审核的小提交。",
        "修改协议、状态值、引脚或参数时同步两端代码、docs/protocol.md、状态文档和测试记录。",
        "每次修改后检查引脚复用、定时器通道、DMA、中断优先级和共享变量并发访问。",
    ])
    story += [heading("11.1 推荐目录边界", 2), table([
        ["路径", "允许职责"],
        ["stm32_firmware/", "底层执行与硬实时安全；不承担图像识别"],
        ["rdk_vision/", "感知、深度、目标观测；不直接产生 PWM"],
        ["rdk_control/", "唯一 UART 网关、模式和语义动作"],
        ["pc_remote_control/", "Windows UI；不得直接打开 RDK UART"],
        ["docs/protocol.md", "两控制器通信唯一协议依据"],
        ["docs/test_record.md", "构建、台架和实车现象的完成证据"],
    ], [50 * mm, 110 * mm])]

    story += [heading("12. 当前完成度与后续计划", 1), table([
        ["能力", "当前状态", "下一步"],
        ["四轮控制与安全链", "正式代码已接入并有实测", "继续比赛负载、高温、粗糙地面与长时间稳定性验证"],
        ["统一网关与遥控", "已实现", "完成所有模式断连、抢占和系统重启回归"],
        ["两路舵机", "协议与测试模式已接入；控制状态机已形成设计草案", "脱杆标定零点、方向、脉宽、速率、软限位、到位判据和 BEC 峰值电流"],
        ["视觉单目标接近", "单次闭环样本成功", "恢复配置下完成 SEARCH/DEPTH 近中远多距离标定与重复性测试"],
        ["完整搜索与任务", "本文已给出策略和状态机草案，代码未完成", "用户评审后实现搜索、目标排序、围捕、转运、交付、返回和故障恢复"],
        ["比赛验收", "未完成", "按规则全流程、多轮、满载、低电量和故障注入测试"],
    ], [42 * mm, 44 * mm, 74 * mm], small=True)]
    story += [heading("12.1 优先级", 2)] + bullets([
        "P0：舵机脱杆与机构安全标定；视觉 SEARCH/DEPTH 多距离标定；保持 autonomous 禁用。",
        "P1：把视觉目标接近接入完整任务状态机，补动作完成事件、精确转角/相对位姿和围捕反馈。",
        "P1：完成满载、电机干扰、RDK 高 CPU/GPU、通信断线、低压、堵转与急停注入。",
        "P2：在底盘和感知基线稳定后，再评估滑移观测、相对轨迹控制或 NMPC；不得绕过 STM32 安全层。",
    ])

    story += [heading("13. 异常时安全停止", 1)]
    story += [P("发生失控、异响、舵机堵转、过流、异常温升或轨迹明显偏离时，按以下优先级处理：", "call")]
    story += [table([
        ["情况", "处置"],
        ["正常中止或模式切换", "执行 sudo robot-mode stop，确认四路 PWM 为 0、两路舵机脉冲关闭"],
        ["仅舵机异常", "立即关闭两路舵机脉冲并切断舵机 BEC"],
        ["底盘异常但软件仍响应", "发送 UI 紧急停止；确认故障锁存，后续速度命令不能恢复"],
        ["软件无响应或持续运动", "立即切断整车总电源；PB5 是蓝方选择键，不能代替急停"],
        ["复位恢复", "排除机械、电气和程序原因后复位 STM32，重启网关并重新完整握手"],
    ], [49 * mm, 111 * mm])]

    story += [heading("附录 A：关键冻结值与 TODO", 1), table([
        ["项目", "当前值/状态"],
        ["UART4", "115200 bit/s，8N1，V1 固定 16 字节帧"],
        ["通信/运动看门狗", "remote 400/500 ms 可恢复停车；autonomous 400/200 ms 故障锁止"],
        ["低压", "PC3 raw<1190 连续 500 ms 锁止；raw>1800 采样故障；倍率 10.950:1"],
        ["轮胎", "65 mm 名义直径；逐轮整数计数与负载滚动周长按实测冻结"],
        ["遥控语义上限", "前进 3000 mm/s、倒车 800 mm/s、滚动转向 60°/s"],
        ["视觉接近", "90% 覆盖率连续 2 帧；停车后连续 3 次左右轮速≤10 mm/s；300 mm 停距"],
        ["舵机", "PC0 方框、PC1 云台；角度零点、方向、脉宽、软限位、速率均待实物冻结"],
        ["电池", "3S 基线；容量、倍率、接口、保险和比赛电池型号仍为 TODO"],
    ], [55 * mm, 105 * mm], small=True)]

    story += [heading("附录 B：依据文件", 1)]
    story += [table([
        ["文件", "用途"],
        ["AGENTS.md", "项目规则、硬件基线、代码边界与交付要求"],
        ["docs/current_development_status.md", "2026-08-28 代码与实车现状"],
        ["docs/protocol.md", "UART4 V1 帧、消息、握手、超时和安全语义"],
        ["docs/chassis_control_algorithm_baseline.md", "四轮 PI、IMU 三环、距离与后续算法边界"],
        ["docs/chassis_65mm_frozen_parameters.md", "65 mm 轮正式参数冻结"],
        ["rdk_control/README.md", "统一网关、模式、部署、验证和停止方法"],
        ["rdk_vision/materials_alignment/README.md", "目标识别、中心范围对准和深度联调"],
        ["docs/test_record.md", "构建、台架和实车测试证据"],
    ], [67 * mm, 93 * mm], small=True)]
    story += [Spacer(1, 8 * mm), P("结论：当前系统已经具备可靠的底盘实时控制、正式 V1 通信和多层安全基础，并完成视觉到单次距离接近的局部闭环验证；两路机构标定、搜索覆盖、全任务状态机和比赛级重复性验证仍是正式参赛前的必要工作。", "call")]
    return story


def main():
    global S
    register_fonts()
    S = styles()
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    frame = Frame(18 * mm, 17 * mm, PAGE_W - 36 * mm, PAGE_H - 34 * mm, id="body")
    doc = DesignDoc(
        str(OUTPUT), pagesize=A4, rightMargin=18 * mm, leftMargin=18 * mm,
        topMargin=18 * mm, bottomMargin=17 * mm, title="智能救援小车软件系统设计说明",
        author="智能救援机器人项目组", subject="软件系统设计基线",
    )
    doc.addPageTemplates([
        PageTemplate(id="cover", frames=[frame], onPage=cover),
        PageTemplate(id="body", frames=[frame], onPage=body_page, autoNextPageTemplate="body"),
    ])
    story = build_story()
    # Cover is first; all subsequent pages use the body template.
    from reportlab.platypus import NextPageTemplate
    first_break = next(i for i, x in enumerate(story) if isinstance(x, PageBreak))
    story.insert(first_break, NextPageTemplate("body"))
    doc.build(story)
    print(OUTPUT)


if __name__ == "__main__":
    main()
