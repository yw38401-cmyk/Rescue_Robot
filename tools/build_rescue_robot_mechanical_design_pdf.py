from pathlib import Path

from PIL import Image as PILImage
from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.platypus import (
    Frame, Image, KeepTogether, NextPageTemplate, PageBreak, PageTemplate,
    Paragraph, Spacer, Table, TableStyle,
)

import build_rescue_robot_software_design_pdf as design


ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT / "assets" / "mechanical_design"
OUTPUT = ROOT / "output" / "pdf" / "智能救援小车机械设计说明_项目交流版_实物图增强.pdf"
PAGE_W, PAGE_H = A4


def cover(canvas, doc):
    canvas.saveState()
    canvas.setFillColor(colors.white)
    canvas.rect(0, 0, PAGE_W, PAGE_H, fill=1, stroke=0)
    canvas.setFillColor(colors.black)
    canvas.setFont("CN", 16)
    canvas.drawCentredString(PAGE_W / 2, PAGE_H - 69 * mm, "2027 年第十届中国大学生工程实践与创新能力大赛")
    canvas.setFont("CN", 14.5)
    canvas.drawCentredString(PAGE_W / 2, PAGE_H - 84 * mm, "智能+工程创新赛道")
    canvas.setFont("CN-Bold", 27)
    canvas.drawCentredString(PAGE_W / 2, PAGE_H - 111 * mm, "智能救援小车")
    canvas.setFont("CN-Bold", 25)
    canvas.drawCentredString(PAGE_W / 2, PAGE_H - 137 * mm, "机械设计说明书")
    canvas.restoreState()


def toc_page(canvas, doc):
    pass


def body_page(canvas, doc):
    canvas.saveState()
    canvas.setStrokeColor(design.MID_GRAY)
    canvas.line(18 * mm, PAGE_H - 15 * mm, PAGE_W - 18 * mm, PAGE_H - 15 * mm)
    canvas.setFillColor(colors.HexColor("#607080"))
    canvas.setFont("CN", 7.5)
    canvas.drawString(18 * mm, PAGE_H - 11 * mm, "智能救援小车机械设计说明书")
    canvas.drawString(18 * mm, 10 * mm, "机械设计基线 · 尺寸、材料与装配公差以正式图纸和实物验收为准")
    canvas.drawRightString(PAGE_W - 18 * mm, 10 * mm, f"第 {doc.page} 页")
    canvas.restoreState()


def toc_entries(items, title=False):
    title_style = ParagraphStyle(
        "MechTocTitle", fontName="CN-Bold", fontSize=20, leading=25,
        alignment=TA_CENTER, textColor=colors.black, spaceAfter=4 * mm,
    )
    level1 = ParagraphStyle(
        "MechToc1", fontName="CN-Bold", fontSize=10.5, leading=13.8,
        leftIndent=10 * mm, textColor=colors.black, spaceBefore=0.6 * mm,
    )
    level2 = ParagraphStyle(
        "MechToc2", fontName="CN", fontSize=8.6, leading=10.7,
        leftIndent=20 * mm, textColor=colors.HexColor("#222222"),
    )
    result = [Spacer(1, 8 * mm), Paragraph("目　录", title_style)] if title else []
    for level, text in items:
        result.append(Paragraph(text, {1: level1, 2: level2}[level]))
    return result


def photo(filename, caption, max_w=154 * mm, max_h=70 * mm):
    path = ASSET / filename
    with PILImage.open(path) as im:
        w, h = im.size
    scale = min(max_w / w, max_h / h)
    img = Image(str(path), width=w * scale, height=h * scale)
    img.hAlign = "CENTER"
    cap = Paragraph(caption, ParagraphStyle(
        "MechCaption", fontName="CN", fontSize=7.5, leading=10,
        alignment=TA_CENTER, textColor=colors.HexColor("#607080"),
        spaceBefore=1.2 * mm, spaceAfter=1.6 * mm,
    ))
    return KeepTogether([img, cap])


def chapter_photo(title_flowable, filename, caption, max_w=154 * mm, max_h=70 * mm):
    """Keep a chapter heading with its opening figure to avoid an orphaned title."""
    return KeepTogether([title_flowable, photo(filename, caption, max_w=max_w, max_h=max_h)])


def photo_pair(left_filename, left_caption, right_filename, right_caption,
               cell_w=77 * mm, max_h=54 * mm):
    """Place two related prototype photographs on one row with separate captions."""
    caption_style = ParagraphStyle(
        "MechPairCaption", fontName="CN", fontSize=7.1, leading=9.2,
        alignment=TA_CENTER, textColor=colors.HexColor("#607080"),
    )

    def image_cell(filename):
        path = ASSET / filename
        with PILImage.open(path) as im:
            w, h = im.size
        scale = min((cell_w - 3 * mm) / w, max_h / h)
        item = Image(str(path), width=w * scale, height=h * scale)
        item.hAlign = "CENTER"
        return item

    grid = Table([
        [image_cell(left_filename), image_cell(right_filename)],
        [Paragraph(left_caption, caption_style), Paragraph(right_caption, caption_style)],
    ], colWidths=[cell_w, cell_w], hAlign="CENTER", splitByRow=0)
    grid.setStyle(TableStyle([
        ("VALIGN", (0, 0), (-1, -1), "BOTTOM"),
        ("LEFTPADDING", (0, 0), (-1, -1), 1 * mm),
        ("RIGHTPADDING", (0, 0), (-1, -1), 1 * mm),
        ("TOPPADDING", (0, 0), (-1, 0), 0),
        ("BOTTOMPADDING", (0, 0), (-1, 0), 1.1 * mm),
        ("TOPPADDING", (0, 1), (-1, 1), 0),
        ("BOTTOMPADDING", (0, 1), (-1, 1), 1.8 * mm),
    ]))
    return KeepTogether([grid])


def note(title, body):
    ts = ParagraphStyle("MechNoteTitle", fontName="CN-Bold", fontSize=8.2, leading=10.5, textColor=design.NAVY)
    bs = ParagraphStyle("MechNoteBody", fontName="CN", fontSize=8.1, leading=11.2, textColor=design.TEXT)
    t = Table([[Paragraph(title, ts)], [Paragraph(body, bs)]], colWidths=[160 * mm], hAlign="LEFT", splitByRow=0)
    t.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#DCE8F1")),
        ("BACKGROUND", (0, 1), (-1, 1), colors.HexColor("#F4F6F8")),
        ("BOX", (0, 0), (-1, -1), 0.6, colors.HexColor("#8FA6B8")),
        ("LINEBELOW", (0, 0), (-1, 0), 0.4, colors.HexColor("#8FA6B8")),
        ("LEFTPADDING", (0, 0), (-1, -1), 3 * mm),
        ("RIGHTPADDING", (0, 0), (-1, -1), 3 * mm),
        ("TOPPADDING", (0, 0), (-1, -1), 1.2 * mm),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 1.2 * mm),
    ]))
    return t


def build_story():
    P, heading, table, bullets = design.P, design.heading, design.table, design.bullets
    story = [Spacer(1, PAGE_H - 55 * mm), NextPageTemplate("toc"), PageBreak()]
    story += toc_entries([
        (1, "1.　项目概述与设计目标"),
        (2, "1.1　机械任务与说明范围"),
        (2, "1.2　总体设计原则"),
        (2, "1.3　结构设计亮点"),
        (1, "2.　整车总体布局"),
        (2, "2.1　双层板式架构"),
        (2, "2.2　功能分区与空间流线"),
        (2, "2.3　装配与维护边界"),
        (1, "3.　底板与承载结构"),
        (2, "3.1　底板轮廓设计"),
        (2, "3.2　开孔与安装基准"),
        (2, "3.3　刚度、重量与安全边缘"),
        (1, "4.　顶板与层间结构"),
        (2, "4.1　顶板功能"),
        (2, "4.2　支柱与载荷传递"),
        (2, "4.3　上层设备维护"),
        (1, "5.　四轮驱动与行走机构"),
        (2, "5.1　四轮滑移转向布局"),
        (2, "5.2　电机轮组安装"),
        (2, "5.3　接地与越障设计"),
        (1, "6.　电池仓与控制板堆叠"),
        (2, "6.1　垂向空间复用"),
        (2, "6.2　低重心与防护"),
        (2, "6.3　拆装、散热和线束"),
    ], title=True)
    # 目录连续排在同一页，不再为后半部分强制创建空白续页。
    story.append(Spacer(1, 0))
    story += toc_entries([
        (1, "7.　RDK与计算单元布置"),
        (2, "7.1　顶层独立安装"),
        (2, "7.2　散热与接口可达性"),
        (2, "7.3　重心与防撞设计"),
        (1, "8.　相机云台设计"),
        (2, "8.1　云台支架结构"),
        (2, "8.2　视野与运动包络"),
        (2, "8.3　标定与维护"),
        (1, "9.　前置套取机构"),
        (2, "9.1　机构形式与任务"),
        (2, "9.2　连续摆动与接触设计"),
        (2, "9.3　合规与安全边界"),
        (1, "10.　空间利用与重心设计"),
        (2, "10.1　紧凑化设计方法"),
        (2, "10.2　载荷分布与稳定性"),
        (2, "10.3　机构姿态包络"),
        (1, "11.　装配、线束与可维护性"),
        (2, "11.1　装配顺序"),
        (2, "11.2　紧固与应力释放"),
        (2, "11.3　模块化维护"),
        (1, "12.　验证、风险与安全停止"),
        (2, "12.1　机械验证计划"),
        (2, "12.2　主要风险与改进"),
        (2, "12.3　异常时安全停止"),
        (1, "附录：机械设计术语"),
        (1, "附录：实物结构照片对照"),
    ], title=False)
    story += [NextPageTemplate("body"), PageBreak()]

    # 第4页
    story += [heading("1. 项目概述与设计目标", 1), heading("1.1 机械任务与说明范围", 2)]
    story += [P("本项目机械系统为自主感知、四轮运动、目标套取与转运提供稳定载体。结构设计不仅要容纳电池、控制板、上位计算、相机和两路机构，还要兼顾尺寸包络、重心、散热、线束、越障和快速维护。")]
    story += [table([
        ["设计目标", "机械响应"],
        ["紧凑布局", "使用双层板与局部堆叠复用垂向空间，减少平面占用"],
        ["稳定运动", "四轮对称布置，主要质量靠近车体中部和低位"],
        ["任务适配", "前置套取机构与相机云台分别承担目标交互和观察"],
        ["可维护性", "板卡、线束、轮组和机构采用明确安装边界与可达紧固点"],
        ["默认安全", "圆角、限位、防松和快速断电位置共同降低现场风险"],
    ], [40 * mm, 120 * mm])]
    story += [heading("1.2 总体设计原则", 2)] + bullets([
        "先确定整车功能区和运动包络，再分配安装孔、支柱与线束通道。",
        "承载件、定位件和防护件职责分开，避免单个薄板同时承担全部功能。",
        "重量、刚度、散热与维护同时评审，不以局部最轻或最紧凑作为唯一目标。",
        "未由实物或正式图纸确认的尺寸、材料和公差不在说明中冻结。",
    ])
    story += [heading("1.3 结构设计亮点", 2), table([
        ["亮点", "价值"],
        ["电池仓与控制板堆叠", "把低位大体积电池与上方控制区域组合，压缩占地并保持重心较低"],
        ["RDK顶层独立布置", "释放层间空间，便于散热、接线和替换，并减少对底盘功率区的干扰"],
        ["双层模块化车架", "底层承载动力与电源，上层承载计算与视觉，结构和维护边界清晰"],
        ["前置连续摆动机构", "同一机构兼顾接近、限制目标逃逸、转运和释放姿态"],
    ], [48 * mm, 112 * mm])]
    story += [note("设计边界", "本文展示方案逻辑和结构优点。制造尺寸、孔位、公差、紧固件规格和材料牌号仍以受控二维图、三维模型与最终实物为准。")]
    story.append(Spacer(1, 2 * mm))

    # 第5页
    story += [heading("2. 整车总体布局", 1)]
    story += [heading("2.1 双层板式架构", 2)] + bullets([
        "底板构成四轮、电机、电池及实时控制系统的主承载面；顶板为计算和视觉设备提供独立安装面。",
        "层间支柱把上层载荷传到底板，并形成可利用的设备舱、线束通道和检修空间。",
        "前端为目标交互区，中部为计算与电源区，两侧和四角保留轮组及机构运动空间。",
    ])
    story += [note("布局评审方法", "以整车三视图为入口，分别检查外包络、机构扫掠、轮组接地和常用接口可达性；三项视图结论必须与最终装配姿态一致，不能只依赖单一观察方向。")]
    story += [photo("vehicle_views.png", "图 2-1 整车俯视、侧视与正视布局", max_h=60 * mm)]
    story += [photo("real_vehicle.jpg", "图 2-2 当前样车实物总览：双层车架、四轮底盘、上层视觉与前置机构", max_h=66 * mm)]
    story += [P(
        "实物图可以看到各功能区已经按前部任务、中部承载和顶部感知进行布置。当前线束仍属于联调状态，正式装车时还需要补齐分组固定、接口应力释放和活动范围检查。",
        "s",
    )]
    story += [heading("2.2 功能分区与空间流线", 2), table([
        ["区域", "主要部件", "布局价值"],
        ["前部任务区", "套取机构、相机云台", "缩短观察到接触的空间链路，避免目标进入车体内部"],
        ["中部承载区", "电池、控制板、支柱", "集中主要质量，缩短动力和控制线束"],
        ["顶部计算区", "RDK与接口", "散热条件好、接口可达，不挤占电池与执行器空间"],
        ["四周运动区", "四轮、电机与缓冲边缘", "保证接地、转向和碰撞缓冲空间"],
    ], [32 * mm, 55 * mm, 73 * mm], small=True)]
    story += [heading("2.3 装配与维护边界", 2)] + bullets([
        "整车可按轮组、底板舱、顶层计算、云台和套取机构拆分，局部维修不要求完全解体。",
        "所有常用接口从车体外侧或上方可达，拆板前能够先断开电池和机构电源。",
        "运动件、插头和线束均需在全部姿态下检查，不以单张静态装配图代替包络验证。",
    ])
    story.append(Spacer(1, 2 * mm))

    # 第6页
    story += [heading("3. 底板与承载结构", 1)]
    story += [heading("3.1 底板轮廓设计", 2)] + bullets([
        "大面积连续平面用于形成基础刚度，并为电机支架、电池仓、控制板和层间支柱提供共同基准。",
        "侧边开口和中部减重区域兼顾部件避让、线束穿行与重量控制，圆角降低应力集中和划伤风险。",
        "轮组附近保留安装与工具空间，避免紧固件被顶层结构遮挡。",
    ])
    story += [photo("base_plate.png", "图 3-1 底板轮廓与安装孔布局", max_h=79 * mm)]
    story += [heading("3.2 开孔与安装基准", 2), table([
        ["孔位类别", "作用", "设计要求"],
        ["主支柱孔", "定位上下层板并传递载荷", "形成稳定基准，避免靠板边摩擦定位"],
        ["轮组安装孔", "固定电机支架或局部支撑", "左右对应、孔距一致并保留调整检查"],
        ["设备孔", "固定电池仓、控制板及附件", "与焊点、接头和线束弯折区错开"],
        ["通孔与开口", "减重、穿线或工具进入", "边缘圆滑，不削弱关键载荷路径"],
    ], [35 * mm, 56 * mm, 69 * mm], small=True)]
    story += [heading("3.3 刚度、重量与安全边缘", 2)] + bullets([
        "板厚和材料需通过整车载荷、局部支柱间距和冲击场景确定，不能只按静态不变形判断。",
        "电池和电机附近优先保留连续材料；大开口周围检查裂纹、翘曲和紧固后局部变形。",
        "外缘、槽口和孔口加工后去毛刺，电池及线束接触处增加绝缘与耐磨保护。",
    ])
    story.append(Spacer(1, 2 * mm))

    # 第7页
    story += [heading("4. 顶板与层间结构", 1)]
    story += [heading("4.1 顶板功能", 2)] + bullets([
        "顶板不是简单盖板，而是RDK、相机相关结构和线束固定点的独立承载面。",
        "T形轮廓减少不必要材料，同时在设备安装区保留连续平面与边缘支撑。",
        "局部内收为轮组、云台或接口留出避让区域，降低整车宽度和运动干涉。",
    ])
    story += [note("层间结构检查", "顶板载荷应经支柱传入底板，装配后不得依靠强行拧紧消除孔位偏差。板面按压、轮组振动和机构动作后均需复查支柱松动与板件翘曲。")]
    story += [photo("top_plate.png", "图 4-1 顶板轮廓与设备安装区域", max_h=72 * mm)]
    story += [heading("4.2 支柱与载荷传递", 2), table([
        ["设计点", "作用", "检查方法"],
        ["支柱成组布置", "形成稳定支撑多边形，抑制顶板扭转", "轻载按压与连续运行后复查松动"],
        ["上下孔位同基准", "降低装配强拉导致的板翘曲", "自然落位后再交叉紧固"],
        ["局部设备支柱", "隔离板底焊点并形成散热间隙", "检查绝缘、高度一致和工具可达"],
        ["防松措施", "承受轮胎振动和机构冲击", "重复运行后做扭矩标记复核"],
    ], [38 * mm, 64 * mm, 58 * mm], small=True)]
    story += [heading("4.3 上层设备维护", 2)] + bullets([
        "顶层设备可从上方独立拆装，不需要先拆电机或电池仓。",
        "接口朝向应允许插拔，线束长度满足翻开或抬起顶板后的检修姿态。",
        "任何保护罩都应保留散热风道，并避免成为整车最高点或碰撞先接触点。",
    ])
    story += [note("优势总结", "双层结构把承载、计算、动力和任务机构分区，既提高空间利用率，也让故障定位与模块替换更直观。")]
    story.append(Spacer(1, 2 * mm))

    # 第8页
    story += [heading("5. 四轮驱动与行走机构", 1)]
    story += [heading("5.1 四轮滑移转向布局", 2)] + bullets([
        "四个轮组分别位于车体四角，同侧前后轮协同实现直行、后退和滑移转向。",
        "相较从动支撑轮方案，四轮驱动提升目标拖动、低速起步和越过小障碍时的牵引冗余。",
        "左右对称布局便于保持横向重心居中，也便于单轮更换和逐轮检查。",
    ])
    story += [photo("motor_wheel.png", "图 5-1 电机、支架与橡胶轮组合", max_h=76 * mm)]
    story += [photo("real_motor_wheel.jpg", "图 5-2 MG310电机、支架与65 mm橡胶轮实物安装", max_h=60 * mm)]
    story += [P(
        "照片中的电机与车轮安装关系便于从外侧检查轮毂、支架和编码器端。轮组最终验收仍要在四轮落地状态下确认共同接地、轴线和平行度。",
        "s",
    )]
    story += [heading("5.2 电机轮组安装", 2), table([
        ["对象", "机械要求", "验证重点"],
        ["电机支架", "定位可靠、受力面贴合、紧固件防松", "负载运行后无位移和裂纹"],
        ["轮毂连接", "轴向锁止明确，不依赖过度夹紧", "正反转无松脱和明显摆动"],
        ["四轮位置", "轴线平行、同侧前后轮方向一致", "架空和落地分别核对"],
        ["轮胎", "弹性、纹路和宽度匹配地面与滑移转向", "磨损、温升和有效接地"],
    ], [36 * mm, 69 * mm, 55 * mm], small=True)]
    story += [heading("5.3 接地与越障设计", 2)] + bullets([
        "四轮必须在最终配重下共同接地，不能用提高某一路驱动力掩盖支架高度误差。",
        "底板、线束和前置机构最低点需高于常见障碍的动态包络，并考虑轮胎压缩和车身俯仰。",
        "换轮、电池或机构后重新检查轮间干涉、转向阻力、轴载和整车高度。",
    ])
    story.append(Spacer(1, 2 * mm))

    # 第9页
    story += [heading("6. 电池仓与控制板堆叠", 1)]
    story += [heading("6.1 垂向空间复用", 2)] + bullets([
        "电池占用连续体积，若与控制板平铺会显著挤压底盘平面。方案通过局部框架在电池上方形成第二安装面，实现同一投影区域的垂向复用。",
        "控制板与电池之间保留绝缘、散热和插头空间；支柱承担上层载荷，不让板卡直接压在电池外壳上。",
        "堆叠后释放的平面空间可用于线束转弯、稳压模块、机构避让或结构减重。",
    ])
    story += [note("堆叠设计判据", "有效堆叠必须同时满足独立承载、板底绝缘、电池可取出、总电源可快速断开和热量可释放；只缩短投影尺寸但遮挡接口或压迫电池不属于合格紧凑化。")]
    story += [photo("battery_control_stack.png", "图 6-1 电池仓与控制板的局部堆叠方案", max_h=79 * mm)]
    story += [photo("real_battery_stack.jpg", "图 6-2 电池仓上方独立承载板卡的实物堆叠状态", max_h=61 * mm)]
    story += [P(
        "实物中电池保持在低位，板卡由独立框架和支柱承载，没有直接压在电池外壳上。该结构节省了底板平面，但必须继续检查板底绝缘、电池取出路径和线束弯折余量。",
        "s",
    )]
    story += [heading("6.2 低重心与防护", 2), table([
        ["设计点", "优势", "必须控制的风险"],
        ["电池低位放置", "主要质量靠近底板，降低俯仰和转向时的倾覆趋势", "固定可靠，不与底板或紧固件磨损"],
        ["控制板上置", "接口更易观察与维护，避免占用独立平面", "板底绝缘、支柱等高、不能承受电池膨胀力"],
        ["框架围护", "限制横向窜动并提供上层支撑", "开口需满足电池拆装与快速断电"],
        ["局部集中", "缩短电源到控制板和驱动的线束", "热源分离并保留空气流动"],
    ], [38 * mm, 60 * mm, 62 * mm], small=True)]
    story += [heading("6.3 拆装、散热和线束", 2)] + bullets([
        "电池必须在不拆轮组的条件下取出，固定带或挡板不能遮挡总电源断开位置。",
        "控制板接口朝外或朝上，调试与维护不需要把探头伸入电池端子附近。",
        "动力线与信号线分侧进入，线束在堆叠框架处设置耐磨保护和应力释放。",
    ])
    story += [note("突出优点", "该堆叠不是简单把两件部件上下叠放，而是用独立承载框架复用投影面积：既压缩空间，又保持电池低位、控制板可达和模块可拆。")]
    story.append(Spacer(1, 2 * mm))

    # 第10页
    story += [heading("7. RDK与计算单元布置", 1)]
    story += [heading("7.1 顶层独立安装", 2)] + bullets([
        "RDK布置在顶板上方，使其与底层电机、驱动和电池区域形成明确层级，避免抢占低位连续空间。",
        "独立安装面便于更换板卡、观察指示状态和接入调试线，不需要拆开动力舱。",
        "安装位置靠近车体中心线，降低左右载荷偏置，同时与云台和套取机构扫掠区保持距离。",
    ])
    story += [photo("rdk_layout.png", "图 7-1 RDK及计算相关板卡的顶层布置", max_h=84 * mm)]
    story += [photo_pair(
        "real_rdk_close.jpg", "图 7-2 RDK X5与散热器的局部安装",
        "real_rdk_layout.jpg", "图 7-3 RDK、相机支架和接口的侧向关系",
        max_h=52 * mm,
    )]
    story += [P(
        "两张实物图说明RDK已经布置在车体上层，散热器和常用接口能够从上方接近。正式线束需要在接口附近增加固定点，避免调试线和相机排线把拉力传到板端插座。",
        "s",
    )]
    story += [heading("7.2 散热与接口可达性", 2), table([
        ["项目", "设计措施", "带来的价值"],
        ["散热面", "板卡上方和四周保留空气空间，不以密闭罩压住散热区域", "降低持续计算时热量积聚"],
        ["接口朝向", "电源、相机、通信和调试接口朝可插拔方向", "缩短维护时间并减少接头侧向受力"],
        ["线束固定", "接口附近设置第一处应力释放，预留合理弯折半径", "振动时不由板端插座承受拉力"],
        ["板底隔离", "使用绝缘支柱，保持焊点和结构件间隙", "防止短路并便于清洁检查"],
    ], [32 * mm, 75 * mm, 53 * mm], small=True)]
    story += [heading("7.3 重心与防撞设计", 2)] + bullets([
        "RDK虽位于上层，但其平面位置尽量居中；较重电池保持低位以抵消上层设备对重心的影响。",
        "板卡和接口不应成为整车最外侧碰撞点，必要时使用轻量化护框但不封闭风道。",
        "相机、线束或散热器变更后重新测量最高点及全部机构姿态下的外包络。",
    ])
    story.append(Spacer(1, 2 * mm))

    # 第11页
    story += [heading("8. 相机云台设计", 1)]
    story += [heading("8.1 云台支架结构", 2)] + bullets([
        "支架由设备安装面、转动连接区和车体连接面组成，使相机固定、舵机轴线和车架安装分别可调。",
        "折弯或立板结构在较小材料用量下提供空间刚度，避免相机振动直接放大为识别框抖动。",
        "多组孔位用于装配适配与标定，但正式状态应使用唯一受控孔位和防松方式。",
    ])
    story += [note("视觉结构一致性", "相机机械零位、车体中心线和识别标定共同构成视觉基准。支架复装、碰撞或紧固位置变化后，应先复核机械关系，再判断是否需要重新标定。")]
    story += [photo("camera_gimbal.png", "图 8-1 相机云台支架结构", max_h=83 * mm)]
    story += [photo("real_camera_gimbal.jpg", "图 8-2 GS130W双目相机、支架与云台舵机实物", max_h=62 * mm)]
    story += [P(
        "正面照片可以直接核对双目相机相对车体中心的位置、支架宽度和舵机安装关系。排线在云台转动时不能折死或卷入转轴，最终软限位应小于实物机械极限。",
        "s",
    )]
    story += [heading("8.2 视野与运动包络", 2), table([
        ["检查项", "要求", "风险控制"],
        ["镜头视野", "车体和机构不过度遮挡近场与目标区域", "用实际图像确认，不只看CAD视线"],
        ["转动范围", "有效角度覆盖搜索和对准需要", "软限位小于机械极限，避免撞线"],
        ["线束余量", "全行程内不拉紧、不夹伤、不卷入", "线束在转轴附近形成受控弯曲环"],
        ["碰撞保护", "镜头不成为车体最前或最高的无保护点", "轻量护框不进入视野和散热区"],
    ], [35 * mm, 64 * mm, 61 * mm], small=True)]
    story += [heading("8.3 标定与维护", 2)] + bullets([
        "相机支架拆装后需重新确认机械零位、车体中心关系和识别区域。",
        "初次驱动云台时卸载或低速小范围运行，确认方向和软限位后再安装完整线束。",
        "紧固后检查图像是否因结构共振产生周期抖动，必要时调整支撑而不是仅做软件滤波。",
    ])
    story.append(Spacer(1, 2 * mm))

    # 第12页
    story += [heading("9. 前置套取机构", 1)]
    story += [heading("9.1 机构形式与任务", 2)] + bullets([
        "前置方框通过单转轴连续摆动，在接近目标时打开，在目标进入作用区后下放形成侧向限制，并在转运完成后抬起释放。",
        "目标始终由地面承重，机构用于围挡、引导和拖移，不把目标托举到车体上。",
        "大开口结构提高不同目标姿态的容纳能力，也便于相机观察目标是否仍在作用区。",
    ])
    story += [photo("capture_mechanism.png", "图 9-1 前置方框式套取机构", max_h=78 * mm)]
    story += [photo("real_capture_mechanism.jpg", "图 9-2 前置方框、驱动舵机与车体前端的实物关系", max_h=48 * mm)]
    story += [P(
        "实物图显示方框位于两前轮之间并伸出车体前方，目标接触区域清楚。后续需要在全部摆动范围内检查方框与轮胎、地面、相机视野及舵机线束是否干涉。",
        "s",
    )]
    story += [heading("9.2 连续摆动与接触设计", 2), table([
        ["阶段", "机构姿态", "机械关注点"],
        ["搜索与越障", "机构抬起并远离地面", "不能进入相机视野或整车高度禁区"],
        ["接近目标", "按受限速度连续下放", "避免边缘撞击目标或地面"],
        ["围挡转运", "保持有余量的工作姿态", "不依靠舵机堵转夹紧，目标仍由地面承重"],
        ["释放退出", "平稳抬起后底盘离开", "线束、连杆和方框无回弹干涉"],
    ], [34 * mm, 55 * mm, 71 * mm], small=True)]
    story += [heading("9.3 合规与安全边界", 2)] + bullets([
        "接触边缘应圆滑或增加柔性层，避免损伤比赛目标和场地。",
        "机械硬限位与软件软限位共同限制行程，舵机不能长时间顶住终点。",
        "最终动作是否属于允许的围捕/拖移方式仍需以裁判或组委会确认结果为准。",
        "机构卡滞、结构松动或线束卷入时立即停车并物理断电，禁止带电手动扳动。",
    ])
    story.append(Spacer(1, 2 * mm))

    # 第13页
    story += [heading("10. 空间利用与重心设计", 1), heading("10.1 紧凑化设计方法", 2)]
    story += [table([
        ["方法", "本车应用", "设计收益"],
        ["垂向复用", "电池低位、控制板位于独立上层框架", "减少平面占用并保持维护通道"],
        ["功能分层", "底板承担动力与电源，顶板承担计算与视觉", "缩短相关线束，减小互相遮挡"],
        ["轮廓内收", "顶板和底板对运动件做局部避让", "在保留刚度的同时控制外包络"],
        ["模块共享基准", "支柱、板卡和机构围绕统一安装面组织", "减少转接件和重复支撑"],
    ], [36 * mm, 69 * mm, 55 * mm], small=True)]
    story += [heading("10.2 载荷分布与稳定性", 2)] + bullets([
        "电池、电机等质量较大的部件尽量靠近底板；RDK和相机位于上层但靠近车体中心线。",
        "前置机构会改变纵向载荷，最终比赛状态应在机构高位和工作位分别检查前后轴载荷。",
        "横向载荷大致对称有利于四轮共同接地和直线一致性，但装配偏差仍需通过逐角称重或接地检查确认。",
    ])
    story += [note("质心评估方法", "纵向质心可由前后轴载荷与轴距估算；横向质心应使用左右或四角可靠称重。任何电池、轮胎、机构、相机或防护件更换后都应按最终状态复测。")]
    story += [heading("10.3 机构姿态包络", 2), table([
        ["姿态", "检查对象", "通过条件"],
        ["静止收纳", "整车长宽高、按钮、线束与突出紧固件", "全部位于允许包络内"],
        ["云台全行程", "镜头、护框、线束和RDK区域", "无碰撞、拉扯或视野遮挡"],
        ["套取机构全行程", "最低点、最高点、轮胎和地面", "无刮地、抬升目标或结构干涉"],
        ["越障俯仰", "底板、电池、机构和线束最低点", "动态状态仍保留安全余量"],
    ], [36 * mm, 72 * mm, 52 * mm], small=True)]
    story += [heading("设计优势归纳", 2)] + bullets([
        "紧凑化来自有目的的分层与堆叠，而不是牺牲散热、绝缘或维修空间。",
        "主要质量低位、计算单元居中、任务机构前置，使运动稳定性与任务可达性取得平衡。",
    ])
    story += [heading("布局方案权衡", 2), table([
        ["方案", "主要特点", "本车判断"],
        ["全部平铺", "高度较低但需要更大连续平面，线束跨度和外包络容易增加", "不利于在有限底盘内同时容纳电池、控制和机构"],
        ["全部集中堆叠", "投影最小，但热量、重心和检修路径容易互相冲突", "不采用无分区的高塔式集中布局"],
        ["分层加局部堆叠", "重件低位、计算上置，局部框架复用空间并保留接口", "兼顾紧凑、稳定、散热和可维护性"],
        ["设备外悬", "接口容易接近，但增加碰撞风险和尺寸包络", "仅任务机构按需要前置，其余设备尽量收在车体内"],
    ], [35 * mm, 70 * mm, 55 * mm], small=True)]
    story.append(Spacer(1, 2 * mm))

    # 第14页
    story += [heading("11. 装配、线束与可维护性", 1), heading("11.1 装配顺序", 2), table([
        ["阶段", "主要操作", "质量门槛"],
        ["底板准备", "去毛刺、检查平面和孔位、安装绝缘与支柱", "无锐边、翘曲和孔位强拉"],
        ["轮组安装", "装四套电机支架与车轮，检查轴线和防松", "四轮转动顺畅并共同接地"],
        ["低层设备", "固定电池仓、控制板和电源相关模块", "绝缘、拆装和断电路径清晰"],
        ["顶层设备", "安装顶板、RDK、云台及线束", "接口可达、散热和运动包络合格"],
        ["任务机构", "安装套取机构并进行卸载小范围测试", "方向、限位和无干涉通过"],
        ["整车复核", "检查包络、轴载、线束、紧固和标识", "形成可追溯装配记录"],
    ], [33 * mm, 77 * mm, 50 * mm], small=True)]
    story += [heading("11.2 紧固与应力释放", 2)] + bullets([
        "关键支柱和电机支架使用交叉顺序紧固，避免把板件拉弯后强行锁住。",
        "振动部位采用合适防松方式并做位置标记；塑料件和板卡不以过大紧固力换取防松。",
        "所有线束在连接器附近设置应力释放，活动线束按最大姿态留余量并防止夹伤。",
        "电池固定件承受加减速和碰撞载荷，但拆卸时不需要剪断正式线束。",
    ])
    story += [heading("11.3 模块化维护", 2), table([
        ["模块", "维护优势", "复装后检查"],
        ["轮组", "单角可拆，不影响顶层计算设备", "方向、轴向锁止与接地"],
        ["电池/控制板堆叠", "同一区域分层检修，接口集中", "绝缘、固定、线束和散热"],
        ["RDK顶层", "上方直接访问，替换不拆动力舱", "接口、散热、中心位置和最高点"],
        ["云台与套取机构", "分别独立拆装与标定", "机械零位、软限位和扫掠包络"],
    ], [40 * mm, 65 * mm, 55 * mm], small=True)]
    story += [heading("现场检查清单", 2)] + bullets([
        "轮胎无松脱，支架与支柱标记未移动；电池无鼓包、磨损或窜动。",
        "板卡不接触金属结构，线束不触碰轮胎、转轴和机构边缘。",
        "RDK散热区无遮挡，云台与套取机构手动低速检查无卡滞。",
    ])
    story.append(Spacer(1, 2 * mm))

    # 第15页
    story += [heading("12. 验证、风险与安全停止", 1), heading("12.1 机械验证计划", 2), table([
        ["阶段", "验证内容", "通过条件"],
        ["静态装配", "外观、孔位、绝缘、防松、四轮接地和手动运动包络", "无干涉、锐边和明显装配应力"],
        ["架空低速", "逐轮方向、摆动、振动、云台和套取机构", "停车可靠，无松动和线束拉扯"],
        ["低速落地", "直行、转向、换向、制动和机构联动", "结构稳定，四轮接地可解释"],
        ["越障与载荷", "最终配重下跨越场地障碍并拖移等效目标", "底盘和机构不触地，温升与变形可接受"],
        ["连续运行", "多轮任务时长、紧固件、轮胎、轴载和最高点复查", "无累积松动、裂纹和危险磨损"],
    ], [34 * mm, 78 * mm, 48 * mm], small=True)]
    story += [heading("12.2 主要风险与改进", 2), table([
        ["风险", "影响", "改进方向"],
        ["最终尺寸尚未冻结", "线束或机构姿态可能消耗包络余量", "最终装配后遍历全部姿态复测"],
        ["堆叠区热量与绝缘", "板卡与电池邻近会增加维护和热风险", "保留间隙、隔热绝缘并做连续温升记录"],
        ["四轮接地误差", "造成打滑、内耗和方向重复性下降", "复核支架、轮轴平行度与最终轴载"],
        ["前置机构合规性", "可能被误解为抓取或抬升", "用实物动作向裁判确认并限制工作姿态"],
        ["上层设备防撞", "RDK、相机或接口受碰撞损伤", "增加轻量护框并保持散热与视野"],
    ], [36 * mm, 62 * mm, 62 * mm], small=True)]
    story += [heading("12.3 异常时安全停止", 2), table([
        ["异常现象", "立即动作", "恢复条件"],
        ["持续运动或方向异常", "立即操作车外总开关或断开主电源", "架空检查轮组、控制和停车行为"],
        ["机构卡滞或卷线", "先停车并物理断电，禁止带电扳动", "解除机械载荷并复查限位、线束与紧固"],
        ["电池窜动、鼓包或异味", "物理断电并隔离电池，不继续充放电", "由合格人员检查并更换受损部件"],
        ["板件裂纹、轮组松动", "停止整车运行，不用加力或软件补偿继续测试", "完成结构修复并从静态检查重新验收"],
    ], [43 * mm, 61 * mm, 56 * mm], small=True)]
    story += [heading("附录：机械设计术语", 1), table([
        ["术语", "说明"],
        ["运动包络", "部件在全部允许姿态中占据的空间集合，不等于单一静态外形"],
        ["载荷路径", "外力从部件经支架、支柱和板件传递到车架的实际路径"],
        ["应力释放", "由线夹、扎带座或结构件承担拉力，避免连接器和焊点直接受力"],
        ["共同接地", "四个轮胎在最终载荷和静止平面上均形成有效接触"],
        ["软限位", "控制系统设定的小于机械极限的允许运动范围"],
        ["模块化维护", "局部部件可独立拆换，且复装后有明确检查与标定边界"],
    ], [40 * mm, 120 * mm], small=True)]
    story += [heading("发布前机械复核", 2), table([
        ["复核对象", "最低要求"],
        ["整车包络", "最终电池、线束、防护和全部机构姿态均位于允许范围内"],
        ["承载与紧固", "板件无裂纹或翘曲，支柱、电机支架和轮毂防松标记正常"],
        ["运动与接地", "四轮共同接地，云台和套取机构全行程无干涉、夹线和刮地"],
        ["维护与安全", "电池可取出、总电源可快速断开，常用接口和紧固点可达"],
    ], [42 * mm, 118 * mm], small=True)]
    story += [PageBreak(), heading("附录：实物结构照片对照", 1)]
    story += [photo_pair(
        "real_vehicle.jpg", "整车：双层车架、四轮与前置任务区",
        "real_battery_stack.jpg", "堆叠：低位电池与上方独立板卡",
        max_h=45 * mm,
    )]
    story += [photo_pair(
        "real_rdk_layout.jpg", "顶层：RDK、相机支架与接口关系",
        "real_camera_gimbal.jpg", "视觉：GS130W、支架和云台舵机",
        max_h=45 * mm,
    )]
    story += [photo_pair(
        "real_motor_wheel.jpg", "行走：MG310电机与65 mm轮组",
        "real_capture_mechanism.jpg", "机构：前置方框与两前轮关系",
        max_h=45 * mm,
    )]
    story += [table([
        ["照片对应的结构结论", "仍需通过实车验收的内容"],
        ["整车已经形成底层动力、低位电池和上层计算视觉的分层布局", "最终配重下的轴载、重心、外包络和四轮共同接地"],
        ["电池与板卡复用同一投影区域，RDK与相机接口可从上方接近", "板底绝缘、连续温升、线束应力释放和防撞保护"],
        ["电机轮组及前置机构可以从车体外侧检查和拆装", "防松、全行程干涉、离地间隙以及带载重复性"],
    ], [77 * mm, 83 * mm], small=True)]
    return story


def main():
    design.register_fonts()
    design.S = design.styles()
    design.S["n"].fontSize = 8.4
    design.S["n"].leading = 11.8
    design.S["h1"].fontSize = 17.5
    design.S["h1"].leading = 20
    design.S["h1"].spaceBefore = 2.1 * mm
    design.S["h1"].spaceAfter = 2.5 * mm
    design.S["h1"].keepWithNext = True
    design.S["h2"].fontSize = 12
    design.S["h2"].leading = 15.8
    design.S["h2"].spaceBefore = 2.1 * mm
    design.S["h2"].spaceAfter = 1.2 * mm
    design.S["h2"].keepWithNext = True
    design.S["tb"].fontSize = 7.55
    design.S["tb"].leading = 9.7
    design.S["th"].fontSize = 7.55
    design.S["th"].leading = 9.7
    design.S["ts"].fontSize = 6.65
    design.S["ts"].leading = 8.45
    design.S["ths"].fontSize = 6.65
    design.S["ths"].leading = 8.45

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    frame = Frame(18 * mm, 17 * mm, PAGE_W - 36 * mm, PAGE_H - 34 * mm, id="body")
    doc = design.DesignDoc(
        str(OUTPUT), pagesize=A4, rightMargin=18 * mm, leftMargin=18 * mm,
        topMargin=18 * mm, bottomMargin=17 * mm,
        title="智能救援小车机械设计说明书", author="智能救援机器人项目组", subject="机械设计说明书",
    )
    doc.addPageTemplates([
        PageTemplate(id="cover", frames=[frame], onPage=cover),
        PageTemplate(id="toc", frames=[frame], onPage=toc_page, autoNextPageTemplate="toc"),
        PageTemplate(id="body", frames=[frame], onPage=body_page, autoNextPageTemplate="body"),
    ])
    doc.build(build_story())
    print(OUTPUT)


if __name__ == "__main__":
    main()
