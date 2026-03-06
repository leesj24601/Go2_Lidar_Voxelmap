#!/usr/bin/env python3
"""
Go2 SLAM System - 발표용 PDF 개요 문서 생성.
"""

from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib.units import inch, cm
from reportlab.lib.colors import HexColor, white, black
from reportlab.platypus import (
    SimpleDocTemplate, Paragraph, Spacer, Table, TableStyle,
    PageBreak
)
from reportlab.lib.enums import TA_CENTER, TA_JUSTIFY
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

# 한글 폰트 등록 (Noto Sans CJK KR)
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
FONT_BOLD_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"

# KR 폰트는 일반적으로 subfontIndex=1 (JP=0, KR=1, SC=2, TC=3, HK=4)
pdfmetrics.registerFont(TTFont('NotoSansKR', FONT_PATH, subfontIndex=1))
pdfmetrics.registerFont(TTFont('NotoSansKR-Bold', FONT_BOLD_PATH, subfontIndex=1))

# 색상 정의
PRIMARY_COLOR = HexColor("#1C2833")
ACCENT_COLOR = HexColor("#2E86AB")
SECONDARY_COLOR = HexColor("#A23B72")
LIGHT_BG = HexColor("#F4F6F6")
CODE_BG = HexColor("#2C3E50")

def create_styles():
    styles = getSampleStyleSheet()

    styles.add(ParagraphStyle(
        'CustomTitle', parent=styles['Title'],
        fontSize=32, textColor=PRIMARY_COLOR, spaceAfter=30,
        alignment=TA_CENTER, fontName='NotoSansKR-Bold'
    ))

    styles.add(ParagraphStyle(
        'CustomSubtitle', parent=styles['Normal'],
        fontSize=14, textColor=ACCENT_COLOR, spaceAfter=40,
        alignment=TA_CENTER, fontName='NotoSansKR'
    ))

    styles.add(ParagraphStyle(
        'SectionHeader', parent=styles['Heading1'],
        fontSize=20, textColor=PRIMARY_COLOR, spaceBefore=20,
        spaceAfter=15, fontName='NotoSansKR-Bold'
    ))

    styles.add(ParagraphStyle(
        'SubSection', parent=styles['Heading2'],
        fontSize=14, textColor=ACCENT_COLOR, spaceBefore=15,
        spaceAfter=10, fontName='NotoSansKR-Bold'
    ))

    styles.add(ParagraphStyle(
        'CustomBody', parent=styles['Normal'],
        fontSize=11, textColor=black, spaceAfter=10,
        alignment=TA_JUSTIFY, fontName='NotoSansKR', leading=16
    ))

    styles.add(ParagraphStyle(
        'CodeStyle', parent=styles['Code'],
        fontSize=9, textColor=HexColor("#ECF0F1"), backColor=CODE_BG,
        fontName='Courier', leftIndent=20, rightIndent=20,
        spaceBefore=10, spaceAfter=10
    ))

    styles.add(ParagraphStyle(
        'BulletItem', parent=styles['Normal'],
        fontSize=11, textColor=black, leftIndent=20,
        spaceAfter=5, fontName='NotoSansKR'
    ))

    return styles

def create_pdf():
    doc = SimpleDocTemplate(
        "/home/cvr/omni-mcp/go2_slam/docs/Go2_SLAM_Overview.pdf",
        pagesize=A4, rightMargin=2*cm, leftMargin=2*cm,
        topMargin=2*cm, bottomMargin=2*cm
    )

    styles = create_styles()
    story = []

    # 표지
    story.append(Spacer(1, 2*inch))
    story.append(Paragraph("Go2 SLAM System", styles['CustomTitle']))
    story.append(Paragraph(
        "Keyboard Control + 4D LiDAR + Voxel Mapping",
        styles['CustomSubtitle']
    ))
    story.append(Spacer(1, 0.5*inch))
    story.append(Paragraph(
        "Isaac Sim + Isaac Lab 기반 쿼드러펫 로봇 시뮬레이션",
        styles['CustomBody']
    ))
    story.append(Spacer(1, 1.5*inch))

    tech_data = [
        ['Framework', 'Isaac Sim 5.1 + Isaac Lab'],
        ['Robot', 'Unitree Go2 Quadruped'],
        ['RL Library', 'RSL-RL (PPO)'],
        ['Middleware', 'ROS 2 Humble'],
        ['Sensor', '4D LiDAR (360 x 90 FOV)'],
    ]
    tech_table = Table(tech_data, colWidths=[3*cm, 8*cm])
    tech_table.setStyle(TableStyle([
        ('BACKGROUND', (0, 0), (0, -1), ACCENT_COLOR),
        ('TEXTCOLOR', (0, 0), (0, -1), white),
        ('BACKGROUND', (1, 0), (1, -1), LIGHT_BG),
        ('FONTNAME', (0, 0), (-1, -1), 'NotoSansKR-Bold'),
        ('FONTSIZE', (0, 0), (-1, -1), 10),
        ('BOTTOMPADDING', (0, 0), (-1, -1), 8),
        ('TOPPADDING', (0, 0), (-1, -1), 8),
        ('LEFTPADDING', (0, 0), (-1, -1), 10),
        ('GRID', (0, 0), (-1, -1), 0.5, PRIMARY_COLOR),
    ]))
    story.append(tech_table)
    story.append(PageBreak())

    # 시스템 개요
    story.append(Paragraph("1. 시스템 개요", styles['SectionHeader']))
    story.append(Paragraph(
        "Go2 SLAM System은 Unitree Go2 쿼드러펫 로봇의 SLAM 시뮬레이션을 위한 "
        "통합 솔루션입니다. Isaac Sim 환경에서 강화학습 기반 locomotion 제어와 "
        "4D LiDAR 센서를 결합하여 실시간 3D 맵핑을 수행합니다.",
        styles['CustomBody']
    ))

    story.append(Paragraph("핵심 기능", styles['SubSection']))
    for f in [
        "실시간 키보드 제어 (WASD + Q/E 회전)",
        "RSL-RL 기반 사전학습된 locomotion 정책 실행",
        "360 x 90 FOV 4D LiDAR 시뮬레이션",
        "ROS 2 PointCloud2 실시간 퍼블리싱",
        "Voxel 기반 3D 맵 시각화 (RViz2)",
    ]:
        story.append(Paragraph(f"• {f}", styles['BulletItem']))
    story.append(PageBreak())

    # 아키텍처
    story.append(Paragraph("2. 시스템 아키텍처", styles['SectionHeader']))
    story.append(Paragraph("컴포넌트 구성", styles['SubSection']))

    arch_data = [
        ['컴포넌트', '역할', '파일'],
        ['Main Controller', 'SLAM 시스템 통합 실행', 'run_slam.py'],
        ['Keyboard Control', 'WASD 속도 명령 입력', 'WasdKeyboard'],
        ['RL Policy', 'Locomotion 행동 생성', 'RSL-RL Runner'],
        ['4D LiDAR', '포인트클라우드 생성', 'setup_4d_lidar_and_ros2()'],
        ['ROS 2 Bridge', 'PointCloud2 퍼블리싱', 'OmniGraph'],
        ['Environment', 'Warehouse 환경', 'MyWarehouseEnvCfg'],
    ]
    arch_table = Table(arch_data, colWidths=[3.5*cm, 5*cm, 4.5*cm])
    arch_table.setStyle(TableStyle([
        ('BACKGROUND', (0, 0), (-1, 0), PRIMARY_COLOR),
        ('TEXTCOLOR', (0, 0), (-1, 0), white),
        ('BACKGROUND', (0, 1), (-1, -1), LIGHT_BG),
        ('FONTNAME', (0, 0), (-1, -1), 'NotoSansKR'),
        ('FONTNAME', (0, 0), (-1, 0), 'NotoSansKR-Bold'),
        ('FONTSIZE', (0, 0), (-1, -1), 9),
        ('BOTTOMPADDING', (0, 0), (-1, -1), 8),
        ('TOPPADDING', (0, 0), (-1, -1), 8),
        ('GRID', (0, 0), (-1, -1), 0.5, PRIMARY_COLOR),
        ('ROWBACKGROUNDS', (0, 1), (-1, -1), [white, LIGHT_BG]),
    ]))
    story.append(arch_table)

    story.append(Spacer(1, 0.3*inch))
    story.append(Paragraph("데이터 흐름", styles['SubSection']))
    story.append(Paragraph(
        "Keyboard → Velocity Command → RL Policy → Joint Actions → "
        "Go2 Robot → LiDAR Scan → ROS 2 PointCloud2 → Voxel Mapper → RViz",
        styles['CustomBody']
    ))
    story.append(PageBreak())

    # 키보드 제어
    story.append(Paragraph("3. 키보드 제어", styles['SectionHeader']))
    story.append(Paragraph(
        "WasdKeyboard 클래스는 Se2Keyboard를 상속받아 WASD 키 매핑을 구현합니다.",
        styles['CustomBody']
    ))

    key_data = [
        ['키', '동작', '값'],
        ['W', '전진', 'v_x = +1.0'],
        ['S', '후진', 'v_x = -1.0'],
        ['A', '좌측 이동', 'v_y = +0.8'],
        ['D', '우측 이동', 'v_y = -0.8'],
        ['Q', '좌회전', 'omega_z = +1.0'],
        ['E', '우회전', 'omega_z = -1.0'],
        ['K', '정지', 'all = 0.0'],
    ]
    key_table = Table(key_data, colWidths=[2*cm, 4*cm, 4*cm])
    key_table.setStyle(TableStyle([
        ('BACKGROUND', (0, 0), (-1, 0), ACCENT_COLOR),
        ('TEXTCOLOR', (0, 0), (-1, 0), white),
        ('ALIGN', (0, 0), (-1, -1), 'CENTER'),
        ('FONTNAME', (0, 0), (-1, -1), 'NotoSansKR'),
        ('FONTNAME', (0, 0), (-1, 0), 'NotoSansKR-Bold'),
        ('FONTSIZE', (0, 0), (-1, -1), 10),
        ('BOTTOMPADDING', (0, 0), (-1, -1), 8),
        ('TOPPADDING', (0, 0), (-1, -1), 8),
        ('GRID', (0, 0), (-1, -1), 0.5, PRIMARY_COLOR),
        ('ROWBACKGROUNDS', (0, 1), (-1, -1), [white, LIGHT_BG]),
    ]))
    story.append(key_table)
    story.append(PageBreak())

    # 4D LiDAR
    story.append(Paragraph("4. 4D LiDAR 시스템", styles['SectionHeader']))
    story.append(Paragraph("센서 스펙 (Unitree L1 기반)", styles['SubSection']))

    lidar_data = [
        ['파라미터', '값'],
        ['Horizontal FOV', '360°'],
        ['Vertical FOV', '90°'],
        ['Resolution', '0.4° (고밀도)'],
        ['위치', 'Robot Base + (0.3, 0, 0.3)m'],
        ['출력', 'PointCloud2'],
    ]
    lidar_table = Table(lidar_data, colWidths=[4*cm, 6*cm])
    lidar_table.setStyle(TableStyle([
        ('BACKGROUND', (0, 0), (-1, 0), SECONDARY_COLOR),
        ('TEXTCOLOR', (0, 0), (-1, 0), white),
        ('FONTNAME', (0, 0), (-1, -1), 'NotoSansKR'),
        ('FONTNAME', (0, 0), (-1, 0), 'NotoSansKR-Bold'),
        ('FONTSIZE', (0, 0), (-1, -1), 10),
        ('BOTTOMPADDING', (0, 0), (-1, -1), 8),
        ('TOPPADDING', (0, 0), (-1, -1), 8),
        ('GRID', (0, 0), (-1, -1), 0.5, PRIMARY_COLOR),
    ]))
    story.append(lidar_table)

    story.append(Spacer(1, 0.3*inch))
    story.append(Paragraph("ROS 2 OmniGraph 파이프라인", styles['SubSection']))
    for item in [
        "OnPlaybackTick: 시뮬레이션 틱 이벤트",
        "IsaacReadLidarPointCloud: LiDAR 데이터 읽기",
        "ROS2PublishPointCloud: /lidar_4d/points 토픽 퍼블리시",
        "ROS2PublishTransformTree: TF 트리 퍼블리시",
    ]:
        story.append(Paragraph(f"• {item}", styles['BulletItem']))
    story.append(PageBreak())

    # 실행 방법
    story.append(Paragraph("5. 실행 방법", styles['SectionHeader']))

    story.append(Paragraph("Terminal 1: Isaac Sim", styles['SubSection']))
    story.append(Paragraph(
        "cd /home/cvr/Desktop/sj/IsaacLab<br/>"
        "./isaaclab.sh -p run_slam.py --task Isaac-Velocity-Rough-Unitree-Go2-v0 "
        "--num_envs 1 --checkpoint &lt;path&gt;",
        styles['CodeStyle']
    ))

    story.append(Paragraph("Terminal 2: Voxel Mapper", styles['SubSection']))
    story.append(Paragraph(
        "source /opt/ros/humble/setup.bash<br/>"
        "/usr/bin/python3 voxel_mapper.py",
        styles['CodeStyle']
    ))

    story.append(Paragraph("Terminal 3: RViz2", styles['SubSection']))
    story.append(Paragraph(
        "rviz2 -d voxel_viz.rviz",
        styles['CodeStyle']
    ))
    story.append(PageBreak())

    # ROS 2 토픽
    story.append(Paragraph("6. ROS 2 인터페이스", styles['SectionHeader']))

    topic_data = [
        ['토픽', '타입', '설명'],
        ['/lidar_4d/points', 'PointCloud2', '4D LiDAR 포인트클라우드'],
        ['/tf', 'TFMessage', '좌표계 변환 정보'],
        ['/voxel_map', 'MarkerArray', 'Voxel 맵 시각화'],
    ]
    topic_table = Table(topic_data, colWidths=[4*cm, 3.5*cm, 5*cm])
    topic_table.setStyle(TableStyle([
        ('BACKGROUND', (0, 0), (-1, 0), PRIMARY_COLOR),
        ('TEXTCOLOR', (0, 0), (-1, 0), white),
        ('FONTNAME', (0, 0), (-1, -1), 'NotoSansKR'),
        ('FONTNAME', (0, 0), (-1, 0), 'NotoSansKR-Bold'),
        ('FONTSIZE', (0, 0), (-1, -1), 10),
        ('BOTTOMPADDING', (0, 0), (-1, -1), 8),
        ('TOPPADDING', (0, 0), (-1, -1), 8),
        ('GRID', (0, 0), (-1, -1), 0.5, PRIMARY_COLOR),
    ]))
    story.append(topic_table)

    story.append(Spacer(1, 0.5*inch))
    story.append(Paragraph("의존성", styles['SubSection']))
    for d in [
        "Isaac Sim 5.1 + Isaac Lab",
        "ROS 2 Humble",
        "RSL-RL (강화학습 라이브러리)",
        "Hydra (설정 관리)",
        "Python 3.10+ (ROS) / 3.11 (Isaac Lab)",
    ]:
        story.append(Paragraph(f"• {d}", styles['BulletItem']))

    doc.build(story)
    print("PDF 생성 완료: /home/cvr/omni-mcp/go2_slam/docs/Go2_SLAM_Overview.pdf")

if __name__ == "__main__":
    create_pdf()
