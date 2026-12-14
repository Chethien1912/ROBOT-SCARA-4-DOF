#!/usr/bin/env python3
"""Generate compact report flowcharts. Run this script to refresh SVG/PNG/PDF."""
from pathlib import Path
import os

os.environ.setdefault("MPLCONFIGDIR", "/tmp/scara-flowcharts-matplotlib")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon, Ellipse, FancyArrowPatch
from matplotlib.backends.backend_pdf import PdfPages

OUT = Path(__file__).resolve().parent
plt.rcParams.update({"font.family": "DejaVu Sans", "svg.fonttype": "none", "pdf.fonttype": 42})
INK = "#202b36"
FILL = "#f2f6fa"


def canvas(number, title):
    fig = plt.figure(figsize=(8.27, 11.69), facecolor="white")
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, 850)
    ax.set_ylim(1200, 0)
    ax.axis("off")
    ax.text(425, 56, title, ha="center", va="center", fontsize=15, weight="bold", color=INK)
    ax.text(425, 88, "ROBOT SCARA 4 BẬC TỰ DO", ha="center", va="center", fontsize=10, color="#596673")
    ax.plot([65, 785], [112, 112], color="#bbc5ce", lw=0.8)
    ax.text(65, 1160, "Lưu đồ chức năng rút gọn", fontsize=9, color="#596673")
    ax.text(785, 1160, str(number), ha="right", fontsize=9, color="#596673")
    return fig, ax


def block(ax, x, y, text, kind="process", w=260, h=58, fs=11):
    style = dict(edgecolor=INK, facecolor=FILL, linewidth=1.2, zorder=3)
    if kind == "terminal":
        shape = Ellipse((x, y), w, h, **style)
    elif kind == "decision":
        shape = Polygon([(x, y-h/2), (x+w/2, y), (x, y+h/2), (x-w/2, y)], **style)
    elif kind == "io":
        skew = 20
        shape = Polygon([(x-w/2+skew, y-h/2), (x+w/2, y-h/2),
                         (x+w/2-skew, y+h/2), (x-w/2, y+h/2)], **style)
    else:
        shape = Rectangle((x-w/2, y-h/2), w, h, **style)
    ax.add_patch(shape)
    if kind == "subroutine":
        for xx in (x-w/2+9, x+w/2-9):
            ax.plot([xx, xx], [y-h/2, y+h/2], color=INK, lw=1.0, zorder=4)
    ax.text(x, y, text, ha="center", va="center", multialignment="center",
            fontsize=fs, linespacing=1.45, color=INK, zorder=5)


def line(ax, points, label=None, at=None, arrow=True):
    for a, b in zip(points[:-2], points[1:-1]):
        ax.plot([a[0], b[0]], [a[1], b[1]], color=INK, lw=1.05, zorder=1)
    if arrow:
        ax.add_patch(FancyArrowPatch(points[-2], points[-1], arrowstyle="-|>",
                                    mutation_scale=11, lw=1.05, color=INK,
                                    shrinkA=0, shrinkB=0, zorder=2))
    else:
        a, b = points[-2:]
        ax.plot([a[0], b[0]], [a[1], b[1]], color=INK, lw=1.05, zorder=1)
    if label:
        ax.text(*at, label, ha="center", va="center", fontsize=10, color=INK,
                bbox=dict(facecolor="white", edgecolor="none", pad=2), zorder=6)


def overview():
    fig, ax = canvas(1, "LƯU ĐỒ TỔNG QUÁT HỆ THỐNG")
    block(ax, 425, 165, "Bắt đầu", "terminal", w=170, h=48)
    block(ax, 425, 270, "Khởi tạo hệ thống")
    block(ax, 425, 380, "Nhận lệnh điều khiển", "io")
    block(ax, 425, 510, "Chức năng\nđược chọn?", "decision", w=250, h=100)
    block(ax, 165, 710, "Điều khiển trực tiếp\nServo · Home · Jog · Dừng", "subroutine", w=230, h=82, fs=10)
    block(ax, 425, 710, "Chuyển động robot\nKhớp / tọa độ · PTP / SEQ", "subroutine", w=230, h=82, fs=10)
    block(ax, 685, 710, "I/O và tiện ích\nRelay · Trạng thái · Menu", "subroutine", w=230, h=82, fs=10)
    block(ax, 425, 940, "Hiển thị kết quả / trạng thái", "io", w=300)
    line(ax, [(425,189),(425,241)])
    line(ax, [(425,299),(425,351)])
    line(ax, [(425,409),(425,460)])
    line(ax, [(300,510),(165,510),(165,669)], "Trực tiếp", (165,592))
    line(ax, [(425,560),(425,669)], "Chuyển động", (425,607))
    line(ax, [(550,510),(685,510),(685,669)], "I/O / tiện ích", (685,592))
    line(ax, [(165,751),(165,840),(425,840)], arrow=False)
    line(ax, [(685,751),(685,840),(425,840)], arrow=False)
    line(ax, [(425,751),(425,911)])
    ax.plot(425,840,"o",ms=3,color=INK)
    line(ax, [(425,969),(425,1050),(28,1050),(28,380),(305,380)], "Lệnh tiếp theo", (165,1050))
    ax.text(425, 1100, "Mỗi nhánh bao gồm kiểm tra lệnh và xử lý chức năng tương ứng.",
            ha="center", fontsize=9, color="#596673")
    return fig


def main_flow():
    fig, ax = canvas(2, "LƯU ĐỒ XỬ LÝ CHƯƠNG TRÌNH CHÍNH")
    block(ax, 330, 165, "Bắt đầu", "terminal", w=170, h=48)
    block(ax, 330, 260, "Khởi tạo giao tiếp, I/O\nvà bộ chạy quỹ đạo")
    block(ax, 330, 365, "Nhận dòng lệnh", "io")
    block(ax, 330, 470, "Phân tích và kiểm tra lệnh")
    block(ax, 330, 590, "Lệnh hợp lệ\nvà được phép?", "decision", w=270, h=100)
    block(ax, 680, 590, "Từ chối lệnh", w=210)
    block(ax, 330, 745, "Lệnh\ndừng khẩn?", "decision", w=260, h=90)
    block(ax, 680, 745, "Dừng khẩn servo\nHủy tác vụ liên quan", w=210, h=64, fs=10)
    block(ax, 330, 875, "Thực hiện chức năng\ntương ứng", "subroutine")
    block(ax, 330, 1000, "Hiển thị kết quả / lỗi", "io")
    line(ax, [(330,189),(330,231)])
    line(ax, [(330,289),(330,336)])
    line(ax, [(330,394),(330,441)])
    line(ax, [(330,499),(330,540)])
    line(ax, [(465,590),(575,590)], "Không", (518,574))
    line(ax, [(330,640),(330,700)], "Có", (346,668))
    line(ax, [(460,745),(575,745)], "Có", (517,729))
    line(ax, [(330,790),(330,846)], "Không", (357,815))
    line(ax, [(330,904),(330,971)])
    line(ax, [(785,590),(810,590),(810,1000),(450,1000)])
    line(ax, [(680,777),(680,1000)], arrow=False)
    ax.plot(680,1000,"o",ms=3,color=INK)
    line(ax, [(330,1029),(330,1090),(65,1090),(65,365),(210,365)],
         "Lệnh tiếp theo", (181,1090))
    return fig


MERMAID = {
    "01_luu_do_tong_quat_project": """flowchart TD
    A([Bắt đầu]) --> B[Khởi tạo hệ thống]
    B --> C[/Nhận lệnh điều khiển/]
    C --> D{Chức năng được chọn?}
    D -->|Trực tiếp| E[[Servo / Home / Jog / Dừng]]
    D -->|Chuyển động| F[[Khớp / tọa độ / PTP / SEQ]]
    D -->|I/O và tiện ích| G[[Relay / Trạng thái / Menu]]
    E --> H[/Hiển thị kết quả và trạng thái/]
    F --> H
    G --> H
    H --> C
""",
    "02_luu_do_thuat_toan_main": """flowchart TD
    A([Bắt đầu]) --> B[Khởi tạo giao tiếp, I/O và bộ chạy quỹ đạo]
    B --> C[/Nhận dòng lệnh/]
    C --> D[Phân tích và kiểm tra lệnh]
    D --> E{Lệnh hợp lệ và được phép?}
    E -->|Không| F[Từ chối lệnh]
    E -->|Có| G{Lệnh dừng khẩn?}
    G -->|Có| H[Dừng khẩn servo và hủy tác vụ liên quan]
    G -->|Không| I[[Thực hiện chức năng tương ứng]]
    F --> J[/Hiển thị kết quả và lỗi/]
    H --> J
    I --> J
    J --> C
""",
}


def main():
    figures = [overview(), main_flow()]
    for (name, mermaid), fig in zip(MERMAID.items(), figures):
        (OUT / (name + ".mmd")).write_text(mermaid, encoding="utf-8")
        for extension in ("svg", "png", "pdf"):
            fig.savefig(OUT / (name + "." + extension), dpi=180, facecolor="white")
        print("Đã xuất:", name)
    with PdfPages(OUT / "Luu_do_project_SCARA.pdf") as pdf:
        for fig in figures:
            pdf.savefig(fig)
    for fig in figures:
        plt.close(fig)
    print("Đã xuất PDF 2 trang A4.")


if __name__ == "__main__":
    main()
