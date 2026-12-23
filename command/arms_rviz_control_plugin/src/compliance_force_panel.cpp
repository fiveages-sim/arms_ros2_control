#include "arms_rviz_control_plugin/compliance_force_panel.hpp"

#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QGroupBox>
#include <QFrame>
#include <QDockWidget>
#include <QMainWindow>
#include <QApplication>
#include <QFontDatabase>
#include <QFontMetrics>
#include <QScrollArea>
#include <QDateTime>
#include <QDir>
#include <QFileDialog>
#include <QSaveFile>
#include <QSignalBlocker>
#include <QPainter>
#include <QPainterPath>
#include <QPaintEvent>
#include <QTabWidget>

#include <algorithm>
#include <cctype>
#include <cmath>

namespace arms_rviz_control_plugin
{
    namespace
    {
        const char* kAxisNames[6] = {"Fx", "Fy", "Fz", "Mx", "My", "Mz"};
        const char* kAxisUnits[6] = {"N", "N", "N", "Nm", "Nm", "Nm"};

        // 曲面贴合外环：UI 用角度 (deg)，参数与遥测用弧度 (rad)。
        constexpr double kRadToDeg = 57.29577951308232;
        constexpr double kDegToRad = 1.0 / kRadToDeg;

        /// 选择下拉框中的一项；当前值还不在帧列表里时先补进列表，避免丢失配置。
        void selectComboFrame(QComboBox* combo, const QString& text)
        {
            if (!combo) return;
            QSignalBlocker blocker(combo);
            const QString target = text.trimmed();
            if (target.isEmpty())
            {
                combo->setCurrentIndex(-1);
                return;
            }
            int index = combo->findText(target);
            if (index < 0)
            {
                int pos = 0;
                while (pos < combo->count() &&
                       QString::compare(combo->itemText(pos), target,
                                        Qt::CaseInsensitive) < 0)
                    ++pos;
                combo->insertItem(pos, target);
                index = pos;
            }
            combo->setCurrentIndex(index);
        }

        // 面板统一外观。边框一律用半透明灰（rgba(128,128,128,a)），
        // 亮色/暗色主题下都成立；只有强调按钮才用实心底色。
        // 原则：结构必须看得见（分组框、输入框、按钮、表格都有 1px 边），
        // 但不加渐变/阴影/粗色块 —— 简约靠"细线 + 留白"，不靠"去掉线"。
        const char* kPanelStyle = R"(
QGroupBox {
    border: 1px solid rgba(128,128,128,0.85);
    border-radius: 7px;
    margin-top: 0px;
    /* 标题占 padding-top 的上面一段，留 19 px 给标题（原 21）——不能再压，
       大字号主题下会裁掉中文字头 */
    padding: 23px 8px 6px 8px;
}
QGroupBox::title {
    subcontrol-origin: padding;
    subcontrol-position: top left;
    left: 10px;
    top: 4px;
    padding: 0px;
    color: rgba(128,128,128,1);
    font-weight: 600;
}
QDoubleSpinBox, QSpinBox, QLineEdit, QComboBox {
    padding: 3px 6px;
    border: 1px solid rgba(128,128,128,0.80);
    border-radius: 5px;
    min-height: 18px;
}
QDoubleSpinBox:hover, QSpinBox:hover, QLineEdit:hover, QComboBox:hover {
    border: 1px solid rgba(128,128,128,1.0);
}
/* 设了 border 后 spin box 的增减箭头不再由 style 画，默认是一块空白 —— 必须显式画三角 */
QDoubleSpinBox::up-button, QSpinBox::up-button {
    subcontrol-origin: border;
    subcontrol-position: top right;
    width: 20px;
    border-left: 1px solid rgba(128,128,128,0.50);
    border-top-right-radius: 4px;
    background-color: rgba(128,128,128,0.12);
}
QDoubleSpinBox::down-button, QSpinBox::down-button {
    subcontrol-origin: border;
    subcontrol-position: bottom right;
    width: 20px;
    border-left: 1px solid rgba(128,128,128,0.50);
    border-bottom-right-radius: 4px;
    background-color: rgba(128,128,128,0.12);
}
QDoubleSpinBox::up-button:hover, QSpinBox::up-button:hover,
QDoubleSpinBox::down-button:hover, QSpinBox::down-button:hover {
    background-color: rgba(128,128,128,0.28);
}
QDoubleSpinBox::up-arrow, QSpinBox::up-arrow {
    width: 0px;
    height: 0px;
    border-left: 5px solid transparent;
    border-right: 5px solid transparent;
    border-bottom: 6px solid rgba(110,110,110,1.0);
}
QDoubleSpinBox::down-arrow, QSpinBox::down-arrow {
    width: 0px;
    height: 0px;
    border-left: 5px solid transparent;
    border-right: 5px solid transparent;
    border-top: 6px solid rgba(110,110,110,1.0);
}
QDoubleSpinBox::up-arrow:disabled, QSpinBox::up-arrow:disabled,
QDoubleSpinBox::down-arrow:disabled, QSpinBox::down-arrow:disabled {
    border-bottom-color: rgba(128,128,128,0.30);
    border-top-color: rgba(128,128,128,0.30);
}
QDoubleSpinBox:focus, QSpinBox:focus, QLineEdit:focus, QComboBox:focus {
    border: 1px solid #2196F3;
}
QComboBox {
    padding-right: 22px;
}
QComboBox::drop-down {
    subcontrol-origin: border;
    subcontrol-position: top right;
    width: 20px;
    border: none;
    border-left: 1px solid rgba(128,128,128,0.50);
    border-top-right-radius: 4px;
    border-bottom-right-radius: 4px;
    background-color: rgba(128,128,128,0.12);
}
QComboBox::drop-down:hover {
    background-color: rgba(128,128,128,0.28);
}
QComboBox::down-arrow {
    width: 0px;
    height: 0px;
    border-left: 5px solid transparent;
    border-right: 5px solid transparent;
    border-top: 6px solid rgba(110,110,110,1.0);
}
QPlainTextEdit, QTextEdit {
    border: 1px solid rgba(128,128,128,0.80);
    border-radius: 6px;
}
QPushButton {
    padding: 4px 12px;
    border: 1px solid rgba(128,128,128,0.70);
    border-radius: 5px;
    background-color: rgba(128,128,128,0.09);
    min-height: 19px;
}
QPushButton:hover {
    border-color: rgba(128,128,128,1.0);
    background-color: rgba(128,128,128,0.18);
}
QPushButton:pressed { background-color: rgba(128,128,128,0.28); }
QPushButton:disabled {
    color: rgba(128,128,128,0.65);
    background-color: transparent;
    border-color: rgba(128,128,128,0.22);
}
QPushButton[variant="primary"] {
    background-color: #2196F3;
    border-color: #1976D2;
    color: #FFFFFF;
    font-weight: 600;
}
QPushButton[variant="primary"]:hover { background-color: #1E88E5; }
QPushButton[variant="primary"]:pressed { background-color: #1976D2; }
QPushButton[variant="primary"]:disabled {
    background-color: rgba(128,128,128,0.14);
    color: rgba(128,128,128,0.75);
}
QPushButton[variant="danger"] {
    background-color: transparent;
    border-color: rgba(229,57,53,0.55);
    color: #E53935;
    font-weight: 600;
}
QPushButton[variant="danger"]:hover {
    border-color: #E53935;
    background-color: rgba(229,57,53,0.14);
}
QPushButton[variant="danger"]:pressed { background-color: rgba(229,57,53,0.24); }
QPushButton[variant="danger"]:disabled {
    background-color: transparent;
    border-color: rgba(128,128,128,0.22);
    color: rgba(128,128,128,0.65);
}
QPushButton[variant="critical"] {
    background-color: #E53935;
    border-color: #C62828;
    color: #FFFFFF;
    font-weight: 600;
}
QPushButton[variant="critical"]:hover { background-color: #D32F2F; }
QPushButton[variant="critical"]:pressed { background-color: #C62828; }
QTableWidget {
    border: 1px solid rgba(128,128,128,0.85);
    border-radius: 6px;
    gridline-color: rgba(128,128,128,0.30);
}
QTableWidget::item:selected { background-color: rgba(33,150,243,0.18); }
QHeaderView::section {
    padding: 4px 8px;
    border: none;
    border-right: 1px solid rgba(128,128,128,0.24);
    border-bottom: 1px solid rgba(128,128,128,0.70);
    background-color: rgba(128,128,128,0.10);
    color: rgba(128,128,128,1);
}
QTableCornerButton::section {
    border: none;
    border-bottom: 1px solid rgba(128,128,128,0.70);
    background-color: rgba(128,128,128,0.10);
}
QTabWidget::pane {
    border: none;
    border-top: 1px solid rgba(128,128,128,0.30);
    top: 0px;
}
QScrollArea {
    border: none;
    background: transparent;
}
QScrollArea > QWidget > QWidget { background: transparent; }
QScrollBar:vertical {
    background: transparent;
    width: 9px;
    margin: 0px;
}
QScrollBar::handle:vertical {
    background-color: rgba(128,128,128,0.45);
    border-radius: 4px;
    min-height: 28px;
}
QScrollBar::handle:vertical:hover { background-color: rgba(128,128,128,0.70); }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0px; }
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical { background: transparent; }
QScrollBar:horizontal {
    background: transparent;
    height: 9px;
    margin: 0px;
}
QScrollBar::handle:horizontal {
    background-color: rgba(128,128,128,0.45);
    border-radius: 4px;
    min-width: 28px;
}
QScrollBar::handle:horizontal:hover { background-color: rgba(128,128,128,0.70); }
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal { width: 0px; }
QScrollBar::add-page:horizontal, QScrollBar::sub-page:horizontal { background: transparent; }
QTabBar::tab {
    padding: 7px 15px;
    margin-right: 4px;
    border: none;
    border-bottom: 2px solid transparent;
    background: transparent;
    color: rgba(128,128,128,1);
}
QTabBar::tab:selected {
    color: #2196F3;
    border-bottom: 2px solid #2196F3;
    font-weight: 600;
}
QLabel[role="hint"], QLabel[role="hint-ok"],
QLabel[role="hint-warn"], QLabel[role="hint-pending"] {
    font-size: @SMALL@px;
}
QLabel[role="hint"] { color: rgba(128,128,128,1); }
QLabel[role="hint-ok"] { color: #43A047; }
QLabel[role="hint-warn"] { color: #E53935; font-weight: 600; }
QLabel[role="hint-pending"] { color: #FB8C00; }
)";

        /// 全局界面缩放（1.0 = 基准）。由 ComplianceForcePanel::applyUiScale()
        /// 按面板宽度调整，等宽字体也跟着一起缩，否则数字列会和正文差一号。
        double g_ui_scale = 1.0;

        /// 把 @SMALL@ 换成当前缩放下的次要文字字号后的完整样式表。
        QString panelStyle()
        {
            QString sheet = QString::fromUtf8(kPanelStyle);
            sheet.replace("@SMALL@", QString::number(std::lround(11.0 * g_ui_scale)));
            return sheet;
        }

        /// 设置等宽字体并打标记，供 applyUiScale() 在尺寸变化后重刷。
        void setMonoFont(QWidget* widget)
        {
            if (!widget) return;
            widget->setProperty("mono", true);
            widget->setFont(monoUiFont());
        }

        /// 状态徽标：● 在线 / ○ 无数据。简约风格下不再画胶囊底，只用一个小圆点。
        void applyStateBadge(QLabel* badge, bool active)
        {
            if (!badge) return;
            const int px = static_cast<int>(std::lround(11.0 * g_ui_scale));
            badge->setText(active ? QString::fromUtf8("● COMPLIANCE")
                                  : QString::fromUtf8("○ 无数据"));
            badge->setStyleSheet(
                QString("QLabel { color: %1; font-weight: 600; font-size: %2px;"
                        " background: transparent; padding: 0px; }")
                    .arg(active ? "#43A047" : "rgba(128,128,128,1)")
                    .arg(px));
        }

        /// 操作反馈浮层的配色：按文案猜测严重程度（调用点太多，不改签名）。
        void applyNoticeStyle(QLabel* label, const QString& text)
        {
            if (!label) return;
            const char* color = "#43A047";   // 信息 / 成功
            if (text.contains("失败") || text.contains("不可用") ||
                text.contains("超时") || text.contains("拒绝") ||
                text.contains("取消") || text.contains("错误"))
            {
                color = "#E53935";
            }
            else if (text.contains("中…") || text.contains("正在") ||
                     text.contains("已修改") || text.contains("已发送"))
            {
                color = "#FB8C00";           // 进行中
            }
            label->setStyleSheet(
                QString("QLabel { color: %1; background-color: rgba(128,128,128,0.08);"
                        " border-radius: 5px; padding: 6px 9px; font-size: %2px; }")
                    .arg(color)
                    .arg(std::lround(12.0 * g_ui_scale)));
        }
    }  // namespace

    double uiScale()
    {
        return g_ui_scale;
    }

    QFont monoUiFont()
    {
        // 磅数对齐 UI 基准字体（不是系统等宽字体自己的磅数），否则两种字体差一号
        QFont font = QFontDatabase::systemFont(QFontDatabase::FixedFont);
        const double ui_size = QApplication::font().pointSizeF();
        font.setPointSizeF((ui_size > 0.0 ? ui_size : 9.0) * 0.95 * g_ui_scale);
        return font;
    }

    int minTextWidth(const QFont& font, const QString& sample, int extra)
    {
        // 写死像素在大字号主题下会把 "F_meas L"、"0.01" 这类文字裁掉，
        // 按实际字体量一遍再留余量。
        return QFontMetrics(font).horizontalAdvance(sample) + extra;
    }

    PhaseIdentificationPlot::PhaseIdentificationPlot(QWidget* parent)
        : QWidget(parent)
    {
        setMinimumHeight(260);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    }

    void PhaseIdentificationPlot::clearData()
    {
        input_samples_.clear();
        output_samples_.clear();
        result_frequency_.clear();
        result_gain_.clear();
        result_phase_.clear();
        update();
    }

    void PhaseIdentificationPlot::setMode(uint8_t mode)
    {
        if (mode != 0) mode_ = mode;
        update();
    }

    void PhaseIdentificationPlot::appendSample(double input, double output)
    {
        input_samples_.push_back(input);
        output_samples_.push_back(output);
        constexpr size_t kMaxSamples = 600;
        if (input_samples_.size() > kMaxSamples)
        {
            input_samples_.erase(input_samples_.begin());
            output_samples_.erase(output_samples_.begin());
        }
        update();
    }

    void PhaseIdentificationPlot::appendResult(
        double frequency, double gain, double phase_deg)
    {
        result_frequency_.push_back(frequency);
        result_gain_.push_back(gain);
        result_phase_.push_back(phase_deg);
        update();
    }

    void PhaseIdentificationPlot::paintEvent(QPaintEvent*)
    {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);

        // 主题自适应：底色/边框/网格全部走调色板，暗色主题下不会留一块白板
        const QPalette pal = palette();
        const QColor bg = pal.color(QPalette::Base);
        const QColor fg = pal.color(QPalette::WindowText);
        // QPalette::Mid 在浅色主题下几乎是白的，画出来的框看不见；
        // 用前景色压透明度，亮色/暗色两边都有足够对比度。
        QColor border = fg;
        border.setAlpha(130);
        QColor frame = fg;
        frame.setAlpha(110);
        painter.fillRect(rect(), bg);

        const QFontMetrics metrics(font());
        const int title_h = metrics.height() + 9;   // 中文字形下沿比 descent 还低，留够再画
        // 左边距按最长的刻度文字实测，不再写死 46 px —— 字号一变 "180°" 就被裁成 "80°"
        const int left_margin = metrics.horizontalAdvance(QString::fromUtf8("−180°")) + 10;
        const int right_margin = 10;
        const int band_gap = 8;
        const int bottom_reserve = metrics.height() + 4;   // 相位区下方留给频率刻度
        const double plot_w = std::max(40, width() - left_margin - right_margin);
        // 每块 = 自己的标题带 + 绘图框；标题画在左边界右侧、刻度左侧之外，
        // 两者永远不会叠在一起（之前 180° 刻度会压掉标题开头）。
        const double block_h =
            std::max(2.0 * title_h + 80.0,
                     static_cast<double>(height() - bottom_reserve)) / 2.0;
        const double time_title_top = 4.0;
        const QRectF time_rect(left_margin, time_title_top + title_h,
                               plot_w, block_h - title_h - band_gap);
        const double phase_title_top = block_h + band_gap / 2.0;
        const QRectF phase_rect(left_margin, phase_title_top + title_h,
                                plot_w, block_h - title_h - band_gap);

        // 整体描边：白底上也能看出这是一个图区
        painter.setPen(QPen(frame, 1.0));
        painter.drawRoundedRect(QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5), 6, 6);

        painter.setPen(QPen(border, 1.0));
        painter.drawRect(time_rect);
        painter.drawRect(phase_rect);

        // 标题：从绘图区左边界开始，超宽时省略号截断，绝不越过控件边界
        const auto draw_title = [&](const QString& text, double top) {
            painter.setPen(fg);
            painter.drawText(QRectF(left_margin, top, plot_w, title_h),
                             Qt::AlignLeft | Qt::AlignVCenter,
                             metrics.elidedText(text, Qt::ElideRight, plot_w));
        };
        draw_title(mode_ == 2 ? "接触链路时域：实际位移（蓝）/ 力（红），各自归一化"
                              : "关节位置环时域：q_cmd（蓝）/ q_measured（红），各自归一化",
                   time_title_top);
        draw_title("频率响应：相位（绿，-180°..180°）/ 增益（橙，归一化）",
                   phase_title_top);

        // 相位区零线与 180°/-180° 刻度
        painter.setPen(QPen(border, 1.0, Qt::DashLine));
        painter.drawLine(QPointF(phase_rect.left(), phase_rect.center().y()),
                         QPointF(phase_rect.right(), phase_rect.center().y()));
        painter.setPen(fg);
        const auto draw_y_label = [&](const char* text, double y) {
            painter.drawText(QRectF(0, y - metrics.height() / 2.0, left_margin - 4,
                                    metrics.height()),
                             Qt::AlignRight | Qt::AlignVCenter,
                             QString::fromUtf8(text));
        };
        draw_y_label("180°", phase_rect.top() + 2);
        draw_y_label("0°", phase_rect.center().y());
        draw_y_label("-180°", phase_rect.bottom() - 2);

        auto draw_series = [&](const std::vector<double>& values, const QColor& color) {
            if (values.size() < 2) return;
            double scale = 1e-12;
            for (double value : values) scale = std::max(scale, std::abs(value));
            QPainterPath path;
            for (size_t i = 0; i < values.size(); ++i)
            {
                const double x = time_rect.left() + time_rect.width() *
                    static_cast<double>(i) / static_cast<double>(values.size() - 1);
                const double y = time_rect.center().y() - 0.46 * time_rect.height() *
                    values[i] / scale;
                if (i == 0) path.moveTo(x, y); else path.lineTo(x, y);
            }
            painter.setPen(QPen(color, 1.5));
            painter.drawPath(path);
        };
        draw_series(input_samples_, QColor(25, 110, 220));
        draw_series(output_samples_, QColor(220, 60, 55));

        if (result_frequency_.empty()) return;

        const auto [fmin_it, fmax_it] = std::minmax_element(
            result_frequency_.begin(), result_frequency_.end());
        const double log_min = std::log(std::max(*fmin_it, 1e-6));
        const double log_max = std::log(std::max(*fmax_it, 1e-6));
        const auto ratio_of = [&](double frequency) {
            return std::abs(log_max - log_min) < 1e-9
                       ? 0.5
                       : (std::log(std::max(frequency, 1e-6)) - log_min) / (log_max - log_min);
        };

        // 频率网格（对数轴）+ 端点标注
        painter.setPen(QPen(border, 1.0, Qt::DotLine));
        for (int i = 0; i <= 4; ++i)
        {
            const double x = phase_rect.left() + plot_w * i / 4.0;
            painter.drawLine(QPointF(x, phase_rect.top()), QPointF(x, phase_rect.bottom()));
        }
        painter.setPen(fg);
        painter.drawText(QRectF(phase_rect.left(), phase_rect.bottom() + 1, 70,
                                metrics.height()),
                         Qt::AlignLeft | Qt::AlignTop,
                         QString("%1 Hz").arg(*fmin_it, 0, 'f', 1));
        painter.drawText(QRectF(phase_rect.right() - 70, phase_rect.bottom() + 1, 70,
                                metrics.height()),
                         Qt::AlignRight | Qt::AlignTop,
                         QString("%1 Hz").arg(*fmax_it, 0, 'f', 1));

        double max_gain = 1e-12;
        for (double gain : result_gain_) max_gain = std::max(max_gain, gain);
        QPainterPath gain_path;
        QPointF previous;
        painter.setPen(QPen(QColor(235, 135, 20), 1.5));
        for (size_t i = 0; i < result_frequency_.size(); ++i)
        {
            const double x = phase_rect.left() + ratio_of(result_frequency_[i]) * plot_w;
            const QPointF point(
                x, phase_rect.center().y() -
                       result_phase_[i] / 360.0 * phase_rect.height());
            if (i > 0) painter.drawLine(previous, point);
            painter.setBrush(QColor(30, 150, 70));
            painter.drawEllipse(point, 3.0, 3.0);
            painter.setBrush(Qt::NoBrush);
            previous = point;
            const QPointF gain_point(
                x, phase_rect.bottom() - 0.9 * phase_rect.height() *
                       result_gain_[i] / max_gain);
            if (i == 0) gain_path.moveTo(gain_point); else gain_path.lineTo(gain_point);
        }
        painter.setPen(QPen(QColor(235, 135, 20), 1.5));
        painter.drawPath(gain_path);
        painter.setPen(fg);
        painter.drawText(
            QRectF(phase_rect.left() + 5, phase_rect.top() + 3,
                   phase_rect.width() - 10, metrics.height()),
            Qt::AlignRight | Qt::AlignTop,
            QString("最新 %1 Hz  gain=%2  phase=%3°")
                .arg(result_frequency_.back(), 0, 'f', 2)
                .arg(result_gain_.back(), 0, 'g', 4)
                .arg(result_phase_.back(), 0, 'f', 1));
    }

    ComplianceForcePanel::ComplianceForcePanel(QWidget* parent)
        : Panel(parent)
    {
        auto* main = new QVBoxLayout(this);
        main->setContentsMargins(8, 6, 8, 6);
        main->setSpacing(7);
        setStyleSheet(panelStyle());

        // ── 状态头：徽标 + 实时遥测 / frame ──
        auto* header = new QWidget(this);
        auto* header_row = new QHBoxLayout(header);
        header_row->setContentsMargins(0, 0, 0, 0);
        header_row->setSpacing(12);

        state_badge_ = new QLabel("无数据", header);
        state_badge_->setAlignment(Qt::AlignCenter);
        state_badge_->setMinimumWidth(96);
        header_row->addWidget(state_badge_, 0, Qt::AlignTop);

        auto* header_col = new QVBoxLayout();
        header_col->setContentsMargins(0, 2, 0, 0);
        header_col->setSpacing(3);
        telemetry_label_ = new QLabel("等待 COMPLIANCE 状态…", header);
        telemetry_label_->setWordWrap(true);
        setMonoFont(telemetry_label_);
        header_col->addWidget(telemetry_label_);
        frame_label_ = new QLabel("frame: —", header);
        setHintRole(frame_label_, "hint");
        header_col->addWidget(frame_label_);
        header_row->addLayout(header_col, 1);
        main->addWidget(header);

        // ── 瞬时提示浮层：所有 status_label_->setText() 都写到这里，
        //    由 notice_watchdog_ 按内容变化打样式、6 s 后自动隐藏。──
        status_label_ = new QLabel(QString(), this);
        status_label_->setWordWrap(true);
        status_label_->setVisible(false);
        main->addWidget(status_label_);

        // 整个面板做成「一页一件事」的标签页：力控 / 辨识 / 负载 / 轨迹。
        // 只有状态头常驻，其余内容切页显示 —— 停在轨迹页时不会白占着力控表的高度。
        auto* ident_tabs = new QTabWidget(this);
        ident_tabs->setDocumentMode(true);
        ident_tabs->setUsesScrollButtons(true);

        // 每页都包一层滚动区：页面内容不会把面板锁在很宽的尺寸上
        const auto wrap_scroll = [this](QWidget* page) {
            auto* scroll = new QScrollArea(this);
            scroll->setWidgetResizable(true);
            scroll->setFrameShape(QFrame::NoFrame);
            scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
            scroll->setMinimumWidth(220);   // 允许 dock 缩窄，内容横向滚动
            scroll->setWidget(page);
            return scroll;
        };

        auto* force_page = new QWidget(this);
        auto* force_layout = new QVBoxLayout(force_page);
        force_layout->setContentsMargins(6, 6, 6, 6);
        force_layout->setSpacing(6);

        // 力控轴表与曲面贴合外环合成一个框：原来两个 QGroupBox 的边框 + 标题 +
        // 框间距就占掉 ~35 px，而曲面那块本身只有两行参数。
        auto* group = new QGroupBox("力控设定", force_page);
        auto* group_layout = new QVBoxLayout(group);
        group_layout->setContentsMargins(4, 3, 4, 2);
        group_layout->setSpacing(3);
        // 左右臂各自保留一套控件，合并成单表 + 下拉切换显示，节省纵向空间。
        auto* side_row = new QHBoxLayout();
        side_row->setSpacing(6);
        side_row->addWidget(new QLabel("手臂", group));
        force_side_combo_ = new QComboBox(group);
        force_side_combo_->addItem(QString::fromUtf8("左臂（L）"), 0);
        force_side_combo_->addItem(QString::fromUtf8("右臂（R）"), 1);
        force_side_combo_->setToolTip(
            "切换编辑左/右臂；两侧力控轴与目标力独立保存并同时下发");
        force_side_combo_->setMinimumWidth(
            minTextWidth(QApplication::font(), QString::fromUtf8("左臂（L）"), 80));
        side_row->addWidget(force_side_combo_);
        force_side_title_ = new QLabel(QString::fromUtf8("—"), group);
        setHintRole(force_side_title_, "hint");
        side_row->addWidget(force_side_title_, 1);
        group_layout->addLayout(side_row);

        force_side_stack_ = new QStackedWidget(group);
        const int value_col_w = std::max(
            minTextWidth(monoUiFont(), QString::fromUtf8("-0.00"), 14),
            minTextWidth(QApplication::font(), QString::fromUtf8("F_meas"), 14));
        auto add_side_table = [&](int side)
        {
            auto* page = new QWidget(force_side_stack_);
            auto* page_layout = new QVBoxLayout(page);
            page_layout->setContentsMargins(0, 0, 0, 0);
            page_layout->setSpacing(3);

            // 固定任务轴系：力控/位控轴所在坐标系（base / quat / 静态 TF）。
            auto* task_row = new QHBoxLayout();
            task_row->setSpacing(6);
            auto* task_label = new QLabel("力控轴系", page);
            task_label->setToolTip(
                "compliance_task_frame_left/right：力控/位控轴所在坐标系。\n"
                "base = base/teleop 系；ee = 实时 EE；\n"
                "quat = 下方四元数；其他 = 静态 TF frame（只取旋转，不使用原点）。\n"
                "surface 不是 frame，请勾选「曲面法向(surface)」启用。");
            task_row->addWidget(task_label);
            auto* task_combo = new QComboBox(page);
            task_combo->setEditable(false);
            task_combo->setInsertPolicy(QComboBox::NoInsert);
            task_combo->setMaxVisibleItems(20);
            task_combo->setMinimumWidth(120);
            task_combo->setToolTip(
                "compliance_task_frame_left/right：力控/位控轴所在坐标系。\n"
                "base = base/teleop 系；ee = 实时 EE；\n"
                "quat = 使用下方四元数（相对 base）；或选择静态 TF frame（只取旋转，不使用原点）。\n"
                "力控轴的 S、F_des、限位与行程都在此坐标系中解释；\n"
                "需要斜面法向轴控时，把轴系转到斜面法向并勾选对应轴即可。");
            connect(task_combo, &QComboBox::currentTextChanged, this,
                    [this](const QString&) { onUserEdited(); });
            task_frame_combo_[side] = task_combo;
            task_row->addWidget(task_combo, 1);

            auto* surface_cb = new QCheckBox(
                QString::fromUtf8("曲面法向(surface)"), page);
            surface_cb->setToolTip(
                "勾选后该臂 compliance_task_frame 设为 surface：\n"
                "用接触力去掉设定切向移动方向的摩擦分量后估计曲面法向。\n"
                "取消勾选后恢复使用左侧力控轴系下拉框。");
            connect(surface_cb, &QCheckBox::toggled, this,
                    [this, task_combo](bool checked)
                    {
                        if (task_combo) task_combo->setEnabled(!checked);
                        onUserEdited();
                    });
            task_surface_cb_[side] = surface_cb;
            task_row->addWidget(surface_cb);
            page_layout->addLayout(task_row);

            auto* quat_row = new QHBoxLayout();
            quat_row->setSpacing(4);
            quat_row->addWidget(new QLabel("四元数", page));
            const char* quat_names[4] = {"x", "y", "z", "w"};
            for (int k = 0; k < 4; ++k)
            {
                auto* spin = new QDoubleSpinBox(page);
                spin->setDecimals(4);
                spin->setRange(-1.0, 1.0);
                spin->setSingleStep(0.05);
                spin->setPrefix(QString("%1 ").arg(quat_names[k]));
                spin->setValue(k == 3 ? 1.0 : 0.0);
                spin->setMinimumWidth(minTextWidth(
                    monoUiFont(), QString::fromUtf8("x -1.0000"), 44));
                spin->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
                spin->setToolTip(
                    "compliance_task_quat_left/right：相对 base 的固定四元数 [x,y,z,w]，\n"
                    "内部归一化；仅轴系选 quat 时生效。");
                setMonoFont(spin);
                connect(spin, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
                        this, &ComplianceForcePanel::onUserEdited);
                task_quat_spin_[side][k] = spin;
                quat_row->addWidget(spin);
            }
            page_layout->addLayout(quat_row);

            auto* grid = new QGridLayout();
            grid->setHorizontalSpacing(10);
            grid->setVerticalSpacing(2);
            grid->setContentsMargins(0, 0, 0, 0);

            grid->addWidget(new QLabel("轴", page), 0, 0);
            grid->addWidget(new QLabel("力控", page), 0, 1);
            grid->addWidget(new QLabel("F_des", page), 0, 2);
            // 表头与值列必须同宽，否则右对齐后表头会漂在值的左边
            const auto add_right_header = [&](const char* text, int column) {
                auto* label = new QLabel(QString::fromUtf8(text), page);
                label->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
                label->setMinimumWidth(value_col_w);
                grid->addWidget(label, 0, column);
            };
            add_right_header("F_meas", 3);
            add_right_header("err", 4);
            // 尾部占位列：没有真实控件时 setColumnStretch 对不存在的列是空操作，
            // 多余宽度会被 last column 吃掉，读数列就漂到面板最右。
            grid->addWidget(new QWidget(page), 0, 5, 7, 1);
            grid->setColumnStretch(2, 1);
            grid->setColumnStretch(5, 3);

            const char* selection_param = side == 0
                ? "compliance_task_selection_left"
                : "compliance_task_selection_right";
            for (int i = 0; i < 6; ++i)
            {
                axis_name_label_[side][i] = new QLabel(
                    QString("%1 [%2]").arg(kAxisNames[i]).arg(kAxisUnits[i]), page);
                force_axis_cb_[side][i] = new QCheckBox(page);
                force_axis_cb_[side][i]->setToolTip(
                    QString("勾选 = 力控轴 (S=1)，取消 = 位控轴 (S=0)\n%1")
                        .arg(QString::fromLatin1(selection_param)));

                setpoint_spin_[side][i] = new QDoubleSpinBox(page);
                setpoint_spin_[side][i]->setDecimals(2);
                setpoint_spin_[side][i]->setSingleStep(i < 3 ? 0.5 : 0.1);
                setpoint_spin_[side][i]->setRange(
                    i < 3 ? -20.0 : -5.0, i < 3 ? 20.0 : 5.0);
                setpoint_spin_[side][i]->setMinimumWidth(
                    minTextWidth(monoUiFont(), QString::fromUtf8("-20.00"), 44));
                // 默认 Preferred 不会填满被 stretch 拉宽的单元格，会留下一条空隙
                setpoint_spin_[side][i]->setSizePolicy(
                    QSizePolicy::Expanding, QSizePolicy::Fixed);
                setMonoFont(setpoint_spin_[side][i]);
                // 不设右对齐：数字会和上下箭头按钮挤在一起

                // 实测/误差列：等宽 + 右对齐 + 按字体算的实际宽度，读数才能纵向一眼比较
                const auto make_value_label = [&](const char* tip) {
                    auto* label = new QLabel("—", page);
                    setMonoFont(label);
                    label->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
                    label->setMinimumWidth(value_col_w);
                    label->setToolTip(tip);
                    return label;
                };
                meas_label_[side][i] = make_value_label("该臂实测（当前任务轴系）");
                err_label_[side][i] = make_value_label(
                    "该臂 F_des − F_meas；仅力控轴有意义（位控轴或无 FT 时灰显）");

                const int row = i + 1;
                grid->addWidget(axis_name_label_[side][i], row, 0);
                grid->addWidget(force_axis_cb_[side][i], row, 1, Qt::AlignCenter);
                grid->addWidget(setpoint_spin_[side][i], row, 2);
                grid->addWidget(meas_label_[side][i], row, 3);
                grid->addWidget(err_label_[side][i], row, 4);

                connect(force_axis_cb_[side][i], &QCheckBox::toggled,
                        this, &ComplianceForcePanel::onUserEdited);
                connect(setpoint_spin_[side][i],
                        QOverload<double>::of(&QDoubleSpinBox::valueChanged),
                        this, &ComplianceForcePanel::onUserEdited);
            }
            page_layout->addLayout(grid);
            force_side_stack_->addWidget(page);
        };
        add_side_table(0);
        add_side_table(1);
        group_layout->addWidget(force_side_stack_);
        connect(force_side_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
                this, [this](int index) {
                    if (force_side_stack_)
                        force_side_stack_->setCurrentIndex(index);
                    if (have_status_)
                        updateMeasuredLabels(last_status_);
                });

        // 贴合偏置由旋转位控轴跟踪。
        auto* align_sep = new QFrame(group);
        align_sep->setFrameShape(QFrame::HLine);
        align_sep->setFrameShadow(QFrame::Sunken);
        group_layout->addWidget(align_sep);
        auto* align_title = new QLabel("<b>曲面贴合</b>（力矩 → 目标姿态偏置）", group);
        setHintRole(align_title, "hint");
        group_layout->addWidget(align_title);
        // 下面这些控件原来都是以 align_group 为父的，这里保留同名别名，
        // 就不用逐个改父对象；只有布局改成挂到 group_layout 上。
        auto* align_group = group;
        auto* align_grid = new QGridLayout();
        align_grid->setHorizontalSpacing(10);
        align_grid->setVerticalSpacing(2);
        align_grid->setContentsMargins(0, 0, 0, 0);
        // 输入列小幅伸展，多余宽度留在尾部
        align_grid->setColumnStretch(1, 1);
        align_grid->setColumnStretch(3, 1);
        align_grid->setColumnStretch(5, 3);

        align_enable_cb_ = new QCheckBox("启用贴合外环", align_group);
        align_enable_cb_->setToolTip(
            "compliance_align_enable：唯一选中的平移力控轴作为贴合法向。\n"
            "选 Z 时只绕 X/Y 修正姿态，由旋转位控轴(S=0)跟踪。\n"
            "未选或选择多个平移力控轴时暂停贴合；失去接触后自动回中。");

        align_max_spin_ = new QDoubleSpinBox(align_group);
        align_max_spin_->setDecimals(1);
        align_max_spin_->setRange(0.0, 90.0);
        align_max_spin_->setSingleStep(1.0);
        align_max_spin_->setValue(15.0);   // 与控制器默认 0.26 rad 一致
        align_max_spin_->setSuffix(" °");
        align_max_spin_->setMinimumWidth(
            minTextWidth(monoUiFont(), QString::fromUtf8("90.0 °"), 44));   // 带后缀，不能给固定 maxWidth
        align_max_spin_->setToolTip(
            "compliance_align_max：姿态偏置上限，决定最大可纠正的倾角（默认 15°）。");

        align_release_spin_ = new QDoubleSpinBox(align_group);
        align_release_spin_->setDecimals(2);
        align_release_spin_->setRange(0.0, 10.0);
        align_release_spin_->setSingleStep(0.1);
        align_release_spin_->setValue(1.0);   // 与控制器默认一致
        align_release_spin_->setSuffix(" 1/s");
        align_release_spin_->setMinimumWidth(
            minTextWidth(monoUiFont(), QString::fromUtf8("10.00 1/s"), 44));
        align_release_spin_->setToolTip(
            "compliance_align_release：失去接触或力矩消失后偏置的回中速率（默认 1.0）。");

        align_left_label_ = new QLabel("—", align_group);
        align_right_label_ = new QLabel("—", align_group);
        align_left_label_->setMinimumWidth(70);
        align_right_label_->setMinimumWidth(70);
        align_left_label_->setStyleSheet("QLabel { color: #888; }");
        align_right_label_->setStyleSheet("QLabel { color: #888; }");

        // 第 0 行复选框 + 两个参数，第 1 行两个实测偏置，
        // 第 2 行左右臂贴合坐标系选择，第 3 行提示。
        align_grid->addWidget(align_enable_cb_, 0, 0, 1, 2);
        align_grid->addWidget(new QLabel("最大偏置角", align_group), 0, 2);
        align_grid->addWidget(align_max_spin_, 0, 3);
        align_grid->addWidget(new QLabel("回中速率", align_group), 0, 4);
        align_grid->addWidget(align_release_spin_, 0, 5);
        align_grid->addWidget(new QLabel("实测偏置 L", align_group), 1, 0);
        align_grid->addWidget(align_left_label_, 1, 1);
        align_grid->addWidget(new QLabel("实测偏置 R", align_group), 1, 2);
        align_grid->addWidget(align_right_label_, 1, 3);

        const auto make_frame_combo = [&](const QString& tip)
        {
            auto* combo = new QComboBox(align_group);
            // 必须从 TF 帧下拉列表里选，避免手动输入拼错的 frame 名；
            // 列表每 2 s 从 RViz FrameManager 刷新一次。
            combo->setEditable(false);
            combo->setInsertPolicy(QComboBox::NoInsert);
            combo->setMaxVisibleItems(20);
            combo->setMinimumWidth(130);
            combo->setPlaceholderText("选择 TF frame");
            combo->setToolTip(tip);
            connect(combo, &QComboBox::currentTextChanged, this,
                    [this](const QString&) { onUserEdited(); });
            return combo;
        };
        control_frame_left_combo_ = make_frame_combo(
            "compliance_control_frame_left：左臂曲面贴合控制坐标系（只影响贴合）。\n"
            "从下拉列表选择（来自 RViz 的 TF 帧列表，加上 base 与模型 EE frame）。\n"
            "默认是控制器被控的左臂模型 EE frame（left_ee_frame）；"
            "left_tcp / left_eef / left_tcp_offset / 工具尖端等各自是不同 TF frame，"
            "选中哪个就取其姿态作为贴合旋转轴/方向（不改目标位置，不定义接触点）。");
        control_frame_right_combo_ = make_frame_combo(
            "compliance_control_frame_right：右臂曲面贴合控制坐标系（只影响贴合）。\n"
            "从下拉列表选择（来自 RViz 的 TF 帧列表，加上 base 与模型 EE frame）。\n"
            "默认是控制器被控的右臂模型 EE frame（right_ee_frame）；"
            "right_tcp / right_eef / right_tcp_offset / 工具尖端等各自是不同 TF frame，"
            "选中哪个就取其姿态作为贴合旋转轴/方向（不改目标位置，不定义接触点）。");
        align_grid->addWidget(new QLabel("贴合坐标系 L", align_group), 2, 0);
        align_grid->addWidget(control_frame_left_combo_, 2, 1, 1, 2);
        align_grid->addWidget(new QLabel("贴合坐标系 R", align_group), 2, 3);
        align_grid->addWidget(control_frame_right_combo_, 2, 4, 1, 2);

        align_hint_label_ = new QLabel(
            "外环偏置的是目标姿态，必须由位控轴跟踪：rx/ry/rz 需 S=0。", align_group);
        align_hint_label_->setWordWrap(true);
        align_hint_label_->setStyleSheet("QLabel { color: #666; font-size: 11px; }");
        align_hint_label_->setToolTip(
            "外环偏置的是**目标姿态**，不直接改关节位置积分。\n"
            "rx/ry/rz 必须是位控轴（S=0），否则偏置没有人去跟，贴合不会生效。\n"
            "偏置达到「最大偏置角」说明环境一直在推，属于贴合不到位。");
        align_grid->addWidget(align_hint_label_, 3, 0, 1, 6);

        group_layout->addLayout(align_grid);

        connect(align_enable_cb_, &QCheckBox::toggled,
                this, &ComplianceForcePanel::onUserEdited);
        connect(align_max_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
                this, &ComplianceForcePanel::onUserEdited);
        connect(align_release_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
                this, &ComplianceForcePanel::onUserEdited);

        auto* btn_row = new QHBoxLayout();
        btn_row->setSpacing(10);        apply_btn_ = new QPushButton("应用设定", this);
        apply_btn_->setToolTip(
            "将力控轴选择、F_des 与曲面贴合外环参数写入 /ocs2_arm_controller");
        sync_btn_ = new QPushButton("从控制器同步", this);
        sync_btn_->setToolTip("用最新 compliance_force_status 覆盖本面板编辑框");
        zero_wrench_btn_ = new QPushButton("传感器清零", this);
        zero_wrench_btn_->setToolTip(
            "所有控制模式均可清零；重新标定重力补偿后的残余零偏，期间请保持双臂静止且末端无接触");
        applyButtonVariant(apply_btn_, "primary");
        applyButtonVariant(zero_wrench_btn_, "danger");
        btn_row->addWidget(apply_btn_);
        btn_row->addWidget(sync_btn_);
        btn_row->addStretch();   // 销毁性操作推到右侧，避免顺手误按
        btn_row->addWidget(zero_wrench_btn_);

        // ── 第 1 页：力控（表 + 应用/同步/清零 + 说明）──
        force_layout->addWidget(group);
        force_layout->addLayout(btn_row);
        auto* force_hint = new QLabel(
            "仅在 COMPLIANCE 模式下有数据。F_meas 已含反馈符号约定。", force_page);
        force_hint->setWordWrap(true);
        setHintRole(force_hint, "hint");
        force_layout->addWidget(force_hint);
        force_layout->addStretch();
        const int t_force = ident_tabs->addTab(wrap_scroll(force_page), "力控");
        ident_tabs->setTabToolTip(
            t_force, "力控轴选择 / 设定力 F_des / 曲面贴合外环 / 应用与清零");

        auto* ident_group = new QWidget(ident_tabs);
        auto* ident_layout = new QVBoxLayout(ident_group);
        ident_layout->setContentsMargins(6, 6, 6, 6);
        ident_layout->setSpacing(6);

        // 设置行：用网格 + 显式宽度，窄面板下也不会把「幅值」挤出边界
        auto* ident_settings = new QGridLayout();
        ident_settings->setHorizontalSpacing(8);
        ident_settings->setVerticalSpacing(4);
        identification_arm_combo_ = new QComboBox(ident_group);
        identification_arm_combo_->addItem("左臂", "left");
        identification_arm_combo_->addItem("右臂", "right");
        identification_arm_combo_->setMinimumWidth(
            minTextWidth(QApplication::font(), QString::fromUtf8("左臂"), 60));
        identification_joint_spin_ = new QSpinBox(ident_group);
        identification_joint_spin_->setRange(0, 15);
        identification_joint_spin_->setMinimumWidth(
            minTextWidth(monoUiFont(), QString::fromUtf8("00"), 40));
        identification_joint_amplitude_spin_ = new QDoubleSpinBox(ident_group);
        identification_joint_amplitude_spin_->setDecimals(4);
        identification_joint_amplitude_spin_->setRange(0.001, 0.05);
        identification_joint_amplitude_spin_->setSingleStep(0.002);
        identification_joint_amplitude_spin_->setValue(0.01);
        identification_joint_amplitude_spin_->setSuffix(" rad");
        // 50 = 增减按钮 20 + 左右 padding 14 + 边框 + 余量；40 会把 "rad" 裁掉一个字符
        identification_joint_amplitude_spin_->setMinimumWidth(
            minTextWidth(monoUiFont(), QString::fromUtf8("0.0100 rad"), 50));
        identification_joint_amplitude_spin_->setToolTip(
            "多正弦激励的关节幅值 RMS。\n"
            "越小越安全，但信噪比下降；辨识给出 ζ、T 随幅度的漂移用来判断摩擦影响。");
        ident_settings->addWidget(new QLabel("手臂", ident_group), 0, 0);
        ident_settings->addWidget(identification_arm_combo_, 0, 1);
        ident_settings->addWidget(new QLabel("关节", ident_group), 0, 2);
        ident_settings->addWidget(identification_joint_spin_, 0, 3);
        ident_settings->addWidget(new QLabel("幅值", ident_group), 0, 4);
        ident_settings->addWidget(identification_joint_amplitude_spin_, 0, 5);
        ident_settings->setColumnStretch(5, 1);   // 幅值输入框吃掉多余宽度
        // 不要再给不存在的第 6 列设 stretch：QGridLayout 会凭空造一列把宽度吸走，
        // 结果幅值框停在最小宽度，"rad" 被裁成 "rac"。
        ident_layout->addLayout(ident_settings);

        // 按钮：2×2 网格，窄面板也能全部露出；「停止」用描边红而不是实心红
        auto* ident_buttons = new QGridLayout();
        ident_buttons->setHorizontalSpacing(6);
        ident_buttons->setVerticalSpacing(4);
        position_identification_btn_ = new QPushButton("采集当前关节", ident_group);
        all_joint_identification_btn_ = new QPushButton("采集双臂全部关节", ident_group);
        contact_identification_btn_ = new QPushButton("接触链路辨识", ident_group);
        stop_identification_btn_ = new QPushButton("停止辨识", ident_group);
        position_identification_btn_->setToolTip(
            "无接触条件下辨识关节位置下发 q_cmd 到实测 q_measured 的增益与相位");
        all_joint_identification_btn_->setToolTip(
            "对所选手臂的全部关节依次做同样的多正弦激励与辨识");
        contact_identification_btn_->setToolTip(
            "保持接触条件下辨识实际位移到接触力的增益与相位");
        ident_buttons->addWidget(position_identification_btn_, 0, 0);
        ident_buttons->addWidget(all_joint_identification_btn_, 0, 1);
        ident_buttons->addWidget(contact_identification_btn_, 1, 0);
        ident_buttons->addWidget(stop_identification_btn_, 1, 1);
        ident_buttons->setColumnStretch(2, 1);
        applyButtonVariant(stop_identification_btn_, "danger");
        ident_layout->addLayout(ident_buttons);

        identification_plot_ = new PhaseIdentificationPlot(ident_group);
        identification_plot_->setMinimumHeight(260);
        ident_layout->addWidget(identification_plot_, 1);

        identification_results_table_ = new QTableWidget(0, 5, ident_group);
        identification_results_table_->setHorizontalHeaderLabels(
            {"手臂", "关节", "频率[Hz]", "增益", "相位[deg]"});
        identification_results_table_->horizontalHeader()->setSectionResizeMode(
            QHeaderView::Stretch);
        identification_results_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
        identification_results_table_->setSelectionBehavior(QAbstractItemView::SelectRows);
        identification_results_table_->setFont(monoUiFont());
        identification_results_table_->setProperty("mono", true);
        // 表头不继承表格字体，必须显式设；否则会用默认字号，看起来比正文还大
        identification_results_table_->horizontalHeader()->setFont(monoUiFont());
        identification_results_table_->horizontalHeader()->setProperty("mono", true);
        identification_results_table_->setMinimumHeight(110);
        identification_results_table_->setMaximumHeight(170);
        ident_layout->addWidget(identification_results_table_);

        export_identification_btn_ = new QPushButton("导出 Excel", ident_group);
        export_identification_btn_->setToolTip(
            "将当前逐轴辨识结果导出为 Excel 可直接打开的 UTF-8 CSV 文件");
        auto* export_row = new QHBoxLayout();
        export_row->addWidget(export_identification_btn_);
        export_row->addStretch();
        ident_layout->addLayout(export_row);

        // 垂直可滚动：面板被拖窄/拖矮时不会把内容切掉
        auto* ident_scroll = new QScrollArea(ident_tabs);
        ident_scroll->setWidgetResizable(true);
        ident_scroll->setFrameShape(QFrame::NoFrame);
        ident_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
        ident_scroll->setMinimumWidth(220);   // 允许 dock 缩窄，内容横向滚动
        ident_scroll->setWidget(ident_group);

        // 标签名压到 2 个字：tab bar 的最小宽度直接决定整个面板能缩到多窄。
        // 完整名字放在 tooltip 里，四页一起也只占原来三页的宽度。
        const int t_ident = ident_tabs->addTab(ident_scroll, "辨识");
        ident_tabs->setTabToolTip(t_ident, "位置环 / 接触辨识：关节频率响应与接触参数辨识");
        const int t_payload = ident_tabs->addTab(wrap_scroll(makePayloadWidget()), "负载");
        ident_tabs->setTabToolTip(t_payload, "负载辨识：质量 / 质心 / 惯性参数");
        const int t_path = ident_tabs->addTab(wrap_scroll(makePathWidget()), "轨迹");
        ident_tabs->setTabToolTip(t_path, "轨迹规划：MoveC 圆弧 / 里程下发 / RViz 预览");
        main->addWidget(ident_tabs, 1);

        connect(apply_btn_, &QPushButton::clicked, this, &ComplianceForcePanel::onApplyClicked);
        connect(sync_btn_, &QPushButton::clicked, this, &ComplianceForcePanel::onSyncClicked);
        connect(zero_wrench_btn_, &QPushButton::clicked,
                this, &ComplianceForcePanel::onZeroWrenchClicked);
        connect(position_identification_btn_, &QPushButton::clicked,
                this, &ComplianceForcePanel::onPositionIdentificationClicked);
        connect(all_joint_identification_btn_, &QPushButton::clicked,
                this, &ComplianceForcePanel::onAllJointIdentificationClicked);
        connect(contact_identification_btn_, &QPushButton::clicked,
                this, &ComplianceForcePanel::onContactIdentificationClicked);
        connect(stop_identification_btn_, &QPushButton::clicked,
                this, &ComplianceForcePanel::onStopIdentificationClicked);
        connect(export_identification_btn_, &QPushButton::clicked,
                this, &ComplianceForcePanel::onExportIdentificationClicked);

        status_watchdog_ = new QTimer(this);
        status_watchdog_->setSingleShot(true);
        status_watchdog_->setInterval(300);
        connect(status_watchdog_, &QTimer::timeout, this, [this]() {
            have_status_ = false;
            applyStateBadge(state_badge_, false);
            telemetry_label_->setText("无数据（控制器不在 COMPLIANCE 或未响应）");
            frame_label_->setText("frame: —");
            if (force_side_title_)
            {
                force_side_title_->setText(QString::fromUtf8("—"));
                force_side_title_->setStyleSheet(QString());
            }
            for (int side = 0; side < 2; ++side)
            {
                for (int i = 0; i < 6; ++i)
                {
                    meas_label_[side][i]->setText("—");
                    err_label_[side][i]->setText("—");
                    meas_label_[side][i]->setStyleSheet("QLabel { color: #888; }");
                    err_label_[side][i]->setStyleSheet("QLabel { color: #888; }");
                    axis_name_label_[side][i]->setStyleSheet("QLabel { color: #888; }");
                }
            }
            align_left_label_->setText("—");
            align_right_label_->setText("—");
            align_left_label_->setStyleSheet("QLabel { color: #888; }");
            align_right_label_->setStyleSheet("QLabel { color: #888; }");
            align_hint_label_->setText("COMPLIANCE 状态不可用：无法读取贴合外环状态。");
            setHintRole(align_hint_label_, "hint");
        });

        // ── 瞬时提示浮层看门狗 ──
        // 所有 status_label_->setText() 都是"操作反馈"；这里按文本变化贴样式
        // 并计时 6 s 后自动收起，避免和 20 Hz 的实时遥测互相刷掉。
        applyStateBadge(state_badge_, false);
        notice_watchdog_ = new QTimer(this);
        notice_watchdog_->setInterval(400);
        connect(notice_watchdog_, &QTimer::timeout, this, [this]() {
            if (!status_label_) return;
            const QString current = status_label_->text();
            if (current != last_notice_text_)
            {
                last_notice_text_ = current;
                last_notice_timer_.restart();
                applyNoticeStyle(status_label_, current);
                status_label_->setVisible(!current.isEmpty());
                return;
            }
            if (status_label_->isVisible() && last_notice_timer_.isValid() &&
                last_notice_timer_.elapsed() > 6000)
            {
                status_label_->setVisible(false);
            }
        });
        notice_watchdog_->start();

        // 没有 variant 的按钮（采集/导出/上移…）也统一成手型光标 + 同一最小高度，
        // 免得同一面板里按钮高矮不齐。
        for (auto* button : findChildren<QPushButton*>())
        {
            button->setCursor(Qt::PointingHandCursor);
            button->setMinimumHeight(26);
        }
    }

    ComplianceForcePanel::~ComplianceForcePanel()
    {
        if (payload_process_ && payload_process_->state() != QProcess::NotRunning)
        {
            payload_process_->disconnect(this);
            payload_process_->terminate();
            if (!payload_process_->waitForFinished(2000))
            {
                payload_process_->kill();
                payload_process_->waitForFinished(1000);
            }
        }
    }

    void ComplianceForcePanel::dockToRightAreaOnce()
    {
        // 沿父链找到承载本面板的 QDockWidget（PanelDockWidget 是 QDockWidget 子类），
        // 再找它的 QMainWindow。找不到就什么都不做（离屏渲染 / 单元测试场景）。
        QDockWidget* dock = nullptr;
        for (QWidget* widget = parentWidget(); widget && !dock; widget = widget->parentWidget())
        {
            dock = qobject_cast<QDockWidget*>(widget);
        }
        if (!dock) return;

        auto* window = qobject_cast<QMainWindow*>(dock->parentWidget());
        if (!window) return;

        if (window->dockWidgetArea(dock) == Qt::RightDockWidgetArea) return;
        // 已经在右侧才不搬：否则每次启动都会把用户拖好的位置重置。
        window->addDockWidget(Qt::RightDockWidgetArea, dock);
        dock->show();
    }

    void ComplianceForcePanel::onInitialize()
    {
        // 放到右侧停靠区。
        // rviz2 的 VisualizationFrame::loadPanels() 调 addPanelByName(name, class_id)，
        // 而它的默认参数是 Qt::LeftDockWidgetArea；QMainWindow State 又是在面板
        // 创建**之前** restoreState 的（loadWindowGeometry 先于 loadPanels），所以
        // 配置文件里改 QMainWindow State / Panels 顺序都不可能挪动自定义面板。
        // 只能在这里自己搬一次。
        dockToRightAreaOnce();

        node_ = this->getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();

        // 参数客户端要指向真正在控机器人的控制器：分体 /ocs2_arm_controller，
        // 全身 /ocs2_wbc_controller。launch 通过额外参数 wbc_available 告知模式。
        if (!node_->has_parameter("wbc_available"))
            node_->declare_parameter("wbc_available", false);
        param_node_ = node_->get_parameter("wbc_available").as_bool()
                          ? "/ocs2_wbc_controller" : "/ocs2_arm_controller";
        param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, param_node_);
        RCLCPP_INFO(node_->get_logger(),
                    "ComplianceForcePanel: COMPLIANCE 控制器 = %s", param_node_.c_str());

        zero_wrench_client_ = node_->create_client<std_srvs::srv::Trigger>(
            "/compliance_zero_wrench");
        position_identification_client_ = node_->create_client<std_srvs::srv::Trigger>(
            "/compliance_identify_position_loop");
        all_joint_identification_client_ = node_->create_client<std_srvs::srv::Trigger>(
            "/compliance_identify_all_joint_loops");
        contact_identification_client_ = node_->create_client<std_srvs::srv::Trigger>(
            "/compliance_identify_contact_chain");
        stop_identification_client_ = node_->create_client<std_srvs::srv::Trigger>(
            "/compliance_stop_identification");

        status_sub_ = node_->create_subscription<StatusMsg>(
            "compliance_force_status", 10,
            [this](const StatusMsg::SharedPtr msg)
            {
                // Marshal onto Qt thread
                QMetaObject::invokeMethod(
                    this,
                    [this, msg]() { onStatus(msg); },
                    Qt::QueuedConnection);
            });

        // 轨迹规划标签页（compliance_path）需要节点才能建发布/订阅。
        // 脚点默认跟在 RViz 的 Fixed Frame 下：分体是 base_footprint，全身按
        // 机型/task 由 launch 改写（world 或控制系），不在面板里写死。
        if (path_widget_)
        {
            QString fixed_frame;
            if (auto* context = getDisplayContext())
            {
                if (auto* frame_manager = context->getFrameManager())
                {
                    fixed_frame = QString::fromStdString(frame_manager->getFixedFrame());
                    // 运行中在 RViz 里换 Fixed Frame 时跟着换（用户手改过就不覆盖）
                    connect(frame_manager, &rviz_common::FrameManagerIface::fixedFrameChanged,
                            path_widget_,
                            [this, frame_manager]()
                            {
                                if (!path_widget_) return;
                                path_widget_->setDefaultFrame(
                                    QString::fromStdString(frame_manager->getFixedFrame()));
                            });
                }
            }
            path_widget_->initialize(node_, fixed_frame);
        }

        // 贴合坐标系下拉框：跟随 RViz 的 TF 帧列表刷新（2 s 一次，保留当前文本）。
        frame_list_timer_ = new QTimer(this);
        frame_list_timer_->setInterval(2000);
        connect(frame_list_timer_, &QTimer::timeout,
                this, &ComplianceForcePanel::refreshAlignFrameOptions);
        frame_list_timer_->start();
        refreshAlignFrameOptions();
    }

    void ComplianceForcePanel::load(const rviz_common::Config& config)
    {
        Panel::load(config);
    }

    void ComplianceForcePanel::resizeEvent(QResizeEvent* event)
    {
        Panel::resizeEvent(event);
        applyUiScale();
    }

    void ComplianceForcePanel::applyUiScale()
    {
        // 基准宽度：dock 宽 420 px 时用原始字号。
        // 步进 5%、夹在 85%~125% —— 连续按像素缩放会让字重渲染变模糊，
        // 而且字号变化会反过来改 sizeHint，连续微调会抖动。
        // 上限刻意压在 125%：更宽的 dock 应该把空间给输入框和图表，而不是巨字。
        constexpr int kReferenceWidth = 560;
        if (width() <= 0) return;
        int percent = static_cast<int>(std::lround(100.0 * width() / kReferenceWidth / 5.0)) * 5;
        percent = std::clamp(percent, 90, 110);
        if (percent == ui_scale_percent_) return;
        ui_scale_percent_ = percent;

        g_ui_scale = percent / 100.0;
        setStyleSheet(panelStyle());   // @SMALL@ 换成新字号，整面板重新 polish

        // 正文：整块面板换字体，没有显式字体的子控件全部跟着变
        QFont base = QApplication::font();
        if (base.pointSizeF() > 0.0) base.setPointSizeF(base.pointSizeF() * g_ui_scale);
        setFont(base);

        // 等宽字体是显式设置的，必须跟着重刷（打了 "mono" 标记的那些）
        for (auto* widget : findChildren<QWidget*>())
        {
            if (!widget->property("mono").toBool()) continue;
            widget->setFont(monoUiFont());
        }

        // 徽标/提示条的音量随字号走
        applyStateBadge(state_badge_, have_status_);
        if (status_label_ && status_label_->isVisible())
            applyNoticeStyle(status_label_, status_label_->text());
    }

    void ComplianceForcePanel::save(rviz_common::Config config) const
    {
        Panel::save(config);
    }

    void ComplianceForcePanel::onUserEdited()
    {
        ui_dirty_ = true;
    }

    void ComplianceForcePanel::onApplyClicked()
    {
        applyUiToController();
    }

    void ComplianceForcePanel::onSyncClicked()
    {
        if (!have_status_)
        {
            return;
        }
        syncUiFromStatus(last_status_);
        ui_dirty_ = false;
    }

    void ComplianceForcePanel::onZeroWrenchClicked()
    {
        if (!zero_wrench_client_ || !zero_wrench_client_->service_is_ready())
        {
            status_label_->setText("清零失败: 传感器清零服务不可用，请检查控制器是否已加载");
            return;
        }

        (void)zero_wrench_client_->async_send_request(
            std::make_shared<std_srvs::srv::Trigger::Request>());
        status_label_->setText("传感器清零中…请保持机械臂静止且末端无接触");
    }

    void ComplianceForcePanel::onPositionIdentificationClicked()
    {
        if (!position_identification_client_ ||
            !position_identification_client_->service_is_ready())
        {
            status_label_->setText("位置环辨识失败: 请先进入 COMPLIANCE 模式");
            return;
        }
        identification_plot_->clearData();
        identification_results_table_->setRowCount(0);
        identification_plot_channel_.clear();
        last_identification_result_sequence_ =
            have_status_ ? last_status_.identification_result_sequence : 0;
        const std::string arm = identification_arm_combo_->currentData().toString().toStdString();
        const int joint = identification_joint_spin_->value();
        const double amplitude = identification_joint_amplitude_spin_->value();
        std::vector<rclcpp::Parameter> params = {
            rclcpp::Parameter("compliance_identification_arm", arm),
            rclcpp::Parameter("compliance_identification_joint", static_cast<int64_t>(joint)),
            rclcpp::Parameter("compliance_identification_amplitude_joint", amplitude)};
        (void)param_client_->set_parameters(
            params, [this](std::shared_future<
                              std::vector<rcl_interfaces::msg::SetParametersResult>> future) {
                bool success = true;
                std::string reason;
                try
                {
                    for (const auto& result : future.get())
                    {
                        if (result.successful) continue;
                        success = false;
                        if (!reason.empty()) reason += "; ";
                        reason += result.reason;
                    }
                }
                catch (const std::exception& exception)
                {
                    success = false;
                    reason = exception.what();
                }
                if (success)
                {
                    (void)position_identification_client_->async_send_request(
                        std::make_shared<std_srvs::srv::Trigger::Request>());
                }
                else
                {
                    QMetaObject::invokeMethod(
                        this,
                        [this, reason]() {
                            status_label_->setText(
                                QString("位置环辨识参数写入失败: %1")
                                    .arg(QString::fromStdString(reason)));
                        },
                        Qt::QueuedConnection);
                }
            });
        status_label_->setText("正在写入当前关节辨识参数…");
    }

    void ComplianceForcePanel::onAllJointIdentificationClicked()
    {
        if (!all_joint_identification_client_ ||
            !all_joint_identification_client_->service_is_ready())
        {
            status_label_->setText("全关节采集失败: 请先进入 COMPLIANCE 模式");
            return;
        }
        identification_plot_->clearData();
        identification_results_table_->setRowCount(0);
        identification_plot_channel_.clear();
        last_identification_result_sequence_ =
            have_status_ ? last_status_.identification_result_sequence : 0;
        const double amplitude = identification_joint_amplitude_spin_->value();
        (void)param_client_->set_parameters(
            {rclcpp::Parameter("compliance_identification_amplitude_joint", amplitude)},
            [this](std::shared_future<
                       std::vector<rcl_interfaces::msg::SetParametersResult>> future) {
                bool success = true;
                std::string reason;
                try
                {
                    for (const auto& result : future.get())
                    {
                        if (result.successful) continue;
                        success = false;
                        if (!reason.empty()) reason += "; ";
                        reason += result.reason;
                    }
                }
                catch (const std::exception& exception)
                {
                    success = false;
                    reason = exception.what();
                }
                if (success)
                {
                    (void)all_joint_identification_client_->async_send_request(
                        std::make_shared<std_srvs::srv::Trigger::Request>());
                }
                else
                {
                    QMetaObject::invokeMethod(
                        this,
                        [this, reason]() {
                            status_label_->setText(
                                QString("全关节辨识参数写入失败: %1")
                                    .arg(QString::fromStdString(reason)));
                        },
                        Qt::QueuedConnection);
                }
            });
        status_label_->setText("正在写入全关节辨识参数…");
    }

    void ComplianceForcePanel::onContactIdentificationClicked()
    {
        if (!contact_identification_client_ ||
            !contact_identification_client_->service_is_ready())
        {
            status_label_->setText("接触链路辨识失败: 请先进入 COMPLIANCE 模式");
            return;
        }
        identification_plot_->clearData();
        last_identification_result_sequence_ =
            have_status_ ? last_status_.identification_result_sequence : 0;
        (void)contact_identification_client_->async_send_request(
            std::make_shared<std_srvs::srv::Trigger::Request>());
        status_label_->setText("接触链路辨识请求已发送；请保持稳定接触");
    }

    void ComplianceForcePanel::onStopIdentificationClicked()
    {
        if (stop_identification_client_ && stop_identification_client_->service_is_ready())
        {
            (void)stop_identification_client_->async_send_request(
                std::make_shared<std_srvs::srv::Trigger::Request>());
            status_label_->setText("正在停止辨识并返回起始位姿…");
        }
    }

    void ComplianceForcePanel::onExportIdentificationClicked()
    {
        if (identification_results_table_->rowCount() == 0)
        {
            status_label_->setText("导出失败: 当前没有辨识结果");
            return;
        }

        const QString default_name = QDir::homePath() +
            "/compliance_phase_results_" +
            QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss") + ".csv";
        QString file_name = QFileDialog::getSaveFileName(
            this, "导出相位辨识结果", default_name,
            "Excel CSV (*.csv);;所有文件 (*)");
        if (file_name.isEmpty()) return;
        if (!file_name.endsWith(".csv", Qt::CaseInsensitive)) file_name += ".csv";

        QSaveFile file(file_name);
        if (!file.open(QIODevice::WriteOnly))
        {
            status_label_->setText("导出失败: 无法写入所选文件");
            return;
        }

        // UTF-8 BOM makes Excel recognize Chinese column names without an
        // import wizard. Quote every field so the CSV remains unambiguous.
        QByteArray csv("\xEF\xBB\xBF");
        csv += QStringLiteral("\"手臂\",\"关节\",\"频率[Hz]\",\"增益\",\"相位[deg]\"\r\n")
                   .toUtf8();
        for (int row = 0; row < identification_results_table_->rowCount(); ++row)
        {
            QStringList fields;
            for (int column = 0; column < identification_results_table_->columnCount(); ++column)
            {
                const auto* item = identification_results_table_->item(row, column);
                QString value = item ? item->text() : QString();
                value.replace('"', "\"\"");
                fields.push_back('"' + value + '"');
            }
            csv += (fields.join(',') + "\r\n").toUtf8();
        }

        if (file.write(csv) != csv.size() || !file.commit())
        {
            status_label_->setText("导出失败: 文件写入未完成");
            return;
        }
        status_label_->setText(QString("辨识结果已导出: %1").arg(file_name));
    }

    void ComplianceForcePanel::onStatus(const StatusMsg::SharedPtr msg)
    {
        if (!msg)
        {
            return;
        }
        last_status_ = *msg;
        have_status_ = true;
        if (status_watchdog_) status_watchdog_->start();

        // 路径回放状态（控制器侧权威结果）→ 轨迹规划页的提示行。
        // 三个字段都是定长 string[2] / uint32[2]，下标 0=左臂、1=右臂。
        if (path_widget_)
        {
            static constexpr const char* kArmNames[2] = {"left", "right"};
            for (int side = 0; side < 2; ++side)
            {
                path_widget_->onControllerPathState(
                    QString::fromLatin1(kArmNames[side]), msg->path_sequence[side],
                    QString::fromStdString(msg->path_state[side]),
                    QString::fromStdString(msg->path_message[side]));
            }
        }
        // Older controllers leave these fields at zero (unset), not a 0 N limit.
        for (int side = 0; side < 2; ++side)
        {
            for (int i = 0; i < 6; ++i)
            {
                const double maximum = i < 3 ? 20.0 : 5.0;
                const double reported = i < 3 ? msg->force_setpoint_limit : msg->torque_setpoint_limit;
                const double limit = std::clamp(
                    std::isfinite(reported) && reported > 0.0 ? reported : maximum,
                    i < 3 ? 0.1 : 0.01, maximum);
                QSignalBlocker blocker(setpoint_spin_[side][i]);
                setpoint_spin_[side][i]->setRange(-limit, limit);
            }
        }
        const int joint_count = identification_arm_combo_->currentData().toString() == "right"
            ? msg->right_joint_count : msg->left_joint_count;
        identification_joint_spin_->setMaximum(std::max(0, joint_count - 1));

        const QString ft = QString("FT L=%1 R=%2")
                               .arg(msg->left_ft_active ? "on" : "off")
                               .arg(msg->right_ft_active ? "on" : "off");
        const QString zero_left = !msg->left_ft_active ? "n/a"
            : (msg->left_zero_cal_done ? "done" : "pending");
        const QString zero_right = !msg->right_ft_active ? "n/a"
            : (msg->right_zero_cal_done ? "done" : "pending");
        QString text = QString("%1  |  zero L=%2 R=%3")
                           .arg(ft)
                           .arg(zero_left)
                           .arg(zero_right);
        if (msg->identification_active)
        {
            const QString channel = msg->identification_mode == 1
                ? QString("J%1").arg(msg->identification_joint)
                : QString("axis%1").arg(msg->identification_axis);
            text += QString("  |  辨识 %1 @ %2 Hz")
                .arg(channel)
                .arg(msg->identification_frequency, 0, 'f', 2);
        }
        else if (!msg->identification_message.empty() &&
                 msg->identification_message != "idle")
        {
            text += QString("  |  %1").arg(
                QString::fromStdString(msg->identification_message));
        }
        if (ui_dirty_)
        {
            text += "  |  已修改(未应用)";
        }
        applyStateBadge(state_badge_, true);
        telemetry_label_->setText(text);
        frame_label_->setText(
            QString("base: %1   axis L/R: %2 / %3   align L/R: %4 / %5   sign=%6")
                .arg(QString::fromStdString(msg->header.frame_id))
                .arg(QString::fromStdString(msg->task_frame[0].empty()
                                                ? "base" : msg->task_frame[0]))
                .arg(QString::fromStdString(msg->task_frame[1].empty()
                                                ? "base" : msg->task_frame[1]))
                .arg(QString::fromStdString(msg->control_frame[0].empty()
                                                ? "ee" : msg->control_frame[0]))
                .arg(QString::fromStdString(msg->control_frame[1].empty()
                                                ? "ee" : msg->control_frame[1]))
                .arg(msg->force_feedback_sign, 0, 'f', 0));

        updateMeasuredLabels(*msg);
        updateAlignLabels(*msg);

        identification_plot_->setMode(msg->identification_mode);
        if (msg->identification_active)
        {
            const std::string channel = msg->identification_arm + ":" +
                std::to_string(msg->identification_mode == 1
                    ? msg->identification_joint : msg->identification_axis);
            if (channel != identification_plot_channel_)
            {
                identification_plot_channel_ = channel;
                identification_plot_->clearData();
            }
            identification_plot_->appendSample(
                msg->identification_input, msg->identification_output);
        }
        if (msg->identification_result_valid &&
            msg->identification_result_sequence != last_identification_result_sequence_)
        {
            last_identification_result_sequence_ = msg->identification_result_sequence;
            identification_plot_->appendResult(
                msg->identification_result_frequency,
                msg->identification_gain,
                msg->identification_phase_deg);
            if (msg->identification_result_mode == 1)
            {
                const int row = identification_results_table_->rowCount();
                identification_results_table_->insertRow(row);
                identification_results_table_->setItem(row, 0, new QTableWidgetItem(
                    QString::fromStdString(msg->identification_result_arm)));
                identification_results_table_->setItem(row, 1, new QTableWidgetItem(
                    QString::number(msg->identification_result_joint)));
                identification_results_table_->setItem(row, 2, new QTableWidgetItem(
                    QString::number(msg->identification_result_frequency, 'f', 3)));
                identification_results_table_->setItem(row, 3, new QTableWidgetItem(
                    QString::number(msg->identification_gain, 'g', 5)));
                identification_results_table_->setItem(row, 4, new QTableWidgetItem(
                    QString::number(msg->identification_phase_deg, 'f', 2)));
                identification_results_table_->scrollToBottom();
            }
        }

        if (!ui_dirty_)
        {
            syncUiFromStatus(*msg);
        }
    }

    void ComplianceForcePanel::updateMeasuredLabels(const StatusMsg& msg)
    {
        for (int side = 0; side < 2; ++side)
        {
            const bool ft_on = side == 0 ? msg.left_ft_active : msg.right_ft_active;
            const auto& selection = side == 0
                ? msg.task_selection_left : msg.task_selection_right;
            const auto& setpoint = side == 0
                ? msg.force_setpoint_left : msg.force_setpoint_right;
            const auto& measured = side == 0
                ? msg.force_measured_left : msg.force_measured_right;
            for (int i = 0; i < 6; ++i)
            {
                const double des = setpoint[i];
                const double meas = measured[i];
                const bool force_axis = selection[i] > 0.5;
                const bool active_force = force_axis && ft_on;
                meas_label_[side][i]->setText(
                    ft_on ? QString::number(meas, 'f', 2) : QString("—"));
                err_label_[side][i]->setText(
                    active_force ? QString::number(des - meas, 'f', 2) : QString("—"));
                const QString readout = active_force
                    ? "QLabel { color: #1E88E5; font-weight: bold; }"
                    : "QLabel { color: #888; }";
                meas_label_[side][i]->setStyleSheet(readout);
                const double err = des - meas;
                const double tol = i < 3 ? 1.0 : 0.2;
                if (!active_force)
                    err_label_[side][i]->setStyleSheet("QLabel { color: #888; }");
                else if (std::abs(err) > tol)
                    err_label_[side][i]->setStyleSheet(
                        "QLabel { color: #E53935; font-weight: bold; }");
                else
                    err_label_[side][i]->setStyleSheet(
                        "QLabel { color: #43A047; font-weight: bold; }");
                // 轴名跟着勾选走：一眼看出哪些轴在力控；无 FT 时红字提示不计算。
                axis_name_label_[side][i]->setStyleSheet(
                    active_force ? "QLabel { font-weight: bold; }"
                    : (force_axis ? "QLabel { color: #E53935; }" : QString()));
            }
        }
        const int active_side = force_side_combo_
            ? force_side_combo_->currentIndex() : 0;
        const bool active_ft = active_side == 0
            ? msg.left_ft_active : msg.right_ft_active;
        if (force_side_title_)
        {
            force_side_title_->setText(active_ft
                ? QString::fromUtf8("FT 已启用")
                : QString::fromUtf8("FT 未启用 · 力控不计算"));
            force_side_title_->setStyleSheet(active_ft
                ? QString()
                : "QLabel { color: #E53935; font-weight: bold; }");
        }
    }

    void ComplianceForcePanel::updateAlignLabels(const StatusMsg& msg)
    {
        const auto paint = [&](QLabel* label, const std::array<double, 3>& bias) {
            const double angle = std::sqrt(
                bias[0] * bias[0] + bias[1] * bias[1] + bias[2] * bias[2]);
            if (!msg.align_enabled)
            {
                label->setText("—");
                label->setStyleSheet("QLabel { color: #888; }");
                label->setToolTip("贴合外环未启用 (compliance_align_enable=false)");
                return;
            }
            label->setText(QString("%1 °").arg(angle * kRadToDeg, 0, 'f', 2));
            // |bias| 顶到 align_max = 环境一直在推、贴合不到位（COMPLIANCE.md 诊断表）。
            const bool saturated = msg.align_max > 1e-9 && angle >= 0.99 * msg.align_max;
            label->setStyleSheet(saturated
                ? "QLabel { color: #C62828; font-weight: bold; }"
                : "QLabel { color: #2E7D32; font-weight: bold; }");
            label->setToolTip(QString("轴角向量 [%1 %2 %3] rad，模长 = 当前让位角%4")
                .arg(bias[0], 0, 'f', 4).arg(bias[1], 0, 'f', 4).arg(bias[2], 0, 'f', 4)
                .arg(saturated
                    ? "\n已达偏置上限：环境一直在推，贴合不到位（考虑弹性层或把 TCP 标到接触面中心）"
                    : ""));
        };
        paint(align_left_label_, msg.align_bias_left);
        paint(align_right_label_, msg.align_bias_right);

        // 偏置只能被位控轴跟踪：旋转轴仍为力控时外环不生效（控制器每 5 s 也会 WARN）。
        QString conflict;
        const auto append_conflict = [&](const QString& side, const auto& selection)
        {
            for (int i = 3; i < 6; ++i)
            {
                if (selection[i] > 0.5)
                    conflict += QString("%1:%2 ").arg(side, kAxisNames[i]);
            }
        };
        append_conflict(QString::fromUtf8("L"), msg.task_selection_left);
        append_conflict(QString::fromUtf8("R"), msg.task_selection_right);
        conflict = conflict.trimmed();

        if (!msg.align_enabled)
        {
            align_hint_label_->setText("外环未启用（偏置只作用于目标姿态）");
            setHintRole(align_hint_label_, "hint");
        }
        else if (!conflict.isEmpty())
        {
            align_hint_label_->setText(QString(
                "⚠ %1 仍是力控 (S=1) → 贴合不会生效").arg(conflict));
            align_hint_label_->setToolTip(QString(
                "%1 仍是力控轴 (S=1)：外环偏置的是目标姿态，需要位控轴 (S=0) 去跟。\n"
                "请取消这些轴的「力控」后再应用设定。").arg(conflict));
            setHintRole(align_hint_label_, "hint-warn");
        }
        else
        {
            align_hint_label_->setText(QString(
                "外环正常：rx/ry/rz 均位控，上限 %1°")
                .arg(msg.align_max * kRadToDeg, 0, 'f', 1));
            setHintRole(align_hint_label_, "hint-ok");
        }
    }

    void ComplianceForcePanel::refreshAlignFrameOptions()
    {
        std::vector<std::string> frames;
        if (auto* context = getDisplayContext())
        {
            if (auto* frame_manager = context->getFrameManager())
            {
                frames = frame_manager->getAllFrameNames();
            }
        }
        // 固定项：teleop base frame + 左/右模型 EE frame。
        if (!align_base_frame_.empty()) frames.push_back(align_base_frame_);
        if (!align_left_ee_frame_.empty()) frames.push_back(align_left_ee_frame_);
        if (!align_right_ee_frame_.empty()) frames.push_back(align_right_ee_frame_);
        // 当前选中值也保留在列表里：控制器参数里可能配置了尚未出现在 TF 列表中的 frame。
        const auto append_current = [&frames](QComboBox* combo)
        {
            if (!combo) return;
            const QString current = combo->currentText().trimmed();
            if (!current.isEmpty()) frames.push_back(current.toStdString());
        };
        append_current(control_frame_left_combo_);
        append_current(control_frame_right_combo_);
        std::sort(frames.begin(), frames.end());
        frames.erase(std::unique(frames.begin(), frames.end()), frames.end());

        if (frames != align_frame_options_)
        {
            align_frame_options_ = frames;
            const auto update = [&frames](QComboBox* combo)
            {
                if (!combo) return;
                const QString current = combo->currentText().trimmed();
                {
                    QSignalBlocker blocker(combo);
                    QComboBox::SizeAdjustPolicy policy = combo->sizeAdjustPolicy();
                    combo->setSizeAdjustPolicy(QComboBox::AdjustToContents);
                    combo->clear();
                    for (const auto& frame : frames)
                    {
                        combo->addItem(QString::fromStdString(frame));
                    }
                    combo->setSizeAdjustPolicy(policy);
                }
                selectComboFrame(combo, current);
            };
            update(control_frame_left_combo_);
            update(control_frame_right_combo_);
        }

        // 任务轴系下拉：TF/base 列表 + 专用 "ee"（实时 EE）/ "quat"。
        // surface 不是 frame，单独由「曲面法向(surface)」勾选框控制。
        {
            std::vector<std::string> task_frames = frames;
            task_frames.push_back("ee");
            task_frames.push_back("quat");
            const auto append_task_current = [&task_frames](QComboBox* combo)
            {
                if (!combo) return;
                const QString current = combo->currentText().trimmed();
                if (!current.isEmpty() &&
                    current.compare(QStringLiteral("surface"), Qt::CaseInsensitive) != 0)
                    task_frames.push_back(current.toStdString());
            };
            append_task_current(task_frame_combo_[0]);
            append_task_current(task_frame_combo_[1]);
            std::sort(task_frames.begin(), task_frames.end());
            task_frames.erase(std::unique(task_frames.begin(), task_frames.end()),
                              task_frames.end());
            if (task_frames != task_frame_options_)
            {
                task_frame_options_ = task_frames;
                const auto update_task = [&](QComboBox* combo)
                {
                    if (!combo) return;
                    const QString current = combo->currentText().trimmed();
                    {
                        QSignalBlocker blocker(combo);
                        QComboBox::SizeAdjustPolicy policy = combo->sizeAdjustPolicy();
                        combo->setSizeAdjustPolicy(QComboBox::AdjustToContents);
                        combo->clear();
                        for (const auto& frame : task_frames)
                            combo->addItem(QString::fromStdString(frame));
                        combo->setSizeAdjustPolicy(policy);
                    }
                    if (!current.isEmpty() &&
                        current.compare(QStringLiteral("surface"), Qt::CaseInsensitive) != 0)
                        selectComboFrame(combo, current);
                    else
                        selectComboFrame(combo,
                            QString::fromStdString(align_base_frame_.empty()
                                                       ? "base" : align_base_frame_));
                };
                update_task(task_frame_combo_[0]);
                update_task(task_frame_combo_[1]);
            }
        }

        // 进入 COMPLIANCE 之前还没有 compliance_force_status；先从控制器参数读
        // 左/右模型 EE frame 与当前贴合坐标系配置，把界面默认值显示成实际 EE 名。
        if (align_frame_params_queried_ || !param_client_ ||
            !param_client_->service_is_ready())
        {
            return;
        }
        align_frame_params_queried_ = true;
        (void)param_client_->get_parameters(
            {"left_ee_frame", "right_ee_frame", "compliance_teleop_base_frame",
             "compliance_control_frame", "compliance_control_frame_left",
             "compliance_control_frame_right",
             "compliance_task_frame_left", "compliance_task_frame_right",
             "compliance_task_quat_left", "compliance_task_quat_right"},
            [this](std::shared_future<std::vector<rclcpp::Parameter>> future)
            {
                std::string left_ee = "ee";
                std::string right_ee = "ee";
                std::string base_frame = "base_link";
                std::string legacy = "ee";
                std::string left_cfg;
                std::string right_cfg;
                std::string task_left_cfg;
                std::string task_right_cfg;
                std::vector<double> task_quat_left{0.0, 0.0, 0.0, 1.0};
                std::vector<double> task_quat_right{0.0, 0.0, 0.0, 1.0};
                try
                {
                    for (const auto& param : future.get())
                    {
                        if (param.get_name() == "left_ee_frame" &&
                            param.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
                            left_ee = param.as_string();
                        else if (param.get_name() == "right_ee_frame" &&
                                 param.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
                            right_ee = param.as_string();
                        else if (param.get_name() == "compliance_teleop_base_frame" &&
                                 param.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
                            base_frame = param.as_string();
                        else if (param.get_name() == "compliance_control_frame" &&
                                 param.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
                            legacy = param.as_string();
                        else if (param.get_name() == "compliance_control_frame_left" &&
                                 param.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
                            left_cfg = param.as_string();
                        else if (param.get_name() == "compliance_control_frame_right" &&
                                 param.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
                            right_cfg = param.as_string();
                        else if (param.get_name() == "compliance_task_frame_left" &&
                                 param.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
                            task_left_cfg = param.as_string();
                        else if (param.get_name() == "compliance_task_frame_right" &&
                                 param.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
                            task_right_cfg = param.as_string();
                        else if (param.get_name() == "compliance_task_quat_left" &&
                                 param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY &&
                                 param.as_double_array().size() == 4)
                            task_quat_left = param.as_double_array();
                        else if (param.get_name() == "compliance_task_quat_right" &&
                                 param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY &&
                                 param.as_double_array().size() == 4)
                            task_quat_right = param.as_double_array();
                    }
                }
                catch (const std::exception&)
                {
                    return;
                }
                const auto resolve = [&](const std::string& configured,
                                         const std::string& ee_frame)
                {
                    std::string value = configured.empty() ? legacy : configured;
                    std::string lower = value;
                    std::transform(lower.begin(), lower.end(), lower.begin(),
                                   [](unsigned char ch) {
                                       return static_cast<char>(std::tolower(ch));
                                   });
                    if (value.empty() || lower == "ee" || value == ee_frame)
                        return ee_frame;
                    if (lower == "base" ||
                        (!base_frame.empty() && value == base_frame))
                        return base_frame;
                    return value;
                };
                const auto lower_name = [](std::string value)
                {
                    std::transform(value.begin(), value.end(), value.begin(),
                                   [](unsigned char ch) {
                                       return static_cast<char>(std::tolower(ch));
                                   });
                    return value;
                };
                const auto is_surface = [&](const std::string& configured)
                {
                    return lower_name(configured.empty() ? "base" : configured) ==
                           "surface";
                };
                const auto resolve_task = [&](const std::string& configured)
                {
                    std::string value = configured.empty() ? "base" : configured;
                    const std::string lower = lower_name(value);
                    if (lower == "base" || (!base_frame.empty() && value == base_frame))
                        return base_frame;
                    if (lower == "quat" || lower == "ee")
                        return lower;
                    return value;
                };
                if (left_ee.empty()) left_ee = "ee";
                if (right_ee.empty()) right_ee = "ee";
                if (base_frame.empty()) base_frame = "base";
                const std::string left_text = resolve(left_cfg, left_ee);
                const std::string right_text = resolve(right_cfg, right_ee);
                const bool task_left_surface = is_surface(task_left_cfg);
                const bool task_right_surface = is_surface(task_right_cfg);
                const std::string task_left_text = task_left_surface
                    ? (base_frame.empty() ? std::string("base") : base_frame)
                    : resolve_task(task_left_cfg);
                const std::string task_right_text = task_right_surface
                    ? (base_frame.empty() ? std::string("base") : base_frame)
                    : resolve_task(task_right_cfg);
                QMetaObject::invokeMethod(
                    this,
                    [this, base_frame, left_ee, right_ee, left_text, right_text,
                     task_left_text, task_right_text, task_left_surface,
                     task_right_surface, task_quat_left, task_quat_right]()
                    {
                        align_base_frame_ = base_frame;
                        align_left_ee_frame_ = left_ee;
                        align_right_ee_frame_ = right_ee;
                        const auto apply_default = [](QComboBox* combo,
                                                      const QString& text)
                        {
                            if (!combo) return;
                            const QString current = combo->currentText().trimmed();
                            if (!current.isEmpty() && current != "ee") return;
                            selectComboFrame(combo, text);
                        };
                        apply_default(control_frame_left_combo_,
                                      QString::fromStdString(left_text));
                        apply_default(control_frame_right_combo_,
                                      QString::fromStdString(right_text));
                        if (!ui_dirty_)
                        {
                            const auto set_surface = [this](int side, bool surface)
                            {
                                const auto idx = static_cast<size_t>(side);
                                if (auto* cb = task_surface_cb_[idx])
                                {
                                    QSignalBlocker blocker(cb);
                                    cb->setChecked(surface);
                                }
                                if (auto* combo = task_frame_combo_[idx])
                                    combo->setEnabled(!surface);
                            };
                            selectComboFrame(task_frame_combo_[0],
                                             QString::fromStdString(task_left_text));
                            selectComboFrame(task_frame_combo_[1],
                                             QString::fromStdString(task_right_text));
                            set_surface(0, task_left_surface);
                            set_surface(1, task_right_surface);
                            const auto set_quat = [](std::array<QDoubleSpinBox*, 4>& spins,
                                                     const std::vector<double>& quat)
                            {
                                for (int k = 0; k < 4; ++k)
                                {
                                    if (!spins[static_cast<size_t>(k)]) continue;
                                    QSignalBlocker blocker(spins[static_cast<size_t>(k)]);
                                    spins[static_cast<size_t>(k)]->setValue(
                                        quat[static_cast<size_t>(k)]);
                                }
                            };
                            set_quat(task_quat_spin_[0], task_quat_left);
                            set_quat(task_quat_spin_[1], task_quat_right);
                        }
                        refreshAlignFrameOptions();
                    },
                    Qt::QueuedConnection);
            });
    }

    void ComplianceForcePanel::syncUiFromStatus(const StatusMsg& msg)
    {
        for (int side = 0; side < 2; ++side)
        {
            const auto& selection = side == 0
                ? msg.task_selection_left : msg.task_selection_right;
            const auto& setpoint = side == 0
                ? msg.force_setpoint_left : msg.force_setpoint_right;
            for (int i = 0; i < 6; ++i)
            {
                QSignalBlocker b1(force_axis_cb_[side][i]);
                QSignalBlocker b2(setpoint_spin_[side][i]);
                force_axis_cb_[side][i]->setChecked(selection[i] > 0.5);
                setpoint_spin_[side][i]->setValue(setpoint[i]);
            }
        }
        {
            QSignalBlocker b1(align_enable_cb_);
            QSignalBlocker b2(align_max_spin_);
            QSignalBlocker b3(align_release_spin_);
            QSignalBlocker b4(control_frame_left_combo_);
            QSignalBlocker b5(control_frame_right_combo_);
            align_enable_cb_->setChecked(msg.align_enabled);
            align_max_spin_->setValue(msg.align_max * kRadToDeg);
            align_release_spin_->setValue(msg.align_release);
            const auto set_frame_combo = [](QComboBox* combo,
                                            const std::string& frame)
            {
                if (!combo) return;
                selectComboFrame(combo,
                    QString::fromStdString(frame.empty() ? "ee" : frame));
            };
            set_frame_combo(control_frame_left_combo_, msg.control_frame[0]);
            set_frame_combo(control_frame_right_combo_, msg.control_frame[1]);

            for (int s = 0; s < 2; ++s)
            {
                auto* combo = task_frame_combo_[static_cast<size_t>(s)];
                if (!combo) continue;
                QSignalBlocker b_frame(combo);
                const std::string& frame = msg.task_frame[static_cast<size_t>(s)];
                std::string lower = frame;
                std::transform(lower.begin(), lower.end(), lower.begin(),
                               [](unsigned char ch) {
                                   return static_cast<char>(std::tolower(ch));
                               });
                const bool surface = (lower == "surface");
                if (auto* cb = task_surface_cb_[static_cast<size_t>(s)])
                {
                    QSignalBlocker b_surface(cb);
                    cb->setChecked(surface);
                }
                combo->setEnabled(!surface);
                if (surface)
                {
                    const QString current = combo->currentText().trimmed();
                    if (current.isEmpty() ||
                        current.compare(QStringLiteral("surface"), Qt::CaseInsensitive) == 0)
                    {
                        selectComboFrame(combo,
                            QString::fromStdString(align_base_frame_.empty()
                                                       ? "base" : align_base_frame_));
                    }
                }
                else
                {
                    const QString text = QString::fromStdString(
                        frame.empty()
                            ? (align_base_frame_.empty() ? std::string("base")
                                                         : align_base_frame_)
                            : frame);
                    selectComboFrame(combo, text);
                }
                const auto& quat = s == 0 ? msg.task_quat_left : msg.task_quat_right;
                for (int k = 0; k < 4; ++k)
                {
                    auto* spin = task_quat_spin_[static_cast<size_t>(s)]
                                                [static_cast<size_t>(k)];
                    if (!spin) continue;
                    QSignalBlocker b_spin(spin);
                    spin->setValue(quat[static_cast<size_t>(k)]);
                }
            }
        }
        ui_dirty_ = false;
    }

    void ComplianceForcePanel::applyUiToController()
    {
        if (!param_client_)
        {
            RCLCPP_WARN(node_->get_logger(), "ComplianceForcePanel: param client missing");
            return;
        }
        if (!param_client_->service_is_ready())
        {
            RCLCPP_WARN(node_->get_logger(),
                        "ComplianceForcePanel: %s params not ready", param_node_.c_str());
            status_label_->setText("应用失败: 控制器参数服务不可用");
            return;
        }

        std::vector<double> selection_left(6, 0.0);
        std::vector<double> selection_right(6, 0.0);
        std::vector<double> setpoint_left(6, 0.0);
        std::vector<double> setpoint_right(6, 0.0);
        for (int i = 0; i < 6; ++i)
        {
            selection_left[i] = force_axis_cb_[0][i]->isChecked() ? 1.0 : 0.0;
            selection_right[i] = force_axis_cb_[1][i]->isChecked() ? 1.0 : 0.0;
            setpoint_left[i] = setpoint_spin_[0][i]->value();
            setpoint_right[i] = setpoint_spin_[1][i]->value();
        }

        const bool align_enabled = align_enable_cb_->isChecked();
        const double align_max_deg = align_max_spin_->value();
        const double align_release = align_release_spin_->value();
        const auto normalize_frame = [](QString text)
        {
            text = text.trimmed();
            return text.isEmpty() ? std::string("ee") : text.toStdString();
        };
        const std::string control_frame_left =
            normalize_frame(control_frame_left_combo_->currentText());
        const std::string control_frame_right =
            normalize_frame(control_frame_right_combo_->currentText());
        const auto task_frame_for = [](QCheckBox* surface_cb, QComboBox* combo)
        {
            if (surface_cb && surface_cb->isChecked()) return std::string("surface");
            QString text = combo ? combo->currentText().trimmed() : QString();
            return text.isEmpty() ? std::string("base") : text.toStdString();
        };
        const std::string task_frame_left =
            task_frame_for(task_surface_cb_[0], task_frame_combo_[0]);
        const std::string task_frame_right =
            task_frame_for(task_surface_cb_[1], task_frame_combo_[1]);
        std::vector<double> task_quat_left{0.0, 0.0, 0.0, 1.0};
        std::vector<double> task_quat_right{0.0, 0.0, 0.0, 1.0};
        for (int k = 0; k < 4; ++k)
        {
            if (task_quat_spin_[0][static_cast<size_t>(k)])
                task_quat_left[static_cast<size_t>(k)] =
                    task_quat_spin_[0][static_cast<size_t>(k)]->value();
            if (task_quat_spin_[1][static_cast<size_t>(k)])
                task_quat_right[static_cast<size_t>(k)] =
                    task_quat_spin_[1][static_cast<size_t>(k)]->value();
        }
        std::vector<rclcpp::Parameter> params = {
            rclcpp::Parameter("compliance_task_selection_left", selection_left),
            rclcpp::Parameter("compliance_task_selection_right", selection_right),
            rclcpp::Parameter("compliance_force_setpoint_left", setpoint_left),
            rclcpp::Parameter("compliance_force_setpoint_right", setpoint_right),
            rclcpp::Parameter("compliance_task_frame_left", task_frame_left),
            rclcpp::Parameter("compliance_task_frame_right", task_frame_right),
            rclcpp::Parameter("compliance_task_quat_left", task_quat_left),
            rclcpp::Parameter("compliance_task_quat_right", task_quat_right),
            rclcpp::Parameter("compliance_control_frame_left", control_frame_left),
            rclcpp::Parameter("compliance_control_frame_right", control_frame_right),
            rclcpp::Parameter("compliance_align_enable", align_enabled),
            rclcpp::Parameter("compliance_align_max",
                              align_max_deg * kDegToRad),
            rclcpp::Parameter("compliance_align_release", align_release),
        };
        status_label_->setText("正在应用设定…");
        (void)param_client_->set_parameters(
            params,
            [this, selection_left, selection_right, setpoint_left, setpoint_right,
             task_frame_left, task_frame_right, task_quat_left, task_quat_right,
             control_frame_left, control_frame_right, align_enabled, align_max_deg,
             align_release](std::shared_future<
                std::vector<rcl_interfaces::msg::SetParametersResult>> future) {
                bool success = true;
                std::string reason;
                try
                {
                    for (const auto& result : future.get())
                    {
                        if (result.successful) continue;
                        success = false;
                        if (!reason.empty()) reason += "; ";
                        reason += result.reason;
                    }
                }
                catch (const std::exception& exception)
                {
                    success = false;
                    reason = exception.what();
                }
                QMetaObject::invokeMethod(
                    this,
                    [this, selection_left, selection_right, setpoint_left,
                     setpoint_right, task_frame_left, task_frame_right,
                     task_quat_left, task_quat_right,
                     control_frame_left, control_frame_right,
                     align_enabled, align_max_deg, align_release, success, reason]() {
                        if (!success)
                        {
                            ui_dirty_ = true;
                            status_label_->setText(
                                QString("应用失败: %1")
                                    .arg(QString::fromStdString(reason)));
                            return;
                        }
                        ui_dirty_ = false;
                        status_label_->setText("COMPLIANCE  |  已应用设定");
                        RCLCPP_INFO(
                            node_->get_logger(),
                            "ComplianceForcePanel applied: "
                            "S L=[%.0f %.0f %.0f %.0f %.0f %.0f] "
                            "R=[%.0f %.0f %.0f %.0f %.0f %.0f] "
                            "F_des L=[%.2f %.2f %.2f %.2f %.2f %.2f] "
                            "R=[%.2f %.2f %.2f %.2f %.2f %.2f] "
                            "task_frame_left=%s task_frame_right=%s "
                            "task_quat L=[%.4f %.4f %.4f %.4f] R=[%.4f %.4f %.4f %.4f] "
                            "align_frame_left=%s align_frame_right=%s "
                            "align=%s max=%.1fdeg release=%.2f",
                            selection_left[0], selection_left[1], selection_left[2],
                            selection_left[3], selection_left[4], selection_left[5],
                            selection_right[0], selection_right[1], selection_right[2],
                            selection_right[3], selection_right[4], selection_right[5],
                            setpoint_left[0], setpoint_left[1], setpoint_left[2],
                            setpoint_left[3], setpoint_left[4], setpoint_left[5],
                            setpoint_right[0], setpoint_right[1], setpoint_right[2],
                            setpoint_right[3], setpoint_right[4], setpoint_right[5],
                            task_frame_left.c_str(), task_frame_right.c_str(),
                            task_quat_left[0], task_quat_left[1],
                            task_quat_left[2], task_quat_left[3],
                            task_quat_right[0], task_quat_right[1],
                            task_quat_right[2], task_quat_right[3],
                            control_frame_left.c_str(),
                            control_frame_right.c_str(),
                            align_enabled ? "on" : "off", align_max_deg,
                            align_release);
                    },
                    Qt::QueuedConnection);
            });
    }

}  // namespace arms_rviz_control_plugin

PLUGINLIB_EXPORT_CLASS(arms_rviz_control_plugin::ComplianceForcePanel, rviz_common::Panel)
