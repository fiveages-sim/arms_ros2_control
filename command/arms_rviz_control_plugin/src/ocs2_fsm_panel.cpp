#include "arms_rviz_control_plugin/ocs2_fsm_panel.hpp"

#include <rviz_common/display_context.hpp>
#include <rclcpp/rclcpp.hpp>
#include <QTimer>
#include <QStandardItemModel>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QFont>
#include <QFontMetrics>
#include <QGridLayout>
#include <QGuiApplication>
#include <QScreen>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <utility>
#include <arms_controller_common/utils/FSMStateTransitionValidator.h>

namespace arms_rviz_control_plugin
{
    namespace
    {
        qreal uiScale()
        {
            qreal scale = 1.0;
            const QScreen* screen = QGuiApplication::primaryScreen();
            if (screen)
            {
                scale = std::max(scale, screen->availableGeometry().width() / 1920.0);
                scale = std::max(scale, screen->logicalDotsPerInchX() / 96.0);
            }
            return std::min(scale, 1.35);
        }

        int scaled(int value)
        {
            return std::max(1, static_cast<int>(std::round(value * uiScale())));
        }

        QFrame* makeVerticalDivider(QWidget* parent, int height)
        {
            auto* line = new QFrame(parent);
            line->setFrameShape(QFrame::VLine);
            line->setFrameShadow(QFrame::Sunken);
            line->setFixedSize(scaled(2), height);
            line->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
            return line;
        }

        QString buttonStyle(const QString& background)
        {
            return QString("QPushButton { background-color: %1; color: white; font-weight: bold; font-size: %2px; }")
                .arg(background)
                .arg(scaled(13));
        }
    }  // namespace

    OCS2FSMPanel::OCS2FSMPanel(QWidget* parent)
        : Panel(parent)
    {
        const int title_font_size = scaled(14);
        const int badge_font_size = scaled(9);
        const int label_font_size = scaled(13);
        const int switch_width = scaled(72);
        const int switch_height = scaled(32);
        const int inner_spacing = scaled(4);
        const int compact_label_height = scaled(18);
        const int compact_stack_height = compact_label_height + scaled(2) + switch_height;
        const int switch_cell_height = switch_height;
        const int combo_height = scaled(28);
        const int hold_button_height = scaled(28);
        const int grid_h_spacing = scaled(12);
        const int grid_v_spacing = scaled(4);
        QFont wbc_label_font;
        wbc_label_font.setPixelSize(label_font_size);
        const QFontMetrics label_fm(wbc_label_font);
        const int pair_label_width = std::max({
            label_fm.horizontalAdvance(QString::fromUtf8("双臂耦合")),
            label_fm.horizontalAdvance(QString::fromUtf8("身体模式")),
            label_fm.horizontalAdvance(QString::fromUtf8("参考关节"))
        }) + scaled(2);
        const int pair_content_width = pair_label_width + inner_spacing + switch_width;
        const int pair_cell_width = pair_content_width + scaled(12);
        const int wbc_row_width = 2 * pair_cell_width + grid_h_spacing;
        const int compact_cell_width = (wbc_row_width - 2 * grid_h_spacing) / 3;
        const int panel_width = wbc_row_width;
        const int combo_padding_left = scaled(4);
        const int combo_padding_right = scaled(12);
        const int combo_dropdown_width = scaled(10);

        // Create main layout
        auto* main_layout = new QVBoxLayout(this);
        setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred);

        // Title with status indicator - centered
        auto* title_layout = new QHBoxLayout();
        auto* title_label = new QLabel("Current FSM", this);
        title_label->setStyleSheet(QString("QLabel { font-weight: bold; font-size: %1px; }").arg(title_font_size));

        // Small status indicator
        current_state_label_ = std::make_unique<QLabel>("HOLD", this);
        current_state_label_->setStyleSheet(QString(
            "QLabel { padding: %1px %2px; background-color: #e3f2fd; border: 1px solid #2196F3; "
            "font-weight: bold; font-size: %3px; border-radius: %4px; margin: 0px; }")
            .arg(scaled(1))
            .arg(scaled(4))
            .arg(badge_font_size)
            .arg(scaled(2)));
        current_state_label_->setFixedSize(scaled(44), scaled(16));
        current_state_label_->setAlignment(Qt::AlignCenter);

        title_layout->addStretch();
        title_layout->addWidget(title_label);
        title_layout->addWidget(current_state_label_.get());
        title_layout->addStretch();
        main_layout->addLayout(title_layout);

        // State transition buttons group
        button_group_ = std::make_unique<QGroupBox>(this);
        button_group_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
        auto* button_layout = new QVBoxLayout(button_group_.get());
        button_layout->setSpacing(2);

        // HOME → HOLD (command = 2)
        home_to_hold_btn_ = std::make_unique<QPushButton>("HOLD", this);
        home_to_hold_btn_->setStyleSheet(buttonStyle("#FF9800"));
        button_layout->addWidget(home_to_hold_btn_.get());

        // Switch pose button (command = 4) - 只在HOME状态显示
        switch_pose_btn_ = std::make_unique<QPushButton>("切换姿态 (Home ↔ Rest)", this);
        switch_pose_btn_->setStyleSheet(buttonStyle("#FF5722"));
        button_layout->addWidget(switch_pose_btn_.get());

        // HOLD → OCS2, MOVEJ, COMPLIANCE 同一行
        auto* hold_to_row = new QHBoxLayout();
        hold_to_row->setSpacing(2);
        hold_to_ocs2_btn_ = std::make_unique<QPushButton>("OCS2", this);
        hold_to_ocs2_btn_->setStyleSheet(buttonStyle("#2196F3"));
        hold_to_row->addWidget(hold_to_ocs2_btn_.get());
        hold_to_movej_btn_ = std::make_unique<QPushButton>("MOVEJ", this);
        hold_to_movej_btn_->setStyleSheet(buttonStyle("#009688"));
        hold_to_row->addWidget(hold_to_movej_btn_.get());
        hold_to_compliance_btn_ = std::make_unique<QPushButton>("COMPLIANCE", this);
        hold_to_compliance_btn_->setStyleSheet(buttonStyle("#4CAF50"));
        hold_to_row->addWidget(hold_to_compliance_btn_.get());
        button_layout->addLayout(hold_to_row);

        // OCS2 → HOLD 和 MOVEJ → HOLD 同一行
        auto* to_hold_row = new QHBoxLayout();
        to_hold_row->setSpacing(2);
        ocs2_to_hold_btn_ = std::make_unique<QPushButton>("HOLD", this);
        ocs2_to_hold_btn_->setStyleSheet(buttonStyle("#FF9800"));
        to_hold_row->addWidget(ocs2_to_hold_btn_.get());
        movej_to_hold_btn_ = std::make_unique<QPushButton>("HOLD", this);
        movej_to_hold_btn_->setStyleSheet(buttonStyle("#FF9800"));
        to_hold_row->addWidget(movej_to_hold_btn_.get());
        button_layout->addLayout(to_hold_row);

        // COMPLIANCE → HOLD (command = 2)
        compliance_to_hold_btn_ = std::make_unique<QPushButton>("HOLD", this);
        compliance_to_hold_btn_->setStyleSheet(buttonStyle("#FF9800"));
        button_layout->addWidget(compliance_to_hold_btn_.get());

        // COMPLIANCE stiffness presets: 软 / 中 / 硬
        compliance_preset_row_ = std::make_unique<QWidget>(this);
        auto* preset_layout = new QHBoxLayout(compliance_preset_row_.get());
        preset_layout->setContentsMargins(0, scaled(2), 0, 0);
        preset_layout->setSpacing(2);
        auto* preset_label = new QLabel("刚度:", compliance_preset_row_.get());
        preset_label->setStyleSheet(QString("QLabel { font-size: %1px; }").arg(scaled(12)));
        compliance_soft_btn_ = std::make_unique<QPushButton>("软", this);
        compliance_medium_btn_ = std::make_unique<QPushButton>("中", this);
        compliance_hard_btn_ = std::make_unique<QPushButton>("硬", this);
        compliance_custom_btn_ = std::make_unique<QPushButton>("自定义", this);
        compliance_soft_btn_->setCheckable(true);
        compliance_medium_btn_->setCheckable(true);
        compliance_hard_btn_->setCheckable(true);
        compliance_custom_btn_->setCheckable(true);
        compliance_soft_btn_->setToolTip(
            "软：位姿跟踪更柔、力轴更顺从（低 K / 低 D）");
        compliance_medium_btn_->setToolTip(
            "中：默认刚度（控制器默认参数）");
        compliance_hard_btn_->setToolTip(
            "硬：位姿跟踪更刚、力轴更硬（高 K / 高 D）");
        compliance_custom_btn_->setToolTip(
            "自定义：不覆盖任何参数，直接用 compliance.yaml（或 ros2 param set 在线调过）的值");
        preset_layout->addWidget(preset_label);
        preset_layout->addWidget(compliance_soft_btn_.get());
        preset_layout->addWidget(compliance_medium_btn_.get());
        preset_layout->addWidget(compliance_hard_btn_.get());
        preset_layout->addWidget(compliance_custom_btn_.get());
        button_layout->addWidget(compliance_preset_row_.get());
        compliance_preset_row_->setVisible(false);
        updateCompliancePresetButtonStyles();

        // HOLD → HOME (command = 1)
        hold_to_home_btn_ = std::make_unique<QPushButton>("HOME", this);
        hold_to_home_btn_->setStyleSheet(buttonStyle("#9C27B0"));
        button_layout->addWidget(hold_to_home_btn_.get());

        main_layout->addWidget(button_group_.get(), 0, Qt::AlignHCenter);

        // ==================== WBC Control Section (OCS2 mode only) ====================
        wbc_container_ = std::make_unique<QWidget>(this);
        wbc_container_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
        wbc_layout_ = std::make_unique<QVBoxLayout>(wbc_container_.get());
        wbc_layout_->setContentsMargins(0, scaled(8), 0, 0);
        wbc_layout_->setSpacing(scaled(4));

        // Add separator line
        auto* separator = new QFrame(this);
        separator->setFrameShape(QFrame::HLine);
        separator->setFrameShadow(QFrame::Sunken);
        wbc_layout_->addWidget(separator);

        // Upper button layout (equal-width rows)
        upper_button_layout_ = std::make_unique<QGridLayout>();
        upper_button_layout_->setHorizontalSpacing(0);
        upper_button_layout_->setVerticalSpacing(grid_v_spacing);

        const QString label_style = QString("QLabel { font-size: %1px; padding: 0px; }").arg(label_font_size);

        auto makeDividerCol = [&](int height) {
            auto* wrap = new QWidget(this);
            wrap->setFixedSize(grid_h_spacing, height);
            auto* wrap_layout = new QHBoxLayout(wrap);
            wrap_layout->setContentsMargins(0, 0, 0, 0);
            wrap_layout->addWidget(makeVerticalDivider(this, height), 0, Qt::AlignHCenter);
            return wrap;
        };

        auto makeRow = [&](int height) {
            auto* row = new QWidget(this);
            row->setFixedSize(wbc_row_width, height);
            auto* layout = new QHBoxLayout(row);
            layout->setContentsMargins(0, 0, 0, 0);
            layout->setSpacing(0);
            return std::pair<QWidget*, QHBoxLayout*>{row, layout};
        };

        auto makeStackedSwitchCell = [&](QLabel* label, SwitchButton* sw) {
            label->setAlignment(Qt::AlignHCenter | Qt::AlignVCenter);
            label->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
            label->setFixedHeight(compact_label_height);
            label->setStyleSheet(label_style);

            auto* layout = new QVBoxLayout();
            layout->setContentsMargins(0, 0, 0, 0);
            layout->setSpacing(scaled(2));
            layout->addWidget(label, 0, Qt::AlignHCenter);
            layout->addWidget(sw, 0, Qt::AlignHCenter);

            auto* widget = new QWidget(this);
            widget->setFixedSize(compact_cell_width, compact_stack_height);
            widget->setLayout(layout);
            return widget;
        };

        auto [compact_row, compact_row_layout] = makeRow(compact_stack_height);

        base_label_ = std::make_unique<QLabel>("底盘", this);
        base_switch_ = std::make_unique<SwitchButton>(this);
        compact_row_layout->addWidget(makeStackedSwitchCell(base_label_.get(), base_switch_.get()));
        compact_row_layout->addWidget(makeDividerCol(compact_stack_height));

        left_arm_label_ = std::make_unique<QLabel>("左臂", this);
        left_arm_switch_ = std::make_unique<SwitchButton>(this);
        compact_row_layout->addWidget(makeStackedSwitchCell(left_arm_label_.get(), left_arm_switch_.get()));
        compact_row_layout->addWidget(makeDividerCol(compact_stack_height));

        right_arm_label_ = std::make_unique<QLabel>("右臂", this);
        right_arm_switch_ = std::make_unique<SwitchButton>(this);
        compact_row_layout->addWidget(makeStackedSwitchCell(right_arm_label_.get(), right_arm_switch_.get()));

        upper_button_layout_->addWidget(compact_row, 0, 0);

        const int pair_block_height = 2 * switch_cell_height + grid_v_spacing;
        auto* pair_block = new QWidget(this);
        pair_block->setFixedSize(wbc_row_width, pair_block_height);
        auto* pair_grid = new QGridLayout(pair_block);
        const int pair_padding = (pair_cell_width - pair_content_width) / 2;
        pair_grid->setContentsMargins(pair_padding, 0, pair_padding, 0);
        pair_grid->setHorizontalSpacing(0);
        pair_grid->setVerticalSpacing(grid_v_spacing);
        pair_grid->setColumnMinimumWidth(0, pair_label_width);
        pair_grid->setColumnMinimumWidth(1, inner_spacing);
        pair_grid->setColumnMinimumWidth(2, switch_width);
        pair_grid->setColumnMinimumWidth(3, 0);
        pair_grid->setColumnMinimumWidth(4, grid_h_spacing + 2 * pair_padding);
        pair_grid->setColumnMinimumWidth(5, pair_label_width);
        pair_grid->setColumnMinimumWidth(6, inner_spacing);
        pair_grid->setColumnMinimumWidth(7, switch_width);

        auto setupPairLabel = [&](QLabel* label) {
            label->setFixedWidth(pair_label_width);
            label->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Preferred);
            label->setStyleSheet(label_style);
            label->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
        };

        bimanual_label_ = std::make_unique<QLabel>("双臂耦合", this);
        setupPairLabel(bimanual_label_.get());
        bimanual_switch_ = std::make_unique<SwitchButton>(this);
        pair_grid->addWidget(bimanual_label_.get(), 0, 0, Qt::AlignVCenter | Qt::AlignLeft);
        pair_grid->addWidget(bimanual_switch_.get(), 0, 2, Qt::AlignVCenter | Qt::AlignLeft);

        pair_grid->addWidget(makeDividerCol(pair_block_height), 0, 4, 2, 1, Qt::AlignHCenter);

        home_pose_label_ = std::make_unique<QLabel>("参考关节", this);
        setupPairLabel(home_pose_label_.get());
        home_pose_switch_ = std::make_unique<SwitchButton>(this);
        pair_grid->addWidget(home_pose_label_.get(), 0, 5, Qt::AlignVCenter | Qt::AlignLeft);
        pair_grid->addWidget(home_pose_switch_.get(), 0, 7, Qt::AlignVCenter | Qt::AlignLeft);

        body_label_ = std::make_unique<QLabel>("身体模式", this);
        setupPairLabel(body_label_.get());
        body_combo_box_ = std::make_unique<QComboBox>(this);
        body_combo_box_->setFixedSize(switch_width, combo_height);
        body_combo_box_->setStyleSheet(QString(R"(
            QComboBox {
                font-size: %1px;
                padding: %2px %3px %2px %4px;
                border: 1px solid #bdbdbd;
                border-radius: %5px;
                background: white;
            }
            QComboBox:hover {
                border: 1px solid #9e9e9e;
            }
            QComboBox:focus {
                border: 1px solid #66bb6a;
            }
            QComboBox::drop-down {
                subcontrol-origin: padding;
                subcontrol-position: top right;
                width: %6px;
                border: none;
            }
            QComboBox QAbstractItemView {
                font-size: %1px;
                border: 1px solid #cfcfcf;
                selection-background-color: #e8f5e9;
                selection-color: black;
                outline: none;
            }
        )")
            .arg(label_font_size)
            .arg(scaled(2))
            .arg(combo_padding_right)
            .arg(combo_padding_left)
            .arg(scaled(6))
            .arg(combo_dropdown_width));
        pair_grid->addWidget(body_label_.get(), 1, 0, Qt::AlignVCenter | Qt::AlignLeft);
        pair_grid->addWidget(body_combo_box_.get(), 1, 2, Qt::AlignVCenter | Qt::AlignLeft);

        head_label_ = std::make_unique<QLabel>("头部模式", this);
        setupPairLabel(head_label_.get());
        head_combo_box_ = std::make_unique<QComboBox>(this);
        head_combo_box_->setFixedSize(switch_width, combo_height);
        head_combo_box_->setStyleSheet(body_combo_box_->styleSheet());
        using State = arms_ros2_control_msgs::msg::WbcCurrentState;
        head_combo_box_->addItem("禁用", State::HEAD_DISABLED);
        head_combo_box_->addItem("追踪", State::HEAD_TRACKING);
        head_combo_box_->addItem("注视", State::HEAD_GAZE);
        head_combo_box_->addItem("朝前", State::HEAD_FORWARD);
        pair_grid->addWidget(head_label_.get(), 1, 5, Qt::AlignVCenter | Qt::AlignLeft);
        pair_grid->addWidget(head_combo_box_.get(), 1, 7, Qt::AlignVCenter | Qt::AlignLeft);

        auto* ocs2_to_hold_wbc_btn = new QPushButton("HOLD", this);
        ocs2_to_hold_wbc_btn->setStyleSheet(buttonStyle("#FF9800"));
        ocs2_to_hold_wbc_btn->setFixedHeight(hold_button_height);

        upper_button_layout_->addWidget(pair_block, 1, 0);

        wbc_layout_->addLayout(upper_button_layout_.get());
        wbc_layout_->addWidget(ocs2_to_hold_wbc_btn, 0, Qt::AlignHCenter);
        wbc_container_->setFixedSize(panel_width, wbc_container_->sizeHint().height());
        button_group_->setFixedSize(panel_width, wbc_container_->height());
        button_group_->ensurePolished();
        button_layout->activate();
        ocs2_to_hold_wbc_btn->setFixedWidth(hold_to_home_btn_->width());

        main_layout->addWidget(wbc_container_.get(), 0, Qt::AlignHCenter);

        // ── 全身联合 QP（腰部模式 / 联合 QP 参与的手臂）──
        // 从 ComplianceForcePanel 移到这里：和「身体模式」「头部模式」同属
        // 全身层面的一次性设置，排在一起比塞在力控面板里更好找。
        // 排版与配色直接复用上面 body_combo_box_ 的样式，尺寸也按同一套比例。
        waist_qp_container_ = std::make_unique<QWidget>(this);
        waist_qp_container_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
        auto* qp_outer = new QVBoxLayout(waist_qp_container_.get());
        qp_outer->setContentsMargins(0, scaled(4), 0, 0);
        qp_outer->setSpacing(scaled(3));

        auto* qp_grid = new QGridLayout();
        qp_grid->setContentsMargins(0, 0, 0, 0);
        qp_grid->setHorizontalSpacing(scaled(8));
        qp_grid->setVerticalSpacing(scaled(3));
        qp_grid->setColumnMinimumWidth(0, pair_label_width);

        const auto make_qp_combo = [&](QComboBox* combo) {
            combo->setFixedSize(switch_width, combo_height);
            combo->setStyleSheet(body_combo_box_->styleSheet());
            // itemData 就是参数原文；读取失败时保持 -1 + placeholder，不造假选项。
            combo->setCurrentIndex(-1);
        };

        waist_mode_combo_ = std::make_unique<QComboBox>(this);
        make_qp_combo(waist_mode_combo_.get());
        waist_mode_combo_->addItem("自由", QString::fromUtf8("qp_always"));
        waist_mode_combo_->addItem("被动", QString::fromUtf8("qp_gated"));
        waist_mode_combo_->setPlaceholderText("读取中…");
        waist_mode_combo_->setToolTip(
            "compliance_waist_mode\n"
            "自由：qp_always —— 腰部关节常驻联合 QP，主动分担手臂负载。\n"
            "被动：qp_gated —— 平时保持当前指令，只在手臂条件数超阈、接近限位\n"
            "或伸展比超阈时才把腰放进 QP。");

        joint_solve_arms_combo_ = std::make_unique<QComboBox>(this);
        make_qp_combo(joint_solve_arms_combo_.get());
        joint_solve_arms_combo_->addItem("双臂", QString::fromUtf8("both"));
        joint_solve_arms_combo_->addItem("左臂", QString::fromUtf8("left"));
        joint_solve_arms_combo_->addItem("右臂", QString::fromUtf8("right"));
        joint_solve_arms_combo_->setPlaceholderText("读取中…");
        joint_solve_arms_combo_->setToolTip(
            "compliance_joint_solve_arms —— 联合 QP 追踪哪只手的 target\n"
            "双臂：两侧任务行一起求解（默认，腰同时服务两只手）。\n"
            "左臂/右臂：只把该侧手臂放进 QP，另一侧关节指令冻结。\n"
            "注意：冻结的是关节，腰部运动仍会带着那条手臂整体平移。");

        auto* waist_label = new QLabel("腰部模式", this);
        waist_label->setFixedWidth(pair_label_width);
        waist_label->setStyleSheet(label_style);
        auto* arms_label = new QLabel("联合 QP", this);
        arms_label->setFixedWidth(pair_label_width);
        arms_label->setStyleSheet(label_style);
        qp_grid->addWidget(waist_label, 0, 0, Qt::AlignVCenter | Qt::AlignLeft);
        qp_grid->addWidget(waist_mode_combo_.get(), 0, 1, Qt::AlignVCenter | Qt::AlignLeft);
        qp_grid->addWidget(arms_label, 1, 0, Qt::AlignVCenter | Qt::AlignLeft);
        qp_grid->addWidget(joint_solve_arms_combo_.get(), 1, 1,
                           Qt::AlignVCenter | Qt::AlignLeft);
        qp_outer->addLayout(qp_grid);

        waist_qp_hint_label_ = std::make_unique<QLabel>(
            "选中即写参数，不需要「应用」。仅全身控制器有效。", this);
        waist_qp_hint_label_->setWordWrap(true);
        waist_qp_hint_label_->setStyleSheet(
            QString("QLabel { color: #666; font-size: %1px; }").arg(scaled(11)));
        qp_outer->addWidget(waist_qp_hint_label_.get());

        waist_qp_container_->setFixedSize(panel_width,
                                          waist_qp_container_->sizeHint().height());
        main_layout->addWidget(waist_qp_container_.get(), 0, Qt::AlignHCenter);
        waist_qp_container_->setVisible(false);   // 只在 COMPLIANCE 下显示

        // Reserve the full WBC height before its initially hidden controls are shown.
        const auto margins = main_layout->contentsMargins();
        setMinimumSize(panel_width + margins.left() + margins.right(),
            margins.top() + title_layout->sizeHint().height()
            + main_layout->spacing() + wbc_container_->height()
            + main_layout->spacing() + waist_qp_container_->height()
            + margins.bottom());

        // Connect signals
        connect(home_to_hold_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onHomeToHold);
        connect(hold_to_ocs2_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onHoldToOCS2);
        connect(ocs2_to_hold_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onOCS2ToHold);
        connect(hold_to_movej_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onHoldToMoveJ);
        connect(movej_to_hold_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onMoveJToHold);
        connect(hold_to_compliance_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onHoldToCompliance);
        connect(compliance_to_hold_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onComplianceToHold);
        connect(compliance_soft_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onComplianceSoft);
        connect(compliance_medium_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onComplianceMedium);
        connect(compliance_hard_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onComplianceHard);
        connect(compliance_custom_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onComplianceCustom);
        connect(hold_to_home_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onHoldToHome);
        connect(switch_pose_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onSwitchPose);

        // Connect WBC signals
        connect(base_switch_.get(), &SwitchButton::clicked, this, &OCS2FSMPanel::onBaseToggled);
        connect(bimanual_switch_.get(), &SwitchButton::clicked, this, &OCS2FSMPanel::onBimanualToggled);
        connect(left_arm_switch_.get(), &SwitchButton::clicked, this, &OCS2FSMPanel::onLeftArmToggled);
        connect(right_arm_switch_.get(), &SwitchButton::clicked, this, &OCS2FSMPanel::onRightArmToggled);
        connect(home_pose_switch_.get(), &SwitchButton::clicked, this, &OCS2FSMPanel::onHomePoseTrackingToggled);
        connect(head_combo_box_.get(), QOverload<int>::of(&QComboBox::currentIndexChanged), this, &OCS2FSMPanel::onHeadModeChanged);
        connect(body_combo_box_.get(), QOverload<int>::of(&QComboBox::currentIndexChanged), this, &OCS2FSMPanel::onBodyModeChanged);
        connect(ocs2_to_hold_wbc_btn, &QPushButton::clicked, this, &OCS2FSMPanel::onOCS2ToHold);
        connect(waist_mode_combo_.get(), QOverload<int>::of(&QComboBox::currentIndexChanged),
                this, &OCS2FSMPanel::onWaistModeChanged);
        connect(joint_solve_arms_combo_.get(), QOverload<int>::of(&QComboBox::currentIndexChanged),
                this, &OCS2FSMPanel::onJointSolveArmsChanged);

        // Initialize button visibility (initial state is HOLD)
        updateButtonVisibility();

        // Initially hide WBC container (only shown in OCS2 mode)
        wbc_container_->setVisible(false);

        // Create reset timer
        reset_timer_ = std::make_unique<QTimer>(this);
        reset_timer_->setSingleShot(true);
        reset_timer_->setInterval(100);
        connect(reset_timer_.get(), &QTimer::timeout, this, &OCS2FSMPanel::onSwitchPoseReleased);
    }

    OCS2FSMPanel::~OCS2FSMPanel() = default;

    void OCS2FSMPanel::onInitialize()
    {
        // Use RViz display context to get the node
        node_ = this->getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();

        // Check if ocs2_wbc_controller is available
        if (!node_->has_parameter("wbc_available")) {
            node_->declare_parameter("wbc_available", false);
        }
        wbc_available_ = node_->get_parameter("wbc_available").as_bool();

        if (!wbc_available_)
        {
            RCLCPP_INFO(node_->get_logger(), "ocs2_wbc_controller not found, WBC controls will be hidden");
            // Hide WBC container if not available
            if (wbc_container_)
            {
                wbc_container_->setVisible(false);
            }
        }

        // Create FSM command publisher
        fsm_command_publisher_ = node_->create_publisher<std_msgs::msg::Int32>(
            "/fsm_command", 10);

        // Parameter client for COMPLIANCE soft/medium/hard presets.
        // 节点名跟模式走：分体是 /ocs2_arm_controller，全身是 /ocs2_wbc_controller。
        ocs2_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
            node_, wbc_available_ ? "/ocs2_wbc_controller" : "/ocs2_arm_controller");

        // 全身联合 QP 只在全身控制器下存在；分体没有腰部关节，直接禁用并说明原因。
        if (waist_mode_combo_ && joint_solve_arms_combo_)
        {
            const bool wbc = wbc_available_;
            waist_mode_combo_->setEnabled(wbc);
            joint_solve_arms_combo_->setEnabled(wbc);
            if (waist_qp_container_) waist_qp_container_->setEnabled(wbc);
            if (!wbc)
            {
                waist_mode_combo_->setPlaceholderText("仅全身控制器");
                joint_solve_arms_combo_->setPlaceholderText("仅全身控制器");
                if (waist_qp_hint_label_)
                {
                    waist_qp_hint_label_->setText(
                        "分体 /ocs2_arm_controller 没有腰部关节，"
                        "联合 QP 只在 /ocs2_wbc_controller 下有效。");
                }
            }
            else
            {
                // 参数服务发现要一点时间：先立即试一次，再延时补一次。
                syncWaistQpFromController();
                QTimer::singleShot(800, this, [this]() { syncWaistQpFromController(); });
            }
        }

        // Create subscriber to listen for FSM command changes
        fsm_command_subscriber_ = node_->create_subscription<std_msgs::msg::Int32>(
            "/fsm_command", 10,
            std::bind(&OCS2FSMPanel::onFsmCommandReceived, this, std::placeholders::_1));

        // Only create WBC related ROS2 interfaces if controller is available
        if (wbc_available_)
        {
            // Create WBC mode command publisher
            mode_command_pub_ = node_->create_publisher<std_msgs::msg::String>(
                "mode_command", 10);

            // Create WBC subscribers
            capability_sub_ = node_->create_subscription<arms_ros2_control_msgs::msg::WbcCapability>(
                "/ocs2_wbc_controller/wbc_capabilities",
                rclcpp::QoS(1).transient_local(),
                std::bind(&OCS2FSMPanel::onReceiveCapability, this, std::placeholders::_1));

            state_sub_ = node_->create_subscription<arms_ros2_control_msgs::msg::WbcCurrentState>(
                "/ocs2_wbc_controller/current_state",
                10,
                std::bind(&OCS2FSMPanel::onReceiveCurrentState, this, std::placeholders::_1));
    }

    RCLCPP_INFO(node_->get_logger(), "OCS2 FSM Panel initialized with /fsm_command topic");
    }

    void OCS2FSMPanel::onHomeToHold()
    {
        publishCommand(2);
        setCurrentState("HOLD");
    }

    void OCS2FSMPanel::onHoldToOCS2()
    {
        publishCommand(3);
        setCurrentState("OCS2");
    }

    void OCS2FSMPanel::onOCS2ToHold()
    {
        publishCommand(2);
        setCurrentState("HOLD");
    }

    void OCS2FSMPanel::onHoldToHome()
    {
        publishCommand(1);
        setCurrentState("HOME");
    }

    void OCS2FSMPanel::onHoldToMoveJ()
    {
        publishCommand(4);
        setCurrentState("MOVEJ");
    }

    void OCS2FSMPanel::onMoveJToHold()
    {
        publishCommand(2);
        setCurrentState("HOLD");
    }

    void OCS2FSMPanel::onHoldToCompliance()
    {
        publishCommand(5);
        setCurrentState("COMPLIANCE");
    }

    void OCS2FSMPanel::onComplianceToHold()
    {
        publishCommand(2);
        setCurrentState("HOLD");
    }

    void OCS2FSMPanel::onComplianceSoft()
    {
        applyComplianceStiffnessPreset(ComplianceStiffnessPreset::Soft);
    }

    void OCS2FSMPanel::onComplianceMedium()
    {
        applyComplianceStiffnessPreset(ComplianceStiffnessPreset::Medium);
    }

    void OCS2FSMPanel::onComplianceHard()
    {
        applyComplianceStiffnessPreset(ComplianceStiffnessPreset::Hard);
    }

    void OCS2FSMPanel::onComplianceCustom()
    {
        applyComplianceStiffnessPreset(ComplianceStiffnessPreset::Custom);
    }

    void OCS2FSMPanel::updateCompliancePresetButtonStyles()
    {
        auto style_for = [](bool selected, const QString& color) {
            if (selected)
            {
                return QString(
                    "QPushButton { background-color: %1; color: white; font-weight: bold; "
                    "font-size: %2px; border: 2px solid #212121; }")
                    .arg(color)
                    .arg(scaled(13));
            }
            return QString(
                "QPushButton { background-color: %1; color: white; font-weight: bold; "
                "font-size: %2px; opacity: 0.85; }")
                .arg(color)
                .arg(scaled(13));
        };

        const bool soft = compliance_preset_ == ComplianceStiffnessPreset::Soft;
        const bool medium = compliance_preset_ == ComplianceStiffnessPreset::Medium;
        const bool hard = compliance_preset_ == ComplianceStiffnessPreset::Hard;
        const bool custom = compliance_preset_ == ComplianceStiffnessPreset::Custom;

        if (compliance_soft_btn_)
        {
            compliance_soft_btn_->setChecked(soft);
            compliance_soft_btn_->setStyleSheet(style_for(soft, "#8BC34A"));
        }
        if (compliance_medium_btn_)
        {
            compliance_medium_btn_->setChecked(medium);
            compliance_medium_btn_->setStyleSheet(style_for(medium, "#4CAF50"));
        }
        if (compliance_hard_btn_)
        {
            compliance_hard_btn_->setChecked(hard);
            compliance_hard_btn_->setStyleSheet(style_for(hard, "#2E7D32"));
        }
        if (compliance_custom_btn_)
        {
            compliance_custom_btn_->setChecked(custom);
            compliance_custom_btn_->setStyleSheet(style_for(custom, "#546E7A"));
        }
    }

    void OCS2FSMPanel::applyComplianceStiffnessPreset(ComplianceStiffnessPreset preset)
    {
        compliance_preset_ = preset;
        updateCompliancePresetButtonStyles();

        // 依据关节位置环实测频响（sine sweep）：
        //   等效纯延迟 τ≈34ms（相位随频率线性增长），>3Hz 起增益>1 谐振峰。
        // 位置轴 v=K·Δx 经 J⁺ 积分闭环于真实关节，环路带宽 ωc=K：
        //   K=30(4.8Hz) 落入谐振区 → 目标周围来回振荡（实测复现）。
        //   K=15(2.4Hz) 相位滞后≈-32°，PM≈50°，远离谐振峰 → 各档固定以保证位置精度。
        const std::vector<double> k_pos = {15.0, 15.0, 15.0, 10.0, 10.0, 10.0};
        std::vector<double> d_force;
        std::vector<double> cart_vmax;
        double joint_vmax = 0.8;
        double vel_lpf_alpha = 0.3;
        double ki_leak = 0.5;
        const char* name = "中";

        // 自定义：一个参数都不写 —— 控制器保持 compliance.yaml 里加载的值
        // （以及运行时 `ros2 param set` 在线调过的值）。这也是默认档，避免每次
        // 进 COMPLIANCE 都把手工调好的参数覆盖掉。
        if (preset == ComplianceStiffnessPreset::Custom)
        {
            RCLCPP_INFO(node_->get_logger(),
                        "COMPLIANCE stiffness preset → 自定义：不覆盖参数，"
                        "使用 compliance.yaml / 在线 param 当前值");
            return;
        }

        switch (preset)
        {
            case ComplianceStiffnessPreset::Soft:
                name = "软";
                // 低 D（易让位）环路增益高，只适用于软接触面；刚性接触会振荡
                d_force = {3000.0, 3000.0, 3000.0, 150.0, 150.0, 150.0};
                cart_vmax = {0.10, 0.10, 0.10, 0.45, 0.45, 0.45};
                joint_vmax = 0.5;
                vel_lpf_alpha = 0.12;   // 更强虚拟惯性，补偿低 D 的高环路增益
                ki_leak = 1.5;
                break;
            case ComplianceStiffnessPreset::Hard:
                name = "硬";
                // 高 D（对力最硬）→ 环路增益最低，刚性接触下最稳
                d_force = {15000.0, 15000.0, 15000.0, 750.0, 750.0, 750.0};
                cart_vmax = {0.15, 0.15, 0.15, 0.60, 0.60, 0.60};
                joint_vmax = 0.6;
                vel_lpf_alpha = 0.40;   // D 已足够大，无需过强低通
                ki_leak = 0.5;
                break;
            case ComplianceStiffnessPreset::Medium:
            default:
                name = "中";
                // = compliance.yaml 抗拖拽振荡调优值（D=8000, vel_lpf=0.15, ki_leak=1.0）
                d_force = {8000.0, 8000.0, 8000.0, 400.0, 400.0, 400.0};
                cart_vmax = {0.15, 0.15, 0.15, 0.60, 0.60, 0.60};
                joint_vmax = 0.8;
                vel_lpf_alpha = 0.15;
                ki_leak = 1.0;
                break;
        }

        if (!ocs2_param_client_)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "COMPLIANCE preset '%s' skipped: param client not ready", name);
            return;
        }

        if (!ocs2_param_client_->service_is_ready())
        {
            RCLCPP_WARN(node_->get_logger(),
                        "COMPLIANCE preset '%s': controller params not ready", name);
            return;
        }

        std::vector<rclcpp::Parameter> params = {
            rclcpp::Parameter("compliance_hybrid_pos_stiffness", k_pos),
            rclcpp::Parameter("compliance_hybrid_force_damping", d_force),
            rclcpp::Parameter("compliance_hybrid_cart_vmax", cart_vmax),
            rclcpp::Parameter("compliance_hybrid_joint_vmax", joint_vmax),
            rclcpp::Parameter("compliance_force_vel_lpf_alpha", vel_lpf_alpha),
            rclcpp::Parameter("compliance_hybrid_force_ki_leak", ki_leak),
        };

        auto future = ocs2_param_client_->set_parameters(params);
        RCLCPP_INFO(node_->get_logger(),
                    "COMPLIANCE stiffness preset → %s "
                    "(K_lin=%.0f D_lin=%.0f vmax=%.2f j_vmax=%.2f vel_lpf=%.2f ki_leak=%.2f)",
                    name, k_pos[0], d_force[0], cart_vmax[0], joint_vmax,
                    vel_lpf_alpha, ki_leak);
        (void)future;
    }

    void OCS2FSMPanel::onSwitchPose()
    {
        if (!switch_pose_pressed_)
        {
            publishCommand(100);
            switch_pose_pressed_ = true;
            reset_timer_->start();
        }
    }

    void OCS2FSMPanel::onSwitchPoseReleased()
    {
        publishCommand(0);
        switch_pose_pressed_ = false;
    }

    void OCS2FSMPanel::publishCommand(int32_t command)
    {
        auto msg = std_msgs::msg::Int32();
        msg.data = command;
        fsm_command_publisher_->publish(msg);
        current_command_ = command;
        RCLCPP_INFO(node_->get_logger(), "Published FSM command: %d", command);
    }

    void OCS2FSMPanel::updateStatusDisplay()
    {
        updateButtonVisibility();
    }

    void OCS2FSMPanel::updateButtonVisibility()
    {
        // 全身联合 QP 只在 COMPLIANCE 下有用（腰与手臂一起工作时才调）；
        // 其余分支自己不用管，这里统一先关掉，COMPLIANCE 分支再打开。
        if (waist_qp_container_)
        {
            waist_qp_container_->setVisible(false);
        }

        // Update FSM buttons visibility based on current state
        if (current_state_ == "HOME")
        {
            // Show button group
            button_group_->setVisible(true);

            hold_to_ocs2_btn_->setVisible(false);
            hold_to_movej_btn_->setVisible(false);
            ocs2_to_hold_btn_->setVisible(false);
            movej_to_hold_btn_->setVisible(false);
            hold_to_home_btn_->setVisible(false);
            hold_to_compliance_btn_->setVisible(false);
            compliance_to_hold_btn_->setVisible(false);
            if (compliance_preset_row_)
            {
                compliance_preset_row_->setVisible(false);
            }
            home_to_hold_btn_->setVisible(true);
            home_to_hold_btn_->setEnabled(true);
            switch_pose_btn_->setVisible(true);
            switch_pose_btn_->setEnabled(true);

            // Hide WBC controls in HOME mode (if available)
            if (wbc_container_)
            {
                wbc_container_->setVisible(false);
            }
        }
        else if (current_state_ == "HOLD")
        {
            // Show button group
            button_group_->setVisible(true);

            home_to_hold_btn_->setVisible(false);
            switch_pose_btn_->setVisible(false);
            ocs2_to_hold_btn_->setVisible(false);
            movej_to_hold_btn_->setVisible(false);
            compliance_to_hold_btn_->setVisible(false);
            if (compliance_preset_row_)
            {
                compliance_preset_row_->setVisible(false);
            }
            hold_to_home_btn_->setVisible(true);
            hold_to_home_btn_->setEnabled(true);
            hold_to_ocs2_btn_->setVisible(true);
            hold_to_ocs2_btn_->setEnabled(true);
            hold_to_movej_btn_->setVisible(true);
            hold_to_movej_btn_->setEnabled(true);
            hold_to_compliance_btn_->setVisible(true);
            hold_to_compliance_btn_->setEnabled(true);

            // Hide WBC controls in HOLD mode (if available)
            if (wbc_container_)
            {
                wbc_container_->setVisible(false);
            }
        }
        else if (current_state_ == "OCS2")
        {
            if (wbc_available_)
            {
                // WBC模式：隐藏原按钮组，显示WBC控件
                button_group_->setVisible(false);

                if (wbc_container_)
                {
                    wbc_container_->setVisible(true);
                }
                refreshWbcUi();
            }
            else
            {
                // 非WBC模式：仍显示原按钮组，但只保留 OCS2 -> HOLD 按钮
                button_group_->setVisible(true);

                home_to_hold_btn_->setVisible(false);
                switch_pose_btn_->setVisible(false);
                hold_to_ocs2_btn_->setVisible(false);
                hold_to_movej_btn_->setVisible(false);
                movej_to_hold_btn_->setVisible(false);
                hold_to_home_btn_->setVisible(false);
                hold_to_compliance_btn_->setVisible(false);
                compliance_to_hold_btn_->setVisible(false);
                if (compliance_preset_row_)
                {
                    compliance_preset_row_->setVisible(false);
                }

                ocs2_to_hold_btn_->setVisible(true);
                ocs2_to_hold_btn_->setEnabled(true);

                if (wbc_container_)
                {
                    wbc_container_->setVisible(false);
                }
            }
        }
        else if (current_state_ == "MOVEJ")
        {
            // Show button group
            button_group_->setVisible(true);

            home_to_hold_btn_->setVisible(false);
            switch_pose_btn_->setVisible(false);
            hold_to_ocs2_btn_->setVisible(false);
            hold_to_home_btn_->setVisible(false);
            ocs2_to_hold_btn_->setVisible(false);
            hold_to_movej_btn_->setVisible(false);
            hold_to_compliance_btn_->setVisible(false);
            compliance_to_hold_btn_->setVisible(false);
            if (compliance_preset_row_)
            {
                compliance_preset_row_->setVisible(false);
            }
            movej_to_hold_btn_->setVisible(true);
            movej_to_hold_btn_->setEnabled(true);

            // Hide WBC controls in MOVEJ mode
            if (wbc_container_)
            {
                wbc_container_->setVisible(false);
            }
        }
        else if (current_state_ == "COMPLIANCE")
        {
            // Show button group: COMPLIANCE → HOLD + soft/medium/hard presets
            button_group_->setVisible(true);

            home_to_hold_btn_->setVisible(false);
            switch_pose_btn_->setVisible(false);
            hold_to_ocs2_btn_->setVisible(false);
            hold_to_movej_btn_->setVisible(false);
            ocs2_to_hold_btn_->setVisible(false);
            movej_to_hold_btn_->setVisible(false);
            hold_to_home_btn_->setVisible(false);
            hold_to_compliance_btn_->setVisible(false);

            compliance_to_hold_btn_->setVisible(true);
            compliance_to_hold_btn_->setEnabled(true);
            if (compliance_preset_row_)
            {
                compliance_preset_row_->setVisible(true);
            }
            if (waist_qp_container_ && wbc_available_)
            {
                waist_qp_container_->setVisible(true);
            }
            updateCompliancePresetButtonStyles();

            if (wbc_container_)
            {
                wbc_container_->setVisible(false);
            }
        }
        else
        {
            // Show button group but hide all buttons
            button_group_->setVisible(true);

            home_to_hold_btn_->setVisible(false);
            switch_pose_btn_->setVisible(false);
            hold_to_ocs2_btn_->setVisible(false);
            hold_to_movej_btn_->setVisible(false);
            ocs2_to_hold_btn_->setVisible(false);
            movej_to_hold_btn_->setVisible(false);
            hold_to_home_btn_->setVisible(false);
            hold_to_compliance_btn_->setVisible(false);
            compliance_to_hold_btn_->setVisible(false);
            if (compliance_preset_row_)
            {
                compliance_preset_row_->setVisible(false);
            }

            if (wbc_container_)
            {
                wbc_container_->setVisible(false);
            }
        }

        if (layout())
        {
            layout()->invalidate();
            layout()->activate();
        }
    }

    void OCS2FSMPanel::setCurrentState(const std::string& state)
    {
        const bool entering_compliance =
            (state == "COMPLIANCE" && current_state_ != "COMPLIANCE");
        current_state_ = state;
        current_state_label_->setText(QString::fromStdString(state));
        updateButtonVisibility();
        if (entering_compliance)
        {
            applyComplianceStiffnessPreset(compliance_preset_);
        }
    }

    void OCS2FSMPanel::load(const rviz_common::Config& config)
    {
        Panel::load(config);
    }

    void OCS2FSMPanel::save(rviz_common::Config config) const
    {
        Panel::save(config);
    }

    void OCS2FSMPanel::onFsmCommandReceived(const std_msgs::msg::Int32::SharedPtr msg)
    {
        std::string new_state;
        bool valid_transition = arms_controller_common::FSMStateTransitionValidator::validateTransition(
            current_state_, msg->data, new_state);

        if (valid_transition)
        {
            setCurrentState(new_state);
            current_command_ = msg->data;
        }
    }

    // ==================== WBC Control Methods ====================

    void OCS2FSMPanel::onReceiveCapability(const arms_ros2_control_msgs::msg::WbcCapability::SharedPtr msg)
    {
        if (!msg) return;

        capability_state_.has_mobile_base = msg->has_mobile_base;
        capability_state_.has_body_relative_constraint = msg->has_body_relative_constraint;
        capability_state_.has_waist_lock = msg->has_waist_lock;
        capability_state_.has_head_coupling = msg->has_head_coupling;
        capability_state_.has_custom_joint_lock = msg->has_custom_joint_lock;
        capability_state_.has_bimanual_coupling = msg->has_bimanual_coupling;
        capability_state_.body_tracking_ee_enabled = msg->body_tracking_ee_enabled;
        capability_state_.head_tracking_ee_enabled = msg->head_tracking_ee_enabled;
        capability_state_.head_midpoint_gaze_enabled = msg->head_midpoint_gaze_enabled;
        capability_state_.has_home_joint_reference = msg->has_home_joint_reference;

        QMetaObject::invokeMethod(this, [this]() { refreshWbcUi(); }, Qt::QueuedConnection);
    }

    void OCS2FSMPanel::onReceiveCurrentState(const arms_ros2_control_msgs::msg::WbcCurrentState::SharedPtr msg)
    {
        if (!msg) return;

        current_wbc_state_.base_state = msg->base_state;
        current_wbc_state_.body_state = msg->body_state;
        current_wbc_state_.head_state = msg->head_state;
        current_wbc_state_.bimanual_state = msg->bimanual_state;
        current_wbc_state_.left_arm_state = msg->left_arm_state;
        current_wbc_state_.right_arm_state = msg->right_arm_state;
        current_wbc_state_.home_joint_reference_enabled = msg->home_joint_reference_enabled;

        QMetaObject::invokeMethod(this, [this]() { refreshWbcUi(); }, Qt::QueuedConnection);
    }

    bool OCS2FSMPanel::isBaseLocked() const
    {
        return current_wbc_state_.base_state == 0; // BASE_LOCKED
    }

    bool OCS2FSMPanel::isBimanualCoupled() const
    {
        return current_wbc_state_.bimanual_state == 1; // BIMANUAL_COUPLED
    }

    bool OCS2FSMPanel::isLeftArmEnabled() const
    {
        return current_wbc_state_.left_arm_state == 1; // ARM_ENABLED
    }

    bool OCS2FSMPanel::isRightArmEnabled() const
    {
        return current_wbc_state_.right_arm_state == 1; // ARM_ENABLED
    }

    bool OCS2FSMPanel::isBodyFree() const
    {
        return current_wbc_state_.body_state == 0; // BODY_FREE
    }

    bool OCS2FSMPanel::isBodyVertical() const
    {
        return current_wbc_state_.body_state == 1; // BODY_VERTICAL
    }

    bool OCS2FSMPanel::isBodyTracking() const
    {
        return current_wbc_state_.body_state == 2; // BODY_TRACKING
    }

    bool OCS2FSMPanel::isBodyLocked() const
    {
        return current_wbc_state_.body_state == 3; // BODY_LOCKED
    }

    bool OCS2FSMPanel::isBodyCustomLocked() const
    {
        return current_wbc_state_.body_state == 5; // BODY_CUSTOM_LOCKED
    }

    int OCS2FSMPanel::getCurrentBodyModeIndex() const
    {
        if (isBodyFree()) return BODY_MODE_FREE;
        if (isBodyVertical()) return BODY_MODE_VERTICAL;
        if (isBodyTracking()) return BODY_MODE_TRACKING;
        if (isBodyLocked()) return BODY_MODE_LOCKED;
        if (isBodyCustomLocked()) return BODY_MODE_CUSTOM_LOCKED;
        return BODY_MODE_LOCKED;
    }

    QString OCS2FSMPanel::getBodyModeCommand(int modeIndex) const
    {
        switch (modeIndex)
        {
            case BODY_MODE_FREE:
                return "BODY_FREE";
            case BODY_MODE_VERTICAL:
                return "BODY_RELATIVE";
            case BODY_MODE_TRACKING:
                return "BODY_TRACKING";
            case BODY_MODE_LOCKED:
                return "BODY_LOCK";
            case BODY_MODE_CUSTOM_LOCKED:
                return "BODY_CUSTOM_LOCK";
            default:
                return "";
        }
    }

    void OCS2FSMPanel::updateBodyComboBox()
    {
        if (!body_combo_box_) return;

        body_combo_box_->blockSignals(true);
        body_combo_box_->clear();

        body_combo_box_->addItem("自由", BODY_MODE_FREE);

        if (capability_state_.has_body_relative_constraint)
        {
            body_combo_box_->addItem("竖直", BODY_MODE_VERTICAL);
        }

        if (capability_state_.body_tracking_ee_enabled)
        {
            body_combo_box_->addItem("跟随", BODY_MODE_TRACKING);
        }

        if (capability_state_.has_waist_lock)
        {
            body_combo_box_->addItem("锁定", BODY_MODE_LOCKED);
        }

        if (capability_state_.has_custom_joint_lock)
        {
            body_combo_box_->addItem("自定义", BODY_MODE_CUSTOM_LOCKED);
        }

        int current_mode = getCurrentBodyModeIndex();
        int index = body_combo_box_->findData(current_mode);
        if (index >= 0)
        {
            body_combo_box_->setCurrentIndex(index);
        }

        body_combo_box_->blockSignals(false);
        const bool forward = current_wbc_state_.head_state == arms_ros2_control_msgs::msg::WbcCurrentState::HEAD_FORWARD;
        body_combo_box_->setEnabled(body_combo_box_->count() > 1 && !forward);
        body_combo_box_->setToolTip(forward ? "朝前模式使用头腰联动及腰部约束；退出后恢复此身体模式" : "");
    }

    void OCS2FSMPanel::updateHeadComboBox()
    {
        head_combo_box_->blockSignals(true);
        auto* model = qobject_cast<QStandardItemModel*>(head_combo_box_->model());
        const bool available[] = {true, capability_state_.head_tracking_ee_enabled,
                                  capability_state_.head_midpoint_gaze_enabled,
                                  capability_state_.has_head_coupling};
        for (int i = 0; i < head_combo_box_->count(); ++i)
        {
            model->item(i)->setEnabled(available[i]);
        }
        head_combo_box_->setCurrentIndex(head_combo_box_->findData(current_wbc_state_.head_state));
        head_combo_box_->setToolTip("禁用：保持头部关节；追踪：头部 marker 控制；注视：双手末端中点；朝前：头腰联动及腰部约束");
        head_combo_box_->blockSignals(false);
    }

    void OCS2FSMPanel::onHeadModeChanged(int index)
    {
        if (index < 0) return;
        const int mode = head_combo_box_->itemData(index).toInt();
        if (mode == current_wbc_state_.head_state) return;
        using State = arms_ros2_control_msgs::msg::WbcCurrentState;
        switch (mode)
        {
            case State::HEAD_DISABLED: publishModeCommand("HEAD_DISABLE"); break;
            case State::HEAD_TRACKING:
                if (capability_state_.head_tracking_ee_enabled) publishModeCommand("HEAD_TRACKING");
                break;
            case State::HEAD_GAZE:
                if (capability_state_.head_midpoint_gaze_enabled) publishModeCommand("HEAD_GAZE");
                break;
            case State::HEAD_FORWARD:
                if (capability_state_.has_head_coupling) publishModeCommand("HEAD_FORWARD");
                break;
        }
        // Keep displaying the acknowledged mode until the controller accepts the command.
        updateHeadComboBox();
    }

    void OCS2FSMPanel::updateSwitchVisualState(SwitchButton* sw, bool capability_available, bool logical_on)
    {
        if (!sw) return;

        if (!capability_available)
        {
            sw->setVisualState(SwitchButton::VisualState::InvalidOffGray);
            sw->setClickable(false);
            return;
        }

        sw->setClickable(true);

        if (logical_on)
        {
            sw->setVisualState(SwitchButton::VisualState::EnabledOnGreen);
        }
        else
        {
            sw->setVisualState(SwitchButton::VisualState::DisabledOffRed);
        }
    }

    void OCS2FSMPanel::refreshWbcUi()
    {
        if (!wbc_container_ || !wbc_container_->isVisible() || !wbc_available_) return;

        const bool left_enabled = isLeftArmEnabled();
        const bool right_enabled = isRightArmEnabled();
        const bool bimanual_coupled = isBimanualCoupled();
        const bool any_arm_disabled = (!left_enabled || !right_enabled);

        updateSwitchVisualState(base_switch_.get(),
                                capability_state_.has_mobile_base,
                                !isBaseLocked());

        // 限制1：任意一侧手臂禁用时，不允许开启双臂耦合，并显示灰色OFF
        if (!capability_state_.has_bimanual_coupling || any_arm_disabled)
        {
            bimanual_switch_->setVisualState(SwitchButton::VisualState::InvalidOffGray);
            bimanual_switch_->setClickable(false);
        }
        else
        {
            updateSwitchVisualState(bimanual_switch_.get(), true, bimanual_coupled);
        }

        // 限制2：双臂耦合启用时，不允许调整左右臂禁用，并显示为ON
        if (bimanual_coupled)
        {
            left_arm_switch_->setVisualState(SwitchButton::VisualState::EnabledOnGreen);
            left_arm_switch_->setClickable(false);
            right_arm_switch_->setVisualState(SwitchButton::VisualState::EnabledOnGreen);
            right_arm_switch_->setClickable(false);
        }
        else
        {
            updateSwitchVisualState(left_arm_switch_.get(), true, left_enabled);
            updateSwitchVisualState(right_arm_switch_.get(), true, right_enabled);
        }

        updateSwitchVisualState(home_pose_switch_.get(),
                                capability_state_.has_home_joint_reference,
                                current_wbc_state_.home_joint_reference_enabled);

        updateBodyComboBox();
        updateHeadComboBox();
    }

    void OCS2FSMPanel::publishModeCommand(const std::string& cmd)
    {
        if (!mode_command_pub_) return;

        std_msgs::msg::String msg;
        msg.data = cmd;
        mode_command_pub_->publish(msg);
        RCLCPP_INFO(node_->get_logger(), "Published mode command: %s", cmd.c_str());
    }

    void OCS2FSMPanel::onBaseToggled()
    {
        if (!capability_state_.has_mobile_base) return;
        publishModeCommand(isBaseLocked() ? "BASE_UNLOCK" : "BASE_LOCK");
    }

    void OCS2FSMPanel::onBimanualToggled()
    {
        if (!capability_state_.has_bimanual_coupling) return;
        // 任意一侧手臂禁用时，禁止开启双臂耦合
        if (!isLeftArmEnabled() || !isRightArmEnabled())
        {
            RCLCPP_INFO(node_->get_logger(), "Bimanual coupling blocked: one arm is disabled");
            refreshWbcUi();
            return;
        }
        publishModeCommand(isBimanualCoupled() ? "ARMS_INDEPENDENT" : "ARMS_COUPLED");
    }

    void OCS2FSMPanel::onLeftArmToggled()
    {
        // 双臂耦合启用时，禁止调整左右臂禁用状态
        if (isBimanualCoupled())
        {
            RCLCPP_INFO(node_->get_logger(), "Left arm toggle blocked: bimanual coupling is enabled");
            refreshWbcUi();
            return;
        }
        publishModeCommand(isLeftArmEnabled() ? "LEFT_ARM_DISABLE" : "LEFT_ARM_ENABLE");
    }

    void OCS2FSMPanel::onRightArmToggled()
    {
        // 双臂耦合启用时，禁止调整左右臂禁用状态
        if (isBimanualCoupled())
        {
            RCLCPP_INFO(node_->get_logger(), "Right arm toggle blocked: bimanual coupling is enabled");
            refreshWbcUi();
            return;
        }
        publishModeCommand(isRightArmEnabled() ? "RIGHT_ARM_DISABLE" : "RIGHT_ARM_ENABLE");
    }

    void OCS2FSMPanel::onHomePoseTrackingToggled()
    {
        if (!capability_state_.has_home_joint_reference) return;
        publishModeCommand(current_wbc_state_.home_joint_reference_enabled
                               ? "HOME_JOINT_OFF"
                               : "HOME_JOINT_ON");
    }

    // ───────────────── 全身联合 QP（腰部模式 / 联合 QP 手臂） ─────────────────

    void OCS2FSMPanel::setStringParamAsync(
        const std::string& name, const std::string& value,
        std::function<void(bool, const std::string&)> done)
    {
        if (!ocs2_param_client_ || !ocs2_param_client_->service_is_ready())
        {
            if (done) done(false, "控制器参数服务不可用");
            return;
        }
        (void)ocs2_param_client_->set_parameters(
            {rclcpp::Parameter(name, value)},
            [this, done](std::shared_future<
                std::vector<rcl_interfaces::msg::SetParametersResult>> future) {
                bool ok = true;
                std::string reason;
                try
                {
                    for (const auto& result : future.get())
                    {
                        if (result.successful) continue;
                        ok = false;
                        if (!reason.empty()) reason += "; ";
                        reason += result.reason;
                    }
                }
                catch (const std::exception& exception)
                {
                    ok = false;
                    reason = exception.what();
                }
                QMetaObject::invokeMethod(
                    this, [done, ok, reason]() { if (done) done(ok, reason); },
                    Qt::QueuedConnection);
            });
    }

    void OCS2FSMPanel::readStringParamAsync(
        const std::string& name, std::function<void(const std::string&)> done)
    {
        if (!ocs2_param_client_ || !ocs2_param_client_->service_is_ready()) return;
        (void)ocs2_param_client_->get_parameters(
            {name},
            [this, done](std::shared_future<std::vector<rclcpp::Parameter>> future) {
                std::string value;
                try
                {
                    const auto params = future.get();
                    if (!params.empty() &&
                        params.front().get_type() ==
                            rclcpp::ParameterType::PARAMETER_STRING)
                    {
                        value = params.front().as_string();
                    }
                }
                catch (const std::exception&)
                {
                    return;
                }
                if (value.empty()) return;
                QMetaObject::invokeMethod(
                    this, [done, value]() { if (done) done(value); },
                    Qt::QueuedConnection);
            });
    }

    void OCS2FSMPanel::syncWaistQpFromController()
    {
        readStringParamAsync("compliance_waist_mode",
            [this](const std::string& mode)
            {
                if (!waist_mode_combo_) return;
                // 旧参数名 qp 视作 qp_always
                const QString data = QString::fromStdString(
                    mode == "qp" ? "qp_always" : mode);
                QSignalBlocker blocker(waist_mode_combo_.get());
                const int index = waist_mode_combo_->findData(data);
                if (index >= 0)
                {
                    waist_mode_combo_->setCurrentIndex(index);
                    return;
                }
                // launch/命令行可能设成 follow_target / manual / off：不造假选项，
                // 清空选择显示“其他：xxx”，既不冒充自由/被动也仍然可改。
                waist_mode_combo_->setCurrentIndex(-1);
                waist_mode_combo_->setPlaceholderText(
                    QString("其他：%1").arg(QString::fromStdString(mode)));
            });
        readStringParamAsync("compliance_joint_solve_arms",
            [this](const std::string& mode)
            {
                if (!joint_solve_arms_combo_) return;
                const QString data = QString::fromStdString(mode);
                QSignalBlocker blocker(joint_solve_arms_combo_.get());
                const int index = joint_solve_arms_combo_->findData(data);
                if (index >= 0)
                {
                    joint_solve_arms_combo_->setCurrentIndex(index);
                    return;
                }
                joint_solve_arms_combo_->setCurrentIndex(-1);
                joint_solve_arms_combo_->setPlaceholderText(
                    QString("其他：%1").arg(QString::fromStdString(mode)));
            });
    }

    void OCS2FSMPanel::onWaistModeChanged(int index)
    {
        if (!waist_mode_combo_ || index < 0) return;
        const std::string mode =
            waist_mode_combo_->itemData(index).toString().toStdString();
        if (mode != "qp_always" && mode != "qp_gated") return;   // 下拉里只有这两项
        setStringParamAsync("compliance_waist_mode", mode,
            [this, mode](bool ok, const std::string& reason)
            {
                if (!ok)
                {
                    syncWaistQpFromController();   // 回读真值，别在界面上骗人
                    RCLCPP_WARN(node_->get_logger(),
                                "compliance_waist_mode=%s 写入失败: %s",
                                mode.c_str(), reason.c_str());
                    return;
                }
                RCLCPP_INFO(node_->get_logger(),
                            "OCS2FSMPanel: compliance_waist_mode=%s", mode.c_str());
            });
    }

    void OCS2FSMPanel::onJointSolveArmsChanged(int index)
    {
        if (!joint_solve_arms_combo_ || index < 0) return;
        const std::string mode =
            joint_solve_arms_combo_->itemData(index).toString().toStdString();
        if (mode != "both" && mode != "left" && mode != "right") return;
        setStringParamAsync("compliance_joint_solve_arms", mode,
            [this, mode](bool ok, const std::string& reason)
            {
                if (!ok)
                {
                    syncWaistQpFromController();
                    RCLCPP_WARN(node_->get_logger(),
                                "compliance_joint_solve_arms=%s 写入失败: %s",
                                mode.c_str(), reason.c_str());
                    return;
                }
                RCLCPP_INFO(node_->get_logger(),
                            "OCS2FSMPanel: compliance_joint_solve_arms=%s",
                            mode.c_str());
            });
    }

    void OCS2FSMPanel::onBodyModeChanged(int index)
    {
        if (index < 0) return;

        int mode = body_combo_box_->itemData(index).toInt();
        QString command = getBodyModeCommand(mode);

        if (command.isEmpty()) return;

        int current_mode = getCurrentBodyModeIndex();
        if (mode != current_mode)
        {
            publishModeCommand(command.toStdString());
        }
    }

} // namespace arms_rviz_control_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(arms_rviz_control_plugin::OCS2FSMPanel, rviz_common::Panel)
