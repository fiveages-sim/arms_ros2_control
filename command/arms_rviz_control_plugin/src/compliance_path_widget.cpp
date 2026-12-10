#include "arms_rviz_control_plugin/compliance_path_widget.hpp"
// 必须在上面之后：makePathWidget() 是 ComplianceForcePanel 的成员。
#include "arms_rviz_control_plugin/compliance_force_panel.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <set>
#include <string>
#include <vector>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <QFrame>
#include <QGridLayout>
#include <QScrollArea>
#include <QApplication>
#include <QFontDatabase>
#include <QGroupBox>
#include <QStackedWidget>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeyEvent>
#include <QMessageBox>
#include <QMetaObject>
#include <QPlainTextEdit>
#include <QSignalBlocker>
#include <QTableWidgetItem>
#include <QTextBlock>
#include <QTextCursor>
#include <QVBoxLayout>
#include <QQuaternion>
#include <QVector3D>

namespace arms_rviz_control_plugin
{
namespace
{
constexpr int kColIndex = 0;
constexpr int kColX = 1;
/// 列序：# | X Y Z Qx Qy Qz Qw | 段（直线 / 圆弧 R+扫角）
constexpr int kColSeg = 8;
constexpr int kNumCols = 9;   // #, x, y, z, qx, qy, qz, qw, 段

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

/**
 * @brief 过 a、b、c 三点的圆弧（MoveC）。
 *
 * 与控制器侧 PathPlan::add_arc3 用同一套算法：外接圆心 = 中垂线交点，
 * 扫角恒为正、方向编码在 axis 里，所以 b 一定落在 a → c 的这段弓上（劣弧/优弧
 * 由 via 落在哪侧自动决定）。
 * 三点共线 / 半径过小 → ok=false（调用方按直线画）。
 * 注意：一段圆弧画不出整圆 —— c 与 a 重合时 ac=0 定不出圆，整圆要拆成 ≥2 段。
 */
struct ArcGeom
{
    bool ok{false};
    QVector3D center;
    QVector3D axis;      ///< 单位法向，符号决定转向
    QVector3D a0;        ///< 起点相对圆心的单位向量
    double radius{0.0};
    double sweep{0.0};   ///< 扫角 [rad]，恒为正
};

ArcGeom arcThrough(const QVector3D& a, const QVector3D& b, const QVector3D& c)
{
    ArcGeom g;
    const QVector3D ab = b - a;
    const QVector3D ac = c - a;
    const QVector3D nrm = QVector3D::crossProduct(ab, ac);
    const double nn = static_cast<double>(nrm.lengthSquared());
    if (nn < 1e-18) return g;
    const QVector3D center =
        a + (ac.lengthSquared() * QVector3D::crossProduct(nrm, ab) +
             ab.lengthSquared() * QVector3D::crossProduct(ac, nrm)) /
                static_cast<float>(2.0 * nn);
    const double radius = static_cast<double>((a - center).length());
    if (!(radius > 1e-6)) return g;
    g.ok = true;
    g.center = center;
    g.radius = radius;
    g.a0 = (a - center) / static_cast<float>(radius);
    g.axis = nrm.normalized();
    const auto angle_of = [&](const QVector3D& p) {
        const QVector3D u = (p - center) / static_cast<float>(radius);
        double t = std::atan2(
            static_cast<double>(QVector3D::dotProduct(g.axis, QVector3D::crossProduct(g.a0, u))),
            static_cast<double>(QVector3D::dotProduct(g.a0, u)));
        if (t < 0.0) t += 2.0 * kPi;
        return t;
    };
    const double pb = angle_of(b);
    double pc = angle_of(c);
    if (pc <= pb + 1e-9) pc += 2.0 * kPi;
    g.sweep = pc;
    return g;
}

QVector3D arcPoint(const ArcGeom& g, double fraction)
{
    const double ang = g.sweep * fraction;
    const QVector3D perp = QVector3D::crossProduct(g.axis, g.a0);
    return g.center +
           (g.a0 * static_cast<float>(std::cos(ang)) +
            perp * static_cast<float>(std::sin(ang))) *
               static_cast<float>(g.radius);
}


QString fmt(double v)
{
    // 表格只显示 4 位小数（列宽够窄才不横向滚动），完整 6 位看行提示。
    // 先把显示上会变成 -0.0000 的值归零，免得看起来像负号写错了。
    const double shown = std::abs(v) < 5e-5 ? 0.0 : v;
    return QString::number(shown, 'f', 4);
}

/**
 * @brief 把结果表上的 Delete / Backspace 转发出去。
 *
 * 结果表是只读的（NoEditTriggers），Qt 根本不处理这两个键 —— 用户"选中一行
 * 按 Backspace"就毫无反应。这里用事件过滤器而不是 QShortcut：RViz 主窗口本身
 * 有不少快捷键，QShortcut 容易被抢或跟别的上下文冲突；过滤器只在本控件有焦点
 * 时生效，行为确定。
 */
class DeleteKeyForwarder : public QObject
{
public:
    DeleteKeyForwarder(QObject* parent, std::function<void()> on_delete)
        : QObject(parent), on_delete_(std::move(on_delete))
    {
    }

protected:
    bool eventFilter(QObject* watched, QEvent* event) override
    {
        if (event->type() == QEvent::KeyPress)
        {
            const int key = static_cast<QKeyEvent*>(event)->key();
            if (key == Qt::Key_Delete || key == Qt::Key_Backspace)
            {
                on_delete_();
                return true;
            }
        }
        return QObject::eventFilter(watched, event);
    }

private:
    std::function<void()> on_delete_;
};
}  // namespace

namespace
{
/// geometry_msgs::Point → QVector3D（Qt 侧几何运算统一用 float 的 QVector3D）。
QVector3D to_vec(const geometry_msgs::msg::Point& p)
{
    return QVector3D(static_cast<float>(p.x), static_cast<float>(p.y),
                     static_cast<float>(p.z));
}
}  // namespace

CompliancePathWidget::CompliancePathWidget(QWidget* parent)
    : QWidget(parent)
{
    // 面板常被拖成很窄的一条，而内容又长（输入框 / 结果表 / 画弧 / 下发）。
    // 外面套一层滚动区：窗口再小也不会把按钮裁掉，内容超出时出竖直滚动条。
    auto* outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->setSpacing(0);
    auto* scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    // 面板被拖得比内容还窄时出横向滚动条，否则右侧按钮会够不着
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
    auto* page = new QWidget(scroll);
    scroll->setWidget(page);
    outer->addWidget(scroll);

    auto* main = new QVBoxLayout(page);
    main->setContentsMargins(6, 6, 6, 6);
    main->setSpacing(6);

    // ── 顶部：手臂 / 坐标系 / 总时长 / 圈数 ──
    auto* top = new QHBoxLayout();
    arm_combo_ = new QComboBox(this);
    arm_combo_->addItem("左臂", "left");
    arm_combo_->addItem("右臂", "right");
    frame_edit_ = new QLineEdit("base_link", this);
    frame_edit_->setMinimumWidth(110);
    frame_edit_->setToolTip(
        "角点坐标系。默认跟随 RViz 的 Fixed Frame（分体/全身 / 各机型自动不同）。\n"
        "不用 TF 的情形：这里填的框架与 compliance_teleop_base_frame 相同，控制器直接短路。");
    duration_spin_ = new QDoubleSpinBox(this);
    duration_spin_->setDecimals(2);
    duration_spin_->setRange(0.5, 600.0);
    duration_spin_->setSingleStep(1.0);
    duration_spin_->setValue(10.0);
    duration_spin_->setSuffix(" s");
    duration_spin_->setToolTip(
        "整条折线的总运行时间（含全部圈数，不含从当前位姿到起点的入段）。\n"
        "控制器会据此等比反解速度/加速度：时长拉长 → 加速度按平方下降 → 角点误差更小。");
    loops_spin_ = new QSpinBox(this);
    loops_spin_->setRange(1, 99);
    loops_spin_->setValue(1);
    loops_spin_->setToolTip("往返圈数；duration 是全部圈数的总时间");

    top->addWidget(new QLabel("手臂", this));
    top->addWidget(arm_combo_);
    top->addWidget(new QLabel("坐标系", this));
    top->addWidget(frame_edit_);
    top->addSpacing(8);
    top->addWidget(new QLabel("总时长", this));
    top->addWidget(duration_spin_);
    top->addWidget(new QLabel("圈数", this));
    top->addWidget(loops_spin_);
    top->addStretch();
    main->addLayout(top);

    // ── 脚点输入：一行 = 一个脚点 / 一段圆弧 ──
    auto* input_hint = new QLabel(
        "每行 <b>7 个数 X Y Z Qx Qy Qz Qw</b>（位置 m）= 直线到这个脚点　·　"
        "行首 <b>C</b> = 圆弧（<b>10</b> 个数 via+终点 / <b>13</b> 个数 起点+via+终点）"
        "　·　<b>[[…]]</b> 一个矩阵 = 一条路径",
        this);
    input_hint->setWordWrap(true);
    input_hint->setTextFormat(Qt::RichText);
    setHintRole(input_hint, "hint");
    input_hint->setToolTip(
        "<b>一行 = 一个脚点（或一段圆弧）</b><br><br>"
        "<b>直线</b>（7 个数）：<br>"
        "<code>&nbsp;&nbsp;X Y Z&nbsp;&nbsp;Qx Qy Qz Qw</code><br>"
        "从上一脚点直线走到这里。<br><br>"
        "<b>圆弧</b>（行首 C，10 个数）：<br>"
        "<code>&nbsp;&nbsp;C&nbsp;&nbsp;viaX viaY viaZ&nbsp;&nbsp;X Y Z&nbsp;&nbsp;Qx Qy Qz Qw</code><br>"
        "从<u>上一脚点</u>出发、经过 via、到达 X Y Z 的圆弧。"
        "三点定圆，所以平面/圆心/半径/扫角/转向全自动。"
        "劣弧还是优弧由 via 落在起点→终点的哪一侧决定。<br><br>"
        "<b>圆弧</b>（行首 C，13 个数，自带起点）：<br>"
        "<code>&nbsp;&nbsp;C&nbsp;&nbsp;aX aY aZ&nbsp;&nbsp;viaX viaY viaZ&nbsp;&nbsp;X Y Z&nbsp;&nbsp;Qx Qy Qz Qw</code><br>"
        "多写的 3 个数是圆弧起点，<b>必须正好等于上一脚点</b>（否则报错）。"
        "这是为了能从脚本的 <code>--movec \"起点 : 途径点 : 终点\"</code> 直接抄过来。<br><br>"
        "<b>例子</b>（入段直线 + 45° 弧 + 出段直线，R=100 mm）：<br>"
        "<code>&nbsp;&nbsp;0.6000&nbsp;-0.5000&nbsp;0.9585&nbsp;&nbsp;0.707107 0 0.707107 0<br>"
        "&nbsp;&nbsp;0.6600&nbsp;-0.5000&nbsp;0.9585&nbsp;&nbsp;0.707107 0 0.707107 0&nbsp;&nbsp;&nbsp;← 弧的起点<br>"
        "&nbsp;&nbsp;C&nbsp;0.6982683&nbsp;-0.4923880&nbsp;0.9585&nbsp;&nbsp;"
        "0.7307107&nbsp;-0.4707107&nbsp;0.9585&nbsp;&nbsp;0.707107 0 0.707107 0&nbsp;&nbsp;&nbsp;← via + 弧终点<br>"
        "&nbsp;&nbsp;0.8014214&nbsp;-0.4000000&nbsp;0.9585&nbsp;&nbsp;0.707107 0 0.707107 0</code><br>"
        "C 行只写 via + 终点，弧的起点就是<u>紧挨着的上一行</u>。<br>"
        "上面的「画弧」区可以自动生成 C 行，不用手抄。<br><br>"
        "整圆请拆成两段（例如两个半圆）；一段圆弧表达不了 360°。<br><br>"
        "<b>拼接</b><br>"
        "同一矩阵内按顺序写 = 一条<u>连续</u>轨迹（普通行 = 直线段，C 行 = 圆弧段，"
        "段与段首尾自动相接）。<br>"
        "并列写多个矩阵 = 多条<u>独立</u>路径，只能用「组」下拉切换下发，不会自动串起来。<br><br>"
        "<b>停车行为</b><br>"
        "每个中间脚点都会减速到 0 再转向；圆弧之间相切时勾上「圆弧间不停车」才能连续通过；<br>"
        "接缝切向不连续时控制器会自动退回「每段停到 0」。<br><br>"
        "<b>单位</b>：X/Y/Z 一律按米解析。某分量绝对值 > 20 时整段输入被判为错误并拒绝\n"
        "下发（不会自动乘 0.001）—— 单位只认一种，避免猜错量级把手臂送出去。");
    main->addWidget(input_hint);

    input_ = new QPlainTextEdit(this);
    input_->setPlaceholderText(
        QString::fromUtf8("# 接近\n"
                          "[\n"
                          "  [0.350000, 0.000000, 0.250000, -1.000000, 0, 0, 0],\n"
                          "  [0.350000, 0.150000, 0.250000, -1.000000, 0, 0, 0]\n"
                          "]\n"
                          "# 一线 + 45° 圆弧 + 一线（C 行 = via + 终点，起点是紧挨的上一行）\n"
                          "[[0.6000,-0.5000,0.9585, 0.707107,0,0.707107,0],\n"
                          " [0.6600,-0.5000,0.9585, 0.707107,0,0.707107,0],\n"
                          " [C 0.6983,-0.4924,0.9585,  0.7307,-0.4707,0.9585,"
                          " 0.707107,0,0.707107,0],\n"
                          " [0.8014,-0.4000,0.9585, 0.707107,0,0.707107,0]]"));
    input_->setMinimumHeight(96);
    // 上限：约 6 行就够编辑了，否则会把下面的结果表挤没
    input_->setMaximumHeight(172);
    input_->setTabChangesFocus(true);
    input_->setFont(monoUiFont());
    input_->setProperty("mono", true);
    input_->setToolTip(
        "每行一个脚点（7 个数：x y z qx qy qz qw，位置单位 m），相邻两点走直线；\n"
        "每个中间点都会减速到 0 再转向。四元数会被归一化，长度为 0 的点被剔除。\n"
        "\n"
        "圆弧（MoveC）：行首写 C，有两种写法 ——\n"
        "  10 个数：C  viaX viaY viaZ   x y z qx qy qz qw\n"
        "      圆弧从**上一行**的脚点出发、经过 via、到这一行终点；\n"
        "  13 个数：C  aX aY aZ   viaX viaY viaZ   x y z qx qy qz qw\n"
        "      多写的 3 个数是圆弧起点，必须与上一脚点重合（差 >0.01 mm 报错）。\n"
        "      这种写法可以直接抄脚本的 --movec \"起点 : 途径点 : 终点\"。\n"
        "两种写法都是三点定圆：平面/圆心/半径/扫角/转向全自动，RViz 里按真实\n"
        "曲率画出并标注半径；结果表最后一列会显示算出来的 R 和扫角。\n"
        "整圆请拆成两段（例如两个半圆，中间插一个端点）—— 一段弧表达不了 360°。\n"
        "\n"
        "分组：一个矩阵 [[…], […]] = 一条独立路径；并列写多个矩阵就是多条路径，\n"
        "用下面的「组」下拉切换查看/下发。紧邻矩阵上方的注释会当作该组名字。\n"
        "只适合少量真实脚点 —— 不要把一段直线/圆弧离散成很多点发过来。");
    main->addWidget(input_, 1);

    // ── 解析结果（只读）：坐标 + 四元数 ──
    table_ = new QTableWidget(0, kNumCols, this);
    table_->setHorizontalHeaderLabels(
        {"#", "X [m]", "Y [m]", "Z [m]", "Qx", "Qy", "Qz", "Qw", "段"});
    // 按内容定宽：挤压时会变成 "0.…"，读数就没意义了
    table_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    table_->horizontalHeader()->setStretchLastSection(false);
    table_->verticalHeader()->setVisible(false);
    table_->setSelectionBehavior(QAbstractItemView::SelectRows);
    // 支持多选：选中几行（Shift/Ctrl）后点「删除选中」一次删掉
    table_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    table_->setEditTriggers(QAbstractItemView::NoEditTriggers);   // 只读，改文本区
    table_->setMinimumHeight(150);
    table_->setFont(monoUiFont());
    table_->setProperty("mono", true);   // 面板缩放时跟着重刷
    table_->horizontalHeader()->setFont(monoUiFont());
    table_->horizontalHeader()->setProperty("mono", true);
    table_->setToolTip(
        "上面输入框的解析结果（只读）：就是格式化后的 7 个数，与下发内容一一对应。\n"
        "姿态在 RViz 里看（每个点上会画出工具坐标系三轴）；悬停某行可看该点的 RPY。\n"
        "要改数值请改输入框。");
    main->addWidget(table_, 3);

    // ── 行操作（一律作用在输入框的行上）──
    auto* row_btns = new QHBoxLayout();
    group_combo_ = new QComboBox(this);
    group_combo_->setSizeAdjustPolicy(QComboBox::AdjustToContents);
    group_combo_->setToolTip(
        "输入里解析出的路径组：一个矩阵 [[…], […]] 就是一组，并列的多个矩阵就是多组。\n"
        "切换只影响结果表 / Marker / 下发用的是哪一组，不改文本。");
    add_btn_ = new QPushButton("添加点", this);
    add_btn_->setToolTip("在末尾追加一行（复制最后一行，便于连续编辑）");
    remove_btn_ = new QPushButton("删除选中", this);
    remove_btn_->setToolTip(
        "删除选中的位姿：\n"
        "• 在下方结果表里选中若干行 → 精确删掉这几点对应的 7 个数（不动矩阵排版，也不影响同一行里的别的点）\n"
        "• 在输入框里选中几行文字 → 删掉这些整行（含注释、括号）\n"
        "• 什么都没选 → 删光标所在的那一行");
    up_btn_ = new QPushButton("↑", this);
    up_btn_->setToolTip("光标所在行上移一行");
    down_btn_ = new QPushButton("↓", this);
    down_btn_->setToolTip("光标所在行下移一行");
    capture_btn_ = new QPushButton("取位姿", this);
    capture_btn_->setToolTip(
        "把控制器上报的当前 TCP 位姿写成 X Y Z Qx Qy Qz Qw，替掉光标行（空文本时追加）。\n"
        "仅在 COMPLIANCE 状态下能拿到 /left_current_pose。");
    clear_btn_ = new QPushButton("清空", this);
    row_btns->addWidget(new QLabel("组", this));
    row_btns->addWidget(group_combo_);
    row_btns->addWidget(add_btn_);
    row_btns->addWidget(remove_btn_);
    row_btns->addWidget(up_btn_);
    row_btns->addWidget(down_btn_);
    row_btns->addWidget(capture_btn_);
    row_btns->addWidget(clear_btn_);
    row_btns->addStretch();
    main->addLayout(row_btns);

    // ── 轨迹点：先选类型（直线 / 圆弧），再逐点填 ──
    // 直线：起点 + 终点，两个都写进路径，各带一个「取当前点」按钮。
    // 圆弧：起点 + 途径点 + 终点（三点定圆，与控制器 PathPlan::add_arc3 同一套算法）：
    //   起点、终点 → 会写进路径，是两个真实脚点
    //   途径点     → **只用来定圆**，不写进路径、不是脚点
    auto* pt_box = new QGroupBox("轨迹点（直线 / 圆弧）", this);
    pt_box->setToolTip(
        "先选类型，再逐点填。每一行的「取当前点」把机械臂现在的 TCP **位姿**抄下来：\n"
        "  X/Y/Z 抄进这一行，「姿态」四个框（四元数）也一起抄。\n"
        "  所以「取当前点 → 改终点坐标 → 插入」就是一条保持当前姿态的直线。\n\n"
        "直线：起点 → 终点，两个都会写进路径。\n\n"
        "圆弧（MoveC 三点）：起点 → 途径点 → 终点。\n"
        "  起点/终点写进路径；途径点只用来定圆，不是脚点。\n"
        "  平面、圆心、半径、扫角、转向全部由三点唯一确定。\n"
        "  劣弧还是优弧，取决于途径点落在起点→终点的哪一侧。\n"
        "  三点共线定不出圆（会被拒绝）；想画整圆请给两段圆弧。");
    auto* pt_outer = new QVBoxLayout(pt_box);
    pt_outer->setContentsMargins(8, 8, 8, 6);
    pt_outer->setSpacing(6);

    const auto make_point_spin = [this]()
    {
        auto* spin = new QDoubleSpinBox(this);
        spin->setDecimals(3);
        spin->setRange(-10.0, 10.0);
        spin->setSingleStep(0.01);
        spin->setSuffix(" m");
        spin->setMinimumWidth(78);
        return spin;
    };
    const auto make_quat_spin = [this]()
    {
        auto* spin = new QDoubleSpinBox(this);
        spin->setDecimals(6);
        spin->setRange(-1.0, 1.0);
        spin->setSingleStep(0.01);
        spin->setMinimumWidth(86);
        return spin;
    };
    // 一行四列：标签 | X | Y | Z，第 5 列是「取当前点」按钮
    const auto style_point_grid = [](QGridLayout* g)
    {
        g->setContentsMargins(0, 0, 0, 0);
        g->setHorizontalSpacing(6);
        g->setVerticalSpacing(5);
        g->setColumnStretch(1, 0);
        g->setColumnStretch(2, 0);
        g->setColumnStretch(3, 0);
        g->setColumnStretch(5, 1);
    };
    const auto add_pick_row = [&](QGridLayout* grid, int row, const QString& tag,
                                  const QString& tip, QDoubleSpinBox** x,
                                  QDoubleSpinBox** y, QDoubleSpinBox** z)
    {
        *x = make_point_spin();
        *y = make_point_spin();
        *z = make_point_spin();
        auto* label = new QLabel(tag, this);
        label->setToolTip(tip);
        label->setMinimumWidth(34);
        grid->addWidget(label, row, 0);
        grid->addWidget(*x, row, 1);
        grid->addWidget(*y, row, 2);
        grid->addWidget(*z, row, 3);
        auto* btn = new QPushButton("取当前点", this);
        btn->setToolTip(tip +
                        "\n\n点它 = 把机械臂**当前 TCP** 的 X/Y/Z 抄到这一行，"
                        "\n「姿态」四个框（四元数）也一起抄。");
        QDoubleSpinBox* px = *x;
        QDoubleSpinBox* py = *y;
        QDoubleSpinBox* pz = *z;
        connect(btn, &QPushButton::clicked, this,
                [this, px, py, pz, tag]() { fillFromCurrentPose(px, py, pz, tag); });
        grid->addWidget(btn, row, 4);
    };

    // 类型选择：直线 / 圆弧
    auto* type_row = new QHBoxLayout();
    type_row->setContentsMargins(0, 0, 0, 0);
    type_row->setSpacing(6);
    auto* type_label = new QLabel("类型", this);
    type_label->setMinimumWidth(34);
    type_label->setToolTip("直线 = 起点→终点；圆弧 = 起点→途径点→终点（MoveC 三点定圆）。");
    type_combo_ = new QComboBox(this);
    type_combo_->addItem("直线（起点 → 终点）");
    type_combo_->addItem("圆弧 MoveC（起点 → 途径 → 终点）");
    type_combo_->setToolTip(type_label->toolTip());
    type_row->addWidget(type_label);
    type_row->addWidget(type_combo_, 1);
    pt_outer->addLayout(type_row);

    // 两页共用同一套排版，切类型只换页
    type_stack_ = new QStackedWidget(this);

    // ── 第 0 页：直线（起点 + 终点）──
    auto* line_page = new QWidget(this);
    auto* line_grid = new QGridLayout(line_page);
    style_point_grid(line_grid);
    add_pick_row(line_grid, 0, "起点", "直线的起点 —— 会写进路径。",
                 &line_sx_, &line_sy_, &line_sz_);
    add_pick_row(line_grid, 1, "终点", "直线的终点 —— 会写进路径。",
                 &line_ex_, &line_ey_, &line_ez_);
    type_stack_->addWidget(line_page);

    // ── 第 1 页：圆弧（起点 + 途径点 + 终点）──
    auto* arc_page = new QWidget(this);
    auto* arc_grid = new QGridLayout(arc_page);
    style_point_grid(arc_grid);

    add_pick_row(arc_grid, 0, "起点",
                 "圆弧的起点 —— 会作为一个脚点写进路径（上一点直线走到这里）。",
                 &arc_ax_, &arc_ay_, &arc_az_);
    // 第 4 列的「取当前点」已经包了「从实测 TCP 起弧」，这里只补一条
    // 「接在已有路径后面」——原来那个下拉菜单的第一项就是重复的。
    arc_start_btn_ = new QPushButton("接上一点", this);
    arc_start_btn_->setToolTip(
        "起点 = 输入框最后一个脚点（位置 + 姿态）：\n"
        "圆弧直接接在已有路径后面，中间不会多出一段入口直线。\n"
        "想从机械臂现在的位置起弧，用左边的「取当前点」。");
    arc_grid->addWidget(arc_start_btn_, 0, 5);
    connect(arc_start_btn_, &QPushButton::clicked, this,
            &CompliancePathWidget::onArcStartFromLastPoint);

    add_pick_row(arc_grid, 1, "途径",
                 "圆弧上的中间点 —— **只用来定圆**，不写进路径、不是脚点。\n"
                 "劣弧/优弧由它落在起点→终点的哪一侧决定。",
                 &arc_vx_, &arc_vy_, &arc_vz_);
    auto* via_sel_btn = new QPushButton("←选中", this);
    via_sel_btn->setToolTip(
        "途径点 = 下方结果表里选中的那一行。\n"
        "想让圆弧穿过路径里已有的某个脚点（把折线改成弧）就用这个。");
    arc_grid->addWidget(via_sel_btn, 1, 5);
    connect(via_sel_btn, &QPushButton::clicked, this, [this]()
            {
                geometry_msgs::msg::Pose pose;
                if (!selectedPose(&pose)) return;
                arc_vx_->setValue(pose.position.x);
                arc_vy_->setValue(pose.position.y);
                arc_vz_->setValue(pose.position.z);
                setStatus("途径点 ← 选中行", "#2196F3");
            });

    add_pick_row(arc_grid, 2, "终点",
                 "圆弧的终点 —— 也会作为一个脚点写进路径。",
                 &arc_ex_, &arc_ey_, &arc_ez_);
    type_stack_->addWidget(arc_page);
    pt_outer->addWidget(type_stack_);

    // 生成的脚点姿态（不参与定圆，只决定写进路径的两个脚点朝哪）
    // 直接给四元数而不是 RPY：与旋转一一对应、没有万向锁、抄写不丢精度。
    arc_qx_ = make_quat_spin();
    arc_qy_ = make_quat_spin();
    arc_qz_ = make_quat_spin();
    arc_qw_ = make_quat_spin();
    arc_qw_->setValue(1.0);   // 默认单位旋转（四个 0 不是合法四元数）
    const QString quat_tip =
        "写进脚点的姿态，ROS 顺序 qx qy qz qw。不参与定圆 —— 几何完全由上面三个点决定。\n"
        "q 与 −q 是同一个旋转：读入时统一取 w≥0 的分支，同一姿态永远显示同一组数。\n"
        "正常不用手改：「取当前点」和「接上一点」会把实测 TCP / 末脚点的姿态"
        "一并抄进来。";
    for (QDoubleSpinBox* spin : {arc_qx_, arc_qy_, arc_qz_, arc_qw_})
        spin->setToolTip(quat_tip);

    auto* pose_label = new QLabel("姿态", this);
    pose_label->setToolTip("生成的脚点姿态（四元数 x y z w，不参与定圆）");
    pose_label->setMinimumWidth(34);
    // 四个数放不进 X/Y/Z 那三列，整行铺开（列 0-5 全在 span 里）
    auto* quat_row = new QHBoxLayout();
    quat_row->setContentsMargins(0, 0, 0, 0);
    quat_row->setSpacing(4);
    quat_row->addWidget(pose_label);
    const char* quat_tags[4] = {"x", "y", "z", "w"};
    QDoubleSpinBox* quat_spins[4] = {arc_qx_, arc_qy_, arc_qz_, arc_qw_};
    for (int i = 0; i < 4; ++i)
    {
        auto* tag = new QLabel(QString::fromUtf8(quat_tags[i]), this);
        tag->setStyleSheet("color:#8a8a8a;");
        tag->setToolTip(quat_tip);
        quat_row->addWidget(tag);
        quat_row->addWidget(quat_spins[i]);
    }
    quat_row->addStretch();
    pt_outer->addLayout(quat_row);

    // 插入 + 相切不停车
    insert_btn_ = new QPushButton("插入直线", this);
    insert_btn_->setToolTip(
        "直线：按 起点 / 终点 生成两行脚点，追加到当前路径末尾。\n"
        "圆弧：按 起点 / 途径点 / 终点 生成「起点行 + C via 终点行」，"
        "追加到当前路径末尾；\n"
        "同时回报算出来的圆心、半径、扫角，便于核对。");
    arc_smooth_check_ = new QCheckBox("圆弧间不停车", this);
    arc_smooth_check_->setChecked(false);
    arc_smooth_check_->setToolTip(
        "勾上后下发时 blend_radius 传一个非 0 值（数值见右边的「圆角」框），\n"
        "控制器改走「整条一条梯形曲线」：\n"
        "相切的圆弧接缝不再停在原地，两段半圆拼的整圆可以一口气走完。\n"
        "接缝切向不连续时控制器会自动退回「每段停到 0」。\n"
        "不勾 = blend_radius 发 0（每段独立加减速，角点停到 0）。");
    // blend_radius：勾选框决定「0 / 非 0」，这里给出非 0 时的具体数值。
    blend_spin_ = new QDoubleSpinBox(this);
    blend_spin_->setDecimals(2);
    blend_spin_->setRange(0.05, 50.0);
    blend_spin_->setSingleStep(0.1);
    blend_spin_->setValue(1.0);
    blend_spin_->setSuffix(" mm");
    blend_spin_->setMinimumWidth(88);
    blend_spin_->setEnabled(false);
    blend_spin_->setToolTip(
        "blend_radius 的具体数值（只在勾选「圆弧间不停车」时下发，不勾则发 0）。\n"
        "\n"
        "• 路径里有圆弧（MoveC）时：控制器只看 0 / 非 0 ——\n"
        "  CompliancePath.cpp:306 的圆角分支带 !explicit_arc 条件，整段跳过，\n"
        "  所以数值不参与几何，填多少都一样。\n"
        "• 纯折线圆角过渡时它才是真半径：切点长 = R·tan(θ/2)。\n"
        "  控制器会按「两个角点切线长之和 ≤ 0.9·边长」全局等比缩小\n"
        "  （kEdgeUse = 0.9），所以 R 设太大不会失控，只会被压回去、\n"
        "  白白吃掉直线段。经验上 R ≤ 0.45·最短边长（两个 90° 角相邻）。\n"
        "  注意 lat_accel 现在固定发 0（不限速），要走成真圆角得同时给 lat_accel。");
    connect(arc_smooth_check_, &QCheckBox::toggled, this,
            [this](bool) { updateBlendSpinEnabled(); });
    auto* arc_action_row = new QHBoxLayout();
    arc_action_row->setContentsMargins(0, 0, 0, 0);
    arc_action_row->setSpacing(6);
    arc_action_row->addWidget(insert_btn_);
    arc_action_row->addWidget(arc_smooth_check_);
    arc_action_row->addWidget(blend_spin_);
    arc_action_row->addStretch();
    pt_outer->addLayout(arc_action_row);
    main->addWidget(pt_box);

    // 切类型 → 换页 / 换按钮文案 / 圆弧专属项只在圆弧页可用
    // currentIndexChanged 在 Qt5 里重载了 (int) 和 (const QString&)，要显式选一个。
    connect(type_combo_,
            static_cast<void (QComboBox::*)(int)>(&QComboBox::currentIndexChanged),
            this, [this](int) { onPointTypeChanged(); });
    onPointTypeChanged();

    // ── 摘要 + 下发 ──
    summary_label_ = new QLabel("—", this);
    summary_label_->setWordWrap(true);
    // 数值部分要能看清，只有末尾的告警用红色 —— 整个标签变红会把数字也染红
    summary_label_->setTextFormat(Qt::RichText);
    setHintRole(summary_label_, "hint");
    main->addWidget(summary_label_);

    auto* send_row = new QHBoxLayout();
    apply_settings_btn_ = new QPushButton("应用设置", this);
    apply_settings_btn_->setToolTip(
        "把顶部那一排（坐标系 / 总时长 / 圈数）写成控制器侧默认值，\n"
        "走 /compliance_path_settings 服务（与 /left_compliance_path 同生命周期，\n"
        "只在 COMPLIANCE 状态存在）。\n\n"
        "作用：之后用脚本或其它节点下发路径时，对应字段留 0 / 空就会套用这里的值。\n"
        "本面板的「下发」已经把这些值直接写进消息里，所以对面板自己不是必需的。");
    send_btn_ = new QPushButton("下发", this);
    send_btn_->setToolTip(
        "把当前脚点 + 总时长作为一条 compliance_path 下发。\n"
        "控制器会先从当前 TCP 走直线入段到第一个脚点，再按速度曲线走完全程。\n\n"
        "优先走 /compliance_send_path **Action**：\n"
        "  goal 受理 / feedback 进度回放百分比 / result 结束原因（走完·中止·取消）；\n"
        "  执行中可以按「停止」取消。action 不可用时（不在 COMPLIANCE）退回话题发布。");
    stop_btn_ = new QPushButton("停止", this);
    stop_btn_->setToolTip(
        "取消正在执行的轨迹 Action，并把当前实测位姿作为单点目标下发 ——\n"
        "控制器立刻取消回放并就地保持该位姿。");
    applyButtonVariant(send_btn_, "primary");
    applyButtonVariant(stop_btn_, "critical");
    send_row->addWidget(apply_settings_btn_);
    send_row->addWidget(send_btn_);
    send_row->addWidget(stop_btn_);
    send_row->addStretch();

    // 下发 / 停止 / 状态固定在底部，不跟着内容滚动 —— 面板再小也点得到
    auto* footer = new QWidget(this);
    auto* footer_layout = new QVBoxLayout(footer);
    footer_layout->setContentsMargins(6, 4, 6, 6);
    footer_layout->setSpacing(4);
    auto* footer_sep = new QFrame(this);
    footer_sep->setFrameShape(QFrame::HLine);
    footer_sep->setFrameShadow(QFrame::Sunken);
    footer_layout->addWidget(footer_sep);
    footer_layout->addLayout(send_row);

    status_label_ = new QLabel("未初始化", this);
    status_label_->setWordWrap(true);
    setHintRole(status_label_, "hint");
    footer_layout->addWidget(status_label_);
    outer->addWidget(footer);

    connect(add_btn_, &QPushButton::clicked, this, &CompliancePathWidget::onAddLine);
    connect(remove_btn_, &QPushButton::clicked, this, &CompliancePathWidget::onRemoveLine);
    connect(up_btn_, &QPushButton::clicked, this, &CompliancePathWidget::onMoveUp);
    connect(down_btn_, &QPushButton::clicked, this, &CompliancePathWidget::onMoveDown);
    connect(capture_btn_, &QPushButton::clicked, this, &CompliancePathWidget::onCapturePose);
    connect(clear_btn_, &QPushButton::clicked, this, &CompliancePathWidget::onClearLines);
    connect(insert_btn_, &QPushButton::clicked, this,
            &CompliancePathWidget::onInsertPoint);
    // 结果表只读，Qt 不处理 Delete/Backspace；用户直觉是"选中 → 按键删除"，
    // 所以把这两个键转发到和「删除选中」同一条路径上。
    {
        auto* forwarder = new DeleteKeyForwarder(this, [this]() { onRemoveLine(); });
        table_->installEventFilter(forwarder);
        table_->viewport()->installEventFilter(forwarder);
    }
    connect(send_btn_, &QPushButton::clicked, this, &CompliancePathWidget::onSend);
    connect(apply_settings_btn_, &QPushButton::clicked, this,
            &CompliancePathWidget::onApplySettings);
    connect(stop_btn_, &QPushButton::clicked, this, &CompliancePathWidget::onStop);
    // 切换路径组：只换结果表 / Marker / 下发用的那一份，不动文本
    connect(group_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            [this](int index)
            {
                const int group = group_combo_->itemData(index).toInt();
                if (group < 0 || group == active_group_)
                {
                    return;
                }
                active_group_ = group;
                loadActiveGroup();
                const auto& g = groups_[static_cast<size_t>(active_group_)];
                setStatus(QString("已切到「%1」：%2 个脚点。").arg(g.label).arg(g.poses.size()),
                          "#2196F3");
            });
    // 手臂 / 坐标系变了，Marker 的配色命名与 frame_id 都要跟着变
    connect(arm_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            [this](int) { publishMarkers(); });
    connect(frame_edit_, &QLineEdit::textChanged, this,
            [this](const QString& text)
            {
                // 内容与上次自动填的值不一致 → 用户自己改的，之后不再被 Fixed Frame 覆盖
                if (!applying_auto_frame_ && text.trimmed() != auto_frame_)
                {
                    frame_user_locked_ = true;
                }
                publishMarkers();
            });

    // 输入文本变化 → 150 ms 防抖后再解析，避免每个按键都重建表格
    parse_timer_ = new QTimer(this);
    parse_timer_->setSingleShot(true);
    parse_timer_->setInterval(150);
    connect(parse_timer_, &QTimer::timeout, this, &CompliancePathWidget::parseInput);
    connect(input_, &QPlainTextEdit::textChanged, this,
            [this]() { parse_timer_->start(); });

    capture_btn_->setEnabled(false);
    stop_btn_->setEnabled(false);
    parseInput();
}

void CompliancePathWidget::initialize(const rclcpp::Node::SharedPtr& node,
                                      const QString& default_frame)
{
    node_ = node;
    if (!node_) return;

    // 先定坐标系：后面 publishMarkers() 直接用它作 frame_id
    setDefaultFrame(default_frame);

    using PathMsg = arms_ros2_control_msgs::msg::CompliancePath;
    path_pub_left_ = node_->create_publisher<PathMsg>("/left_compliance_path", 10);
    path_pub_right_ = node_->create_publisher<PathMsg>("/right_compliance_path", 10);
    // 单点目标用 `/left_target`（geometry_msgs/Pose）抢占路径 —— 与
    // StateCompliance 的 updateTargetFromPose + cancelPath("单点目标抢占") 对应。
    single_pub_left_ = node_->create_publisher<geometry_msgs::msg::Pose>("/left_target", 10);
    single_pub_right_ = node_->create_publisher<geometry_msgs::msg::Pose>("/right_target", 10);
    marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/compliance_path_markers", 10);
    // 轨迹 Action：控制器只在 COMPLIANCE 状态下提供（与 /<arm>_compliance_path 同生命周期），
    // 所以这里只建 client，能不能用得靠 action_server_is_ready() 当场判。
    path_action_client_ = rclcpp_action::create_client<PathAction>(node_, "/compliance_send_path");
    path_settings_client_ =
        node_->create_client<arms_ros2_control_msgs::srv::SetCompliancePathSettings>(
            "/compliance_path_settings");

    pose_sub_left_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/left_current_pose", rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
            // 只在 ROS 线程存值：这条话题是控制周期级频率（~500 Hz），
            // 每帧 invokeMethod 到 Qt 线程会把事件队列打满。
            std::lock_guard<std::mutex> lock(pose_mutex_);
            pose_left_ = *msg;
            have_pose_left_ = true;
        });
    pose_sub_right_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/right_current_pose", rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            pose_right_ = *msg;
            have_pose_right_ = true;
        });

    // Qt 线程侧 5 Hz 轮询
    pose_timer_ = new QTimer(this);
    pose_timer_->setInterval(200);
    connect(pose_timer_, &QTimer::timeout, this, &CompliancePathWidget::refreshPoseState);
    pose_timer_->start();
    refreshPoseState();

    // 心跳：只在编辑时发的话，后加的 Marker 显示会一直是空的；2 s 重发一次很便宜。
    auto* marker_timer = new QTimer(this);
    marker_timer->setInterval(2000);
    connect(marker_timer, &QTimer::timeout, this, &CompliancePathWidget::publishMarkers);
    marker_timer->start();
    publishMarkers();

    setStatus(
        "就绪。下发前请确认：① 控制器在 COMPLIANCE；② compliance_task_selection 全为 0。",
        "#43A047");
}

void CompliancePathWidget::refreshPoseState()
{
    bool have = false;
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        have = sideName() == "left" ? have_pose_left_ : have_pose_right_;
    }

    capture_btn_->setEnabled(have);
    stop_btn_->setEnabled(have);

    // 第一次拿到当前位姿时自动填第一行，省得手抄六个数
    if (have) seedFromCurrentPose();
}

geometry_msgs::msg::Pose CompliancePathWidget::currentPoseOrIdentity()
{
    geometry_msgs::msg::Pose pose;
    pose.orientation.w = 1.0;
    std::lock_guard<std::mutex> lock(pose_mutex_);
    const bool is_left = sideName() == "left";
    const bool have = is_left ? have_pose_left_ : have_pose_right_;
    if (have) pose = is_left ? pose_left_.pose : pose_right_.pose;
    return pose;
}

void CompliancePathWidget::seedFromCurrentPose()
{
    if (seeded_pose_row_) return;
    if (!input_->toPlainText().trimmed().isEmpty()) return;
    seeded_pose_row_ = true;
    setInputLines({poseToLine(currentPoseOrIdentity())});
}

QString CompliancePathWidget::poseToLine(const geometry_msgs::msg::Pose& pose) const
{
    // 直接写四元数，不经过 RPY：欧拉角往返会引入转换误差，且存在万向锁多解。
    // 6 位小数足够（位置 µm 级、四元数 1e-6 级），抄出去再粘回来不丢精度。
    return QString("%1  %2  %3   %4  %5  %6  %7")
        .arg(pose.position.x, 0, 'f', 6)
        .arg(pose.position.y, 0, 'f', 6)
        .arg(pose.position.z, 0, 'f', 6)
        .arg(pose.orientation.x, 0, 'f', 6)
        .arg(pose.orientation.y, 0, 'f', 6)
        .arg(pose.orientation.z, 0, 'f', 6)
        .arg(pose.orientation.w, 0, 'f', 6);
}

void CompliancePathWidget::onControllerPathState(const QString& arm, uint32_t sequence,
                                               const QString& state,
                                               const QString& message)
{
    if (sequence == controller_sequence_) return;   // 最便宜的检查放最前
    if (arm != QString::fromStdString(sideName())) return;
    controller_sequence_ = sequence;

    // 控制器侧的权威结果：颜色跟着状态走
    const char* color = "#2196F3";   // queued
    QString prefix = QString::fromUtf8("控制器：");
    if (state == "playing")
    {
        color = "#FB8C00";
    }
    else if (state == "done")
    {
        color = "#43A047";
    }
    else if (state == "cancelled" || state == "rejected")
    {
        color = "#E53935";
        prefix = state == "rejected" ? QString::fromUtf8("控制器拒绝：")
                                     : QString::fromUtf8("控制器取消：");
    }
    setStatus(prefix + message, color);
}

void CompliancePathWidget::setDefaultFrame(const QString& frame)
{
    if (frame.isEmpty() || frame_user_locked_) return;
    const QString trimmed = frame.trimmed();
    if (frame_edit_->text().trimmed() == trimmed) return;
    applying_auto_frame_ = true;
    frame_edit_->setText(trimmed);
    applying_auto_frame_ = false;
    auto_frame_ = trimmed;
}

std::string CompliancePathWidget::sideName() const
{
    return arm_combo_->currentData().toString().toStdString();
}

void CompliancePathWidget::setStatus(const QString& text, const char* color)
{
    status_label_->setText(text);
    // 字号由 hint 角色提供（面板样式表的 @SMALL@），这里只改颜色
    status_label_->setStyleSheet(QString("QLabel { color: %1; }").arg(color));
}

void CompliancePathWidget::publishMarkers()
{
    if (!marker_pub_ || !node_) return;

    const QString frame_text = frame_edit_->text().trimmed();
    const std::string frame = frame_text.isEmpty() ? "base_link" : frame_text.toStdString();
    const auto stamp = node_->now();

    visualization_msgs::msg::MarkerArray array;

    // 先清掉上一版：删行之后旧球不会自己消失
    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = frame;
    clear.header.stamp = stamp;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);

    const std::string ns = "compliance_path_" + sideName();
    const auto make_marker = [&](int id, int type)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = frame;
        marker.header.stamp = stamp;
        marker.ns = ns;
        marker.id = id;
        marker.type = static_cast<int32_t>(type);
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        return marker;
    };

    // ── 其它组：灰色细线 + 组名，方便对照，但别抢当前组的视线 ──
    for (int g = 0; g < static_cast<int>(groups_.size()); ++g)
    {
        if (g == active_group_) continue;
        const auto& other = groups_[static_cast<size_t>(g)];
        if (other.poses.size() < 2) continue;

        auto line = make_marker(900 + g, visualization_msgs::msg::Marker::LINE_STRIP);
        line.scale.x = 0.002;
        line.color.r = 0.55f;
        line.color.g = 0.55f;
        line.color.b = 0.55f;
        line.color.a = 0.45f;
        for (const auto& pose : other.poses) line.points.push_back(pose.position);
        array.markers.push_back(std::move(line));

        auto label = make_marker(950 + g, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
        label.pose.position = other.poses.front().position;
        label.pose.position.z += 0.075;
        label.scale.z = 0.025;
        label.color.r = 0.55f;
        label.color.g = 0.55f;
        label.color.b = 0.55f;
        label.color.a = 0.85f;
        label.text = other.label.toStdString();
        array.markers.push_back(std::move(label));
    }

    // 与下发用的是同一套解析结果，写错的行不画
    const std::vector<geometry_msgs::msg::Pose>& poses = parsed_;
    if (poses.empty())
    {
        marker_pub_->publish(array);
        return;
    }

    // 轨迹形状：按真实几何采样（圆弧按曲率画），曲率大的地方颜色偏红
    {
        auto marker = make_marker(1, visualization_msgs::msg::Marker::LINE_STRIP);
        marker.scale.x = 0.004;
        // 曲率 0（直线）蓝色；曲率 20 1/m（R=50 mm）满格红
        const auto color_at = [](float curvature) {
            const float t = std::clamp(curvature / 20.0f, 0.0f, 1.0f);
            std_msgs::msg::ColorRGBA c;
            c.r = 0.13f + 0.87f * t;
            c.g = 0.59f * (1.0f - 0.65f * t);
            c.b = 0.95f * (1.0f - t);
            c.a = 0.85f;
            return c;
        };
        if (preview_points_.size() <= 1)
        {
            marker.color = color_at(0.0f);
            for (const auto& pose : poses) marker.points.push_back(pose.position);
            if (poses.size() == 1) marker.points.push_back(poses.front().position);
        }
        else
        {
            marker.points = preview_points_;
            marker.colors.reserve(preview_curvature_.size());
            for (float c : preview_curvature_) marker.colors.push_back(color_at(c));
        }
        array.markers.push_back(std::move(marker));
    }

    // 圆弧半径标注（每个圆弧段一个）
    for (size_t i = 0; i < preview_arcs_.size(); ++i)
    {
        auto label = make_marker(200 + static_cast<int>(i),
                                 visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
        label.pose.position = preview_arcs_[i].at;
        label.pose.position.z += 0.035;
        label.scale.z = 0.022;
        label.color.r = 1.0f;
        label.color.g = 0.72f;
        label.color.b = 0.18f;
        label.color.a = 0.95f;
        label.text = QString("R %1 mm")
                         .arg(preview_arcs_[i].radius * 1000.0, 0, 'f', 1)
                         .toStdString();
        array.markers.push_back(std::move(label));
    }

    // 走向箭头：沿采样折线均匀放几个，一眼看出从哪开到哪
    if (preview_points_.size() >= 3)
    {
        const int count = std::min<int>(10, std::max<int>(2,
                          static_cast<int>(preview_points_.size()) / 10));
        const auto to_q = [](const geometry_msgs::msg::Point& p) {
            return QVector3D(static_cast<float>(p.x), static_cast<float>(p.y),
                             static_cast<float>(p.z));
        };
        for (int i = 0; i < count; ++i)
        {
            const size_t idx = std::min(
                preview_points_.size() - 2,
                preview_points_.size() * static_cast<size_t>(i + 1) /
                    static_cast<size_t>(count + 1));
            const QVector3D p0 = to_q(preview_points_[idx]);
            const QVector3D dir = (to_q(preview_points_[idx + 1]) - p0).normalized();
            if (dir.lengthSquared() < 0.5f) continue;
            auto arrow = make_marker(300 + i, visualization_msgs::msg::Marker::ARROW);
            geometry_msgs::msg::Point a;
            a.x = p0.x(); a.y = p0.y(); a.z = p0.z();
            geometry_msgs::msg::Point b;
            b.x = p0.x() + dir.x() * 0.022f;
            b.y = p0.y() + dir.y() * 0.022f;
            b.z = p0.z() + dir.z() * 0.022f;
            arrow.points.push_back(a);
            arrow.points.push_back(b);
            arrow.scale.x = 0.004;
            arrow.scale.y = 0.010;
            arrow.scale.z = 0.012;
            arrow.color.r = 1.0f;
            arrow.color.g = 0.85f;
            arrow.color.b = 0.2f;
            arrow.color.a = 0.9f;
            array.markers.push_back(std::move(arrow));
        }
    }

    // 脚点：起点绿、终点红、中间蓝 —— 一眼看出走向
    {
        auto marker = make_marker(2, visualization_msgs::msg::Marker::SPHERE_LIST);
        marker.scale.x = marker.scale.y = marker.scale.z = 0.028;
        for (size_t i = 0; i < poses.size(); ++i)
        {
            marker.points.push_back(poses[i].position);
            std_msgs::msg::ColorRGBA color;
            if (i == 0)
            {
                color.r = 0.26f; color.g = 0.63f; color.b = 0.28f;
            }
            else if (i + 1 == poses.size())
            {
                color.r = 0.90f; color.g = 0.23f; color.b = 0.21f;
            }
            else
            {
                color.r = 0.13f; color.g = 0.59f; color.b = 0.95f;
            }
            color.a = 1.0f;
            marker.colors.push_back(color);
        }
        array.markers.push_back(std::move(marker));
    }

    // 每个点的工具坐标系三轴（X 红 / Y 绿 / Z 蓝，各 7 cm）：
    // 球和折线只能看出"走到哪"，姿态对不对得看这三个轴。
    {
        auto marker = make_marker(3, visualization_msgs::msg::Marker::LINE_LIST);
        marker.scale.x = 0.005;
        constexpr double kAxisLength = 0.08;
        // X 红 / Y 绿 / Z 蓝
        const std::array<std::array<float, 3>, 3> axis_color{{
            {0.90f, 0.20f, 0.20f},
            {0.20f, 0.80f, 0.25f},
            {0.20f, 0.45f, 1.00f},
        }};
        for (const auto& pose : poses)
        {
            const double x = pose.orientation.x;
            const double y = pose.orientation.y;
            const double z = pose.orientation.z;
            const double w = pose.orientation.w;
            // 四元数的旋转矩阵 R 的三列 = 工具系三个轴在 base 系中的方向。
            // 只为可视化，不引入 tf2 依赖。
            const std::array<std::array<double, 3>, 3> axes{{
                {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z), 2.0 * (x * z - w * y)},
                {2.0 * (x * y - w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + w * x)},
                {2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y)},
            }};
            for (size_t k = 0; k < 3; ++k)
            {
                geometry_msgs::msg::Point tip = pose.position;
                tip.x += kAxisLength * axes[k][0];
                tip.y += kAxisLength * axes[k][1];
                tip.z += kAxisLength * axes[k][2];
                std_msgs::msg::ColorRGBA color;
                color.r = axis_color[k][0];
                color.g = axis_color[k][1];
                color.b = axis_color[k][2];
                color.a = 0.95f;
                marker.points.push_back(pose.position);
                marker.colors.push_back(color);
                marker.points.push_back(tip);
                marker.colors.push_back(color);
            }
        }
        array.markers.push_back(std::move(marker));
    }

    // 序号：橙色在白底/暗底都看得清
    for (size_t i = 0; i < poses.size(); ++i)
    {
        auto marker = make_marker(
            100 + static_cast<int>(i), visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
        marker.pose.position = poses[i].position;
        marker.pose.position.z += 0.045;
        marker.scale.z = 0.035;
        marker.color.r = 0.95f;
        marker.color.g = 0.55f;
        marker.color.b = 0.00f;
        marker.color.a = 1.0f;
        marker.text = std::to_string(i + 1);
        array.markers.push_back(std::move(marker));
    }

    marker_pub_->publish(array);
}

void CompliancePathWidget::parseInput()
{
    bad_lines_ = 0;
    first_error_.clear();
    groups_.clear();

    // ── 词法：把整段文本切成带行号的数，同时跟踪括号深度 ──
    // 分组规则（关键）：**一个矩阵 = 一条路径**。
    //   顶层括号里还套了一层括号（[[…], […]]）→ 一个矩阵组；
    //   裸行 / 单层 [7 个数] 行 → 全部并入同一个「松散组」。
    // 这样「每行一个点」的老粘贴方式仍然只解析出 1 组，行为完全不变。
    struct Token
    {
        QString text;
        int line{0};
        int col{0};   ///< 该行内的起始字符下标（删点时要精确挖掉）
    };
    struct Block
    {
        std::vector<Token> tokens;
        int max_depth{1};
        int start_line{0};
        QString label;
    };

    std::vector<Block> blocks;    // 矩阵组（括号套了两层）
    Block loose;                  // 松散组（裸行 / 单层方括号行）
    QString loose_label;

    QString pending_comment;      // 最近一条纯注释行 → 下一个组的名字
    int pending_comment_line = -1;

    int depth = 0;
    bool in_block = false;
    Block block;
    QString token;
    int token_line = 1;
    int token_col = 0;
    /// 行号集合：这些行以 C 开头（MoveC 圆弧行）
    std::set<int> arc_lines;

    const auto flush_token = [&]()
    {
        if (token.isEmpty()) return;
        // 行首的 C 不是数值，只用来标记“这一行是圆弧”
        if (token.compare(QStringLiteral("C"), Qt::CaseInsensitive) == 0)
        {
            arc_lines.insert(token_line);
            token.clear();
            return;
        }
        if (in_block)
        {
            block.tokens.push_back(Token{token, token_line, token_col});
        }
        else
        {
            if (loose.tokens.empty() && !pending_comment.isEmpty())
            {
                loose_label = pending_comment;
                pending_comment.clear();
                pending_comment_line = -1;
            }
            loose.tokens.push_back(Token{token, token_line, token_col});
        }
        token.clear();
    };
    const auto close_block = [&]()
    {
        if (!in_block) return;
        if (block.max_depth >= 2)
        {
            // 紧邻（≤2 行）的注释当组名，用完就清掉，免得粘到下一组
            if (!pending_comment.isEmpty() && block.start_line - pending_comment_line <= 2)
            {
                block.label = pending_comment;
                pending_comment.clear();
                pending_comment_line = -1;
            }
            blocks.push_back(std::move(block));
        }
        else
        {
            // 单层方括号行：只是"点"的包装，不是分组
            if (loose.tokens.empty() && !pending_comment.isEmpty() &&
                block.start_line - pending_comment_line <= 2)
            {
                loose_label = pending_comment;
                pending_comment.clear();
                pending_comment_line = -1;
            }
            loose.tokens.insert(loose.tokens.end(), block.tokens.begin(), block.tokens.end());
        }
        block = Block{};
        in_block = false;
    };

    const QStringList lines = inputLines();
    for (int i = 0; i < lines.size(); ++i)
    {
        const QString& raw = lines.at(i);
        bool line_has_code = false;
        for (int c = 0; c < raw.size(); ++c)
        {
            const QChar ch = raw.at(c);
            if (ch == '#') break;
            if (ch == '/' && c + 1 < raw.size() && raw.at(c + 1) == '/') break;

            if (ch == '[' || ch == '(' || ch == '{')
            {
                flush_token();
                ++depth;
                if (depth == 1 && !in_block)
                {
                    in_block = true;
                    block.max_depth = 1;
                    block.start_line = i + 1;
                }
                else if (in_block)
                {
                    block.max_depth = std::max(block.max_depth, depth);
                }
                line_has_code = true;
            }
            else if (ch == ']' || ch == ')' || ch == '}')
            {
                flush_token();
                if (depth > 0) --depth;
                if (in_block && depth == 0) close_block();
                line_has_code = true;
            }
            else if (ch == ',' || ch == ';' || ch.isSpace())
            {
                flush_token();
            }
            else
            {
                if (token.isEmpty())
                {
                    token_line = i + 1;
                    token_col = c;
                }
                token.append(ch);
                line_has_code = true;
            }
        }
        flush_token();

        // 整行只有注释 → 记下来当下一组的名字
        if (!line_has_code)
        {
            int cut = raw.indexOf('#');
            int cut_len = 1;
            const int slash = raw.indexOf("//");
            if (slash >= 0 && (cut < 0 || slash < cut))
            {
                cut = slash;
                cut_len = 2;
            }
            const QString comment = cut >= 0 ? raw.mid(cut + cut_len).trimmed() : QString();
            if (!comment.isEmpty())
            {
                pending_comment = comment;
                pending_comment_line = i + 1;
            }
        }
    }
    // 括号没闭合（少写一个 ]）也要收尾，否则整段都解析不出来
    close_block();

    // ── 每组按 7 个数切点 ──
    // 切点按**行**进行：矩阵可以写成"一行一个点"（缩进排版），也可以整条压在
    // 一行里。逐行切的好处是某一行写错了只剔除那行，同一组其它点照常可用。
    const auto fill_group = [&](const std::vector<Token>& tokens, PathGroup& group)
    {
        constexpr int kPoseStride = 7;    // x y z qx qy qz qw
        constexpr int kViaCount = 3;      // 圆弧行多出的 via: x y z
        if (tokens.empty()) return;

        auto fail = [&](const QString& message)
        {
            ++bad_lines_;
            group.errors << message;
            if (first_error_.isEmpty()) first_error_ = message;
        };

        size_t begin = 0;
        while (begin < tokens.size())
        {
            size_t end = begin;
            while (end < tokens.size() && tokens[end].line == tokens[begin].line) ++end;

            bool numbers_ok = true;
            for (size_t t = begin; t < end; ++t)
            {
                bool ok = false;
                tokens[t].text.toDouble(&ok);
                if (!ok)
                {
                    numbers_ok = false;
                    fail(QString("第 %1 行含非数字「%2」").arg(tokens[t].line).arg(tokens[t].text));
                    break;
                }
            }

            const int count = static_cast<int>(end - begin);
            if (!numbers_ok)
            {
                begin = end;
                continue;
            }
            const int line = tokens[begin].line;
            // C 行（MoveC）两种写法，靠个数区分：
            //   10 个数 = via(3) + pose(7)            ← 圆弧的起点就是上一行
            //   13 个数 = 起点(3) + via(3) + pose(7)  ← 自带起点，必须与上一脚点重合
            const bool arc_line = arc_lines.count(line) > 0;
            constexpr int kArcShort = kViaCount + kPoseStride;          // 10
            constexpr int kArcLong = 3 + kViaCount + kPoseStride;       // 13
            int stride = kPoseStride;
            bool three_point = false;
            if (arc_line)
            {
                if (count % kArcLong == 0 && count % kArcShort != 0)
                {
                    stride = kArcLong;
                    three_point = true;
                }
                else
                {
                    stride = kArcShort;
                }
            }
            if (count % stride != 0)
            {
                fail(arc_line
                         ? QString("第 %1 行有 %2 个数（圆弧行应为 10 或 13 的整数倍："
                                   "C viaX viaY viaZ x y z qx qy qz qw，"
                                   "或 C 起X 起Y 起Z viaX viaY viaZ x y z qx qy qz qw）")
                               .arg(line)
                               .arg(count)
                         : QString("第 %1 行有 %2 个数（应为 7 的整数倍："
                                   "x y z qx qy qz qw）")
                               .arg(line)
                               .arg(count));
                begin = end;
                continue;
            }

            for (int offset = 0; offset + stride <= count; offset += stride)
            {
                std::array<double, 13> raw{};
                for (int k = 0; k < stride; ++k)
                {
                    raw[static_cast<size_t>(k)] =
                        tokens[begin + static_cast<size_t>(offset + k)].text.toDouble();
                }
                // 位姿在一个 tuple 里的起始下标：
                //   普通行   0
                //   10 数 C 行 3（跳过 via）
                //   13 数 C 行 6（跳过自带起点 + via）
                // 注意非圆弧行不能加 via 偏移，否则会把四元数当位置读、
                // 后面读到全 0 → 每条普通行都判「四元数长度为 0」。
                const int via_off = three_point ? 3 : 0;
                const int base = three_point ? (3 + kViaCount)
                                            : (arc_line ? kViaCount : 0);
                if (base + kPoseStride > stride)
                {
                    // 内部一致性兜底：解析器自己的偏移算错了也别静默读出垃圾
                    fail(QString("第 %1 行：内部解析错位（base=%2, stride=%3）")
                             .arg(line)
                             .arg(base)
                             .arg(stride));
                    continue;
                }
                std::array<double, 7> v{};
                for (int k = 0; k < kPoseStride; ++k)
                {
                    v[static_cast<size_t>(k)] = raw[static_cast<size_t>(base + k)];
                }

                // 13 个数写法自带起点：必须正好落在上一脚点上，否则这段弧接不上，
                // 中间会凭空多出一条直线（不是用户写的几何）。
                if (three_point)
                {
                    if (group.poses.empty())
                    {
                        fail(QString("第 %1 行：13 个数的圆弧自带起点 ("
                                     "%2, %3, %4)，但它是路径第一个点 —— "
                                     "前面没有脚点可接。要么先写一行起点，"
                                     "要么把它改成第一行普通脚点。")
                                 .arg(line)
                                 .arg(raw[0], 0, 'f', 4)
                                 .arg(raw[1], 0, 'f', 4)
                                 .arg(raw[2], 0, 'f', 4));
                        continue;
                    }
                    const auto& prev = group.poses.back().position;
                    const double gap = std::sqrt((raw[0] - prev.x) * (raw[0] - prev.x) +
                                                 (raw[1] - prev.y) * (raw[1] - prev.y) +
                                                 (raw[2] - prev.z) * (raw[2] - prev.z));
                    if (gap > 1e-5)
                    {
                        fail(QString("第 %1 行：圆弧自带起点 (%2, %3, %4) 与上一脚点 "
                                     "(%5, %6, %7) 差 %8 mm，接不上。若圆弧应该从上一脚点"
                                     "出发，把它写成 10 个数的 C 行（去掉起点 3 个数）。")
                                 .arg(line)
                                 .arg(raw[0], 0, 'f', 4)
                                 .arg(raw[1], 0, 'f', 4)
                                 .arg(raw[2], 0, 'f', 4)
                                 .arg(prev.x, 0, 'f', 4)
                                 .arg(prev.y, 0, 'f', 4)
                                 .arg(prev.z, 0, 'f', 4)
                                 .arg(gap * 1000.0, 0, 'f', 2));
                        continue;
                    }
                }

                // 位置单位固定为米：只做量级检查，不做任何换算。
                // 工作空间 < 2 m，任何位置分量 > 20 一定是毫米（或别的量级）。
                bool magnitude_ok = true;
                for (int k = 0; k < 3; ++k)
                {
                    if (std::abs(v[static_cast<size_t>(k)]) > 20.0)
                    {
                        magnitude_ok = false;
                        fail(QString("第 %1 行 %2 = %3 超出 20 m，位置必须是米"
                                     "（若为毫米请先除以 1000）")
                                 .arg(line)
                                 .arg(k == 0 ? "X" : (k == 1 ? "Y" : "Z"))
                                 .arg(v[static_cast<size_t>(k)], 0, 'f', 3));
                        break;
                    }
                }
                if (!magnitude_ok) continue;

                // 只做归一化（控制器侧也会做一次）：不改变姿态，只为抵掉手抄时的
                // 有限位舍入。四元数长度为 0 说明数据坏了，整点剔除。
                const double norm =
                    std::sqrt(v[3] * v[3] + v[4] * v[4] + v[5] * v[5] + v[6] * v[6]);
                if (norm < 1e-6)
                {
                    fail(QString("第 %1 行四元数长度为 0").arg(line));
                    continue;
                }
                geometry_msgs::msg::Pose pose;
                pose.position.x = v[0];
                pose.position.y = v[1];
                pose.position.z = v[2];
                pose.orientation.x = v[3] / norm;
                pose.orientation.y = v[4] / norm;
                pose.orientation.z = v[5] / norm;
                pose.orientation.w = v[6] / norm;
                group.poses.push_back(pose);
                // 段类型 + 圆弧 via 点（与 poses 一一对应）
                const bool is_arc = arc_line && group.poses.size() > 1;
                if (is_arc)
                {
                    geometry_msgs::msg::Point via;
                    via.x = raw[static_cast<size_t>(via_off + 0)];
                    via.y = raw[static_cast<size_t>(via_off + 1)];
                    via.z = raw[static_cast<size_t>(via_off + 2)];
                    group.kinds.push_back(1);
                    group.vias.push_back(via);
                }
                else
                {
                    if (arc_line && group.poses.size() == 1)
                    {
                        fail(QString("第 %1 行：第一条脚点是圆弧，但路径起点前面没有"
                                     "段可连（已按直线处理）")
                                 .arg(line));
                    }
                    group.kinds.push_back(0);
                    group.vias.push_back(geometry_msgs::msg::Point());
                }

                // 记下这一段数在输入框里的字符区间：删除时连 via 一起挖掉
                const Token& head = tokens[begin + static_cast<size_t>(offset)];
                const Token& tail =
                    tokens[begin + static_cast<size_t>(offset + stride - 1)];
                group.spans.push_back(PathGroup::PointSpan{
                    head.line, head.col, tail.col + static_cast<int>(tail.text.size())});
            }
            begin = end;
        }
    };

    // 松散组排在第 1 位（只有存在裸行/单层方括号行时才建）
    if (!loose.tokens.empty())
    {
        PathGroup group;
        group.label = loose_label;
        fill_group(loose.tokens, group);
        groups_.push_back(std::move(group));
    }
    for (const Block& b : blocks)
    {
        if (b.tokens.empty()) continue;   // 空矩阵 [] 不算一组
        PathGroup group;
        group.label = b.label;
        fill_group(b.tokens, group);
        groups_.push_back(std::move(group));
    }
    for (size_t i = 0; i < groups_.size(); ++i)
    {
        if (groups_[i].label.isEmpty()) groups_[i].label = QString("路径 %1").arg(i + 1);
    }

    // 尽量保持当前选中的组：删/加组后越界就夹到合法范围
    if (groups_.empty())
    {
        active_group_ = 0;
    }
    else
    {
        active_group_ = std::clamp(active_group_, 0, static_cast<int>(groups_.size()) - 1);
    }
    rebuildGroupCombo();
    loadActiveGroup();

    // 解析出错时把第一条错误直接顶到固定底栏的状态行。
    // 原来错误只写在摘要行里，面板一矮摘要就被滚出视野，用户只会看到
    // "表里怎么只有一个点"，完全不知道哪一行错了。
    if (bad_lines_ > 0 && !first_error_.isEmpty())
    {
        setStatus(QString("输入有 %1 处解析错误：%2").arg(bad_lines_).arg(first_error_),
                  "#c62828");
    }
}

void CompliancePathWidget::rebuildGroupCombo()
{
    if (!group_combo_) return;
    const QSignalBlocker blocker(group_combo_);
    group_combo_->clear();

    // 下拉里只放组名：加点数会把这一行撑宽 60px，而点数在摘要行里已经有了。
    // 组名来自用户注释，可能很长 —— 按字数截断，否则一个长注释就能把整行按钮
    // 撑出可视区。完整名字与点数都列在 tooltip 里。
    constexpr int kMaxLabelChars = 10;
    QStringList tooltip_lines;
    for (int i = 0; i < static_cast<int>(groups_.size()); ++i)
    {
        const auto& group = groups_[static_cast<size_t>(i)];
        const bool broken = !group.errors.isEmpty() || group.poses.empty();
        QString shown = group.label;
        if (shown.size() > kMaxLabelChars)
        {
            shown = shown.left(kMaxLabelChars - 1) + QString::fromUtf8("…");
        }
        group_combo_->addItem(shown + (broken ? QString::fromUtf8(" ⚠") : QString()), i);
        tooltip_lines << QString("%1. %2 — %3 个点%4")
                             .arg(i + 1)
                             .arg(group.label)
                             .arg(group.poses.size())
                             .arg(broken ? QString::fromUtf8("（解析失败）") : QString());
    }
    if (groups_.empty())
    {
        group_combo_->addItem(QString::fromUtf8("（无路径）"), -1);
        group_combo_->setCurrentIndex(0);
        group_combo_->setToolTip(
            "输入里还没解析出路径。写一个矩阵 [[…], […]] 就是一条路径；并列写多个就是多条。");
    }
    else
    {
        group_combo_->setCurrentIndex(active_group_);
        group_combo_->setToolTip(
            QString::fromUtf8("切换要查看/下发的路径（只换面板看到的东西，不改文本）：\n") +
            tooltip_lines.join('\n'));
    }
    group_combo_->setEnabled(groups_.size() > 1);
}

void CompliancePathWidget::loadActiveGroup()
{
    if (groups_.empty() || active_group_ < 0 ||
        active_group_ >= static_cast<int>(groups_.size()))
    {
        parsed_.clear();
        parsed_kinds_.clear();
        parsed_vias_.clear();
    }
    else
    {
        const auto& group = groups_[static_cast<size_t>(active_group_)];
        parsed_ = group.poses;
        parsed_kinds_ = group.kinds;
        parsed_vias_ = group.vias;
        // 防御：kinds / vias 必须与 poses 等长（旧数据/异常输入给 0）
        parsed_kinds_.resize(parsed_.size(), 0);
        parsed_vias_.resize(parsed_.size(), geometry_msgs::msg::Point());
    }
    buildPreview();
    refreshResultTable();
    refreshSummary();
    publishMarkers();
}

void CompliancePathWidget::buildPreview()
{
    preview_points_.clear();
    preview_curvature_.clear();
    preview_arcs_.clear();
    if (parsed_.empty()) return;

    const auto push = [&](const QVector3D& v, float curvature) {
        geometry_msgs::msg::Point p;
        p.x = v.x();
        p.y = v.y();
        p.z = v.z();
        // 重复点会让 LINE_STRIP 出现零长线段（RViz 会画花），跳过
        if (!preview_points_.empty())
        {
            const auto& last = preview_points_.back();
            const float dx = static_cast<float>(p.x - last.x);
            const float dy = static_cast<float>(p.y - last.y);
            const float dz = static_cast<float>(p.z - last.z);
            if (dx * dx + dy * dy + dz * dz < 1e-12f) return;
        }
        preview_points_.push_back(p);
        preview_curvature_.push_back(curvature);
    };

    push(to_vec(parsed_.front().position), 0.0f);
    for (size_t k = 1; k < parsed_.size(); ++k)
    {
        const QVector3D a = to_vec(parsed_[k - 1].position);
        const QVector3D c = to_vec(parsed_[k].position);
        bool done = false;
        if (parsed_kinds_[k] == 1)
        {
            const QVector3D b = to_vec(parsed_vias_[k]);
            const ArcGeom g = arcThrough(a, b, c);
            if (g.ok)
            {
                // 每 4° 采一点，圆弧整圈最少 16 点 —— 视觉上足够平滑
                const int samples =
                    std::max(8, static_cast<int>(std::ceil(g.sweep / (4.0 * kDegToRad))));
                const float curvature = static_cast<float>(1.0 / g.radius);
                for (int i = 1; i <= samples; ++i)
                {
                    push(arcPoint(g, static_cast<double>(i) / samples), curvature);
                }
                ArcLabel label;
                const QVector3D mid = arcPoint(g, 0.5);
                label.at.x = mid.x();
                label.at.y = mid.y();
                label.at.z = mid.z();
                label.radius = g.radius;
                preview_arcs_.push_back(label);
                done = true;
            }
        }
        if (!done) push(c, 0.0f);
    }
}

void CompliancePathWidget::refreshResultTable()
{
    const QSignalBlocker blocker(table_);
    table_->setRowCount(static_cast<int>(parsed_.size()));
    for (int r = 0; r < static_cast<int>(parsed_.size()); ++r)
    {
        const auto& pose = parsed_[r];
        auto put = [&](int column, const QString& text, Qt::Alignment alignment)
        {
            auto* item = new QTableWidgetItem(text);
            item->setTextAlignment(alignment);
            // 可选（为了「删除选中」），但不可编辑
            item->setFlags(item->flags() & ~Qt::ItemIsEditable);
            table_->setItem(r, column, item);
        };
        put(kColIndex, QString::number(r + 1), Qt::AlignCenter);
        // 列序与 kColX 之后的 7 个值一一对应：# X Y Z Qx Qy Qz Qw
        const std::array<double, 7> values{pose.position.x, pose.position.y, pose.position.z,
                                           pose.orientation.x, pose.orientation.y,
                                           pose.orientation.z, pose.orientation.w};
        for (int k = 0; k < 7; ++k)
        {
            put(kColX + k, fmt(values[static_cast<size_t>(k)]),
                Qt::AlignRight | Qt::AlignVCenter);
        }

        // 段类型：第 0 行是起点（没有来段），后面按 kinds + 三点定圆算真实弧长
        QString seg = QString::fromUtf8("起点");
        double seg_len = 0.0;
        bool is_arc = false;
        if (r > 0)
        {
            const QVector3D a = to_vec(parsed_[static_cast<size_t>(r - 1)].position);
            const QVector3D c = to_vec(pose.position);
            seg_len = (c - a).length();
            if (r < static_cast<int>(parsed_kinds_.size()) &&
                parsed_kinds_[static_cast<size_t>(r)] == 1)
            {
                const ArcGeom g = arcThrough(a, to_vec(parsed_vias_[static_cast<size_t>(r)]), c);
                if (g.ok)
                {
                    seg = QString::fromUtf8("圆弧 R=%1 %2°")
                              .arg(g.radius * 1000.0, 0, 'f', 1)
                              .arg(g.sweep * kRadToDeg, 0, 'f', 1);
                    seg_len = g.radius * g.sweep;
                    is_arc = true;
                }
                else
                {
                    // 三点共线 / 退化：控制器会退化成直线，这里如实显示
                    seg = QString::fromUtf8("直线（圆弧退化）");
                }
            }
            else
            {
                seg = QString::fromUtf8("直线");
            }
        }
        put(kColSeg, seg, Qt::AlignLeft | Qt::AlignVCenter);

        // 行提示里补一行 RPY（度），方便核对姿态；表格只放输入数据，不放派生量
        const tf2::Quaternion quaternion(pose.orientation.x, pose.orientation.y,
                                         pose.orientation.z, pose.orientation.w);
        double roll = 0.0, pitch = 0.0, yaw = 0.0;
        tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);
        const QString tip =
            poseToLine(pose) + QString("\nRPY = %1°  %2°  %3°（ZYX，仅供参考）")
                                   .arg(roll * kRadToDeg, 0, 'f', 2)
                                   .arg(pitch * kRadToDeg, 0, 'f', 2)
                                   .arg(yaw * kRadToDeg, 0, 'f', 2) +
            (r > 0 ? QString("\n本段：%1，长 %2 mm%3")
                         .arg(seg)
                         .arg(seg_len * 1000.0, 0, 'f', 1)
                         .arg(is_arc ? QString::fromUtf8("（弧长，不是弦长）") : QString())
                   : QString());
        for (int column = 0; column < kNumCols; ++column)
        {
            if (auto* item = table_->item(r, column)) item->setToolTip(tip);
        }
    }
}

QStringList CompliancePathWidget::inputLines() const
{
    return input_->toPlainText().split('\n');
}

void CompliancePathWidget::setInputLines(const QStringList& lines)
{
    input_->setPlainText(lines.join('\n'));
    // setPlainText 会触发 textChanged 启动防抖定时器；这里直接解析，操作要立刻可见
    parse_timer_->stop();
    parseInput();
}

int CompliancePathWidget::currentLine() const
{
    return input_->textCursor().blockNumber();
}

void CompliancePathWidget::setCurrentLine(int line)
{
    const QTextBlock block = input_->document()->findBlockByNumber(line);
    if (!block.isValid()) return;
    QTextCursor cursor(block);
    input_->setTextCursor(cursor);
}

void CompliancePathWidget::moveCurrentLine(int delta)
{
    QStringList lines = inputLines();
    const int index = currentLine();
    const int target = index + delta;
    if (index < 0 || target < 0 || index >= lines.size() || target >= lines.size()) return;
    // 收尾括号行不能挪：一挪括号就配错，整组都解析不出来
    const auto is_closer = [&](int i)
    {
        const QString t = lines.at(i).trimmed();
        return t == "]" || t == "]," || t == ")" || t == ")," ||
               t == "}" || t == "}," || t == "];" || t == ");";
    };
    if (is_closer(index) || is_closer(target))
    {
        setStatus("矩阵的收尾括号行不能移动；请移动具体的点所在行。", "#c62828");
        return;
    }
    lines.swapItemsAt(index, target);
    setInputLines(lines);
    setCurrentLine(target);
}

void CompliancePathWidget::onAddLine()
{
    QStringList lines = inputLines();
    // 末尾若是空行就不再追加空行
    while (!lines.isEmpty() && lines.last().trimmed().isEmpty()) lines.removeLast();

    int last = -1;
    for (int i = lines.size() - 1; i >= 0; --i)
    {
        if (!lines.at(i).trimmed().isEmpty())
        {
            last = i;
            break;
        }
    }
    const auto is_closer = [](const QString& t)
    {
        return t == "]" || t == "]," || t == ")" || t == ")," ||
               t == "}" || t == "}," || t == "];" || t == ");";
    };

    // ── 情形 1：矩阵是"缩进 + 单独一行收尾括号"的写法 ──
    //   [
    //     [a b c …],
    //     [d e f …]
    //   ]        ← 光标前的最后一行
    // 复制上一行的点，插到收尾括号之前。
    if (last >= 0 && is_closer(lines.at(last).trimmed()))
    {
        for (int i = last - 1; i >= 0; --i)
        {
            const QString t = lines.at(i).trimmed();
            if (t.isEmpty() || t.startsWith('#') || t.startsWith("//")) continue;
            if (t == "[" || t == "(" || t == "{") break;
            // 只复制"一行就是一个点"的行；一行多个点的情况没法安全复制
            int brackets = 0;
            for (const QChar ch : t)
            {
                if (ch == '[' || ch == '(' || ch == '{') ++brackets;
            }
            if (brackets > 1) break;

            QString origin = lines.at(i);
            if (!origin.trimmed().endsWith(",")) origin += ",";
            lines[i] = origin;
            lines.insert(i + 1, origin);
            setInputLines(lines);
            setCurrentLine(i + 1);
            return;
        }
    }

    // ── 情形 2：整个矩阵压在一行（…[[a…], [b…]]）──
    // 从收尾括号往前取"最后一个已闭合的行"：先找最后一个 ']'，再向前找与它配对的 '['。
    if (last >= 0)
    {
        const QString tail = lines.at(last).trimmed();
        if (tail.endsWith("]") || tail.endsWith(")"))
        {
            QString line = lines.at(last);
            const int close = std::max(line.lastIndexOf(']'), line.lastIndexOf(')'));
            const QString head = line.left(close);
            const int row_end = head.lastIndexOf(']');
            int row_start = -1;
            if (row_end > 0)
            {
                int level = 0;
                for (int i = row_end; i >= 0; --i)
                {
                    if (head.at(i) == ']')
                    {
                        ++level;
                    }
                    else if (head.at(i) == '[')
                    {
                        if (--level == 0)
                        {
                            row_start = i;
                            break;
                        }
                    }
                }
            }
            if (row_start >= 0)
            {
                const QString row = head.mid(row_start, row_end - row_start + 1);
                lines[last] = head + ", " + row + line.mid(close);
                setInputLines(lines);
                setCurrentLine(last);
                return;
            }
        }
    }

    // ── 情形 3：普通逐行写法，照旧复制最后一行 ──
    QString seed;
    for (int i = lines.size() - 1; i >= 0 && seed.isEmpty(); --i)
    {
        const QString candidate = lines.at(i).trimmed();
        if (!candidate.isEmpty() && !candidate.startsWith('#') &&
            !candidate.startsWith("//"))
        {
            seed = candidate;
        }
    }
    if (seed.isEmpty()) seed = poseToLine(currentPoseOrIdentity());

    lines.append(seed);
    setInputLines(lines);
    setCurrentLine(lines.size() - 1);
}

void CompliancePathWidget::onRemoveLine()
{
    // ① 结果表里选中了行 → 精确挖掉这些位姿的 7 个数。
    //    只删字符区间，方括号/缩进/注释、以及同一行里的别的点都不受影响。
    const QList<QTableWidgetSelectionRange> ranges = table_->selectedRanges();
    if (!ranges.isEmpty() && active_group_ >= 0 &&
        active_group_ < static_cast<int>(groups_.size()))
    {
        const auto& group = groups_[static_cast<size_t>(active_group_)];
        std::vector<int> rows;
        for (const auto& range : ranges)
        {
            for (int row = range.topRow(); row <= range.bottomRow(); ++row) rows.push_back(row);
        }
        std::sort(rows.begin(), rows.end());
        rows.erase(std::unique(rows.begin(), rows.end()), rows.end());

        QStringList lines = inputLines();
        int removed = 0;
        // 从后往前删：前面的字符下标才不会因为删掉后面的而不准
        for (auto it = rows.rbegin(); it != rows.rend(); ++it)
        {
            if (*it < 0 || *it >= static_cast<int>(group.spans.size())) continue;
            const auto& span = group.spans[static_cast<size_t>(*it)];
            if (span.line <= 0 || span.line > lines.size()) continue;
            QString& line = lines[span.line - 1];
            if (span.col_begin < 0 || span.col_end > line.size() ||
                span.col_end <= span.col_begin)
            {
                continue;
            }
            line.remove(span.col_begin, span.col_end - span.col_begin);
            ++removed;
        }
        if (removed > 0)
        {
            // 删空了只剩 [] 的行一起去掉，文本里不留空壳
            for (int i = lines.size() - 1; i >= 0; --i)
            {
                const QString t = lines.at(i).simplified().remove(' ');
                if (t.isEmpty() || t == "[]" || t == "()," || t == "[]" + QString(",") ||
                    t == "[];")
                {
                    lines.removeAt(i);
                }
            }
            table_->clearSelection();
            setInputLines(lines);
            setStatus(QString("已删除 %1 个位姿（第 %2 组「%3」）。")
                          .arg(removed)
                          .arg(active_group_ + 1)
                          .arg(group.label),
                      "#2196F3");
            return;
        }
    }

    // ② 输入框里选中了文字 → 删掉被选中的整行（可能多行）
    const QTextCursor cursor = input_->textCursor();
    if (cursor.hasSelection())
    {
        QStringList lines = inputLines();
        QTextCursor probe = cursor;
        probe.setPosition(cursor.selectionStart());
        int first = probe.blockNumber();
        probe.setPosition(cursor.selectionEnd());
        int last = probe.blockNumber();
        // 选区终点正好停在行首时不要多删下一行
        if (last > first && probe.positionInBlock() == 0) --last;
        first = std::max(0, first);
        last = std::min(last, static_cast<int>(lines.size()) - 1);
        if (last >= first)
        {
            for (int i = last; i >= first; --i) lines.removeAt(i);
            setInputLines(lines);
            setCurrentLine(std::min(first, std::max(0, static_cast<int>(lines.size()) - 1)));
            setStatus(QString("已删除第 %1~%2 行。").arg(first + 1).arg(last + 1), "#2196F3");
            return;
        }
    }

    // ③ 什么都没选 → 删光标所在行
    QStringList lines = inputLines();
    const int index = currentLine();
    if (index < 0 || index >= lines.size())
    {
        setStatus("先把光标放到要删除的那一行，或在结果表里选中要删的位姿。", "#c62828");
        return;
    }
    lines.removeAt(index);
    setInputLines(lines);
    setCurrentLine(std::min(index, std::max(0, static_cast<int>(lines.size()) - 1)));
}

void CompliancePathWidget::onMoveUp()
{
    moveCurrentLine(-1);
}

void CompliancePathWidget::onMoveDown()
{
    moveCurrentLine(1);
}

// ───────────────────────────── 画弧 / 画圆 ─────────────────────────────

void CompliancePathWidget::onArcStartFromLastPoint()
{
    if (parsed_.empty())
    {
        setStatus("输入框里还没有脚点 —— 先在框里写一个起点。", "#fb8c00");
        return;
    }
    const auto& p = parsed_.back().position;
    arc_ax_->setValue(p.x);
    arc_ay_->setValue(p.y);
    arc_az_->setValue(p.z);
    writeArcQuatBoxes(parsed_.back().orientation);
    setStatus(QString("起点 = 末脚点 (%1, %2, %3) m（姿态也一并填上）")
                  .arg(p.x, 0, 'f', 3)
                  .arg(p.y, 0, 'f', 3)
                  .arg(p.z, 0, 'f', 3),
              "#2196F3");
}

bool CompliancePathWidget::selectedPose(geometry_msgs::msg::Pose* out)
{
    if (!table_) return false;
    const QList<QTableWidgetSelectionRange> ranges = table_->selectedRanges();
    if (ranges.isEmpty())
    {
        // 只读表用 selectedRanges() 取不到当前行时再退回 currentRow()
        const int row = table_->currentRow();
        if (row < 0 || row >= static_cast<int>(parsed_.size()))
        {
            setStatus("先在下面的结果表里选中一行（再点这个按钮）。", "#fb8c00");
            return false;
        }
        if (out) *out = parsed_[static_cast<size_t>(row)];
        return true;
    }
    int row = ranges.first().topRow();
    if (row < 0 || row >= static_cast<int>(parsed_.size()))
    {
        setStatus("选中的行超出当前路径，请重新选。", "#fb8c00");
        return false;
    }
    if (out) *out = parsed_[static_cast<size_t>(row)];
    return true;
}

QStringList CompliancePathWidget::buildArcLines(QString* message)
{
    QStringList rows;
    const QVector3D a(static_cast<float>(arc_ax_->value()),
                      static_cast<float>(arc_ay_->value()),
                      static_cast<float>(arc_az_->value()));
    const QVector3D v(static_cast<float>(arc_vx_->value()),
                      static_cast<float>(arc_vy_->value()),
                      static_cast<float>(arc_vz_->value()));
    const QVector3D c(static_cast<float>(arc_ex_->value()),
                      static_cast<float>(arc_ey_->value()),
                      static_cast<float>(arc_ez_->value()));

    const auto fail = [&](const QString& why)
    {
        if (message) *message = why;
        return QStringList{};
    };
    if ((c - a).length() < 1e-4f)
        return fail("起点与终点重合：一段圆弧表达不了整圆，"
                    "请改成两段（起点→对径点，对径点→起点）。");
    if ((v - a).length() < 1e-4f || (v - c).length() < 1e-4f)
        return fail("途径点与端点重合：三点重合定不出圆，请把途径点放到弧上另一处。");

    // 三点定圆（与控制器 PathPlan::add_arc3 同一套算法）：
    // 外接圆心 = 中垂线交点；扫角恒为正、方向编码在 axis 里，所以途径点一定
    // 落在 起点 → 终点 的这段弧上（劣弧/优弧由途径点在哪一侧自动决定）。
    const QVector3D ab = v - a;
    const QVector3D ac = c - a;
    const QVector3D nrm = QVector3D::crossProduct(ab, ac);
    const double nn = static_cast<double>(nrm.lengthSquared());
    if (nn < 1e-18) return fail("三点共线，定不出圆弧 —— 请把途径点移离弦线。");
    const QVector3D center =
        a + (ac.lengthSquared() * QVector3D::crossProduct(nrm, ab) +
             ab.lengthSquared() * QVector3D::crossProduct(ac, nrm)) /
                static_cast<float>(2.0 * nn);
    const double radius = static_cast<double>((a - center).length());
    if (!(radius > 1e-6))
        return fail("三点求出的半径接近 0，请检查坐标。");

    const QVector3D axis = nrm.normalized();
    const QVector3D a0 = (a - center) / static_cast<float>(radius);
    const auto angle_of = [&](const QVector3D& p)
    {
        const QVector3D u = (p - center) / static_cast<float>(radius);
        double t = std::atan2(
            static_cast<double>(QVector3D::dotProduct(
                axis, QVector3D::crossProduct(a0, u))),
            static_cast<double>(QVector3D::dotProduct(a0, u)));
        if (t < 0.0) t += 2.0 * kPi;
        return t;
    };
    const double sweep_v = angle_of(v);
    double sweep_c = angle_of(c);
    if (sweep_c <= sweep_v + 1e-9) sweep_c += 2.0 * kPi;
    const double sweep_deg = sweep_c * 180.0 / kPi;

    // 生成的脚点姿态：由「姿态」四个框（四元数）决定，和定圆无关
    QString q_warn;
    const auto q_msg = arcQuaternion(&q_warn);
    tf2::Quaternion tf_q(q_msg.x, q_msg.y, q_msg.z, q_msg.w);
    tf_q.normalize();

    const auto xyz = [](const QVector3D& p)
    {
        return QString("%1  %2  %3")
            .arg(static_cast<double>(p.x()), 0, 'f', 6)
            .arg(static_cast<double>(p.y()), 0, 'f', 6)
            .arg(static_cast<double>(p.z()), 0, 'f', 6);
    };
    const QString quat = QString("%1  %2  %3  %4")
                             .arg(tf_q.x(), 0, 'f', 6)
                             .arg(tf_q.y(), 0, 'f', 6)
                             .arg(tf_q.z(), 0, 'f', 6)
                             .arg(tf_q.w(), 0, 'f', 6);

    // 起点是普通脚点（上一段直线走到它），终点那行走 C 行、带上途径点
    rows << xyz(a) + "   " + quat;
    rows << QString("C  %1   %2   %3").arg(xyz(v), xyz(c), quat);

    // 近共线病态：几何上仍唯一，但半径按 1/弧高 发散 —— 弧高小于 0.2 mm 时
    // 这条"弧"和一条直线差不到一个丝，提醒一下（不拒绝，行为仍是对的）。
    const double chord = static_cast<double>((c - a).length());
    const double half = 0.5 * chord;
    const double d_center = std::sqrt(std::max(0.0, radius * radius - half * half));
    const double bulge = radius - d_center;      // 劣弧的中矢（弧高）
    QString warn = q_warn;                       // 姿态四元数长度异常（若有）
    if (sweep_deg < 180.0 && bulge < 2e-4)
    {
        warn += QString("\u26a0 三点几乎共线（弧高仅 %1 mm，R=%2 m）："
                        "这段弧实际≈直线。想画明显的弧请把途径点移离弦线。\n")
                    .arg(bulge * 1000.0, 0, 'f', 3)
                    .arg(radius, 0, 'f', 1);
    }

    if (message)
    {
        *message = warn + QString("已插入 MoveC 圆弧：R=%1 mm，扫角 %2°，"
                           "圆心 (%3, %4, %5) m；起点 (%6, %7, %8) → "
                           "终点 (%9, %10, %11) m")
                       .arg(radius * 1000.0, 0, 'f', 1)
                       .arg(sweep_deg, 0, 'f', 1)
                       .arg(static_cast<double>(center.x()), 0, 'f', 3)
                       .arg(static_cast<double>(center.y()), 0, 'f', 3)
                       .arg(static_cast<double>(center.z()), 0, 'f', 3)
                       .arg(static_cast<double>(a.x()), 0, 'f', 3)
                       .arg(static_cast<double>(a.y()), 0, 'f', 3)
                       .arg(static_cast<double>(a.z()), 0, 'f', 3)
                       .arg(static_cast<double>(c.x()), 0, 'f', 3)
                       .arg(static_cast<double>(c.y()), 0, 'f', 3)
                       .arg(static_cast<double>(c.z()), 0, 'f', 3);
    }
    return rows;
}


geometry_msgs::msg::Quaternion CompliancePathWidget::arcQuaternion(QString* warn) const
{
    geometry_msgs::msg::Quaternion q;
    q.w = 1.0;
    if (!arc_qx_ || !arc_qy_ || !arc_qz_ || !arc_qw_) return q;
    q.x = arc_qx_->value();
    q.y = arc_qy_->value();
    q.z = arc_qz_->value();
    q.w = arc_qw_->value();

    const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (!(n > 1e-9))
    {
        // 四个 0 不表示任何旋转 —— 退回单位姿态，不静默下发一个非法四元数
        if (warn)
            *warn = QString("\u26a0 姿态四元数四个数都是 0，不是合法旋转；"
                            "已按单位姿态 (0, 0, 0, 1) 生成脚点。\n");
        q.x = q.y = q.z = 0.0;
        q.w = 1.0;
        return q;
    }
    if (std::abs(n - 1.0) > 1e-6)
    {
        if (warn)
            *warn = QString("\u26a0 姿态四元数长度 %1 ≠ 1，已按比例归一化。\n")
                        .arg(n, 0, 'f', 6);
    }
    q.x /= n;
    q.y /= n;
    q.z /= n;
    q.w /= n;
    // 半球规范化：q 与 −q 表示同一旋转，统一取 w ≥ 0 的分支
    if (q.w < 0.0)
    {
        q.x = -q.x;
        q.y = -q.y;
        q.z = -q.z;
        q.w = -q.w;
    }
    return q;
}

void CompliancePathWidget::writeArcQuatBoxes(const geometry_msgs::msg::Quaternion& q)
{
    if (!arc_qx_ || !arc_qy_ || !arc_qz_ || !arc_qw_) return;
    geometry_msgs::msg::Quaternion n = q;
    const double norm = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z + n.w * n.w);
    if (norm < 1e-9)
    {
        n.x = n.y = n.z = 0.0;
        n.w = 1.0;
    }
    else
    {
        n.x /= norm; n.y /= norm; n.z /= norm; n.w /= norm;
    }
    // 同一姿态的两组等价四元数（q / −q）统一到 w ≥ 0 的那一组
    if (n.w < 0.0)
    {
        n.x = -n.x; n.y = -n.y; n.z = -n.z; n.w = -n.w;
    }
    arc_qx_->setValue(n.x);
    arc_qy_->setValue(n.y);
    arc_qz_->setValue(n.z);
    arc_qw_->setValue(n.w);
}

void CompliancePathWidget::appendPointLines(const QStringList& new_lines)
{
    if (new_lines.isEmpty()) return;

    QStringList lines = inputLines();
    while (!lines.isEmpty() && lines.last().trimmed().isEmpty()) lines.removeLast();

    int last = -1;
    for (int i = lines.size() - 1; i >= 0; --i)
    {
        if (!lines.at(i).trimmed().isEmpty())
        {
            last = i;
            break;
        }
    }
    const auto is_closer = [](const QString& t)
    {
        return t == "]" || t == "]," || t == ")" || t == ")," ||
               t == "}" || t == "}," || t == "];" || t == ");";
    };

    // ── 情形 1：矩阵用「单独一行收尾括号」→ 插到收尾括号前面 ──
    if (last >= 0 && is_closer(lines.at(last).trimmed()))
    {
        for (int i = last - 1; i >= 0; --i)
        {
            const QString t = lines.at(i).trimmed();
            if (t.isEmpty() || t.startsWith('#') || t.startsWith("//")) continue;
            if (!t.endsWith(",")) lines[i] = lines.at(i) + ",";
            break;
        }
        for (int k = 0; k < new_lines.size(); ++k)
        {
            QString row = new_lines.at(k);
            if (!row.trimmed().endsWith(",")) row += ",";
            lines.insert(last + k, row);
        }
        setInputLines(lines);
        setCurrentLine(last);
        return;
    }

    // ── 情形 2：整个矩阵压在一行 → 在收尾括号前插 ", [ … ]" ──
    if (last >= 0)
    {
        const QString tail = lines.at(last).trimmed();
        if (tail.endsWith("]") || tail.endsWith(")"))
        {
            QString line = lines.at(last);
            const int close = std::max(line.lastIndexOf(']'), line.lastIndexOf(')'));
            if (close >= 0)
            {
                QString insert;
                for (const QString& row : new_lines) insert += ", [" + row + "]";
                line.insert(close, insert);
                lines[last] = line;
                setInputLines(lines);
                setCurrentLine(last);
                return;
            }
        }
    }

    // ── 情形 3：普通逐行写法（或空文本）→ 直接追加 ──
    for (const QString& row : new_lines) lines << row;
    setInputLines(lines);
    setCurrentLine(lines.size() - 1);
}

void CompliancePathWidget::onInsertPoint()
{
    const bool is_line = type_combo_ == nullptr || type_combo_->currentIndex() == 0;
    QString message;
    const QStringList rows = is_line ? buildLineLines(&message) : buildArcLines(&message);
    if (rows.isEmpty())
    {
        setStatus(message, "#c62828");
        return;
    }
    appendPointLines(rows);
    const QString tail = is_line
                             ? QString::fromUtf8("（起点行 + 终点行已接到当前路径末尾）")
                             : QString::fromUtf8(
                                   "（已接到当前路径末尾；要连续通过请勾选「圆弧间不停车」）");
    // 带 ⚠ 前缀的是「插入了但有问题」的提醒，用橙色
    setStatus(message + tail,
              message.startsWith(QString::fromUtf8("\u26a0")) ? "#fb8c00" : "#2196F3");
}

void CompliancePathWidget::onPointTypeChanged()
{
    const bool is_line = type_combo_ == nullptr || type_combo_->currentIndex() == 0;
    if (type_stack_) type_stack_->setCurrentIndex(is_line ? 0 : 1);
    if (insert_btn_) insert_btn_->setText(is_line ? "插入直线" : "插入圆弧");
    // 「圆弧间不停车」只对含圆弧的路径有意义
    if (arc_smooth_check_) arc_smooth_check_->setEnabled(!is_line);
    updateBlendSpinEnabled();
}

void CompliancePathWidget::updateBlendSpinEnabled()
{
    if (blend_spin_ == nullptr) return;
    const bool is_line = type_combo_ == nullptr || type_combo_->currentIndex() == 0;
    blend_spin_->setEnabled(!is_line && arc_smooth_check_ != nullptr &&
                            arc_smooth_check_->isChecked());
}

void CompliancePathWidget::fillFromCurrentPose(QDoubleSpinBox* x, QDoubleSpinBox* y,
                                               QDoubleSpinBox* z, const QString& what)
{
    if (x == nullptr || y == nullptr || z == nullptr) return;
    // capture_btn_ 的 enabled 由 refreshPoseState() 按「有没有收到实测位姿」维护，
    // 直接借用，不再引一份状态。
    if (capture_btn_ != nullptr && !capture_btn_->isEnabled())
    {
        setStatus(QString::fromUtf8("%1：拿不到当前 TCP 位姿（还没收到 current_pose）")
                      .arg(what),
                  "#c62828");
        return;
    }
    const geometry_msgs::msg::Pose pose = currentPoseOrIdentity();
    x->setValue(pose.position.x);
    y->setValue(pose.position.y);
    z->setValue(pose.position.z);
    // 位置和姿态一起抄。只抄 X/Y/Z 会让「姿态」四个框停在上一次的值，
    // 插进去的脚点朝向就错了（圆弧尤其明显：弧对了、末端姿态是旧的）。
    writeArcQuatBoxes(pose.orientation);
    setStatus(QString::fromUtf8("%1 ← 当前 TCP (%2, %3, %4) m，姿态也一并填上")
                  .arg(what)
                  .arg(pose.position.x, 0, 'f', 3)
                  .arg(pose.position.y, 0, 'f', 3)
                  .arg(pose.position.z, 0, 'f', 3),
              "#2196F3");
}

QStringList CompliancePathWidget::buildLineLines(QString* message)
{
    const auto fail = [&](const QString& why)
    {
        if (message) *message = why;
        return QStringList{};
    };
    if (line_sx_ == nullptr || line_ex_ == nullptr)
        return fail(QString::fromUtf8("直线点位控件未初始化。"));

    const QVector3D s(static_cast<float>(line_sx_->value()),
                      static_cast<float>(line_sy_->value()),
                      static_cast<float>(line_sz_->value()));
    const QVector3D e(static_cast<float>(line_ex_->value()),
                      static_cast<float>(line_ey_->value()),
                      static_cast<float>(line_ez_->value()));
    const double length = static_cast<double>((e - s).length());
    if (length < 1e-6)
        return fail(QString::fromUtf8("直线起点与终点重合（长度为零）—— 请把终点移开。"));

    // 姿态与圆弧同一套：由「姿态」四个框（四元数）决定，与几何无关。
    QString q_warn;
    const auto q_msg = arcQuaternion(&q_warn);
    tf2::Quaternion tf_q(q_msg.x, q_msg.y, q_msg.z, q_msg.w);
    tf_q.normalize();

    const auto xyz = [](const QVector3D& p)
    {
        return QString("%1  %2  %3")
            .arg(static_cast<double>(p.x()), 0, 'f', 6)
            .arg(static_cast<double>(p.y()), 0, 'f', 6)
            .arg(static_cast<double>(p.z()), 0, 'f', 6);
    };
    const QString quat = QString("%1  %2  %3  %4")
                             .arg(tf_q.x(), 0, 'f', 6)
                             .arg(tf_q.y(), 0, 'f', 6)
                             .arg(tf_q.z(), 0, 'f', 6)
                             .arg(tf_q.w(), 0, 'f', 6);

    QStringList rows;
    rows << xyz(s) + "   " + quat;
    rows << xyz(e) + "   " + quat;

    if (message)
    {
        *message = q_warn +
                   QString::fromUtf8("已插入直线：长度 %1 mm；"
                                     "起点 (%2, %3, %4) → 终点 (%5, %6, %7) m")
                       .arg(length * 1000.0, 0, 'f', 1)
                       .arg(static_cast<double>(s.x()), 0, 'f', 3)
                       .arg(static_cast<double>(s.y()), 0, 'f', 3)
                       .arg(static_cast<double>(s.z()), 0, 'f', 3)
                       .arg(static_cast<double>(e.x()), 0, 'f', 3)
                       .arg(static_cast<double>(e.y()), 0, 'f', 3)
                       .arg(static_cast<double>(e.z()), 0, 'f', 3);
    }
    return rows;
}


void CompliancePathWidget::onCapturePose()
{
    geometry_msgs::msg::Pose pose;
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        const bool is_left = sideName() == "left";
        const bool have = is_left ? have_pose_left_ : have_pose_right_;
        if (!have)
        {
            setStatus(
                "还拿不到当前位姿：控制器不在 COMPLIANCE，或该侧 current_pose 未发布。",
                "#E53935");
            return;
        }
        pose = is_left ? pose_left_.pose : pose_right_.pose;
    }

    const QString line = poseToLine(pose);
    QStringList lines = inputLines();
    const int index = currentLine();
    // 光标在矩阵行上时保留原来的方括号/缩进/逗号写法，只换里面的 7 个数
    auto format_like = [&](const QString& original)
    {
        const QString trimmed = original.trimmed();
        if (!trimmed.startsWith('[') && !trimmed.startsWith('(')) return line;
        const QChar opener = trimmed.at(0);
        const QChar closer = opener == '[' ? QChar(']') : QChar(')');
        const QString inner = line.simplified();
        const bool trailing_comma = trimmed.endsWith(QString(closer) + ",");
        return QString("  %1%2%3%4")
            .arg(opener)
            .arg(inner)
            .arg(closer)
            .arg(trailing_comma ? "," : "");
    };

    if (lines.size() == 1 && lines.first().trimmed().isEmpty())
    {
        lines = QStringList{line};
    }
    else if (index < 0 || index >= lines.size())
    {
        lines.append(line);
    }
    else
    {
        lines[index] = format_like(lines.at(index));
    }
    setInputLines(lines);
    setCurrentLine(std::min(index, static_cast<int>(lines.size()) - 1));
}

void CompliancePathWidget::onClearLines()
{
    // 清空是明确的用户意图：别再被"首次拿到位姿就自动填一行"补回来
    seeded_pose_row_ = true;
    input_->clear();
    parse_timer_->stop();
    parseInput();
}

void CompliancePathWidget::refreshSummary()
{
    const int rows = static_cast<int>(parsed_.size());
    // 圆弧段按真实弧长算（不能拿弦长，否则半径小/扫角大时总长会明显偏小）
    double length = 0.0;
    double arc_length = 0.0;
    int arc_count = 0;
    for (size_t i = 1; i < parsed_.size(); ++i)
    {
        const QVector3D a = to_vec(parsed_[i - 1].position);
        const QVector3D c = to_vec(parsed_[i].position);
        const bool arc = i < parsed_kinds_.size() && parsed_kinds_[i] == 1;
        if (arc)
        {
            const ArcGeom g = arcThrough(a, to_vec(parsed_vias_[i]), c);
            if (g.ok)
            {
                length += g.radius * g.sweep;
                arc_length += g.radius * g.sweep;
                ++arc_count;
                continue;
            }
        }
        length += (c - a).length();
    }

    const int loops = loops_spin_->value();
    const double duration = duration_spin_->value();
    const double total_len = length * static_cast<double>(loops);
    const double v_avg = duration > 1e-9 ? total_len / duration : 0.0;

    QString text;
    // 多组时先说清"现在看的是哪一组"，否则表格换内容会让人以为点丢了
    if (groups_.size() > 1 && active_group_ >= 0 &&
        active_group_ < static_cast<int>(groups_.size()))
    {
        text = QString("组 %1/%2（%3）　|　")
                   .arg(active_group_ + 1)
                   .arg(groups_.size())
                   .arg(groups_[static_cast<size_t>(active_group_)].label);
    }
    text += QString("%1 脚点 → %2 段%3　·　单趟 %4 mm")
                .arg(rows)
                .arg(std::max(0, rows - 1))
                .arg(arc_count > 0 ? QString::fromUtf8("（%1 弧 %2 mm）")
                                         .arg(arc_count)
                                         .arg(arc_length * 1000.0, 0, 'f', 1)
                                   : QString())
                .arg(length * 1000.0, 0, 'f', 1);
    if (loops > 1)
    {
        text += QString::fromUtf8("　·　%1 圈 = %2 mm")
                    .arg(loops)
                    .arg(total_len * 1000.0, 0, 'f', 1);
    }
    text += QString::fromUtf8("　·　%1 s → %2 mm/s")
                .arg(duration, 0, 'f', 1)
                .arg(v_avg * 1000.0, 0, 'f', 1);
    QString suffix;
    if (rows < 2) suffix += QString::fromUtf8("　　← 至少需要 2 个脚点");
    if (bad_lines_ > 0)
    {
        suffix += QString::fromUtf8("　　← %1 处有问题").arg(bad_lines_);
        if (!first_error_.isEmpty()) suffix += QString("（%1）").arg(first_error_);
    }
    if (!suffix.isEmpty())
    {
        suffix = QString("<span style=\"color:#E53935;font-weight:600;\">%1</span>")
                     .arg(suffix);
    }
    summary_label_->setText(text + suffix);
    setHintRole(summary_label_, "hint");
}

void CompliancePathWidget::onSend()
{
    if (!node_)
    {
        setStatus("面板尚未初始化（ROS 节点为空）。", "#c62828");
        return;
    }
    // 文本可能刚改过还没刷新，下发前再解析一次保证一致
    parse_timer_->stop();
    parseInput();

    const bool have_group = !groups_.empty() && active_group_ >= 0 &&
                            active_group_ < static_cast<int>(groups_.size());
    const QString group_label = have_group
                                    ? groups_[static_cast<size_t>(active_group_)].label
                                    : QString();

    // 只校验要下发的那一组：别的组写坏了不该拦住这一组
    if (have_group)
    {
        const auto& group = groups_[static_cast<size_t>(active_group_)];
        if (!group.errors.isEmpty())
        {
            setStatus(QString("下发取消：「%1」有 %2 处解析错误（%3）。")
                          .arg(group_label)
                          .arg(group.errors.size())
                          .arg(group.errors.first()),
                      "#c62828");
            return;
        }
    }
    if (parsed_.size() < 2)
    {
        setStatus(have_group ? QString("「%1」至少需要 2 个脚点（现在 %2 个）。")
                                   .arg(group_label)
                                   .arg(parsed_.size())
                             : QString("至少需要 2 个脚点。"),
                  "#c62828");
        return;
    }

    arms_ros2_control_msgs::msg::CompliancePath msg;
    msg.header.frame_id = frame_edit_->text().trimmed().toStdString();
    if (msg.header.frame_id.empty()) msg.header.frame_id = "base_link";

    for (const auto& pose : parsed_)
    {
        msg.points.push_back(pose.position.x);
        msg.points.push_back(pose.position.y);
        msg.points.push_back(pose.position.z);
        msg.points.push_back(pose.orientation.x);
        msg.points.push_back(pose.orientation.y);
        msg.points.push_back(pose.orientation.z);
        msg.points.push_back(pose.orientation.w);
    }

    // 段类型 + 圆弧 via 点：kinds 与端点一一对应（都是 0 也得发，
    // 否则控制器会把整个 kinds 当"缺省"处理 —— 结果一样，但显式更清楚）。
    msg.kinds.assign(parsed_.size(), 0);
    for (size_t k = 1; k < parsed_.size(); ++k)
    {
        if (k >= parsed_kinds_.size() || parsed_kinds_[k] != 1) continue;
        if (k >= parsed_vias_.size()) continue;
        msg.kinds[k] = 1;
        msg.via.push_back(parsed_vias_[k].x);
        msg.via.push_back(parsed_vias_[k].y);
        msg.via.push_back(parsed_vias_[k].z);
    }

    const bool has_arc =
        std::find(parsed_kinds_.begin(), parsed_kinds_.end(), 1) != parsed_kinds_.end();
    const bool smooth =
        has_arc && arc_smooth_check_ != nullptr && arc_smooth_check_->isChecked();

    // 折线模式（blend_radius = 0）：每段独立加减速，角点停到 0。
    // 「圆弧间不停车」→ 发「圆角」框的值（非 0）：控制器改走整条一条梯形曲线，
    // 相切的圆弧接缝不再停在原地；接缝切向不连续时控制器会自动退回停车模式。
    const double blend_mm = blend_spin_ != nullptr ? blend_spin_->value() : 1.0;
    msg.blend_radius = smooth ? blend_mm * 1.0e-3 : 0.0;
    msg.speed = 0.0;          // 0 = 用控制器名义值，再由 duration 等比缩放
    msg.accel = 0.0;
    msg.lat_accel = 0.0;
    msg.closed = false;
    msg.loops = static_cast<uint32_t>(std::max(1, loops_spin_->value()));
    msg.duration = duration_spin_->value();

    if (smooth && msg.loops > 1)
    {
        setStatus("下发取消：「圆弧间不停车」是整条一条梯形曲线，开链多圈会在"
                  "换向处瞬移回起点。请把圈数设为 1，或取消勾选该选项。",
                  "#c62828");
        return;
    }

    const std::string side = sideName();
    const QString side_cn = side == "left" ? "左臂" : "右臂";

    // 优先走 Action（goal → feedback → result，可取消）；不可用时退回话题。
    // 控制器的 Action 和话题都只在 StateCompliance::enter() 里建、exit() 里拆，
    // 所以「不在 COMPLIANCE」在两条通道上都能当场判出来。
    const bool use_action = path_action_client_ && path_action_client_->action_server_is_ready();
    auto& pub = side == "left" ? path_pub_left_ : path_pub_right_;
    if (!use_action && pub && pub->get_subscription_count() == 0)
    {
        setStatus(QString("下发取消：/compliance_send_path action 不可用，"
                          "/%1_compliance_path 也没有订阅者 —— "
                          "控制器不在 COMPLIANCE 状态（HOLD / HOME 下不接收轨迹）。"
                          "先按 FSM 切到 COMPLIANCE 再下发。")
                      .arg(side.c_str()),
                  "#c62828");
        return;
    }
    if (!use_action && !pub)
    {
        setStatus("下发取消：轨迹发布器还没建好（面板未初始化）。", "#c62828");
        return;
    }

    const auto answer = QMessageBox::question(
        this, "确认下发轨迹",
        QString("%1：%2\n%3 个脚点 / %4 圈 / 总时长 %5 s\n通道：%6\n\n"
                "下发后手臂会立刻从当前位姿直线入段到第一个脚点并开始运动。\n"
                "请确认工作空间内无人、无遮挡，且已把 compliance_task_selection "
                "全设为 0。\n\n确定下发？")
            .arg(side_cn)
            .arg(have_group ? QString("路径「%1」").arg(group_label) : QString("折线"))
            .arg(parsed_.size())
            .arg(msg.loops)
            .arg(msg.duration, 0, 'f', 2)
            .arg(use_action ? QString("/compliance_send_path action（有进度反馈、可取消）")
                            : QString("/%1_compliance_path 话题（无回执）").arg(side.c_str())),
        QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
    if (answer != QMessageBox::Yes) return;

    if (use_action)
    {
        PathAction::Goal goal;
        goal.arm = side;
        goal.path = msg;

        // Action 回调都在 ROS 线程里跑：Qt 控件只能在 Qt 线程碰，
        // 所以统一 QMetaObject::invokeMethod(..., Qt::QueuedConnection)。
        auto options = rclcpp_action::Client<PathAction>::SendGoalOptions();
        options.goal_response_callback =
            [this, side_cn](const PathGoalHandle::SharedPtr& gh)
            {
                const bool accepted = (gh != nullptr);
                QMetaObject::invokeMethod(
                    this,
                    [this, accepted, side_cn, gh]()
                    {
                        active_path_goal_ = gh;
                        if (!accepted)
                        {
                            setStatus(QString("%1 下发被拒绝：控制器没有接受这个 goal"
                                              "（检查 arm 字段与 COMPLIANCE 状态）")
                                          .arg(side_cn),
                                      "#c62828");
                            return;
                        }
                        setStatus(QString("%1 已受理，等待开始回放…").arg(side_cn), "#FB8C00");
                    },
                    Qt::QueuedConnection);
            };
        options.feedback_callback =
            [this, side_cn](PathGoalHandle::SharedPtr,
                            const std::shared_ptr<const PathAction::Feedback> fb)
            {
                if (!fb) return;
                const QString state = QString::fromStdString(fb->state);
                const double elapsed = fb->elapsed;
                const double total = fb->total;
                const double progress = fb->progress;
                QMetaObject::invokeMethod(
                    this,
                    [this, side_cn, state, elapsed, total, progress]()
                    {
                        if (total > 1e-6)
                        {
                            setStatus(QString("%1 回放中 %2%%：%3 / %4 s")
                                          .arg(side_cn)
                                          .arg(progress * 100.0, 0, 'f', 0)
                                          .arg(elapsed, 0, 'f', 1)
                                          .arg(total, 0, 'f', 1),
                                      "#2196F3");
                        }
                        else
                        {
                            setStatus(QString("%1 %2…").arg(side_cn, state), "#2196F3");
                        }
                    },
                    Qt::QueuedConnection);
            };
        options.result_callback =
            [this, side_cn](const PathGoalHandle::WrappedResult& wrapped)
            {
                const bool ok = wrapped.result && wrapped.result->success;
                const QString state = wrapped.result
                                          ? QString::fromStdString(wrapped.result->state)
                                          : QStringLiteral("unknown");
                const QString text = wrapped.result
                                         ? QString::fromStdString(wrapped.result->message)
                                         : QString();
                const double elapsed = wrapped.result ? wrapped.result->elapsed : 0.0;
                const int code = static_cast<int>(wrapped.code);
                QMetaObject::invokeMethod(
                    this,
                    [this, ok, state, text, elapsed, code, side_cn]()
                    {
                        active_path_goal_.reset();
                        // code: 4 = SUCCEEDED, 5 = CANCELED, 6 = ABORTED
                        if (ok && code == 4)
                        {
                            setStatus(QString("%1 轨迹完成：%2（用时 %3 s）")
                                          .arg(side_cn, text)
                                          .arg(elapsed, 0, 'f', 1),
                                      "#43A047");
                            return;
                        }
                        const char* color = (code == 5) ? "#FB8C00" : "#c62828";
                        setStatus(QString("%1 轨迹未完成（%2）：%3")
                                      .arg(side_cn, state, text),
                                  color);
                    },
                    Qt::QueuedConnection);
            };

        setStatus(QString("已通过 /compliance_send_path 请求下发 %1…").arg(side_cn), "#FB8C00");
        (void)path_action_client_->async_send_goal(goal, options);
        return;
    }

    pub->publish(msg);

    setStatus(
        QString("已发送 %1%2：%3 个脚点 / %4 圈 / 总时长 %5 s，等待控制器确认…")
            .arg(side_cn)
            .arg(have_group ? QString("「%1」").arg(group_label) : QString())
            .arg(parsed_.size())
            .arg(msg.loops)
            .arg(msg.duration, 0, 'f', 2),
        "#FB8C00");
}

void CompliancePathWidget::onApplySettings()
{
    if (!path_settings_client_)
    {
        setStatus("轨迹设置服务 client 未建好（面板未初始化）。", "#c62828");
        return;
    }
    if (!path_settings_client_->service_is_ready())
    {
        setStatus("轨迹设置下发取消：/compliance_path_settings 服务不可用 —— "
                  "控制器不在 COMPLIANCE 状态（服务与 /<arm>_compliance_path 同生命周期）。",
                  "#c62828");
        return;
    }

    auto request =
        std::make_shared<arms_ros2_control_msgs::srv::SetCompliancePathSettings::Request>();
    // 面板按当前选中的手臂下发（不是 both）：左右臂可以各自一套。
    request->arm = sideName();
    request->frame_id = frame_edit_->text().trimmed().toStdString();
    request->speed = 0.0;        // 面板不给速度，按控制器名义值
    request->accel = 0.0;
    request->lat_accel = 0.0;
    request->duration = duration_spin_->value();
    request->loops = static_cast<uint32_t>(std::max(1, loops_spin_->value()));

    setStatus("正在写入轨迹设置…", "#FB8C00");
    (void)path_settings_client_->async_send_request(
        request,
        [this](rclcpp::Client<
               arms_ros2_control_msgs::srv::SetCompliancePathSettings>::SharedFuture future)
        {
            const bool ok = future.get()->success;
            const QString text = QString::fromStdString(future.get()->message);
            QMetaObject::invokeMethod(
                this,
                [this, ok, text]()
                {
                    setStatus(text, ok ? "#43A047" : "#c62828");
                },
                Qt::QueuedConnection);
        });
}

void CompliancePathWidget::onStop()
{
    if (!node_) return;
    // 先取消在飞的 Action goal：控制器会在下一周期 cancelPath，
    // 结果走 cancelled 分支，面板不会一直挂着“回放中”。
    if (active_path_goal_ && path_action_client_)
    {
        (void)path_action_client_->async_cancel_goal(active_path_goal_);
        active_path_goal_.reset();
    }
    const bool is_left = sideName() == "left";
    geometry_msgs::msg::Pose pose;
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        const bool have = is_left ? have_pose_left_ : have_pose_right_;
        if (!have)
        {
            setStatus("拿不到当前位姿，无法停止；请改用 FSM 切回 HOLD(2)。", "#E53935");
            return;
        }
        pose = is_left ? pose_left_.pose : pose_right_.pose;
    }
    // 单点目标会抢占路径（StateCompliance: updateTargetFromPose + cancelPath），
    // 目标 = 当前实测位姿 → 就地保持。
    auto& pub = is_left ? single_pub_left_ : single_pub_right_;
    for (int i = 0; i < 3; ++i) pub->publish(pose);   // 订阅端是 SensorDataQoS，多播几次
    setStatus("已取消路径，目标保持在当前位姿。", "#FB8C00");
}

// ─────────────────────────────────────────────────────────────────────────
// 宿主面板的标签页工厂（与 makePayloadWidget 同一套约定：定义在独立 .cpp）
// ─────────────────────────────────────────────────────────────────────────
QWidget* ComplianceForcePanel::makePathWidget()
{
    auto* page = new QWidget(this);
    auto* layout = new QVBoxLayout(page);
    layout->setContentsMargins(2, 2, 2, 2);
    layout->setSpacing(4);

    auto* hint = new QLabel(
        "折线轨迹：每行一个脚点，走直线；每个中间点减速到 0 再转向。"
        "总时长由控制器反解速度/加速度（时长越长 → 加速度按平方下降 → 角点偏差越小）。",
        page);
    hint->setWordWrap(true);
    setHintRole(hint, "hint");
    layout->addWidget(hint);

    path_widget_ = new CompliancePathWidget(page);
    layout->addWidget(path_widget_, 1);
    return page;
}

}  // namespace arms_rviz_control_plugin
