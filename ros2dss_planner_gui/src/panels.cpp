#include <cmath>
#include <QDateTime>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QPainter>
#include <QPushButton>
#include <QScrollBar>
#include <QVBoxLayout>
#include "panels.h"

namespace gui {
    KpiBar::KpiBar(QWidget *parent) : QWidget(parent) {
        auto *layout {new QHBoxLayout(this)};
        layout->setContentsMargins(8, 4, 8, 4);
        layout->setSpacing(22);
        const std::vector<std::pair<QString, QString>> items {
            {"makespan", tr("Makespan")}, {"period", tr("Period")}, {"optimal", tr("Optimality")}, {"explored", tr("Explored states")},
            {"time", tr("Planning time")}, {"lap", tr("Lap")}, {"replans", tr("Replans")}};
        for (const auto &[key, title]: items) {
            auto *box {new QVBoxLayout};
            box->setSpacing(0);
            auto *label {new QLabel(title)};
            label->setForegroundRole(QPalette::PlaceholderText);
            auto *value {new QLabel("–")};
            QFont font {value->font()};
            font.setPointSizeF(font.pointSizeF() * 1.25);
            font.setBold(true);
            value->setFont(font);
            box->addWidget(label);
            box->addWidget(value);
            layout->addLayout(box);
            m_values[key] = value;
        }
        layout->addStretch();
    }

    void KpiBar::set(const QString &key, const QString &value, const QString &tip) {
        auto *label {m_values.at(key)};
        label->setText(value);
        label->setToolTip(tip);
    }

    void KpiBar::setOptimal(const std::optional<bool> optimal, const bool loops) {
        if (!optimal) set("optimal", "–", tr("Known for the plans asked with \"Plan\""));
        else if (*optimal) set("optimal", tr("<span style='color:#0aac23'>✓</span> Proven minimal"), loops ? tr("No plan has a shorter period") : tr("No plan is shorter"));
        else set("optimal", tr("Best found"), tr("Not proven minimal within optimization_time"));
    }

    void KpiBar::clear() {
        for (const auto &[key, label]: m_values) if (key != "replans") set(key, "–");
    }

    FleetTable::FleetTable(std::shared_ptr<const System> system, const bool live, QWidget *parent)
        : QTableWidget(static_cast<int>(system->robots.size()), 3, parent), m_system(std::move(system)), m_live(live) {
        setHorizontalHeaderLabels({tr("Robot"), tr("State"), tr("Marking")});
        verticalHeader()->hide();
        horizontalHeader()->setStretchLastSection(true);
        horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
        horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
        setEditTriggers(NoEditTriggers);
        setSelectionMode(NoSelection);
        setFocusPolicy(Qt::NoFocus);
        setFrameShape(QFrame::NoFrame);
        setShowGrid(false);
        setWordWrap(true);
        for (int r {}; r < rowCount(); ++r) {
            for (int c {}; c < 3; ++c) setItem(r, c, new QTableWidgetItem);
            item(r, 0)->setText(QString::fromStdString(m_system->robots[static_cast<size_t>(r)].name));
            item(r, 2)->setText("–");
        }
    }

    void FleetTable::setHealth(const size_t robot, const Health &health) {
        auto *cell {item(static_cast<int>(robot), 1)};
        const auto theme {Theme::current()};
        const bool up {health.node && health.perform};
        if (!m_live) cell->setText(tr("sandbox"));
        else if (!up) cell->setText(health.node || health.perform ? tr("✕ starting") : tr("✕ offline"));
        else if (!health.missing.isEmpty()) cell->setText(tr("⚠ no ") + health.missing.join(", "));
        else cell->setText(tr("✓ connected"));
        cell->setForeground(!m_live ? theme.text2 : !up ? theme.critical : theme.text);
        cell->setToolTip(!m_live ? "" : tr("robot_node: %1\naction perform: %2\nmissing action servers: %3")
            .arg(health.node ? tr("yes") : tr("no"), health.perform ? tr("yes") : tr("no"), health.missing.isEmpty() ? tr("none") : health.missing.join(", ")));
    }

    void FleetTable::setMarking(const size_t robot, const QVector<uint> &tokens) {
        QStringList places;
        const auto &names {m_system->robots[robot].module.places()};
        for (int p {}; p < tokens.size(); ++p) {
            if (tokens[p]) places << QString::fromStdString(names[static_cast<size_t>(p)]) + (tokens[p] > 1 ? QString(" ×%1").arg(tokens[p]) : "");
        }
        item(static_cast<int>(robot), 2)->setText(places.join(", "));
        item(static_cast<int>(robot), 2)->setToolTip(places.join("\n"));
        resizeRowToContents(static_cast<int>(robot));
    }

    MiniMap::MiniMap(std::shared_ptr<const System> system, QWidget *parent) : QWidget(parent), m_system(std::move(system)),
        m_poses(m_system->robots.size()), m_targets(m_system->robots.size()) {
        setMinimumSize(220, 180);
    }

    bool MiniMap::useful() const {
        return std::any_of(m_system->robots.begin(), m_system->robots.end(), [](const Robot &r) { return r.navigation && !r.navigation->poses.empty(); });
    }

    void MiniMap::setPose(const size_t robot, const Pose &pose, const bool known) {
        m_poses[robot] = known ? std::optional(pose) : std::nullopt;
        update();
    }

    void MiniMap::setTarget(const size_t robot, const Pose *target) {
        m_targets[robot] = target ? std::optional(*target) : std::nullopt;
        update();
    }

    void MiniMap::paintEvent(QPaintEvent *) {
        const auto theme {Theme::current()};
        QPainter painter {this};
        painter.setRenderHint(QPainter::Antialiasing);
        painter.fillRect(rect(), theme.surface);
        QRectF area;
        const auto extend {[&area](const Pose &p) {
            const QRectF point {p.x - 0.01, p.y - 0.01, 0.02, 0.02};
            area = area.isNull() ? point : area.united(point);
        }};
        for (const auto &r: m_system->robots) if (r.navigation) for (const auto &[_, p]: r.navigation->poses) extend(p);
        for (const auto &p: m_poses) if (p) extend(*p);
        if (area.isNull()) return;
        area.adjust(-0.7, -0.7, 0.7, 0.7);
        const QRectF room {QRectF(rect()).adjusted(34, 14, -34, -14)};
        const double scale {std::min(room.width() / area.width(), room.height() / area.height())};
        const auto at {[&](const double x, const double y) { // y upwards
            return room.center() + QPointF((x - area.center().x()) * scale, -(y - area.center().y()) * scale);
        }};
        double step {1};
        while (step * scale < 24) step *= step == 1 || step == 10 || step == 100 ? 5 : 2;
        painter.setPen(QPen(theme.grid, 1));
        for (double x {std::ceil(area.left() / step) * step}; x <= area.right(); x += step) painter.drawLine(at(x, area.top()), at(x, area.bottom()));
        for (double y {std::ceil(area.top() / step) * step}; y <= area.bottom(); y += step) painter.drawLine(at(area.left(), y), at(area.right(), y));
        QFont font {painter.font()};
        font.setPixelSize(10);
        painter.setFont(font);
        painter.setPen(theme.text2);
        painter.drawText(rect().adjusted(6, 0, -6, -3), Qt::AlignBottom | Qt::AlignRight, tr("grid: %1 m").arg(step));
        std::vector<QRectF> labels;
        const auto &robots {m_system->robots};
        for (size_t r {}; r < robots.size(); ++r) {
            if (!robots[r].navigation) continue;
            for (const auto &[name, p]: robots[r].navigation->poses) {
                const QPointF point {at(p.x, p.y)};
                painter.setPen(QPen(theme.entity(r), 1.5));
                painter.setBrush(theme.surface);
                painter.drawEllipse(point, 4, 4);
                painter.setPen(theme.text2);
                // Below the point, under the names that are already there
                const double width {QFontMetricsF(font).horizontalAdvance(QString::fromStdString(name)) + 4};
                QRectF label {point.x() - width / 2, point.y() + 5, width, 12};
                while (std::any_of(labels.begin(), labels.end(), [&label](const QRectF &other) { return other.intersects(label); })) label.translate(0, 12);
                labels.push_back(label);
                painter.drawText(label, Qt::AlignCenter, QString::fromStdString(name));
            }
        }
        for (size_t r {}; r < robots.size(); ++r) {
            if (!m_poses[r]) continue;
            const QPointF point {at(m_poses[r]->x, m_poses[r]->y)};
            if (m_targets[r]) {
                painter.setPen(QPen(theme.entity(r), 1.5, Qt::DashLine));
                painter.drawLine(point, at(m_targets[r]->x, m_targets[r]->y));
            }
            painter.save();
            painter.translate(point);
            painter.rotate(-m_poses[r]->yaw * 180 / M_PI);
            painter.setPen(QPen(theme.surface, 2));
            painter.setBrush(theme.entity(r));
            painter.drawPolygon(QPolygonF({{10, 0}, {-7, 7}, {-4, 0}, {-7, -7}}));
            painter.restore();
            font.setBold(true);
            painter.setFont(font);
            painter.setPen(theme.text);
            painter.drawText(QRectF(point.x() - 60, point.y() - 22, 120, 13), Qt::AlignHCenter, QString::fromStdString(robots[r].name));
            font.setBold(false);
            painter.setFont(font);
        }
    }

    EventLog::EventLog(QWidget *parent) : QWidget(parent) {
        auto *layout {new QVBoxLayout(this)};
        layout->setContentsMargins(6, 4, 6, 4);
        auto *line {new QHBoxLayout};
        m_kind = new QComboBox;
        m_kind->addItems({tr("All events"), tr("Failures and recoveries"), tr("Learned durations")});
        auto *clear {new QPushButton(tr("Clear"))};
        line->addWidget(m_kind);
        line->addStretch();
        line->addWidget(clear);
        m_table = new QTableWidget(0, 3);
        m_table->setHorizontalHeaderLabels({tr("Time"), tr("Robots"), tr("Event")});
        m_table->verticalHeader()->hide();
        m_table->verticalHeader()->setDefaultSectionSize(20);
        m_table->horizontalHeader()->setStretchLastSection(true);
        m_table->setColumnWidth(0, 95);
        m_table->setColumnWidth(1, 130);
        m_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
        m_table->setSelectionBehavior(QAbstractItemView::SelectRows);
        m_table->setShowGrid(false);
        m_table->setFrameShape(QFrame::NoFrame);
        layout->addLayout(line);
        layout->addWidget(m_table);
        connect(clear, &QPushButton::clicked, this, [this] { m_table->setRowCount(0); });
        connect(m_kind, &QComboBox::currentIndexChanged, this, [this] { for (int r {}; r < m_table->rowCount(); ++r) filter(r); });
    }

    void EventLog::filter(const int row) {
        const auto kind {static_cast<LogKind>(m_table->item(row, 0)->data(Qt::UserRole).toInt())};
        const bool shown {m_kind->currentIndex() == 0 || (m_kind->currentIndex() == 1 && (kind == LogKind::Failed || kind == LogKind::Recovery || kind == LogKind::Warning))
                          || (m_kind->currentIndex() == 2 && kind == LogKind::Learned)};
        m_table->setRowHidden(row, !shown);
    }

    void EventLog::add(const LogKind kind, const QString &robot, const QString &text) {
        const auto theme {Theme::current()};
        static const std::map<LogKind, QString> signs {{LogKind::Started, "▶"}, {LogKind::Completed, "✓"}, {LogKind::Failed, "✕"}, {LogKind::Recovery, "↺"},
                                                       {LogKind::Learned, "⏱"}, {LogKind::Warning, "⚠"}, {LogKind::Info, "·"}};
        while (m_table->rowCount() >= 5000) m_table->removeRow(0);
        const bool follow {m_table->verticalScrollBar()->value() == m_table->verticalScrollBar()->maximum()};
        const int row {m_table->rowCount()};
        m_table->insertRow(row);
        auto *time {new QTableWidgetItem(QDateTime::currentDateTime().toString("HH:mm:ss.zzz"))};
        time->setData(Qt::UserRole, static_cast<int>(kind));
        m_table->setItem(row, 0, time);
        m_table->setItem(row, 1, new QTableWidgetItem(robot));
        auto *event {new QTableWidgetItem(signs.at(kind) + " " + text)};
        event->setToolTip(text);
        if (kind == LogKind::Failed) event->setForeground(theme.critical);
        m_table->setItem(row, 2, event);
        filter(row);
        if (follow) m_table->scrollToBottom();
    }
}
