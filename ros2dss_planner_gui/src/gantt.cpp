#include <cmath>
#include <stdexcept>
#include <QFileInfo>
#include <QGraphicsItem>
#include <QGraphicsSceneMouseEvent>
#include <QPainter>
#include <QPdfWriter>
#include <QScrollBar>
#include <QSvgGenerator>
#include <QWheelEvent>
#include "gantt.h"

namespace gui {
    namespace {
        constexpr double top {46}, min_lane {26}, max_lane {46}, accent_width {5};

        QFont sized(const double pixels, const bool bold = false) {
            QFont font {QApplication::font()};
            font.setPixelSize(static_cast<int>(pixels));
            font.setBold(bold);
            return font;
        }

        // 1, 2 or 5 times a power of 10, the marks being at least 60 pixels apart
        double tickStep(const double scale) {
            const double wanted {60 / scale}, power {std::pow(10, std::floor(std::log10(wanted)))};
            for (const double f: {1., 2., 5.}) if (f * power >= wanted) return f * power;
            return 10 * power;
        }
    }

    // A step, in all its lanes
    class StepItem : public QGraphicsItem {
    public:
        StepItem(GanttScene *scene, const size_t id, std::vector<double> rows, const double bar_height, const QColor &sync, const std::vector<std::string> &order)
            : m_scene(scene), m_id(id), m_rows(std::move(rows)), m_bar(bar_height), m_sync(sync) {
            const auto &step {m_scene->m_plan.steps[id]};
            m_x = m_scene->x(step.start);
            m_width = std::max(6., step.duration * m_scene->m_scale - 2); // 2 pixels between two bars
            setAcceptHoverEvents(true);
            setCursor(Qt::PointingHandCursor);
            QStringList robots;
            for (const auto &r: order) if (std::find(step.robots.begin(), step.robots.end(), r) != step.robots.end()) robots << QString::fromStdString(r);
            m_tip = QObject::tr("<b>%1</b> [%2]<br>%3 s → %4 s (%5 s)").arg(QString::fromStdString(step.transition).toHtmlEscaped(), robots.join(", ").toHtmlEscaped())
                .arg(step.start, 0, 'f', 1).arg(step.start + step.duration, 0, 'f', 1).arg(step.duration, 0, 'f', 1);
            if (step.robots.size() > 1) m_tip += QObject::tr("<br>Synchronisation");
            if (step.loop) m_tip += QObject::tr("<br>Repeated in the loop");
            if (!step.predecessors.empty()) {
                QStringList names;
                for (const auto p: step.predecessors) names << QString::fromStdString(m_scene->m_plan.steps[p].transition).toHtmlEscaped();
                m_tip += QObject::tr("<br>After: %1").arg(names.join(", "));
            }
            setState(StepState::Pending);
        }

        void setState(const StepState state) {
            m_state = state;
            setToolTip(m_tip + "<br>" + QObject::tr(toString(state)));
            update();
        }
        void setProgress(const double progress) {
            m_progress = progress;
            update();
        }
        [[nodiscard]] StepState state() const { return m_state; }
        [[nodiscard]] QPointF start(const double y) const { return {m_x, nearest(y)}; }
        [[nodiscard]] QPointF end(const double y) const { return {m_x + m_width, nearest(y)}; }
        [[nodiscard]] double middle() const { return m_rows.front() + m_bar / 2; }

        [[nodiscard]] QRectF boundingRect() const override {
            return {m_x - 2, m_rows.front() - 2, m_width + 4, m_rows.back() - m_rows.front() + m_bar + 4};
        }
        [[nodiscard]] QPainterPath shape() const override {
            QPainterPath path;
            for (const double y: m_rows) path.addRect(m_x, y, m_width, m_bar);
            if (m_rows.size() > 1) path.addRect(m_x, m_rows.front(), accent_width, m_rows.back() - m_rows.front());
            return path;
        }

        void paint(QPainter *painter, const QStyleOptionGraphicsItem *, QWidget *) override {
            const Theme &theme {m_scene->theme()};
            const QColor color {theme.of(m_state)};
            painter->setRenderHint(QPainter::Antialiasing);
            if (m_rows.size() > 1) { // The bridge between the lanes
                painter->fillRect(QRectF(m_x, m_rows.front() + 4, accent_width, m_rows.back() - m_rows.front() + m_bar - 8), m_sync);
            }
            for (const double y: m_rows) {
                const QRectF bar {m_x, y, m_width, m_bar};
                QPainterPath outline;
                outline.addRoundedRect(bar, 4, 4);
                painter->fillPath(outline, theme.mix(color, m_state == StepState::Pending ? 0.28 : 0.22));
                if (m_state == StepState::Running || m_state == StepState::Recovering) {
                    painter->save();
                    painter->setClipPath(outline);
                    painter->fillRect(QRectF(m_x, y, m_width * m_progress, m_bar), theme.mix(color, 0.5));
                    painter->restore();
                }
                if (m_rows.size() > 1) {
                    painter->save();
                    painter->setClipPath(outline);
                    painter->fillRect(QRectF(m_x, y, accent_width, m_bar), m_sync);
                    painter->restore();
                }
                QPen pen {color, m_state == StepState::Running ? 2. : 1.2};
                if (m_state == StepState::Interrupted) pen.setStyle(Qt::DashLine);
                painter->setPen(pen);
                painter->drawPath(outline);
                const double margin {m_rows.size() > 1 ? accent_width + 4 : 5};
                const QRectF room {bar.adjusted(margin, 0, -3, 0)};
                painter->setFont(sized(11));
                painter->setPen(theme.text);
                const QString sign {glyph(m_state)}, name {QString::fromStdString(m_scene->m_plan.steps[m_id].transition)};
                QString text {sign.isEmpty() ? name : sign + " " + name};
                const QFontMetricsF metrics {painter->font()};
                if (metrics.horizontalAdvance(text) > room.width()) text = metrics.elidedText(text, Qt::ElideRight, room.width());
                if (text.size() < 4 && text != name) text = sign; // Too narrow: the tooltip gives the name
                if (metrics.horizontalAdvance(text) <= room.width() + 1) painter->drawText(room, Qt::AlignVCenter | Qt::AlignLeft, text);
            }
        }

    protected:
        void hoverEnterEvent(QGraphicsSceneHoverEvent *) override { m_scene->showPredecessors(m_id, true); }
        void hoverLeaveEvent(QGraphicsSceneHoverEvent *) override { m_scene->showPredecessors(m_id, false); }
        void mousePressEvent(QGraphicsSceneMouseEvent *event) override {
            if (event->button() == Qt::LeftButton) emit m_scene->stepClicked(m_id);
        }
        void contextMenuEvent(QGraphicsSceneContextMenuEvent *event) override { emit m_scene->stepMenu(m_id, event->screenPos()); }

    private:
        // Middle of the bar that is the nearest to y
        [[nodiscard]] double nearest(const double y) const {
            return *std::min_element(m_rows.begin(), m_rows.end(), [this, y](const double a, const double b) {
                return std::abs(a + m_bar / 2 - y) < std::abs(b + m_bar / 2 - y);
            }) + m_bar / 2;
        }

        GanttScene *m_scene;
        size_t m_id;
        std::vector<double> m_rows; // Top of its bars
        double m_bar; // Their height
        QColor m_sync;
        double m_x {}, m_width {}, m_progress {};
        StepState m_state {};
        QString m_tip;
    };

    GanttScene::GanttScene(const PlanData &plan, const std::vector<std::string> &robots, const SyncIndex &syncs, const Theme &theme,
                           const double width, const double height, QObject *parent) : QGraphicsScene(parent), m_plan(plan), m_theme(theme) {
        const auto text {[this](const QString &t, const double x, const double y, const QColor &color, const double size = 11, const bool bold = false) {
            auto *item {addSimpleText(t, sized(size, bold))};
            item->setBrush(color);
            item->setPos(x, y);
            return item;
        }};
        double header {70};
        for (const auto &r: robots) header = std::max(header, QFontMetricsF(sized(12, true)).horizontalAdvance(QString::fromStdString(r)) + 24);
        m_left = header + 8;
        double end {plan.makespan};
        for (const auto &s: plan.steps) end = std::max(end, s.start + s.duration);
        end = std::max(end, 0.1);
        m_scale = std::max(1., width - m_left - 24) / end;
        // Legend: on several lines if it is too wide
        std::vector<std::pair<QGraphicsRectItem *, QGraphicsSimpleTextItem *>> legend;
        std::vector<QPointF> legend_at;
        double legend_width {};
        {
            QPointF at {m_left, 0};
            for (const auto state: {StepState::Pending, StepState::Running, StepState::Completed, StepState::Failed, StepState::Recovering, StepState::Interrupted}) {
                auto *box {addRect(0, 0, 12, 12, QPen(theme.of(state), 1.2, state == StepState::Interrupted ? Qt::DashLine : Qt::SolidLine), theme.mix(theme.of(state), 0.25))};
                const QString sign {glyph(state)};
                auto *label {text((sign.isEmpty() ? "" : sign + " ") + tr(toString(state)), 0, 0, theme.text2)};
                const double w {17 + label->boundingRect().width()};
                if (at.x() > m_left && at.x() + w > std::max(width, x(end))) at = {m_left, at.y() + 18};
                legend.emplace_back(box, label);
                legend_at.push_back(at);
                legend_width = std::max(legend_width, at.x() + w);
                at.rx() += w + 17;
            }
        }
        const double legend_height {legend_at.back().y() + 34};
        // The lanes share the height, as far as they remain readable
        const double lanes {static_cast<double>(std::max<size_t>(robots.size(), 1))};
        const double lane_height {height > 0 ? std::clamp(std::floor((height - top - legend_height) / lanes), min_lane, max_lane) : max_lane};
        const double bar_height {std::round(lane_height * 0.61)};
        const double bottom {top + lane_height * static_cast<double>(robots.size())};
        for (size_t i {}; i < legend.size(); ++i) {
            legend[i].first->setPos(legend_at[i].x(), bottom + 12 + legend_at[i].y());
            legend[i].second->setPos(legend_at[i].x() + 17, bottom + 10 + legend_at[i].y());
        }

        std::map<std::string, size_t> lane;
        for (size_t r {}; r < robots.size(); ++r) {
            lane[robots[r]] = r;
            const double y {top + lane_height * static_cast<double>(r)};
            addRect(0, y + 2, x(end) + 16, lane_height - 4, Qt::NoPen, theme.lane)->setZValue(-10);
        }
        // Time
        const double step {tickStep(m_scale)};
        for (int i {}; i * step <= end + 1e-9; ++i) {
            const double t {i * step};
            addLine(x(t), top, x(t), bottom, QPen(theme.grid, 1))->setZValue(-8);
            auto *label {text(QString::number(t, 'g', 6) + " s", 0, top - 17, theme.text2)};
            label->setX(x(t) - label->boundingRect().width() / 2);
        }
        // Loop: from its first step, in each lane
        double loop_start {INFINITY};
        for (const auto &r: robots) {
            double from {INFINITY}, to {};
            for (const auto &s: plan.steps) {
                if (!s.loop || std::find(s.robots.begin(), s.robots.end(), r) == s.robots.end()) continue;
                from = std::min(from, s.start);
                to = std::max(to, s.start + s.duration);
            }
            if (from > to) continue;
            loop_start = std::min(loop_start, from);
            const double y {top + lane_height * static_cast<double>(lane[r]) + 2};
            QColor shade {theme.accent};
            shade.setAlphaF(0.12f);
            addRect(x(from) - 1, y, (to - from) * m_scale, lane_height - 4, Qt::NoPen, shade)->setZValue(-9);
            addLine(x(from) - 1, y, x(from) - 1, y + lane_height - 4, QPen(theme.accent, 1, Qt::DashLine))->setZValue(-7);
        }
        const double bracket {22};
        if (std::isfinite(loop_start)) {
            const auto span {[&](const double from, const double to, const QString &label, const QColor &color) {
                addLine(x(from), bracket, x(to) - 2, bracket, QPen(color, 2));
                auto *item {text(label, x(from), bracket - 18, theme.text, 11, true)};
                return item;
            }};
            if (loop_start > 0) {
                auto *once {span(0, loop_start, tr("Once"), theme.neutral)};
                if (once->boundingRect().width() > loop_start * m_scale - 4) once->setVisible(false);
            }
            const QString period {QString::number(plan.period, 'f', 1)};
            auto *label {span(loop_start, end, tr("↻ Repeated: period %1 s, first lap ends at %2 s").arg(period).arg(plan.makespan, 0, 'f', 1), theme.accent)};
            if (label->x() + label->boundingRect().width() > x(end) + 16) label->setX(std::max(0., x(end) + 16 - label->boundingRect().width()));
        } else {
            auto *label {text(tr("Makespan %1 s").arg(plan.makespan, 0, 'f', 1), 0, bracket - 18, theme.text, 11, true)};
            label->setX(x(end) - label->boundingRect().width());
            addLine(x(plan.makespan), bracket - 2, x(plan.makespan), bottom, QPen(theme.text2, 1, Qt::DashLine))->setZValue(-7);
        }
        // Steps
        for (size_t i {}; i < plan.steps.size(); ++i) {
            std::vector<double> rows;
            for (const auto &r: plan.steps[i].robots) {
                if (const auto it {lane.find(r)}; it != lane.end()) rows.push_back(top + lane_height * static_cast<double>(it->second) + (lane_height - bar_height) / 2);
            }
            if (rows.empty()) rows.push_back(top); // Robot that is not in the file
            std::sort(rows.begin(), rows.end());
            const auto sync {syncs.find(plan.steps[i].transition)};
            auto *item {new StepItem(this, i, rows, bar_height, theme.entity(sync == syncs.end() ? SIZE_MAX : sync->second), robots)};
            addItem(item);
            m_items.push_back(item);
        }
        // Names of the robots, above the bars when the view is scrolled
        auto *group {new QGraphicsRectItem(0, top - 2, header, bottom - top + 4)};
        group->setPen(Qt::NoPen);
        group->setBrush(theme.surface);
        group->setZValue(20);
        addItem(group);
        for (size_t r {}; r < robots.size(); ++r) {
            const double y {top + lane_height * static_cast<double>(r)};
            auto *back {new QGraphicsRectItem(0, y + 2, header, lane_height - 4, group)};
            back->setPen(Qt::NoPen);
            back->setBrush(theme.lane);
            auto *name {new QGraphicsSimpleTextItem(QString::fromStdString(robots[r]), group)};
            name->setFont(sized(12, true));
            name->setBrush(theme.text);
            name->setPos(10, y + (lane_height - name->boundingRect().height()) / 2);
        }
        m_header = group;
        setSceneRect(0, 0, std::max(x(end) + 16, legend_width), bottom + legend_height);
    }

    void GanttScene::setStates(const std::vector<StepState> &states) {
        for (size_t i {}; i < std::min(states.size(), m_items.size()); ++i) {
            if (states[i] == m_items[i]->state()) continue;
            if (states[i] == StepState::Running || states[i] == StepState::Recovering) {
                for (const auto &r: m_plan.steps[i].robots) m_progress[r] = 0;
                m_items[i]->setProgress(0);
            }
            m_items[i]->setState(states[i]);
        }
    }

    void GanttScene::setProgress(const std::string &robot, const double progress) {
        m_progress[robot] = progress;
        for (size_t i {}; i < m_items.size(); ++i) {
            if (m_items[i]->state() != StepState::Running && m_items[i]->state() != StepState::Recovering) continue;
            const auto &robots {m_plan.steps[i].robots};
            if (std::find(robots.begin(), robots.end(), robot) == robots.end()) continue;
            double least {1};
            for (const auto &r: robots) least = std::min(least, m_progress[r]);
            m_items[i]->setProgress(least);
        }
    }

    void GanttScene::setHeaderPosition(const double position) {
        if (m_header) m_header->setX(std::max(0., position));
    }

    void GanttScene::showPredecessors(const size_t step, const bool shown) {
        for (auto *item: m_arrows) {
            removeItem(item);
            delete item;
        }
        m_arrows.clear();
        for (auto *item: m_items) item->setOpacity(1);
        if (!shown || m_plan.steps[step].predecessors.empty()) return;
        for (auto *item: m_items) item->setOpacity(0.45);
        m_items[step]->setOpacity(1);
        for (const auto p: m_plan.steps[step].predecessors) {
            if (p >= m_items.size()) continue;
            m_items[p]->setOpacity(1);
            const QPointF to {m_items[step]->start(m_items[p]->middle())}, from {m_items[p]->end(to.y())};
            QPainterPath path {from};
            const double bend {std::max(18., (to.x() - from.x()) / 2)};
            path.cubicTo(from + QPointF(bend, 0), to - QPointF(bend, 0), to - QPointF(5, 0));
            auto *line {addPath(path, QPen(m_theme.text, 1.6))};
            auto *head {addPolygon(QPolygonF({to, to + QPointF(-8, -4.5), to + QPointF(-8, 4.5)}), Qt::NoPen, m_theme.text)};
            for (QGraphicsItem *item: {static_cast<QGraphicsItem *>(line), static_cast<QGraphicsItem *>(head)}) {
                item->setZValue(10);
                item->setAcceptedMouseButtons(Qt::NoButton);
                m_arrows.push_back(item);
            }
        }
    }

    GanttView::GanttView(std::vector<std::string> robots, SyncIndex syncs, QWidget *parent)
        : QGraphicsView(parent), m_robots(std::move(robots)), m_syncs(std::move(syncs)) {
        setAlignment(Qt::AlignLeft | Qt::AlignTop);
        setFrameShape(QFrame::NoFrame);
        setMinimumHeight(160);
        setScene(&m_empty);
    }

    void GanttView::setPlan(const PlanData &plan) { setExecution({plan, std::vector(plan.steps.size(), StepState::Pending), 0, 0}); }

    void GanttView::setExecution(const Execution &execution) {
        const bool same {m_scene && m_execution.plan == execution.plan};
        m_execution = execution;
        if (same) m_scene->setStates(execution.states);
        else refresh();
    }

    void GanttView::clearPlan() {
        m_execution = {};
        refresh();
    }

    void GanttView::setProgress(const std::string &robot, const double progress) {
        if (m_scene) m_scene->setProgress(robot, progress);
    }

    void GanttView::refresh() {
        auto *old {m_scene};
        m_scene = nullptr;
        if (!m_execution.plan.steps.empty()) {
            m_scene = new GanttScene(m_execution.plan, m_robots, m_syncs, Theme::current(), (viewport()->width() - 4) * m_zoom,
                                     viewport()->height() - 2, this);
            m_scene->setStates(m_execution.states);
            connect(m_scene, &GanttScene::stepClicked, this, &GanttView::stepClicked);
            connect(m_scene, &GanttScene::stepMenu, this, &GanttView::stepMenu, Qt::QueuedConnection);
        }
        setScene(m_scene ? m_scene : &m_empty); // Without scene, the message would not be drawn
        if (old) old->deleteLater();
        scrollContentsBy(0, 0);
        viewport()->update();
    }

    void GanttView::zoom(const double factor) {
        m_zoom = factor > 0 ? std::clamp(m_zoom * factor, 1., 40.) : 1;
        refresh();
    }

    void GanttView::resizeEvent(QResizeEvent *event) {
        QGraphicsView::resizeEvent(event);
        if (event->size() != event->oldSize() && m_scene) refresh();
    }

    void GanttView::wheelEvent(QWheelEvent *event) {
        if (!(event->modifiers() & Qt::ControlModifier)) return QGraphicsView::wheelEvent(event);
        const double ratio {horizontalScrollBar()->maximum() ? static_cast<double>(horizontalScrollBar()->value()) / horizontalScrollBar()->maximum() : 0};
        zoom(event->angleDelta().y() > 0 ? 1.2 : 1 / 1.2);
        horizontalScrollBar()->setValue(static_cast<int>(ratio * horizontalScrollBar()->maximum()));
    }

    void GanttView::scrollContentsBy(const int dx, const int dy) {
        QGraphicsView::scrollContentsBy(dx, dy);
        if (m_scene) m_scene->setHeaderPosition(mapToScene(0, 0).x());
    }

    void GanttView::drawBackground(QPainter *painter, const QRectF &rect) {
        const auto theme {Theme::current()};
        painter->fillRect(rect, theme.surface);
        if (m_scene) return;
        painter->setPen(theme.text2);
        painter->resetTransform();
        painter->drawText(viewport()->rect(), Qt::AlignCenter, tr("The schedule appears here: describe a mission, then \"Plan\" or \"Execute\""));
    }

    void GanttView::exportTo(const QString &file) const {
        if (m_execution.plan.steps.empty()) throw std::runtime_error("there is no plan to export");
        // Drawn again for white paper, with a width that keeps the names readable
        GanttScene scene {m_execution.plan, m_robots, m_syncs, Theme::light(), std::max(900., 4. * viewport()->width() / 5), 0, nullptr};
        scene.setStates(m_execution.states);
        const QSizeF size {scene.sceneRect().size()};
        QPainter painter;
        if (QFileInfo(file).suffix().toLower() == "svg") {
            QSvgGenerator svg;
            svg.setFileName(file);
            svg.setSize(size.toSize());
            svg.setViewBox(QRectF(QPointF(0, 0), size));
            svg.setTitle("ros2dss_planner");
            if (!painter.begin(&svg)) throw std::runtime_error("cannot write " + file.toStdString());
            scene.render(&painter, QRectF(QPointF(0, 0), size), scene.sceneRect());
            painter.end();
        } else {
            QPdfWriter pdf {file};
            pdf.setResolution(288);
            pdf.setPageSize(QPageSize(size * 0.75, QPageSize::Point, "", QPageSize::ExactMatch)); // 96 pixels per inch
            pdf.setPageMargins(QMarginsF(0, 0, 0, 0));
            if (!painter.begin(&pdf)) throw std::runtime_error("cannot write " + file.toStdString());
            scene.render(&painter, QRectF(0, 0, pdf.width(), pdf.height()), scene.sceneRect());
            painter.end();
        }
        if (!QFileInfo::exists(file) || QFileInfo(file).size() == 0) throw std::runtime_error("cannot write " + file.toStdString());
    }
}
