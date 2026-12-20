#include <cmath>
#include <QContextMenuEvent>
#include <QGraphicsItem>
#include <QGraphicsSceneMouseEvent>
#include <QPainter>
#include <QSettings>
#include <QVariantAnimation>
#include <QWheelEvent>
#include "net_layout.h"
#include "net_view.h"

namespace gui {
    namespace {
        constexpr double radius {19}, box_width {16}, box_height {36};

        QFont small() {
            QFont font {QApplication::font()};
            font.setPixelSize(11);
            return font;
        }
    }

    class ArcItem : public QGraphicsItem {
    public:
        ArcItem(NetView *view, NodeItem *from, NodeItem *to, const uint32_t weight, const bool both) : m_view(view), m_from(from), m_to(to), m_weight(weight), m_both(both) {
            setZValue(-1);
            setAcceptedMouseButtons(Qt::NoButton);
        }
        void adjust();
        [[nodiscard]] const QPainterPath &path() const { return m_path; }
        [[nodiscard]] bool links(const NodeItem *from, const NodeItem *to) const {
            return (m_from == from && m_to == to) || (m_both && m_from == to && m_to == from);
        }
        [[nodiscard]] QPainterPath pathFrom(const NodeItem *from) const { return from == m_from ? m_path : m_path.toReversed(); }
        [[nodiscard]] QRectF boundingRect() const override { return m_path.boundingRect().adjusted(-12, -12, 12, 12); }
        void paint(QPainter *painter, const QStyleOptionGraphicsItem *, QWidget *) override {
            painter->setRenderHint(QPainter::Antialiasing);
            painter->setPen(QPen(m_view->m_theme.text2, 1.2));
            painter->drawPath(m_path);
            const auto head {[&](const double at, const double before) {
                const QPointF tip {m_path.pointAtPercent(at)}, back {m_path.pointAtPercent(before)};
                const double angle {std::atan2(tip.y() - back.y(), tip.x() - back.x())};
                QPolygonF polygon {tip};
                for (const double side: {-0.4, 0.4}) polygon << tip - QPointF(9 * std::cos(angle + side), 9 * std::sin(angle + side));
                painter->setBrush(m_view->m_theme.text2);
                painter->setPen(Qt::NoPen);
                painter->drawPolygon(polygon);
            }};
            const double near {std::min(0.5, 8 / std::max(1., m_path.length()))};
            head(1, 1 - near);
            if (m_both) head(0, near);
            if (m_weight > 1) {
                painter->setFont(small());
                painter->setPen(m_view->m_theme.text);
                painter->drawText(m_path.pointAtPercent(0.5) + QPointF(4, -4), QString::number(m_weight));
            }
        }

    private:
        NetView *m_view;
        NodeItem *m_from, *m_to;
        uint32_t m_weight;
        bool m_both;
        QPainterPath m_path;
    };

    class NodeItem : public QGraphicsItem {
    public:
        NodeItem(NetView *view, QString name, const bool place, const size_t index, const QColor &sync)
            : m_view(view), m_name(std::move(name)), m_place(place), m_index(index), m_sync(sync) {
            setFlags(ItemIsMovable | ItemSendsGeometryChanges);
            setCursor(Qt::PointingHandCursor);
            setToolTip(place ? m_name : sync.isValid() ? QObject::tr("%1 (synchronisation)").arg(m_name) : m_name);
        }
        std::vector<ArcItem *> arcs;
        uint tokens {};
        bool ready {false}, waiting {false}, active {false}, highlighted {false};

        [[nodiscard]] const QString &name() const { return m_name; }
        void setSync(const QColor &color) { m_sync = color; }
        // Where the line to target leaves the node
        [[nodiscard]] QPointF border(const QPointF &target) const {
            const QPointF d {target - pos()};
            const double length {std::hypot(d.x(), d.y())};
            if (length < 1) return pos();
            if (m_place) return pos() + d / length * (radius + 1);
            const double scale {std::min(std::abs(d.x()) > 1e-6 ? (box_width / 2 + 1) / std::abs(d.x()) : INFINITY,
                                         std::abs(d.y()) > 1e-6 ? (box_height / 2 + 1) / std::abs(d.y()) : INFINITY)};
            return pos() + d * std::min(1., scale);
        }
        [[nodiscard]] QRectF boundingRect() const override {
            const double half {std::max(34., QFontMetricsF(small()).horizontalAdvance(m_name) / 2 + 4)};
            return {-half, -32, 2 * half, 70};
        }
        [[nodiscard]] QPainterPath shape() const override {
            QPainterPath path;
            if (m_place) path.addEllipse(QPointF(0, 0), radius + 2, radius + 2);
            else path.addRect(-box_width / 2 - 5, -box_height / 2 - 3, box_width + 10, box_height + 6);
            return path;
        }

        void paint(QPainter *painter, const QStyleOptionGraphicsItem *, QWidget *) override {
            const Theme &theme {m_view->m_theme};
            painter->setRenderHint(QPainter::Antialiasing);
            if (m_place) {
                painter->setPen(QPen(tokens ? theme.accent : theme.text2, tokens ? 2 : 1.3));
                painter->setBrush(tokens ? theme.mix(theme.accent, 0.12) : theme.surface);
                painter->drawEllipse(QPointF(0, 0), radius, radius);
                painter->setBrush(theme.text);
                painter->setPen(Qt::NoPen);
                if (tokens <= 4) {
                    static const std::vector<std::vector<QPointF>> spots {{}, {{0, 0}}, {{-6, 0}, {6, 0}}, {{0, -6}, {-6, 5}, {6, 5}}, {{-6, -6}, {6, -6}, {-6, 6}, {6, 6}}};
                    for (const auto &p: spots[tokens]) painter->drawEllipse(p, tokens == 1 ? 5 : 4, tokens == 1 ? 5 : 4);
                } else {
                    QFont font {small()};
                    font.setPixelSize(13);
                    font.setBold(true);
                    painter->setFont(font);
                    painter->setPen(theme.text);
                    painter->drawText(QRectF(-radius, -radius, 2 * radius, 2 * radius), Qt::AlignCenter, QString::number(tokens));
                }
            } else {
                const QRectF box {-box_width / 2, -box_height / 2, box_width, box_height};
                if (ready || active) {
                    QColor glow {active ? theme.accent : theme.good};
                    const double strength {active ? 0.25 + 0.35 * (0.5 + 0.5 * std::sin(m_view->m_phase)) : 0.25};
                    for (const double size: {7., 4.}) {
                        glow.setAlphaF(static_cast<float>(strength));
                        painter->setPen(Qt::NoPen);
                        painter->setBrush(glow);
                        painter->drawRoundedRect(box.adjusted(-size, -size, size, size), size, size);
                    }
                }
                const QColor edge {active ? theme.accent : ready || waiting ? theme.good : theme.text2};
                painter->setPen(QPen(edge, active || ready || highlighted ? 2 : 1.3, waiting && !active && !ready ? Qt::DashLine : Qt::SolidLine));
                painter->setBrush(active ? theme.mix(theme.accent, 0.5) : theme.mix(theme.text2, 0.2));
                painter->drawRoundedRect(box, 2, 2);
                if (m_sync.isValid()) { // Same badge in the nets of all its robots
                    painter->setPen(QPen(theme.surface, 1.5));
                    painter->setBrush(m_sync);
                    painter->drawEllipse(QPointF(box_width / 2, -box_height / 2), 6, 6);
                }
                if (highlighted) {
                    painter->setPen(QPen(theme.text, 1.2, Qt::DotLine));
                    painter->setBrush(Qt::NoBrush);
                    painter->drawRoundedRect(box.adjusted(-9, -9, 9, 9), 5, 5);
                }
            }
            painter->setFont(small());
            const QRectF label {boundingRect().x(), (m_place ? radius : box_height / 2) + 2, boundingRect().width(), 16};
            const double width {QFontMetricsF(small()).horizontalAdvance(m_name)};
            painter->setPen(Qt::NoPen); // An arc may pass behind
            painter->setBrush(theme.surface);
            painter->drawRect(QRectF(-width / 2 - 1, label.y() + 1, width + 2, 14));
            painter->setPen(theme.text);
            painter->drawText(label, Qt::AlignHCenter | Qt::AlignTop, m_name);
        }

    protected:
        QVariant itemChange(const GraphicsItemChange change, const QVariant &value) override {
            if (change == ItemPositionHasChanged) for (auto *arc: arcs) arc->adjust();
            return QGraphicsItem::itemChange(change, value);
        }
        void mousePressEvent(QGraphicsSceneMouseEvent *event) override {
            m_press = event->screenPos();
            m_moved = false;
            QGraphicsItem::mousePressEvent(event);
        }
        void mouseMoveEvent(QGraphicsSceneMouseEvent *event) override {
            if (!m_moved && (event->screenPos() - m_press).manhattanLength() < 5) return; // A click, not a move
            m_moved = true;
            QGraphicsItem::mouseMoveEvent(event);
        }
        void mouseReleaseEvent(QGraphicsSceneMouseEvent *event) override {
            QGraphicsItem::mouseReleaseEvent(event);
            if (event->button() != Qt::LeftButton) return;
            if (m_moved) m_view->savePositions();
            else if (!m_place) emit m_view->transitionClicked(m_name);
        }
        void contextMenuEvent(QGraphicsSceneContextMenuEvent *event) override {
            if (m_place) emit m_view->placeMenu(m_index, event->screenPos());
            else emit m_view->transitionMenu(m_name, event->screenPos());
        }

    private:
        NetView *m_view;
        QString m_name;
        bool m_place, m_moved {false};
        size_t m_index;
        QColor m_sync;
        QPoint m_press;
    };

    void ArcItem::adjust() {
        prepareGeometryChange();
        const QPointF a {m_from->pos()}, b {m_to->pos()}, d {b - a};
        const double length {std::hypot(d.x(), d.y())};
        // Towards the left, and the long ones: around the nodes in between
        const double bend {d.x() < -10 ? 0.22 : std::abs(d.x()) > 160 ? 0.12 : 0};
        const QPointF middle {(a + b) / 2 + QPointF(d.y(), -d.x()) * bend};
        m_path = length < 1 ? QPainterPath(a) : QPainterPath(m_from->border(middle));
        if (length >= 1) m_path.quadTo(middle, m_to->border(middle));
    }

    NetView::NetView(const Robot &robot, const SyncIndex &syncs, QWidget *parent) : QGraphicsView(parent), m_robot(robot), m_syncs(syncs), m_theme(Theme::current()) {
        setScene(new QGraphicsScene(this));
        setFrameShape(QFrame::NoFrame);
        setDragMode(ScrollHandDrag);
        setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        setMinimumHeight(140);
        const auto &module {robot.module};
        const auto layout {layoutNet(module)};
        QSettings settings;
        settings.beginGroup("layout/" + QString::fromStdString(robot.model_file).replace('/', '|'));
        const auto add {[&](const std::string &name, const bool place, const size_t index, const Point &point, std::vector<NodeItem *> &list) {
            const auto sync {place || !module.transitions()[index].sync ? syncs.end() : syncs.find(name)};
            auto *item {new NodeItem(this, QString::fromStdString(name), place, index, sync == syncs.end() ? QColor() : m_theme.entity(sync->second))};
            scene()->addItem(item);
            item->setPos(settings.value((place ? "p/" : "t/") + QString::fromStdString(name), QPointF(point.x, point.y)).toPointF());
            list.push_back(item);
        }};
        for (size_t p {}; p < module.places().size(); ++p) add(module.places()[p], true, p, layout.places[p], m_places);
        for (size_t t {}; t < module.transitions().size(); ++t) add(module.transitions()[t].name, false, t, layout.transitions[t], m_transitions);
        for (size_t t {}; t < module.transitions().size(); ++t) {
            const auto &transition {module.transitions()[t]};
            const auto link {[&](NodeItem *from, NodeItem *to, const uint32_t weight, const bool both) {
                auto *arc {new ArcItem(this, from, to, weight, both)};
                scene()->addItem(arc);
                from->arcs.push_back(arc);
                to->arcs.push_back(arc);
                m_arcs.push_back(arc);
                arc->adjust();
            }};
            const auto weightIn {[](const auto &arcs, const size_t place) {
                const auto it {std::find_if(arcs.begin(), arcs.end(), [place](const auto &a) { return a.first == place; })};
                return it == arcs.end() ? 0u : it->second;
            }};
            for (const auto &[p, weight]: transition.inputs) link(m_places[p], m_transitions[t], weight, weightIn(transition.outputs, p) == weight);
            for (const auto &[p, weight]: transition.outputs) if (weightIn(transition.inputs, p) != weight) link(m_transitions[t], m_places[p], weight, false);
        }
        m_marking.resize(static_cast<int>(module.places().size()));
        connect(&m_pulse, &QTimer::timeout, this, [this] {
            m_phase += 0.25;
            for (auto *item: m_transitions) if (item->active) item->update();
        });
    }

    void NetView::savePositions() const {
        QSettings settings;
        settings.beginGroup("layout/" + QString::fromStdString(m_robot.model_file).replace('/', '|'));
        for (const auto *item: m_places) settings.setValue("p/" + item->name(), item->pos());
        for (const auto *item: m_transitions) settings.setValue("t/" + item->name(), item->pos());
    }

    void NetView::setMarking(const QVector<uint> &tokens) {
        m_marking = tokens;
        for (size_t p {}; p < m_places.size(); ++p) {
            m_places[p]->tokens = tokens.value(static_cast<int>(p));
            m_places[p]->update();
        }
    }

    bool NetView::enabled(const std::string &transition) const {
        const auto *t {m_robot.module.findTransition(transition)};
        return t && std::all_of(t->inputs.begin(), t->inputs.end(), [this](const auto &i) { return m_marking.value(static_cast<int>(i.first)) >= i.second; });
    }

    void NetView::setEnabled(const std::set<std::string> &ready, const std::set<std::string> &waiting) {
        for (auto *item: m_transitions) {
            item->ready = ready.contains(item->name().toStdString());
            item->waiting = waiting.contains(item->name().toStdString());
            item->update();
        }
    }

    void NetView::setActive(const std::set<std::string> &transitions) {
        for (auto *item: m_transitions) {
            item->active = transitions.contains(item->name().toStdString());
            item->update();
        }
        if (transitions.empty()) m_pulse.stop();
        else if (!m_pulse.isActive()) m_pulse.start(50);
    }

    void NetView::highlight(const std::string &transition) {
        for (auto *item: m_transitions) {
            item->highlighted = item->name().toStdString() == transition;
            item->update();
        }
    }

    void NetView::animate(const std::string &transition) {
        const auto it {std::find_if(m_transitions.begin(), m_transitions.end(), [&](const auto *i) { return i->name().toStdString() == transition; })};
        if (it == m_transitions.end() || !isVisible()) return;
        const auto &t {m_robot.module.transitions()[static_cast<size_t>(it - m_transitions.begin())]};
        const auto fly {[this](const NodeItem *from, const NodeItem *to, const int delay) {
            const auto arc {std::find_if(m_arcs.begin(), m_arcs.end(), [&](const ArcItem *a) { return a->links(from, to); })};
            if (arc == m_arcs.end()) return;
            auto *dot {scene()->addEllipse(-5, -5, 10, 10, QPen(m_theme.surface, 1.5), m_theme.accent)};
            dot->setZValue(5);
            dot->setVisible(false);
            auto *animation {new QVariantAnimation(this)};
            animation->setDuration(350);
            animation->setStartValue(0.);
            animation->setEndValue(1.);
            connect(animation, &QVariantAnimation::valueChanged, this, [dot, path = (*arc)->pathFrom(from)](const QVariant &value) {
                dot->setVisible(true);
                dot->setPos(path.pointAtPercent(value.toDouble()));
            });
            connect(animation, &QVariantAnimation::finished, this, [dot] { delete dot; });
            QTimer::singleShot(delay, animation, [animation] { animation->start(QAbstractAnimation::DeleteWhenStopped); });
        }};
        for (const auto &[p, _]: t.inputs) fly(m_places[p], *it, 0);
        for (const auto &[p, _]: t.outputs) fly(*it, m_places[p], 350);
    }

    void NetView::refresh() {
        m_theme = Theme::current();
        for (size_t t {}; t < m_transitions.size(); ++t) {
            const auto &transition {m_robot.module.transitions()[t]};
            if (const auto it {m_syncs.find(transition.name)}; transition.sync && it != m_syncs.end()) m_transitions[t]->setSync(m_theme.entity(it->second));
        }
        scene()->update();
        viewport()->update();
    }

    void NetView::fit() {
        m_fitted = true;
        QRectF rect; // Of the net itself: the tokens being moved do not count
        for (const auto *item: m_places) rect |= item->sceneBoundingRect();
        for (const auto *item: m_transitions) rect |= item->sceneBoundingRect();
        for (const auto *item: m_arcs) rect |= item->sceneBoundingRect();
        rect.adjust(-8, -8, 8, 8);
        scene()->setSceneRect(rect.adjusted(-200, -200, 200, 200));
        fitInView(rect, Qt::KeepAspectRatio);
        if (transform().m11() > 1.25) { // Small nets are not magnified too much
            resetTransform();
            scale(1.25, 1.25);
            centerOn(rect.center());
        }
    }

    void NetView::resizeEvent(QResizeEvent *event) {
        QGraphicsView::resizeEvent(event);
        if (m_fitted) fit();
    }

    void NetView::showEvent(QShowEvent *event) {
        QGraphicsView::showEvent(event);
        if (m_fitted) fit();
    }

    void NetView::wheelEvent(QWheelEvent *event) {
        m_fitted = false;
        const double factor {event->angleDelta().y() > 0 ? 1.15 : 1 / 1.15};
        if (const double next {transform().m11() * factor}; next < 0.2 || next > 5) return;
        setTransformationAnchor(AnchorUnderMouse);
        scale(factor, factor);
    }

    void NetView::drawBackground(QPainter *painter, const QRectF &rect) { painter->fillRect(rect, m_theme.surface); }
}
