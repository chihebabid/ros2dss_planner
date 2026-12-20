#ifndef ROS2DSS_PLANNER_GUI_NET_VIEW_H
#define ROS2DSS_PLANNER_GUI_NET_VIEW_H

#include <set>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QTimer>
#include <QVector>
#include "theme.h"

namespace gui {
    class NodeItem;
    class ArcItem;

    // The Petri net of a robot, with its current marking
    class NetView : public QGraphicsView {
        Q_OBJECT

    public:
        NetView(const Robot &robot, const SyncIndex &syncs, QWidget *parent = nullptr);

        void setMarking(const QVector<uint> &tokens);
        [[nodiscard]] const QVector<uint> &marking() const { return m_marking; }
        // Enabled in this marking
        [[nodiscard]] bool enabled(const std::string &transition) const;
        // Transitions that the robot and the others can fire, and the ones waiting for another robot
        void setEnabled(const std::set<std::string> &ready, const std::set<std::string> &waiting);
        void setActive(const std::set<std::string> &transitions);
        void highlight(const std::string &transition);
        // Moves tokens along the arcs of a transition that has just been fired
        void animate(const std::string &transition);
        void refresh(); // After a change of the colours
        void fit();

    signals:
        void transitionClicked(const QString &transition);
        void transitionMenu(const QString &transition, QPoint position);
        void placeMenu(size_t place, QPoint position);

    protected:
        void resizeEvent(QResizeEvent *event) override;
        void showEvent(QShowEvent *event) override;
        void wheelEvent(QWheelEvent *event) override;
        void drawBackground(QPainter *painter, const QRectF &rect) override;

    private:
        friend class NodeItem;
        friend class ArcItem;
        void savePositions() const;

        const Robot &m_robot;
        SyncIndex m_syncs;
        Theme m_theme;
        QVector<uint> m_marking;
        std::vector<NodeItem *> m_places, m_transitions;
        std::vector<ArcItem *> m_arcs;
        QTimer m_pulse;
        double m_phase {};
        bool m_fitted {true};
    };
}
#endif
