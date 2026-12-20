#ifndef ROS2DSS_PLANNER_GUI_GANTT_H
#define ROS2DSS_PLANNER_GUI_GANTT_H

#include <QGraphicsScene>
#include <QGraphicsView>
#include "theme.h"

namespace gui {
    class StepItem;

    // Schedule of a plan: a lane per robot, a bar per step, linked between the lanes of a synchronisation
    class GanttScene : public QGraphicsScene {
        Q_OBJECT

    public:
        GanttScene(const PlanData &plan, const std::vector<std::string> &robots, const SyncIndex &syncs, const Theme &theme,
                   double width, double height, QObject *parent); // height: 0 to leave the lanes as high as they like
        void setStates(const std::vector<StepState> &states);
        void setProgress(const std::string &robot, double progress);
        void showPredecessors(size_t step, bool shown);
        // Keeps the names of the robots visible when the view is scrolled
        void setHeaderPosition(double x);
        [[nodiscard]] const Theme &theme() const { return m_theme; }

    signals:
        void stepClicked(size_t step);
        void stepMenu(size_t step, QPoint position);

    private:
        friend class StepItem;
        [[nodiscard]] double x(double time) const { return m_left + time * m_scale; }

        PlanData m_plan;
        Theme m_theme;
        double m_left {}, m_scale {1};
        std::vector<StepItem *> m_items;
        std::map<std::string, double> m_progress;
        QGraphicsItem *m_header {nullptr};
        std::vector<QGraphicsItem *> m_arrows;
    };

    class GanttView : public QGraphicsView {
        Q_OBJECT

    public:
        GanttView(std::vector<std::string> robots, SyncIndex syncs, QWidget *parent = nullptr);
        void setPlan(const PlanData &plan); // Nothing is started
        void setExecution(const Execution &execution);
        void setProgress(const std::string &robot, double progress);
        void clearPlan();
        [[nodiscard]] const Execution &execution() const { return m_execution; }
        void zoom(double factor); // 0: fits in the window
        // SVG or PDF, according to the extension. @throws std::runtime_error
        void exportTo(const QString &file) const;
        void refresh();
        // For the plans replaced
        [[nodiscard]] GanttView *emptyCopy() const { return new GanttView(m_robots, m_syncs); }

    signals:
        void stepClicked(size_t step);
        void stepMenu(size_t step, QPoint position);

    protected:
        void resizeEvent(QResizeEvent *event) override;
        void wheelEvent(QWheelEvent *event) override;
        void scrollContentsBy(int dx, int dy) override;
        void drawBackground(QPainter *painter, const QRectF &rect) override;

    private:
        std::vector<std::string> m_robots;
        SyncIndex m_syncs;
        Execution m_execution;
        GanttScene *m_scene {nullptr};
        QGraphicsScene m_empty;
        double m_zoom {1};
    };
}
#endif
