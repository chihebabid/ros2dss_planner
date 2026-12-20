#ifndef ROS2DSS_PLANNER_GUI_MAIN_WINDOW_H
#define ROS2DSS_PLANNER_GUI_MAIN_WINDOW_H

#include <QMainWindow>
#include <QSplitter>
#include <QStackedWidget>
#include <QTabWidget>
#include "composer.h"
#include "gantt.h"
#include "net_view.h"
#include "panels.h"

namespace gui {
    class SandboxBackend;

    class MainWindow : public QMainWindow {
        Q_OBJECT

    public:
        explicit MainWindow(bool live);
        ~MainWindow() override;
        bool open(const QString &file);
        void loadMission(const QString &file);
        [[nodiscard]] Backend *backend() const { return m_backend.get(); }
        [[nodiscard]] Composer *composer() const { return m_composer; }
        [[nodiscard]] GanttView *schedule() const { return m_gantt; }
        void startPlan();
        void startMission();

    protected:
        void closeEvent(QCloseEvent *event) override;
        void changeEvent(QEvent *event) override;

    private:
        void createActions();
        void connectBackend();
        void setLive(bool live);
        bool confirmStop(const QString &question); // False if the user keeps the mission
        void updateActions();
        void updateEnabled();
        void updateActive();
        void showPlan(const PlanData &plan, std::optional<bool> optimal);
        void closePreviousPlans();
        void transitionClicked(size_t robot, const QString &transition);
        void transitionMenu(size_t robot, const QString &transition, QPoint position);
        void placeMenu(size_t robot, size_t place, QPoint position);
        void performDialog(size_t robot, const QString &transition, bool recover);
        void stepMenu(size_t step, QPoint position);
        void focusStep(size_t step);
        void exportSchedule();

        bool m_live;
        std::shared_ptr<const System> m_system;
        std::unique_ptr<Backend> m_backend;
        SandboxBackend *m_sandbox {nullptr}; // m_backend, if it is one

        Composer *m_composer;
        KpiBar *m_kpi;
        QTabWidget *m_plans, *m_nets;
        GanttView *m_gantt {nullptr};
        std::vector<NetView *> m_net_views;
        QSplitter *m_center;
        QWidget *m_fleet_content {nullptr};
        FleetTable *m_fleet {nullptr};
        MiniMap *m_map {nullptr};
        QWidget *m_fleet_host;
        EventLog *m_log;
        QLabel *m_status;
        QAction *m_plan, *m_execute, *m_cancel, *m_live_action, *m_sandbox_action, *m_play, *m_step, *m_reset, *m_export, *m_save;
        QToolBar *m_sandbox_bar;

        std::optional<PlanInfo> m_preview;
        std::vector<std::set<std::string>> m_by_hand; // Transitions being performed by hand, for each robot
        bool m_coordinator {false}, m_planning {false};
        uint m_laps {}, m_max_replans {}, m_replans {};
        int m_plan_count {};
    };
}
#endif
