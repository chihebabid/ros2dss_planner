#ifndef ROS2DSS_PLANNER_GUI_PANELS_H
#define ROS2DSS_PLANNER_GUI_PANELS_H

#include <map>
#include <optional>
#include <QComboBox>
#include <QLabel>
#include <QTableWidget>
#include "backend.h"
#include "theme.h"

namespace gui {
    // Main figures of the plan and of the mission
    class KpiBar : public QWidget {
        Q_OBJECT

    public:
        explicit KpiBar(QWidget *parent = nullptr);
        void set(const QString &key, const QString &value, const QString &tip = "");
        void setOptimal(std::optional<bool> optimal, bool loops);
        void clear();

    private:
        std::map<QString, QLabel *> m_values;
    };

    // State of the robots, one row per robot
    class FleetTable : public QTableWidget {
        Q_OBJECT

    public:
        explicit FleetTable(std::shared_ptr<const System> system, bool live, QWidget *parent = nullptr);
        void setHealth(size_t robot, const Health &health);
        void setMarking(size_t robot, const QVector<uint> &tokens);

    private:
        std::shared_ptr<const System> m_system;
        bool m_live;
    };

    // Places of the robots on the ground: their poses, where they are and where they go
    class MiniMap : public QWidget {
        Q_OBJECT

    public:
        explicit MiniMap(std::shared_ptr<const System> system, QWidget *parent = nullptr);
        void setPose(size_t robot, const Pose &pose, bool known);
        void setTarget(size_t robot, const Pose *target);
        [[nodiscard]] bool useful() const;

    protected:
        void paintEvent(QPaintEvent *event) override;

    private:
        std::shared_ptr<const System> m_system;
        std::vector<std::optional<Pose>> m_poses, m_targets;
    };

    class EventLog : public QWidget {
        Q_OBJECT

    public:
        explicit EventLog(QWidget *parent = nullptr);
        void add(LogKind kind, const QString &robot, const QString &text);

    private:
        void filter(int row);

        QTableWidget *m_table;
        QComboBox *m_kind;
    };
}
#endif
