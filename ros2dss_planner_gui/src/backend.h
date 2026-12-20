#ifndef ROS2DSS_PLANNER_GUI_BACKEND_H
#define ROS2DSS_PLANNER_GUI_BACKEND_H

#include <memory>
#include <QObject>
#include <QStringList>
#include <QThreadPool>
#include <QVector>
#include "model.h"

namespace gui {
    enum class LogKind { Info, Started, Completed, Failed, Recovery, Learned, Warning };

    struct Health {
        bool node {false}, perform {false};
        QStringList missing; // Action servers of its transitions that are not available
        bool operator==(const Health &) const = default;
    };

    /*
     * What executes the missions: the nodes of ROS, or the sandbox. Everything is called and emitted in the thread of the
     * interface.
     */
    class Backend : public QObject {
        Q_OBJECT

    public:
        using QObject::QObject;

        [[nodiscard]] virtual bool live() const = 0;
        [[nodiscard]] virtual bool missionActive() const = 0;
        // Planning, or transitions performed by hand
        [[nodiscard]] virtual bool busy() const = 0;

        virtual void start() = 0; // Once the signals are connected
        virtual void plan(const Mission &mission) = 0;
        virtual void execute(const Mission &mission) = 0;
        virtual void cancel() = 0;
        virtual void setMarking(size_t robot, size_t place, uint32_t tokens) = 0;
        // Performs a transition with robots, then updates their markings if fire. recover: brings back the robot instead
        virtual void perform(const std::vector<size_t> &robots, const std::string &transition, bool recover, bool fire) = 0;

    signals:
        void planned(const gui::PlanInfo &info);
        void planningChanged(bool planning);
        // A mission begins, or is over with this message (empty: completed)
        void missionStarted(bool own, uint laps);
        void missionEnded(bool success, const QString &message);
        // previous: the plan replaced and why, if it is a replanning
        void executionChanged(const gui::Execution &execution, bool new_plan, const gui::Execution &previous, const QString &reason);
        // Of the plan being executed; optimal: nothing if it is not known
        void planDetails(qulonglong explored, std::optional<bool> optimal);
        void maxReplans(uint count);
        void progressed(size_t robot, double progress);
        void transitionActive(size_t robot, const QString &transition, bool active); // Performed by hand
        void transitionFired(const std::vector<size_t> &robots, const QString &transition);
        void markingChanged(size_t robot, const QVector<uint> &tokens);
        void healthChanged(size_t robot, const gui::Health &health);
        void coordinatorChanged(bool available);
        void moved(size_t robot, const gui::Pose &pose, bool known);
        void durationLearned(size_t robot, const QString &transition, double duration);
        void logged(gui::LogKind kind, const QString &robot, const QString &text);
        void stateChanged(); // missionActive() or busy()
    };

    // Everything that uses Spot runs here, one task at a time: it is not thread-safe
    QThreadPool &spotPool();
}
#endif
