#ifndef ROS2DSS_PLANNER_GUI_COMPOSER_H
#define ROS2DSS_PLANNER_GUI_COMPOSER_H

#include <memory>
#include <QComboBox>
#include <QCompleter>
#include <QFrame>
#include <QLabel>
#include <QLineEdit>
#include <QSpinBox>
#include <QStandardItemModel>
#include <QTimer>
#include <QVBoxLayout>
#include "backend.h"

namespace gui {
    // Text with a completion of the names of places and transitions, word by word
    class ExpressionEdit : public QLineEdit {
        Q_OBJECT

    public:
        explicit ExpressionEdit(QWidget *parent = nullptr);
        // In a formula, transitions are allowed and some names must be quoted
        void setNames(const dss::RobotModule &module, bool formula);

    protected:
        void keyPressEvent(QKeyEvent *event) override;

    private:
        [[nodiscard]] QString word() const; // Before the cursor
        void suggest(bool all);

        QCompleter m_completer;
        QStandardItemModel m_names;
    };

    // A goal of a robot
    class GoalEditor : public QFrame {
        Q_OBJECT

    public:
        GoalEditor(std::shared_ptr<const System> system, const GoalRow &row, QWidget *parent);
        [[nodiscard]] GoalRow row() const;
        [[nodiscard]] bool valid() const { return m_valid; }

    signals:
        void changed();
        void removed();

    private:
        void validate();
        void showCheck(const Check &check);

        std::shared_ptr<const System> m_system;
        QComboBox *m_robot, *m_type;
        ExpressionEdit *m_expression;
        QLabel *m_message;
        QTimer m_delay;
        uint m_version {}; // Of the text: the answer to an older one is ignored
        bool m_valid {false};
    };

    // The goals of a mission, checked while they are typed
    class Composer : public QWidget {
        Q_OBJECT

    public:
        explicit Composer(QWidget *parent = nullptr);
        void setSystem(std::shared_ptr<const System> system);
        [[nodiscard]] Mission mission() const;
        void setMission(const Mission &mission);
        [[nodiscard]] bool valid() const;
        void addGoal(const GoalRow &row);

    signals:
        void changed();

    private:
        void removeGoals();

        std::shared_ptr<const System> m_system;
        QVBoxLayout *m_list;
        std::vector<GoalEditor *> m_rows;
        QSpinBox *m_laps;
    };
}
#endif
