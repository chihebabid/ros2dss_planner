#include <QAbstractItemView>
#include <QCoreApplication>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QPointer>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QToolButton>
#include "composer.h"

namespace gui {
    namespace {
        constexpr int name_role {Qt::UserRole + 1}, inserted_role {Qt::UserRole + 2};
    }

    ExpressionEdit::ExpressionEdit(QWidget *parent) : QLineEdit(parent) {
        m_completer.setModel(&m_names);
        m_completer.setWidget(this);
        m_completer.setCompletionRole(name_role);
        m_completer.setCaseSensitivity(Qt::CaseInsensitive);
        m_completer.setFilterMode(Qt::MatchContains);
        m_completer.setCompletionMode(QCompleter::PopupCompletion);
        connect(&m_completer, qOverload<const QModelIndex &>(&QCompleter::activated), this, [this](const QModelIndex &index) {
            const QString name {index.data(inserted_role).toString()};
            const int start {cursorPosition() - static_cast<int>(word().size())};
            setSelection(start, static_cast<int>(word().size()));
            insert(name);
        });
    }

    void ExpressionEdit::setNames(const dss::RobotModule &module, const bool formula) {
        m_names.clear();
        const auto add {[&](const std::string &name, const QString &kind) {
            auto *item {new QStandardItem(QString::fromStdString(name) + "   " + kind)};
            item->setData(QString::fromStdString(name), name_role);
            item->setData(QString::fromStdString(formula ? quoted(name) : name), inserted_role);
            m_names.appendRow(item);
        }};
        for (const auto &p: module.places()) add(p, tr("place"));
        if (formula) for (const auto &t: module.transitions()) add(t.name, t.sync ? tr("synchronisation") : tr("transition"));
    }

    QString ExpressionEdit::word() const {
        static const QRegularExpression last {"[A-Za-z0-9_]*$"};
        return last.match(text().left(cursorPosition())).captured();
    }

    void ExpressionEdit::suggest(const bool all) {
        const QString prefix {word()};
        if (prefix.isEmpty() && !all) {
            m_completer.popup()->hide();
            return;
        }
        m_completer.setCompletionPrefix(prefix);
        if (!m_completer.completionCount() || (m_completer.completionCount() == 1 && m_completer.currentIndex().data(name_role).toString() == prefix)) {
            m_completer.popup()->hide();
            return;
        }
        m_completer.complete(rect());
        m_completer.popup()->setCurrentIndex(m_completer.completionModel()->index(0, 0));
    }

    void ExpressionEdit::keyPressEvent(QKeyEvent *event) {
        if (m_completer.popup()->isVisible()) {
            switch (event->key()) {
                case Qt::Key_Enter: case Qt::Key_Return: case Qt::Key_Escape: case Qt::Key_Tab: case Qt::Key_Backtab:
                    event->ignore(); // For the list
                    return;
                default: break;
            }
        }
        if (event->key() == Qt::Key_Space && (event->modifiers() & Qt::ControlModifier)) return suggest(true);
        const QString before {text()};
        QLineEdit::keyPressEvent(event);
        if (text() != before) suggest(false);
    }

    GoalEditor::GoalEditor(std::shared_ptr<const System> system, const GoalRow &row, QWidget *parent) : QFrame(parent), m_system(std::move(system)) {
        setFrameShape(StyledPanel);
        auto *layout {new QVBoxLayout(this)};
        layout->setContentsMargins(8, 6, 8, 6);
        layout->setSpacing(4);
        auto *line {new QHBoxLayout};
        m_robot = new QComboBox;
        for (const auto &r: m_system->robots) m_robot->addItem(QString::fromStdString(r.name));
        m_robot->setCurrentIndex(std::max(0, m_system->index(row.robot)));
        m_type = new QComboBox;
        m_type->addItems({tr("Final condition"), tr("Patrol"), tr("LTL formula")});
        m_type->setItemData(0, tr("Holds when the robot stops, at the end of the mission"), Qt::ToolTipRole);
        m_type->setItemData(1, tr("Fulfilled again and again, without ever stopping"), Qt::ToolTipRole);
        m_type->setItemData(2, tr("On the whole behaviour of the robot: places and transitions, G F U W R, without X"), Qt::ToolTipRole);
        if (!dss::ltlAvailable()) m_type->setEnabled(false);
        m_type->setCurrentIndex(static_cast<int>(row.type));
        auto *remove {new QToolButton};
        remove->setText("✕");
        remove->setAutoRaise(true);
        remove->setToolTip(tr("Remove this goal"));
        line->addWidget(m_robot, 1);
        line->addWidget(m_type, 1);
        line->addWidget(remove);
        m_expression = new ExpressionEdit;
        m_expression->setText(QString::fromStdString(row.expression));
        m_expression->setToolTip(tr("Ctrl+Space: all the names"));
        m_message = new QLabel;
        m_message->setWordWrap(true);
        m_message->setTextInteractionFlags(Qt::TextSelectableByMouse);
        QFont font {m_message->font()};
        font.setPointSizeF(font.pointSizeF() * 0.9);
        m_message->setFont(font);
        layout->addLayout(line);
        layout->addWidget(m_expression);
        layout->addWidget(m_message);
        m_delay.setSingleShot(true);
        m_delay.setInterval(150);
        const auto example {[this](const dss::RobotModule &module) {
            const auto &p {module.places()};
            if (p.empty()) return QString();
            const bool formula {m_type->currentIndex() != 0};
            const QString a {QString::fromStdString(formula ? quoted(p.front()) : p.front())}, b {QString::fromStdString(formula ? quoted(p.back()) : p.back())};
            return m_type->currentIndex() == 0 ? QString("%1 && %2 >= 1").arg(a, b) : m_type->currentIndex() == 1 ? QString("%1, %2").arg(a, b) : QString("G F %1 && G !%2").arg(a, b);
        }};
        const auto edited {[this, example] {
            const auto &module {m_system->robots[static_cast<size_t>(m_robot->currentIndex())].module};
            m_expression->setNames(module, m_type->currentIndex() != 0);
            m_expression->setPlaceholderText(example(module));
            validate();
        }};
        connect(m_robot, &QComboBox::currentIndexChanged, this, edited);
        connect(m_type, &QComboBox::currentIndexChanged, this, edited);
        connect(m_expression, &QLineEdit::textChanged, this, &GoalEditor::validate);
        connect(remove, &QToolButton::clicked, this, &GoalEditor::removed);
        connect(&m_delay, &QTimer::timeout, this, [this] {
            spotPool().start([self = QPointer<GoalEditor>(this), system = m_system, goal = this->row(), version = m_version] {
                const auto result {check(goal, system->robots[static_cast<size_t>(system->index(goal.robot))].module)};
                QMetaObject::invokeMethod(qApp, [self, result, version] { if (self && self->m_version == version) self->showCheck(result); }, Qt::QueuedConnection);
            });
        });
        edited();
    }

    GoalRow GoalEditor::row() const {
        return {m_robot->currentText().toStdString(), static_cast<GoalType>(m_type->currentIndex()), m_expression->text().toStdString()};
    }

    void GoalEditor::validate() {
        ++m_version;
        const auto goal {row()};
        if (goal.type == GoalType::Final || m_expression->text().trimmed().isEmpty()) { // At once, without Spot
            showCheck(check(goal, m_system->robots[static_cast<size_t>(m_robot->currentIndex())].module));
            return;
        }
        m_valid = false; // Until the answer
        m_delay.start();
        emit changed();
    }

    void GoalEditor::showCheck(const Check &result) {
        m_valid = result.valid;
        const bool empty {m_expression->text().trimmed().isEmpty()};
        const QString text {QString::fromStdString(result.message).toHtmlEscaped().replace('\n', "<br>")};
        if (m_valid) m_message->setText("<span style='color:#0aac23'>✓</span> " + (text.isEmpty() ? tr("valid") : tr("valid, ") + text));
        else m_message->setText((empty ? "" : "<span style='color:#dc3c3d'>✕</span> ") + text);
        emit changed();
    }

    Composer::Composer(QWidget *parent) : QWidget(parent) {
        auto *layout {new QVBoxLayout(this)};
        layout->setContentsMargins(6, 6, 6, 6);
        auto *scroll {new QScrollArea};
        scroll->setWidgetResizable(true);
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        auto *content {new QWidget};
        m_list = new QVBoxLayout(content);
        m_list->setContentsMargins(0, 0, 0, 0);
        m_list->addStretch();
        scroll->setWidget(content);
        layout->addWidget(scroll, 1);
        auto *line {new QHBoxLayout};
        auto *add {new QPushButton(tr("+ Goal"))};
        add->setToolTip(tr("The goals of all the robots are fulfilled together; a robot may have several ones"));
        connect(add, &QPushButton::clicked, this, [this] {
            if (m_system) addGoal({m_rows.empty() ? m_system->robots.front().name : m_rows.back()->row().robot, GoalType::Final, ""});
        });
        m_laps = new QSpinBox;
        m_laps->setRange(0, 100000);
        m_laps->setSpecialValueText(tr("infinite"));
        m_laps->setToolTip(tr("Laps of the loop to perform, if the plan has one (0: until the mission is cancelled)"));
        line->addWidget(add);
        line->addStretch();
        line->addWidget(new QLabel(tr("Laps")));
        line->addWidget(m_laps);
        layout->addLayout(line);
        connect(m_laps, &QSpinBox::valueChanged, this, &Composer::changed);
    }

    void Composer::removeGoals() {
        for (auto *row: m_rows) {
            row->hide(); // At once
            row->deleteLater();
        }
        m_rows.clear();
    }

    void Composer::setSystem(std::shared_ptr<const System> system) {
        removeGoals();
        m_system = std::move(system);
        emit changed();
    }

    void Composer::addGoal(const GoalRow &row) {
        auto *editor {new GoalEditor(m_system, row, this)};
        m_rows.push_back(editor);
        m_list->insertWidget(m_list->count() - 1, editor);
        connect(editor, &GoalEditor::changed, this, &Composer::changed);
        connect(editor, &GoalEditor::removed, this, [this, editor] {
            std::erase(m_rows, editor);
            editor->hide();
            editor->deleteLater();
            emit changed();
        });
        emit changed();
    }

    Mission Composer::mission() const {
        Mission mission;
        mission.laps = static_cast<uint32_t>(m_laps->value());
        for (const auto *row: m_rows) mission.goals.push_back(row->row());
        return mission;
    }

    void Composer::setMission(const Mission &mission) {
        removeGoals();
        m_laps->setValue(static_cast<int>(std::min<uint32_t>(mission.laps, 100000)));
        for (const auto &goal: mission.goals) addGoal(goal);
        emit changed();
    }

    bool Composer::valid() const {
        return !m_rows.empty() && std::all_of(m_rows.begin(), m_rows.end(), [](const GoalEditor *r) { return r->valid(); });
    }
}
