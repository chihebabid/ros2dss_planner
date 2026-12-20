#ifndef ROS2DSS_PLANNER_GUI_THEME_H
#define ROS2DSS_PLANNER_GUI_THEME_H

#include <array>
#include <map>
#include <QApplication>
#include <QColor>
#include <QPalette>
#include "model.h"

namespace gui {
    // Colours of the drawings. The categorical ones are in an order where neighbours can be told apart by colour-blind people
    struct Theme {
        QColor surface, lane, grid, text, text2, neutral, accent, good, warning, critical;
        std::array<QColor, 8> series;

        static Theme light() {
            return {"#ffffff", "#f5f6f8", "#dfe2e6", "#191919", "#666666", "#b4b9c1", "#257de0", "#0aac23", "#fbb315", "#dc3c3d",
                    {"#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"}};
        }
        static Theme dark() {
            return {"#191919", "#232426", "#36383b", "#efefef", "#9c9c9c", "#6b7078", "#338ced", "#0aac23", "#fbb315", "#dc3c3d",
                    {"#338ced", "#e76624", "#00a888", "#d28e05", "#e24d8b", "#0aac23", "#9887ef", "#eb6263"}};
        }
        static Theme current() { return QApplication::palette().color(QPalette::Window).lightness() < 128 ? dark() : light(); }

        [[nodiscard]] QColor of(const StepState state) const {
            switch (state) {
                case StepState::Running: return accent;
                case StepState::Recovering: return warning;
                case StepState::Completed: return good;
                case StepState::Failed: return critical;
                default: return neutral;
            }
        }
        // Colour of the n-th entity; the colours are not reused, so that two entities never have the same one
        [[nodiscard]] QColor entity(const size_t n) const { return n < series.size() ? series[n] : neutral; }
        [[nodiscard]] QColor mix(const QColor &color, const double ratio) const {
            return QColor::fromRgbF(static_cast<float>(color.redF() * ratio + surface.redF() * (1 - ratio)),
                                    static_cast<float>(color.greenF() * ratio + surface.greenF() * (1 - ratio)),
                                    static_cast<float>(color.blueF() * ratio + surface.blueF() * (1 - ratio)));
        }
    };

    // The states are also given by a sign, not only by a colour
    inline QString glyph(const StepState state) {
        switch (state) {
            case StepState::Running: return QStringLiteral("▶");
            case StepState::Recovering: return QStringLiteral("↺");
            case StepState::Completed: return QStringLiteral("✓");
            case StepState::Failed: return QStringLiteral("✕");
            case StepState::Interrupted: return QStringLiteral("‖");
            default: return {};
        }
    }

    using SyncIndex = std::map<std::string, size_t>; // Synchronisation -> number, giving its colour everywhere
}
#endif
