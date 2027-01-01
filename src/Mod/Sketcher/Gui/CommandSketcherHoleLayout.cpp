// SPDX-License-Identifier: LGPL-2.1-or-later
// SPDX-FileNotice: Part of the FreeCAD project.

#include "CommandSketcherHoleLayout.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <QApplication>
#include <QComboBox>
#include <QCoreApplication>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QObject>
#include <QPixmap>
#include <QPointer>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <Inventor/events/SoKeyboardEvent.h>
#include <Inventor/nodes/SoBaseColor.h>
#include <Inventor/nodes/SoCoordinate3.h>
#include <Inventor/nodes/SoDrawStyle.h>
#include <Inventor/nodes/SoIndexedFaceSet.h>
#include <Inventor/nodes/SoLightModel.h>
#include <Inventor/nodes/SoLineSet.h>
#include <Inventor/nodes/SoMaterial.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/nodes/SoShapeHints.h>
#include <Inventor/nodes/SoTransform.h>

#include <App/Document.h>
#include <Base/Converter.h>
#include <Base/Exception.h>
#include <Base/Placement.h>
#include <Gui/Application.h>
#include <Gui/BitmapFactory.h>
#include <Gui/Command.h>
#include <Gui/Document.h>
#include <Gui/MainWindow.h>
#include <Gui/Notifications.h>
#include <Gui/Selection/Selection.h>
#include <Gui/Utilities.h>
#include <Gui/View3DInventor.h>
#include <Gui/View3DInventorViewer.h>
#include <Mod/Part/App/Geometry.h>
#include <Mod/Sketcher/App/HoleLayout.h>
#include <Mod/Sketcher/App/SketchObject.h>

#include "DrawSketchHandler.h"
#include "SnapManager.h"
#include "Utils.h"
#include "ViewProviderSketch.h"

using namespace SketcherGui;

namespace
{

struct Vec2D
{
    double x = 0.0;
    double y = 0.0;
};

void redrawSketchView(ViewProviderSketch* vp)
{
    if (!vp) {
        return;
    }
    if (auto* doc = vp->getDocument()) {
        if (auto* view = dynamic_cast<Gui::View3DInventor*>(doc->getActiveView())) {
            if (auto* viewer = view->getViewer()) {
                viewer->redraw();
            }
        }
    }
}

void appendTriangleFill(
    SoSeparator* parent,
    const std::vector<std::array<Base::Vector3d, 3>>& triangles,
    float red,
    float green,
    float blue,
    float transparency,
    float z
)
{
    if (triangles.empty()) {
        return;
    }
    auto* sep = new SoSeparator();
    sep->renderCaching = SoSeparator::OFF;
    sep->boundingBoxCaching = SoSeparator::OFF;

    auto* hints = new SoShapeHints();
    hints->shapeType = SoShapeHints::UNKNOWN_SHAPE_TYPE;
    hints->vertexOrdering = SoShapeHints::UNKNOWN_ORDERING;
    sep->addChild(hints);

    auto* lightModel = new SoLightModel();
    lightModel->model = SoLightModel::BASE_COLOR;
    sep->addChild(lightModel);

    auto* material = new SoMaterial();
    material->diffuseColor.setValue(red, green, blue);
    material->transparency.setValue(transparency);
    sep->addChild(material);

    auto* coords = new SoCoordinate3();
    const int count = static_cast<int>(triangles.size());
    coords->point.setNum(count * 3);
    auto* faces = new SoIndexedFaceSet();
    faces->coordIndex.setNum(count * 4);
    for (int t = 0; t < count; ++t) {
        const auto& tri = triangles[static_cast<std::size_t>(t)];
        for (int k = 0; k < 3; ++k) {
            const auto& p = tri[static_cast<std::size_t>(k)];
            coords->point.set1Value(
                t * 3 + k,
                static_cast<float>(p.x),
                static_cast<float>(p.y),
                z
            );
            faces->coordIndex.set1Value(t * 4 + k, t * 3 + k);
        }
        faces->coordIndex.set1Value(t * 4 + 3, -1);
    }
    sep->addChild(coords);
    sep->addChild(faces);
    parent->addChild(sep);
}

void appendPolygonFill(
    SoSeparator* parent,
    const std::vector<std::vector<Base::Vector3d>>& polygons,
    float red,
    float green,
    float blue,
    float transparency,
    float z
)
{
    if (polygons.empty()) {
        return;
    }
    std::vector<std::array<Base::Vector3d, 3>> triangles;
    for (const auto& poly : polygons) {
        if (poly.size() < 3) {
            continue;
        }
        // Generated outlines can be concave (rounded polygons), so triangulate
        // them through Clipper2 instead of using a fan that assumes convexity.
        if (poly.size() <= 4) {
            for (std::size_t i = 1; i + 1 < poly.size(); ++i) {
                triangles.push_back({poly[0], poly[i], poly[i + 1]});
            }
            continue;
        }
        Sketcher::HoleLayoutRegion region;
        region.outer = poly;
        const auto tris = Sketcher::triangulateHoleLayoutRegion(region);
        triangles.insert(triangles.end(), tris.begin(), tris.end());
    }
    appendTriangleFill(parent, triangles, red, green, blue, transparency, z);
}

void appendClosedOutlines(
    SoSeparator* parent,
    const std::vector<std::vector<Base::Vector3d>>& loops,
    float red,
    float green,
    float blue,
    float width,
    float z
)
{
    std::vector<std::vector<Base::Vector3d>> valid;
    std::size_t totalPoints = 0;
    for (const auto& loop : loops) {
        if (loop.size() < 2) {
            continue;
        }
        totalPoints += loop.size() + 1;
        valid.push_back(loop);
    }
    if (valid.empty()) {
        return;
    }
    auto* sep = new SoSeparator();
    sep->renderCaching = SoSeparator::OFF;
    sep->boundingBoxCaching = SoSeparator::OFF;

    auto* color = new SoBaseColor();
    color->rgb.setValue(red, green, blue);
    sep->addChild(color);

    auto* style = new SoDrawStyle();
    style->lineWidth = width;
    style->linePattern = 0xFFFF;
    sep->addChild(style);

    auto* coords = new SoCoordinate3();
    coords->point.setNum(static_cast<int>(totalPoints));
    auto* lines = new SoLineSet();
    lines->numVertices.setNum(static_cast<int>(valid.size()));
    int coordIndex = 0;
    for (std::size_t i = 0; i < valid.size(); ++i) {
        const auto& loop = valid[i];
        lines->numVertices.set1Value(static_cast<int>(i), static_cast<int>(loop.size()) + 1);
        for (const auto& p : loop) {
            coords->point.set1Value(
                coordIndex++,
                static_cast<float>(p.x),
                static_cast<float>(p.y),
                z
            );
        }
        const auto& first = loop.front();
        coords->point.set1Value(
            coordIndex++,
            static_cast<float>(first.x),
            static_cast<float>(first.y),
            z
        );
    }
    sep->addChild(coords);
    sep->addChild(lines);
    parent->addChild(sep);
}

void appendRegionLoops(
    SoSeparator* parent,
    const Sketcher::HoleLayoutRegion& region,
    float red,
    float green,
    float blue,
    float transparency,
    float lineWidth,
    float zFill,
    float zLine
)
{
    const auto triangles = Sketcher::triangulateHoleLayoutRegion(region);
    appendTriangleFill(parent, triangles, red, green, blue, transparency, zFill);
    std::vector<std::vector<Base::Vector3d>> loops;
    if (region.outer.size() >= 2) {
        loops.push_back(region.outer);
    }
    for (const auto& hole : region.holes) {
        if (hole.size() >= 2) {
            loops.push_back(hole);
        }
    }
    appendClosedOutlines(
        parent,
        loops,
        red * 0.6F,
        green * 0.85F,
        blue * 0.6F,
        lineWidth,
        zLine
    );
}

class HoleLayoutWidget: public QWidget
{
    Q_DECLARE_TR_FUNCTIONS(HoleLayoutWidget)

public:
    explicit HoleLayoutWidget(const Sketcher::HoleLayoutParams& params, QWidget* parent = nullptr)
        : QWidget(parent)
    {
        auto* layout = new QVBoxLayout(this);
        layout->setContentsMargins(6, 6, 6, 6);

        auto* description = new QLabel(
            tr("Hover a closed planar region and click to select or deselect it. "
               "Selected regions share the parameters below and are previewed live. "
               "Press OK to add all generated holes without constraints."),
            this
        );
        description->setWordWrap(true);
        layout->addWidget(description);

        auto* form = new QFormLayout();
        patternCombo = new QComboBox(this);
        patternCombo->addItems(
            {
                tr("Circle"),
                tr("Rounded triangle"),
                tr("Slot / obround"),
                tr("Rounded rectangle"),
                tr("Regular hexagon"),
                tr("Ellipse"),
            }
        );
        patternCombo->setCurrentIndex(static_cast<int>(params.pattern));
        form->addRow(tr("Pattern:"), patternCombo);

        auto makeSpin = [this](
                            double minValue,
                            double maxValue,
                            double value,
                            double step,
                            const QString& tooltip
                        ) {
            auto* spin = new QDoubleSpinBox(this);
            spin->setDecimals(3);
            spin->setRange(minValue, maxValue);
            spin->setSingleStep(step);
            spin->setValue(value);
            spin->setSuffix(QStringLiteral(" mm"));
            spin->setToolTip(tooltip);
            return spin;
        };

        minSizeSpin = makeSpin(
            0.001,
            1000000.0,
            params.minSize,
            1.0,
            tr("Minimum allowed longest-direction outer size of each hole.")
        );
        maxSpanSpin = makeSpin(
            0.001,
            1000000.0,
            params.maxSpan,
            1.0,
            tr("Maximum allowed longest-direction outer size of each hole.")
        );
        borderSpin = makeSpin(
            0.0,
            1000000.0,
            params.borderDistance,
            0.5,
            tr("Minimum distance from the region boundary and all existing geometry.")
        );
        spacingSpin = makeSpin(
            0.0,
            1000000.0,
            params.minSpacing,
            0.5,
            tr("Minimum distance between any two generated holes.")
        );
        cornerMinSpin = makeSpin(
            0.0,
            1000000.0,
            params.cornerRadiusMin,
            0.25,
            tr("Minimum corner radius. Each hole automatically varies inside the range.")
        );
        cornerMaxSpin = makeSpin(
            0.0,
            1000000.0,
            params.cornerRadiusMax,
            0.25,
            tr("Maximum corner radius. Each hole automatically varies inside the range.")
        );
        cornerMinSpin->setValue(params.cornerRadiusMin);
        cornerMaxSpin->setValue(params.cornerRadiusMax);

        form->addRow(tr("Minimum size:"), minSizeSpin);
        form->addRow(tr("Maximum span:"), maxSpanSpin);
        form->addRow(tr("Border distance:"), borderSpin);
        form->addRow(tr("Minimum hole spacing:"), spacingSpin);
        form->addRow(tr("Corner radius min:"), cornerMinSpin);
        form->addRow(tr("Corner radius max:"), cornerMaxSpin);
        layout->addLayout(form);

        statusLabel = new QLabel(this);
        statusLabel->setWordWrap(true);
        statusLabel->setMinimumHeight(64);
        statusLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
        layout->addWidget(statusLabel);
        layout->addStretch(1);

        auto* buttonRow = new QHBoxLayout();
        buttonRow->addStretch(1);
        cancelButton = new QPushButton(tr("Cancel"), this);
        okButton = new QPushButton(tr("OK"), this);
        okButton->setEnabled(false);
        buttonRow->addWidget(cancelButton);
        buttonRow->addWidget(okButton);
        layout->addLayout(buttonRow);

        refreshTimer = new QTimer(this);
        refreshTimer->setSingleShot(true);
        refreshTimer->setInterval(45);

        updatePatternControls();
    }

    Sketcher::HoleLayoutParams readParams() const
    {
        Sketcher::HoleLayoutParams p;
        p.pattern = static_cast<Sketcher::HolePattern>(patternCombo->currentIndex());
        p.minSize = minSizeSpin->value();
        p.maxSpan = maxSpanSpin->value();
        p.borderDistance = borderSpin->value();
        p.minSpacing = spacingSpin->value();
        p.cornerRadiusMin = cornerMinSpin->value();
        p.cornerRadiusMax = cornerMaxSpin->value();
        return p;
    }

    void updatePatternControls()
    {
        const auto pattern = static_cast<Sketcher::HolePattern>(patternCombo->currentIndex());
        const bool rounded = pattern != Sketcher::HolePattern::Circle
            && pattern != Sketcher::HolePattern::Ellipse;
        cornerMinSpin->setEnabled(rounded);
        cornerMaxSpin->setEnabled(rounded);
        if (pattern == Sketcher::HolePattern::Slot) {
            const QString tip = tr(
                "Slot width equals twice the corner radius. Radius must stay inside this range."
            );
            cornerMinSpin->setToolTip(tip);
            cornerMaxSpin->setToolTip(tip);
        }
        else {
            cornerMinSpin->setToolTip(
                tr("Minimum corner radius. Each hole automatically varies inside the range.")
            );
            cornerMaxSpin->setToolTip(
                tr("Maximum corner radius. Each hole automatically varies inside the range.")
            );
        }
    }

    void setStatus(const QString& text, const QString& color)
    {
        statusLabel->setStyleSheet(QStringLiteral("color: %1;").arg(color));
        statusLabel->setText(text);
    }

    void setOkEnabled(bool enabled)
    {
        okButton->setEnabled(enabled);
    }

    void disconnectHandler()
    {
        refreshTimer->stop();
        for (const auto& conn : handlerConnections) {
            QObject::disconnect(conn);
        }
        handlerConnections.clear();
    }

    QComboBox* patternCombo = nullptr;
    QDoubleSpinBox* minSizeSpin = nullptr;
    QDoubleSpinBox* maxSpanSpin = nullptr;
    QDoubleSpinBox* borderSpin = nullptr;
    QDoubleSpinBox* spacingSpin = nullptr;
    QDoubleSpinBox* cornerMinSpin = nullptr;
    QDoubleSpinBox* cornerMaxSpin = nullptr;
    QLabel* statusLabel = nullptr;
    QPushButton* okButton = nullptr;
    QPushButton* cancelButton = nullptr;
    QTimer* refreshTimer = nullptr;
    std::vector<QMetaObject::Connection> handlerConnections;
};

class DrawSketchHandlerHoleLayout: public DrawSketchHandler
{
    Q_DECLARE_TR_FUNCTIONS(SketcherGui::DrawSketchHandlerHoleLayout)

public:
    DrawSketchHandlerHoleLayout() = default;

    ~DrawSketchHandlerHoleLayout() override
    {
        if (aliveToken) {
            *aliveToken = false;
        }
        if (widget) {
            widget->disconnectHandler();
        }
        cleanupOverlay();
    }

    void mouseMove(SnapManager::SnapHandle snapHandle) override
    {
        lastHoverPos = {snapHandle.cursorPos.x, snapHandle.cursorPos.y};
        hasLastHoverPos = true;
        const int hit = Sketcher::findHoleLayoutRegionAtPoint(
            regions,
            Base::Vector3d(lastHoverPos.x, lastHoverPos.y, 0.0)
        );
        if (hit != hoveredRegion) {
            hoveredRegion = hit;
            rebuildOverlay();
        }
    }

    bool pressButton(Base::Vector2d pos) override
    {
        if (closing) {
            return true;
        }
        // Use the raw hover position rather than the snapped position so that
        // grid/edge snapping cannot move a click into a neighbouring face.
        const double px = hasLastHoverPos ? lastHoverPos.x : pos.x;
        const double py = hasLastHoverPos ? lastHoverPos.y : pos.y;
        const int hit = Sketcher::findHoleLayoutRegionAtPoint(
            regions,
            Base::Vector3d(px, py, 0.0)
        );
        if (hit < 0) {
            return true;
        }
        if (selectedRegions.count(hit)) {
            selectedRegions.erase(hit);
        }
        else {
            selectedRegions.insert(hit);
        }
        previewDirty = true;
        refreshPreview();
        return true;
    }

    bool releaseButton(Base::Vector2d /*onSketchPos*/) override
    {
        return true;
    }

    void pressRightButton(Base::Vector2d /*pos*/) override
    {
        cancelCurrentAction();
    }

    void registerPressedKey(bool pressed, int key) override
    {
        if (!pressed && key == SoKeyboardEvent::RETURN) {
            onOkPressed();
            return;
        }
        DrawSketchHandler::registerPressedKey(pressed, key);
    }

    void deactivate() override
    {
        if (widget) {
            widget->disconnectHandler();
            widget = nullptr;
        }
        cleanupOverlay();
        DrawSketchHandler::deactivate();
    }

protected:
    std::string getToolName() const override
    {
        return "DSH_AdaptiveHoles";
    }

    std::unique_ptr<QWidget> createWidget() const override
    {
        return std::make_unique<HoleLayoutWidget>(params);
    }

    bool isWidgetVisible() const override
    {
        return true;
    }

    QPixmap getToolIcon() const override
    {
        return Gui::BitmapFactory().pixmap("Sketcher_AdaptiveHoles");
    }

    QString getToolWidgetText() const override
    {
        return tr("Adaptive Lightening Holes");
    }

private:
    void onWidgetChanged() override
    {
        auto* w = dynamic_cast<HoleLayoutWidget*>(toolwidget);
        if (!w) {
            if (widget) {
                widget->disconnectHandler();
            }
            widget = nullptr;
            return;
        }
        if (widget) {
            widget->disconnectHandler();
        }
        widget = w;
        widget->handlerConnections.clear();

        auto schedule = [this]() {
            if (closing) {
                return;
            }
            params = widget->readParams();
            previewDirty = true;
            widget->refreshTimer->start();
        };

        widget->handlerConnections.push_back(
            QObject::connect(
                widget->patternCombo,
                QOverload<int>::of(&QComboBox::currentIndexChanged),
                widget,
                [this, schedule](int) {
                    widget->updatePatternControls();
                    schedule();
                }
            )
        );
        const auto connectSpin = [&](QDoubleSpinBox* spin) {
            widget->handlerConnections.push_back(
                QObject::connect(
                    spin,
                    QOverload<double>::of(&QDoubleSpinBox::valueChanged),
                    widget,
                    [schedule](double) { schedule(); }
                )
            );
        };
        connectSpin(widget->minSizeSpin);
        connectSpin(widget->maxSpanSpin);
        connectSpin(widget->borderSpin);
        connectSpin(widget->spacingSpin);
        connectSpin(widget->cornerMinSpin);
        connectSpin(widget->cornerMaxSpin);
        widget->handlerConnections.push_back(
            QObject::connect(
                widget->refreshTimer,
                &QTimer::timeout,
                widget,
                [this]() { refreshPreview(); }
            )
        );
        widget->handlerConnections.push_back(
            QObject::connect(
                widget->okButton,
                &QPushButton::clicked,
                widget,
                [this]() { onOkPressed(); }
            )
        );
        widget->handlerConnections.push_back(
            QObject::connect(
                widget->cancelButton,
                &QPushButton::clicked,
                widget,
                [this]() { requestClose(); }
            )
        );
        if (initialized) {
            refreshPreview();
        }
    }

    void activated() override
    {
        sketch = sketchgui ? sketchgui->getSketchObject() : nullptr;
        if (!sketch) {
            initialized = true;
            scheduleClose();
            return;
        }
        if (widget) {
            params = widget->readParams();
        }
        regions = Sketcher::extractHoleLayoutRegions(*sketch);
        selectedRegions.clear();
        hoveredRegion = -1;
        hasLastHoverPos = false;

        overlay = new SoSeparator();
        overlay->ref();
        overlay->renderCaching = SoSeparator::OFF;
        overlay->boundingBoxCaching = SoSeparator::OFF;
        overlay->setName("AdaptiveLighteningHolesOverlay");

        // The overlay is attached to the sketch view-provider root, outside the
        // edit-mode root that carries the sketch placement. Apply the same
        // editing placement so previews line up with the sketch geometry.
        auto* placement = new SoTransform();
        placement->setMatrix(
            Base::convertTo<SbMatrix>(sketchgui->getEditingPlacement().toMatrix())
        );
        overlay->addChild(placement);
        sketchgui->addNodeToRoot(overlay);

        if (widget) {
            if (regions.empty()) {
                widget->setStatus(
                    tr("No closed planar regions were found in this sketch."),
                    QStringLiteral("#c0392b")
                );
                widget->setOkEnabled(false);
            }
            else {
                widget->setStatus(
                    tr("Hover a closed planar region in the sketch and click to select it. "
                       "Click a selected region again to deselect it."),
                    QStringLiteral("#1f5f8b")
                );
            }
            widget->setEnabled(true);
        }
        initialized = true;
        rebuildOverlay();
    }

    void cleanupOverlay()
    {
        if (overlay && sketchgui) {
            sketchgui->removeNodeFromRoot(overlay);
            redrawSketchView(sketchgui);
        }
        if (overlay) {
            overlay->unref();
            overlay = nullptr;
        }
    }

    void appendOverlayChild(SoSeparator* child)
    {
        if (overlay && child) {
            overlay->addChild(child);
        }
    }

    void rebuildOverlay()
    {
        if (!overlay) {
            return;
        }
        overlay->removeAllChildren();

        const float orientation = static_cast<float>(
            sketchgui ? sketchgui->getViewOrientationFactor() : 1
        );
        const float zRegionFill = orientation * 0.0006F;
        const float zRegionLine = orientation * 0.0012F;
        const float zHoverFill = orientation * 0.0009F;
        const float zHoverLine = orientation * 0.0016F;
        const float zHoleFill = orientation * 0.0024F;
        const float zHoleLine = orientation * 0.0032F;

        for (int idx : selectedRegions) {
            if (idx < 0 || idx >= static_cast<int>(regions.size())) {
                continue;
            }
            auto* sep = new SoSeparator();
            sep->renderCaching = SoSeparator::OFF;
            sep->boundingBoxCaching = SoSeparator::OFF;
            appendRegionLoops(
                sep,
                regions[static_cast<std::size_t>(idx)],
                0.15F,
                0.72F,
                0.32F,
                0.72F,
                3.0F,
                zRegionFill,
                zRegionLine
            );
            appendOverlayChild(sep);
        }

        if (hoveredRegion >= 0 && hoveredRegion < static_cast<int>(regions.size())) {
            auto* sep = new SoSeparator();
            sep->renderCaching = SoSeparator::OFF;
            sep->boundingBoxCaching = SoSeparator::OFF;
            const bool alreadySelected = selectedRegions.count(hoveredRegion) > 0;
            appendRegionLoops(
                sep,
                regions[static_cast<std::size_t>(hoveredRegion)],
                alreadySelected ? 0.95F : 0.18F,
                alreadySelected ? 0.72F : 0.55F,
                alreadySelected ? 0.12F : 0.95F,
                alreadySelected ? 0.80F : 0.72F,
                3.5F,
                zHoverFill,
                zHoverLine
            );
            appendOverlayChild(sep);
        }

        if (!currentResult.preview.empty()) {
            auto* sep = new SoSeparator();
            sep->renderCaching = SoSeparator::OFF;
            sep->boundingBoxCaching = SoSeparator::OFF;
            appendPolygonFill(
                sep,
                currentResult.preview,
                0.0F,
                0.85F,
                1.0F,
                0.55F,
                zHoleFill
            );
            appendClosedOutlines(
                sep,
                currentResult.preview,
                0.0F,
                0.92F,
                1.0F,
                2.5F,
                zHoleLine
            );
            appendOverlayChild(sep);
        }

        redrawSketchView(sketchgui);
    }

    QString localizedHoleError(const QString& error) const
    {
        if (error == QStringLiteral("Minimum size must be greater than zero.")) {
            return tr("Minimum size must be greater than zero.");
        }
        if (error == QStringLiteral("Maximum span must be greater than or equal to the minimum size.")) {
            return tr("Maximum span must be greater than or equal to the minimum size.");
        }
        if (error == QStringLiteral("Border distance cannot be negative.")) {
            return tr("Border distance cannot be negative.");
        }
        if (error == QStringLiteral("Minimum hole spacing cannot be negative.")) {
            return tr("Minimum hole spacing cannot be negative.");
        }
        if (error
            == QStringLiteral(
                "Corner radius range is invalid (maximum must be >= minimum and both >= 0).")) {
            return tr("Corner radius range is invalid (maximum must be >= minimum and both >= 0).");
        }
        if (error
            == QStringLiteral(
                "Slot pattern requires a positive corner radius range (slot width is 2 x radius).")) {
            return tr(
                "Slot pattern requires a positive corner radius range (slot width is 2 x radius).");
        }
        if (error
            == QStringLiteral(
                "Corner radius minimum is too large for the selected pattern and maximum span.")) {
            return tr(
                "Corner radius minimum is too large for the selected pattern and maximum span.");
        }
        if (error == QStringLiteral("Select at least one closed planar region.")) {
            return tr("Select at least one closed planar region.");
        }
        if (error == QStringLiteral("The sketch has no closed planar regions.")) {
            return tr("The sketch has no closed planar regions.");
        }
        if (error == QStringLiteral("Invalid region selection.")) {
            return tr("Invalid region selection.");
        }
        if (error == QStringLiteral("Unexpected error while computing holes.")) {
            return tr("Unexpected error while computing holes.");
        }
        return tr("Hole generation failed: %1")
            .arg(QCoreApplication::translate("HoleLayout", error.toUtf8().constData()));
    }

    QString localizedHoleSummary(
        const Sketcher::HoleLayoutResult& result,
        std::size_t selectedCount
    ) const
    {
        if (result.holeCount == 0) {
            return tr("No holes generated: no selected region can fit the minimum hole size.");
        }
        int usedRegions = static_cast<int>(selectedCount) - result.skippedRegionCount;
        if (usedRegions < 0) {
            usedRegions = 0;
        }
        QString text = tr("Generated %1 hole(s) in %2 region(s).")
                           .arg(result.holeCount)
                           .arg(usedRegions);
        if (result.skippedRegionCount > 0) {
            text += QStringLiteral(" ");
            text += tr("Skipped %1 region(s) that could not fit the minimum hole size.")
                        .arg(result.skippedRegionCount);
        }
        if (result.skippedPocketCount > 0) {
            text += QStringLiteral(" ");
            text += tr("Skipped %1 narrow sub-region(s).").arg(result.skippedPocketCount);
        }
        return text;
    }

    QString localizedRegionMessage(const Sketcher::HoleLayoutRegionResult& region) const
    {
        if (region.skipped) {
            if (region.message == "Region skipped: degenerate boundary.") {
                return tr("Region skipped: degenerate boundary.");
            }
            if (region.message == "Region skipped: empty area.") {
                return tr("Region skipped: empty area.");
            }
            if (region.message == "Region skipped: no hole of the requested minimum size fits.") {
                return tr("Region skipped: no hole of the requested minimum size fits.");
            }
            return tr("Region skipped.");
        }
        if (region.skippedPockets > 0) {
            return tr("Generated %1 hole(s); %2 narrow sub-region(s) skipped.")
                .arg(region.holeCount)
                .arg(region.skippedPockets);
        }
        if (region.holeCount > 0) {
            return tr("Generated %1 hole(s).").arg(region.holeCount);
        }
        return tr("Region skipped.");
    }

    void refreshPreview()
    {
        if (closing) {
            return;
        }
        if (widget) {
            widget->refreshTimer->stop();
            params = widget->readParams();
        }
        previewDirty = false;

        if (!sketch) {
            return;
        }
        if (selectedRegions.empty()) {
            currentResult = Sketcher::HoleLayoutResult {};
            if (widget) {
                widget->setStatus(
                    regions.empty()
                        ? tr("No closed planar regions were found in this sketch.")
                        : tr("Hover a closed planar region in the sketch and click to select "
                             "it. Click a selected region again to deselect it."),
                    regions.empty() ? QStringLiteral("#c0392b") : QStringLiteral("#1f5f8b")
                );
                widget->setOkEnabled(false);
            }
            rebuildOverlay();
            return;
        }

        std::vector<int> indices(selectedRegions.begin(), selectedRegions.end());
        Sketcher::HoleLayoutResult result;
        bool cursorOverridden = false;
        try {
            QApplication::setOverrideCursor(Qt::WaitCursor);
            cursorOverridden = true;
            result = Sketcher::computeHoleLayout(*sketch, indices, params);
        }
        catch (const std::exception& e) {
            result.ok = false;
            result.error = e.what();
        }
        catch (...) {
            result.ok = false;
            result.error = "Unexpected error while computing holes.";
        }
        if (cursorOverridden) {
            QApplication::restoreOverrideCursor();
        }
        currentResult = std::move(result);

        if (widget) {
            if (!currentResult.ok) {
                widget->setStatus(
                    localizedHoleError(QString::fromStdString(currentResult.error)),
                    QStringLiteral("#c0392b")
                );
                widget->setOkEnabled(false);
            }
            else if (currentResult.holeCount == 0) {
                QString text = localizedHoleSummary(currentResult, selectedRegions.size());
                for (std::size_t i = 0; i < currentResult.regions.size(); ++i) {
                    const auto& rr = currentResult.regions[i];
                    if (rr.skipped) {
                        text += QStringLiteral("\n")
                            + tr("Selected region %1: %2")
                                  .arg(static_cast<int>(i) + 1)
                                  .arg(localizedRegionMessage(rr));
                    }
                }
                widget->setStatus(text, QStringLiteral("#b26a00"));
                widget->setOkEnabled(false);
            }
            else {
                QString text = localizedHoleSummary(currentResult, selectedRegions.size());
                bool hasSkipped = currentResult.skippedRegionCount > 0
                    || currentResult.skippedPocketCount > 0;
                for (std::size_t i = 0; i < currentResult.regions.size(); ++i) {
                    const auto& rr = currentResult.regions[i];
                    if (rr.skipped || rr.skippedPockets > 0) {
                        text += QStringLiteral("\n")
                            + tr("Selected region %1: %2")
                                  .arg(static_cast<int>(i) + 1)
                                  .arg(localizedRegionMessage(rr));
                    }
                }
                widget->setStatus(
                    text,
                    hasSkipped ? QStringLiteral("#b26a00") : QStringLiteral("#1b7f3a")
                );
                widget->setOkEnabled(!currentResult.generated.empty());
            }
        }
        rebuildOverlay();
    }

    void onOkPressed()
    {
        if (closing || !sketch) {
            return;
        }
        if (previewDirty) {
            refreshPreview();
        }
        if (!currentResult.ok || currentResult.generated.empty()) {
            return;
        }

        openCommand(QT_TRANSLATE_NOOP("Command", "Adaptive Lightening Holes"));
        try {
            for (const auto& geometry : currentResult.generated) {
                if (!geometry) {
                    continue;
                }
                if (sketch->addGeometry(geometry.get(), false) < 0) {
                    throw Base::RuntimeError(
                        "Failed to add one of the generated holes to the sketch."
                    );
                }
            }
            commitCommand();
        }
        catch (const Base::Exception& e) {
            abortCommand();
            Gui::NotifyUserError(
                sketch,
                QT_TRANSLATE_NOOP("Notifications", "Adaptive Lightening Holes"),
                e.what()
            );
            return;
        }
        catch (const std::exception& e) {
            abortCommand();
            Gui::NotifyUserError(
                sketch,
                QT_TRANSLATE_NOOP("Notifications", "Adaptive Lightening Holes"),
                e.what()
            );
            return;
        }
        tryAutoRecomputeIfNotSolve(sketch);
        closing = true;
        if (widget) {
            widget->setEnabled(false);
        }
        scheduleClose();
    }

    void requestClose()
    {
        if (closing) {
            return;
        }
        closing = true;
        if (widget) {
            widget->setEnabled(false);
        }
        scheduleClose();
    }

    void scheduleClose()
    {
        if (!sketchgui) {
            return;
        }
        ViewProviderSketch* vp = sketchgui;
        auto token = aliveToken;
        QTimer::singleShot(0, [token, vp]() {
            if (!*token || !vp) {
                return;
            }
            vp->purgeHandler();
        });
    }

    Sketcher::HoleLayoutParams params;
    Sketcher::HoleLayoutResult currentResult;
    std::vector<Sketcher::HoleLayoutRegion> regions;
    std::set<int> selectedRegions;
    int hoveredRegion = -1;
    bool previewDirty = false;
    bool closing = false;
    bool initialized = false;
    bool hasLastHoverPos = false;
    Vec2D lastHoverPos;
    QPointer<HoleLayoutWidget> widget;
    Sketcher::SketchObject* sketch = nullptr;
    SoSeparator* overlay = nullptr;
    std::shared_ptr<bool> aliveToken = std::make_shared<bool>(true);
};

class CmdSketcherAdaptiveHoles: public Gui::Command
{
public:
    CmdSketcherAdaptiveHoles()
        : Command("Sketcher_AdaptiveHoles")
    {
        sAppModule = "Sketcher";
        sGroup = "Sketcher";
        sMenuText = QT_TR_NOOP("Adaptive Lightening Holes");
        sToolTipText = QT_TR_NOOP(
            "Interactively pick closed planar regions and generate adaptive lightening "
            "holes inside them without constraints"
        );
        sWhatsThis = "Sketcher_AdaptiveHoles";
        sStatusTip = sToolTipText;
        sPixmap = "Sketcher_AdaptiveHoles";
        eType = ForEdit;
    }

    const char* className() const override
    {
        return "CmdSketcherAdaptiveHoles";
    }

    void activated(int iMsg) override
    {
        Q_UNUSED(iMsg);
        auto* doc = getActiveGuiDocument();
        auto* vp = doc ? dynamic_cast<ViewProviderSketch*>(doc->getInEdit()) : nullptr;
        if (!vp || !vp->isInEditMode()) {
            Gui::TranslatedUserWarning(
                doc,
                QObject::tr("No active sketch"),
                QObject::tr("Open a sketch in edit mode before running this command.")
            );
            return;
        }
        auto* sketch = vp->getSketchObject();
        if (!sketch) {
            return;
        }
        if (Sketcher::extractHoleLayoutRegions(*sketch).empty()) {
            Gui::TranslatedUserWarning(
                sketch,
                QObject::tr("No closed regions"),
                QObject::tr(
                    "This sketch has no closed planar region. Draw or select a closed "
                    "boundary first."
                )
            );
            return;
        }
        getSelection().clearSelection();
        ActivateHandler(doc, std::make_unique<DrawSketchHandlerHoleLayout>());
    }

    bool isActive() override
    {
        return isCommandActive(getActiveGuiDocument());
    }
};

}  // namespace

void SketcherGui::CreateSketcherHoleLayoutCommand()
{
    Gui::CommandManager& rcCmdMgr = Gui::Application::Instance->commandManager();
    rcCmdMgr.addCommand(new CmdSketcherAdaptiveHoles());
}
