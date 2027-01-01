// SPDX-License-Identifier: LGPL-2.1-or-later
// SPDX-FileNotice: Part of the FreeCAD project.

#include "CommandSketcherSmoothEnvelope.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <memory>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <QApplication>
#include <QCoreApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWidget>

#include <Inventor/nodes/SoBaseColor.h>
#include <Inventor/nodes/SoCoordinate3.h>
#include <Inventor/nodes/SoDrawStyle.h>
#include <Inventor/nodes/SoLineSet.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/nodes/SoTransform.h>

#include <App/Document.h>
#include <Base/Converter.h>
#include <Base/Exception.h>
#include <Base/Placement.h>
#include <Gui/Application.h>
#include <Gui/Command.h>
#include <Gui/Document.h>
#include <Gui/MainWindow.h>
#include <Gui/Notifications.h>
#include <Gui/Selection/Selection.h>
#include <Gui/Selection/SelectionObject.h>
#include <Gui/Utilities.h>
#include <Mod/Part/App/Geometry.h>
#include <Mod/Sketcher/App/SketchObject.h>
#include <Mod/Sketcher/App/SmoothEnvelope.h>

#include "Utils.h"
#include "ViewProviderSketch.h"

using namespace SketcherGui;

namespace
{

bool isEdgeName(std::string_view name)
{
    const std::string_view prefix("Edge");
    return name.size() > prefix.size() && name.substr(0, prefix.size()) == prefix;
}

int edgeIdFromName(std::string_view name)
{
    return std::atoi(std::string(name.substr(4)).c_str()) - 1;
}

class SmoothEnvelopeDialog: public QDialog
{
    Q_DECLARE_TR_FUNCTIONS(SmoothEnvelopeDialog)

public:
    SmoothEnvelopeDialog(
        Sketcher::SketchObject* sketchObject,
        std::vector<int> selectedIds,
        SketcherGui::ViewProviderSketch* viewProvider,
        QWidget* parent = nullptr
    )
        : QDialog(parent)
        , sketch(sketchObject)
        , ids(std::move(selectedIds))
        , vp(viewProvider)
    {
        setWindowTitle(tr("Smooth Hole Envelope"));
        setMinimumWidth(380);

        auto* mainLayout = new QVBoxLayout(this);

        auto* description = new QLabel(
            tr("Creates a single smooth outer contour around the selected holes. "
               "Selected open curves act as exact guide edges; all other ordinary "
               "geometry is avoided as obstacles. No sketch constraints are added."),
            this
        );
        description->setWordWrap(true);
        mainLayout->addWidget(description);

        auto* form = new QFormLayout();
        offsetSpin = new QDoubleSpinBox(this);
        offsetSpin->setDecimals(3);
        offsetSpin->setRange(0.01, 1000000.0);
        offsetSpin->setSingleStep(0.5);
        offsetSpin->setValue(2.0);
        offsetSpin->setSuffix(QStringLiteral(" mm"));
        offsetSpin->setToolTip(
            tr("Minimum distance from holes and obstacles to the generated contour.")
        );
        form->addRow(tr("Outer offset d:"), offsetSpin);

        smoothingSpin = new QDoubleSpinBox(this);
        smoothingSpin->setDecimals(3);
        smoothingSpin->setRange(0.0, 1000000.0);
        smoothingSpin->setSingleStep(0.5);
        smoothingSpin->setValue(1.0);
        smoothingSpin->setSuffix(QStringLiteral(" mm"));
        smoothingSpin->setToolTip(
            tr("Rounding and valley-filling radius. Larger values produce a rounder, "
               "smoother contour with shallower hollows.")
        );
        form->addRow(tr("Smoothing radius r:"), smoothingSpin);
        mainLayout->addLayout(form);

        statusLabel = new QLabel(this);
        statusLabel->setWordWrap(true);
        statusLabel->setMinimumHeight(42);
        mainLayout->addWidget(statusLabel);

        buttonBox = new QDialogButtonBox(
            QDialogButtonBox::Ok | QDialogButtonBox::Cancel,
            this
        );
        okButton = buttonBox->button(QDialogButtonBox::Ok);
        connect(buttonBox, &QDialogButtonBox::accepted, this, [this]() {
            if (currentResult.ok && !currentResult.generated.empty()) {
                clearPreview();
                QDialog::accept();
            }
        });
        connect(buttonBox, &QDialogButtonBox::rejected, this, [this]() { reject(); });
        mainLayout->addWidget(buttonBox);

        connect(
            offsetSpin,
            QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this,
            [this](double) { updatePreview(); }
        );
        connect(
            smoothingSpin,
            QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this,
            [this](double) { updatePreview(); }
        );

        updatePreview();
    }

    ~SmoothEnvelopeDialog() override
    {
        clearPreview();
    }

    Sketcher::SmoothEnvelopeResult takeResult()
    {
        return std::move(currentResult);
    }

    void reject() override
    {
        clearPreview();
        QDialog::reject();
    }

private:
    void clearPreview()
    {
        if (previewNode && vp) {
            vp->removeNodeFromRoot(previewNode);
            previewNode->unref();
        }
        previewNode = nullptr;
    }

    void showPreview(const Sketcher::SmoothEnvelopeResult& result)
    {
        clearPreview();
        if (!vp || result.preview.size() < 2) {
            return;
        }

        previewNode = new SoSeparator();
        previewNode->renderCaching = SoSeparator::OFF;
        previewNode->setName("SmoothHoleEnvelopePreview");
        previewNode->ref();

        // The preview node is attached to the sketch view-provider root, outside
        // the edit-mode root that carries the sketch placement. Apply the same
        // editing placement so the preview lines up with the sketch geometry.
        auto* placement = new SoTransform();
        placement->setMatrix(Base::convertTo<SbMatrix>(vp->getEditingPlacement().toMatrix()));
        previewNode->addChild(placement);

        auto* color = new SoBaseColor();
        color->rgb.setValue(0.05F, 0.85F, 0.95F);
        previewNode->addChild(color);

        auto* style = new SoDrawStyle();
        style->lineWidth = 3.0F;
        style->linePattern = 0xFFFF;
        previewNode->addChild(style);

        auto* coords = new SoCoordinate3();
        const int n = static_cast<int>(result.preview.size());
        coords->point.setNum(n + 1);
        for (int i = 0; i < n; ++i) {
            const auto& p = result.preview[static_cast<std::size_t>(i)];
            coords->point.set1Value(
                i,
                static_cast<float>(p.x),
                static_cast<float>(p.y),
                static_cast<float>(p.z)
            );
        }
        coords->point.set1Value(
            n,
            static_cast<float>(result.preview.front().x),
            static_cast<float>(result.preview.front().y),
            static_cast<float>(result.preview.front().z)
        );
        previewNode->addChild(coords);

        auto* lines = new SoLineSet();
        lines->numVertices.set1Value(0, n + 1);
        previewNode->addChild(lines);

        vp->addNodeToRoot(previewNode);
    }

    QString localizedError(const QString& error) const
    {
        const QString geometryPrefix = QStringLiteral("Sketch geometry ");
        if (error.startsWith(geometryPrefix)) {
            const int separator = error.indexOf(QStringLiteral(": "), geometryPrefix.size());
            if (separator > geometryPrefix.size()) {
                const QString number
                    = error.mid(geometryPrefix.size(), separator - geometryPrefix.size());
                return tr("Sketch geometry %1: %2")
                    .arg(number, localizedError(error.mid(separator + 2)));
            }
        }
        const QString conflictPrefix = QStringLiteral(
            "Smoothing radius is too large or an obstacle conflicts with the contour: ");
        if (error.startsWith(conflictPrefix)) {
            return tr("Smoothing radius is too large or an obstacle conflicts with the contour: %1")
                .arg(localizedError(error.mid(conflictPrefix.size())));
        }
        const QString closedCurvePrefix = QStringLiteral("Failed to fit a closed smooth curve: ");
        if (error.startsWith(closedCurvePrefix)) {
            return tr("Failed to fit a closed smooth curve: %1")
                .arg(localizedError(error.mid(closedCurvePrefix.size())));
        }
        const QString connectorPrefix = QStringLiteral("Failed to fit a connector spline: ");
        if (error.startsWith(connectorPrefix)) {
            return tr("Failed to fit a connector spline: %1")
                .arg(localizedError(error.mid(connectorPrefix.size())));
        }
        return QCoreApplication::translate("SmoothEnvelope", error.toUtf8().constData());
    }

    void updatePreview()
    {
        clearPreview();
        const double d = offsetSpin->value();
        const double r = smoothingSpin->value();

        Sketcher::SmoothEnvelopeResult result;
        try {
            QApplication::setOverrideCursor(Qt::WaitCursor);
            result = Sketcher::computeSmoothEnvelope(*sketch, ids, d, r);
            QApplication::restoreOverrideCursor();
        }
        catch (const std::exception& e) {
            QApplication::restoreOverrideCursor();
            result.ok = false;
            result.error = e.what();
        }
        catch (...) {
            QApplication::restoreOverrideCursor();
            result.ok = false;
            result.error = tr("Unexpected error while computing the contour.").toStdString();
        }

        if (result.ok && !result.generated.empty()) {
            statusLabel->setStyleSheet(QStringLiteral("color: #1b7f3a;"));
            statusLabel->setText(tr("Contour ready. Press OK to add the generated curves."));
            okButton->setEnabled(true);
            showPreview(result);
        }
        else {
            statusLabel->setStyleSheet(QStringLiteral("color: #c0392b;"));
            statusLabel->setText(localizedError(QString::fromStdString(result.error)));
            okButton->setEnabled(false);
        }
        currentResult = std::move(result);
    }

    Sketcher::SketchObject* sketch = nullptr;
    std::vector<int> ids;
    SketcherGui::ViewProviderSketch* vp = nullptr;
    QDoubleSpinBox* offsetSpin = nullptr;
    QDoubleSpinBox* smoothingSpin = nullptr;
    QLabel* statusLabel = nullptr;
    QDialogButtonBox* buttonBox = nullptr;
    QPushButton* okButton = nullptr;
    SoSeparator* previewNode = nullptr;
    Sketcher::SmoothEnvelopeResult currentResult;
};

class CmdSketcherSmoothHoleEnvelope: public Gui::Command
{
public:
    CmdSketcherSmoothHoleEnvelope()
        : Command("Sketcher_SmoothHoleEnvelope")
    {
        sAppModule = "Sketcher";
        sGroup = "Sketcher";
        sMenuText = QT_TR_NOOP("Smooth Hole Envelope");
        sToolTipText = QT_TR_NOOP(
            "Create a smooth outer contour around the selected holes, optionally using "
            "selected open curves as exact guide edges"
        );
        sWhatsThis = "Sketcher_SmoothHoleEnvelope";
        sStatusTip = sToolTipText;
        sPixmap = "Sketcher_SmoothHoleEnvelope";
        eType = ForEdit;
    }

    const char* className() const override
    {
        return "CmdSketcherSmoothHoleEnvelope";
    }

    void activated(int iMsg) override
    {
        Q_UNUSED(iMsg);
        auto* doc = getActiveGuiDocument();
        auto* vp = doc ? dynamic_cast<SketcherGui::ViewProviderSketch*>(doc->getInEdit())
                       : nullptr;
        if (!vp || !vp->isInEditMode()) {
            Gui::TranslatedUserWarning(
                getActiveGuiDocument(),
                QObject::tr("No active sketch"),
                QObject::tr("Open a sketch in edit mode before running this command.")
            );
            return;
        }
        auto* sketch = vp->getSketchObject();
        if (!sketch) {
            return;
        }

        const auto selection = getSelection().getSelectionEx(
            sketch->getDocument()->getName(),
            Sketcher::SketchObject::getClassTypeId()
        );
        if (selection.size() != 1 || selection.front().getObject() != sketch) {
            Gui::TranslatedUserWarning(
                sketch,
                QObject::tr("Wrong selection"),
                QObject::tr("Select hole loops and optional guide curves from the active sketch.")
            );
            return;
        }

        std::vector<int> ids;
        std::set<int> seen;
        for (const auto& subName : selection.front().getSubNames()) {
            if (!isEdgeName(subName)) {
                continue;
            }
            const int geoId = edgeIdFromName(subName);
            if (geoId >= 0 && static_cast<std::size_t>(geoId) < sketch->getInternalGeometry().size()
                && seen.insert(geoId).second) {
                ids.push_back(geoId);
            }
        }
        if (ids.empty()) {
            Gui::TranslatedUserWarning(
                sketch,
                QObject::tr("Nothing selected"),
                QObject::tr(
                    "Select at least one closed hole loop (or a segment of a closed loop). "
                    "Open curves can additionally be selected as guide edges."
                )
            );
            return;
        }

        getSelection().clearSelection();

        SmoothEnvelopeDialog dialog(sketch, std::move(ids), vp, Gui::getMainWindow());
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        Sketcher::SmoothEnvelopeResult result = dialog.takeResult();
        if (!result.ok || result.generated.empty()) {
            return;
        }

        openCommand(QT_TRANSLATE_NOOP("Command", "Smooth Hole Envelope"));
        try {
            for (const auto& geometry : result.generated) {
                if (geometry) {
                    sketch->addGeometry(geometry.get(), false);
                }
            }
            commitCommand();
        }
        catch (const Base::Exception& e) {
            abortCommand();
            Gui::NotifyUserError(
                sketch,
                QT_TRANSLATE_NOOP("Notifications", "Smooth Hole Envelope"),
                e.what()
            );
            return;
        }
        catch (const std::exception& e) {
            abortCommand();
            Gui::NotifyUserError(
                sketch,
                QT_TRANSLATE_NOOP("Notifications", "Smooth Hole Envelope"),
                e.what()
            );
            return;
        }

        tryAutoRecomputeIfNotSolve(sketch);
    }

    bool isActive() override
    {
        return isCommandNeedingGeometryActive(getActiveGuiDocument());
    }
};

}  // namespace

void SketcherGui::CreateSketcherSmoothEnvelopeCommand()
{
    Gui::CommandManager& rcCmdMgr = Gui::Application::Instance->commandManager();
    rcCmdMgr.addCommand(new CmdSketcherSmoothHoleEnvelope());
}
