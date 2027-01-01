// SPDX-License-Identifier: LGPL-2.1-or-later

/***************************************************************************
 *   Copyright (c) 2026                                                    *
 *                                                                         *
 *   This file is part of the FreeCAD CAx development system.              *
 *                                                                         *
 *   This library is free software; you can redistribute it and/or         *
 *   modify it under the terms of the GNU Library General Public           *
 *   License as published by the Free Software Foundation; either          *
 *   version 2 of the License, or (at your option) any later version.      *
 *                                                                         *
 *   This library  is distributed in the hope that it will be useful,      *
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of        *
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the         *
 *   GNU Library General Public License for more details.                  *
 *                                                                         *
 *   You should have received a copy of the GNU Library General Public     *
 *   License along with this library; see the file COPYING.LIB. If not,    *
 *   write to the Free Software Foundation, Inc., 59 Temple Place,         *
 *   Suite 330, Boston, MA  02111-1307, USA                                *
 *                                                                         *
 ***************************************************************************/


#include <QAction>
#include <QCoreApplication>
#include <QListWidget>
#include <QRegularExpression>
#include <QStringList>
#include <QTextEdit>
#include <QToolButton>

#include <Base/Console.h>
#include <Base/Interpreter.h>
#include <App/Document.h>
#include <App/DocumentObject.h>
#include <Gui/Selection/Selection.h>
#include <Mod/PartDesign/App/FeatureUnchamfer.h>

#include "ui_TaskUnchamferParameters.h"
#include "TaskUnchamferParameters.h"


using namespace PartDesignGui;
using namespace Gui;

/* TRANSLATOR PartDesignGui::TaskUnchamferParameters */

TaskUnchamferParameters::TaskUnchamferParameters(
    ViewProviderUnchamfer* UnchamferView,
    QWidget* parent
)
    : TaskDressUpParameters(UnchamferView, false, true, false, true, parent)
    , ui(new Ui_TaskUnchamferParameters)
{
    proxy = new QWidget(this);
    ui->setupUi(proxy);
    this->groupLayout()->addWidget(proxy);

    auto* unchamfer = UnchamferView->getObject<PartDesign::Unchamfer>();

    const std::vector<std::string> strings = unchamfer->Base.getSubValues();
    for (const auto& string : strings) {
        ui->listWidgetReferences->addItem(QString::fromStdString(string));
    }

    // clang-format off
    connect(ui->buttonRefSel, &QToolButton::toggled,
            this, &TaskUnchamferParameters::onButtonRefSel);

    createDeleteAction(ui->listWidgetReferences);
    connect(deleteAction, &QAction::triggered, this, &TaskUnchamferParameters::onRefDeleted);

    connect(ui->listWidgetReferences, &QListWidget::currentItemChanged,
            this, &TaskUnchamferParameters::setSelection);
    connect(ui->listWidgetReferences, &QListWidget::itemClicked,
            this, &TaskUnchamferParameters::setSelection);
    connect(ui->listWidgetReferences, &QListWidget::itemDoubleClicked,
            this, &TaskUnchamferParameters::doubleClicked);
    // clang-format on

    if (strings.empty()) {
        setSelectionMode(refSel);
    }
    else {
        hideOnError();
    }
    updateDetectionInfo();
}

void TaskUnchamferParameters::onSelectionChanged(const Gui::SelectionChanges& msg)
{
    if (msg.Type == Gui::SelectionChanges::AddSelection) {
        if (selectionMode == refSel) {
            referenceSelected(msg, ui->listWidgetReferences);
            updateDetectionInfo();
        }
    }
}

void TaskUnchamferParameters::setButtons(const selectionModes mode)
{
    ui->buttonRefSel->setChecked(mode == refSel);
    ui->buttonRefSel->setText(mode == refSel ? stopSelectionLabel() : startSelectionLabel());
}

void TaskUnchamferParameters::onRefDeleted()
{
    TaskDressUpParameters::deleteRef(ui->listWidgetReferences);
    updateDetectionInfo();
}

namespace
{

QString localizedChamferType(const QString& type)
{
    const auto t = [](const char* text) {
        return QCoreApplication::translate("PartDesignGui::TaskUnchamferParameters", text);
    };
    if (type == QStringLiteral("Unknown")) {
        return t("Unknown");
    }
    if (type == QStringLiteral("Equal distance")) {
        return t("Equal distance");
    }
    if (type == QStringLiteral("Two distances")) {
        return t("Two distances");
    }
    if (type == QStringLiteral("Distance and Angle")) {
        return t("Distance and Angle");
    }
    if (type == QStringLiteral("Multi-side")) {
        return t("Multi-side");
    }
    if (type == QStringLiteral("Mixed")) {
        return t("Mixed");
    }
    return type;
}

QString localizedChamferDetail(const QString& detail)
{
    const auto t = [](const char* text) {
        return QCoreApplication::translate("PartDesignGui::TaskUnchamferParameters", text);
    };
    static const QRegularExpression equalDistance(
        QStringLiteral("^Equal distance, Size=([^ ]+) mm, Angle=([^ ]+) deg$")
    );
    static const QRegularExpression twoDistances(
        QStringLiteral("^Two distances, Size=([^ ]+) mm, Size2=([^ ]+) mm, Angle=([^ ]+) deg$")
    );
    static const QRegularExpression distanceAngle(
        QStringLiteral(
            "^Distance and Angle, Size=([^ ]+) mm, Size2=([^ ]+) mm, Angle=([^ ]+) deg$"
        )
    );
    static const QRegularExpression multiSide(
        QStringLiteral("^Multi-side \\((\\d+) sides\\)$")
    );

    QRegularExpressionMatch match = equalDistance.match(detail);
    if (match.hasMatch()) {
        return t("Equal distance, Size=%1 mm, Angle=%2 deg")
            .arg(match.captured(1), match.captured(2));
    }
    match = twoDistances.match(detail);
    if (match.hasMatch()) {
        return t("Two distances, Size=%1 mm, Size2=%2 mm, Angle=%3 deg")
            .arg(match.captured(1), match.captured(2), match.captured(3));
    }
    match = distanceAngle.match(detail);
    if (match.hasMatch()) {
        return t("Distance and Angle, Size=%1 mm, Size2=%2 mm, Angle=%3 deg")
            .arg(match.captured(1), match.captured(2), match.captured(3));
    }
    match = multiSide.match(detail);
    if (match.hasMatch()) {
        return t("Multi-side (%1 sides)").arg(match.captured(1));
    }
    if (detail == QStringLiteral("Unknown")) {
        return localizedChamferType(detail);
    }
    return detail;
}

QString localizedChamferDetails(const QString& details)
{
    static const QRegularExpression faceLine(QStringLiteral("^Face(\\d+):\\s*(.*)$"));
    QStringList lines;
    for (const QString& line : details.split(QLatin1Char('\n'), Qt::SkipEmptyParts)) {
        const QString trimmed = line.trimmed();
        const QRegularExpressionMatch match = faceLine.match(trimmed);
        if (match.hasMatch()) {
            lines.append(
                QCoreApplication::translate(
                    "PartDesignGui::TaskUnchamferParameters",
                    "Face %1: %2"
                )
                    .arg(match.captured(1), localizedChamferDetail(match.captured(2)))
            );
        }
        else {
            lines.append(localizedChamferDetail(trimmed));
        }
    }
    return lines.join(QLatin1Char('\n'));
}

}  // namespace

void TaskUnchamferParameters::updateDetectionInfo()
{
    auto* unchamfer = getObject<PartDesign::Unchamfer>();
    if (!unchamfer) {
        ui->textEditDetected->clear();
        return;
    }

    QString text;
    if (unchamfer->isError()) {
        text = tr("Detection failed. See the report view for details.");
    }
    else {
        const std::string details = unchamfer->DetectedDetails.getStrValue();
        if (details.empty()) {
            if (unchamfer->Base.getSubValues().empty()) {
                text = tr("Select one or more chamfer faces.");
            }
            else {
                text = tr("No chamfer detected.");
            }
        }
        else {
            const QString type = localizedChamferType(
                QString::fromUtf8(unchamfer->DetectedType.getValueAsString())
            );
            const QString localizedDetails
                = localizedChamferDetails(QString::fromUtf8(details.c_str()).trimmed());
            text = tr("Type: %1\n%2").arg(type, localizedDetails);
        }
    }
    ui->textEditDetected->setPlainText(text);
}

TaskUnchamferParameters::~TaskUnchamferParameters()
{
    try {
        Gui::Selection().clearSelection();
        Gui::Selection().rmvSelectionGate();
    }
    catch (const Py::Exception&) {
        Base::PyException e;
        e.reportException();
    }
}

void TaskUnchamferParameters::changeEvent(QEvent* e)
{
    TaskBox::changeEvent(e);
    if (e->type() == QEvent::LanguageChange) {
        ui->retranslateUi(proxy);
        updateDetectionInfo();
    }
}

void TaskUnchamferParameters::apply()
{
    if (ui->listWidgetReferences->count() == 0) {
        std::string text = tr("Empty unchamfer created").toStdString();
        Base::Console().warning("{}\n", text);
    }
}

//**************************************************************************
// TaskDialog
//**************************************************************************

TaskDlgUnchamferParameters::TaskDlgUnchamferParameters(ViewProviderUnchamfer* UnchamferView)
    : TaskDlgDressUpParameters(UnchamferView)
{
    parameter = new TaskUnchamferParameters(UnchamferView);

    Content.push_back(parameter);
    Content.push_back(preview);
}

TaskDlgUnchamferParameters::~TaskDlgUnchamferParameters() = default;

bool TaskDlgUnchamferParameters::accept()
{
    auto obj = getObject();
    if (!obj->isError()) {
        getViewObject()->showPreviousFeature(false);
    }

    return TaskDlgDressUpParameters::accept();
}

#include "moc_TaskUnchamferParameters.cpp"
