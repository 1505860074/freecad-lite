# SPDX-License-Identifier: LGPL-2.1-or-later
# SPDX-FileCopyrightText: 2026 FreeCAD contributors
# SPDX-FileNotice: Part of the FreeCAD project.

import unittest

import FreeCAD as App
import Part
import Sketcher


class TestSketchOpenGeometryCleanup(unittest.TestCase):
    def setUp(self):
        self.Doc = App.newDocument("SketchOpenGeometryCleanupTest")

    def tearDown(self):
        App.closeDocument(self.Doc.Name)

    def _addLine(self, sketch, x1, y1, x2, y2, construction=False):
        return sketch.addGeometry(
            Part.LineSegment(App.Vector(x1, y1, 0), App.Vector(x2, y2, 0)),
            construction,
        )

    def test_open_chain_is_removed(self):
        sketch = self.Doc.addObject("Sketcher::SketchObject", "Sketch")
        self._addLine(sketch, 0, 0, 1, 0)
        self._addLine(sketch, 1, 0, 1, 1)
        self._addLine(sketch, 1, 1, 0, 1)

        removed = sketch.removeUnclosedGeometry()

        self.assertEqual(removed, 3)
        self.assertEqual(sketch.GeometryCount, 0)

    def test_construction_geometry_is_preserved(self):
        sketch = self.Doc.addObject("Sketcher::SketchObject", "Sketch")
        self._addLine(sketch, 0, 0, 1, 0)
        self._addLine(sketch, 0, 0, 0, 1, construction=True)

        removed = sketch.removeUnclosedGeometry()

        self.assertEqual(removed, 1)
        self.assertEqual(sketch.GeometryCount, 1)
        self.assertTrue(sketch.getConstruction(0))

    def test_overextended_edge_is_trimmed(self):
        sketch = self.Doc.addObject("Sketcher::SketchObject", "Sketch")
        self._addLine(sketch, 0, 0, 1, 0)
        self._addLine(sketch, 1, 0, 1, 1)
        self._addLine(sketch, 0, 1, 0, 0)
        top_id = self._addLine(sketch, 0, 1, 2, 1)

        self.assertEqual(sketch.removeUnclosedGeometry(), 1)
        self.assertEqual(sketch.GeometryCount, 4)
        end_point = sketch.getPoint(top_id, 2)
        self.assertAlmostEqual(end_point.x, 1.0, places=5)
        self.assertAlmostEqual(end_point.y, 1.0, places=5)


if __name__ == "__main__":
    unittest.main()
