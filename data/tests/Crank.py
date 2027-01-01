#import rpdb2
#rpdb2.start_embedded_debugger("test")
import FreeCAD
import Part
from FreeCAD import Base

circ1 = Part.makeCircle(5, FreeCAD.Vector(10, 18, 10), FreeCAD.Vector(1, 0, 0))

circ2 = Part.makeCircle(5)


def DrawMyPart(points, extrude):
    closed_points = list(points)
    if closed_points[0] != closed_points[-1]:
        closed_points.append(closed_points[0])
    wire = Part.makePolygon(closed_points)
    face1 = Part.Face(wire)
    body1 = face1.extrude(extrude)
    Part.show(body1)

# part1
DrawMyPart([
    FreeCAD.Vector(0,0,0),
    FreeCAD.Vector(45,0,0),
    FreeCAD.Vector(45,20,0),
    FreeCAD.Vector(0,20,0),
    ], Base.Vector(0,0,4))
DrawMyPart([
    FreeCAD.Vector(0,20,0),
    FreeCAD.Vector(0,180,0),
    FreeCAD.Vector(25,180,0),
    FreeCAD.Vector(25,20,0),
    ], Base.Vector(0,0,4))
DrawMyPart([
    FreeCAD.Vector(0,180,0),
    FreeCAD.Vector(0,200,0),
    FreeCAD.Vector(45,200,0),
    FreeCAD.Vector(45,180,0),
    ], Base.Vector(0,0,4))

DrawMyPart([
    FreeCAD.Vector(25,20,0),
    FreeCAD.Vector(25,180,0),
     FreeCAD.Vector(25,180,9.2),
     FreeCAD.Vector(25,20,9.2),
    ], Base.Vector(0,0,4))


# part2
points=[
    FreeCAD.Vector(45,200,0),
    FreeCAD.Vector(68,200,25),
    FreeCAD.Vector(68,0,25),
    FreeCAD.Vector(45,0,0),
    FreeCAD.Vector(45,200,0),
]
DrawMyPart([
    FreeCAD.Vector(45,200,0),
    FreeCAD.Vector(68,200,25),
    FreeCAD.Vector(68,180,25),
    FreeCAD.Vector(45,180,0),
    ], Base.Vector(0,0,4))
DrawMyPart([
    FreeCAD.Vector(68,180,25),
    FreeCAD.Vector(56.7,180,13),
    FreeCAD.Vector(56.7,20,13),
    FreeCAD.Vector(68,20,25),
    ], Base.Vector(0,0,4))
DrawMyPart([
    FreeCAD.Vector(45,0,0),
    FreeCAD.Vector(68,0,25),
    FreeCAD.Vector(68,20,25),
    FreeCAD.Vector(45,20,0),
    ], Base.Vector(0,0,4))

DrawMyPart([
     FreeCAD.Vector(25,20,0),
     FreeCAD.Vector(45,20,0),
     FreeCAD.Vector(45,20,9.2),
     FreeCAD.Vector(25,20,9.2),
     ], Base.Vector(0,0,4))
DrawMyPart([
     FreeCAD.Vector(25,180,0),
     FreeCAD.Vector(45,180,0),
     FreeCAD.Vector(45,180,9.2),
     FreeCAD.Vector(25,180,9.2),
     ], Base.Vector(0,0,4))


# part3
DrawMyPart([
    FreeCAD.Vector(68,200,25),
    FreeCAD.Vector(68,200,35),
    FreeCAD.Vector(68,0,35),
    FreeCAD.Vector(68,0,25),
    FreeCAD.Vector(68,200,25),
    ], Base.Vector(0,0,4))


circ1= Draft.makeCircle(
    5,
    Base.Placement(10,18,10),
    FreeCAD.Vector(1,0,0))

circ2 = Draft.makeCircle(5)