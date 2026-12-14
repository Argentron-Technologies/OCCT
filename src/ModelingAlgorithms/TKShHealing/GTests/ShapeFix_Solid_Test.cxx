// Copyright (c) 2026 OPEN CASCADE SAS
//
// This file is part of Open CASCADE Technology software library.
//
// This library is free software; you can redistribute it and/or modify it under
// the terms of the GNU Lesser General Public License version 2.1 as published
// by the Free Software Foundation, with special exception defined in the file
// OCCT_LGPL_EXCEPTION.txt. Consult the file LICENSE_LGPL_21.txt included in OCCT
// distribution for complete text of the license and disclaimer of any warranty.
//
// Alternatively, this file may be used under the terms of Open CASCADE
// commercial license or contractual agreement.

#include <Message_ProgressRange.hxx>
#include <ShapeFix_Solid.hxx>

#include <BRep_Builder.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <GProp_GProps.hxx>
#include <gp_Pnt.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>

#include <gtest/gtest.h>

#include <cmath>

// A box of side 20 and the sphere of radius 10 inscribed in it, its faces given as one
// shell, as some STEP files give a solid with a cavity. The sphere touches the box at
// its poles, its vertices, and at a third vertex left within its face, all of them on
// the box: it is a cavity all the same, and one solid with two shells comes out.
TEST(ShapeFix_SolidTest, CavityTouchingAtItsVertices)
{
  const double aRadius = 10.0;
  BRep_Builder aBuilder;
  TopoDS_Shell aShell;
  aBuilder.MakeShell(aShell);
  const TopoDS_Shape aBox =
    BRepPrimAPI_MakeBox(gp_Pnt(-aRadius, -aRadius, -aRadius), 2 * aRadius, 2 * aRadius, 2 * aRadius)
      .Shape();
  for (TopExp_Explorer anExp(aBox, TopAbs_FACE); anExp.More(); anExp.Next())
  {
    aBuilder.Add(aShell, anExp.Current());
  }
  TopoDS_Face aSphere =
    TopoDS::Face(TopExp_Explorer(BRepPrimAPI_MakeSphere(aRadius).Shape(), TopAbs_FACE).Current());
  TopoDS_Vertex aTouch;
  aBuilder.MakeVertex(aTouch, gp_Pnt(aRadius, 0.0, 0.0), 1.0e-7);
  aSphere.Free(true);
  aBuilder.Add(aSphere, aTouch.Oriented(TopAbs_INTERNAL));
  aBuilder.Add(aShell, aSphere.Reversed());
  TopoDS_Solid aSolid;
  aBuilder.MakeSolid(aSolid);
  aBuilder.Add(aSolid, aShell);

  ShapeFix_Solid aFix(aSolid);
  aFix.Perform();
  const TopoDS_Shape aResult = aFix.Shape();

  int aNbSolids = 0, aNbShells = 0;
  for (TopExp_Explorer anExp(aResult, TopAbs_SOLID); anExp.More(); anExp.Next())
  {
    ++aNbSolids;
  }
  for (TopExp_Explorer anExp(aResult, TopAbs_SHELL); anExp.More(); anExp.Next())
  {
    ++aNbShells;
  }
  EXPECT_EQ(aNbSolids, 1);
  EXPECT_EQ(aNbShells, 2);
  EXPECT_TRUE(BRepCheck_Analyzer(aResult).IsValid());

  GProp_GProps aProps;
  BRepGProp::VolumeProperties(aResult, aProps);
  const double anExact = std::pow(2 * aRadius, 3) - 4.0 / 3.0 * M_PI * std::pow(aRadius, 3);
  EXPECT_NEAR(aProps.Mass(), anExact, 1.0e-6 * anExact);
}
