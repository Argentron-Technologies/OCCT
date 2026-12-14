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

#include <GeomPlate_BuildPlateSurface.hxx>
#include <GeomPlate_CurveConstraint.hxx>
#include <GeomPlate_PointConstraint.hxx>
#include <GeomPlate_Surface.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <NCollection_Array1.hxx>
#include <TopoDS_Edge.hxx>
#include <gp_Pnt.hxx>

#include <gtest/gtest.h>

namespace
{
TopoDS_Edge createBezierEdge(const gp_Pnt& theP1, const gp_Pnt& theP2, const gp_Pnt& theP3)
{
  NCollection_Array1<gp_Pnt> aPoles(1, 3);
  aPoles(1) = theP1;
  aPoles(2) = theP2;
  aPoles(3) = theP3;
  return BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(aPoles)).Edge();
}

void addCurveConstraint(GeomPlate_BuildPlateSurface& theBuilder, const TopoDS_Edge& theEdge)
{
  occ::handle<BRepAdaptor_Curve>      aCurve        = new BRepAdaptor_Curve(theEdge);
  const occ::handle<Adaptor3d_Curve>& aCurveAdaptor = aCurve;
  theBuilder.Add(new GeomPlate_CurveConstraint(aCurveAdaptor, 0));
}
} // namespace

TEST(GeomPlate_BuildPlateSurface, OCC525_PerformWithoutConstraints)
{
  GeomPlate_BuildPlateSurface aBuilder;
  aBuilder.Perform();

  // TODO: IsDone() returns true due to Plate_Plate::Init() setting OK=true,
  // which is semantically wrong. Fixing this (finding #30) caused regressions
  // in blend/filling DRAW tests. Needs investigation.
  EXPECT_TRUE(aBuilder.IsDone());
  EXPECT_TRUE(aBuilder.Surface().IsNull())
    << "Surface should be null when Perform() is called without constraints";
}

// Regression test for bug #19: Surface() must be null after failed recomputation.
// After Init() + empty Perform(), stale surface must not be observable.
TEST(GeomPlate_BuildPlateSurface, Perform_ClearsStaleResult)
{
  GeomPlate_BuildPlateSurface aBuilder(3, 10, 3, 1.e-5, 1.e-4, 0.01, 0.1, false);

  // Add point constraints and solve.
  aBuilder.Add(new GeomPlate_PointConstraint(gp_Pnt(0, 0, 0), 0));
  aBuilder.Add(new GeomPlate_PointConstraint(gp_Pnt(1, 0, 0), 0));
  aBuilder.Add(new GeomPlate_PointConstraint(gp_Pnt(0, 1, 0), 0));
  aBuilder.Add(new GeomPlate_PointConstraint(gp_Pnt(1, 1, 0.1), 0));
  aBuilder.Perform();

  // Init clears constraints, then Perform with no constraints must
  // produce null surface (not stale result from the previous solve).
  aBuilder.Init();
  aBuilder.Perform();
  EXPECT_TRUE(aBuilder.IsDone());
  EXPECT_TRUE(aBuilder.Surface().IsNull()) << "Surface must be null after Init() + empty Perform()";
}

// The given initial surface is a small piece of plane far from the curves: they do not
// project on it, and there is no other initial surface. No surface is built.
TEST(GeomPlate_BuildPlateSurface, Perform_CurvesNotOnGivenSurface_NoSurface)
{
  GeomPlate_BuildPlateSurface   aBuilder(3, 15, 2);
  const occ::handle<Geom_Plane> aPlane =
    new Geom_Plane(gp_Pln(gp_Pnt(0., 0., 0.), gp_Dir(0., 0., 1.)));
  aBuilder.LoadInitSurface(new Geom_RectangularTrimmedSurface(aPlane, 0., 1., 0., 1.));
  addCurveConstraint(
    aBuilder,
    createBezierEdge(gp_Pnt(10., 10., 0.), gp_Pnt(11., 10., 1.), gp_Pnt(12., 10., 0.)));
  addCurveConstraint(
    aBuilder,
    createBezierEdge(gp_Pnt(12., 10., 0.), gp_Pnt(12., 11., 1.), gp_Pnt(12., 12., 0.)));
  addCurveConstraint(
    aBuilder,
    createBezierEdge(gp_Pnt(12., 12., 0.), gp_Pnt(11., 12., 1.), gp_Pnt(10., 12., 0.)));
  addCurveConstraint(
    aBuilder,
    createBezierEdge(gp_Pnt(10., 12., 0.), gp_Pnt(10., 11., 1.), gp_Pnt(10., 10., 0.)));

  aBuilder.Perform();
  EXPECT_TRUE(aBuilder.Surface().IsNull());
}
