// Copyright (c) 2025 OPEN CASCADE SAS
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

#include <gtest/gtest.h>

#include <BRepOffsetAPI_MakeOffset.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include <BRepOffset_Analyse.hxx>
#include <BRepOffset_Error.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <gp_Ax1.hxx>
#include <gp_Trsf.hxx>
#include <gp.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRep_Tool.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <Geom_Circle.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <gp_Sphere.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>
#include <gp_Pnt.hxx>
#include <gp_XYZ.hxx>
#include <gp_Pln.hxx>
#include <NCollection_Array1.hxx>
#include <NCollection_Array2.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <TopExp_Explorer.hxx>
#include <NCollection_List.hxx>
#include <Precision.hxx>

#include <cmath>
#include <array>
#include <utility>

TEST(BRepOffset_AnalyseTest, ConstructionContinuityOfSplineFace)
{
  BRepBuilderAPI_MakeFace aFirstMaker(gp_Pln(gp::XOY()), 0.0, 1.0, -1.0, 0.0);
  ASSERT_TRUE(aFirstMaker.IsDone());
  const TopoDS_Face                            aFirstFace = aFirstMaker.Face();
  const std::array<std::pair<double, bool>, 3> aCases = {{{0.0, true}, {0.03, true}, {0.2, false}}};
  for (const auto& [anAngle, aTangentExpected] : aCases)
  {
    NCollection_Array2<gp_Pnt> aPoles(1, 2, 1, 2);
    for (int anIndex = 1; anIndex <= 2; ++anIndex)
    {
      aPoles(anIndex, 1) = gp_Pnt(anIndex - 1.0, 0.0, 0.0);
      aPoles(anIndex, 2) = gp_Pnt(anIndex - 1.0, std::cos(anAngle), std::sin(anAngle));
    }
    const occ::handle<Geom_BezierSurface> aSurface = new Geom_BezierSurface(aPoles);
    BRepBuilderAPI_MakeFace               aSecondMaker(aSurface, Precision::Confusion());
    ASSERT_TRUE(aSecondMaker.IsDone());
    const TopoDS_Face     aSecondFace = aSecondMaker.Face();
    BRepBuilderAPI_Sewing aSewing(Precision::Confusion());
    aSewing.Add(aFirstFace);
    aSewing.Add(aSecondFace);
    aSewing.Perform();
    const TopoDS_Shape& aShell = aSewing.SewedShape();
    ASSERT_FALSE(aShell.IsNull());
    ASSERT_TRUE(BRepCheck_Analyzer(aShell).IsValid());

    for (const double aClassificationAngle : {1.0e-4, 0.01})
    {
      BRepOffset_Analyse anAnalysis(aShell, aClassificationAngle);
      ASSERT_TRUE(anAnalysis.IsDone());
      int aNbSharedEdges = 0;
      for (TopExp_Explorer anEdges(aShell, TopAbs_EDGE); anEdges.More(); anEdges.Next())
      {
        const TopoDS_Edge& anEdge = TopoDS::Edge(anEdges.Current());
        if (anAnalysis.Ancestors(anEdge).Size() != 2)
        {
          continue;
        }
        ++aNbSharedEdges;
        const NCollection_List<BRepOffset_Interval>& anIntervals = anAnalysis.Type(anEdge);
        ASSERT_EQ(anIntervals.Size(), 1);
        EXPECT_EQ(anIntervals.First().Type() == ChFiDS_Tangential, aTangentExpected);
      }
      EXPECT_EQ(aNbSharedEdges, 2);
    }
  }
}

//=================================================================================================
// Helper function to create a circular wire
//=================================================================================================

static TopoDS_Wire MakeCircularWire(const gp_Pnt& theCenter,
                                    const gp_Dir& theNormal,
                                    double        theRadius)
{
  gp_Ax2  anAxis(theCenter, theNormal);
  gp_Circ aCirc(anAxis, theRadius);

  BRepBuilderAPI_MakeEdge anEdgeMaker(aCirc);
  if (!anEdgeMaker.IsDone())
  {
    return TopoDS_Wire();
  }

  BRepBuilderAPI_MakeWire aWireMaker(anEdgeMaker.Edge());
  if (!aWireMaker.IsDone())
  {
    return TopoDS_Wire();
  }

  return aWireMaker.Wire();
}

//! Performs a planar circular-wire offset.
//! @param theDiameter circle diameter
//! @param theOffset signed offset distance
//! @return true if the offset operation completed successfully
static bool IsCircularWireOffsetDone(const double theDiameter, const double theOffset)
{
  const TopoDS_Wire aWire =
    MakeCircularWire(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0), theDiameter / 2.0);
  if (aWire.IsNull())
  {
    return false;
  }

  BRepOffsetAPI_MakeOffset anOffsetMaker;
  anOffsetMaker.Init(GeomAbs_Intersection);
  anOffsetMaker.AddWire(aWire);
  anOffsetMaker.Perform(theOffset);
  return anOffsetMaker.IsDone();
}

//=================================================================================================
// Helper function to create a rectangular wire
//=================================================================================================

static TopoDS_Wire MakeRectangularWire(const gp_Pnt& theCenter,
                                       const gp_Dir& theNormal,
                                       double        theWidth,
                                       double        theHeight)
{
  // Create rectangle centered at theCenter in a plane with theNormal
  gp_Ax2 anAxis(theCenter, theNormal);
  gp_Dir aXDir = anAxis.XDirection();
  gp_Dir aYDir = anAxis.YDirection();

  double aHalfW = theWidth / 2.0;
  double aHalfH = theHeight / 2.0;

  gp_Pnt aP1 = theCenter.Translated(gp_Vec(aXDir) * (-aHalfW) + gp_Vec(aYDir) * (-aHalfH));
  gp_Pnt aP2 = theCenter.Translated(gp_Vec(aXDir) * (aHalfW) + gp_Vec(aYDir) * (-aHalfH));
  gp_Pnt aP3 = theCenter.Translated(gp_Vec(aXDir) * (aHalfW) + gp_Vec(aYDir) * (aHalfH));
  gp_Pnt aP4 = theCenter.Translated(gp_Vec(aXDir) * (-aHalfW) + gp_Vec(aYDir) * (aHalfH));

  BRepBuilderAPI_MakeWire aWireMaker;
  aWireMaker.Add(BRepBuilderAPI_MakeEdge(aP1, aP2).Edge());
  aWireMaker.Add(BRepBuilderAPI_MakeEdge(aP2, aP3).Edge());
  aWireMaker.Add(BRepBuilderAPI_MakeEdge(aP3, aP4).Edge());
  aWireMaker.Add(BRepBuilderAPI_MakeEdge(aP4, aP1).Edge());

  if (!aWireMaker.IsDone())
  {
    return TopoDS_Wire();
  }

  return aWireMaker.Wire();
}

//=================================================================================================
// Test: Loft from circle to rectangle - thickness operation
// This test reproduces a regression introduced by commit 44be1230391
// where a "mixed connectivity" error is incorrectly reported for valid loft geometry.
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToRectangleLoft)
{
  // Create a circular wire at Z=0
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);
  double aRadius = 50.0;

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, aRadius);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  // Create a rectangular wire at Z=100
  gp_Pnt aRectCenter(0, 0, 100);
  double aWidth  = 80.0;
  double aHeight = 60.0;

  TopoDS_Wire aRectWire = MakeRectangularWire(aRectCenter, aNormal, aWidth, aHeight);
  ASSERT_FALSE(aRectWire.IsNull()) << "Failed to create rectangular wire";

  // Create loft (thru sections) from circle to rectangle
  BRepOffsetAPI_ThruSections aLoftMaker(true,   // isSolid
                                        false); // isRuled
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(aRectWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();
  ASSERT_FALSE(aLoftShape.IsNull()) << "Loft shape is null";

  // Verify loft shape is valid
  BRepCheck_Analyzer aChecker(aLoftShape);
  EXPECT_TRUE(aChecker.IsValid()) << "Loft shape is not valid";

  // Attempt thickness operation (this is where the regression occurs)
  double                         anOffset = 2.0;
  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   anOffset,
                                   1.0e-3, // tolerance
                                   BRepOffset_Skin,
                                   false, // intersection
                                   false, // selfInter
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  // The operation should succeed - this is valid geometry
  // Regression: commit 44be1230391 causes this to fail with BRepOffset_MixedConnectivity
  EXPECT_TRUE(aThickMaker.IsDone())
    << "ThickSolid operation failed. This may be a regression from commit 44be1230391 "
    << "where CheckMixedContinuity incorrectly flags valid loft geometry as having "
    << "mixed connectivity.";

  if (aThickMaker.IsDone())
  {
    TopoDS_Shape aThickShape = aThickMaker.Shape();
    // Note: Shape may be null even if IsDone() is true in some edge cases
    if (!aThickShape.IsNull())
    {
      BRepCheck_Analyzer aThickChecker(aThickShape);
      EXPECT_TRUE(aThickChecker.IsValid()) << "Thick solid shape is not valid";
    }
  }
}

//=================================================================================================
// Test: Loft from circle to rectangle - thickness with intersection mode
// Intersection mode was specifically mentioned in the original bug report (0030055)
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToRectangleLoft_IntersectionMode)
{
  // Create a circular wire at Z=0
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);
  double aRadius = 50.0;

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, aRadius);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  // Create a rectangular wire at Z=100
  gp_Pnt aRectCenter(0, 0, 100);
  double aWidth  = 80.0;
  double aHeight = 60.0;

  TopoDS_Wire aRectWire = MakeRectangularWire(aRectCenter, aNormal, aWidth, aHeight);
  ASSERT_FALSE(aRectWire.IsNull()) << "Failed to create rectangular wire";

  // Create loft (thru sections) from circle to rectangle
  BRepOffsetAPI_ThruSections aLoftMaker(true,   // isSolid
                                        false); // isRuled
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(aRectWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();
  ASSERT_FALSE(aLoftShape.IsNull()) << "Loft shape is null";

  // Attempt thickness operation with intersection mode
  double                         anOffset = 2.0;
  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   anOffset,
                                   1.0e-3, // tolerance
                                   BRepOffset_Skin,
                                   true,  // intersection mode
                                   false, // selfInter
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  // The operation should succeed - this is valid geometry
  EXPECT_TRUE(aThickMaker.IsDone()) << "ThickSolid operation with intersection mode failed. "
                                    << "This may be a regression from commit 44be1230391.";

  if (aThickMaker.IsDone())
  {
    TopoDS_Shape aThickShape = aThickMaker.Shape();
    // Note: Shape may be null even if IsDone() is true in some edge cases
    if (!aThickShape.IsNull())
    {
      BRepCheck_Analyzer aThickChecker(aThickShape);
      EXPECT_TRUE(aThickChecker.IsValid()) << "Thick solid shape is not valid";
    }
  }
}

//=================================================================================================
// Test: Simple box thickness - should always work (baseline test)
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_SimpleBox_Baseline)
{
  // Create a simple rectangular wire
  gp_Pnt aCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aWire = MakeRectangularWire(aCenter, aNormal, 100.0, 100.0);
  ASSERT_FALSE(aWire.IsNull()) << "Failed to create rectangular wire";

  // Extrude to make a box-like solid
  BRepOffsetAPI_ThruSections aLoftMaker(true, true);

  gp_Pnt      aTopCenter(0, 0, 50);
  TopoDS_Wire aTopWire = MakeRectangularWire(aTopCenter, aNormal, 100.0, 100.0);
  ASSERT_FALSE(aTopWire.IsNull()) << "Failed to create top wire";

  aLoftMaker.AddWire(aWire);
  aLoftMaker.AddWire(aTopWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create ruled solid";

  TopoDS_Shape aShape = aLoftMaker.Shape();

  // Thickness operation on ruled surface between two rectangles
  double                         anOffset = 2.0;
  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aShape,
                                   aFacesToRemove,
                                   anOffset,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  EXPECT_TRUE(aThickMaker.IsDone()) << "ThickSolid on simple ruled solid failed";

  if (aThickMaker.IsDone())
  {
    TopoDS_Shape aThickShape = aThickMaker.Shape();
    EXPECT_FALSE(aThickShape.IsNull()) << "Thick solid shape is null";
  }
}

//=================================================================================================
// Helper function to create an elliptical wire
//=================================================================================================

static TopoDS_Wire MakeEllipticalWire(const gp_Pnt& theCenter,
                                      const gp_Dir& theNormal,
                                      double        theMajorRadius,
                                      double        theMinorRadius)
{
  gp_Ax2   anAxis(theCenter, theNormal);
  gp_Elips anEllipse(anAxis, theMajorRadius, theMinorRadius);

  BRepBuilderAPI_MakeEdge anEdgeMaker(anEllipse);
  if (!anEdgeMaker.IsDone())
  {
    return TopoDS_Wire();
  }

  BRepBuilderAPI_MakeWire aWireMaker(anEdgeMaker.Edge());
  if (!aWireMaker.IsDone())
  {
    return TopoDS_Wire();
  }

  return aWireMaker.Wire();
}

//=================================================================================================
// Helper function to create a polygonal wire (regular polygon)
//=================================================================================================

static TopoDS_Wire MakePolygonalWire(const gp_Pnt& theCenter,
                                     const gp_Dir& theNormal,
                                     double        theRadius,
                                     int           theNbSides)
{
  gp_Ax2 anAxis(theCenter, theNormal);
  gp_Dir aXDir = anAxis.XDirection();
  gp_Dir aYDir = anAxis.YDirection();

  BRepBuilderAPI_MakePolygon aPolygon;

  for (int i = 0; i <= theNbSides; ++i)
  {
    double anAngle = 2.0 * M_PI * i / theNbSides;
    gp_Pnt aPnt    = theCenter.Translated(gp_Vec(aXDir) * theRadius * cos(anAngle)
                                          + gp_Vec(aYDir) * theRadius * sin(anAngle));
    aPolygon.Add(aPnt);
  }

  aPolygon.Close();

  if (!aPolygon.IsDone())
  {
    return TopoDS_Wire();
  }

  return aPolygon.Wire();
}

//=================================================================================================
// Test: Loft from circle to ellipse - smooth transition, should work
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToEllipseLoft)
{
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, 50.0);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  gp_Pnt      anEllipseCenter(0, 0, 100);
  TopoDS_Wire anEllipseWire = MakeEllipticalWire(anEllipseCenter, aNormal, 60.0, 40.0);
  ASSERT_FALSE(anEllipseWire.IsNull()) << "Failed to create elliptical wire";

  BRepOffsetAPI_ThruSections aLoftMaker(true, false);
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(anEllipseWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();
  ASSERT_FALSE(aLoftShape.IsNull()) << "Loft shape is null";

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   2.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  // Circle to ellipse is a smooth transition - should work
  EXPECT_TRUE(aThickMaker.IsDone())
    << "ThickSolid on circle-to-ellipse loft failed. "
    << "This is a smooth transition and should not trigger mixed connectivity.";
}

//=================================================================================================
// Test: Loft from circle to hexagon - sharp corners transition
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToHexagonLoft)
{
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, 50.0);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  gp_Pnt      aHexCenter(0, 0, 100);
  TopoDS_Wire aHexWire = MakePolygonalWire(aHexCenter, aNormal, 50.0, 6);
  ASSERT_FALSE(aHexWire.IsNull()) << "Failed to create hexagonal wire";

  BRepOffsetAPI_ThruSections aLoftMaker(true, false);
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(aHexWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();
  ASSERT_FALSE(aLoftShape.IsNull()) << "Loft shape is null";

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   2.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  // Circle to hexagon creates transitional geometry
  EXPECT_TRUE(aThickMaker.IsDone()) << "ThickSolid on circle-to-hexagon loft failed. "
                                    << "This may be affected by the mixed connectivity regression.";
}

//=================================================================================================
// Test: Loft from circle to square - 4 corners, most problematic case
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToSquareLoft)
{
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, 50.0);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  gp_Pnt      aSquareCenter(0, 0, 100);
  TopoDS_Wire aSquareWire = MakeRectangularWire(aSquareCenter, aNormal, 80.0, 80.0);
  ASSERT_FALSE(aSquareWire.IsNull()) << "Failed to create square wire";

  BRepOffsetAPI_ThruSections aLoftMaker(true, false);
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(aSquareWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();
  ASSERT_FALSE(aLoftShape.IsNull()) << "Loft shape is null";

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   2.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  // Circle to square is similar to circle to rectangle
  EXPECT_TRUE(aThickMaker.IsDone()) << "ThickSolid on circle-to-square loft failed. "
                                    << "This is a regression from commit 44be1230391.";
}

//=================================================================================================
// Test: Loft from ellipse to rectangle - both have different aspect ratios
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_EllipseToRectangleLoft)
{
  gp_Dir aNormal(0, 0, 1);

  gp_Pnt      anEllipseCenter(0, 0, 0);
  TopoDS_Wire anEllipseWire = MakeEllipticalWire(anEllipseCenter, aNormal, 60.0, 30.0);
  ASSERT_FALSE(anEllipseWire.IsNull()) << "Failed to create elliptical wire";

  gp_Pnt      aRectCenter(0, 0, 100);
  TopoDS_Wire aRectWire = MakeRectangularWire(aRectCenter, aNormal, 100.0, 50.0);
  ASSERT_FALSE(aRectWire.IsNull()) << "Failed to create rectangular wire";

  BRepOffsetAPI_ThruSections aLoftMaker(true, false);
  aLoftMaker.AddWire(anEllipseWire);
  aLoftMaker.AddWire(aRectWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();
  ASSERT_FALSE(aLoftShape.IsNull()) << "Loft shape is null";

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   2.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  EXPECT_TRUE(aThickMaker.IsDone()) << "ThickSolid on ellipse-to-rectangle loft failed. "
                                    << "This may be affected by the mixed connectivity regression.";
}

//=================================================================================================
// Test: Loft with three sections - circle, ellipse, rectangle
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_ThreeSectionLoft)
{
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aCircleWire = MakeCircularWire(gp_Pnt(0, 0, 0), aNormal, 40.0);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  TopoDS_Wire anEllipseWire = MakeEllipticalWire(gp_Pnt(0, 0, 50), aNormal, 50.0, 35.0);
  ASSERT_FALSE(anEllipseWire.IsNull()) << "Failed to create elliptical wire";

  TopoDS_Wire aRectWire = MakeRectangularWire(gp_Pnt(0, 0, 100), aNormal, 80.0, 60.0);
  ASSERT_FALSE(aRectWire.IsNull()) << "Failed to create rectangular wire";

  BRepOffsetAPI_ThruSections aLoftMaker(true, false);
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(anEllipseWire);
  aLoftMaker.AddWire(aRectWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();
  ASSERT_FALSE(aLoftShape.IsNull()) << "Loft shape is null";

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   2.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  EXPECT_TRUE(aThickMaker.IsDone())
    << "ThickSolid on three-section loft failed. "
    << "Complex multi-section lofts are prone to mixed connectivity issues.";
}

//=================================================================================================
// Test: Ruled loft from circle to rectangle (should be less problematic)
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToRectangleLoft_Ruled)
{
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, 50.0);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  gp_Pnt      aRectCenter(0, 0, 100);
  TopoDS_Wire aRectWire = MakeRectangularWire(aRectCenter, aNormal, 80.0, 60.0);
  ASSERT_FALSE(aRectWire.IsNull()) << "Failed to create rectangular wire";

  // Use ruled mode (isRuled = true)
  BRepOffsetAPI_ThruSections aLoftMaker(true, true);
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(aRectWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create ruled loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();
  ASSERT_FALSE(aLoftShape.IsNull()) << "Loft shape is null";

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   2.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  // Ruled lofts produce different surface types and may behave differently
  EXPECT_TRUE(aThickMaker.IsDone()) << "ThickSolid on ruled circle-to-rectangle loft failed.";
}

//=================================================================================================
// Test: Small offset value - edge case for tolerance
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToRectangleLoft_SmallOffset)
{
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, 50.0);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  gp_Pnt      aRectCenter(0, 0, 100);
  TopoDS_Wire aRectWire = MakeRectangularWire(aRectCenter, aNormal, 80.0, 60.0);
  ASSERT_FALSE(aRectWire.IsNull()) << "Failed to create rectangular wire";

  BRepOffsetAPI_ThruSections aLoftMaker(true, false);
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(aRectWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();

  // Try with a very small offset
  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   0.5, // small offset
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  EXPECT_TRUE(aThickMaker.IsDone())
    << "ThickSolid with small offset failed on circle-to-rectangle loft.";
}

//=================================================================================================
// Test: Large offset value - stress test
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToRectangleLoft_LargeOffset)
{
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, 50.0);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  gp_Pnt      aRectCenter(0, 0, 100);
  TopoDS_Wire aRectWire = MakeRectangularWire(aRectCenter, aNormal, 80.0, 60.0);
  ASSERT_FALSE(aRectWire.IsNull()) << "Failed to create rectangular wire";

  BRepOffsetAPI_ThruSections aLoftMaker(true, false);
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(aRectWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();

  // Try with a larger offset
  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   10.0, // large offset
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  EXPECT_TRUE(aThickMaker.IsDone())
    << "ThickSolid with large offset failed on circle-to-rectangle loft.";
}

//=================================================================================================
// Test: Negative offset (inward thickness)
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToRectangleLoft_NegativeOffset)
{
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, 50.0);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  gp_Pnt      aRectCenter(0, 0, 100);
  TopoDS_Wire aRectWire = MakeRectangularWire(aRectCenter, aNormal, 80.0, 60.0);
  ASSERT_FALSE(aRectWire.IsNull()) << "Failed to create rectangular wire";

  BRepOffsetAPI_ThruSections aLoftMaker(true, false);
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(aRectWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();

  // Try with negative offset (inward)
  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   -2.0, // negative offset
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  EXPECT_TRUE(aThickMaker.IsDone())
    << "ThickSolid with negative offset failed on circle-to-rectangle loft.";
}

//=================================================================================================
// Test: Cylinder thickness - baseline for analytic surfaces (should always work)
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_Cylinder_Baseline)
{
  BRepPrimAPI_MakeCylinder aCylMaker(50.0, 100.0);
  TopoDS_Shape             aCylinder = aCylMaker.Shape();
  ASSERT_FALSE(aCylinder.IsNull()) << "Failed to create cylinder";

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aCylinder,
                                   aFacesToRemove,
                                   2.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  // Analytic surfaces should always work
  EXPECT_TRUE(aThickMaker.IsDone()) << "ThickSolid on cylinder failed - this is unexpected.";

  if (aThickMaker.IsDone())
  {
    BRepCheck_Analyzer aChecker(aThickMaker.Shape());
    EXPECT_TRUE(aChecker.IsValid()) << "Thick cylinder is not valid";
  }
}

//=================================================================================================
// Test: Sphere thickness - baseline for analytic surfaces
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_Sphere_Baseline)
{
  BRepPrimAPI_MakeSphere aSphereMaker(50.0);
  TopoDS_Shape           aSphere = aSphereMaker.Shape();
  ASSERT_FALSE(aSphere.IsNull()) << "Failed to create sphere";

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aSphere,
                                   aFacesToRemove,
                                   2.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  EXPECT_TRUE(aThickMaker.IsDone()) << "ThickSolid on sphere failed - this is unexpected.";

  if (aThickMaker.IsDone())
  {
    BRepCheck_Analyzer aChecker(aThickMaker.Shape());
    EXPECT_TRUE(aChecker.IsValid()) << "Thick sphere is not valid";
  }
}

//=================================================================================================
// Test: Fused box and cylinder - mixed analytic surfaces
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_FusedBoxCylinder)
{
  BRepPrimAPI_MakeBox aBoxMaker(100.0, 100.0, 50.0);
  TopoDS_Shape        aBox = aBoxMaker.Shape();
  ASSERT_FALSE(aBox.IsNull()) << "Failed to create box";

  BRepPrimAPI_MakeCylinder aCylMaker(gp_Ax2(gp_Pnt(50, 50, 50), gp_Dir(0, 0, 1)), 30.0, 50.0);
  TopoDS_Shape             aCyl = aCylMaker.Shape();
  ASSERT_FALSE(aCyl.IsNull()) << "Failed to create cylinder";

  BRepAlgoAPI_Fuse aFuser(aBox, aCyl);
  ASSERT_TRUE(aFuser.IsDone()) << "Failed to fuse shapes";

  TopoDS_Shape aFusedShape = aFuser.Shape();

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aFusedShape,
                                   aFacesToRemove,
                                   2.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  // Fused analytic surfaces should work
  EXPECT_TRUE(aThickMaker.IsDone()) << "ThickSolid on fused box+cylinder failed.";
}

//=================================================================================================
// Test: Very thin loft (small height) - edge case
// This tests that the algorithm doesn't crash on very thin lofts where edges may not
// have valid PCurves on all faces.
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToRectangle_ThinLoft)
{
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, 50.0);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  // Very small height - tests edge case behavior
  gp_Pnt      aRectCenter(0, 0, 10);
  TopoDS_Wire aRectWire = MakeRectangularWire(aRectCenter, aNormal, 80.0, 60.0);
  ASSERT_FALSE(aRectWire.IsNull()) << "Failed to create rectangular wire";

  BRepOffsetAPI_ThruSections aLoftMaker(true, false);
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(aRectWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create thin loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  // The operation may or may not succeed on very thin geometry,
  // but it must not crash
  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   1.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  // We don't require IsDone() to be true for very thin lofts,
  // but the algorithm must not crash. Shape validity is not guaranteed
  // for extreme edge cases like very thin geometry.
  // The primary goal of this test is to verify no crash occurs.
  (void)aThickMaker.IsDone(); // Suppress unused warning
}

//=================================================================================================
// Test: Tall loft (large height) - edge case
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToRectangle_TallLoft)
{
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, 50.0);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  // Very large height
  gp_Pnt      aRectCenter(0, 0, 500);
  TopoDS_Wire aRectWire = MakeRectangularWire(aRectCenter, aNormal, 80.0, 60.0);
  ASSERT_FALSE(aRectWire.IsNull()) << "Failed to create rectangular wire";

  BRepOffsetAPI_ThruSections aLoftMaker(true, false);
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(aRectWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create tall loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   2.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  EXPECT_TRUE(aThickMaker.IsDone()) << "ThickSolid on tall circle-to-rectangle loft failed.";
}

//=================================================================================================
// Test: Circle to triangle - most extreme corner case (3 corners)
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToTriangleLoft)
{
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, 50.0);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  gp_Pnt      aTriCenter(0, 0, 100);
  TopoDS_Wire aTriWire = MakePolygonalWire(aTriCenter, aNormal, 60.0, 3);
  ASSERT_FALSE(aTriWire.IsNull()) << "Failed to create triangular wire";

  BRepOffsetAPI_ThruSections aLoftMaker(true, false);
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(aTriWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   2.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  // Triangle has sharp 60-degree corners
  EXPECT_TRUE(aThickMaker.IsDone()) << "ThickSolid on circle-to-triangle loft failed. "
                                    << "Triangle corners create extreme curvature transitions.";
}

//=================================================================================================
// Test: Circle to octagon - many corners but more gradual
//=================================================================================================

TEST(BRepOffset_MakeOffsetTest, ThickSolid_CircleToOctagonLoft)
{
  gp_Pnt aCircleCenter(0, 0, 0);
  gp_Dir aNormal(0, 0, 1);

  TopoDS_Wire aCircleWire = MakeCircularWire(aCircleCenter, aNormal, 50.0);
  ASSERT_FALSE(aCircleWire.IsNull()) << "Failed to create circular wire";

  gp_Pnt      anOctCenter(0, 0, 100);
  TopoDS_Wire anOctWire = MakePolygonalWire(anOctCenter, aNormal, 55.0, 8);
  ASSERT_FALSE(anOctWire.IsNull()) << "Failed to create octagonal wire";

  BRepOffsetAPI_ThruSections aLoftMaker(true, false);
  aLoftMaker.AddWire(aCircleWire);
  aLoftMaker.AddWire(anOctWire);
  aLoftMaker.Build();

  ASSERT_TRUE(aLoftMaker.IsDone()) << "Failed to create loft";

  TopoDS_Shape aLoftShape = aLoftMaker.Shape();

  NCollection_List<TopoDS_Shape> aFacesToRemove;
  BRepOffsetAPI_MakeThickSolid   aThickMaker;

  aThickMaker.MakeThickSolidByJoin(aLoftShape,
                                   aFacesToRemove,
                                   2.0,
                                   1.0e-3,
                                   BRepOffset_Skin,
                                   false,
                                   false,
                                   GeomAbs_Intersection);
  aThickMaker.Build();

  // Octagon is closer to a circle, corners are less sharp
  EXPECT_TRUE(aThickMaker.IsDone()) << "ThickSolid on circle-to-octagon loft failed.";
}

TEST(BRepOffset_MakeOffsetTest, NegativeTaperOffsetOnSmallCircularWire)
{
  constexpr double aPadLength    = 3.0;
  constexpr double aTaperDegrees = -1.0;
  const double     anOffset      = std::tan(aTaperDegrees * M_PI / 180.0) * aPadLength;

  bool isDone = false;
  ASSERT_NO_THROW(isDone = IsCircularWireOffsetDone(2.0, anOffset));
  EXPECT_TRUE(isDone);
}

TEST(BRepOffset_MakeOffsetTest, NegativeTaperOffsetAboveSmallCircleBoundary)
{
  constexpr double aPadLength    = 3.0;
  constexpr double aTaperDegrees = -1.0;
  const double     anOffset      = std::tan(aTaperDegrees * M_PI / 180.0) * aPadLength;

  bool isDone = false;
  ASSERT_NO_THROW(isDone = IsCircularWireOffsetDone(2.01, anOffset));
  EXPECT_TRUE(isDone);
}

TEST(BRepOffset_MakeOffsetTest, NegativeTaperOffsetBelowSmallCircleBoundary)
{
  constexpr double aPadLength    = 3.0;
  constexpr double aTaperDegrees = -1.0;
  const double     anOffset      = std::tan(aTaperDegrees * M_PI / 180.0) * aPadLength;

  bool isDone = false;
  ASSERT_NO_THROW(isDone = IsCircularWireOffsetDone(1.0, anOffset));
  EXPECT_TRUE(isDone);
}

TEST(BRepOffset_MakeOffsetTest, PositiveOffsetOnSmallCircularWire)
{
  bool isDone = false;
  ASSERT_NO_THROW(isDone = IsCircularWireOffsetDone(2.0, 0.05));
  EXPECT_TRUE(isDone);
}

TEST(BRepOffset_MakeOffsetTest, CollapsedCircularWireOffsetIsNotDone)
{
  bool isDone = true;
  ASSERT_NO_THROW(isDone = IsCircularWireOffsetDone(2.0, -1.0));
  EXPECT_FALSE(isDone);
}

TEST(BRepOffset_MakeOffsetTest, ThickSolidDoesNotReportOpenShellsAsSuccess)
{
  const occ::handle<Geom_Ellipse> anEllipse = new Geom_Ellipse(gp_Ax2(), 15.0, 10.0);
  gp_Trsf                         aRotation;
  aRotation.SetRotation(gp_Ax1(gp::Origin(), gp::DX()), M_PI / 2.0);
  anEllipse->Transform(aRotation);
  BRepBuilderAPI_MakeEdge anEdge(anEllipse, 0.0, M_PI / 2.0);
  ASSERT_TRUE(anEdge.IsDone());
  BRepBuilderAPI_MakePolygon aPolygon(gp_Pnt(0.0, 0.0, 10.0),
                                      gp_Pnt(0.0, 0.0, -10.0),
                                      gp_Pnt(25.0, 0.0, -10.0),
                                      gp_Pnt(15.0, 0.0, 0.0));
  ASSERT_TRUE(aPolygon.IsDone());
  BRepBuilderAPI_MakeWire aWire(anEdge.Edge());
  aWire.Add(aPolygon.Wire());
  ASSERT_TRUE(aWire.IsDone());
  BRepBuilderAPI_MakeFace aFace(aWire.Wire(), true);
  ASSERT_TRUE(aFace.IsDone());
  BRepPrimAPI_MakeRevol aRevolution(aFace.Face(), gp_Ax1(gp::Origin(), gp::DZ()), M_PI / 2.0);
  ASSERT_TRUE(aRevolution.IsDone());
  ASSERT_TRUE(BRepCheck_Analyzer(aRevolution.Shape()).IsValid());

  BRepOffset_MakeOffset anOffset;
  anOffset.Initialize(aRevolution.Shape(),
                      1.0,
                      1.0e-7,
                      BRepOffset_Skin,
                      true,
                      false,
                      GeomAbs_Intersection);
  anOffset.AddFace(TopoDS::Face(aRevolution.FirstShape()));
  anOffset.AddFace(TopoDS::Face(aRevolution.LastShape()));
  anOffset.MakeThickSolid();
  if (anOffset.IsDone())
  {
    EXPECT_TRUE(BRepCheck_Analyzer(anOffset.Shape()).IsValid());
  }
  else
  {
    EXPECT_NE(anOffset.Error(), BRepOffset_NoError);
  }
}

TEST(BRepOffset_MakeOffsetTest, ThickSolidWithDegeneratePoleEdges)
{
  BRepPrimAPI_MakeSphere aSphere(5.0, -M_PI / 2.0, 40.0 * M_PI / 180.0, 2.0 * M_PI);
  const TopoDS_Shape     aShape = aSphere.Shape();
  ASSERT_TRUE(BRepCheck_Analyzer(aShape).IsValid());

  BRepOffset_MakeOffset anOffset;
  anOffset.Initialize(aShape, -1.0, 1.0e-7, BRepOffset_Skin, false, false, GeomAbs_Arc);
  size_t aRemovedFaces = 0;
  for (TopExp_Explorer anExp(aShape, TopAbs_FACE); anExp.More(); anExp.Next())
  {
    const TopoDS_Face aFace = TopoDS::Face(anExp.Current());
    if (BRepAdaptor_Surface(aFace).GetType() == GeomAbs_Plane)
    {
      anOffset.AddFace(aFace);
      ++aRemovedFaces;
    }
  }
  ASSERT_EQ(aRemovedFaces, 1u);
  anOffset.MakeThickSolid();
  ASSERT_TRUE(anOffset.IsDone());
  EXPECT_TRUE(BRepCheck_Analyzer(anOffset.Shape()).IsValid());
}

//==================================================================================================

TEST(BRepOffset_MakeOffsetTest, ArcOffset_SplitSplineConeKeepsSeamAtFirstFace)
{
  // Each construction has independent topology and may have a different hash traversal order.
  for (const double anAngle : {0.0, 0.5})
  {
    for (int aTrial = 0; aTrial < 8; ++aTrial)
    {
      SCOPED_TRACE(::testing::Message() << "angle " << anAngle << ", trial " << aTrial);
      NCollection_Array1<gp_Pnt> aPoles(1, 4);
      for (size_t anIndex = 0; anIndex < aPoles.Size(); ++anIndex)
      {
        const double aFraction   = static_cast<double>(anIndex) / 3.0;
        aPoles.ChangeAt(anIndex) = gp_Pnt(50.0 * aFraction, 0.0, 80.0 * (1.0 - aFraction));
      }
      NCollection_Array1<double> aKnots(1, 2);
      aKnots.ChangeAt(0) = 0.0;
      aKnots.ChangeAt(1) = 1.0;
      NCollection_Array1<int> aMultiplicities(1, 2);
      aMultiplicities.Init(4);
      const occ::handle<Geom_BSplineCurve> aMeridian =
        new Geom_BSplineCurve(aPoles, aKnots, aMultiplicities, 3);
      const occ::handle<Geom_SurfaceOfRevolution> aSurface =
        new Geom_SurfaceOfRevolution(aMeridian, gp::OZ());
      BRepBuilderAPI_MakeFace aFirstFace(aSurface,
                                         anAngle,
                                         anAngle + M_PI,
                                         0.0,
                                         1.0,
                                         Precision::Confusion());
      BRepBuilderAPI_MakeFace aSecondFace(aSurface,
                                          anAngle + M_PI,
                                          anAngle + 2.0 * M_PI,
                                          0.0,
                                          1.0,
                                          Precision::Confusion());
      ASSERT_TRUE(aFirstFace.IsDone());
      ASSERT_TRUE(aSecondFace.IsDone());
      BRepBuilderAPI_Sewing aSewing;
      aSewing.Add(aFirstFace.Face());
      aSewing.Add(aSecondFace.Face());
      aSewing.Perform();
      const TopoDS_Shape& aCone = aSewing.SewedShape();
      ASSERT_FALSE(aCone.IsNull());
      ASSERT_TRUE(BRepCheck_Analyzer(aCone).IsValid());

      BRepOffset_MakeOffset anOffset(aCone, 5.0, Precision::Confusion());
      ASSERT_TRUE(anOffset.IsDone());
      ASSERT_EQ(anOffset.Error(), BRepOffset_NoError);
      const TopoDS_Shape& aResult = anOffset.Shape();
      ASSERT_FALSE(aResult.IsNull());
      EXPECT_TRUE(BRepCheck_Analyzer(aResult, true, false, true).IsValid());
      int aNbSpheres = 0;
      int aNbFaces   = 0;
      for (TopExp_Explorer anExp(aResult, TopAbs_FACE); anExp.More(); anExp.Next())
      {
        ++aNbFaces;
        const BRepAdaptor_Surface aResultSurface(TopoDS::Face(anExp.Current()));
        if (aResultSurface.GetType() != GeomAbs_Sphere)
        {
          continue;
        }
        ++aNbSpheres;
        const gp_Sphere aSphere    = aResultSurface.Sphere();
        const gp_Dir&   aDirection = aSphere.Position().XDirection();
        EXPECT_NEAR(aDirection.X(), -std::cos(anAngle), Precision::Angular());
        EXPECT_NEAR(aDirection.Y(), -std::sin(anAngle), Precision::Angular());
        EXPECT_NEAR(aDirection.Z(), 0.0, Precision::Angular());
        EXPECT_NEAR(aSphere.Radius(), 5.0, Precision::Confusion());
        EXPECT_NEAR(aSphere.Location().Distance(gp_Pnt(0.0, 0.0, 80.0)),
                    0.0,
                    Precision::Confusion());
      }
      EXPECT_EQ(aNbSpheres, 1);
      EXPECT_EQ(aNbFaces, 3);
    }
  }
}

//==================================================================================================

namespace
{
//==================================================================================================

void makeOffsetOfSingleEdge(const occ::handle<Geom_Curve>& theCurve,
                            const gp_Pln&                  thePlane,
                            const double                   theFirst,
                            const double                   theLast,
                            const bool                     theIsReversed,
                            const double                   theOffset,
                            TopoDS_Shape&                  theResult)
{
  BRepBuilderAPI_MakeEdge anEdgeMaker(theCurve, theFirst, theLast);
  ASSERT_TRUE(anEdgeMaker.IsDone());

  TopoDS_Edge anEdge = anEdgeMaker.Edge();
  if (theIsReversed)
  {
    anEdge.Reverse();
  }
  BRepBuilderAPI_MakeWire aWireMaker(anEdge);
  ASSERT_TRUE(aWireMaker.IsDone());
  BRepBuilderAPI_MakeFace aFaceMaker(thePlane, aWireMaker.Wire());
  ASSERT_TRUE(aFaceMaker.IsDone());

  BRepOffsetAPI_MakeOffset anOffsetMaker(aFaceMaker.Face(), GeomAbs_Arc, true);
  anOffsetMaker.Perform(theOffset);
  ASSERT_TRUE(anOffsetMaker.IsDone());
  theResult = anOffsetMaker.Shape();
  ASSERT_FALSE(theResult.IsNull());
  EXPECT_TRUE(BRepCheck_Analyzer(theResult).IsValid());
}
} // namespace

TEST(BRepOffset_MakeOffsetTest, CircularOffset_UsesRequestedSide)
{
  constexpr double               anArcFirst    = 1.2 * M_PI;
  constexpr double               anArcLast     = 1.8 * M_PI;
  constexpr double               aSourceRadius = 30.0;
  const occ::handle<Geom_Circle> aCurve =
    new Geom_Circle(gp_Ax2(gp::Origin(), gp::DZ()), aSourceRadius);

  for (const bool isPlaneReversed : {false, true})
  {
    const gp_Pln aPlane(gp::Origin(), isPlaneReversed ? gp::DZ().Reversed() : gp::DZ());
    for (const bool isArc : {true, false})
    {
      const double aFirst = isArc ? anArcFirst : aCurve->FirstParameter();
      const double aLast  = isArc ? anArcLast : aCurve->LastParameter();
      for (const bool isEdgeReversed : {false, true})
      {
        for (const double anOffset : {14.0, -14.0})
        {
          SCOPED_TRACE(::testing::Message()
                       << "plane reversed " << isPlaneReversed << ", arc " << isArc
                       << ", edge reversed " << isEdgeReversed << ", offset " << anOffset);
          TopoDS_Shape aResult;
          ASSERT_NO_FATAL_FAILURE(makeOffsetOfSingleEdge(aCurve,
                                                         aPlane,
                                                         aFirst,
                                                         aLast,
                                                         isEdgeReversed,
                                                         anOffset,
                                                         aResult));
          TopExp_Explorer anExplorer(aResult, TopAbs_EDGE);
          ASSERT_TRUE(anExplorer.More());
          const TopoDS_Edge aResultEdge = TopoDS::Edge(anExplorer.Current());
          anExplorer.Next();
          EXPECT_FALSE(anExplorer.More());
          const BRepAdaptor_Curve aResultCurve(aResultEdge);
          ASSERT_EQ(aResultCurve.GetType(), GeomAbs_Circle);

          const double aRadiusChange =
            isArc && (isPlaneReversed != isEdgeReversed) ? -anOffset : anOffset;
          const gp_Circ aResultCircle = aResultCurve.Circle();
          EXPECT_NEAR(aResultCircle.Radius(),
                      aSourceRadius + aRadiusChange,
                      Precision::Confusion());
          EXPECT_LE(aResultCircle.Location().Distance(gp::Origin()), Precision::Confusion());
          EXPECT_NEAR(aResultCurve.LastParameter() - aResultCurve.FirstParameter(),
                      aLast - aFirst,
                      Precision::PConfusion());
          EXPECT_EQ(BRep_Tool::IsClosed(aResultEdge), !isArc);
        }
      }
    }
  }
}

TEST(BRepOffset_MakeOffsetTest, EllipticOffset_UsesRequestedSide)
{
  constexpr double                anArcFirst = 1.2 * M_PI;
  constexpr double                anArcLast  = 1.8 * M_PI;
  const occ::handle<Geom_Ellipse> aCurve =
    new Geom_Ellipse(gp_Ax2(gp::Origin(), gp::DZ()), 40.0, 30.0);
  const gp_Pln aPlane(gp::XOY());
  for (const bool isArc : {true, false})
  {
    const double aFirst = isArc ? anArcFirst : aCurve->FirstParameter();
    const double aLast  = isArc ? anArcLast : aCurve->LastParameter();
    for (const bool isEdgeReversed : {false, true})
    {
      for (const double anOffset : {14.0, -14.0})
      {
        SCOPED_TRACE(::testing::Message() << "arc " << isArc << ", edge reversed " << isEdgeReversed
                                          << ", offset " << anOffset);
        TopoDS_Shape aResult;
        ASSERT_NO_FATAL_FAILURE(
          makeOffsetOfSingleEdge(aCurve, aPlane, aFirst, aLast, isEdgeReversed, anOffset, aResult));
        const bool   isOutward = (anOffset > 0.0) != (isArc && isEdgeReversed);
        const double anExpectedLength =
          isArc ? (isOutward ? 93.539 : 48.6671) : (isOutward ? 309.0 : 133.07);
        GProp_GProps aProperties;
        BRepGProp::LinearProperties(aResult, aProperties);
        EXPECT_NEAR(aProperties.Mass(), anExpectedLength, 0.001);
      }
    }
  }
}

// A box with only its top edges filleted: the fillets meet at the corners along mitres,
// the intersections of cylinders of equal radii with crossing axes, and so do their
// offsets. Their sections are two crossing ellipses, of which only one branch bounds the
// offsets; the top face, meeting the fillets only tangentially, shares their edges.
TEST(BRepOffset_MakeOffsetTest, Offset_MitredFilletsOfBoxTop)
{
  const double             aRadius = 6.0;
  BRepPrimAPI_MakeBox      aBox(gp_Pnt(-30.0, -20.0, 0.0), 60.0, 40.0, 30.0);
  BRepFilletAPI_MakeFillet aFillet(aBox.Shape());
  for (TopExp_Explorer anExp(aBox.Shape(), TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    const BRepAdaptor_Curve aCurve(TopoDS::Edge(anExp.Current()));
    if (aCurve.Line().Direction().IsNormal(gp::DZ(), Precision::Angular())
        && std::abs(aCurve.Value(aCurve.FirstParameter()).Z() - 30.0) < Precision::Confusion())
    {
      aFillet.Add(aRadius, TopoDS::Edge(anExp.Current()));
    }
  }
  aFillet.Build();
  ASSERT_TRUE(aFillet.IsDone());

  // The fillet removes an area of (1 - pi/4) r^2 along the line of its centroid, at
  // 0.2234 r from the edge, shortened by as much at each mitre.
  const auto aVolume = [](const double theA, const double theB, const double theC, double theR) {
    const double anArea     = (1.0 - M_PI / 4.0) * theR * theR;
    const double aCentroid  = theR * (5.0 / 6.0 - M_PI / 4.0) / (1.0 - M_PI / 4.0);
    const double aPerimeter = 2.0 * (theA + theB) - 8.0 * aCentroid;
    return theA * theB * theC - anArea * aPerimeter;
  };
  for (const double anOffset : {-2.0, 2.0})
  {
    SCOPED_TRACE(::testing::Message() << "offset " << anOffset);
    BRepOffset_MakeOffset anOffsetMaker;
    anOffsetMaker.Initialize(aFillet.Shape(),
                             anOffset,
                             1.0e-4,
                             BRepOffset_Skin,
                             false,
                             false,
                             GeomAbs_Intersection);
    anOffsetMaker.MakeOffsetShape();
    ASSERT_TRUE(anOffsetMaker.IsDone());
    const TopoDS_Shape& aResult = anOffsetMaker.Shape();
    ASSERT_FALSE(aResult.IsNull());
    EXPECT_TRUE(BRepCheck_Analyzer(aResult).IsValid());
    int aNbShells = 0;
    for (TopExp_Explorer anExp(aResult, TopAbs_SHELL); anExp.More(); anExp.Next())
    {
      ++aNbShells;
    }
    EXPECT_EQ(aNbShells, 1);
    const double anExpected = aVolume(60.0 + 2.0 * anOffset,
                                      40.0 + 2.0 * anOffset,
                                      30.0 + 2.0 * anOffset,
                                      aRadius + anOffset);
    GProp_GProps aProps;
    BRepGProp::VolumeProperties(aResult, aProps);
    EXPECT_NEAR(std::abs(aProps.Mass()), anExpected, 1.0e-5 * anExpected);
  }
}

//=================================================================================================
// An offset algorithm used again must give what a new one gives: nothing of its last run, such
// as the types of the edges it analysed, may carry into the next.

TEST(BRepOffset_MakeOffsetTest, ReusedAlgorithmForgetsItsLastRun)
{
  // Two boxes side by side: the top, bottom, front and back are each two faces on one plane,
  // meeting at tangent edges at x = 20.
  const TopoDS_Shape aLeft  = BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), gp_Pnt(20, 10, 10)).Shape();
  const TopoDS_Shape aRight = BRepPrimAPI_MakeBox(gp_Pnt(20, 0, 0), gp_Pnt(40, 10, 10)).Shape();
  BRepAlgoAPI_Fuse   aFuse(aLeft, aRight);
  ASSERT_TRUE(aFuse.IsDone());
  const TopoDS_Shape aShape = aFuse.Shape();

  // The left half of the top.
  TopoDS_Face aLeftTop;
  for (TopExp_Explorer anExp(aShape, TopAbs_FACE); anExp.More(); anExp.Next())
  {
    GProp_GProps aProps;
    BRepGProp::SurfaceProperties(anExp.Current(), aProps);
    if (std::abs(aProps.CentreOfMass().Z() - 10.0) < 1e-7 && aProps.CentreOfMass().X() < 20.0)
    {
      aLeftTop = TopoDS::Face(anExp.Current());
    }
  }
  ASSERT_FALSE(aLeftTop.IsNull());

  // Every face moved out by 1, the left half of the top by 2: the box 42 x 12 x 12 and the
  // block 21 x 12 x 1 over its left part, the step between them standing on the tangent edge.
  const double anExpected = 42.0 * 12.0 * 12.0 + 21.0 * 12.0 * 1.0;
  auto         anOffsetBy = [&](BRepOffset_MakeOffset& theMaker, const bool theStepped) {
    theMaker.Initialize(aShape, 1.0, 1.0e-7, BRepOffset_Skin, true, false, GeomAbs_Intersection);
    if (theStepped)
    {
      theMaker.SetOffsetOnFace(aLeftTop, 2.0);
    }
    theMaker.MakeOffsetShape();
  };

  BRepOffset_MakeOffset aNew;
  anOffsetBy(aNew, true);
  ASSERT_TRUE(aNew.IsDone());
  GProp_GProps aNewProps;
  BRepGProp::VolumeProperties(aNew.Shape(), aNewProps);
  EXPECT_NEAR(aNewProps.Mass(), anExpected, 1.0e-6 * anExpected);

  // The same, by an algorithm that offset the shape evenly before.
  BRepOffset_MakeOffset aReused;
  anOffsetBy(aReused, false);
  ASSERT_TRUE(aReused.IsDone());
  anOffsetBy(aReused, true);
  ASSERT_TRUE(aReused.IsDone());
  EXPECT_TRUE(BRepCheck_Analyzer(aReused.Shape()).IsValid());
  GProp_GProps aReusedProps;
  BRepGProp::VolumeProperties(aReused.Shape(), aReusedProps);
  EXPECT_NEAR(aReusedProps.Mass(), anExpected, 1.0e-6 * anExpected);
}

//=================================================================================================
// Faces of their own offsets tangent to faces of other offsets, on a solid not all planar: a
// box 60 x 40 x 30 with its vertical edges rounded at radius 6, offset inwards by 2 but for its
// side x = 30, kept where it is. The offsets of the rounds next to the side end 2 short of it,
// and the gap is closed by faces along the side's normal through its edges with the rounds.

TEST(BRepOffset_MakeOffsetTest, FaceOffsetsAcrossTangentEdgesOfCurvedFaces)
{
  BRepPrimAPI_MakeBox      aBox(gp_Pnt(-30.0, -20.0, 0.0), 60.0, 40.0, 30.0);
  BRepFilletAPI_MakeFillet aFillet(aBox.Shape());
  for (TopExp_Explorer anExp(aBox.Shape(), TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    const BRepAdaptor_Curve aCurve(TopoDS::Edge(anExp.Current()));
    if (aCurve.Line().Direction().IsParallel(gp::DZ(), 1.e-9))
    {
      aFillet.Add(6.0, TopoDS::Edge(anExp.Current()));
    }
  }
  aFillet.Build();
  ASSERT_TRUE(aFillet.IsDone());
  const TopoDS_Shape aShape = aFillet.Shape();

  TopoDS_Face aSide;
  for (TopExp_Explorer anExp(aShape, TopAbs_FACE); anExp.More(); anExp.Next())
  {
    GProp_GProps aProps;
    BRepGProp::SurfaceProperties(anExp.Current(), aProps);
    if (std::abs(aProps.CentreOfMass().X() - 30.0) < 1.e-7)
    {
      aSide = TopoDS::Face(anExp.Current());
    }
  }
  ASSERT_FALSE(aSide.IsNull());

  BRepOffset_MakeOffset anOffsetMaker;
  anOffsetMaker.Initialize(aShape, -2.0, 1.e-4, BRepOffset_Skin, true, false, GeomAbs_Intersection);
  anOffsetMaker.SetOffsetOnFace(aSide, 0.0);
  anOffsetMaker.MakeOffsetShape();
  ASSERT_TRUE(anOffsetMaker.IsDone());
  EXPECT_TRUE(BRepCheck_Analyzer(anOffsetMaker.Shape()).IsValid());

  // The offset of the box, 56 x 36 x 26 with its vertical edges rounded at radius 4, and the
  // block 2 x 28 x 26 between its side x = 28, between the rounds, and the side kept.
  const double anExpected =
    (56.0 * 36.0 - 4.0 * (1.0 - M_PI / 4.0) * 16.0) * 26.0 + 2.0 * 28.0 * 26.0;
  GProp_GProps aProps;
  BRepGProp::VolumeProperties(anOffsetMaker.Shape(), aProps);
  EXPECT_NEAR(std::abs(aProps.Mass()), anExpected, 1.e-5 * anExpected);
}

//=================================================================================================
// A box 60 x 40 x 30 with some edges rounded at radius 6, hollowed inwards by 2 with its side
// x = 30 removed, where the rounds meet the side tangentially. The offsets of the rounds never
// reach the side: the opening is closed between them and the side by steps along its normal.
// The volume is the solid less its offset and less the prism through the opening.

TEST(BRepOffset_MakeOffsetTest, ThickSolid_OpeningTangentToRounds)
{
  // The area a round of radius r takes off a corner, and its centroid's distance from the edge.
  const auto aRoundArea     = [](const double theR) { return (1.0 - M_PI / 4.0) * theR * theR; };
  const auto aRoundCentroid = [](const double theR) {
    return theR * (5.0 / 6.0 - M_PI / 4.0) / (1.0 - M_PI / 4.0);
  };

  // The box of solid, its offset by 2, and the prism through the opening, from the offset
  // of the side at x = 28 to the side.
  struct Case
  {
    const char* Name;
    bool        IsVertical; // the vertical edges rounded
    bool        IsTop;      // the top edges rounded
    bool        IsTopOfSideOnly;
    double      Expected;
  };

  // Vertical rounds: each takes (1 - pi/4) r^2 along the height; the side's offset is
  // 28 x 26 between the rounds' offsets.
  const double aVertical = (60.0 * 40.0 - 4.0 * aRoundArea(6.0)) * 30.0
                           - (56.0 * 36.0 - 4.0 * aRoundArea(4.0)) * 26.0 - 2.0 * 28.0 * 26.0;
  // One round, on the top edge of the side: the side's offset is 36 x 22 below it.
  const double aTopOfSide = 60.0 * 40.0 * 30.0 - aRoundArea(6.0) * 40.0
                            - (56.0 * 36.0 * 26.0 - aRoundArea(4.0) * 36.0) - 2.0 * 36.0 * 22.0;
  // All four top edges rounded, meeting at mitres: each round takes its area along the line
  // of its centroid, shortened at each mitre (Pappus).
  const auto aMitred = [&](const double theA, const double theB, const double theC, double theR) {
    return theA * theB * theC
           - aRoundArea(theR) * (2.0 * (theA + theB) - 8.0 * aRoundCentroid(theR));
  };
  const double aTop =
    aMitred(60.0, 40.0, 30.0, 6.0) - aMitred(56.0, 36.0, 26.0, 4.0) - 2.0 * 36.0 * 22.0;
  const Case aCases[] = {{"vertical rounds", true, false, false, aVertical},
                         {"round on the top of the side", false, true, true, aTopOfSide},
                         {"rounds on the top, mitred", false, true, false, aTop}};

  for (const Case& aCase : aCases)
  {
    BRepPrimAPI_MakeBox      aBox(gp_Pnt(-30.0, -20.0, 0.0), 60.0, 40.0, 30.0);
    BRepFilletAPI_MakeFillet aFillet(aBox.Shape());
    for (TopExp_Explorer anExp(aBox.Shape(), TopAbs_EDGE); anExp.More(); anExp.Next())
    {
      const BRepAdaptor_Curve aCurve(TopoDS::Edge(anExp.Current()));
      const gp_Pnt            aP1        = aCurve.Value(aCurve.FirstParameter());
      const gp_Pnt            aP2        = aCurve.Value(aCurve.LastParameter());
      const bool              isVertical = aCurve.Line().Direction().IsParallel(gp::DZ(), 1.e-9);
      const bool isTop  = !isVertical && aP1.Z() > 30.0 - 1.e-7 && aP2.Z() > 30.0 - 1.e-7;
      const bool isSide = aP1.X() > 30.0 - 1.e-7 && aP2.X() > 30.0 - 1.e-7;
      if ((aCase.IsVertical && isVertical)
          || (aCase.IsTop && isTop && (!aCase.IsTopOfSideOnly || isSide)))
      {
        aFillet.Add(6.0, TopoDS::Edge(anExp.Current()));
      }
    }
    aFillet.Build();
    ASSERT_TRUE(aFillet.IsDone());
    const TopoDS_Shape aShape = aFillet.Shape();

    NCollection_List<TopoDS_Shape> aRemoved;
    for (TopExp_Explorer anExp(aShape, TopAbs_FACE); anExp.More(); anExp.Next())
    {
      GProp_GProps aProps;
      BRepGProp::SurfaceProperties(anExp.Current(), aProps);
      if (std::abs(aProps.CentreOfMass().X() - 30.0) < 1.e-7)
      {
        aRemoved.Append(anExp.Current());
      }
    }
    ASSERT_EQ(aRemoved.Extent(), 1);

    for (const GeomAbs_JoinType aJoin : {GeomAbs_Arc, GeomAbs_Intersection})
    {
      SCOPED_TRACE(::testing::Message() << aCase.Name << ", join " << aJoin);
      BRepOffsetAPI_MakeThickSolid aThick;
      aThick
        .MakeThickSolidByJoin(aShape, aRemoved, -2.0, 1.e-4, BRepOffset_Skin, true, false, aJoin);
      aThick.Build();
      ASSERT_TRUE(aThick.IsDone());
      EXPECT_TRUE(BRepCheck_Analyzer(aThick.Shape()).IsValid());
      GProp_GProps aProps;
      BRepGProp::VolumeProperties(aThick.Shape(), aProps);
      EXPECT_NEAR(aProps.Mass(), aCase.Expected, 1.e-5 * aCase.Expected);
    }
  }
}

//=================================================================================================
// A box 60 x 40 x 30 with some edges rounded at radius 6, thickened outwards by 2 with its side
// x = 30 removed, where the rounds meet the side tangentially. The offsets of the rounds pass
// beyond the plane of the side: the thick solid is the offset clipped at that plane, less the
// solid. A removed face that is not planar cannot bound it so: the thick solid is not done.

TEST(BRepOffset_MakeOffsetTest, ThickSolid_OutwardsOpeningTangentToRounds)
{
  const auto aRoundArea = [](const double theR) { return (1.0 - M_PI / 4.0) * theR * theR; };
  // The part of a round of radius 8 beyond 6 from its axis: the integral of sqrt(64 - t^2)
  // for t from 6 to 8.
  const double aRoundBeyond6 = 16.0 * M_PI - 3.0 * std::sqrt(28.0) - 32.0 * std::asin(0.75);

  enum class Rounds
  {
    Vertical,  // the vertical edges
    TopOfSide, // the top edge of the side
    Top        // the four top edges, meeting at mitres
  };

  // The box from <theCorner> of size <theSize>, its edges <theRounds> rounded at <theR>.
  const auto aRoundedBox =
    [](const gp_Pnt& theCorner, const gp_XYZ& theSize, const Rounds theRounds, const double theR) {
      BRepPrimAPI_MakeBox      aBox(theCorner, theSize.X(), theSize.Y(), theSize.Z());
      BRepFilletAPI_MakeFillet aFillet(aBox.Shape());
      const double             aTopZ  = theCorner.Z() + theSize.Z() - 1.e-7;
      const double             aSideX = theCorner.X() + theSize.X() - 1.e-7;
      for (TopExp_Explorer anExp(aBox.Shape(), TopAbs_EDGE); anExp.More(); anExp.Next())
      {
        const BRepAdaptor_Curve aCurve(TopoDS::Edge(anExp.Current()));
        const gp_Pnt            aP1        = aCurve.Value(aCurve.FirstParameter());
        const gp_Pnt            aP2        = aCurve.Value(aCurve.LastParameter());
        const bool              isVertical = aCurve.Line().Direction().IsParallel(gp::DZ(), 1.e-9);
        const bool              isTop      = !isVertical && aP1.Z() > aTopZ && aP2.Z() > aTopZ;
        const bool              isSide     = aP1.X() > aSideX && aP2.X() > aSideX;
        if ((theRounds == Rounds::Vertical && isVertical)
            || (theRounds == Rounds::TopOfSide && isTop && isSide)
            || (theRounds == Rounds::Top && isTop))
        {
          aFillet.Add(theR, TopoDS::Edge(anExp.Current()));
        }
      }
      aFillet.Build();
      return aFillet.IsDone() ? aFillet.Shape() : TopoDS_Shape();
    };

  struct Case
  {
    const char* Name;
    Rounds      Edges;
    double      Expected; // 0 to take it from the offset rounded and clipped by Booleans
  };

  // Vertical rounds: the offset is 64 x 44 x 34 with its vertical edges rounded at radius 8,
  // less its part beyond x = 30, 2 x 28 between the rounds and two parts of rounds.
  const double aVertical =
    (64.0 * 44.0 - 4.0 * aRoundArea(8.0) - 2.0 * 28.0 - 2.0 * aRoundBeyond6) * 34.0
    - (60.0 * 40.0 - 4.0 * aRoundArea(6.0)) * 30.0;
  // The top edge of the side rounded: the offset is 64 x 44 x 34 with that edge rounded at
  // radius 8, less its part beyond x = 30, 2 x 26 below the round and a part of the round.
  const double aTopOfSide = (64.0 * 34.0 - aRoundArea(8.0) - 2.0 * 26.0 - aRoundBeyond6) * 44.0
                            - (60.0 * 30.0 - aRoundArea(6.0)) * 40.0;
  // The four top edges rounded: the offset is the box 64 x 44 x 34 with its top edges rounded
  // at radius 8, built by fillets and cut at x = 30.
  const Case aCases[] = {{"vertical rounds", Rounds::Vertical, aVertical},
                         {"round on the top of the side", Rounds::TopOfSide, aTopOfSide},
                         {"rounds on the top, mitred", Rounds::Top, 0.0}};

  for (const Case& aCase : aCases)
  {
    SCOPED_TRACE(aCase.Name);
    const TopoDS_Shape aShape =
      aRoundedBox(gp_Pnt(-30.0, -20.0, 0.0), gp_XYZ(60.0, 40.0, 30.0), aCase.Edges, 6.0);
    ASSERT_FALSE(aShape.IsNull());

    double anExpected = aCase.Expected;
    if (anExpected == 0.0)
    {
      const TopoDS_Shape anOffset =
        aRoundedBox(gp_Pnt(-32.0, -22.0, -2.0), gp_XYZ(64.0, 44.0, 34.0), aCase.Edges, 8.0);
      ASSERT_FALSE(anOffset.IsNull());
      BRepPrimAPI_MakeBox aBehind(gp_Pnt(-40.0, -30.0, -10.0), 70.0, 60.0, 50.0);
      BRepAlgoAPI_Common  aClipped(anOffset, aBehind.Shape());
      ASSERT_TRUE(aClipped.IsDone());
      GProp_GProps anOffsetProps, aSolidProps;
      BRepGProp::VolumeProperties(aClipped.Shape(), anOffsetProps);
      BRepGProp::VolumeProperties(aShape, aSolidProps);
      anExpected = anOffsetProps.Mass() - aSolidProps.Mass();
    }

    NCollection_List<TopoDS_Shape> aSide, aRound;
    for (TopExp_Explorer anExp(aShape, TopAbs_FACE); anExp.More(); anExp.Next())
    {
      GProp_GProps aProps;
      BRepGProp::SurfaceProperties(anExp.Current(), aProps);
      if (std::abs(aProps.CentreOfMass().X() - 30.0) < 1.e-7)
      {
        aSide.Append(anExp.Current());
      }
      else if (aRound.IsEmpty()
               && BRepAdaptor_Surface(TopoDS::Face(anExp.Current())).GetType() != GeomAbs_Plane)
      {
        aRound.Append(anExp.Current());
      }
    }
    ASSERT_EQ(aSide.Extent(), 1);
    ASSERT_EQ(aRound.Extent(), 1);

    BRepOffsetAPI_MakeThickSolid aThick;
    aThick.MakeThickSolidByJoin(aShape,
                                aSide,
                                2.0,
                                1.e-4,
                                BRepOffset_Skin,
                                true,
                                false,
                                GeomAbs_Intersection);
    aThick.Build();
    ASSERT_TRUE(aThick.IsDone());
    EXPECT_TRUE(BRepCheck_Analyzer(aThick.Shape()).IsValid());
    GProp_GProps aProps;
    BRepGProp::VolumeProperties(aThick.Shape(), aProps);
    EXPECT_NEAR(aProps.Mass(), anExpected, 1.e-6 * anExpected);

    // A round removed: its plane does not bound the offsets of its neighbours.
    BRepOffsetAPI_MakeThickSolid aThickByRound;
    aThickByRound.MakeThickSolidByJoin(aShape,
                                       aRound,
                                       2.0,
                                       1.e-4,
                                       BRepOffset_Skin,
                                       true,
                                       false,
                                       GeomAbs_Intersection);
    aThickByRound.Build();
    EXPECT_FALSE(aThickByRound.IsDone());
  }
}

//=================================================================================================
// Offsets of their own that cannot be honoured are refused, not replaced by others: a box
// 60 x 40 x 30 with edges rounded at 6 and its side x = 30 kept where it is.
// - Every edge rounded, join by arcs: faces joined without an arc move together, here all of
//   them, so the side's offset of 0 would be given to every face and the box come back as it
//   was, when the others were asked to move by -2.
// - The top edges rounded, moved out by 2: the offset of the round along the side passes the
//   side's plane, crossing it instead of leaving a step to close; joining them by a step gave
//   a valid shape 1227 too large.

TEST(BRepOffset_MakeOffsetTest, FaceOffsetsThatCannotBeHonouredAreRefused)
{
  for (const bool isAllEdges : {true, false})
  {
    SCOPED_TRACE(isAllEdges ? "every edge rounded, join by arcs" : "top edges rounded, outwards");
    BRepPrimAPI_MakeBox      aBox(gp_Pnt(-30.0, -20.0, 0.0), 60.0, 40.0, 30.0);
    BRepFilletAPI_MakeFillet aFillet(aBox.Shape());
    for (TopExp_Explorer anExp(aBox.Shape(), TopAbs_EDGE); anExp.More(); anExp.Next())
    {
      const BRepAdaptor_Curve aCurve(TopoDS::Edge(anExp.Current()));
      const gp_Pnt            aP1 = aCurve.Value(aCurve.FirstParameter());
      const gp_Pnt            aP2 = aCurve.Value(aCurve.LastParameter());
      if (isAllEdges || (aP1.Z() > 30.0 - 1.e-7 && aP2.Z() > 30.0 - 1.e-7))
      {
        aFillet.Add(6.0, TopoDS::Edge(anExp.Current()));
      }
    }
    aFillet.Build();
    ASSERT_TRUE(aFillet.IsDone());
    const TopoDS_Shape aShape = aFillet.Shape();

    TopoDS_Face aSide;
    for (TopExp_Explorer anExp(aShape, TopAbs_FACE); anExp.More(); anExp.Next())
    {
      GProp_GProps aProps;
      BRepGProp::SurfaceProperties(anExp.Current(), aProps);
      if (std::abs(aProps.CentreOfMass().X() - 30.0) < 1.e-7)
      {
        aSide = TopoDS::Face(anExp.Current());
      }
    }
    ASSERT_FALSE(aSide.IsNull());

    BRepOffset_MakeOffset anOffsetMaker;
    anOffsetMaker.Initialize(aShape,
                             isAllEdges ? -2.0 : 2.0,
                             1.e-4,
                             BRepOffset_Skin,
                             true,
                             false,
                             isAllEdges ? GeomAbs_Arc : GeomAbs_Intersection);
    anOffsetMaker.SetOffsetOnFace(aSide, 0.0);
    anOffsetMaker.MakeOffsetShape();
    EXPECT_FALSE(anOffsetMaker.IsDone());
  }
}
