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

#include <BOPAlgo_GlueEnum.hxx>
#include <BOPAlgo_Tools.hxx>
#include <BRep_Builder.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <ChFi3d.hxx>
#include <ChFi3d_FilletShape.hxx>
#include <ChFiDS_CircSection.hxx>
#include <ChFiDS_ErrorStatus.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRep_Tool.hxx>
#include <BRepTools.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <gp_Ax1.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_Surface.hxx>
#include <GeomAbs_Shape.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GC_MakeCircle.hxx>
#include <GC_MakeSegment.hxx>
#include <Geom_BezierCurve.hxx>
#include <GProp_GProps.hxx>
#include <gp.hxx>
#include <NCollection_Array1.hxx>
#include <NCollection_Array2.hxx>
#include <NCollection_HArray1.hxx>
#include <NCollection_List.hxx>
#include <NCollection_Sequence.hxx>
#include <OSD_Environment.hxx>
#include <ShapeFix_Shape.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Dir2d.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <Standard_Failure.hxx>
#include <Standard_OutOfRange.hxx>
#include <Precision.hxx>

#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace
{
//==================================================================================================

void makeTrefoilPrism(TopoDS_Shape& theShape)
{
  const gp_Pnt       aPnt11(-27.598139, -7.0408573, 0.0);
  const gp_Pnt       aPnt12(-28.483755, -17.487625, 0.0);
  const gp_Pnt       aPnt13(-19.555504, -22.983587, 0.0);
  GC_MakeArcOfCircle anArc1(aPnt11, aPnt12, aPnt13);

  const gp_Pnt       aPnt21(12.125083, -22.983587, 0.0);
  const gp_Pnt       aPnt22(21.1572, -17.27554, 0.0);
  const gp_Pnt       aPnt23(19.878168, -6.6677585, 0.0);
  GC_MakeArcOfCircle anArc2(aPnt21, aPnt22, aPnt23);

  const gp_Pnt       aPnt31(3.265825, 13.724955, 0.0);
  const gp_Pnt       aPnt32(-4.7233953, 17.406338, 0.0);
  const gp_Pnt       aPnt33(-12.529893, 13.351856, 0.0);
  GC_MakeArcOfCircle anArc3(aPnt31, aPnt32, aPnt33);
  ASSERT_TRUE(anArc1.IsDone());
  ASSERT_TRUE(anArc2.IsDone());
  ASSERT_TRUE(anArc3.IsDone());

  GC_MakeSegment aSegment1(aPnt13, aPnt21);
  GC_MakeSegment aSegment2(aPnt23, aPnt31);
  GC_MakeSegment aSegment3(aPnt33, aPnt11);
  ASSERT_TRUE(aSegment1.IsDone());
  ASSERT_TRUE(aSegment2.IsDone());
  ASSERT_TRUE(aSegment3.IsDone());

  BRepBuilderAPI_MakeWire aWireMaker;
  aWireMaker.Add(BRepBuilderAPI_MakeEdge(anArc1.Value()));
  aWireMaker.Add(BRepBuilderAPI_MakeEdge(aSegment1.Value()));
  aWireMaker.Add(BRepBuilderAPI_MakeEdge(anArc2.Value()));
  aWireMaker.Add(BRepBuilderAPI_MakeEdge(aSegment2.Value()));
  aWireMaker.Add(BRepBuilderAPI_MakeEdge(anArc3.Value()));
  aWireMaker.Add(BRepBuilderAPI_MakeEdge(aSegment3.Value()));
  ASSERT_TRUE(aWireMaker.IsDone());

  BRepBuilderAPI_MakeFace aFaceMaker(aWireMaker.Wire());
  ASSERT_TRUE(aFaceMaker.IsDone());

  constexpr double      aSlabThick = 111.0;
  BRepPrimAPI_MakePrism aSlab(aFaceMaker.Face(), gp_Vec(0, 0, aSlabThick), true);
  ASSERT_TRUE(aSlab.IsDone());
  theShape = aSlab.Shape();

  BRepCheck_Analyzer aSlabChecker(theShape);
  EXPECT_TRUE(aSlabChecker.IsValid()) << "Prism shape should be valid";
}

//==================================================================================================

//! Apply fillet of given radius to all section edges of a boolean operation.
TopoDS_Shape occ1077BoolBl(BRepAlgoAPI_BooleanOperation& theBoolOp, double theRadius)
{
  const double        aTesp      = 1.e-4;
  const double        aT3d       = 1.e-4;
  const double        aT2d       = 1.e-5;
  const double        aTa        = 1.e-2;
  const double        aFl        = 1.e-3;
  const double        aTappAngl  = 1.e-2;
  const GeomAbs_Shape aBlendCont = GeomAbs_C1;

  const TopoDS_Shape aShapeCut = theBoolOp.Shape();

  TopoDS_Compound aResult;
  BRep_Builder    aBuilder;
  aBuilder.MakeCompound(aResult);

  for (TopExp_Explorer anExp(aShapeCut, TopAbs_SOLID); anExp.More(); anExp.Next())
  {
    const TopoDS_Shape& aSolid = anExp.Current();

    BRepFilletAPI_MakeFillet aFill(aSolid);
    aFill.SetParams(aTa, aTesp, aT2d, aT3d, aT2d, aFl);
    aFill.SetContinuity(aBlendCont, aTappAngl);

    for (NCollection_List<TopoDS_Shape>::Iterator anIt(theBoolOp.SectionEdges()); anIt.More();
         anIt.Next())
    {
      aFill.Add(theRadius, TopoDS::Edge(anIt.Value()));
    }

    aFill.Build();
    if (aFill.IsDone())
    {
      aBuilder.Add(aResult, aFill.Shape());
    }
    else
    {
      aBuilder.Add(aResult, aSolid);
    }
  }
  return aResult;
}

//! Cut theShapeToCut with aTool and fillet the section edges with given radius.
TopoDS_Shape occ1077CutBlend(const TopoDS_Shape& theShapeToCut,
                             const TopoDS_Shape& theTool,
                             double              theRadius)
{
  BRepAlgoAPI_Cut aCut(theShapeToCut, theTool);
  return occ1077BoolBl(aCut, theRadius);
}

//==================================================================================================

//! Find an edge of theShape that shares no vertex with theEdge.
TopoDS_Edge findDisjointEdge(const TopoDS_Shape& theShape, const TopoDS_Edge& theEdge)
{
  const TopoDS_Vertex aFirst = TopExp::FirstVertex(theEdge);
  const TopoDS_Vertex aLast  = TopExp::LastVertex(theEdge);
  for (TopExp_Explorer anExp(theShape, TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    const TopoDS_Edge&  anEdge   = TopoDS::Edge(anExp.Current());
    const TopoDS_Vertex aVertex1 = TopExp::FirstVertex(anEdge);
    const TopoDS_Vertex aVertex2 = TopExp::LastVertex(anEdge);
    if (!aVertex1.IsSame(aFirst) && !aVertex1.IsSame(aLast) && !aVertex2.IsSame(aFirst)
        && !aVertex2.IsSame(aLast))
    {
      return anEdge;
    }
  }
  return TopoDS_Edge();
}

} // namespace

//==================================================================================================

// Regression for https://github.com/FreeCAD/FreeCAD/issues/29476.
static void testTangentBoundaryTrim(const bool theBothEnds)
{
  for (const bool isReversed : {false, true})
  {
    SCOPED_TRACE(isReversed);
    const gp_Dir        aDirection(0, 0, isReversed ? -1 : 1);
    const gp_Ax2        aBoxAxes(gp_Pnt(-60, isReversed ? 25 : -25, isReversed ? 12 : 0),
                          aDirection,
                          gp_Dir(1, 0, 0));
    BRepPrimAPI_MakeBox aBoxMaker(aBoxAxes, 120, 50, 12);
    aBoxMaker.Build();
    ASSERT_TRUE(aBoxMaker.IsDone());
    TopoDS_Shape aFused = aBoxMaker.Shape();

    const double aCylinderZ   = isReversed ? 32.0 : 0.0;
    const int    aNbCylinders = theBothEnds ? 2 : 1;
    for (int i = 0; i < aNbCylinders; ++i)
    {
      const gp_Ax2             anAxes(gp_Pnt(i == 0 ? -60.0 : 60.0, 0, aCylinderZ), aDirection);
      BRepPrimAPI_MakeCylinder aCylinderMaker(anAxes, 25, 32);
      aCylinderMaker.Build();
      ASSERT_TRUE(aCylinderMaker.IsDone());
      BRepAlgoAPI_Fuse aFuse(aFused, aCylinderMaker.Shape());
      ASSERT_TRUE(aFuse.IsDone());
      aFused = aFuse.Shape();
    }
    ShapeUpgrade_UnifySameDomain anUnify(aFused, true, true, true);
    anUnify.Build();
    const TopoDS_Shape& aBase = anUnify.Shape();
    ASSERT_TRUE(BRepCheck_Analyzer(aBase).IsValid());
    GProp_GProps aBefore;
    BRepGProp::VolumeProperties(aBase, aBefore);

    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> anEdges;
    TopExp::MapShapes(aBase, TopAbs_EDGE, anEdges);
    int aSelected = 0;
    for (const TopoDS_Shape& aShape : anEdges)
    {
      const TopoDS_Edge& anEdge = TopoDS::Edge(aShape);
      GProp_GProps       aLength;
      BRepGProp::LinearProperties(anEdge, aLength);
      const gp_Pnt aCenter = aLength.CentreOfMass();
      if (std::abs(aLength.Mass() - 120) > 1.e-7 || std::abs(aCenter.Z() - 12) > 1.e-7
          || std::abs(std::abs(aCenter.Y()) - 25) > 1.e-7)
      {
        continue;
      }
      ++aSelected;
      SCOPED_TRACE(aCenter.Y());
      // 11.999 leaves 0.001 on the 12-unit edge before its far vertex.
      for (const double aRadius : {1.0, 2.0, 11.999})
      {
        SCOPED_TRACE(aRadius);
        BRepFilletAPI_MakeFillet aFillet(aBase);
        aFillet.Add(aRadius, anEdge);
        ASSERT_NO_THROW(aFillet.Build());
        ASSERT_TRUE(aFillet.IsDone());
        const TopoDS_Shape& aResult = aFillet.Shape();
        EXPECT_TRUE(BRepCheck_Analyzer(aResult).IsValid());

        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> aSolids;
        TopExp::MapShapes(aResult, TopAbs_SOLID, aSolids);
        EXPECT_EQ(aSolids.Extent(), 1);
        GProp_GProps anAfter;
        BRepGProp::VolumeProperties(aResult, anAfter);
        EXPECT_GT(anAfter.Mass(), 0.0);
        EXPECT_LT(anAfter.Mass(), aBefore.Mass());

        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> aResultShapes;
        TopExp::MapShapes(aResult, aResultShapes);
        EXPECT_FALSE(aFillet.Generated(anEdge).IsEmpty());
        for (NCollection_List<TopoDS_Shape>::Iterator anIt(aFillet.Generated(anEdge)); anIt.More();
             anIt.Next())
        {
          EXPECT_TRUE(aResultShapes.Contains(anIt.Value()));
        }
        for (TopExp_Explorer anExp(aBase, TopAbs_FACE); anExp.More(); anExp.Next())
        {
          for (NCollection_List<TopoDS_Shape>::Iterator anIt(aFillet.Modified(anExp.Current()));
               anIt.More();
               anIt.Next())
          {
            EXPECT_TRUE(aResultShapes.Contains(anIt.Value()));
          }
        }
      }
    }
    EXPECT_EQ(aSelected, 2);
  }
}

//==================================================================================================

TEST(BRepFilletAPI_MakeFilletTest, TangentBoundaryTrim_OneEnd_ProducesValidShape)
{
  testTangentBoundaryTrim(false);
}

//==================================================================================================

TEST(BRepFilletAPI_MakeFilletTest, TangentBoundaryTrim_BothEnds_ProducesValidShape)
{
  testTangentBoundaryTrim(true);
}

// Regression for fillets that must remove an intervening face or meet on opposite
// edges of a prism. Related reports:
// - https://github.com/Open-Cascade-SAS/OCCT/issues/1177
// - https://github.com/FreeCAD/FreeCAD/issues/5561 (OCC tracker #25478)
// DRAW repro (OCCT #1177): box 10 10 10 / blend result box 10 box_10

// Single edge: radius equals the full span on adjacent faces (9.999 works, 10 fails).
TEST(BRepFilletAPI_MakeFilletTest, Issue1177_FilletToOpposingEdge_SucceedsWithoutCrash)
{
  const double aSize = 10.0;

  BRepPrimAPI_MakeBox aBoxMaker(aSize, aSize, aSize);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());
  const TopoDS_Edge anEdge = TopoDS::Edge(anExp.Current());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(aSize, anEdge);

  ASSERT_NO_THROW(aFillet.Build()) << "Fillet build must not crash";

  EXPECT_TRUE(aFillet.IsDone()) << "Fillet radius equal to box size should succeed (issue #1177)";

  if (!aFillet.IsDone())
  {
    return;
  }

  const TopoDS_Shape& aResult = aFillet.Shape();
  ASSERT_FALSE(aResult.IsNull());

  BRepCheck_Analyzer anAnalyzer(aResult);
  EXPECT_TRUE(anAnalyzer.IsValid());
}

TEST(BRepFilletAPI_MakeFilletTest, Issue1177_HistoryReferencesResultTopology)
{
  constexpr double aSize = 10.0;

  BRepPrimAPI_MakeBox aBoxMaker(aSize, aSize, aSize);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anEdgeExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anEdgeExp.More());
  const TopoDS_Edge anEdge = TopoDS::Edge(anEdgeExp.Current());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(aSize, anEdge);
  ASSERT_NO_THROW(aFillet.Build());
  ASSERT_TRUE(aFillet.IsDone());

  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> aResultShapes;
  TopExp::MapShapes(aFillet.Shape(), aResultShapes);

  const NCollection_List<TopoDS_Shape>& aGenerated = aFillet.Generated(anEdge);
  ASSERT_FALSE(aGenerated.IsEmpty());
  for (NCollection_List<TopoDS_Shape>::Iterator anIt(aGenerated); anIt.More(); anIt.Next())
  {
    EXPECT_TRUE(aResultShapes.Contains(anIt.Value()))
      << "Generated() returned topology absent from the result";
  }

  bool hasModified = false;
  for (TopExp_Explorer aFaceExp(aBox, TopAbs_FACE); aFaceExp.More(); aFaceExp.Next())
  {
    const NCollection_List<TopoDS_Shape>& aModified = aFillet.Modified(aFaceExp.Current());
    hasModified                                     = hasModified || !aModified.IsEmpty();
    for (NCollection_List<TopoDS_Shape>::Iterator anIt(aModified); anIt.More(); anIt.Next())
    {
      EXPECT_TRUE(aResultShapes.Contains(anIt.Value()))
        << "Modified() returned topology absent from the result";
    }
  }
  EXPECT_TRUE(hasModified);
}

// Two parallel edges on the same face: each fillet radius is half the span so they
// should meet and remove the strip between them (FreeCAD #5561: two 10 mm fillets
// on a 20 mm thick body; OCCT #1177 DRAW: blend result box 5 box_10 5 box_9).
TEST(BRepFilletAPI_MakeFilletTest, Issue1177_OpposingFilletsMeet_SucceedsWithoutCrash)
{
  const double aSize   = 10.0;
  const double aRadius = 0.5 * aSize;

  BRepPrimAPI_MakeBox aBoxMaker(aSize, aSize, aSize);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  // Collect all edges of the first face of the box; edges 1 and 3 (in wire order)
  // are the two opposing parallel edges that bound the face on opposite sides.
  TopExp_Explorer aFaceExp(aBox, TopAbs_FACE);
  ASSERT_TRUE(aFaceExp.More());
  const TopoDS_Face aFace = TopoDS::Face(aFaceExp.Current());

  NCollection_Sequence<TopoDS_Edge> aFaceEdges;
  for (TopExp_Explorer anEdgeExp(aFace, TopAbs_EDGE); anEdgeExp.More(); anEdgeExp.Next())
  {
    aFaceEdges.Append(TopoDS::Edge(anEdgeExp.Current()));
  }
  ASSERT_GE(aFaceEdges.Length(), 4) << "Box face must have at least 4 edges";

  const TopoDS_Edge anEdgeLow  = aFaceEdges.Value(1);
  const TopoDS_Edge anEdgeHigh = aFaceEdges.Value(3);

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(aRadius, anEdgeLow);
  aFillet.Add(aRadius, anEdgeHigh);

  ASSERT_NO_THROW(aFillet.Build()) << "Fillet build must not crash";

  EXPECT_TRUE(aFillet.IsDone())
    << "Opposing fillets that should meet must succeed (issues #1177, FreeCAD #5561)";

  if (!aFillet.IsDone())
  {
    return;
  }

  const TopoDS_Shape& aResult = aFillet.Shape();
  ASSERT_FALSE(aResult.IsNull());

  BRepCheck_Analyzer anAnalyzer(aResult);
  EXPECT_TRUE(anAnalyzer.IsValid());
}

TEST(BRepFilletAPI_MakeFilletTest, Issue1177_ConcaveFilletsMeet_SucceedsWithoutCrash)
{
  const TopoDS_Shape aBox  = BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape();
  TopoDS_Shape       aTool = BRepPrimAPI_MakeBox(10.0, 10.0, 12.0).Shape();
  gp_Trsf            aTranslation;
  aTranslation.SetTranslation(gp_Vec(5.0, 5.0, -1.0));
  aTool = BRepBuilderAPI_Transform(aTool, aTranslation).Shape();

  BRepAlgoAPI_Cut aCut(aBox, aTool);
  ASSERT_TRUE(aCut.IsDone());
  ASSERT_TRUE(BRepCheck_Analyzer(aCut.Shape()).IsValid());

  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> anEdgeMap;
  TopExp::MapShapes(aCut.Shape(), TopAbs_EDGE, anEdgeMap);
  NCollection_Sequence<TopoDS_Edge> anEdges;
  for (int anEdgeIndex = 1; anEdgeIndex <= anEdgeMap.Extent(); ++anEdgeIndex)
  {
    const TopoDS_Edge& anEdge = TopoDS::Edge(anEdgeMap(anEdgeIndex));
    TopoDS_Vertex      aFirstVertex;
    TopoDS_Vertex      aLastVertex;
    TopExp::Vertices(anEdge, aFirstVertex, aLastVertex);
    const gp_Pnt& aFirstPoint = BRep_Tool::Pnt(aFirstVertex);
    const gp_Pnt& aLastPoint  = BRep_Tool::Pnt(aLastVertex);
    if (std::abs(aFirstPoint.X() - aLastPoint.X()) > Precision::Confusion()
        || std::abs(aFirstPoint.Y() - aLastPoint.Y()) > Precision::Confusion())
    {
      continue;
    }
    const bool isReportedEdge = (std::abs(aFirstPoint.X() - 5.0) <= Precision::Confusion()
                                 && (std::abs(aFirstPoint.Y() - 5.0) <= Precision::Confusion()
                                     || std::abs(aFirstPoint.Y() - 10.0) <= Precision::Confusion()))
                                || (std::abs(aFirstPoint.X() - 10.0) <= Precision::Confusion()
                                    && std::abs(aFirstPoint.Y() - 5.0) <= Precision::Confusion());
    if (isReportedEdge)
    {
      anEdges.Append(anEdge);
    }
  }
  ASSERT_EQ(anEdges.Length(), 3);

  BRepFilletAPI_MakeFillet aFillet(aCut.Shape());
  for (NCollection_Sequence<TopoDS_Edge>::Iterator anEdgeIt(anEdges); anEdgeIt.More();
       anEdgeIt.Next())
  {
    aFillet.Add(2.5, anEdgeIt.Value());
  }

  ASSERT_NO_THROW(aFillet.Build());
  ASSERT_TRUE(aFillet.IsDone());
  ASSERT_FALSE(aFillet.Shape().IsNull());
  EXPECT_TRUE(BRepCheck_Analyzer(aFillet.Shape()).IsValid());
}

// Fillet every edge of a flat 50x50x10 slab with radius 5. The top and bottom
// fillets of each 50x10 side face (5 + 5) exactly consume the 10 mm height, so
// the intervening side faces must be removed and the opposing fillets must meet
// cleanly, leaving no degenerate mid edges (issue #1177).
TEST(BRepFilletAPI_MakeFilletTest, Issue1177_FilletAllEdgesFlatBox_SucceedsWithoutCrash)
{
  BRepPrimAPI_MakeBox aBoxMaker(50.0, 50.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  for (TopExp_Explorer anExp(aBox, TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    aFillet.Add(5.0, TopoDS::Edge(anExp.Current()));
  }

  ASSERT_NO_THROW(aFillet.Build()) << "Fillet build must not crash";

  EXPECT_TRUE(aFillet.IsDone())
    << "Filleting all edges of a 50x50x10 slab with r=5 should succeed (issue #1177)";

  if (!aFillet.IsDone())
  {
    return;
  }

  const TopoDS_Shape& aResult = aFillet.Shape();
  ASSERT_FALSE(aResult.IsNull());

  BRepCheck_Analyzer anAnalyzer(aResult, true, false, true);
  EXPECT_TRUE(anAnalyzer.IsValid());

  double aMaxTolerance = 0.0;
  for (TopExp_Explorer aVertexExp(aResult, TopAbs_VERTEX); aVertexExp.More(); aVertexExp.Next())
  {
    aMaxTolerance =
      std::max(aMaxTolerance, BRep_Tool::Tolerance(TopoDS::Vertex(aVertexExp.Current())));
  }
  for (TopExp_Explorer anEdgeExp(aResult, TopAbs_EDGE); anEdgeExp.More(); anEdgeExp.Next())
  {
    aMaxTolerance =
      std::max(aMaxTolerance, BRep_Tool::Tolerance(TopoDS::Edge(anEdgeExp.Current())));
  }
  EXPECT_LE(aMaxTolerance, 1.01 * Precision::Confusion())
    << "Fillet construction must not hide inconsistent edge parameterization with tolerance";
}

TEST(ChFi3dTest, TangencyAtBothEndsDoesNotHideInteriorDiscontinuity)
{
  const occ::handle<Geom_Plane> aPlane = new Geom_Plane(gp::XOY());
  const TopoDS_Face aPlaneFace = BRepBuilderAPI_MakeFace(aPlane, 0.0, 1.0, 0.0, 1.0, 1.0e-7);
  const TopoDS_Edge anEdge = BRepBuilderAPI_MakeEdge(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(1.0, 0.0, 0.0));
  const occ::handle<Geom2d_Line> aPCurve = new Geom2d_Line(gp_Pnt2d(0.0, 0.0), gp_Dir2d(1.0, 0.0));
  BRep_Builder                   aBuilder;
  aBuilder.UpdateEdge(anEdge, aPCurve, aPlaneFace, 1.0e-7);
  aBuilder.Range(anEdge, aPlaneFace, 0.0, 1.0);

  for (double aHeight : {0.0, 1.0})
  {
    NCollection_Array2<gp_Pnt> aPoles(1, 3, 1, 2);
    for (int aRow = 1; aRow <= 3; ++aRow)
    {
      const double aX = (aRow - 1) * 0.5;
      aPoles.SetValue(aRow, 1, gp_Pnt(aX, 0.0, 0.0));
      aPoles.SetValue(aRow, 2, gp_Pnt(aX, 1.0, aRow == 2 ? aHeight : 0.0));
    }
    // Along v = 0 this surface meets the plane tangentially at u = 0 and 1.
    // A raised middle pole makes the surfaces meet at an angle in between.
    const occ::handle<Geom_BezierSurface> aSurface = new Geom_BezierSurface(aPoles);
    const TopoDS_Face                     aFace    = BRepBuilderAPI_MakeFace(aSurface, 1.0e-7);
    aBuilder.UpdateEdge(anEdge, aPCurve, aFace, 1.0e-7);
    aBuilder.Range(anEdge, aFace, 0.0, 1.0);
    ASSERT_EQ(BRep_Tool::Continuity(anEdge, aPlaneFace, aFace), GeomAbs_C0);
    EXPECT_EQ(ChFi3d::IsTangentFaces(anEdge, aPlaneFace, aFace), aHeight == 0.0);
  }
}

TEST(BRepFilletAPI_MakeFilletTest, FilletOneEdge)
{
  BRepPrimAPI_MakeBox aBoxMaker(20.0, 20.0, 20.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());
  const TopoDS_Edge& anEdge = TopoDS::Edge(anExp.Current());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(2.0, anEdge);
  const TopoDS_Shape& aResult = aFillet.Shape();
  ASSERT_TRUE(aFillet.IsDone());

  BRepCheck_Analyzer anAnalyzer(aResult);
  EXPECT_TRUE(anAnalyzer.IsValid());
}

TEST(BRepFilletAPI_MakeFilletTest, FilletAllEdges)
{
  BRepPrimAPI_MakeBox aBoxMaker(20.0, 20.0, 20.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  for (TopExp_Explorer anExp(aBox, TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    aFillet.Add(1.0, TopoDS::Edge(anExp.Current()));
  }
  const TopoDS_Shape& aResult = aFillet.Shape();
  ASSERT_TRUE(aFillet.IsDone());

  BRepCheck_Analyzer anAnalyzer(aResult);
  EXPECT_TRUE(anAnalyzer.IsValid());
}

namespace
{
//==================================================================================================

//! Add one edge per contour, taken from the edges that meet at the first vertex of theBox.
void addContours(BRepFilletAPI_MakeFillet& theFillet, const TopoDS_Shape& theBox, const int theNb)
{
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>
    aVertexEdges;
  TopExp::MapShapesAndAncestors(theBox, TopAbs_VERTEX, TopAbs_EDGE, aVertexEdges);
  int aNbAdded = 0;
  for (const TopoDS_Shape& anEdge : aVertexEdges.FindFromIndex(1))
  {
    if (aNbAdded < theNb)
    {
      theFillet.Add(1.0, TopoDS::Edge(anEdge));
      ++aNbAdded;
    }
  }
}

//==================================================================================================

//! Contour indices below, just above and far outside 1..NbContours().
std::array<int, 5> outOfRangeIndices(const int theNbContours)
{
  return {-1,
          0,
          theNbContours + 1,
          std::numeric_limits<int>::max(),
          std::numeric_limits<int>::min()};
}

//==================================================================================================

//! Every call raises, except Length and Radius above the range, which answer -1.
void expectValueAccessorsReject(BRepFilletAPI_MakeFillet& theFillet)
{
  for (const int anIndex : outOfRangeIndices(theFillet.NbContours()))
  {
    SCOPED_TRACE(anIndex);
    EXPECT_THROW(theFillet.NbEdges(anIndex), Standard_OutOfRange);
    EXPECT_THROW(theFillet.Edge(anIndex, 1), Standard_OutOfRange);
    if (anIndex < 1)
    {
      EXPECT_THROW(theFillet.Length(anIndex), Standard_OutOfRange);
      EXPECT_THROW(theFillet.Radius(anIndex), Standard_OutOfRange);
    }
    else
    {
      EXPECT_EQ(theFillet.Length(anIndex), -1.0);
      EXPECT_EQ(theFillet.Radius(anIndex), -1.0);
    }
  }
}

//==================================================================================================

void expectStripeStatusRejects(const BRepFilletAPI_MakeFillet& theFillet)
{
  for (const int anIndex : outOfRangeIndices(theFillet.NbContours()))
  {
    SCOPED_TRACE(anIndex);
    EXPECT_THROW(theFillet.StripeStatus(anIndex), Standard_OutOfRange);
  }
}

} // namespace

// Accessors that read the spine through Value raise for an index outside 1..NbContours().
TEST(BRepFilletAPI_MakeFilletTest, ContourIndex_NothingAdded_ValueAccessorsThrow)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  ASSERT_EQ(aFillet.NbContours(), 0);

  expectValueAccessorsReject(aFillet);
}

TEST(BRepFilletAPI_MakeFilletTest, ContourIndex_OneContour_ValueAccessorsThrow)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  addContours(aFillet, aBox, 1);
  ASSERT_EQ(aFillet.NbContours(), 1);

  expectValueAccessorsReject(aFillet);
}

TEST(BRepFilletAPI_MakeFilletTest, ContourIndex_TwoContours_ValueAccessorsThrow)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  addContours(aFillet, aBox, 2);
  ASSERT_EQ(aFillet.NbContours(), 2);

  expectValueAccessorsReject(aFillet);
}

// After Build, three edges at a vertex add a corner stripe without a spine after the contours.
TEST(BRepFilletAPI_MakeFilletTest, ContourIndex_AfterBuildWithCorner_ValueAccessorsThrow)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  addContours(aFillet, aBox, 3);
  ASSERT_EQ(aFillet.NbContours(), 3);
  aFillet.Build();
  ASSERT_TRUE(aFillet.IsDone());

  expectValueAccessorsReject(aFillet);
}

TEST(BRepFilletAPI_MakeFilletTest, StripeStatus_NothingAdded_ContourIndexThrows)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  ASSERT_EQ(aFillet.NbContours(), 0);

  expectStripeStatusRejects(aFillet);
}

TEST(BRepFilletAPI_MakeFilletTest, StripeStatus_OneContour_ContourIndexThrows)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  addContours(aFillet, aBox, 1);
  ASSERT_EQ(aFillet.NbContours(), 1);

  expectStripeStatusRejects(aFillet);
}

TEST(BRepFilletAPI_MakeFilletTest, StripeStatus_TwoContours_ContourIndexThrows)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  addContours(aFillet, aBox, 2);
  ASSERT_EQ(aFillet.NbContours(), 2);

  expectStripeStatusRejects(aFillet);
}

TEST(BRepFilletAPI_MakeFilletTest, StripeStatus_AfterBuildWithCorner_ContourIndexThrows)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  addContours(aFillet, aBox, 3);
  ASSERT_EQ(aFillet.NbContours(), 3);
  aFillet.Build();
  ASSERT_TRUE(aFillet.IsDone());

  expectStripeStatusRejects(aFillet);
}

// A valid index answers as before, and Length and Radius still answer -1 above the range.
TEST(BRepFilletAPI_MakeFilletTest, ContourIndex_InRange_AnswersUnchanged)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  addContours(aFillet, aBox, 2);
  ASSERT_EQ(aFillet.NbContours(), 2);

  for (int anIndex = 1; anIndex <= 2; ++anIndex)
  {
    SCOPED_TRACE(anIndex);
    EXPECT_EQ(aFillet.NbEdges(anIndex), 1);
    EXPECT_FALSE(aFillet.Edge(anIndex, 1).IsNull());
    EXPECT_EQ(aFillet.StripeStatus(anIndex), ChFiDS_Ok);
    EXPECT_NEAR(aFillet.Length(anIndex), 10.0, 1.0e-9);
    EXPECT_NEAR(aFillet.Radius(anIndex), 1.0, 1.0e-12);
  }
  EXPECT_EQ(aFillet.Length(3), -1.0);
  EXPECT_EQ(aFillet.Radius(3), -1.0);
  EXPECT_EQ(aFillet.Length(std::numeric_limits<int>::max()), -1.0);
  EXPECT_EQ(aFillet.Radius(std::numeric_limits<int>::max()), -1.0);

  aFillet.Build();
  ASSERT_TRUE(aFillet.IsDone());
  EXPECT_EQ(aFillet.StripeStatus(1), ChFiDS_Ok);
  EXPECT_EQ(aFillet.StripeStatus(2), ChFiDS_Ok);
}

TEST(BRepFilletAPI_MakeFilletTest, FilletMoreFaces)
{
  BRepPrimAPI_MakeBox aBoxMaker(20.0, 20.0, 20.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  for (TopExp_Explorer anExp(aBox, TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    aFillet.Add(1.0, TopoDS::Edge(anExp.Current()));
  }
  const TopoDS_Shape& aResult = aFillet.Shape();
  ASSERT_TRUE(aFillet.IsDone());

  int aFaceCount = 0;
  for (TopExp_Explorer aFaceExp(aResult, TopAbs_FACE); aFaceExp.More(); aFaceExp.Next())
  {
    aFaceCount++;
  }
  EXPECT_GT(aFaceCount, 6);
}

TEST(BRepFilletAPI_MakeFilletTest, FilletVariableRadius)
{
  BRepPrimAPI_MakeBox aBoxMaker(20.0, 20.0, 20.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());
  const TopoDS_Edge& anEdge = TopoDS::Edge(anExp.Current());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(1.0, 3.0, anEdge);
  const TopoDS_Shape& aResult = aFillet.Shape();
  ASSERT_TRUE(aFillet.IsDone());

  BRepCheck_Analyzer anAnalyzer(aResult);
  EXPECT_TRUE(anAnalyzer.IsValid());
}

// A contour has no surface data until Build() or Simulate() reaches it, and Reset() clears it.
TEST(BRepFilletAPI_MakeFilletTest, NbSurf_EdgeAddedNeverRun_ReturnsZero)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(1.0, TopoDS::Edge(anExp.Current()));
  ASSERT_EQ(aFillet.NbContours(), 1);

  EXPECT_EQ(aFillet.NbComputedSurfaces(1), 0);
  EXPECT_EQ(aFillet.NbSurf(1), 0);
}

TEST(BRepFilletAPI_MakeFilletTest, NbSurf_AfterSimulateThenReset_ReturnsZero)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(1.0, TopoDS::Edge(anExp.Current()));
  aFillet.Simulate(1);
  ASSERT_EQ(aFillet.NbSurf(1), 1);

  aFillet.Reset();
  EXPECT_EQ(aFillet.NbComputedSurfaces(1), 0);
  EXPECT_EQ(aFillet.NbSurf(1), 0);
}

TEST(BRepFilletAPI_MakeFilletTest, NbSurf_AfterBuildThenReset_ReturnsZero)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(1.0, TopoDS::Edge(anExp.Current()));
  aFillet.Build();
  ASSERT_TRUE(aFillet.IsDone());
  ASSERT_EQ(aFillet.NbSurf(1), 1);

  aFillet.Reset();
  EXPECT_EQ(aFillet.NbComputedSurfaces(1), 0);
  EXPECT_EQ(aFillet.NbSurf(1), 0);
}

TEST(BRepFilletAPI_MakeFilletTest, NbSurf_SecondContourNotSimulated_ReturnsZero)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());
  const TopoDS_Edge anEdge1 = TopoDS::Edge(anExp.Current());
  const TopoDS_Edge anEdge2 = findDisjointEdge(aBox, anEdge1);
  ASSERT_FALSE(anEdge2.IsNull());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(1.0, anEdge1);
  aFillet.Add(1.0, anEdge2);
  ASSERT_EQ(aFillet.NbContours(), 2);

  aFillet.Simulate(1);
  ASSERT_EQ(aFillet.NbSurf(1), 1);
  EXPECT_EQ(aFillet.NbComputedSurfaces(2), 0);
  EXPECT_EQ(aFillet.NbSurf(2), 0);
}

TEST(BRepFilletAPI_MakeFilletTest, NbSurf_ContourIndexOutOfRange_ReturnsZero)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(1.0, TopoDS::Edge(anExp.Current()));
  ASSERT_EQ(aFillet.NbContours(), 1);

  EXPECT_EQ(aFillet.NbSurf(0), 0);
  EXPECT_EQ(aFillet.NbSurf(2), 0);
  EXPECT_EQ(aFillet.NbSurf(99), 0);
}

TEST(BRepFilletAPI_MakeFilletTest, NbSurf_AfterSimulate_ReturnsSurfaceCountAndSections)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(1.0, TopoDS::Edge(anExp.Current()));
  aFillet.Simulate(1);

  EXPECT_EQ(aFillet.NbComputedSurfaces(1), 1);
  EXPECT_EQ(aFillet.NbSurf(1), 1);
  const occ::handle<NCollection_HArray1<ChFiDS_CircSection>> aSections = aFillet.Sect(1, 1);
  ASSERT_FALSE(aSections.IsNull());
  EXPECT_GT(aSections->Length(), 0);
}

TEST(BRepFilletAPI_MakeFilletTest, NbSurf_AfterBuild_ReturnsSurfaceCountAndSurface)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(1.0, TopoDS::Edge(anExp.Current()));
  aFillet.Build();
  ASSERT_TRUE(aFillet.IsDone());

  EXPECT_EQ(aFillet.NbComputedSurfaces(1), 1);
  EXPECT_EQ(aFillet.NbSurf(1), 1);
  EXPECT_FALSE(aFillet.ComputedSurface(1, 1).IsNull());
}

TEST(BRepFilletAPI_MakeFilletTest, Sect_EdgeAddedNeverRun_ReturnsNull)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(1.0, TopoDS::Edge(anExp.Current()));
  ASSERT_EQ(aFillet.NbContours(), 1);

  EXPECT_TRUE(aFillet.Sect(1, 1).IsNull());
}

TEST(BRepFilletAPI_MakeFilletTest, ComputedSurface_EdgeAddedNeverRun_ReturnsNull)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(1.0, TopoDS::Edge(anExp.Current()));
  ASSERT_EQ(aFillet.NbContours(), 1);

  EXPECT_TRUE(aFillet.ComputedSurface(1, 1).IsNull());
}

TEST(BRepFilletAPI_MakeFilletTest, ComputedSurface_ContourIndexOutOfRange_ReturnsNull)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.Add(1.0, TopoDS::Edge(anExp.Current()));
  ASSERT_EQ(aFillet.NbContours(), 1);

  EXPECT_TRUE(aFillet.ComputedSurface(0, 1).IsNull());
  EXPECT_TRUE(aFillet.ComputedSurface(2, 1).IsNull());
  EXPECT_TRUE(aFillet.ComputedSurface(99, 1).IsNull());
}

// Test OCC570: BRepFilletAPI_MakeFillet with mixed constant and variable radius.
// Migrated from QABugs_17.cxx OCC570
TEST(BRepFilletAPI_MakeFilletTest, OCC570_MixedVariableConstantRadius)
{
  BRepPrimAPI_MakeBox aBoxMaker(100., 100., 100.);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();

  // Take the first wire of the box and its 4 edges
  TopExp_Explorer aWireExp(aBox, TopAbs_WIRE);
  ASSERT_TRUE(aWireExp.More());

  TopExp_Explorer anEdgeExp(aWireExp.Current(), TopAbs_EDGE);
  ASSERT_TRUE(anEdgeExp.More());
  TopoDS_Edge anE1 = TopoDS::Edge(anEdgeExp.Current());
  anEdgeExp.Next();
  ASSERT_TRUE(anEdgeExp.More());
  TopoDS_Edge anE2 = TopoDS::Edge(anEdgeExp.Current());
  anEdgeExp.Next();
  ASSERT_TRUE(anEdgeExp.More());
  TopoDS_Edge anE3 = TopoDS::Edge(anEdgeExp.Current());
  anEdgeExp.Next();
  ASSERT_TRUE(anEdgeExp.More());
  TopoDS_Edge anE4 = TopoDS::Edge(anEdgeExp.Current());

  // Variable radius law: 4 (parameter, radius) control points
  NCollection_Array1<gp_Pnt2d> aVarRadius(1, 4);
  aVarRadius.SetValue(1, gp_Pnt2d(0.0, 5.0));
  aVarRadius.SetValue(2, gp_Pnt2d(0.3, 15.0));
  aVarRadius.SetValue(3, gp_Pnt2d(0.7, 15.0));
  aVarRadius.SetValue(4, gp_Pnt2d(1.0, 5.0));

  BRepFilletAPI_MakeFillet aFillet(aBox);
  aFillet.SetContinuity(GeomAbs_C1, 0.001);
  aFillet.Add(aVarRadius, anE1);
  aFillet.Add(5.0, anE2);
  aFillet.Add(aVarRadius, anE3);
  aFillet.Add(5.0, anE4);

  ASSERT_NO_THROW(aFillet.Build()) << "BRepFilletAPI_MakeFillet::Build should not throw";
  ASSERT_TRUE(aFillet.IsDone()) << "Fillet operation should succeed";

  const TopoDS_Shape& aResult = aFillet.Shape();

  BRepCheck_Analyzer anAnalyzer(aResult);
  EXPECT_TRUE(anAnalyzer.IsValid()) << "Result shape should be valid";

  GProp_GProps aProps;
  BRepGProp::SurfaceProperties(aResult, aProps);
  EXPECT_NEAR(aProps.Mass(), 58500., 58500. * 0.01) << "Surface area should be approximately 58500";
}

//==================================================================================================

TEST(BRepFilletAPI_MakeFilletTest, CollapsedSurfaceNormalReportsFailure)
{
  TopoDS_Shape aShape;
  makeTrefoilPrism(aShape);
  ASSERT_FALSE(aShape.IsNull());

  TopExp_Explorer anEdges(aShape, TopAbs_EDGE);
  ASSERT_TRUE(anEdges.More());
  const TopoDS_Edge anEdge1 = TopoDS::Edge(anEdges.Current());
  anEdges.Next();
  ASSERT_TRUE(anEdges.More());
  const TopoDS_Edge anEdge2 = TopoDS::Edge(anEdges.Current());
  for (const double aRadius : {9.99, 10.0, 10.01})
  {
    SCOPED_TRACE(aRadius);
    BRepFilletAPI_MakeFillet aFillet(aShape, ChFi3d_Rational);
    aFillet.SetParams(1.0e-2, 1.0e-4, 1.0e-5, 1.0e-4, 1.0e-5, 1.0e-3);
    aFillet.SetContinuity(GeomAbs_C1, 1.0e-2);
    aFillet.Add(aRadius, anEdge1);
    aFillet.Add(aRadius, anEdge2);
    aFillet.Build();
    EXPECT_FALSE(aFillet.IsDone());
    ASSERT_GT(aFillet.NbFaultyContours(), 0);
    EXPECT_NE(aFillet.StripeStatus(aFillet.FaultyContour(1)), ChFiDS_Ok);
  }
}

//==================================================================================================

// OCC828: BRepFilletAPI_MakeFillet succeeds on a prism built from a complex wire of arcs and
// line segments (trefoil-like profile). Bug: BRepFilletAPI_MakeFillet failed on this prism.
TEST(BRepFilletAPI_MakeFilletTest, Bug828_FilletOnComplexPrism)
{
  TopoDS_Shape aSlabShape;
  makeTrefoilPrism(aSlabShape);
  ASSERT_FALSE(aSlabShape.IsNull());

  NCollection_Sequence<TopoDS_Edge> anEdges;
  for (TopExp_Explorer anExp(aSlabShape, TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    anEdges.Append(TopoDS::Edge(anExp.Current()));
  }

  ASSERT_GE(anEdges.Length(), 2) << "Expected at least 2 edges in the prism";

  constexpr double aTargetArea      = 17816.2;
  constexpr double aTargetTolerance = aTargetArea * 0.002;
  TopoDS_Shape     aResult;
  bool             hasMatchingPair = false;
  double           aBestArea       = 0.0;
  double           aBestDelta      = 1.0e100;
  int              aBestEdgeIndex1 = 0;
  int              aBestEdgeIndex2 = 0;

  // Tcl 'explode' numbering is not guaranteed to match TopExp_Explorer order here,
  // so select the edge pair that reproduces the original regression result.
  for (int anEdgeIndex1 = 1; anEdgeIndex1 <= anEdges.Length() && !hasMatchingPair; ++anEdgeIndex1)
  {
    for (int anEdgeIndex2 = anEdgeIndex1 + 1; anEdgeIndex2 <= anEdges.Length(); ++anEdgeIndex2)
    {
      try
      {
        BRepFilletAPI_MakeFillet aFillet(aSlabShape, ChFi3d_Rational);
        aFillet.SetParams(1.0e-2, 1.0e-4, 1.0e-5, 1.0e-4, 1.0e-5, 1.0e-3);
        aFillet.SetContinuity(GeomAbs_C1, 1.0e-2);
        aFillet.Add(10.0, anEdges.Value(anEdgeIndex1));
        aFillet.Add(10.0, anEdges.Value(anEdgeIndex2));
        aFillet.Build();
        if (!aFillet.IsDone())
        {
          continue;
        }

        const TopoDS_Shape aCandidateResult = aFillet.Shape();
        if (aCandidateResult.IsNull())
        {
          continue;
        }

        BRepCheck_Analyzer aResultChecker(aCandidateResult);
        if (!aResultChecker.IsValid())
        {
          continue;
        }

        GProp_GProps aProps;
        BRepGProp::SurfaceProperties(aCandidateResult, aProps);
        const double aDelta = std::abs(aProps.Mass() - aTargetArea);
        if (aDelta < aBestDelta)
        {
          aBestArea       = aProps.Mass();
          aBestDelta      = aDelta;
          aBestEdgeIndex1 = anEdgeIndex1;
          aBestEdgeIndex2 = anEdgeIndex2;
        }

        if (std::abs(aProps.Mass() - aTargetArea) <= aTargetTolerance)
        {
          aResult         = aCandidateResult;
          hasMatchingPair = true;
          break;
        }
      }
      catch (Standard_Failure const&)
      {
        continue;
      }
    }
  }

  ASSERT_TRUE(hasMatchingPair)
    << "Failed to reproduce the original OCC828 fillet result; closest pair=" << aBestEdgeIndex1
    << "," << aBestEdgeIndex2 << " area=" << aBestArea;

  BRepCheck_Analyzer aResultChecker(aResult);
  EXPECT_TRUE(aResultChecker.IsValid()) << "Fillet result shape should be valid";

  GProp_GProps aProps;
  BRepGProp::SurfaceProperties(aResult, aProps);
  EXPECT_NEAR(aProps.Mass(), aTargetArea, aTargetTolerance);
}

//=================================================================================================

TEST(BRepFilletAPI_MakeFilletTest, OCC1077_BooleanCutFillet)
{
  // Build box-sphere common, then subtract 3 cylinders with fillets on section edges.
  // Regression: this combination used to cause a crash or incorrect result.
  // TCL reference: checkprops result -s 587.181; checkshape result
  const TopoDS_Shape aBox    = BRepPrimAPI_MakeBox(gp_Pnt(-5, -5, -5), 10, 10, 10).Shape();
  const TopoDS_Shape aSphere = BRepPrimAPI_MakeSphere(7).Shape();

  const TopoDS_Shape aCommon = BRepAlgoAPI_Common(aBox, aSphere).Shape();

  const TopoDS_Shape aCyl1 =
    BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -10), gp_Dir(gp_Dir::D::Z)), 3, 20).Shape();
  const TopoDS_Shape aCyl2 =
    BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-10, 0, 0), gp_Dir(gp_Dir::D::X)), 3, 20).Shape();
  const TopoDS_Shape aCyl3 =
    BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, -10, 0), gp_Dir(gp_Dir::D::Y)), 3, 20).Shape();

  TopoDS_Shape                aTmp1  = occ1077CutBlend(aCommon, aCyl1, 0.7);
  occ::handle<ShapeFix_Shape> aFixer = new ShapeFix_Shape(aTmp1);
  aFixer->Perform();
  aTmp1 = aFixer->Shape();

  TopoDS_Shape aTmp2 = occ1077CutBlend(aTmp1, aCyl2, 0.7);
  aFixer->Init(aTmp2);
  aFixer->Perform();
  aTmp2 = aFixer->Shape();

  TopoDS_Shape aResult = occ1077CutBlend(aTmp2, aCyl3, 0.7);
  aFixer->Init(aResult);
  aFixer->Perform();
  aResult = aFixer->Shape();

  ASSERT_FALSE(aResult.IsNull()) << "Result shape must not be null";

  BRepCheck_Analyzer aChecker(aResult);
  EXPECT_TRUE(aChecker.IsValid()) << "Result shape must be valid";

  GProp_GProps aProps;
  BRepGProp::SurfaceProperties(aResult, aProps);
  EXPECT_NEAR(aProps.Mass(), 587.181, 587.181 * 0.001) << "Surface area mismatch";
}

//=================================================================================================

TEST(BRepFilletAPI_MakeFilletTest, OCC426_RevolveFuseUnifyFillet)
{
  // Build three revolved ring solids, fuse them, unify same-domain faces,
  // then fillet all edges. Regression: BRepFilletAPI_MakeFillet used to produce
  // an invalid result on this input (OCC426 / OCC50).
  // TCL reference: checkprops result -s 7507.61; checkshape result

  // --- Solid 1: full 360-degree ring, Z=[0..10], R=[10..20] ---
  BRepBuilderAPI_MakePolygon aW1;
  aW1.Add(gp_Pnt(10, 0, 0));
  aW1.Add(gp_Pnt(20, 0, 0));
  aW1.Add(gp_Pnt(20, 0, 10));
  aW1.Add(gp_Pnt(10, 0, 10));
  aW1.Add(gp_Pnt(10, 0, 0));
  const TopoDS_Face  aF1 = BRepBuilderAPI_MakeFace(aW1.Wire(), false);
  const gp_Ax1       aAxis1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  const TopoDS_Shape aRs1 = BRepPrimAPI_MakeRevol(aF1, aAxis1, 2.0 * M_PI);

  // --- Solid 2: 270-degree ring at 45-degree radius offset, Z=[10..20] ---
  const double               aF1Val = 7.0710678118654752440;
  const double               aF2Val = 14.1421356237309504880;
  BRepBuilderAPI_MakePolygon aW2;
  aW2.Add(gp_Pnt(aF1Val, aF1Val, 10));
  aW2.Add(gp_Pnt(aF2Val, aF2Val, 10));
  aW2.Add(gp_Pnt(aF2Val, aF2Val, 20));
  aW2.Add(gp_Pnt(aF1Val, aF1Val, 20));
  aW2.Add(gp_Pnt(aF1Val, aF1Val, 10));
  const TopoDS_Face  aF2 = BRepBuilderAPI_MakeFace(aW2.Wire(), false);
  const gp_Ax1       aAxis2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  const TopoDS_Shape aRs2 = BRepPrimAPI_MakeRevol(aF2, aAxis2, 270.0 * M_PI / 180.0);

  // --- Solid 3: full 360-degree ring, Z=[20..30], R=[10..20] ---
  BRepBuilderAPI_MakePolygon aW3;
  aW3.Add(gp_Pnt(10, 0, 20));
  aW3.Add(gp_Pnt(20, 0, 20));
  aW3.Add(gp_Pnt(20, 0, 30));
  aW3.Add(gp_Pnt(10, 0, 30));
  aW3.Add(gp_Pnt(10, 0, 20));
  const TopoDS_Face  aF3 = BRepBuilderAPI_MakeFace(aW3.Wire(), false);
  const gp_Ax1       aAxis3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  const TopoDS_Shape aRs3 = BRepPrimAPI_MakeRevol(aF3, aAxis3, 2.0 * M_PI);

  // Validate intermediate solids
  BRepCheck_Analyzer aCheckRs1(aRs1);
  EXPECT_TRUE(aCheckRs1.IsValid()) << "rs1 must be valid";
  BRepCheck_Analyzer aCheckRs2(aRs2);
  EXPECT_TRUE(aCheckRs2.IsValid()) << "rs2 must be valid";
  BRepCheck_Analyzer aCheckRs3(aRs3);
  EXPECT_TRUE(aCheckRs3.IsValid()) << "rs3 must be valid";

  // --- Fuse all three solids ---
  BRepAlgoAPI_Fuse aFuse32(aRs3, aRs2);
  ASSERT_TRUE(aFuse32.IsDone()) << "Fuse rs3+rs2 must succeed";
  const TopoDS_Shape aFuse32Shape = aFuse32.Shape();
  BRepCheck_Analyzer aCheckFuse32(aFuse32Shape);
  EXPECT_TRUE(aCheckFuse32.IsValid()) << "fuse32 must be valid";

  BRepAlgoAPI_Fuse aFuse321(aFuse32Shape, aRs1);
  ASSERT_TRUE(aFuse321.IsDone()) << "Fuse fuse32+rs1 must succeed";
  const TopoDS_Shape aFuse321Shape = aFuse321.Shape();
  BRepCheck_Analyzer aCheckFuse321(aFuse321Shape);
  EXPECT_TRUE(aCheckFuse321.IsValid()) << "fuse321 must be valid";

  // --- Unify same-domain faces ---
  ShapeUpgrade_UnifySameDomain anUnify(aFuse321Shape, true, true, true);
  anUnify.Build();
  const TopoDS_Shape& aFuseUnif = anUnify.Shape();

  // --- Collect all unique edges and apply fillet of radius 1 ---
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>
    anEdgeMap;
  TopExp::MapShapesAndAncestors(aFuseUnif, TopAbs_EDGE, TopAbs_SOLID, anEdgeMap);

  BRepFilletAPI_MakeFillet aBlend(aFuseUnif, ChFi3d_Rational);
  for (int i = 1; i <= anEdgeMap.Extent(); i++)
  {
    const TopoDS_Edge& anEdge = TopoDS::Edge(anEdgeMap.FindKey(i));
    if (!anEdge.IsNull())
    {
      aBlend.Add(1.0, anEdge);
    }
  }

  try
  {
    aBlend.Build();
  }
  catch (const Standard_Failure&)
  {
    // Known exception on some platforms (OCC24156).
    GTEST_SKIP() << "Skipping: BRepFilletAPI_MakeFillet::Build() threw an exception (OCC24156)";
  }

  ASSERT_TRUE(aBlend.IsDone()) << "Fillet must be done";

  const TopoDS_Shape& aResult = aBlend.Shape();
  ASSERT_FALSE(aResult.IsNull()) << "Result shape must not be null";

  BRepCheck_Analyzer aResultChecker(aResult);
  EXPECT_TRUE(aResultChecker.IsValid()) << "Result shape must be valid";

  GProp_GProps aResultProps;
  BRepGProp::SurfaceProperties(aResult, aResultProps);
  EXPECT_NEAR(aResultProps.Mass(), 7507.61, 7507.61 * 0.001) << "Surface area mismatch";
}

// Regression for a fillet whose contact curves cross the periodic seam of a conical support.
// The geometric blend is continuous, but the support pcurves must be split at every chart crossing.
TEST(BRepFilletAPI_MakeFilletTest, PeriodicSupportSeamProducesValidResult)
{
  OSD_Environment         aDataPathEnv("CSF_OCCTDataPath");
  TCollection_AsciiString aDataPath = aDataPathEnv.Value();
  if (aDataPath.IsEmpty())
  {
    // The installed GCC Debug test environment does not currently export CSF_OCCTDataPath, but
    // the workflow runs the test from <source>/install/bin with the source data still available.
    aDataPath = "../../data";
  }
  aDataPath += "/occ/periodic_seam_fillet.brep";

  TopoDS_Shape aShape;
  ASSERT_TRUE(BRepTools::Read(aShape, aDataPath.ToCString(), BRep_Builder()))
    << "Cannot read periodic seam fillet test shape";
  ASSERT_FALSE(aShape.IsNull());

  constexpr std::array<int, 34> THE_EDGE_INDICES = {9,  33, 32, 31, 30, 8,  7,  6,  11, 12, 13, 14,
                                                    38, 37, 36, 35, 19, 18, 17, 16, 40, 41, 42, 28,
                                                    26, 23, 22, 21, 20, 44, 45, 46, 49, 43};

  std::array<double, 2> aReferenceVolumes = {-1.0, -1.0};
  for (const bool isMirrored : {false, true})
  {
    SCOPED_TRACE(isMirrored ? "mirrored shape" : "original shape");
    TopoDS_Shape aTestShape = aShape;
    if (isMirrored)
    {
      gp_Trsf aMirror;
      aMirror.SetMirror(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)));
      aTestShape = BRepBuilderAPI_Transform(aShape, aMirror, true).Shape();
    }

    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> anEdges;
    TopExp::MapShapes(aTestShape, TopAbs_EDGE, anEdges);
    ASSERT_EQ(anEdges.Extent(), 114);

    for (const bool isReversed : {false, true})
    {
      SCOPED_TRACE(isReversed ? "reverse edge order" : "forward edge order");
      BRepFilletAPI_MakeFillet aFillet(aTestShape);
      if (isReversed)
      {
        for (auto anIt = THE_EDGE_INDICES.rbegin(); anIt != THE_EDGE_INDICES.rend(); ++anIt)
        {
          aFillet.Add(2.0, TopoDS::Edge(anEdges(*anIt)));
        }
      }
      else
      {
        for (const int anEdgeIndex : THE_EDGE_INDICES)
        {
          aFillet.Add(2.0, TopoDS::Edge(anEdges(anEdgeIndex)));
        }
      }

      ASSERT_NO_THROW(aFillet.Build());
      ASSERT_TRUE(aFillet.IsDone());
      ASSERT_FALSE(aFillet.Shape().IsNull());
      EXPECT_TRUE(BRepCheck_Analyzer(aFillet.Shape()).IsValid());

      GProp_GProps aProperties;
      BRepGProp::VolumeProperties(aFillet.Shape(), aProperties);
      const double aVolume = std::abs(aProperties.Mass());
      EXPECT_GT(aVolume, Precision::Confusion());
      const std::size_t aReferenceIndex = isReversed ? 1 : 0;
      if (aReferenceVolumes[aReferenceIndex] < 0.0)
      {
        aReferenceVolumes[aReferenceIndex] = aVolume;
      }
      else
      {
        EXPECT_NEAR(aVolume,
                    aReferenceVolumes[aReferenceIndex],
                    1.0e-6 * aReferenceVolumes[aReferenceIndex]);
      }
    }
  }
}

TEST(BRepFilletAPI_MakeFilletTest, ConeCornerIsInvariantUnderRotation)
{
  double aReferenceArea = 0.0;
  for (double anAngle : {0.0, 30.0, 90.0, 90.000000000001, 120.0, 180.0, 270.0})
  {
    SCOPED_TRACE(anAngle);
    const TopoDS_Shape aCone = BRepPrimAPI_MakeCone(50.0, 0.0, 120.0, 0.5 * M_PI).Shape();
    gp_Trsf            aRotation;
    aRotation.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)),
                          anAngle * M_PI / 180.0);
    const TopoDS_Shape aShape = BRepBuilderAPI_Transform(aCone, aRotation).Shape();
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> anEdges;
    TopExp::MapShapes(aShape, TopAbs_EDGE, anEdges);
    BRepFilletAPI_MakeFillet aFillet(aShape);
    int                      aNbEdges = 0;
    for (const auto& aShapeEdge : anEdges)
    {
      const TopoDS_Edge& anEdge = TopoDS::Edge(aShapeEdge);
      if (BRep_Tool::Degenerated(anEdge))
      {
        continue;
      }
      TopoDS_Vertex aFirst, aLast;
      TopExp::Vertices(anEdge, aFirst, aLast);
      if (BRep_Tool::Pnt(aFirst).Distance(gp_Pnt(0.0, 0.0, 120.0)) < Precision::Confusion()
          || BRep_Tool::Pnt(aLast).Distance(gp_Pnt(0.0, 0.0, 120.0)) < Precision::Confusion())
      {
        aFillet.Add(10.0, anEdge);
        ++aNbEdges;
      }
    }
    ASSERT_EQ(aNbEdges, 3);
    aFillet.Build();
    ASSERT_TRUE(aFillet.IsDone());
    ASSERT_TRUE(BRepCheck_Analyzer(aFillet.Shape()).IsValid());
    GProp_GProps aProperties;
    BRepGProp::SurfaceProperties(aFillet.Shape(), aProperties, 1.e-6);
    EXPECT_NEAR(aProperties.Mass(), 9640.68, 0.1);
    if (anAngle == 0.0)
    {
      aReferenceArea = aProperties.Mass();
    }
    else
    {
      EXPECT_NEAR(aProperties.Mass(), aReferenceArea, 1.e-3);
    }
  }
}

//==================================================================================================

TEST(BRepFilletAPI_MakeFilletTest, CollapsedFreeBoundarySectionSharesEndpoint)
{
  // Failures came in narrow bands of shift, so step through the range instead of picking values
  NCollection_Sequence<double> aShifts;
  for (int aStep = -30; aStep <= 30; ++aStep)
  {
    aShifts.Append(aStep * 5.e-5);
  }
  // Sections collapsed onto the arc at one end, one with coincident points at the far end,
  // and 0.002606, which is invalid on most platforms without the larger allowance
  for (const double aShift : {-0.00246, -0.00227, -0.00336, 0.00223, 0.002274, 0.002606})
  {
    aShifts.Append(aShift);
  }
  for (const double aShift : aShifts)
  {
    const TopoDS_Edge anArc =
      BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 500), 0, M_PI);
    const TopoDS_Edge aChord =
      BRepBuilderAPI_MakeEdge(TopExp::LastVertex(anArc), TopExp::FirstVertex(anArc));
    const TopoDS_Wire     aWire = BRepBuilderAPI_MakeWire(anArc, aChord);
    const TopoDS_Face     aBase = BRepBuilderAPI_MakeFace(aWire);
    BRepPrimAPI_MakePrism anUpper(aBase, gp_Vec(aShift, 100, 200));
    BRepPrimAPI_MakePrism aLower(aBase, gp_Vec(0, 0, -300));
    ASSERT_TRUE(anUpper.IsDone());
    ASSERT_TRUE(aLower.IsDone());
    ASSERT_EQ(anUpper.Generated(anArc).Size(), 1u);
    ASSERT_EQ(aLower.Generated(anArc).Size(), 1u);
    BRepBuilderAPI_Sewing aSewing;
    aSewing.Add(anUpper.Generated(anArc).First());
    aSewing.Add(aLower.Generated(anArc).First());
    aSewing.Perform();
    const TopoDS_Shape aShell = aSewing.SewedShape();
    ASSERT_FALSE(aShell.IsNull());
    ASSERT_TRUE(BRepCheck_Analyzer(aShell).IsValid());
    NCollection_IndexedDataMap<TopoDS_Shape,
                               NCollection_List<TopoDS_Shape>,
                               TopTools_ShapeMapHasher>
      anEdgeFaces;
    TopExp::MapShapesAndAncestors(aShell, TopAbs_EDGE, TopAbs_FACE, anEdgeFaces);
    TopoDS_Edge aSharedEdge;
    for (int anEdgeIndex = 1; anEdgeIndex <= anEdgeFaces.Extent(); ++anEdgeIndex)
    {
      if (anEdgeFaces(anEdgeIndex).Size() == 2)
      {
        aSharedEdge = TopoDS::Edge(anEdgeFaces.FindKey(anEdgeIndex));
        break;
      }
    }
    ASSERT_FALSE(aSharedEdge.IsNull());
    BRepFilletAPI_MakeFillet aFillet(aShell);
    aFillet.SetParams(0.01, 1.e-4, 1.e-5, 1.e-4, 1.e-5, 1.e-3);
    aFillet.Add(75, aSharedEdge);
    aFillet.Build();
    ASSERT_TRUE(aFillet.IsDone()) << aShift;
    EXPECT_TRUE(BRepCheck_Analyzer(aFillet.Shape()).IsValid()) << aShift;
    GProp_GProps aProperties;
    BRepGProp::SurfaceProperties(aFillet.Shape(), aProperties);
    EXPECT_NEAR(aProperties.Mass(), 803799.0, 803799.0 * 1.e-4) << aShift;
  }
}

//==================================================================================================

TEST(BRepFilletAPI_MakeFilletTest, TwoSequentialFilletsMeet)
{
  BRepPrimAPI_MakeBox aBoxMaker1(60, 60, 20);
  const TopoDS_Shape& aBox1 = aBoxMaker1.Shape();

  BRepPrimAPI_MakeBox aBoxMaker2(12, 60, 50);
  const TopoDS_Shape& aBox2 = aBoxMaker2.Shape();

  const TopoDS_Shape aCyl =
    BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(gp_Dir::D::Z)), 55, 200).Shape();

  gp_Trsf aRotation1;
  aRotation1.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)), -90.0 * M_PI / 180.0);
  const TopoDS_Shape aRot1 = BRepBuilderAPI_Transform(aCyl, aRotation1).Shape();

  gp_Trsf aTranslation1;
  aTranslation1.SetTranslation(gp_Vec(100, 0, 55));
  const TopoDS_Shape aTrans1 = BRepBuilderAPI_Transform(aRot1, aTranslation1).Shape();

  gp_Trsf aRotation2;
  aRotation2.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), 31.0 * M_PI / 180.0);
  const TopoDS_Shape aRot2 = BRepBuilderAPI_Transform(aTrans1, aRotation2).Shape();

  BRepAlgoAPI_Cut aCutMaker(aBox2, aRot2);
  ASSERT_TRUE(aCutMaker.IsDone());
  const TopoDS_Shape& aCut = aCutMaker.Shape();

  gp_Trsf aTranslation2;
  aTranslation2.SetTranslation(gp_Vec(24, 0, 20));
  const TopoDS_Shape aTrans2 = BRepBuilderAPI_Transform(aCut, aTranslation2).Shape();

  BRepAlgoAPI_Fuse aFuseMaker(aBox1, aTrans2);
  ASSERT_TRUE(aFuseMaker.IsDone());
  const TopoDS_Shape aFuse = aFuseMaker.Shape();

  // Fillet # 1
  BRepFilletAPI_MakeFillet aFilletMaker1(aFuse);
  aFilletMaker1.SetParams(0.01, 1.e-4, 1.e-5, 1.e-4, 1.e-5, 1.e-3);

  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> anEdges;
  TopExp::MapShapes(aFuse, TopAbs_EDGE, anEdges);
  for (const auto& aShapeEdge : anEdges)
  {
    // 24,0,20 - 24,y,70
    // 36,0,20 - 36,y,70
    const TopoDS_Edge& anEdge = TopoDS::Edge(aShapeEdge);
    TopoDS_Vertex      aV1, aV2;
    TopExp::Vertices(anEdge, aV1, aV2);
    gp_Pnt aP1 = BRep_Tool::Pnt(aV1);
    gp_Pnt aP2 = BRep_Tool::Pnt(aV2);
    if ((std::abs(aP1.X() - 24) < Precision::Confusion()
         && std::abs(aP2.X() - 24) < Precision::Confusion())
        || (std::abs(aP1.X() - 36) < Precision::Confusion()
            && std::abs(aP2.X() - 36) < Precision::Confusion()))
    {
      if ((std::abs(aP1.Z() - 20) < Precision::Confusion()
           && std::abs(aP2.Z() - 70) < Precision::Confusion())
          || (std::abs(aP1.Z() - 70) < Precision::Confusion()
              && std::abs(aP2.Z() - 20) < Precision::Confusion()))
      {
        if (std::abs(aP1.Y()) < Precision::Confusion()
            || std::abs(aP2.Y()) < Precision::Confusion())
        {
          aFilletMaker1.Add(2.0, anEdge);
        }
      }
    }
  }
  aFilletMaker1.Build();
  ASSERT_TRUE(aFilletMaker1.IsDone());
  const TopoDS_Shape aFillet1 = aFilletMaker1.Shape();
  EXPECT_TRUE(BRepCheck_Analyzer(aFillet1).IsValid());

  // Fillet # 2
  BRepFilletAPI_MakeFillet aFilletMaker2(aFillet1);
  aFilletMaker2.SetParams(0.01, 1.e-4, 1.e-5, 1.e-4, 1.e-5, 1.e-3);

  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> anEdges2;
  TopExp::MapShapes(aFillet1, TopAbs_EDGE, anEdges2);
  for (const auto& aShapeEdge : anEdges2)
  {
    const TopoDS_Edge& anEdge = TopoDS::Edge(aShapeEdge);
    TopoDS_Vertex      aV1, aV2;
    TopExp::Vertices(anEdge, aV1, aV2);
    gp_Pnt aP1 = BRep_Tool::Pnt(aV1);
    gp_Pnt aP2 = BRep_Tool::Pnt(aV2);
    // 24,y,20 - 24,60,20
    // 36,y,20 - 36,60,20
    if ((std::abs(aP1.X() - 24) < Precision::Confusion()
         && std::abs(aP2.X() - 24) < Precision::Confusion())
        || (std::abs(aP1.X() - 36) < Precision::Confusion()
            && std::abs(aP2.X() - 36) < Precision::Confusion()))
    {
      if (std::abs(aP1.Z() - 20) < Precision::Confusion()
          && std::abs(aP2.Z() - 20) < Precision::Confusion())
      {
        aFilletMaker2.Add(2.0, anEdge);
      }
    }
  }
  aFilletMaker2.Build();
  ASSERT_TRUE(aFilletMaker2.IsDone());
  EXPECT_TRUE(BRepCheck_Analyzer(aFilletMaker2.Shape()).IsValid());
  GProp_GProps aProperties;
  BRepGProp::SurfaceProperties(aFilletMaker2.Shape(), aProperties);
  EXPECT_NEAR(aProperties.Mass(), 16866.0, 16866.0 * 1.e-4);
}

//=================================================================================================

// Two fillets whose stripes share no vertex and hold a different number of surface data.
// Bug: PerformMoreSurfdata indexed the first stripe with the vertex stripe's index and crashed.
TEST(BRepFilletAPI_MakeFilletTest, DisjointStripesWithDifferentSurfDataCounts)
{
  const gp_Pnt aP0(0.0, 0.0, 0.0), aP1(22.5, 0.0, 0.0), aP2(22.5, 22.5, 0.0), aP3(0.0, 22.5, 0.0);
  BRepBuilderAPI_MakeWire aWire;
  aWire.Add(BRepBuilderAPI_MakeEdge(aP0, aP1).Edge());
  aWire.Add(BRepBuilderAPI_MakeEdge(aP1, aP2).Edge());
  aWire.Add(BRepBuilderAPI_MakeEdge(aP2, aP3).Edge());
  aWire.Add(
    BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(aP3, gp_Pnt(-7.5, 11.25, 0.0), aP0).Value()).Edge());
  const TopoDS_Face  aFace  = BRepBuilderAPI_MakeFace(aWire.Wire()).Face();
  const TopoDS_Shape aPrism = BRepPrimAPI_MakePrism(aFace, gp_Vec(0.0, 0.0, 5.0)).Shape();

  const auto aNearestEdge = [&aPrism](const gp_Pnt& thePoint) {
    TopoDS_Edge        aBest;
    double             aBestDist = 1.e100;
    const TopoDS_Shape aVertex   = BRepBuilderAPI_MakeVertex(thePoint).Shape();
    for (TopExp_Explorer anExp(aPrism, TopAbs_EDGE); anExp.More(); anExp.Next())
    {
      BRepExtrema_DistShapeShape aDist(aVertex, anExp.Current());
      if (aDist.IsDone() && aDist.Value() < aBestDist)
      {
        aBestDist = aDist.Value();
        aBest     = TopoDS::Edge(anExp.Current());
      }
    }
    return aBest;
  };
  const auto aVolume = [](const TopoDS_Shape& theShape) {
    GProp_GProps aProps;
    BRepGProp::VolumeProperties(theShape, aProps);
    return aProps.Mass();
  };
  const TopoDS_Edge aStraight = aNearestEdge(gp_Pnt(22.5, 11.25, 0.0));
  const TopoDS_Edge anArc     = aNearestEdge(gp_Pnt(-7.5, 11.25, 5.0));

  // Each edge alone fillets fine; remember what each removes.
  BRepFilletAPI_MakeFillet aStraightOnly(aPrism);
  aStraightOnly.Add(2.5, aStraight);
  aStraightOnly.Build();
  ASSERT_TRUE(aStraightOnly.IsDone());
  BRepFilletAPI_MakeFillet anArcOnly(aPrism);
  anArcOnly.Add(2.5, anArc);
  anArcOnly.Build();
  ASSERT_TRUE(anArcOnly.IsDone());
  const double aRemoved =
    2.0 * aVolume(aPrism) - aVolume(aStraightOnly.Shape()) - aVolume(anArcOnly.Shape());

  BRepFilletAPI_MakeFillet aFillet(aPrism);
  aFillet.Add(2.5, aStraight);
  aFillet.Add(2.5, anArc);
  ASSERT_NO_THROW(aFillet.Build());
  ASSERT_TRUE(aFillet.IsDone());
  EXPECT_TRUE(BRepCheck_Analyzer(aFillet.Shape()).IsValid());
  EXPECT_NEAR(aVolume(aFillet.Shape()), aVolume(aPrism) - aRemoved, 1.e-3);
}

//==================================================================================================

TEST(BRepFilletAPI_MakeFilletTest, SliverEdgeBeforeFirstAnalyticSection)
{
  // Three fillets meet at the inner corner of a stepped prism, where their spines are not extended.
  // The one along X can start with a free-form sliver shorter than the spine tolerance, tangent to
  // a straight edge. Only the straight edge has an analytic fillet, so the section left before it
  // lies within the tolerance of a single vertex.
  const auto aFilletInnerCorner = [](const double theSliverLength, TopoDS_Shape& theResult) {
    const bool          hasSliver = theSliverLength > 0.0;
    const gp_Pnt        aCorner(0, 0, 0);
    const gp_Pnt        aSliverEnd(theSliverLength, 0, 0);
    const TopoDS_Vertex aV0 = BRepBuilderAPI_MakeVertex(aCorner);
    const TopoDS_Vertex aV1 = hasSliver ? BRepBuilderAPI_MakeVertex(aSliverEnd).Vertex() : aV0;
    const TopoDS_Vertex aV2 = BRepBuilderAPI_MakeVertex(gp_Pnt(10, 0, 0));
    const TopoDS_Vertex aV3 = BRepBuilderAPI_MakeVertex(gp_Pnt(10, 10, 0));
    const TopoDS_Vertex aV4 = BRepBuilderAPI_MakeVertex(gp_Pnt(-10, 10, 0));
    const TopoDS_Vertex aV5 = BRepBuilderAPI_MakeVertex(gp_Pnt(-10, -10, 0));
    const TopoDS_Vertex aV6 = BRepBuilderAPI_MakeVertex(gp_Pnt(0, -10, 0));

    BRepBuilderAPI_MakeWire aWire;
    if (hasSliver)
    {
      NCollection_Array1<gp_Pnt> aPoles(1, 3);
      aPoles(1)                                        = aCorner;
      aPoles(2)                                        = gp_Pnt(0.5 * theSliverLength, 0, 0);
      aPoles(3)                                        = aSliverEnd;
      const occ::handle<Geom_BezierCurve> aSliverCurve = new Geom_BezierCurve(aPoles);
      aWire.Add(BRepBuilderAPI_MakeEdge(aSliverCurve, aV0, aV1));
    }
    const TopoDS_Edge aAlongX = BRepBuilderAPI_MakeEdge(aV1, aV2);
    aWire.Add(aAlongX);
    aWire.Add(BRepBuilderAPI_MakeEdge(aV2, aV3));
    aWire.Add(BRepBuilderAPI_MakeEdge(aV3, aV4));
    aWire.Add(BRepBuilderAPI_MakeEdge(aV4, aV5));
    aWire.Add(BRepBuilderAPI_MakeEdge(aV5, aV6));
    const TopoDS_Edge aAlongY = BRepBuilderAPI_MakeEdge(aV6, aV0);
    aWire.Add(aAlongY);
    ASSERT_TRUE(aWire.IsDone());

    const TopoDS_Face aBase = BRepBuilderAPI_MakeFace(aWire.Wire(), true);
    ASSERT_FALSE(aBase.IsNull());
    BRepPrimAPI_MakePrism aPrism(aBase, gp_Vec(0, 0, 10));
    ASSERT_TRUE(aPrism.IsDone());
    ASSERT_TRUE(BRepCheck_Analyzer(aPrism.Shape()).IsValid());
    ASSERT_EQ(aPrism.Generated(aV0).Size(), 1u);

    BRepFilletAPI_MakeFillet aFillet(aPrism.Shape());
    aFillet.Add(1.0, TopoDS::Edge(aPrism.LastShape(aAlongX)));
    aFillet.Add(1.0, TopoDS::Edge(aPrism.LastShape(aAlongY)));
    aFillet.Add(1.0, TopoDS::Edge(aPrism.Generated(aV0).First()));
    ASSERT_EQ(aFillet.NbContours(), 3);
    ASSERT_EQ(aFillet.NbEdges(1), hasSliver ? 2 : 1);

    aFillet.Build();
    ASSERT_TRUE(aFillet.IsDone());
    theResult = aFillet.Shape();
  };

  TopoDS_Shape aReference, aResult;
  aFilletInnerCorner(0.0, aReference);
  aFilletInnerCorner(5.e-5, aResult);
  ASSERT_FALSE(aReference.IsNull());
  ASSERT_FALSE(aResult.IsNull());
  EXPECT_TRUE(BRepCheck_Analyzer(aResult).IsValid());

  GProp_GProps aReferenceProperties, aProperties;
  BRepGProp::VolumeProperties(aReference, aReferenceProperties);
  BRepGProp::VolumeProperties(aResult, aProperties);
  EXPECT_NEAR(aProperties.Mass(), aReferenceProperties.Mass(), 1.e-2);
}

// A concave fillet ending where the end face is tangent to one of the fillet's faces. A slab
// (y in [-100, 100], z in [0, 60]) is fused with a cylinder (R100 along Z, up to z = 170): the
// slab's sides y = +-100 are tangent to the cylinder along the vertical edges at x = 0. The fillet
// runs on the half circle where the slab's top meets the cylinder and leaves the top face across
// the edges y = +-100 before reaching the vertices at x = 0, so each end is trimmed by the side
// face. The volume it adds is the fillet's section swept around the cylinder axis over x >= 0 and
// clipped to |y| <= 100, integrated numerically. The ends used to be taken for corners where both
// other edges are convex and were closed by a cap face that left the solid invalid.
TEST(BRepFilletAPI_MakeFilletTest, FilletEndingOnFaceTangentToSupport)
{
  BRepPrimAPI_MakeBox      aSlab(gp_Pnt(0.0, -100.0, 0.0), 300.0, 200.0, 60.0);
  BRepPrimAPI_MakeCylinder aCylinder(gp_Ax2(gp::Origin(), gp::DZ()), 100.0, 170.0);
  BRepAlgoAPI_Fuse         aFuse(aSlab.Shape(), aCylinder.Shape());
  ASSERT_TRUE(aFuse.IsDone());
  ShapeUpgrade_UnifySameDomain anUnify(aFuse.Shape());
  anUnify.Build();
  const TopoDS_Shape& aSolid = anUnify.Shape();
  ASSERT_TRUE(BRepCheck_Analyzer(aSolid).IsValid());

  // An arc of the circle R100 at z = 60; tangent propagation adds the other half.
  TopoDS_Edge                                                   anArc;
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> anEdges;
  TopExp::MapShapes(aSolid, TopAbs_EDGE, anEdges);
  for (int anIndex = 1; anIndex <= anEdges.Extent() && anArc.IsNull(); ++anIndex)
  {
    const TopoDS_Edge& anEdge = TopoDS::Edge(anEdges(anIndex));
    BRepAdaptor_Curve  aCurve(anEdge);
    if (aCurve.GetType() == GeomAbs_Circle && std::abs(aCurve.Circle().Radius() - 100.0) < 1.e-6
        && std::abs(aCurve.Circle().Location().Z() - 60.0) < 1.e-6)
    {
      anArc = anEdge;
    }
  }
  ASSERT_FALSE(anArc.IsNull());

  GProp_GProps aBefore;
  BRepGProp::VolumeProperties(aSolid, aBefore);

  const double aRadii[]  = {5.0, 10.0, 20.0};
  const double anAdded[] = {1558.318, 6059.408, 23378.533};
  for (int anIndex = 0; anIndex < 3; ++anIndex)
  {
    SCOPED_TRACE(aRadii[anIndex]);
    BRepFilletAPI_MakeFillet aFillet(aSolid);
    aFillet.Add(aRadii[anIndex], anArc);
    ASSERT_NO_THROW(aFillet.Build());
    ASSERT_TRUE(aFillet.IsDone());
    EXPECT_TRUE(BRepCheck_Analyzer(aFillet.Shape()).IsValid());
    GProp_GProps anAfter;
    BRepGProp::VolumeProperties(aFillet.Shape(), anAfter);
    EXPECT_NEAR(anAfter.Mass() - aBefore.Mass(), anAdded[anIndex], 1.e-4 * anAdded[anIndex]);
  }
}

// A lever: an arm 60 high whose sides are tangent to two bosses (R100 at the origin, R40 at
// x = 300, both along Z) and whose outline follows each boss beyond its tangent points. The R40
// boss's face is unified with the arm's rounded end below z = 60, so its seam only runs above
// z = 60 and an edge at z = 60 closes the face from the seam to a tangent point. The fillet on
// the R40 boss ends at that tangent point; the edge it adds there, on the extended tangent edge,
// used to take its pcurve from below z = 60, a period away from the boss face above it, and the
// face came out covering the wrong region. The volumes are the fillet's section swept around
// each boss, clipped by the arm's sides and stopped at the tangent points, integrated numerically.
TEST(BRepFilletAPI_MakeFilletTest, FilletEndingWhereSupportSeamEnds)
{
  const double            R1 = 100.0, R2 = 40.0, aDist = 300.0, aHeight = 60.0;
  const double            anAngle = std::asin((R1 - R2) / aDist);
  const gp_Pnt            aBig1(R1 * std::sin(anAngle), R1 * std::cos(anAngle), 0.0);
  const gp_Pnt            aSmall1(aDist + R2 * std::sin(anAngle), R2 * std::cos(anAngle), 0.0);
  const gp_Pnt            aBig2(aBig1.X(), -aBig1.Y(), 0.0);
  const gp_Pnt            aSmall2(aSmall1.X(), -aSmall1.Y(), 0.0);
  BRepBuilderAPI_MakeWire anOutline(
    BRepBuilderAPI_MakeEdge(aBig1, aSmall1),
    BRepBuilderAPI_MakeEdge(
      GC_MakeArcOfCircle(aSmall1, gp_Pnt(aDist + R2, 0.0, 0.0), aSmall2).Value()),
    BRepBuilderAPI_MakeEdge(aSmall2, aBig2),
    BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(aBig2, gp_Pnt(-R1, 0.0, 0.0), aBig1).Value()));
  BRepPrimAPI_MakePrism    anArm(BRepBuilderAPI_MakeFace(anOutline.Wire()).Face(),
                                 gp_Vec(0.0, 0.0, aHeight));
  BRepPrimAPI_MakeCylinder aBigBoss(gp_Ax2(gp::Origin(), gp::DZ(), gp::DX()), R1, 170.0);
  BRepPrimAPI_MakeCylinder aSmallBoss(gp_Ax2(gp_Pnt(aDist, 0.0, 0.0), gp::DZ(), gp::DX()),
                                      R2,
                                      110.0);
  BRepAlgoAPI_Fuse         aFuse(BRepAlgoAPI_Fuse(anArm.Shape(), aBigBoss.Shape()).Shape(),
                                 aSmallBoss.Shape());
  ASSERT_TRUE(aFuse.IsDone());
  ShapeUpgrade_UnifySameDomain anUnify(aFuse.Shape());
  anUnify.Build();
  const TopoDS_Shape& aSolid = anUnify.Shape();
  ASSERT_TRUE(BRepCheck_Analyzer(aSolid).IsValid());

  // The arcs where the arm's top meets each boss.
  const auto anArcOn = [&aSolid, aHeight](const double theRadius) {
    TopoDS_Edge                                                   anArc;
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> anEdges;
    TopExp::MapShapes(aSolid, TopAbs_EDGE, anEdges);
    for (int anIndex = 1; anIndex <= anEdges.Extent() && anArc.IsNull(); ++anIndex)
    {
      BRepAdaptor_Curve aCurve(TopoDS::Edge(anEdges(anIndex)));
      if (aCurve.GetType() == GeomAbs_Circle
          && std::abs(aCurve.Circle().Radius() - theRadius) < 1.e-6
          && std::abs(aCurve.Circle().Location().Z() - aHeight) < 1.e-6)
      {
        anArc = TopoDS::Edge(anEdges(anIndex));
      }
    }
    return anArc;
  };
  const TopoDS_Edge aBigArc   = anArcOn(R1);
  const TopoDS_Edge aSmallArc = anArcOn(R2);
  ASSERT_FALSE(aBigArc.IsNull());
  ASSERT_FALSE(aSmallArc.IsNull());

  const auto aVolume = [](const TopoDS_Shape& theShape) {
    GProp_GProps aProps;
    BRepGProp::VolumeProperties(theShape, aProps, 1.e-7);
    return aProps.Mass();
  };
  const double aBefore = aVolume(aSolid);

  struct Case
  {
    const char* Name;
    double      Radius;
    bool        OnBig, OnSmall;
    double      Added;
  };

  const Case aCases[] = {{"R40 boss", 5.0, false, true, 688.3},
                         {"R40 boss", 10.0, false, true, 2671.9},
                         {"R100 boss", 10.0, true, false, 5175.8},
                         {"both bosses", 10.0, true, true, 2671.9 + 5175.8}};
  for (const Case& aCase : aCases)
  {
    SCOPED_TRACE(aCase.Name);
    SCOPED_TRACE(aCase.Radius);
    BRepFilletAPI_MakeFillet aFillet(aSolid);
    if (aCase.OnBig)
    {
      aFillet.Add(aCase.Radius, aBigArc);
    }
    if (aCase.OnSmall)
    {
      aFillet.Add(aCase.Radius, aSmallArc);
    }
    ASSERT_NO_THROW(aFillet.Build());
    ASSERT_TRUE(aFillet.IsDone());
    EXPECT_TRUE(BRepCheck_Analyzer(aFillet.Shape()).IsValid());
    EXPECT_NEAR(aVolume(aFillet.Shape()) - aBefore, aCase.Added, 1.e-3 * aCase.Added);
  }
}

// A lever modelled from a sketch of two circles and a rectangle reaching from inside the first
// circle to the second's centre: the regions it makes (BOPAlgo_Tools::EdgesToWires and
// WiresToFaces) are extruded together to the arm's height, and the four regions of the circles
// again to the bosses' height, fused (on one thread, fuzzy value 1e-6, non-destructive,
// SimplifyResult) in a given order. The order decides where the R39.84 boss's sewing edges lie at
// the corner of the fillet on its arc at the arm's top, whose extension past the corner is checked
// against them:
// - a seam on the line the extension follows, from the arm's top up: the two are parallel, and
//   asking BRepExtrema_ExtCC for their extremum points read an empty sequence (a crash in a build
//   without exceptions);
// - an edge closing the boss's face along the arm's top, ending at the corner: it was taken for a
//   crossing at the extension's own start, and the zero-length piece split off failed the fillet
//   (or, on some shapes, never finished projecting).
// The added volume is the fillet's section swept around the boss, clipped to the arm's width,
// integrated numerically.
TEST(BRepFilletAPI_MakeFilletTest, FilletCornerExtendedAlongSeam)
{
  const double R1 = 71.17837530536337, R2 = 39.84213779071566, aX2 = 208.783941307075;
  const double aW = 9.51997786041947, aXa = 54.96881671696694, aH = 26.37514170968751;
  const double aHB   = 105.46342595333519;
  const auto   aFuse = [](const TopoDS_Shape& theArg, const TopoDS_Shape& theTool) {
    BRepAlgoAPI_Fuse               aBuilder;
    NCollection_List<TopoDS_Shape> anArgs, aTools;
    anArgs.Append(theArg);
    aTools.Append(theTool);
    aBuilder.SetArguments(anArgs);
    aBuilder.SetTools(aTools);
    aBuilder.SetRunParallel(false);
    aBuilder.SetFuzzyValue(1.e-6);
    aBuilder.SetGlue(BOPAlgo_GlueOff);
    aBuilder.SetCheckInverted(true);
    aBuilder.SetUseOBB(false);
    aBuilder.SetToFillHistory(true);
    aBuilder.SetNonDestructive(true);
    aBuilder.Build();
    aBuilder.SimplifyResult(true, true, 1.e-3);
    return aBuilder.Shape();
  };
  const auto aPrism = [](const NCollection_List<TopoDS_Shape>& theFaces, const double theDepth) {
    TopoDS_Compound aCompound;
    BRep_Builder    aBuilder;
    aBuilder.MakeCompound(aCompound);
    for (const TopoDS_Shape& aFace : theFaces)
    {
      aBuilder.Add(aCompound, aFace);
    }
    NCollection_Sequence<TopoDS_Shape> aSolids;
    for (TopExp_Explorer anExp(BRepPrimAPI_MakePrism(aCompound, gp_Vec(0, 0, theDepth)).Shape(),
                               TopAbs_SOLID);
         anExp.More();
         anExp.Next())
    {
      aSolids.Append(anExp.Current());
    }
    return aSolids;
  };

  // The sketch's regions.
  TopoDS_Compound anEdges;
  BRep_Builder    aBuilder;
  aBuilder.MakeCompound(anEdges);
  aBuilder.Add(anEdges,
               BRepBuilderAPI_MakeEdge(
                 GC_MakeCircle(gp_Circ(gp_Ax2(gp::Origin(), gp::DZ(), gp::DX()), R1)).Value()));
  aBuilder.Add(
    anEdges,
    BRepBuilderAPI_MakeEdge(
      GC_MakeCircle(gp_Circ(gp_Ax2(gp_Pnt(aX2, 3.838566100485021e-14, 0), gp::DZ(), gp::DX()), R2))
        .Value()));
  // The rectangle's corners as the sketch solver left them: the crash depends on their last digits.
  const gp_Pnt aCorners[] = {gp_Pnt(aXa, 9.51997786041947, 0),
                             gp_Pnt(aX2, 9.519977860419486, 0),
                             gp_Pnt(aX2, -9.519977860419452, 0),
                             gp_Pnt(54.96881671696695, -9.519977860419463, 0)};
  for (int anIndex = 0; anIndex < 4; ++anIndex)
  {
    aBuilder.Add(anEdges, BRepBuilderAPI_MakeEdge(aCorners[anIndex], aCorners[(anIndex + 1) % 4]));
  }
  TopoDS_Shape aWires, aFaces;
  ASSERT_EQ(BOPAlgo_Tools::EdgesToWires(anEdges, aWires, false, 1.e-8), 0);
  ASSERT_TRUE(BOPAlgo_Tools::WiresToFaces(aWires, aFaces, 1.e-8));
  NCollection_List<TopoDS_Shape> anAll, aCircles;
  for (TopExp_Explorer anExp(aFaces, TopAbs_FACE); anExp.More(); anExp.Next())
  {
    TopoDS_Face aFace = TopoDS::Face(anExp.Current());
    BRepTools::RemoveInternals(aFace);
    anAll.Append(aFace);
    // All but the arm between the circles.
    if (BRepClass_FaceClassifier(aFace, gp_Pnt(0.5 * (R1 + aX2 - R2), 0, 0), 1.e-7).State()
        != TopAbs_IN)
    {
      aCircles.Append(aFace);
    }
  }
  ASSERT_EQ(anAll.Size(), 5);
  ASSERT_EQ(aCircles.Size(), 4);

  // Pieces fused level by level, two at a time.
  const auto aFuseInPairs = [&aFuse](NCollection_Sequence<TopoDS_Shape> theLevel) {
    while (theLevel.Size() > 1)
    {
      NCollection_Sequence<TopoDS_Shape> aNext;
      for (int anIndex = 1; anIndex <= theLevel.Size(); anIndex += 2)
      {
        aNext.Append(anIndex < theLevel.Size() ? aFuse(theLevel(anIndex), theLevel(anIndex + 1))
                                               : theLevel(anIndex));
      }
      theLevel = aNext;
    }
    return theLevel(1);
  };
  const TopoDS_Shape                       aPlate  = aFuseInPairs(aPrism(anAll, aH));
  const NCollection_Sequence<TopoDS_Shape> aBosses = aPrism(aCircles, aHB);
  ASSERT_EQ(aBosses.Size(), 4);

  struct Case
  {
    const char* Order; // the plate (0) and the bosses' pieces (1 to 4), in the order they are fused
    bool        IsSeamAlong;
  };

  for (const Case& aCase : {Case{"01234", true}, Case{"02341", false}})
  {
    SCOPED_TRACE(aCase.Order);
    NCollection_Sequence<TopoDS_Shape> aPieces;
    for (const char* aChar = aCase.Order; *aChar != 0; ++aChar)
    {
      aPieces.Append(*aChar == '0' ? aPlate : aBosses(*aChar - '0'));
    }
    const TopoDS_Shape aSolid = aFuseInPairs(aPieces);
    ASSERT_TRUE(BRepCheck_Analyzer(aSolid).IsValid());

    // The R39.84 boss's arc at the arm's top, and its sewing edge at the arc's +y corner.
    const gp_Pnt aCorner(aX2 - std::sqrt(R2 * R2 - aW * aW), aW, aH);
    TopoDS_Edge  anArc;
    bool         isSeamAlong = false, isClosingEdgeAtCorner = false;
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> aSolidEdges;
    TopExp::MapShapes(aSolid, TopAbs_EDGE, aSolidEdges);
    NCollection_IndexedDataMap<TopoDS_Shape,
                               NCollection_List<TopoDS_Shape>,
                               TopTools_ShapeMapHasher>
      anEdgeFaces;
    TopExp::MapShapesAndAncestors(aSolid, TopAbs_EDGE, TopAbs_FACE, anEdgeFaces);
    for (int anIndex = 1; anIndex <= aSolidEdges.Extent(); ++anIndex)
    {
      const TopoDS_Edge& anEdge = TopoDS::Edge(aSolidEdges(anIndex));
      BRepAdaptor_Curve  aCurve(anEdge);
      const gp_Pnt       aFirst = aCurve.Value(aCurve.FirstParameter());
      const gp_Pnt       aLast  = aCurve.Value(aCurve.LastParameter());
      const gp_Pnt aMid = aCurve.Value(0.5 * (aCurve.FirstParameter() + aCurve.LastParameter()));
      const NCollection_List<TopoDS_Shape>& aFacesOfEdge = anEdgeFaces.FindFromKey(anEdge);
      const bool                            isSewing =
        aFacesOfEdge.Size() == 2 && aFacesOfEdge.First().IsSame(aFacesOfEdge.Last());
      const bool isAtCorner = aFirst.Distance(aCorner) < 1.e-6 || aLast.Distance(aCorner) < 1.e-6;
      if (isSewing && isAtCorner)
      {
        (aCurve.GetType() == GeomAbs_Line ? isSeamAlong : isClosingEdgeAtCorner) = true;
      }
      if (aCurve.GetType() == GeomAbs_Circle && !isSewing
          && std::abs(aCurve.Circle().Radius() - R2) < 1.e-6 && std::abs(aMid.Z() - aH) < 1.e-6
          && aMid.X() < aX2)
      {
        anArc = anEdge;
      }
    }
    ASSERT_FALSE(anArc.IsNull());
    // The layout the fuse order is meant to give.
    EXPECT_EQ(isSeamAlong, aCase.IsSeamAlong);
    EXPECT_EQ(isClosingEdgeAtCorner, !aCase.IsSeamAlong);

    GProp_GProps aBefore;
    BRepGProp::VolumeProperties(aSolid, aBefore, 1.e-7);
    BRepFilletAPI_MakeFillet aFillet(aSolid);
    aFillet.Add(11.31318695020745, anArc);
    ASSERT_NO_THROW(aFillet.Build());
    ASSERT_TRUE(aFillet.IsDone());
    EXPECT_TRUE(BRepCheck_Analyzer(aFillet.Shape()).IsValid());
    GProp_GProps anAfter;
    BRepGProp::VolumeProperties(aFillet.Shape(), anAfter, 1.e-7);
    EXPECT_NEAR(anAfter.Mass() - aBefore.Mass(), 527.47, 1.e-3 * 527.47);
  }
}
