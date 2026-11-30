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

#include <BOPAlgo_ArgumentAnalyzer.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopoDS_Wire.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <ChFiDS_ChamfMode.hxx>
#include <ChFiDS_CircSection.hxx>
#include <gp_Pnt.hxx>
#include <GProp_GProps.hxx>
#include <Precision.hxx>
#include <TopLoc_Location.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Tool.hxx>
#include <gp_Ax2.hxx>
#include <NCollection_HArray1.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <Standard_ConstructionError.hxx>
#include <Standard_Failure.hxx>
#include <Standard_OutOfRange.hxx>
#include <StdFail_NotDone.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>

#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace
{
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

TEST(BRepFilletAPI_MakeChamferTest, SymmetricChamfer)
{
  BRepPrimAPI_MakeBox aBoxMaker(20.0, 20.0, 20.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());
  const TopoDS_Edge& anEdge = TopoDS::Edge(anExp.Current());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  aChamfer.Add(2.0, anEdge);
  const TopoDS_Shape& aResult = aChamfer.Shape();
  ASSERT_TRUE(aChamfer.IsDone());

  BRepCheck_Analyzer anAnalyzer(aResult);
  EXPECT_TRUE(anAnalyzer.IsValid());
}

TEST(BRepFilletAPI_MakeChamferTest, AsymmetricChamfer)
{
  BRepPrimAPI_MakeBox aBoxMaker(20.0, 20.0, 20.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>
    anEdgeFaceMap;
  TopExp::MapShapesAndAncestors(aBox, TopAbs_EDGE, TopAbs_FACE, anEdgeFaceMap);

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());
  const TopoDS_Edge& anEdge = TopoDS::Edge(anExp.Current());
  const TopoDS_Face& aFace  = TopoDS::Face(anEdgeFaceMap.FindFromKey(anEdge).First());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  aChamfer.Add(1.0, 3.0, anEdge, aFace);
  const TopoDS_Shape& aResult = aChamfer.Shape();
  ASSERT_TRUE(aChamfer.IsDone());

  BRepCheck_Analyzer anAnalyzer(aResult);
  EXPECT_TRUE(anAnalyzer.IsValid());
}

// A contour has no surface data until Build() or Simulate() reaches it, and Reset() clears it.
TEST(BRepFilletAPI_MakeChamferTest, NbSurf_EdgeAddedNeverRun_ReturnsZero)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  aChamfer.Add(1.0, TopoDS::Edge(anExp.Current()));
  ASSERT_EQ(aChamfer.NbContours(), 1);

  EXPECT_EQ(aChamfer.NbSurf(1), 0);
}

TEST(BRepFilletAPI_MakeChamferTest, NbSurf_AfterSimulateThenReset_ReturnsZero)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  aChamfer.Add(1.0, TopoDS::Edge(anExp.Current()));
  aChamfer.Simulate(1);
  ASSERT_EQ(aChamfer.NbSurf(1), 1);

  aChamfer.Reset();
  EXPECT_EQ(aChamfer.NbSurf(1), 0);
}

TEST(BRepFilletAPI_MakeChamferTest, NbSurf_AfterBuildThenReset_ReturnsZero)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  aChamfer.Add(1.0, TopoDS::Edge(anExp.Current()));
  aChamfer.Build();
  ASSERT_TRUE(aChamfer.IsDone());
  ASSERT_EQ(aChamfer.NbSurf(1), 1);

  aChamfer.Reset();
  EXPECT_EQ(aChamfer.NbSurf(1), 0);
}

TEST(BRepFilletAPI_MakeChamferTest, NbSurf_SecondContourNotSimulated_ReturnsZero)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());
  const TopoDS_Edge anEdge1 = TopoDS::Edge(anExp.Current());
  const TopoDS_Edge anEdge2 = findDisjointEdge(aBox, anEdge1);
  ASSERT_FALSE(anEdge2.IsNull());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  aChamfer.Add(1.0, anEdge1);
  aChamfer.Add(1.0, anEdge2);
  ASSERT_EQ(aChamfer.NbContours(), 2);

  aChamfer.Simulate(1);
  ASSERT_EQ(aChamfer.NbSurf(1), 1);
  EXPECT_EQ(aChamfer.NbSurf(2), 0);
}

TEST(BRepFilletAPI_MakeChamferTest, NbSurf_ContourIndexOutOfRange_ReturnsZero)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  aChamfer.Add(1.0, TopoDS::Edge(anExp.Current()));
  ASSERT_EQ(aChamfer.NbContours(), 1);

  EXPECT_EQ(aChamfer.NbSurf(0), 0);
  EXPECT_EQ(aChamfer.NbSurf(2), 0);
  EXPECT_EQ(aChamfer.NbSurf(99), 0);
}

TEST(BRepFilletAPI_MakeChamferTest, NbSurf_AfterSimulate_ReturnsSurfaceCountAndSections)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  aChamfer.Add(1.0, TopoDS::Edge(anExp.Current()));
  aChamfer.Simulate(1);

  EXPECT_EQ(aChamfer.NbSurf(1), 1);
  const occ::handle<NCollection_HArray1<ChFiDS_CircSection>> aSections = aChamfer.Sect(1, 1);
  ASSERT_FALSE(aSections.IsNull());
  EXPECT_GT(aSections->Length(), 0);
}

TEST(BRepFilletAPI_MakeChamferTest, NbSurf_AfterBuild_ReturnsSurfaceCount)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  aChamfer.Add(1.0, TopoDS::Edge(anExp.Current()));
  aChamfer.Build();
  ASSERT_TRUE(aChamfer.IsDone());

  EXPECT_EQ(aChamfer.NbSurf(1), 1);
}

TEST(BRepFilletAPI_MakeChamferTest, Sect_EdgeAddedNeverRun_ReturnsNull)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  aChamfer.Add(1.0, TopoDS::Edge(anExp.Current()));
  ASSERT_EQ(aChamfer.NbContours(), 1);

  EXPECT_TRUE(aChamfer.Sect(1, 1).IsNull());
}

// Chamfer every edge of a flat 50x50x10 slab with distance 5. The top and
// bottom chamfers of each 50x10 side face (5 + 5) exactly consume the 10 mm
// height, so the intervening side faces must be removed and the opposing
// chamfers must meet cleanly, leaving no degenerate mid edges (issue #1177).
TEST(BRepFilletAPI_MakeChamferTest, Issue1177_ChamferAllEdgesFlatBox_SucceedsWithoutCrash)
{
  BRepPrimAPI_MakeBox aBoxMaker(50.0, 50.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  for (TopExp_Explorer anExp(aBox, TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    aChamfer.Add(5.0, TopoDS::Edge(anExp.Current()));
  }

  ASSERT_NO_THROW(aChamfer.Build()) << "Chamfer build must not crash";

  EXPECT_TRUE(aChamfer.IsDone())
    << "Chamfering all edges of a 50x50x10 slab with d=5 should succeed (issue #1177)";

  if (!aChamfer.IsDone())
  {
    return;
  }

  const TopoDS_Shape& aResult = aChamfer.Shape();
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
  EXPECT_LE(aMaxTolerance, 1.01e-4)
    << "Chamfer construction must not hide inconsistent edge parameterization with tolerance";
}

namespace
{
//==================================================================================================

//! Add one edge per contour, taken from the edges that meet at the first vertex of theBox.
void addContours(BRepFilletAPI_MakeChamfer& theChamfer, const TopoDS_Shape& theBox, const int theNb)
{
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>
    aVertexEdges;
  TopExp::MapShapesAndAncestors(theBox, TopAbs_VERTEX, TopAbs_EDGE, aVertexEdges);
  int aNbAdded = 0;
  for (const TopoDS_Shape& anEdge : aVertexEdges.FindFromIndex(1))
  {
    if (aNbAdded < theNb)
    {
      theChamfer.Add(1.0, TopoDS::Edge(anEdge));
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

//! Every call raises, except Length above the range, which answers -1.
void expectContourAccessorsReject(const BRepFilletAPI_MakeChamfer& theChamfer)
{
  for (const int anIndex : outOfRangeIndices(theChamfer.NbContours()))
  {
    SCOPED_TRACE(anIndex);
    double aDist1 = 0.0;
    double aDist2 = 0.0;
    EXPECT_THROW(theChamfer.NbEdges(anIndex), Standard_OutOfRange);
    EXPECT_THROW(theChamfer.Edge(anIndex, 1), Standard_OutOfRange);
    EXPECT_THROW(theChamfer.GetDist(anIndex, aDist1), Standard_OutOfRange);
    EXPECT_THROW(theChamfer.Dists(anIndex, aDist1, aDist2), Standard_OutOfRange);
    EXPECT_THROW(theChamfer.GetDistAngle(anIndex, aDist1, aDist2), Standard_OutOfRange);
    EXPECT_THROW(theChamfer.IsTwoDistances(anIndex), Standard_OutOfRange);
    EXPECT_THROW(theChamfer.IsDistanceAngle(anIndex), Standard_OutOfRange);
    if (anIndex < 1)
    {
      EXPECT_THROW(theChamfer.Length(anIndex), Standard_OutOfRange);
    }
    else
    {
      EXPECT_EQ(theChamfer.Length(anIndex), -1.0);
    }
  }
}

} // namespace

// Contour accessors raise for an index outside 1..NbContours().
TEST(BRepFilletAPI_MakeChamferTest, ContourIndex_NothingAdded_AccessorsThrow)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  ASSERT_EQ(aChamfer.NbContours(), 0);

  expectContourAccessorsReject(aChamfer);
}

TEST(BRepFilletAPI_MakeChamferTest, ContourIndex_OneContour_AccessorsThrow)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  addContours(aChamfer, aBox, 1);
  ASSERT_EQ(aChamfer.NbContours(), 1);

  expectContourAccessorsReject(aChamfer);
}

TEST(BRepFilletAPI_MakeChamferTest, ContourIndex_TwoContours_AccessorsThrow)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  addContours(aChamfer, aBox, 2);
  ASSERT_EQ(aChamfer.NbContours(), 2);

  expectContourAccessorsReject(aChamfer);
}

// After Build, three edges at a vertex add a corner stripe without a spine after the contours.
TEST(BRepFilletAPI_MakeChamferTest, ContourIndex_AfterBuildWithCorner_AccessorsThrow)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  addContours(aChamfer, aBox, 3);
  ASSERT_EQ(aChamfer.NbContours(), 3);
  aChamfer.Build();
  ASSERT_TRUE(aChamfer.IsDone());

  expectContourAccessorsReject(aChamfer);
}

// A valid index answers as before, and Length still answers -1 above the range.
TEST(BRepFilletAPI_MakeChamferTest, ContourIndex_InRange_AnswersUnchanged)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  addContours(aChamfer, aBox, 2);
  ASSERT_EQ(aChamfer.NbContours(), 2);

  for (int anIndex = 1; anIndex <= 2; ++anIndex)
  {
    SCOPED_TRACE(anIndex);
    double aDist = 0.0;
    EXPECT_EQ(aChamfer.NbEdges(anIndex), 1);
    EXPECT_FALSE(aChamfer.Edge(anIndex, 1).IsNull());
    EXPECT_NEAR(aChamfer.Length(anIndex), 10.0, 1.0e-9);
    aChamfer.GetDist(anIndex, aDist);
    EXPECT_NEAR(aDist, 1.0, 1.0e-12);
    EXPECT_FALSE(aChamfer.IsTwoDistances(anIndex));
    EXPECT_FALSE(aChamfer.IsDistanceAngle(anIndex));
  }
  EXPECT_EQ(aChamfer.Length(3), -1.0);
  EXPECT_EQ(aChamfer.Length(std::numeric_limits<int>::max()), -1.0);

  aChamfer.Build();
  ASSERT_TRUE(aChamfer.IsDone());
}

TEST(BRepFilletAPI_MakeChamferTest, ChamferMoreFaces)
{
  BRepPrimAPI_MakeBox aBoxMaker(20.0, 20.0, 20.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopExp_Explorer anExp(aBox, TopAbs_EDGE);
  ASSERT_TRUE(anExp.More());
  const TopoDS_Edge& anEdge = TopoDS::Edge(anExp.Current());

  BRepFilletAPI_MakeChamfer aChamfer(aBox);
  aChamfer.Add(2.0, anEdge);
  const TopoDS_Shape& aResult = aChamfer.Shape();
  ASSERT_TRUE(aChamfer.IsDone());

  int aFaceCount = 0;
  for (TopExp_Explorer aFaceExp(aResult, TopAbs_FACE); aFaceExp.More(); aFaceExp.Next())
  {
    aFaceCount++;
  }
  EXPECT_GT(aFaceCount, 6);
}

// Regression test for issue #1163: chamfer after boolean fusion must not crash
// due to null shapes in IntersectMoreCorner when topology maps carry stale data.
// Edges at vertices shared by 3+ faces are selected to exercise the complex
// corner-processing paths (IntersectMoreCorner / PerformOneCorner).
TEST(BRepFilletAPI_MakeChamferTest, ChamferAfterBooleanFusion)
{
  BRepPrimAPI_MakeBox aBoxMaker(10.0, 10.0, 10.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  gp_Ax2                   anAxis(gp_Pnt(5.0, 0.0, 5.0), gp_Dir(0.0, 1.0, 0.0));
  BRepPrimAPI_MakeCylinder aCylMaker(anAxis, 3.0, 10.0);
  const TopoDS_Shape&      aCyl = aCylMaker.Shape();
  ASSERT_TRUE(aCylMaker.IsDone());

  BRepAlgoAPI_Fuse aFuse(aBox, aCyl);
  ASSERT_TRUE(aFuse.IsDone());
  const TopoDS_Shape& aFused = aFuse.Shape();

  // Build vertex-to-face count map to identify complex vertices (3+ faces).
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>
    aVtxFaceMap;
  TopExp::MapShapesAndAncestors(aFused, TopAbs_VERTEX, TopAbs_FACE, aVtxFaceMap);

  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>
    anEdgeFaceMap;
  TopExp::MapShapesAndAncestors(aFused, TopAbs_EDGE, TopAbs_FACE, anEdgeFaceMap);

  // Select edges at vertices with 3+ adjacent faces (complex topology).
  // The box-cylinder fusion geometry above is deterministic and always produces
  // such edges at the intersection seam, so the assertion below is reliable.
  BRepFilletAPI_MakeChamfer aChamfer(aFused);
  int                       anEdgeCount = 0;
  for (TopExp_Explorer anEdgeExp(aFused, TopAbs_EDGE); anEdgeExp.More() && anEdgeCount < 4;
       anEdgeExp.Next())
  {
    const TopoDS_Edge& anEdge = TopoDS::Edge(anEdgeExp.Current());
    if (!anEdgeFaceMap.Contains(anEdge) || anEdgeFaceMap.FindFromKey(anEdge).IsEmpty())
    {
      continue;
    }

    // Check if any vertex of this edge has 3+ faces.
    bool hasComplexVertex = false;
    for (TopExp_Explorer aVtxExp(anEdge, TopAbs_VERTEX); aVtxExp.More(); aVtxExp.Next())
    {
      if (aVtxFaceMap.Contains(aVtxExp.Current())
          && aVtxFaceMap.FindFromKey(aVtxExp.Current()).Size() >= 3)
      {
        hasComplexVertex = true;
        break;
      }
    }
    if (!hasComplexVertex)
    {
      continue;
    }

    const TopoDS_Face& aFace = TopoDS::Face(anEdgeFaceMap.FindFromKey(anEdge).First());
    aChamfer.Add(0.5, 0.5, anEdge, aFace);
    anEdgeCount++;
  }
  ASSERT_GT(anEdgeCount, 0);

  // Must not crash; may succeed or fail gracefully with IsDone() == false.
  try
  {
    aChamfer.Build();
    if (aChamfer.IsDone())
    {
      BRepCheck_Analyzer anAnalyzer(aChamfer.Shape());
      EXPECT_TRUE(anAnalyzer.IsValid());
    }
  }
  catch (const Standard_Failure&)
  {
    // Exception instead of crash is acceptable.
  }
}

// Regression test for issue #1163: sequential chamfers on the same shape
// must not crash due to stale TShape pointers in internal topology maps.
// Each iteration selects a different edge (by index) and verifies the shape
// topology changes, ensuring that successive operations actually modify the
// topology maps that trigger the bug.
TEST(BRepFilletAPI_MakeChamferTest, SequentialChamferNoCrash)
{
  BRepPrimAPI_MakeBox aBoxMaker(20.0, 20.0, 20.0);
  const TopoDS_Shape& aBox = aBoxMaker.Shape();
  ASSERT_TRUE(aBoxMaker.IsDone());

  TopoDS_Shape aShape        = aBox;
  int          aPrevEdges    = 0;
  int          aSuccessCount = 0;

  for (int i = 0; i < 3; ++i)
  {
    // Count edges and pick a different one each iteration.
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> anEdgeMap;
    TopExp::MapShapes(aShape, TopAbs_EDGE, anEdgeMap);
    if (anEdgeMap.IsEmpty())
    {
      break;
    }

    // Verify topology actually changed after each successful chamfer.
    if (i > 0 && aPrevEdges > 0)
    {
      EXPECT_NE(anEdgeMap.Extent(), aPrevEdges);
    }
    aPrevEdges = anEdgeMap.Extent();

    // Select edge at different position each iteration to avoid re-chamfering the same edge.
    int                anIdx  = (i * 3 + 1) % anEdgeMap.Extent() + 1;
    const TopoDS_Edge& anEdge = TopoDS::Edge(anEdgeMap(anIdx));

    BRepFilletAPI_MakeChamfer aChamfer(aShape);
    aChamfer.Add(1.0, anEdge);

    try
    {
      aChamfer.Build();
      if (aChamfer.IsDone())
      {
        aShape = aChamfer.Shape();
        aSuccessCount++;
      }
      else
      {
        break;
      }
    }
    catch (const Standard_ConstructionError&)
    {
      // Null-guard from Fix 4 (Arcprolbis) - acceptable graceful failure.
      break;
    }
    catch (const StdFail_NotDone&)
    {
      // Null-guard from Fix 3 (Arcprol) or existing Fv check - acceptable.
      break;
    }
  }
  // Verify at least one chamfer iteration succeeded, ensuring the test
  // meaningfully exercises topology changes rather than trivially passing.
  EXPECT_GE(aSuccessCount, 1);
}

TEST(BRepFilletAPI_MakeChamferTest, PenetrationChamferOnClosedSplineEdge)
{
  double aReferenceVolume = 0.0;
  for (double aRadius : {10.0, std::nextafter(10.0, 0.0)})
  {
    SCOPED_TRACE(aRadius);
    const double aScale    = aRadius / 10.0;
    TopoDS_Shape aCylinder = BRepPrimAPI_MakeCylinder(aRadius, 50.0 * aScale).Shape();
    gp_Trsf      aTransform;
    aTransform.SetTranslation(gp_Vec(1.e-10, 0.0, 0.0));
    aCylinder.Move(TopLoc_Location(aTransform));
    const TopoDS_Shape aBox =
      BRepPrimAPI_MakeBox(gp_Pnt(-20.0 * aScale, -20.0 * aScale, -20.0 * aScale),
                          40.0 * aScale,
                          40.0 * aScale,
                          40.0 * aScale)
        .Shape();
    BRepAlgoAPI_Fuse aFuse(aCylinder, aBox);
    ASSERT_TRUE(aFuse.IsDone());
    BRepBuilderAPI_NurbsConvert aConversion(aFuse.Shape());
    ASSERT_TRUE(aConversion.IsDone());
    const TopoDS_Shape& aShape = aConversion.Shape();
    TopoDS_Face         aFace;
    TopoDS_Edge         anEdge;
    for (TopExp_Explorer aFaceIt(aShape, TopAbs_FACE); aFaceIt.More(); aFaceIt.Next())
    {
      const TopoDS_Face& aCandidateFace = TopoDS::Face(aFaceIt.Current());
      if (!BRepAdaptor_Surface(aCandidateFace).IsUPeriodic())
      {
        continue;
      }
      for (TopExp_Explorer anEdgeIt(aCandidateFace, TopAbs_EDGE); anEdgeIt.More(); anEdgeIt.Next())
      {
        const TopoDS_Edge& aCandidateEdge = TopoDS::Edge(anEdgeIt.Current());
        BRepAdaptor_Curve  aCurve(aCandidateEdge);
        if (aCurve.IsClosed()
            && std::abs(aCurve.Value(aCurve.FirstParameter()).Z() - 20.0 * aScale)
                 <= Precision::Confusion())
        {
          aFace  = aCandidateFace;
          anEdge = aCandidateEdge;
        }
      }
    }
    ASSERT_FALSE(anEdge.IsNull());
    BRepFilletAPI_MakeChamfer aChamfer(aShape);
    aChamfer.SetMode(ChFiDS_ConstThroatWithPenetrationChamfer);
    ASSERT_NO_THROW(aChamfer.Add(aScale, 2.0 * aScale, anEdge, aFace));
    aChamfer.Build();
    ASSERT_TRUE(aChamfer.IsDone());
    const TopoDS_Shape& aResult = aChamfer.Shape();
    EXPECT_TRUE(BRepCheck_Analyzer(aResult).IsValid());
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> aFaces, aSolids;
    TopExp::MapShapes(aResult, TopAbs_FACE, aFaces);
    TopExp::MapShapes(aResult, TopAbs_SOLID, aSolids);
    EXPECT_EQ(aFaces.Extent(), 9);
    EXPECT_EQ(aSolids.Extent(), 1);
    GProp_GProps aProperties;
    BRepGProp::VolumeProperties(aResult, aProperties, 1.e-9);
    if (aRadius == 10.0)
    {
      aReferenceVolume = aProperties.Mass();
    }
    EXPECT_NEAR(aProperties.Mass(), aReferenceVolume, aReferenceVolume * 1.e-7);
    for (TopExp_Explorer anEdgeIt(aResult, TopAbs_EDGE); anEdgeIt.More(); anEdgeIt.Next())
    {
      EXPECT_LE(BRep_Tool::Tolerance(TopoDS::Edge(anEdgeIt.Current())), 1.e-4);
    }
    for (TopExp_Explorer aVertexIt(aResult, TopAbs_VERTEX); aVertexIt.More(); aVertexIt.Next())
    {
      EXPECT_LE(BRep_Tool::Tolerance(TopoDS::Vertex(aVertexIt.Current())), 1.e-4);
    }
  }
}

namespace
{
TopoDS_Edge makeLedgeArc(const gp_Pnt& theStart, const gp_Pnt& theEnd, const gp_Pnt& theCenter)
{
  const gp_Vec aStart(theCenter, theStart);
  const gp_Vec anEnd(theCenter, theEnd);
  const gp_Pnt aMid = theCenter.Translated((aStart + anEnd).Normalized() * aStart.Magnitude());
  return BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(theStart, aMid, theEnd).Value()).Edge();
}

TopoDS_Edge makeLedgeSegment(const gp_Pnt& theStart, const gp_Pnt& theEnd)
{
  return BRepBuilderAPI_MakeEdge(theStart, theEnd).Edge();
}

TopoDS_Shape makeTangentLedge()
{
  const gp_Pnt aBackLower(-15, -12, 10), aBackUpper(-15, 12, 10);
  const gp_Pnt aSideLower(0, -12, 10), aSideUpper(0, 12, 10);
  const gp_Pnt aBendLower(0, -4, 10), aBendUpper(0, 4, 10);
  // Each outer arc touches the upright at a tangent point on the ledge.
  const gp_Pnt aJoinLower(4.8, -10.4, 10), aJoinUpper(4.8, 10.4, 10);
  const gp_Pnt anOuterCenterLower(9, -16, 10), anOuterCenterUpper(9, 16, 10);
  const gp_Pnt anOuterLower(9, -9, 10), anOuterUpper(9, 9, 10);
  const gp_Pnt aTipLower(25, -7, 10), aTipUpper(25, 7, 10);
  const gp_Pnt aShoulderLower(23, -9, 10), aShoulderUpper(23, 9, 10);
  const gp_Pnt aFrontLower(8, -4, 10), aFrontUpper(8, 4, 10);

  BRepBuilderAPI_MakeWire aFootprint;
  aFootprint.Add(makeLedgeSegment(aBackLower, aSideLower));
  aFootprint.Add(makeLedgeArc(aSideLower, aJoinLower, aBendLower));
  aFootprint.Add(makeLedgeArc(aJoinLower, anOuterLower, anOuterCenterLower));
  aFootprint.Add(makeLedgeSegment(anOuterLower, aShoulderLower));
  aFootprint.Add(makeLedgeArc(aShoulderLower, aTipLower, gp_Pnt(23, -7, 10)));
  aFootprint.Add(makeLedgeSegment(aTipLower, aTipUpper));
  aFootprint.Add(makeLedgeArc(aTipUpper, aShoulderUpper, gp_Pnt(23, 7, 10)));
  aFootprint.Add(makeLedgeSegment(aShoulderUpper, anOuterUpper));
  aFootprint.Add(makeLedgeArc(anOuterUpper, aJoinUpper, anOuterCenterUpper));
  aFootprint.Add(makeLedgeArc(aJoinUpper, aSideUpper, aBendUpper));
  aFootprint.Add(makeLedgeSegment(aSideUpper, aBackUpper));
  aFootprint.Add(makeLedgeSegment(aBackUpper, aBackLower));
  const TopoDS_Shape aBase =
    BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(aFootprint.Wire()).Face(), gp_Vec(0, 0, -10))
      .Shape();

  BRepBuilderAPI_MakeWire aWall;
  aWall.Add(makeLedgeSegment(aBackLower, aSideLower));
  aWall.Add(makeLedgeArc(aSideLower, aFrontLower, aBendLower));
  aWall.Add(makeLedgeSegment(aFrontLower, aFrontUpper));
  aWall.Add(makeLedgeArc(aFrontUpper, aSideUpper, aBendUpper));
  aWall.Add(makeLedgeSegment(aSideUpper, aBackUpper));
  aWall.Add(makeLedgeSegment(aBackUpper, aBackLower));
  const TopoDS_Shape anUpper =
    BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(aWall.Wire()).Face(), gp_Vec(0, 0, 20)).Shape();
  BRepAlgoAPI_Fuse aFuse(aBase, anUpper);
  aFuse.SimplifyResult();
  BRepLib::EncodeRegularity(aFuse.Shape());
  return aFuse.Shape();
}

TopoDS_Edge findLedgeEdge(const TopoDS_Shape& theShape,
                          const gp_Pnt&       theFirst,
                          const gp_Pnt&       theLast)
{
  for (TopExp_Explorer anExp(theShape, TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    const TopoDS_Edge& anEdge = TopoDS::Edge(anExp.Current());
    const gp_Pnt       aFirst = BRep_Tool::Pnt(TopExp::FirstVertex(anEdge));
    const gp_Pnt       aLast  = BRep_Tool::Pnt(TopExp::LastVertex(anEdge));
    if ((aFirst.Distance(theFirst) < 1.e-6 && aLast.Distance(theLast) < 1.e-6)
        || (aFirst.Distance(theLast) < 1.e-6 && aLast.Distance(theFirst) < 1.e-6))
    {
      return anEdge;
    }
  }
  return {};
}
} // namespace

TEST(BRepFilletAPI_MakeChamferTest, TangentInnerAndOuterLedge_ChamfersBothContours)
{
  const TopoDS_Shape aLedge = makeTangentLedge();
  ASSERT_TRUE(BRepCheck_Analyzer(aLedge).IsValid());

  const gp_Pnt aJoin(4.8, -10.4, 10);

  GProp_GProps anInputProperties;
  BRepGProp::VolumeProperties(aLedge, anInputProperties);
  for (const bool isOuterFirst : {false, true})
  {
    SCOPED_TRACE(isOuterFirst);
    const TopoDS_Shape anInput      = BRepBuilderAPI_Copy(aLedge).Shape();
    const TopoDS_Edge  anInputInner = findLedgeEdge(anInput, gp_Pnt(8, -4, 10), aJoin);
    const TopoDS_Edge  anInputOuter = findLedgeEdge(anInput, aJoin, gp_Pnt(9, -9, 10));
    ASSERT_FALSE(anInputInner.IsNull());
    ASSERT_FALSE(anInputOuter.IsNull());
    BRepFilletAPI_MakeChamfer aChamfer(anInput);
    aChamfer.Add(1.0, isOuterFirst ? anInputOuter : anInputInner);
    aChamfer.Add(1.0, isOuterFirst ? anInputInner : anInputOuter);
    ASSERT_EQ(aChamfer.NbContours(), 2);

    aChamfer.Build();
    ASSERT_TRUE(aChamfer.IsDone());
    const TopoDS_Shape& aResult = aChamfer.Shape();
    EXPECT_TRUE(BRepCheck_Analyzer(aResult).IsValid());
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> aSolids;
    TopExp::MapShapes(aResult, TopAbs_SOLID, aSolids);
    ASSERT_EQ(aSolids.Extent(), 1);

    // Midpoints of the 1 mm bevels where both support faces are planar.
    BRepClass3d_SolidClassifier aClassifier(aSolids(1));
    aClassifier.Perform(gp_Pnt(8.5, 0, 10.5), Precision::Confusion());
    EXPECT_EQ(aClassifier.State(), TopAbs_ON);
    aClassifier.Perform(gp_Pnt(24.5, 0, 9.5), Precision::Confusion());
    EXPECT_EQ(aClassifier.State(), TopAbs_ON);

    BOPAlgo_ArgumentAnalyzer anAnalyzer;
    anAnalyzer.SetShape1(BRepBuilderAPI_Copy(aResult).Shape());
    anAnalyzer.SelfInterMode()      = true;
    anAnalyzer.SmallEdgeMode()      = true;
    anAnalyzer.CurveOnSurfaceMode() = true;
    anAnalyzer.Perform();
    EXPECT_FALSE(anAnalyzer.HasFaulty());

    GProp_GProps aResultProperties;
    BRepGProp::VolumeProperties(aResult, aResultProperties);
    EXPECT_LT(aResultProperties.Mass(), anInputProperties.Mass());
  }
}

namespace
{
//=================================================================================================

TopoDS_Shape makeChamferEndModel(const bool theExtensionFirst)
{
  BRepBuilderAPI_MakeWire aTallWire;
  BRepBuilderAPI_MakeWire aShortWire;
  const auto              addLine =
    [](BRepBuilderAPI_MakeWire& theWire, const gp_Pnt& theStart, const gp_Pnt& theEnd) {
      theWire.Add(BRepBuilderAPI_MakeEdge(theStart, theEnd).Edge());
    };
  const auto addArc = [](BRepBuilderAPI_MakeWire& theWire,
                         const gp_Pnt&            theStart,
                         const gp_Pnt&            theCenter,
                         const gp_Pnt&            theEnd) {
    const gp_Vec aStartRadius(theCenter, theStart);
    const gp_Vec anEndRadius(theCenter, theEnd);
    const gp_Vec aMidRadius = (aStartRadius + anEndRadius).Normalized() * aStartRadius.Magnitude();
    const gp_Pnt aMiddle    = theCenter.Translated(aMidRadius);
    theWire.Add(
      BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(theStart, aMiddle, theEnd).Value()).Edge());
  };

  // The short extension meets the tall rounded walls tangentially.
  // The arc center separation is 10, the sum of their radii (6 and 4).
  const gp_Pnt aTallStart(-16, -8, -8);
  const gp_Pnt aTallEnd(-16, 8, -8);
  const gp_Pnt aBottomArcStart(-6, -8, -8);
  const gp_Pnt aBottomArcEnd(0, -2, -8);
  const gp_Pnt aTopArcStart(0, 2, -8);
  const gp_Pnt aTopArcEnd(-6, 8, -8);
  addLine(aTallWire, aTallStart, aBottomArcStart);
  addArc(aTallWire, aBottomArcStart, gp_Pnt(-6, -2, -8), aBottomArcEnd);
  addLine(aTallWire, aBottomArcEnd, aTopArcStart);
  addArc(aTallWire, aTopArcStart, gp_Pnt(-6, 2, -8), aTopArcEnd);
  addLine(aTallWire, aTopArcEnd, aTallEnd);
  addLine(aTallWire, aTallEnd, aTallStart);

  const gp_Pnt aShortStart(-7, -6.8, -8);
  const gp_Pnt aShortEnd(-7, 6.8, -8);
  const gp_Pnt aBottomJoin(-2.4, -6.8, -8);
  const gp_Pnt aTopJoin(-2.4, 6.8, -8);
  const gp_Pnt aBottomSide(0, -6, -8);
  const gp_Pnt aTopSide(0, 6, -8);
  addLine(aShortWire, aShortStart, aBottomJoin);
  addArc(aShortWire, aBottomJoin, gp_Pnt(0, -10, -8), aBottomSide);
  addLine(aShortWire, aBottomSide, gp_Pnt(13, -6, -8));
  addLine(aShortWire, gp_Pnt(13, -6, -8), gp_Pnt(15, -4, -8));
  addLine(aShortWire, gp_Pnt(15, -4, -8), gp_Pnt(15, 4, -8));
  addLine(aShortWire, gp_Pnt(15, 4, -8), gp_Pnt(13, 6, -8));
  addLine(aShortWire, gp_Pnt(13, 6, -8), aTopSide);
  addArc(aShortWire, aTopSide, gp_Pnt(0, 10, -8), aTopJoin);
  addLine(aShortWire, aTopJoin, aShortEnd);
  addLine(aShortWire, aShortEnd, aShortStart);

  const TopoDS_Shape aTall =
    BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(aTallWire.Wire()).Face(), gp_Vec(0, 0, 14))
      .Shape();
  const TopoDS_Shape aShort =
    BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(aShortWire.Wire()).Face(), gp_Vec(0, 0, 8))
      .Shape();
  BRepAlgoAPI_Fuse aFuse(theExtensionFirst ? aShort : aTall, theExtensionFirst ? aTall : aShort);
  if (!aFuse.IsDone())
  {
    return {};
  }
  ShapeUpgrade_UnifySameDomain aUnify(aFuse.Shape());
  aUnify.Build();
  return aUnify.Shape();
}

//=================================================================================================

TopoDS_Edge findChamferEndEdge(const TopoDS_Shape& theShape, const double theSide)
{
  const gp_Pnt aStart(0, theSide * 6, 0);
  const gp_Pnt anEnd(-2.4, theSide * 6.8, 0);
  for (TopExp_Explorer anExp(theShape, TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    const TopoDS_Edge& anEdge = TopoDS::Edge(anExp.Current());
    if (BRep_Tool::Degenerated(anEdge) || BRepAdaptor_Curve(anEdge).GetType() != GeomAbs_Circle)
    {
      continue;
    }
    TopoDS_Vertex aFirst, aLast;
    TopExp::Vertices(anEdge, aFirst, aLast);
    const gp_Pnt aFirstPoint = BRep_Tool::Pnt(aFirst);
    const gp_Pnt aLastPoint  = BRep_Tool::Pnt(aLast);
    const double aTolerance  = Precision::Confusion();
    if ((aFirstPoint.IsEqual(aStart, aTolerance) && aLastPoint.IsEqual(anEnd, aTolerance))
        || (aLastPoint.IsEqual(aStart, aTolerance) && aFirstPoint.IsEqual(anEnd, aTolerance)))
    {
      return anEdge;
    }
  }
  return {};
}

//=================================================================================================

double chamferEndVolume(const TopoDS_Shape& theShape)
{
  GProp_GProps aProperties;
  BRepGProp::VolumeProperties(theShape, aProperties);
  return aProperties.Mass();
}

//=================================================================================================

void checkChamferEndResult(BRepFilletAPI_MakeChamfer& theChamfer, double& theVolume)
{
  theChamfer.Build();
  ASSERT_TRUE(theChamfer.IsDone());
  const TopoDS_Shape& aResult = theChamfer.Shape();
  ASSERT_TRUE(BRepCheck_Analyzer(aResult).IsValid());

  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> aSolids;
  TopExp::MapShapes(aResult, TopAbs_SOLID, aSolids);
  EXPECT_EQ(aSolids.Extent(), 1);

  BOPAlgo_ArgumentAnalyzer aCheck;
  aCheck.SetShape1(BRepBuilderAPI_Copy(aResult).Shape());
  aCheck.SelfInterMode() = true;
  aCheck.Perform();
  EXPECT_FALSE(aCheck.HasFaulty());
  theVolume = chamferEndVolume(aResult);
}
} // namespace

//=================================================================================================

TEST(BRepFilletAPI_MakeChamferTest, RoundedEndUsesMatchingEdge)
{
  const TopoDS_Shape aShape = makeChamferEndModel(true);
  ASSERT_FALSE(aShape.IsNull());
  ASSERT_TRUE(BRepCheck_Analyzer(aShape).IsValid());
  const TopoDS_Edge anUpper = findChamferEndEdge(aShape, 1);
  const TopoDS_Edge aLower  = findChamferEndEdge(aShape, -1);
  ASSERT_FALSE(anUpper.IsNull());
  ASSERT_FALSE(aLower.IsNull());

  BRepFilletAPI_MakeChamfer anUpperChamfer(aShape);
  anUpperChamfer.Add(0.4, anUpper);
  BRepFilletAPI_MakeChamfer aLowerChamfer(aShape);
  aLowerChamfer.Add(0.4, aLower);
  double anUpperVolume = 0.0;
  double aLowerVolume  = 0.0;
  ASSERT_NO_FATAL_FAILURE(checkChamferEndResult(anUpperChamfer, anUpperVolume));
  ASSERT_NO_FATAL_FAILURE(checkChamferEndResult(aLowerChamfer, aLowerVolume));
  EXPECT_LT(anUpperVolume, chamferEndVolume(aShape));
  // The mirrored cuts remove equal volumes, within the surface approximation error.
  EXPECT_NEAR(anUpperVolume, aLowerVolume, 1.0e-4);
}

//=================================================================================================

TEST(BRepFilletAPI_MakeChamferTest, RoundedEndUsesCurrentContour)
{
  const TopoDS_Shape aShape = makeChamferEndModel(false);
  ASSERT_FALSE(aShape.IsNull());
  ASSERT_TRUE(BRepCheck_Analyzer(aShape).IsValid());
  const TopoDS_Edge anUpper = findChamferEndEdge(aShape, 1);
  const TopoDS_Edge aLower  = findChamferEndEdge(aShape, -1);
  ASSERT_FALSE(anUpper.IsNull());
  ASSERT_FALSE(aLower.IsNull());

  double aReferenceVolume = 0.0;
  for (const bool isReversed : {false, true})
  {
    SCOPED_TRACE(isReversed);
    BRepFilletAPI_MakeChamfer aChamfer(aShape);
    aChamfer.Add(0.4, isReversed ? aLower : anUpper);
    aChamfer.Add(0.4, isReversed ? anUpper : aLower);
    ASSERT_EQ(aChamfer.NbContours(), 2);
    double aVolume = 0.0;
    ASSERT_NO_FATAL_FAILURE(checkChamferEndResult(aChamfer, aVolume));
    EXPECT_LT(aVolume, chamferEndVolume(aShape));
    if (isReversed)
    {
      EXPECT_NEAR(aVolume, aReferenceVolume, 1.0e-4);
    }
    else
    {
      aReferenceVolume = aVolume;
    }
  }
}

//==================================================================================================

TEST(BRepFilletAPI_MakeChamferTest, ChamferAsLongAsItsEdgeIsNotReturnedInvalid)
{
  // A distance equal to the box's edge length consumes both faces of the edge: the chamfer must
  // be declined or valid, for every edge, whatever the order the edges are numbered in.
  const TopoDS_Shape aBox = BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape();
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> anEdges;
  TopExp::MapShapes(aBox, TopAbs_EDGE, anEdges);
  ASSERT_EQ(anEdges.Extent(), 12);
  for (int anEdgeIndex = 1; anEdgeIndex <= anEdges.Extent(); ++anEdgeIndex)
  {
    BRepFilletAPI_MakeChamfer aChamfer(aBox);
    aChamfer.Add(10.0, TopoDS::Edge(anEdges(anEdgeIndex)));
    aChamfer.Build();
    if (aChamfer.IsDone())
    {
      EXPECT_TRUE(BRepCheck_Analyzer(aChamfer.Shape()).IsValid()) << anEdgeIndex;
    }
  }
}
