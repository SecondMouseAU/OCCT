// shift1824: the geometry of BRepFilletAPI_MakeFilletTest.CollapsedFreeBoundarySectionSharesEndpoint,
// run over every shift of #1824's widened test and print one line per shift: done, valid, area.
// usage: shift1824 [lo hi step]   (defaults: -0.0015 0.0015 5e-5, plus the three collapsed extras and IR's original three)
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRep_Tool.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Face.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepCheck_Result.hxx>
#include <BRepCheck_Wire.hxx>
#include <TopExp_Explorer.hxx>
#include <iostream>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <ShapeAnalysis_ShapeTolerance.hxx>
#include <NCollection_IndexedMap.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <GProp_GProps.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_List.hxx>
#include <NCollection_Map.hxx>
#include <TopExp.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Circ.hxx>
#include <gp_Vec.hxx>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#if defined(_M_X64) || defined(__x86_64__)
  #include <xmmintrin.h>
#endif
#ifdef _WIN32
  #include <float.h>
#endif


static const char* curveName(GeomAbs_CurveType t)
{
  static const char* n[] = {"Line", "Circle", "Ellipse", "Hyperbola", "Parabola", "Bezier", "BSpline", "Offset", "Other"};
  return n[(int)t];
}
static const char* surfName(GeomAbs_SurfaceType t)
{
  static const char* n[] = {"Plane", "Cylinder", "Cone", "Sphere", "Torus", "Bezier", "BSpline", "Revol", "Extrusion", "Offset", "Other"};
  return n[(int)t];
}
// the edges of a wire with their ends in space and on the face, and the tolerances: what BRepCheck judged self-intersecting
static void dumpWire(const TopoDS_Face& theFace, const TopoDS_Shape& theWire)
{
  BRepAdaptor_Surface aS(theFace);
  std::printf("    face %s\n", surfName(aS.GetType()));
  for (TopExp_Explorer ex(theWire, TopAbs_EDGE); ex.More(); ex.Next())
  {
    const TopoDS_Edge& e = TopoDS::Edge(ex.Current());
    BRepAdaptor_Curve  c(e);
    double             u0 = 0, u1 = 0;
    occ::handle<Geom2d_Curve> pc = BRep_Tool::CurveOnSurface(e, theFace, u0, u1);
    gp_Pnt a = c.Value(c.FirstParameter()), b = c.Value(c.LastParameter());
    std::printf("    edge %s or=%d t=%.3g [%.9g %.9g] (%.9g %.9g %.9g) -> (%.9g %.9g %.9g)", curveName(c.GetType()), (int)e.Orientation(),
                BRep_Tool::Tolerance(e), c.FirstParameter(), c.LastParameter(), a.X(), a.Y(), a.Z(), b.X(), b.Y(), b.Z());
    if (!pc.IsNull())
    {
      gp_Pnt2d p0 = pc->Value(u0), p1 = pc->Value(u1);
      std::printf(" uv (%.9g %.9g) -> (%.9g %.9g)", p0.X(), p0.Y(), p1.X(), p1.Y());
    }
    if (!pc.IsNull() && getenv("G_PCURVE"))
    {
      occ::handle<Geom2d_Curve> bas = pc;
      while (occ::handle<Geom2d_TrimmedCurve> tr = occ::down_cast<Geom2d_TrimmedCurve>(bas)) bas = tr->BasisCurve();
      std::printf("\n      pcurve %s range [%.9g %.9g]", bas->DynamicType()->Name(), u0, u1);
      if (occ::handle<Geom2d_BSplineCurve> bs = occ::down_cast<Geom2d_BSplineCurve>(bas))
      {
        std::printf(" deg %d poles %d knots %d rational %d\n", bs->Degree(), bs->NbPoles(), bs->NbKnots(), (int)bs->IsRational());
        for (int i = 1; i <= bs->NbKnots(); ++i) std::printf("        knot %.17g mult %d\n", bs->Knot(i), bs->Multiplicity(i));
        for (int i = 1; i <= bs->NbPoles(); ++i) std::printf("        pole %d (%.9g %.9g)\n", i, bs->Pole(i).X(), bs->Pole(i).Y());
      }
      else
        std::printf("\n");
    }
    std::printf(" vt %.3g %.3g\n", BRep_Tool::Tolerance(TopExp::FirstVertex(e)), BRep_Tool::Tolerance(TopExp::LastVertex(e)));
  }
}

static void diag(const TopoDS_Shape& theShape)
{
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher> aWireFaces;
  TopExp::MapShapesAndAncestors(theShape, TopAbs_WIRE, TopAbs_FACE, aWireFaces);
  BRepCheck_Analyzer anAna(theShape);
  const TopAbs_ShapeEnum aTypes[] = {TopAbs_VERTEX, TopAbs_EDGE, TopAbs_WIRE, TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID};
  const char* aNames[] = {"VERTEX", "EDGE", "WIRE", "FACE", "SHELL", "SOLID"};
  for (int t = 0; t < 6; ++t)
  {
    int anIdx = 0;
    NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> aSeen;
    for (TopExp_Explorer ex(theShape, aTypes[t]); ex.More(); ex.Next())
    {
      if (!aSeen.Add(ex.Current())) continue;
      ++anIdx;
      const occ::handle<BRepCheck_Result>& aRes = anAna.Result(ex.Current());
      if (aRes.IsNull()) continue;
      for (const BRepCheck_Status& st : aRes->Status())
      {
        if (st == BRepCheck_NoError) continue;
        std::printf("  %s #%d: ", aNames[t], anIdx);
        BRepCheck::Print(st, std::cout);
        std::cout.flush();
        std::printf("\n");
        if (t == 2 && getenv("G_DUMP") && aWireFaces.Contains(ex.Current()))
          dumpWire(TopoDS::Face(aWireFaces.FindFromKey(ex.Current()).First()), ex.Current());
        if (t == 2 && st == BRepCheck_SelfIntersectingWire && getenv("G_DUMP") && aWireFaces.Contains(ex.Current()))
        {
          // which two edges BRepCheck_Wire::SelfIntersect names, and where their pcurves cross
          const TopoDS_Face aFace = TopoDS::Face(aWireFaces.FindFromKey(ex.Current()).First());
          BRepCheck_Wire    aCheck(TopoDS::Wire(ex.Current()));
          TopoDS_Edge       e1, e2;
          aCheck.SelfIntersect(aFace, e1, e2, false);
          int k = 0, i1 = 0, i2 = 0;
          for (TopExp_Explorer ee(ex.Current(), TopAbs_EDGE); ee.More(); ee.Next())
          {
            ++k;
            if (ee.Current().IsSame(e1)) i1 = k;
            if (ee.Current().IsSame(e2)) i2 = k;
          }
          std::printf("    SelfIntersect names edge %d and edge %d of this wire\n", i1, i2);
        }
      }
    }
  }
}

// Experiments on process state: fill the stack and the heap with a pattern before a shift, pad the heap, dump the FPU control state.
#ifdef _MSC_VER
  #define NOINLINE __declspec(noinline)
#else
  #define NOINLINE __attribute__((noinline))
#endif
static NOINLINE void smashStack(int theFill)
{
  volatile unsigned char aBuf[1 << 17];
  for (size_t i = 0; i < sizeof aBuf; ++i) aBuf[i] = (unsigned char)theFill;
}
static void smashHeap(int theFill)
{
  std::vector<void*> aBlocks;
  const size_t aSizes[] = {16, 24, 32, 48, 64, 96, 128, 192, 256, 384, 512, 1024, 2048, 4096, 16384};
  for (size_t aSize : aSizes)
    for (int k = 0; k < 1500; ++k)
    {
      void* aPtr = std::malloc(aSize);
      if (aPtr) { std::memset(aPtr, theFill, aSize); aBlocks.push_back(aPtr); }
    }
  for (void* aPtr : aBlocks) std::free(aPtr);
}
static void dumpFpu()
{
  if (!getenv("G_FPU")) return;
#if defined(_M_X64) || defined(__x86_64__)
  std::printf("fpu mxcsr=%08x\n", (unsigned)(_mm_getcsr() & ~0x3fu));
#endif
#ifdef _WIN32
  unsigned int aCW = 0; _controlfp_s(&aCW, 0, 0); std::printf("fpu cw=%08x\n", aCW);
#endif
}

static void dumpAllWires(const TopoDS_Shape& theShape)
{
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher> aWireFaces;
  TopExp::MapShapesAndAncestors(theShape, TopAbs_WIRE, TopAbs_FACE, aWireFaces);
  for (int i = 1; i <= aWireFaces.Extent(); ++i)
  {
    std::printf("  WIRE #%d\n", i);
    dumpWire(TopoDS::Face(aWireFaces(i).First()), aWireFaces.FindKey(i));
  }
}

// the faces and edges as BRepCheck_Shell sees them: every edge with its orientation in each face it bounds (composed with the face's own),
// flagging the edges whose two faces give it the same orientation
static void shellDiag(const TopoDS_Shape& theShape)
{
  std::vector<TopoDS_Face> aFaces;
  {
    NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> aSeen;
    for (TopExp_Explorer ex(theShape, TopAbs_FACE); ex.More(); ex.Next())
      if (aSeen.Add(ex.Current())) aFaces.push_back(TopoDS::Face(ex.Current()));
  }
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> anEdges;
  std::vector<std::vector<std::pair<int, int>>> anUse; // per edge: (face index, orientation)
  for (size_t f = 0; f < aFaces.size(); ++f)
  {
    BRepAdaptor_Surface aS(aFaces[f]);
    GProp_GProps        aP;
    BRepGProp::SurfaceProperties(aFaces[f], aP);
    std::printf("  SHELLDIAG face %zu %s or=%d area=%.6g tol=%.3g\n", f + 1, surfName(aS.GetType()), (int)aFaces[f].Orientation(), aP.Mass(),
                BRep_Tool::Tolerance(aFaces[f]));
    for (TopExp_Explorer ee(aFaces[f], TopAbs_EDGE); ee.More(); ee.Next())
    {
      const int anIdx = anEdges.Add(TopoDS::Edge(ee.Current()).Oriented(TopAbs_FORWARD));
      if ((size_t)anIdx > anUse.size()) anUse.resize(anIdx);
      anUse[anIdx - 1].push_back({(int)f + 1, (int)ee.Current().Orientation()});
    }
  }
  for (int i = 1; i <= anEdges.Extent(); ++i)
  {
    const TopoDS_Edge& e = TopoDS::Edge(anEdges(i));
    GProp_GProps       aL;
    BRepGProp::LinearProperties(e, aL);
    TopoDS_Vertex v0 = TopExp::FirstVertex(e), v1 = TopExp::LastVertex(e);
    gp_Pnt        p0 = BRep_Tool::Pnt(v0), p1 = BRep_Tool::Pnt(v1);
    bool          aBad = anUse[i - 1].size() == 2 && anUse[i - 1][0].second == anUse[i - 1][1].second;
    std::printf("  SHELLDIAG edge %d %s len=%.6g tol=%.3g vt=%.3g/%.3g vdist=%.3g degen=%d uses:", i,
                BRep_Tool::Degenerated(e) ? "DEGEN" : curveName(BRepAdaptor_Curve(e).GetType()), aL.Mass(), BRep_Tool::Tolerance(e),
                BRep_Tool::Tolerance(v0), BRep_Tool::Tolerance(v1), p0.Distance(p1), (int)BRep_Tool::Degenerated(e));
    for (auto& u : anUse[i - 1]) std::printf(" f%d:%s", u.first, u.second == 0 ? "FWD" : (u.second == 1 ? "REV" : "OTH"));
    std::printf("%s\n", aBad ? "   <-- SAME ORIENTATION IN BOTH FACES" : "");
  }
}

static bool gVerbose = false;
static double genv(const char* n, double d) { const char* v = getenv(n); return v ? atof(v) : d; }
static void run(double aShift)
{
  const TopoDS_Edge anArc =
    BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), genv("G_R", 500)), 0, M_PI);
  const TopoDS_Edge aChord =
    BRepBuilderAPI_MakeEdge(TopExp::LastVertex(anArc), TopExp::FirstVertex(anArc));
  const TopoDS_Wire     aWire = BRepBuilderAPI_MakeWire(anArc, aChord);
  const TopoDS_Face     aBase = BRepBuilderAPI_MakeFace(aWire);
  BRepPrimAPI_MakePrism anUpper(aBase, gp_Vec(aShift, genv("G_VY", 100), genv("G_VZ", 200)));
  BRepPrimAPI_MakePrism aLower(aBase, gp_Vec(0, 0, -300));
  BRepBuilderAPI_Sewing aSewing;
  aSewing.Add(anUpper.Generated(anArc).First());
  aSewing.Add(aLower.Generated(anArc).First());
  aSewing.Perform();
  const TopoDS_Shape aShell = aSewing.SewedShape();
  const bool         aShellValid = BRepCheck_Analyzer(aShell).IsValid();
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>
    anEdgeFaces;
  TopExp::MapShapesAndAncestors(aShell, TopAbs_EDGE, TopAbs_FACE, anEdgeFaces);
  TopoDS_Edge aSharedEdge;
  for (int i = 1; i <= anEdgeFaces.Extent(); ++i)
  {
    if (anEdgeFaces(i).Size() == 2)
    {
      aSharedEdge = TopoDS::Edge(anEdgeFaces.FindKey(i));
      break;
    }
  }
  BRepFilletAPI_MakeFillet aFillet(aShell);
  aFillet.SetParams(0.01, 1.e-4, 1.e-5, 1.e-4, 1.e-5, 1.e-3);
  aFillet.Add(genv("G_FR", 75), aSharedEdge);
  bool aThrew = false;
  try
  {
    aFillet.Build();
  }
  catch (...)
  {
    aThrew = true;
  }
  const bool aDone  = !aThrew && aFillet.IsDone();
  bool       aValid = false;
  double     anArea = 0, aMaxTol = 0, aMaxVTol = 0; int aNbV = 0;
  if (aDone)
  {
    aValid = BRepCheck_Analyzer(aFillet.Shape()).IsValid();
    GProp_GProps aProps;
    BRepGProp::SurfaceProperties(aFillet.Shape(), aProps);
    anArea = aProps.Mass();
    ShapeAnalysis_ShapeTolerance aST; aMaxTol = aST.Tolerance(aFillet.Shape(), 1, TopAbs_SHAPE); aMaxVTol = aST.Tolerance(aFillet.Shape(), 1, TopAbs_VERTEX);
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> aVs; TopExp::MapShapes(aFillet.Shape(), TopAbs_VERTEX, aVs); aNbV = aVs.Extent();
  }
  if (aDone && !aValid && gVerbose) { std::printf("shift=%+.5f invalid, details:\n", aShift); diag(aFillet.Shape()); }
  std::printf("shift=%+.7f shellvalid=%d done=%d valid=%d area=%.3f maxtol=%.3g vtol=%.3g nv=%d%s\n", aShift, (int)aShellValid,
              (int)aDone, (int)aValid, anArea, aMaxTol, aMaxVTol, aNbV, aThrew ? " THREW" : "");
  if (aDone && getenv("G_DUMPALL")) dumpAllWires(aFillet.Shape());
  if (aDone && getenv("G_SHELLDIAG")) shellDiag(aFillet.Shape());
  if (aDone && getenv("G_BREP"))
  {
    char aPath[1024];
    std::snprintf(aPath, sizeof aPath, "%s/fillet_%.17g.brep", getenv("G_BREP"), aShift);
    BRepTools::Write(aFillet.Shape(), aPath);
  }
  std::fflush(stdout);
}

int main(int argc, char** argv)
{
  if (getenv("VERBOSE")) gVerbose = true;
  std::vector<double> aShifts;
  if (argc == 3 && std::string(argv[1]) == "idx")
  {
    // the test's own arithmetic: aStep * 5.e-5, for one aStep, in a fresh process
    aShifts.push_back(atoi(argv[2]) * 5.e-5);
  }
  else if (argc >= 3 && std::string(argv[1]) == "vals")
  {
    for (int i = 2; i < argc; ++i)
      aShifts.push_back(atof(argv[i]));
  }
  else if (argc == 4 && std::string(argv[1]) == "range")
  {
    // aStep from lo to hi, same arithmetic as the test, no earlier shifts run
    for (int i = atoi(argv[2]); i <= atoi(argv[3]); ++i)
      aShifts.push_back(i * 5.e-5);
  }
  else
  {
    for (int i = -30; i <= 30; ++i)
      aShifts.push_back(i * 5.e-5);
    for (double s : {-0.00246, -0.00227, -0.00336})
      aShifts.push_back(s);
  }
  if (getenv("G_PAD")) { void* aPad = std::malloc((size_t)atol(getenv("G_PAD"))); if (aPad) std::memset(aPad, 0xAB, (size_t)atol(getenv("G_PAD"))); }
  for (double s : aShifts)
  {
    if (getenv("G_SMASH_HEAP")) smashHeap(atoi(getenv("G_SMASH_HEAP")));
    if (getenv("G_SMASH_STACK")) smashStack(atoi(getenv("G_SMASH_STACK")));
    run(s);
    dumpFpu();
  }
  return 0;
}
