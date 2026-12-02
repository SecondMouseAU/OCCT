# addprint.py: log every collapse decision of isCollapsedSection to stderr (scratch diagnostic, never for upstream)
p = "src/ModelingAlgorithms/TKFillet/ChFi3d/ChFi3d_Builder_2.cxx"
s = open(p).read()
s = s.replace("#include <BRepAdaptor_Curve.hxx>", "#include <cstdio>\n#include <BRepAdaptor_Curve.hxx>", 1)
a = "  const double aTolerance = std::max(theTolerance, theFirst.Tolerance() + theSecond.Tolerance());\n"
if a not in s:   # the head has it after the first test
    a = "  const double aTolerance = std::max(theTolerance, theFirst.Tolerance() + theSecond.Tolerance());\n"
head = "static bool isCollapsedSection(const ChFiDS_CommonPoint& theFirst,\n                               const ChFiDS_CommonPoint& theSecond,\n                               const double              theTolerance)\n{\n"
assert head in s
s = s.replace(head, "static bool isCollapsedSectionImpl(const ChFiDS_CommonPoint& theFirst,\n                                   const ChFiDS_CommonPoint& theSecond,\n                                   const double              theTolerance);\n"
  "static bool isCollapsedSection(const ChFiDS_CommonPoint& theFirst,\n                               const ChFiDS_CommonPoint& theSecond,\n                               const double              theTolerance)\n{\n"
  "  const bool aRes = isCollapsedSectionImpl(theFirst, theSecond, theTolerance);\n"
  "  const bool aSame = theFirst.IsOnArc() && theSecond.IsOnArc() && theFirst.Arc().IsSame(theSecond.Arc());\n"
  "  double aSine = -1., anAlong = -1., anAcross = -1.;\n"
  "  if (aSame && theFirst.HasVector() && theSecond.HasVector())\n  {\n"
  "    gp_Pnt aP; gp_Vec aT;\n    BRepAdaptor_Curve(theFirst.Arc()).D1(theFirst.ParameterOnArc(), aP, aT);\n"
  "    if (aT.Magnitude() > 1e-12 && theFirst.Vector().Magnitude() > 1e-12 && theSecond.Vector().Magnitude() > 1e-12)\n    {\n"
  "      aT.Normalize();\n      aSine = std::max(theFirst.Vector().Normalized().Crossed(aT).Magnitude(), theSecond.Vector().Normalized().Crossed(aT).Magnitude());\n"
  "      const gp_Vec aG(theFirst.Point(), theSecond.Point());\n      anAlong = std::abs(aG.Dot(aT));\n      anAcross = (aG - aT * aG.Dot(aT)).Magnitude();\n    }\n  }\n"
  "  std::fprintf(stderr, \"DEC res=%d dist=%.9g tol3d=%.3g t1=%.9g t2=%.9g onArc=%d%d same=%d sine=%.6g along=%.6g across=%.6g par1=%.9g par2=%.9g\\n\", (int)aRes,\n"
  "               theFirst.Point().Distance(theSecond.Point()), theTolerance, theFirst.Tolerance(), theSecond.Tolerance(), (int)theFirst.IsOnArc(), (int)theSecond.IsOnArc(), (int)aSame,\n"
  "               aSine, anAlong, anAcross, theFirst.IsOnArc() ? theFirst.ParameterOnArc() : -1., theSecond.IsOnArc() ? theSecond.ParameterOnArc() : -1.);\n"
  "  return aRes;\n}\n\n"
  "static bool isCollapsedSectionImpl(const ChFiDS_CommonPoint& theFirst,\n                                   const ChFiDS_CommonPoint& theSecond,\n                                   const double              theTolerance)\n{\n", 1)
open(p, "w").write(s)
