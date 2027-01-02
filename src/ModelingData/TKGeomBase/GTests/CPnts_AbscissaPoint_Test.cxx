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

#include <CPnts_AbscissaPoint.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_Parabola.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <NCollection_Array1.hxx>
#include <Precision.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax22d.hxx>
#include <gp_Dir.hxx>
#include <gp_Dir2d.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>

#include <gtest/gtest.h>

#include <cmath>

namespace
{

// Reference lengths are 40-digit quadratures of |C'(u)|, rounded to double.
// Ellipses and parabola also agree with their closed forms.
constexpr double THE_ELLIPSE_8_3_LENGTH   = 36.36686278316854900;
constexpr double THE_ELLIPSE_10_1_LENGTH  = 40.63974180100895743;
constexpr double THE_ELLIPSE_1_005_LENGTH = 4.019425619145961457;
constexpr double THE_PARABOLA_LENGTH      = 1690.708711624224683;
constexpr double THE_HYPERBOLA_LENGTH     = 285.4797686894673345;
constexpr double THE_BEZIER_LENGTH        = 48.21536989069039827;

// Length is integrated until two refinements agree within Precision::Confusion().
constexpr double THE_LENGTH_TOLERANCE = Precision::Confusion();

gp_Ax2 axes()
{
  return gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
}

// Checks both no-tolerance Length overloads on a given range.
void expectLength(const GeomAdaptor_Curve& theCurve,
                  const double             theFirst,
                  const double             theLast,
                  const double             theExpected)
{
  EXPECT_NEAR(CPnts_AbscissaPoint::Length(theCurve, theFirst, theLast),
              theExpected,
              THE_LENGTH_TOLERANCE);
  EXPECT_NEAR(GCPnts_AbscissaPoint::Length(theCurve, theFirst, theLast),
              theExpected,
              THE_LENGTH_TOLERANCE);
}

GeomAdaptor_Curve makeBezier()
{
  NCollection_Array1<gp_Pnt> aPoles(1, 4);
  aPoles(1) = gp_Pnt(0.0, 0.0, 0.0);
  aPoles(2) = gp_Pnt(0.2, 40.0, 0.0);
  aPoles(3) = gp_Pnt(9.8, -40.0, 0.0);
  aPoles(4) = gp_Pnt(10.0, 0.0, 0.0);
  return GeomAdaptor_Curve(new Geom_BezierCurve(aPoles));
}

} // namespace

TEST(CPnts_AbscissaPointTest, Length_Ellipse8x3)
{
  const GeomAdaptor_Curve aCurve(new Geom_Ellipse(axes(), 8.0, 3.0));
  expectLength(aCurve, 0.0, 2.0 * M_PI, THE_ELLIPSE_8_3_LENGTH);
  EXPECT_NEAR(CPnts_AbscissaPoint::Length(aCurve), THE_ELLIPSE_8_3_LENGTH, THE_LENGTH_TOLERANCE);
}

TEST(CPnts_AbscissaPointTest, Length_Ellipse10x1)
{
  const GeomAdaptor_Curve aCurve(new Geom_Ellipse(axes(), 10.0, 1.0));
  expectLength(aCurve, 0.0, 2.0 * M_PI, THE_ELLIPSE_10_1_LENGTH);
}

TEST(CPnts_AbscissaPointTest, Length_Ellipse1x005)
{
  const GeomAdaptor_Curve aCurve(new Geom_Ellipse(axes(), 1.0, 0.05));
  expectLength(aCurve, 0.0, 2.0 * M_PI, THE_ELLIPSE_1_005_LENGTH);
}

TEST(CPnts_AbscissaPointTest, Length_Parabola)
{
  const GeomAdaptor_Curve aCurve(new Geom_Parabola(axes(), 3.0), -100.0, 100.0);
  expectLength(aCurve, -100.0, 100.0, THE_PARABOLA_LENGTH);
}

TEST(CPnts_AbscissaPointTest, Length_Hyperbola)
{
  const GeomAdaptor_Curve aCurve(new Geom_Hyperbola(axes(), 5.0, 2.0), -4.0, 4.0);
  expectLength(aCurve, -4.0, 4.0, THE_HYPERBOLA_LENGTH);
}

TEST(CPnts_AbscissaPointTest, Length_BezierDegree3)
{
  const GeomAdaptor_Curve aCurve = makeBezier();
  expectLength(aCurve, 0.0, 1.0, THE_BEZIER_LENGTH);
}

TEST(CPnts_AbscissaPointTest, Length_ReversedRange)
{
  const GeomAdaptor_Curve aCurve(new Geom_Ellipse(axes(), 8.0, 3.0));
  EXPECT_NEAR(CPnts_AbscissaPoint::Length(aCurve, 2.0 * M_PI, 0.0),
              THE_ELLIPSE_8_3_LENGTH,
              THE_LENGTH_TOLERANCE);
}

TEST(CPnts_AbscissaPointTest, Length_Ellipse2d)
{
  const Geom2dAdaptor_Curve aCurve(
    new Geom2d_Ellipse(gp_Ax22d(gp_Pnt2d(0.0, 0.0), gp_Dir2d(1.0, 0.0)), 8.0, 3.0));
  EXPECT_NEAR(CPnts_AbscissaPoint::Length(aCurve, 0.0, 2.0 * M_PI),
              THE_ELLIPSE_8_3_LENGTH,
              THE_LENGTH_TOLERANCE);
  EXPECT_NEAR(GCPnts_AbscissaPoint::Length(aCurve), THE_ELLIPSE_8_3_LENGTH, THE_LENGTH_TOLERANCE);
}

TEST(CPnts_AbscissaPointTest, Parameter_EllipseQuarterLength)
{
  // By symmetry a quarter of the length ends at a quarter of the period.
  const GeomAdaptor_Curve    aCurve(new Geom_Ellipse(axes(), 8.0, 3.0));
  const GCPnts_AbscissaPoint aQuarter(aCurve, THE_ELLIPSE_8_3_LENGTH / 4.0, 0.0);
  ASSERT_TRUE(aQuarter.IsDone());
  EXPECT_NEAR(aQuarter.Parameter(), M_PI / 2.0, 1.0e-7);

  const GCPnts_AbscissaPoint aHalf(aCurve, THE_ELLIPSE_8_3_LENGTH / 2.0, 0.0);
  ASSERT_TRUE(aHalf.IsDone());
  EXPECT_NEAR(aHalf.Parameter(), M_PI, 1.0e-7);
}

TEST(CPnts_AbscissaPointTest, Parameter_FullLengthEndsAtLastParameter)
{
  // Length and the abscissa search must use the same integral.
  const GeomAdaptor_Curve    aCurve(new Geom_Ellipse(axes(), 10.0, 1.0));
  const double               aLength = GCPnts_AbscissaPoint::Length(aCurve);
  const GCPnts_AbscissaPoint aPoint(aCurve, aLength, 0.0);
  ASSERT_TRUE(aPoint.IsDone());
  EXPECT_NEAR(aPoint.Parameter(), 2.0 * M_PI, 1.0e-7);
}
