// Copyright (c) 2027 OPEN CASCADE SAS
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

#include <HLRBRep_Algo.hxx>

#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <HLRAlgo_Projector.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <TopoDS_Shape.hxx>

#include <gtest/gtest.h>

#include <cmath>

TEST(HLRBRep_AlgoTest, TorusSegmentEndCircle_InnerHalfIsHidden)
{
  const double aMajor = 30.0;
  const double aMinor = 8.0;
  // End face at angle 0 lies in plane Y = 0 and segment goes to Y > 0, so seen from Y > 0 tube
  // hides inner half of end circle. Each sight line through that half touches torus at circle.
  const TopoDS_Shape aTorus = BRepPrimAPI_MakeTorus(aMajor, aMinor, 1.5 * M_PI).Shape();

  occ::handle<HLRBRep_Algo> anAlgo = new HLRBRep_Algo();
  anAlgo->Add(aTorus);
  anAlgo->Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0))));
  anAlgo->Update();
  anAlgo->Hide();
  HLRBRep_HLRToShape aToShape(anAlgo);

  // In projection X is along torus axis and Y is distance from it.
  const TopoDS_Shape aVisible = aToShape.VCompound();
  ASSERT_FALSE(aVisible.IsNull());
  Bnd_Box aVisibleBox;
  BRepBndLib::AddOptimal(aVisible, aVisibleBox, false, false);
  ASSERT_FALSE(aVisibleBox.IsVoid());
  EXPECT_NEAR(aVisibleBox.CornerMin().Y(), aMajor, 1.0e-3);
  EXPECT_NEAR(aVisibleBox.CornerMax().Y(), aMajor + aMinor, 1.0e-3);
  EXPECT_NEAR(aVisibleBox.CornerMin().X(), -aMinor, 1.0e-3);
  EXPECT_NEAR(aVisibleBox.CornerMax().X(), aMinor, 1.0e-3);

  const TopoDS_Shape aHidden = aToShape.HCompound();
  ASSERT_FALSE(aHidden.IsNull());
  Bnd_Box aHiddenBox;
  BRepBndLib::AddOptimal(aHidden, aHiddenBox, false, false);
  ASSERT_FALSE(aHiddenBox.IsVoid());
  EXPECT_NEAR(aHiddenBox.CornerMax().Y(), aMajor, 1.0e-3);
}
