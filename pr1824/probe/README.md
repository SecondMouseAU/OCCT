# Probe for the collapsed-section sweep of PR 1824

`shift1824geo.cxx` builds the geometry of `BRepFilletAPI_MakeFilletTest.CollapsedFreeBoundarySectionSharesEndpoint`
for one shift at a time and prints one line per shift: `done`, `valid` (BRepCheck_Analyzer), the area and the largest
vertex tolerance. The environment variables `G_R`, `G_VY`, `G_VZ` and `G_FR` set the radius of the arc, the VY and VZ
of the upper prism and the fillet radius (the test uses 500, 100, 200 and 75).

```
c++ -std=c++17 -O1 -I<occt>/include/opencascade shift1824geo.cxx -L<occt>/lib $(ls <occt>/lib/libTK*.so | sed -E 's#.*/lib(TK[A-Za-z0-9]+)\.so$#-l\1#' | sort -u) -o probe
G_R=500 G_VY=40 G_VZ=200 G_FR=75 ./probe vals 0.005115 -0.004305
python3 geo.py ./probe geo.json
```

`geo.py` runs nine geometries times 400 shifts (-0.006 to +0.006, offset by half a step), 50 shifts per process, and
prints how many shifts of each geometry are valid, invalid, refused, threw or crashed.
