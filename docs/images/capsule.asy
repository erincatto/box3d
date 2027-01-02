settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;
size(320px, 280px);

pen ink = Black;
pen blueInk = RoyalBlue;
pen outlinePen = ink + 1.0px;
pen axisPen = ink + 0.85px;
pen seamFrontPen = blueInk + 0.7px + opacity(0.65);
pen seamBackPen = blueInk + 0.55px + opacity(0.38) + linetype(new real[] {4, 3});
pen spinePen = DimGray + 0.75px + linetype(new real[] {3.5, 2.5});
pen radiusPen = FireBrick + 1.5px;
pen guidePen = DimGray + 0.6px + linetype(new real[] {4, 3});
pen bodyFill = LightSteelBlue;
pen highlightLow = LightBlue + opacity(0.55);
pen highlightMid = AliceBlue + opacity(0.60);
pen highlightTop = White + opacity(0.50);
pen text = fontsize(10pt);

real arrowSize = 5.5px;

currentprojection = orthographic((3.4, 2.2, 4.4), up = Y);
triple viewDir = unit(currentprojection.camera - currentprojection.target);
triple rightDir = unit(cross(currentprojection.up, viewDir));
triple upDir = cross(viewDir, rightDir);

// Coordinate axes
real axLen = 2.45;
draw((0, 0, 0) -- (axLen, 0, 0), axisPen, Arrow3(arrowSize));
draw((0, 0, 0) -- (0, axLen, 0), axisPen, Arrow3(arrowSize));
draw((0, 0, 0) -- (0, 0, axLen), axisPen, Arrow3(arrowSize));
label("$x$", (axLen, 0, 0), E, ink + text);
label("$y$", (0, axLen, 0), N, ink + text);
label("$z$", (0, 0, axLen), SW, ink + text);

// Tilted 3D capsule in the first octant
triple c1 = (1.02, 1.06, 0.90);
triple c2 = (1.76, 2.02, 0.42);
real r = 0.46;

triple axis = unit(c2 - c1);
triple uAxis = unit(cross(axis, abs(axis.y) < 0.9 ? Y : X));
triple vAxis = cross(axis, uAxis);

// Drop lines from c1 to xz plane to anchor 3D position
draw((c1.x, 0, 0) -- (c1.x, 0, c1.z) -- (0, 0, c1.z), guidePen);
draw((c1.x, 0, c1.z) -- c1, guidePen);
dot((c1.x, 0, c1.z), DimGray + 2px);

// Exact orthographic silhouette of a 3D capsule in the view plane
triple axisProj = unit(axis - dot(axis, viewDir) * viewDir);
triple sideDir = unit(cross(viewDir, axisProj));

path3 CapsuleSilhouette(triple p1, triple p2, real rad, int arcN = 36)
{
  path3 p;
  // Cap around p2: from +sideDir through +axisProj to -sideDir
  for (int i = 0; i <= arcN; ++i)
  {
    real a = pi * i / arcN;
    triple q = p2 + rad * (cos(a) * sideDir + sin(a) * axisProj);
    p = (i == 0) ? q : p -- q;
  }
  // Cap around p1: from -sideDir through -axisProj to +sideDir
  for (int i = 0; i <= arcN; ++i)
  {
    real a = pi + pi * i / arcN;
    triple q = p1 + rad * (cos(a) * sideDir + sin(a) * axisProj);
    p = p -- q;
  }
  return p -- cycle;
}

// Smooth vector-shaded capsule body + soft specular highlight bands
path3 sil = CapsuleSilhouette(c1, c2, r);
draw(surface(sil, planar = true), bodyFill, nolight);

triple hiShift = -0.22 * r * sideDir + 0.10 * r * axisProj;
draw(surface(CapsuleSilhouette(c1 + 0.45 * hiShift, c2 + 0.45 * hiShift, 0.78 * r), planar = true),
     highlightLow, nolight);
draw(surface(CapsuleSilhouette(c1 + 0.85 * hiShift, c2 + 0.85 * hiShift, 0.50 * r), planar = true),
     highlightMid, nolight);
draw(surface(CapsuleSilhouette(c1 + 1.15 * hiShift, c2 + 1.15 * hiShift, 0.24 * r), planar = true),
     highlightTop, nolight);

// Draw a 3D circle in plane (u, v) split into front (solid) and back (dashed) arcs
void DrawRing3D(triple center, triple u, triple v, real rad)
{
  int n = 96;
  bool prevFront = false;
  path3 seg;
  bool hasSeg = false;

  for (int i = 0; i <= n; ++i)
  {
    real a = 2 * pi * i / n;
    triple d = cos(a) * u + sin(a) * v;
    triple q = center + rad * d;
    bool front = dot(d, viewDir) >= 0;

    if (i == 0)
    {
      seg = q;
      hasSeg = true;
      prevFront = front;
    }
    else if (front == prevFront)
    {
      seg = seg -- q;
    }
    else
    {
      seg = seg -- q;
      draw(seg, prevFront ? seamFrontPen : seamBackPen);
      seg = q;
      prevFront = front;
    }
  }
  if (hasSeg)
    draw(seg, prevFront ? seamFrontPen : seamBackPen);
}

// Hemisphere-cylinder seam rings at c1 and c2
DrawRing3D(c1, uAxis, vAxis, r);
DrawRing3D(c2, uAxis, vAxis, r);

// Outer capsule outline
draw(sil, outlinePen);

// Internal segment connecting center1 and center2
draw(c1 -- c2, spinePen);

// Radius arrow from c2 out to the upper-right hemisphere silhouette
triple rDir = unit(0.86 * rightDir + 0.51 * upDir);
draw(c2 -- (c2 + r * rDir), radiusPen, Arrow3(arrowSize));

dot(c1, ink + 3.2px);
dot(c2, ink + 3.2px);

// Place center labels cleanly outside the capsule silhouette
triple upperLeft = dot(sideDir, upDir) >= 0 ? sideDir : -sideDir;
label("center1", c1 - 1.08 * r * upperLeft, SE, ink + text);
label("center2", c2 + 1.15 * r * upperLeft, NW, ink + text);
label("radius", c2 + 0.96 * r * rDir + (0.06, 0.04, 0), NE, FireBrick + text);
