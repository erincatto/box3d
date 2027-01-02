settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;
size(300px, 260px);

pen ink = Black;
pen blueInk = RoyalBlue;
pen outlinePen = ink + 1.0px;
pen axisPen = ink + 0.85px;
pen curveFrontPen = blueInk + 0.65px + opacity(0.55);
pen curveBackPen = blueInk + 0.55px + opacity(0.35) + linetype(new real[] {4, 3});
pen radiusPen = FireBrick + 1.5px;
pen guidePen = DimGray + 0.65px + linetype(new real[] {4, 3});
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
real axLen = 2.25;
draw((0, 0, 0) -- (axLen, 0, 0), axisPen, Arrow3(arrowSize));
draw((0, 0, 0) -- (0, axLen, 0), axisPen, Arrow3(arrowSize));
draw((0, 0, 0) -- (0, 0, axLen), axisPen, Arrow3(arrowSize));
label("$x$", (axLen, 0, 0), E, ink + text);
label("$y$", (0, axLen, 0), N, ink + text);
label("$z$", (0, 0, axLen), SW, ink + text);

triple c = (1.12, 1.32, 0.80);
real r = 0.70;

// Subtle drop lines to the xz plane to anchor the 3D position
draw((c.x, 0, 0) -- (c.x, 0, c.z) -- (0, 0, c.z), guidePen);
draw((c.x, 0, c.z) -- c, guidePen);
dot((c.x, 0, c.z), DimGray + 2px);

// Helper: planar circle in 3D orthogonal to viewDir
path3 ViewCircle(triple center, real rad, int n = 72)
{
  path3 p;
  for (int i = 0; i < n; ++i)
  {
    real a = 2 * pi * i / n;
    triple q = center + rad * (cos(a) * rightDir + sin(a) * upDir);
    p = (i == 0) ? q : p -- q;
  }
  return p -- cycle;
}

// Smooth vector-shaded sphere: base silhouette disk + layered soft highlight/shadow
path3 sil = ViewCircle(c, r);
draw(surface(sil, planar = true), bodyFill, nolight);

// Subtle concentric specular gradient circles offset toward light
triple lightOffset = 0.24 * r * rightDir + 0.30 * r * upDir;
draw(surface(ViewCircle(c + 0.45 * lightOffset, 0.80 * r), planar = true), highlightLow, nolight);
draw(surface(ViewCircle(c + 0.85 * lightOffset, 0.54 * r), planar = true), highlightMid, nolight);
draw(surface(ViewCircle(c + 1.15 * lightOffset, 0.28 * r), planar = true), highlightTop, nolight);

// Draw a 3D great circle split into front (solid) and back (dashed) segments
void DrawGreatCircle(triple center, triple u, triple v, real rad)
{
  int n = 96;
  bool prevFront = false;
  path3 seg;
  bool hasSeg = false;

  for (int i = 0; i <= n; ++i)
  {
    real a = 2 * pi * i / n;
    triple dir3 = cos(a) * u + sin(a) * v;
    triple q = center + rad * dir3;
    bool front = dot(dir3, viewDir) >= 0;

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
      draw(seg, prevFront ? curveFrontPen : curveBackPen);
      seg = q;
      prevFront = front;
    }
  }
  if (hasSeg)
    draw(seg, prevFront ? curveFrontPen : curveBackPen);
}

// Equator (xz) and meridian (xy) great circles
DrawGreatCircle(c, X, Z, r);
DrawGreatCircle(c, X, Y, r);

// Outer silhouette stroke
draw(sil, outlinePen);

// Radius vector pointing to a clear point on the silhouette rim
triple rDir = unit(0.84 * rightDir + 0.54 * upDir);
triple rEnd = c + r * rDir;
draw(c -- rEnd, radiusPen, Arrow3(arrowSize));
dot(c, ink + 3.2px);

label("center", c - 0.05 * upDir, S, ink + text);
label("radius", rEnd + 0.06 * rDir, NE, FireBrick + text);
