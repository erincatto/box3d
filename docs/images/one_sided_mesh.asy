settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;
size(340px, 270px);

pen ink = Black;
pen blueInk = RoyalBlue;
pen edgePen = ink + 1.0px;
pen normalPen = blueInk + 1.5px;
pen windingPen = Chocolate + 1.2px;
pen collidePen = SeaGreen + 1.4px;
pen passPen = FireBrick + 1.3px;
pen passDashPen = FireBrick + 1.1px + linetype(new real[] {4, 3});
pen passSphereFill = LightPink;
pen collideSphereFill = DarkSeaGreen;
pen collideSphereHi = HoneyDew;
pen text = fontsize(9.5pt);

real arrowSize = 5.5px;

currentprojection = orthographic((3.0, 1.85, 4.4), up = Y);
triple viewDir = unit(currentprojection.camera - currentprojection.target);
triple rightDir = unit(cross(currentprojection.up, viewDir));
triple upDir = cross(viewDir, rightDir);
triple lightDirection = unit((1, 4, 2));

path3 ViewCircle(triple center, real rad, int n = 48)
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

void DrawMiniSphere(triple c, real r, pen baseFill, pen hiFill)
{
  path3 sil = ViewCircle(c, r);
  draw(surface(sil, planar = true), baseFill, nolight);
  triple lo = 0.25 * r * rightDir + 0.28 * r * upDir;
  draw(surface(ViewCircle(c + lo, 0.50 * r), planar = true), hiFill + opacity(0.65), nolight);
  draw(sil, ink + 0.85px);
}

// Counter-clockwise triangle in the xz plane (front normal is +Y)
triple v0 = (-1.45, 0.0, 0.85);
triple v1 = (1.50, 0.0, 0.65);
triple v2 = (-0.05, 0.0, -1.25);
triple triCenter = (v0 + v1 + v2) / 3.0;

// Back-side sphere passing through from below (drawn before triangle so the face overlaps cleanly)
triple backHit = (0.52, 0.0, 0.12);
triple backStart = backHit + (0.0, -0.88, 0.0);
triple backEnd = backHit + (0.0, 0.62, 0.0);
DrawMiniSphere(backStart, 0.19, passSphereFill, MistyRose);
draw(backStart + (0, 0.20, 0) -- backHit, passPen);

// Draw triangle surface (slightly translucent so back-side path reads cleanly)
path3 tri = v0 -- v1 -- v2 -- cycle;
real k = 0.78 + 0.22 * abs(dot(Y, lightDirection));
pen triFill = k * LightSteelBlue + opacity(0.78);
draw(surface(tri, planar = true), triFill, nolight);
draw(tri, edgePen);

// Edge winding arrows: v0 -> v1 -> v2 -> v0
draw(v0 -- (0.5 * (v0 + v1)), ink + 1.0px, Arrow3(4.5px));
draw(v1 -- (0.5 * (v1 + v2)), ink + 1.0px, Arrow3(4.5px));
draw(v2 -- (0.5 * (v2 + v0)), ink + 1.0px, Arrow3(4.5px));

dot(v0, ink + 3.0px);
dot(v1, ink + 3.0px);
dot(v2, ink + 3.0px);
label("$v_0$", v0, SW, ink + text);
label("$v_1$", v1, SE, ink + text);
label("$v_2$", v2, N, ink + text);

// Curved CCW winding indicator around centroid
path3 ccwArc;
int arcN = 36;
real arcR = 0.34;
for (int i = 0; i <= arcN; ++i)
{
  // CCW when viewed from +Y: angle decreases in (x, z) since z points down when looking from +Y
  real a = (40 - 285 * i / arcN) * pi / 180;
  triple q = triCenter + (arcR * cos(a), 0.01, arcR * sin(a));
  ccwArc = (i == 0) ? q : ccwArc -- q;
}
draw(ccwArc, windingPen, Arrow3(4.5px));
label("CCW", triCenter + (-0.36, 0.01, -0.22), W, Chocolate + fontsize(8.5pt));

// Front-face normal
draw(triCenter -- (triCenter + (0, 0.92, 0)), normalPen, Arrow3(arrowSize));
dot(triCenter, blueInk + 2.5px);
label("$\mathbf{n}$ (front)", triCenter + (0, 0.94, 0), N, blueInk + text);

// Back-side path continuing through the triangle (dashed)
draw(backHit -- backEnd, passDashPen, Arrow3(arrowSize));
dot(backHit, FireBrick + 2.8px);
label("passes through", backStart + (0.22, -0.04, 0), E, FireBrick + text);
label("back side", (-0.55, -0.58, 0.35), S, DimGray + fontsize(9pt));

// Front-side sphere colliding and bouncing off the front face
triple frontHit = (-0.72, 0.0, 0.28);
triple frontIn = frontHit + (-0.34, 0.84, 0.0);
triple frontOut = frontHit + (0.26, 0.62, 0.0);
DrawMiniSphere(frontIn, 0.19, collideSphereFill, collideSphereHi);
draw((frontIn + 0.21 * unit(frontHit - frontIn)) -- frontHit, collidePen, Arrow3(4.5px));
draw(frontHit -- frontOut, collidePen, Arrow3(arrowSize));
dot(frontHit, SeaGreen + 3.5px);
label("collides", frontIn + (-0.18, 0.12, 0), W, SeaGreen + text);
