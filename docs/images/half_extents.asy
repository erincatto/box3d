settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;
size(320px, 280px);

pen ink = Black;
pen blueInk = RoyalBlue;
pen edgePen = ink + 0.9px;
pen hiddenPen = DimGray + 0.6px + linetype(new real[] {4, 3});
pen axisPen = DimGray + 0.7px;
pen extentPen = blueInk + 1.4px;
pen dimPen = ink + 0.75px;
pen extLinePen = DimGray + 0.55px;
pen text = fontsize(10pt);
pen dimText = fontsize(9.5pt);

real arrowSize = 5.5px;
real dimArrow = 4.5px;

currentprojection = orthographic((2.7, 2.2, 4.8), up = Y);
triple viewDir = unit(currentprojection.camera - currentprojection.target);
triple lightDirection = unit((1, 4, 2));

// Matches b3MakeBoxHull(0.5f, 1.0f, 0.5f)
real hx = 0.62;
real hy = 1.05;
real hz = 0.62;

triple V(real sx, real sy, real sz)
{
  return (sx * hx, sy * hy, sz * hz);
}

pen ShadeFace(triple n, real alpha)
{
  real k = 0.78 + 0.22 * abs(dot(unit(n), lightDirection));
  return k * LightSteelBlue + opacity(alpha);
}

// Box faces with outward normals
path3[] faces = {
  V(1, -1, -1) -- V(1, 1, -1) -- V(1, 1, 1) -- V(1, -1, 1) -- cycle,
  V(-1, -1, 1) -- V(-1, 1, 1) -- V(-1, 1, -1) -- V(-1, -1, -1) -- cycle,
  V(-1, 1, -1) -- V(-1, 1, 1) -- V(1, 1, 1) -- V(1, 1, -1) -- cycle,
  V(-1, -1, 1) -- V(-1, -1, -1) -- V(1, -1, -1) -- V(1, -1, 1) -- cycle,
  V(-1, -1, 1) -- V(1, -1, 1) -- V(1, 1, 1) -- V(-1, 1, 1) -- cycle,
  V(1, -1, -1) -- V(-1, -1, -1) -- V(-1, 1, -1) -- V(1, 1, -1) -- cycle,
};

triple[] normals = { X, -X, Y, -Y, Z, -Z };

// Draw back faces first with soft shading so interior half-extent vectors read clearly
for (int i = 0; i < faces.length; ++i)
{
  if (dot(normals[i], viewDir) <= 0)
  {
    draw(surface(faces[i], planar = true), ShadeFace(normals[i], 0.45), nolight);
    draw(faces[i], hiddenPen);
  }
}

// Coordinate axes extending past the +x, +y, +z faces
draw((hx, 0, 0) -- (hx + 0.72, 0, 0), axisPen, Arrow3(arrowSize));
draw((0, hy, 0) -- (0, hy + 0.52, 0), axisPen, Arrow3(arrowSize));
draw((0, 0, hz) -- (0, 0, hz + 0.85), axisPen, Arrow3(arrowSize));
label("$x$", (hx + 0.72, 0, 0), E, ink + text);
label("$y$", (0, hy + 0.52, 0), N, ink + text);
label("$z$", (0, 0, hz + 0.85), SW, ink + text);

// Half-extent arrows from center to the three visible face centers
triple o = (0, 0, 0);
draw(o -- (hx, 0, 0), extentPen, Arrow3(arrowSize));
draw(o -- (0, hy, 0), extentPen, Arrow3(arrowSize));
draw(o -- (0, 0, hz), extentPen, Arrow3(arrowSize));

dot(o, ink + 3.2px);
dot((hx, 0, 0), blueInk + 2.5px);
dot((0, hy, 0), blueInk + 2.5px);
dot((0, 0, hz), blueInk + 2.5px);

// Front faces drawn translucent over the interior vectors
for (int i = 0; i < faces.length; ++i)
{
  if (dot(normals[i], viewDir) > 0)
  {
    draw(surface(faces[i], planar = true), ShadeFace(normals[i], 0.48), nolight);
    draw(faces[i], edgePen);
  }
}

// Re-stroke half-extent arrows lightly on top so they stay crisp through the translucent walls
draw(o -- (hx, 0, 0), extentPen, Arrow3(arrowSize));
draw(o -- (0, hy, 0), extentPen, Arrow3(arrowSize));
draw(o -- (0, 0, hz), extentPen, Arrow3(arrowSize));
dot(o, ink + 3.2px);

label("$h_x$", (0.55 * hx, 0, 0), SE, blueInk + text);
label("$h_y$", (0, 0.55 * hy, 0), W, blueInk + text);
label("$h_z$", (0, 0, 0.55 * hz), NW, blueInk + text);

// Outer full-extent dimension lines
void DrawDim(triple a, triple b, triple offset, string txt, pair align)
{
  triple d = unit(offset);
  real gap = 0.06;
  real over = 0.08;
  draw((a + gap * d) -- (a + offset + over * d), extLinePen);
  draw((b + gap * d) -- (b + offset + over * d), extLinePen);
  draw((a + offset) -- (b + offset), dimPen, Arrows3(dimArrow));
  label(txt, 0.5 * (a + b) + offset, align, ink + dimText);
}

// Full width (2 hx) along bottom-front edge
DrawDim(V(-1, -1, 1), V(1, -1, 1), (0, -0.34, 0.12), "$2h_x$", SW);

// Full depth (2 hz) along bottom-right edge
DrawDim(V(1, -1, -1), V(1, -1, 1), (0.30, -0.26, 0), "$2h_z$", SE);

// Full height (2 hy) along right-back vertical edge
DrawDim(V(1, -1, -1), V(1, 1, -1), (0.36, 0, -0.10), "$2h_y$", E);
