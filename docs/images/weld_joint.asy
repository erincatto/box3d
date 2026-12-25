settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;
size(350px, 230px);

pen ink = Black;
pen blueInk = RoyalBlue;
pen edgePen = ink + 0.85px;
pen seamPen = Chocolate + 1.5px;
pen xPen = FireBrick + 1.4px;
pen yPen = SeaGreen + 1.4px;
pen zPen = blueInk + 1.4px;
pen text = fontsize(9.5pt);
pen smallText = fontsize(8.5pt);

real arrowSize = 5.0px;

currentprojection = orthographic((2.6, 2.2, 5.0), up = Y);
triple viewDir = unit(currentprojection.camera - currentprojection.target);
triple lightDirection = unit((1, 4, 2));

pen ShadeColor(triple n, pen base)
{
  real k = 0.78 + 0.22 * abs(dot(unit(n), lightDirection));
  return k * base;
}

void DrawBox(triple c, triple h, pen base)
{
  triple V(real sx, real sy, real sz) { return c + (sx * h.x, sy * h.y, sz * h.z); }
  path3[] faces = {
    V(1, -1, -1) -- V(1, 1, -1) -- V(1, 1, 1) -- V(1, -1, 1) -- cycle,
    V(-1, -1, 1) -- V(-1, 1, 1) -- V(-1, 1, -1) -- V(-1, -1, -1) -- cycle,
    V(-1, 1, -1) -- V(-1, 1, 1) -- V(1, 1, 1) -- V(1, 1, -1) -- cycle,
    V(-1, -1, 1) -- V(-1, -1, -1) -- V(1, -1, -1) -- V(1, -1, 1) -- cycle,
    V(-1, -1, 1) -- V(1, -1, 1) -- V(1, 1, 1) -- V(-1, 1, 1) -- cycle,
    V(1, -1, -1) -- V(-1, -1, -1) -- V(-1, 1, -1) -- V(1, 1, -1) -- cycle,
  };
  triple[] normals = { X, -X, Y, -Y, Z, -Z };
  for (int i = 0; i < faces.length; ++i)
  {
    if (dot(normals[i], viewDir) > 0)
    {
      draw(surface(faces[i], planar = true), ShadeColor(normals[i], base), nolight);
      draw(faces[i], edgePen);
    }
  }
}

// Body A (left) and Body B (right) welded flush at x = 0
triple hA = (0.72, 0.48, 0.48);
triple cA = (-hA.x, 0.0, 0.0);

triple hB = (0.72, 0.48, 0.48);
triple cB = (hB.x, 0.0, 0.0);

DrawBox(cA, hA, LightSteelBlue);
DrawBox(cB, hB, HoneyDew);

// Highlight the welded seam on the visible top and front faces
draw((0, hA.y, -hA.z) -- (0, hA.y, hA.z) -- (0, -hA.y, hA.z), seamPen);

// Weld stitch marks along the front and top seam
for (int i = -2; i <= 2; ++i)
{
  real t = 0.16 * i;
  draw((-0.07, t, hA.z) -- (0.07, t + 0.04, hA.z), seamPen + 0.9px);
  draw((-0.07, hA.y, t) -- (0.07, hA.y, t + 0.04), seamPen + 0.9px);
}

// Shared local frame triad lifted cleanly above the welded seam
triple anchor = (0, 0, hA.z);
triple triadOrigin = (0, hA.y + 0.36, 0);
draw((0, hA.y, 0) -- triadOrigin, DimGray + 0.6px + linetype(new real[] {3, 2.5}));

real axL = 0.56;
draw(triadOrigin -- (triadOrigin + (axL, 0, 0)), xPen, Arrow3(arrowSize));
draw(triadOrigin -- (triadOrigin + (0, axL, 0)), yPen, Arrow3(arrowSize));
draw(triadOrigin -- (triadOrigin + (0, 0, axL)), zPen, Arrow3(arrowSize));
dot(triadOrigin, ink + 3.2px);

label("$x$", triadOrigin + (axL + 0.05, 0, 0), E, FireBrick + smallText);
label("$y$", triadOrigin + (0, axL + 0.05, 0), N, SeaGreen + smallText);
label("$z$", triadOrigin + (-0.06, -0.02, axL + 0.06), W, blueInk + smallText);
label("frame A = frame B", triadOrigin + (0.0, axL + 0.30, 0), N, ink + text);

dot((0, 0, hA.z), ink + 4.5px);
dot((0, 0, hA.z), White + 2.3px);
label("$\mathbf{p}_A = \mathbf{p}_B$", (0, -hA.y - 0.16, hA.z), S, ink + text);

label("Body A", cA + (-0.12, -hA.y - 0.32, 0), S, ink + text);
label("Body B", cB + (0.12, -hB.y - 0.32, 0), S, ink + text);
