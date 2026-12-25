settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;
size(370px, 230px);

pen ink = Black;
pen blueInk = RoyalBlue;
pen edgePen = ink + 0.85px;
pen railPen = blueInk + 1.5px;
pen railDashPen = blueInk + 0.9px + linetype(new real[] {4, 3});
pen limitPen = FireBrick + 1.4px;
pen dimPen = Chocolate + 1.1px;
pen extPen = DimGray + 0.55px;
pen text = fontsize(9.5pt);

real arrowSize = 5.5px;
real dimArrow = 4.5px;

currentprojection = orthographic((2.3, 2.1, 5.2), up = Y);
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

// Body A (left block) and Body B (right sliding block, aligned orientation — no relative rotation)
triple cA = (-1.40, 0.0, 0.0);
triple hA = (0.55, 0.46, 0.46);

triple cB = (1.15, 0.0, 0.0);
triple hB = (0.50, 0.42, 0.42);

// Anchor points along the shared sliding axis x_A
triple pA = (cA.x + hA.x, 0.0, 0.0);
triple pB = (cB.x - hB.x, 0.0, 0.0);

// Limit stops along the sliding axis
real xLower = -0.35;
real xUpper = 2.05;

// Draw Body A first, then exposed rail, then Body B, then dashed interior rail on top
DrawBox(cA, hA, LightSteelBlue);

// Rail axis from pA to Body B
draw((pA.x, 0, 0) -- (cB.x - hB.x, 0, 0), railPen);

DrawBox(cB, hB, HoneyDew);

// Dashed internal rail through Body B and solid rail continuing out the right side
draw((cB.x - hB.x, 0, 0) -- (cB.x + hB.x, 0, 0), railDashPen);
draw((cB.x + hB.x, 0, 0) -- (xUpper + 0.55, 0, 0), railPen, Arrow3(arrowSize));
label("$\mathbf{x}_A$", (xUpper + 0.58, 0, 0), E, blueInk + text);

// Lower and upper limit ticks on the rail
real tickH = 0.22;
draw((xLower, -tickH, 0) -- (xLower, tickH, 0), limitPen);
label("lower", (xLower, -tickH - 0.05, 0), S, FireBrick + fontsize(8.5pt));

draw((xUpper, -tickH, 0) -- (xUpper, tickH, 0), limitPen);
label("upper", (xUpper, -tickH - 0.05, 0), S, FireBrick + fontsize(8.5pt));

// Anchor markers
dot(pA, ink + 4.5px);
dot(pA, White + 2.3px);
label("$\mathbf{p}_A$", pA + (-0.02, -0.10, 0), S, ink + text);

dot(pB, ink + 4.5px);
dot(pB, White + 2.3px);
label("$\mathbf{p}_B$", pB + (0.04, -0.12, 0), SE, ink + text);

// Translation dimension above the rail between pA and pB
real dimY = 0.78;
draw((pA.x, 0.10, 0) -- (pA.x, dimY + 0.08, 0), extPen);
draw((pB.x, 0.10, 0) -- (pB.x, dimY + 0.08, 0), extPen);
draw((pA.x, dimY, 0) -- (pB.x, dimY, 0), dimPen, Arrows3(dimArrow));
label("translation", (0.5 * (pA.x + pB.x), dimY + 0.05, 0), N, Chocolate + text);

// Body labels
label("Body A", cA + (0, -hA.y - 0.18, 0), S, ink + text);
label("Body B", cB + (0, -hB.y - 0.22, 0), S, ink + text);
