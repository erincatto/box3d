settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;

pen ink = Black;
pen blueInk = RoyalBlue;
pen edgePen = ink + 0.85px;
pen meshEdgePen = DimGray + 0.75px;
pen seamBadPen = FireBrick + 1.5px;
pen seamGoodPen = blueInk + 1.3px;
pen velPen = blueInk + 1.4px;
pen badNormalPen = FireBrick + 1.6px;
pen goodNormalPen = SeaGreen + 1.6px;
pen text = fontsize(9.5pt);
pen titleText = fontsize(10.5pt);

real arrowSize = 5.5px;
triple lightDirection = unit((1, 4, 2));
real panelUnit = 72px;

pen ShadeGround(triple n)
{
  real k = 0.82 + 0.18 * abs(dot(unit(n), lightDirection));
  return k * Gainsboro;
}

pen ShadeBox(triple n)
{
  real k = 0.78 + 0.22 * abs(dot(unit(n), lightDirection));
  return k * LightSteelBlue;
}

void DrawBox(picture pic, triple c, triple h, triple viewDir)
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
      draw(pic, surface(faces[i], planar = true), ShadeBox(normals[i]), nolight);
      draw(pic, faces[i], edgePen);
    }
  }
}

void DrawMeshFloor(picture pic, bool suppressSeam)
{
  // Two adjacent coplanar triangles sharing a seam along x = 0
  triple a0 = (-1.65, 0, -0.95);
  triple a1 = (0.0, 0, -0.95);
  triple a2 = (1.65, 0, -0.95);
  triple b0 = (-1.65, 0, 0.95);
  triple b1 = (0.0, 0, 0.95);
  triple b2 = (1.65, 0, 0.95);

  path3[] tris = {
    a0 -- b0 -- b1 -- cycle,
    a0 -- b1 -- a1 -- cycle,
    a1 -- b1 -- b2 -- cycle,
    a1 -- b2 -- a2 -- cycle,
  };

  for (path3 t : tris)
  {
    draw(pic, surface(t, planar = true), ShadeGround(Y), nolight);
    draw(pic, t, meshEdgePen);
  }

  // Highlight the shared internal seam edge along x = 0
  draw(pic, a1 -- b1, suppressSeam ? seamGoodPen : seamBadPen);
  label(pic, "shared edge", b1 + (-0.02, -0.06, 0.22), S, (suppressSeam ? blueInk : FireBrick) + fontsize(8.5pt));
}

frame[] panels;
string[] titles;

// Panel 1: Ghost collision at internal seam
{
  currentprojection = orthographic((2.3, 2.3, 4.3), up = Y);
  triple viewDir = unit(currentprojection.camera - currentprojection.target);
  picture pic;
  unitsize(pic, panelUnit);

  DrawMeshFloor(pic, false);

  // Sliding box whose leading bottom edge hits the seam at x = 0
  triple h = (0.48, 0.36, 0.42);
  triple boxCenter = (-h.x, h.y, 0.0);
  DrawBox(pic, boxCenter, h, viewDir);

  // Velocity arrow pointing right across the seam
  triple vStart = boxCenter + (-0.25, h.y + 0.24, 0);
  triple vEnd = vStart + (0.95, 0, 0);
  draw(pic, vStart -- vEnd, velPen, Arrow3(arrowSize));
  label(pic, "$\mathbf{v}$", 0.72 * vStart + 0.28 * vEnd + (0, 0.04, 0), N, blueInk + text);

  // Ghost contact point and backward-tilted snagging normal
  triple hit = (0.0, 0.0, 0.42);
  triple ghostN = unit((-0.78, 0.62, 0.0));
  draw(pic, hit -- (hit + 1.18 * ghostN), badNormalPen, Arrow3(arrowSize));
  dot(pic, hit, FireBrick + 4.2px);
  label(pic, "ghost normal", hit + 1.18 * ghostN + (-0.12, 0.06, 0), W, FireBrick + text);

  panels.push(pic.fit());
  titles.push("Internal edge snag");
}

// Panel 2: Shared internal edge suppressed via identifyEdges
{
  currentprojection = orthographic((2.3, 2.3, 4.3), up = Y);
  triple viewDir = unit(currentprojection.camera - currentprojection.target);
  picture pic;
  unitsize(pic, panelUnit);

  DrawMeshFloor(pic, true);

  triple h = (0.48, 0.36, 0.42);
  triple boxCenter = (-h.x, h.y, 0.0);
  DrawBox(pic, boxCenter, h, viewDir);

  // Velocity arrow
  triple vStart = boxCenter + (-0.25, h.y + 0.24, 0);
  triple vEnd = vStart + (0.95, 0, 0);
  draw(pic, vStart -- vEnd, velPen, Arrow3(arrowSize));
  label(pic, "$\mathbf{v}$", 0.72 * vStart + 0.28 * vEnd + (0, 0.04, 0), N, blueInk + text);

  // Clean upward face normal at the seam
  triple hit = (0.0, 0.0, 0.42);
  draw(pic, hit -- (hit + (0, 1.38, 0)), goodNormalPen, Arrow3(arrowSize));
  dot(pic, hit, SeaGreen + 4.2px);
  label(pic, "face normal", hit + (0.08, 1.38, 0), E, SeaGreen + text);

  panels.push(pic.fit());
  titles.push("With \texttt{identifyEdges}");
}

real gap = 36px;
real x = 0;
for (int i = 0; i < panels.length; ++i)
{
  frame f = panels[i];
  pair lo = min(f);
  pair hi = max(f);
  add(shift(x - lo.x, -lo.y) * f);
  label(titles[i], (x + 0.5 * (hi.x - lo.x), -8px), S, ink + titleText);
  x += hi.x - lo.x + gap;
}
