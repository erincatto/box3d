settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;

pen ink = Black;
pen blueInk = RoyalBlue;
pen edgePen = ink + 0.85px;
pen hiddenPen = DimGray + 0.55px + linetype(new real[] {3.5, 3});
pen patchFill = MistyRose + opacity(0.75);
pen patchPen = FireBrick + 0.95px;
pen normalPen = blueInk + 1.6px;
pen curveFrontPen = SeaGreen + 0.55px + opacity(0.55);
pen curveBackPen = SeaGreen + 0.45px + opacity(0.32) + linetype(new real[] {3.5, 2.5});
pen sphereBase = DarkSeaGreen + opacity(0.48);
pen sphereMid = PaleGreen + opacity(0.40);
pen sphereTop = HoneyDew + opacity(0.48);
pen text = fontsize(9.5pt);
pen titleText = fontsize(10.5pt);

real arrowSize = 5.5px;
triple lightDirection = unit((1, 4, 2));
real panelSize = 235px;

pen ShadeColor(triple n, pen base, real alpha = 1.0)
{
  real k = 0.78 + 0.22 * abs(dot(unit(n), lightDirection));
  return k * base + opacity(alpha);
}

void DrawOrientedBox(picture pic, triple c, triple ex, triple ey, triple ez, triple h,
                     pen base, real alpha, bool drawBack, triple viewDir)
{
  triple V(real sx, real sy, real sz)
  {
    return c + sx * h.x * ex + sy * h.y * ey + sz * h.z * ez;
  }
  path3[] faces = {
    V(1, -1, -1) -- V(1, 1, -1) -- V(1, 1, 1) -- V(1, -1, 1) -- cycle,
    V(-1, -1, 1) -- V(-1, 1, 1) -- V(-1, 1, -1) -- V(-1, -1, -1) -- cycle,
    V(-1, 1, -1) -- V(-1, 1, 1) -- V(1, 1, 1) -- V(1, 1, -1) -- cycle,
    V(-1, -1, 1) -- V(-1, -1, -1) -- V(1, -1, -1) -- V(1, -1, 1) -- cycle,
    V(-1, -1, 1) -- V(1, -1, 1) -- V(1, 1, 1) -- V(-1, 1, 1) -- cycle,
    V(1, -1, -1) -- V(-1, -1, -1) -- V(-1, 1, -1) -- V(1, 1, -1) -- cycle,
  };
  triple[] normals = { ex, -ex, ey, -ey, ez, -ez };

  if (drawBack)
  {
    for (int i = 0; i < faces.length; ++i)
    {
      if (dot(normals[i], viewDir) <= 0)
      {
        draw(pic, surface(faces[i], planar = true), ShadeColor(normals[i], base, alpha * 0.7), nolight);
        draw(pic, faces[i], hiddenPen);
      }
    }
  }

  for (int i = 0; i < faces.length; ++i)
  {
    if (dot(normals[i], viewDir) > 0)
    {
      draw(pic, surface(faces[i], planar = true), ShadeColor(normals[i], base, alpha), nolight);
      draw(pic, faces[i], edgePen);
    }
  }
}

frame[] panels;
string[] titles;

// Panel 1: Hull-hull contact manifold (4 contact points sharing 1 normal)
{
  currentprojection = orthographic((3.2, 2.5, 4.4), up = Y);
  triple viewDir = unit(currentprojection.camera - currentprojection.target);
  picture pic;
  size(pic, panelSize, panelSize);

  // Base hull (Body A, opaque blue, top face at y = 0)
  triple hA = (1.05, 0.44, 0.90);
  triple cA = (0.0, -hA.y, 0.0);
  DrawOrientedBox(pic, cA, X, Y, Z, hA, LightSteelBlue, 1.0, false, viewDir);

  // Top hull (Body B, rotated -28 deg about Y so the front vertical edge stays clear of the normal)
  real rot = -28 * pi / 180;
  triple exB = (cos(rot), 0, -sin(rot));
  triple eyB = Y;
  triple ezB = (sin(rot), 0, cos(rot));
  triple hB = (0.62, 0.44, 0.54);
  triple cB = (0.02, hB.y, 0.02);

  // The 4 contact points are the corners of Body B's bottom face on y = 0 (all inside Body A's top face)
  triple[] pts = {
    (cB.x, 0, cB.z) - hB.x * exB - hB.z * ezB,
    (cB.x, 0, cB.z) + hB.x * exB - hB.z * ezB,
    (cB.x, 0, cB.z) + hB.x * exB + hB.z * ezB,
    (cB.x, 0, cB.z) - hB.x * exB + hB.z * ezB,
  };
  path3 contactQuad = pts[0] -- pts[1] -- pts[2] -- pts[3] -- cycle;
  draw(pic, surface(contactQuad, planar = true), patchFill, nolight);
  draw(pic, contactQuad, patchPen);

  // Draw translucent Body B over the contact patch
  DrawOrientedBox(pic, cB, exB, eyB, ezB, hB, HoneyDew, 0.44, true, viewDir);

  // Re-stroke contact polygon edges and 4 contact points sharply on top
  draw(pic, contactQuad, patchPen);
  for (triple p : pts)
    dot(pic, p, FireBrick + 5.0px);

  // Shared contact normal rising from the center of the contact patch
  triple centerP = (cB.x, 0, cB.z);
  draw(pic, centerP -- (centerP + (0, 1.38, 0)), normalPen, Arrow3(arrowSize));
  dot(pic, centerP, blueInk + 2.4px);
  label(pic, "$\mathbf{n}$", centerP + (0, 1.42, 0), N, blueInk + text);

  panels.push(pic.fit());
  titles.push("Four points, one normal");
}

// Panel 2: Sphere-hull contact manifold (1 contact point, 1 normal)
{
  currentprojection = orthographic((3.2, 2.5, 4.4), up = Y);
  triple viewDir = unit(currentprojection.camera - currentprojection.target);
  triple rightDir = unit(cross(currentprojection.up, viewDir));
  triple upDir = cross(viewDir, rightDir);
  picture pic;
  size(pic, panelSize, panelSize);

  // Matching base hull (Body A, top face at y = 0)
  triple hA = (1.05, 0.44, 0.90);
  triple cA = (0.0, -hA.y, 0.0);
  DrawOrientedBox(pic, cA, X, Y, Z, hA, LightSteelBlue, 1.0, false, viewDir);

  // Sphere (Body B) resting on top face at (0, 0, 0)
  real r = 0.62;
  triple sc = (0.0, r, 0.0);

  path3 ViewCircle(triple center, real rad, int n = 64)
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

  // Translucent vector-shaded green sphere so the contact point and normal read cleanly
  path3 sil = ViewCircle(sc, r);
  draw(pic, surface(sil, planar = true), sphereBase, nolight);
  triple lo = 0.24 * r * rightDir + 0.30 * r * upDir;
  draw(pic, surface(ViewCircle(sc + 0.5 * lo, 0.72 * r), planar = true), sphereMid, nolight);
  draw(pic, surface(ViewCircle(sc + 0.95 * lo, 0.38 * r), planar = true), sphereTop, nolight);

  // Equator great circle on the sphere
  int nEq = 72;
  bool prevFront = false;
  path3 seg;
  for (int i = 0; i <= nEq; ++i)
  {
    real a = 2 * pi * i / nEq;
    triple d = (cos(a), 0, sin(a));
    triple q = sc + r * d;
    bool front = dot(d, viewDir) >= 0;
    if (i == 0) { seg = q; prevFront = front; }
    else if (front == prevFront) { seg = seg -- q; }
    else
    {
      seg = seg -- q;
      draw(pic, seg, prevFront ? curveFrontPen : curveBackPen);
      seg = q;
      prevFront = front;
    }
  }
  draw(pic, seg, prevFront ? curveFrontPen : curveBackPen);
  draw(pic, sil, edgePen);

  // Single contact point and shared normal
  triple cp = (0, 0, 0);
  draw(pic, cp -- (0, 1.56, 0), normalPen, Arrow3(arrowSize));
  dot(pic, cp, FireBrick + 4.8px);
  label(pic, "$\mathbf{n}$", (0, 1.60, 0), N, blueInk + text);

  panels.push(pic.fit());
  titles.push("One point, one normal");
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
