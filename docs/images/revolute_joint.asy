settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;
size(350px, 250px);

pen ink = Black;
pen blueInk = RoyalBlue;
pen edgePen = ink + 0.85px;
pen axisPen = blueInk + 1.6px;
pen refPen = DimGray + 0.85px + linetype(new real[] {4, 3});
pen anglePen = FireBrick + 1.35px;
pen angleFill = MistyRose + opacity(0.65);
pen text = fontsize(9.5pt);

real arrowSize = 5.5px;

currentprojection = orthographic((0.65, 2.75, 5.2), up = Y);
triple viewDir = unit(currentprojection.camera - currentprojection.target);
triple lightDirection = unit((1, 4, 2));

pen ShadeColor(triple n, pen base)
{
  real k = 0.78 + 0.22 * abs(dot(unit(n), lightDirection));
  return k * base;
}

void DrawOrientedBox(triple c, triple ex, triple ey, triple ez, triple h, pen base)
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
  for (int i = 0; i < faces.length; ++i)
  {
    if (dot(normals[i], viewDir) > 0)
    {
      draw(surface(faces[i], planar = true), ShadeColor(normals[i], base), nolight);
      draw(faces[i], edgePen);
    }
  }
}

void DrawCylinderY(triple base, real r, real height, pen fillColor)
{
  int n = 36;
  triple top = base + (0, height, 0);
  for (int i = 0; i < n; ++i)
  {
    real a0 = 2 * pi * i / n;
    real a1 = 2 * pi * (i + 1) / n;
    real am = 0.5 * (a0 + a1);
    triple nrm = (cos(am), 0, sin(am));
    if (dot(nrm, viewDir) > 0)
    {
      path3 q = (base + (r * cos(a0), 0, r * sin(a0)))
             -- (base + (r * cos(a1), 0, r * sin(a1)))
             -- (top + (r * cos(a1), 0, r * sin(a1)))
             -- (top + (r * cos(a0), 0, r * sin(a0))) -- cycle;
      draw(surface(q, planar = true), ShadeColor(nrm, fillColor), nolight);
    }
  }
  path3 topCap;
  path3 botCap;
  for (int i = 0; i < n; ++i)
  {
    real a = 2 * pi * i / n;
    triple pt = top + (r * cos(a), 0, r * sin(a));
    triple pb = base + (r * cos(a), 0, r * sin(a));
    topCap = (i == 0) ? pt : topCap -- pt;
    botCap = (i == 0) ? pb : botCap -- pb;
  }
  topCap = topCap -- cycle;
  botCap = botCap -- cycle;
  if (dot(Y, viewDir) > 0)
  {
    draw(surface(topCap, planar = true), ShadeColor(Y, fillColor), nolight);
    draw(topCap, edgePen);
  }
  // Silhouette side lines
  triple sideDir = unit(cross(Y, viewDir));
  draw((base + r * sideDir) -- (top + r * sideDir), edgePen);
  draw((base - r * sideDir) -- (top - r * sideDir), edgePen);
}

// Local frame z-axis points vertically (+Y in scene) for a clear hinge pin view.
// Body A extends front-left along xA; Body B rotates +76 deg CCW (right-hand rule around +Y) to front-right.
real theta = 76 * pi / 180;
triple zAxis = Y;
triple xA = unit((-0.62, 0, 0.78));
triple yA = cross(zAxis, xA);
triple xB = cos(theta) * xA + sin(theta) * yA;
triple yB = -sin(theta) * xA + cos(theta) * yA;

// Draw hinge axis below pin first
draw((0, -0.82, 0) -- (0, -0.42, 0), axisPen);

// Two hinged leaves meeting at the shared pin
triple bodyACenter = 0.88 * xA + (0, -0.18, 0);
triple bodyBCenter = 0.88 * xB + (0, 0.18, 0);
triple leafH = (0.74, 0.16, 0.22);

DrawCylinderY((0, -0.44, 0), 0.15, 0.88, LightGray);
DrawOrientedBox(bodyACenter, xA, zAxis, -yA, leafH, LightSteelBlue);
DrawOrientedBox(bodyBCenter, xB, zAxis, -yB, leafH, HoneyDew);

// Hinge axis z emerging from top of pin
draw((0, 0.44, 0) -- (0, 1.56, 0), axisPen, Arrow3(arrowSize));
dot((0, 0.44, 0), blueInk + 2.5px);
label("$\mathbf{z}$ (hinge axis)", (0, 1.60, 0), N, blueInk + text);

// Angle sector lifted cleanly above both leaves along the hinge axis
real planeY = 0.82;
triple oTop = (0, planeY, 0);
real rayLen = 1.44;
draw(oTop -- (oTop + rayLen * xA), refPen);
draw(oTop -- (oTop + rayLen * xB), refPen);
label("$\mathbf{x}_A$", oTop + (rayLen + 0.08) * xA, W, ink + text);
label("$\mathbf{x}_B$", oTop + (rayLen + 0.08) * xB, E, ink + text);

// Shaded wedge + curved right-hand-rule arrow for theta
real rArc = 0.90;
int nArc = 32;
path3 wedge = oTop;
path3 arcPath;
for (int i = 0; i <= nArc; ++i)
{
  real a = theta * i / nArc;
  triple q = oTop + rArc * (cos(a) * xA + sin(a) * yA);
  wedge = wedge -- q;
  arcPath = (i == 0) ? q : arcPath -- q;
}
wedge = wedge -- cycle;
draw(surface(wedge, planar = true), angleFill, nolight);
draw(arcPath, anglePen, Arrow3(4.8px));
dot(oTop, blueInk + 2.2px);
triple thetaDir = cos(0.28 * theta) * xA + sin(0.28 * theta) * yA;
label("$\theta$", oTop + (rArc + 0.12) * thetaDir, S, FireBrick + text);

// Anchor label
label("$\mathbf{p}_A = \mathbf{p}_B$", (0, -0.86, 0), S, ink + text);

// Body labels cleanly outside each leaf
label("Body A", bodyACenter + 0.72 * xA + (-0.12, -0.30, 0), SW, ink + text);
label("Body B", bodyBCenter + 0.72 * xB + (0.14, -0.24, 0), SE, ink + text);
