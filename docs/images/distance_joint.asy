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
pen springPen = Chocolate + 1.35px;
pen dimPen = blueInk + 0.9px;
pen extPen = DimGray + 0.55px;
pen text = fontsize(9.5pt);

real arrowSize = 5px;
real dimArrow = 4.5px;

currentprojection = orthographic((2.6, 2.2, 5.2), up = Y);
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

void DrawHelix(triple a, triple b, real radius, int coils, real leadFrac)
{
  triple d = b - a;
  real L = length(d);
  triple axis = d / L;
  triple u = unit(cross(axis, abs(axis.y) < 0.9 ? Y : X));
  triple v = cross(axis, u);

  triple s0 = a + leadFrac * d;
  triple s1 = b - leadFrac * d;
  draw(a -- s0, springPen);
  draw(s1 -- b, springPen);

  int steps = coils * 24;
  path3 coil;
  for (int i = 0; i <= steps; ++i)
  {
    real t = i / steps;
    real env = sin(pi * min(1.0, min(t * 8.0, (1.0 - t) * 8.0)) * 0.5);
    real ang = 2 * pi * coils * t;
    triple q = (1 - t) * s0 + t * s1 + radius * env * (cos(ang) * u + sin(ang) * v);
    coil = (i == 0) ? q : coil -- q;
  }
  draw(coil, springPen);
}

// Body A (blue, lower-left, slightly rotated about Z)
real angA = 14 * pi / 180;
triple exA = (cos(angA), sin(angA), 0);
triple eyA = (-sin(angA), cos(angA), 0);
triple ezA = Z;
triple cA = (-1.45, -0.30, 0.10);
triple hA = (0.58, 0.42, 0.44);

// Body B (soft green, upper-right, slightly rotated about Z and Y)
real angB = -18 * pi / 180;
triple exB = (cos(angB), sin(angB), 0);
triple eyB = (-sin(angB), cos(angB), 0);
triple ezB = Z;
triple cB = (1.45, 0.32, -0.10);
triple hB = (0.56, 0.44, 0.44);

// Anchors on the facing/front faces of A and B
triple pA = cA + hA.x * exA + 0.25 * hA.y * eyA + 0.15 * hA.z * ezA;
triple pB = cB - hB.x * exB - 0.15 * hB.y * eyB + 0.15 * hB.z * ezB;

// Draw both bodies first so the full spring from pA to pB is visible
DrawOrientedBox(cB, exB, eyB, ezB, hB, HoneyDew);
DrawOrientedBox(cA, exA, eyA, ezA, hA, LightSteelBlue);
DrawHelix(pA, pB, 0.13, 6, 0.16);

// Re-draw anchor segment tips and anchor markers cleanly on top
dot(pA, ink + 4.5px);
dot(pA, White + 2.3px);
dot(pB, ink + 4.5px);
dot(pB, White + 2.3px);

label("$\mathbf{p}_A$", pA + (0.02, -0.06, 0), S, ink + text);
label("$\mathbf{p}_B$", pB + (0.04, -0.02, 0), SE, ink + text);

label("Body A", cA + (0, -hA.y - 0.30, 0.1), S, ink + text);
label("Body B", cB + (0, -hB.y - 0.42, 0.1), S, ink + text);

// Length dimension line above the spring
triple segDir = unit(pB - pA);
triple dimUp = unit(cross(Z, segDir));
triple off = 0.78 * dimUp;
draw((pA + 0.08 * dimUp) -- (pA + off + 0.08 * dimUp), extPen);
draw((pB + 0.08 * dimUp) -- (pB + off + 0.08 * dimUp), extPen);
draw((pA + off) -- (pB + off), dimPen, Arrows3(dimArrow));
label("length", 0.5 * (pA + pB) + off + 0.04 * dimUp, N, blueInk + text);
