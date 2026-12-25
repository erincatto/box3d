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
pen axisAPen = blueInk + 1.5px;
pen axisBPen = FireBrick + 1.5px;
pen refPen = blueInk + 0.85px + linetype(new real[] {4, 3});
pen torquePen = Chocolate + 1.4px;
pen spinPen = SeaGreen + 1.3px;
pen text = fontsize(9.5pt);

real arrowSize = 5.5px;

currentprojection = orthographic((2.6, 2.0, 5.2), up = Y);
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

// Body A (reference block on left, frame A z-axis aligned with world +Y)
triple cA = (-1.25, -0.15, 0.0);
triple hA = (0.58, 0.42, 0.48);
triple zA = Y;
DrawOrientedBox(cA, X, Y, Z, hA, LightSteelBlue);

triple topA = cA + (0, hA.y, 0);
draw(topA -- (topA + 1.05 * zA), axisAPen, Arrow3(arrowSize));
dot(topA, blueInk + 2.8px);
label("$\mathbf{z}_A$", topA + 1.08 * zA, N, blueInk + text);
label("Body A", cA + (0, -hA.y - 0.36, 0), S, ink + text);

// Body B (tilted block on right, frame B z-axis tilted by 28 degrees)
real tilt = 28 * pi / 180;
triple zB = (sin(tilt), cos(tilt), 0);
triple xB = (cos(tilt), -sin(tilt), 0);
triple yB = Z;
triple cB = (1.15, 0.05, 0.0);
triple hB = (0.48, 0.56, 0.44);
DrawOrientedBox(cB, xB, zB, yB, hB, HoneyDew);

triple topB = cB + hB.y * zB;

// Reference direction parallel to zA at topB
draw(topB -- (topB + 1.15 * zA), refPen, Arrow3(4.5px));
label("$\mathbf{z}_A$", topB + 1.18 * zA, N, blueInk + text);

// Frame B's z-axis
draw(topB -- (topB + 1.12 * zB), axisBPen, Arrow3(arrowSize));
dot(topB, FireBrick + 2.8px);
label("$\mathbf{z}_B$", topB + 1.15 * zB, NE, FireBrick + text);

// Restoring spring torque arc from zB back toward zA
path3 restoreArc;
int nArc = 24;
real rArc = 0.90;
for (int i = 0; i <= nArc; ++i)
{
  real a = tilt * (1.0 - i / nArc);
  triple q = topB + rArc * (sin(a) * X + cos(a) * Y);
  restoreArc = (i == 0) ? q : restoreArc -- q;
}
draw(restoreArc, torquePen, Arrow3(4.8px));
label("spring torque", topB + (-0.08, 0.92, 0), W, Chocolate + fontsize(8.8pt));

// Free spin arrow around zB (kept to the right of the dashed zA reference line)
triple spinCenter = topB + 0.56 * zB;
real spinR = 0.21;
path3 spinArc;
for (int i = 0; i <= 28; ++i)
{
  real a = (-50 + 225 * i / 28) * pi / 180;
  triple q = spinCenter + spinR * (cos(a) * xB + sin(a) * yB);
  spinArc = (i == 0) ? q : spinArc -- q;
}
draw(spinArc, spinPen, Arrow3(4.2px));
label("free spin", spinCenter + spinR * xB + (0.14, -0.02, 0), E, SeaGreen + fontsize(8.8pt));

label("Body B", cB + (0, -hB.y - 0.36, 0), S, ink + text);
label("(free translation)", cB + (0, -hB.y - 0.62, 0), S, DimGray + fontsize(8.5pt));
