settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;
size(370px, 250px);

pen ink = Black;
pen blueInk = RoyalBlue;
pen edgePen = ink + 0.85px;
pen axisAPen = blueInk + 1.3px + linetype(new real[] {4, 3});
pen axisBPen = blueInk + 1.5px;
pen conePen = FireBrick + 0.95px;
pen coneFill = LightCoral + opacity(0.28);
pen coneRimFill = MistyRose + opacity(0.38);
pen twistPen = SeaGreen + 1.35px;
pen anglePen = FireBrick + 1.1px;
pen text = fontsize(9.5pt);

real arrowSize = 5.5px;

currentprojection = orthographic((2.3, 1.9, 5.2), up = Y);
triple viewDir = unit(currentprojection.camera - currentprojection.target);
triple rightDir = unit(cross(currentprojection.up, viewDir));
triple upDir = cross(viewDir, rightDir);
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

void DrawBallPivot(triple c, real r)
{
  path3 sil = ViewCircle(c, r);
  draw(surface(sil, planar = true), Silver, nolight);
  triple lo = 0.25 * r * rightDir + 0.28 * r * upDir;
  draw(surface(ViewCircle(c + lo, 0.45 * r), planar = true), WhiteSmoke + opacity(0.7), nolight);
  draw(sil, ink + 0.95px);
}

// Pivot at origin: Body A on left, swing cone centered on z_A = +X
triple pivot = (0, 0, 0);
triple cA = (-0.95, 0.0, 0.0);
triple hA = (0.68, 0.44, 0.44);
DrawOrientedBox(cA, X, Y, Z, hA, LightSteelBlue);
// Connecting socket neck from Body A to pivot
draw((-0.27, 0, 0) -- pivot, ink + 2.4px);

// Cone parameters around z_A = +X
real coneAng = 34 * pi / 180;
real coneLen = 1.65;
real coneR = coneLen * tan(coneAng);
triple rimCenter = (coneLen, 0, 0);

// Draw back half of cone surface first
int nCone = 48;
triple[] rimPts;
for (int i = 0; i < nCone; ++i)
{
  real a = 2 * pi * i / nCone;
  rimPts.push(rimCenter + (0, coneR * sin(a), coneR * cos(a)));
}

// Compute silhouette rays of the cone (extremes in projected up/down around +X)
// Draw translucent back-facing cone triangles first
for (int i = 0; i < nCone; ++i)
{
  int j = (i + 1) % nCone;
  triple m = 0.5 * (rimPts[i] + rimPts[j]);
  triple nrm = unit(cross(rimPts[i] - pivot, rimPts[j] - pivot));
  if (dot(nrm, m - rimCenter) < 0) nrm = -nrm;
  if (dot(nrm, viewDir) <= 0)
    draw(surface(pivot -- rimPts[i] -- rimPts[j] -- cycle, planar = true), coneFill, nolight);
}

// Frame A z-axis (center of cone)
draw(pivot -- (coneLen + 0.52, 0, 0), axisAPen, Arrow3(arrowSize));
label("$\mathbf{z}_A$", (coneLen + 0.55, 0, 0), E, blueInk + text);

// Body B swung inside the cone by 18 deg upward and slightly toward +Z
real swingY = 18 * pi / 180;
triple zB = unit((cos(swingY), sin(swingY), 0.14));
triple xB = unit(cross(Y, zB));
triple yB = cross(zB, xB);

triple cB = 1.25 * zB;
triple hB = (0.20, 0.20, 0.62); // long along zB
draw(pivot -- (0.63 * zB), ink + 2.2px);
DrawOrientedBox(cB, xB, yB, zB, hB, HoneyDew);

// Frame B z-axis emerging from end of Body B
triple bTip = cB + hB.z * zB;
draw(bTip -- (bTip + 0.68 * zB), axisBPen, Arrow3(arrowSize));
label("$\mathbf{z}_B$", bTip + 0.72 * zB, NE, blueInk + text);

// Twist curved arrow around z_B
triple twC = bTip + 0.34 * zB;
real twR = 0.24;
path3 twArc;
for (int i = 0; i <= 28; ++i)
{
  real a = (-50 + 250 * i / 28) * pi / 180;
  triple q = twC + twR * (cos(a) * xB + sin(a) * yB);
  twArc = (i == 0) ? q : twArc -- q;
}
draw(twArc, twistPen, Arrows3(4.0px));
label("twist", twC + twR * yB + (-0.08, 0.09, 0), N, SeaGreen + fontsize(9pt));

// Front-facing cone surface + rim outline
for (int i = 0; i < nCone; ++i)
{
  int j = (i + 1) % nCone;
  triple m = 0.5 * (rimPts[i] + rimPts[j]);
  triple nrm = unit(cross(rimPts[i] - pivot, rimPts[j] - pivot));
  if (dot(nrm, m - rimCenter) < 0) nrm = -nrm;
  if (dot(nrm, viewDir) > 0)
    draw(surface(pivot -- rimPts[i] -- rimPts[j] -- cycle, planar = true), coneFill, nolight);
}

path3 rimLoop = rimPts[0];
for (int i = 1; i < nCone; ++i)
  rimLoop = rimLoop -- rimPts[i];
rimLoop = rimLoop -- cycle;
draw(surface(rimLoop, planar = true), coneRimFill, nolight);
draw(rimLoop, conePen);

// Exact silhouette tangent points on the cone rim in projected view coordinates
int idxMax = 0;
int idxMin = 0;
real angMax = -1e9;
real angMin = 1e9;
triple axisProj = unit(X - dot(X, viewDir) * viewDir);
triple perpProj = unit(cross(viewDir, axisProj));
for (int i = 0; i < nCone; ++i)
{
  triple d = rimPts[i] - pivot;
  real ang = atan2(dot(d, perpProj), dot(d, axisProj));
  if (ang > angMax) { angMax = ang; idxMax = i; }
  if (ang < angMin) { angMin = ang; idxMin = i; }
}
draw(pivot -- rimPts[idxMax], conePen);
draw(pivot -- rimPts[idxMin], conePen);

// Cone half-angle arc between z_A (+X) and the lower silhouette edge
real rAng = 0.96;
triple lowerDir = unit(rimPts[idxMin] - pivot);
path3 angArc;
for (int i = 0; i <= 20; ++i)
{
  real t = i / 20;
  triple q = pivot + rAng * unit((1 - t) * X + t * lowerDir);
  angArc = (i == 0) ? q : angArc -- q;
}
draw(angArc, anglePen, Arrows3(3.8px));
triple midAng = unit(X + lowerDir);
label("cone angle", pivot + (rAng + 0.30) * midAng + (0.04, 0.12, 0), E, FireBrick + fontsize(8.5pt));

// Ball pivot on top at origin
DrawBallPivot(pivot, 0.16);
label("$\mathbf{p}_A = \mathbf{p}_B$", pivot + (0.04, -0.34, 0), S, ink + text);

label("Body A", cA + (0, -hA.y - 0.20, 0), S, ink + text);
label("Body B", cB + (-0.28, 0.56, 0), N, ink + text);
