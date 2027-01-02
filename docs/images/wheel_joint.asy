settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;
size(370px, 280px);

pen ink = Black;
pen blueInk = RoyalBlue;
pen edgePen = ink + 0.85px;
pen suspPen = blueInk + 1.45px;
pen springPen = Chocolate + 1.35px;
pen steerPen = SeaGreen + 1.35px;
pen spinPen = FireBrick + 1.4px;
pen axlePen = RebeccaPurple + 1.45px;
pen text = fontsize(9.5pt);
pen smallText = fontsize(8.5pt);

real arrowSize = 5.2px;

currentprojection = orthographic((3.2, 2.0, 4.8), up = Y);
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

void DrawWheelZ(triple center, real r, real halfW, pen base)
{
  int n = 48;
  // Side tread quads (visible half)
  for (int i = 0; i < n; ++i)
  {
    real a0 = 2 * pi * i / n;
    real a1 = 2 * pi * (i + 1) / n;
    real am = 0.5 * (a0 + a1);
    triple nrm = (cos(am), sin(am), 0);
    if (dot(nrm, viewDir) > 0)
    {
      path3 q = (center + (r * cos(a0), r * sin(a0), -halfW))
             -- (center + (r * cos(a1), r * sin(a1), -halfW))
             -- (center + (r * cos(a1), r * sin(a1), halfW))
             -- (center + (r * cos(a0), r * sin(a0), halfW)) -- cycle;
      draw(surface(q, planar = true), ShadeColor(nrm, base), nolight);
    }
  }

  // Front circular face (+Z)
  path3 frontRim, backRim, hubRim;
  for (int i = 0; i < n; ++i)
  {
    real a = 2 * pi * i / n;
    triple pf = center + (r * cos(a), r * sin(a), halfW);
    triple pb = center + (r * cos(a), r * sin(a), -halfW);
    triple ph = center + (0.26 * r * cos(a), 0.26 * r * sin(a), halfW);
    frontRim = (i == 0) ? pf : frontRim -- pf;
    backRim = (i == 0) ? pb : backRim -- pb;
    hubRim = (i == 0) ? ph : hubRim -- ph;
  }
  frontRim = frontRim -- cycle;
  backRim = backRim -- cycle;
  hubRim = hubRim -- cycle;

  // Back rim visible half outline
  for (int i = 0; i < n; ++i)
  {
    real a0 = 2 * pi * i / n;
    real a1 = 2 * pi * (i + 1) / n;
    real am = 0.5 * (a0 + a1);
    if (dot((cos(am), sin(am), 0), viewDir) > 0)
    {
      draw((center + (r * cos(a0), r * sin(a0), -halfW))
        -- (center + (r * cos(a1), r * sin(a1), -halfW)), edgePen);
    }
  }

  // Silhouette lines connecting front and back rims
  triple silDir = unit(cross(Z, viewDir));
  draw((center + r * silDir + (0, 0, -halfW)) -- (center + r * silDir + (0, 0, halfW)), edgePen);
  draw((center - r * silDir + (0, 0, -halfW)) -- (center - r * silDir + (0, 0, halfW)), edgePen);

  draw(surface(frontRim, planar = true), ShadeColor(Z, base), nolight);
  draw(frontRim, edgePen);
  draw(surface(hubRim, planar = true), ShadeColor(Z, WhiteSmoke), nolight);
  draw(hubRim, DimGray + 0.65px);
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

  int steps = coils * 20;
  path3 coil;
  for (int i = 0; i <= steps; ++i)
  {
    real t = i / steps;
    real env = sin(pi * min(1.0, min(t * 7.0, (1.0 - t) * 7.0)) * 0.5);
    real ang = 2 * pi * coils * t;
    triple q = (1 - t) * s0 + t * s1 + radius * env * (cos(ang) * u + sin(ang) * v);
    coil = (i == 0) ? q : coil -- q;
  }
  draw(coil, springPen);
}

// Rigid wheel (Body B) at origin, chassis (Body A) above it along suspension axis x_A (+Y)
real wheelR = 0.68;
real wheelHW = 0.24;
triple pB = (0, 0, 0);
triple pA = (0, 1.48, 0);

// Draw wheel (Body B, soft green)
DrawWheelZ(pB, wheelR, wheelHW, HoneyDew);
label("Wheel (Body B)", pB + (0, -wheelR - 0.16, 0), S, ink + text);

// Suspension spring along x_A from top of wheel strut to chassis anchor p_A
triple strutTop = (0, wheelR + 0.04, 0);
DrawHelix(strutTop, pA, 0.12, 5, 0.14);

// Steering curved arrow around suspension axis x_A
triple steerC = (0, 0.5 * (strutTop.y + pA.y), 0);
real steerR = 0.34;
path3 steerArc;
for (int i = 0; i <= 28; ++i)
{
  real a = (-30 + 230 * i / 28) * pi / 180;
  triple q = steerC + (steerR * cos(a), 0, steerR * sin(a));
  steerArc = (i == 0) ? q : steerArc -- q;
}
draw(steerArc, steerPen, Arrows3(4.2px));
label("steering", steerC + (steerR + 0.10, 0, 0), E, SeaGreen + smallText);

// Chassis (Body A, soft blue) above pA
triple chH = (1.05, 0.30, 0.60);
triple chC = pA + (0, chH.y, 0);
DrawBox(chC, chH, LightSteelBlue);
label("Chassis (Body A)", chC + (chH.x + 0.36, 0.08, -0.25), E, ink + text);

// Suspension translation double arrow cleanly in front-left below the chassis overhang
draw((-0.62, strutTop.y + 0.02, 0.45) -- (-0.62, pA.y - 0.18, 0.45), suspPen + 1.0px, Arrows3(4.2px));
label("suspension", (-0.68, steerC.y - 0.06, 0.45), W, blueInk + smallText);

// Anchor pA and suspension axis x_A emerging above chassis
dot(pA, ink + 4.5px);
dot(pA, White + 2.3px);
label("$\mathbf{p}_A$", pA + (0.12, -0.04, 0), E, ink + smallText);

draw(pA -- (pA + (0, 2 * chH.y, 0)), suspPen + linetype(new real[] {3.5, 2.5}));
draw((pA + (0, 2 * chH.y, 0)) -- (pA + (0, 2 * chH.y + 0.65, 0)), suspPen, Arrow3(arrowSize));
label("$\mathbf{x}_A$", pA + (0, 2 * chH.y + 0.70, 0), N, blueInk + text);

// Wheel spin axis z_B emerging from front hub (+Z)
triple frontHub = pB + (0, 0, wheelHW);
draw(frontHub -- (frontHub + (0, 0, 0.88)), axlePen, Arrow3(arrowSize));
dot(frontHub, ink + 4.5px);
dot(frontHub, White + 2.3px);
label("$\mathbf{p}_B$", frontHub + (0.16, 0.18, 0), NE, ink + smallText);
label("$\mathbf{z}_B$ (axle)", frontHub + (0, 0, 0.94), SW, RebeccaPurple + smallText);

// Curved spin arrow around z_B in front of wheel face
triple spinC = frontHub + (0, 0, 0.36);
real spinR = 0.30;
path3 spinArc;
for (int i = 0; i <= 28; ++i)
{
  real a = (-50 + 250 * i / 28) * pi / 180;
  triple q = spinC + (spinR * cos(a), spinR * sin(a), 0);
  spinArc = (i == 0) ? q : spinArc -- q;
}
draw(spinArc, spinPen, Arrows3(4.2px));
label("spin", spinC + (spinR + 0.02, -0.14, 0), SE, FireBrick + smallText);
