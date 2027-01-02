settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;
size(370px, 290px);

pen ink = Black;
pen blueInk = RoyalBlue;
pen edgePen = ink + 0.85px;
pen suspPen = blueInk + 1.4px;
pen axlePen = RebeccaPurple + 1.4px;
pen springPen = Chocolate + 1.3px;
pen normalPen = SeaGreen + 1.5px;
pen fricPen = FireBrick + 1.3px;
pen radiusPen = ink + 1.0px;
pen guidePen = DimGray + 0.65px + linetype(new real[] {4, 3});
pen rimFill = Gainsboro + opacity(0.42);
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

// Ground plane (Body A) at y = 0
path3 ground = (-2.20, 0, -1.25) -- (2.15, 0, -1.25) -- (2.15, 0, 1.25) -- (-2.20, 0, 1.25) -- cycle;
draw(surface(ground, planar = true), ShadeColor(Y, Gainsboro), nolight);
draw(ground, DimGray + 0.75px);
label("Ground (Body A)", (-2.00, 0, 1.08), SW, ink + text);

// Tire geometry: axle along Z, suspension axis x_B along +Y, rolling direction along +X
real wheelR = 0.72;
real halfW = 0.22;
real suspLen = 0.84;
triple contactP = (0.0, 0.0, 0.0);
triple hub = (0.0, wheelR, 0.0);
triple mount = (0.0, wheelR + suspLen, 0.0);

// Friction direction arrows on the ground plane
draw(contactP -- (1.10, 0, 0), fricPen, Arrow3(arrowSize));
label("rolling", (1.14, 0, 0), E, FireBrick + smallText);

draw(contactP -- (0, 0, 0.98), fricPen, Arrow3(arrowSize));
label("lateral", (0, 0, 1.02), SW, FireBrick + smallText);

// Virtual tire (translucent rounded wheel disc: front and back rims + tread silhouette)
int nW = 48;
path3 backRim, frontRim;
for (int i = 0; i < nW; ++i)
{
  real a = 2 * pi * i / nW;
  triple pb = hub + (wheelR * cos(a), wheelR * sin(a), -halfW);
  triple pf = hub + (wheelR * cos(a), wheelR * sin(a), halfW);
  backRim = (i == 0) ? pb : backRim -- pb;
  frontRim = (i == 0) ? pf : frontRim -- pf;
}
backRim = backRim -- cycle;
frontRim = frontRim -- cycle;

// Draw tread quads (back-to-front translucent dark-gray tire)
for (int i = 0; i < nW; ++i)
{
  real a0 = 2 * pi * i / nW;
  real a1 = 2 * pi * (i + 1) / nW;
  real am = 0.5 * (a0 + a1);
  triple nrm = (cos(am), sin(am), 0);
  path3 q = (hub + (wheelR * cos(a0), wheelR * sin(a0), -halfW))
         -- (hub + (wheelR * cos(a1), wheelR * sin(a1), -halfW))
         -- (hub + (wheelR * cos(a1), wheelR * sin(a1), halfW))
         -- (hub + (wheelR * cos(a0), wheelR * sin(a0), halfW)) -- cycle;
  if (dot(nrm, viewDir) > 0)
    draw(surface(q, planar = true), ShadeColor(nrm, Silver) + opacity(0.50), nolight);
}
draw(backRim, DimGray + 0.65px + linetype(new real[] {4, 3}));
draw(surface(frontRim, planar = true), rimFill, nolight);
draw(frontRim, ink + 0.95px);

// Ground contact normal at p_A
draw(contactP -- (0, 0.50, 0), normalPen, Arrow3(arrowSize));
dot(contactP, FireBrick + 4.0px);
label("$\mathbf{p}_A$", contactP + (0.06, -0.06, 0.16), SE, ink + text);
label("$\mathbf{n}$", (0, 0.32, 0), W, SeaGreen + text);

// Radius arrow on the front wheel face pointing horizontally right (clearly distinct from axle z_B)
triple frontHub = hub + (0, 0, halfW);
triple rDir = unit((0.99, -0.12, 0));
triple rTip = frontHub + wheelR * rDir;
draw(frontHub -- rTip, radiusPen, Arrow3(4.5px));
dot(frontHub, ink + 2.4px);
label("radius", hub + (wheelR + 0.32, 0.08, 0), E, ink + smallText);

// Suspension spring between hub and wheel mount (p_B)
DrawHelix(hub, mount, 0.12, 5, 0.16);
dot(hub, ink + 3.5px);
triple hubLabelPos = hub + (-wheelR - 0.18, 0.24, halfW);
draw((hub + (-0.06, 0.04, 0)) -- (hubLabelPos + (0.04, -0.02, 0)), DimGray + 0.55px);
label("hub", hubLabelPos, W, ink + smallText);

// Axle axis z_B emerging from hub through the front face along +Z
draw(hub -- (frontHub + (0, 0, 1.05)), axlePen, Arrow3(arrowSize));
dot(hub, ink + 3.5px);
label("$\mathbf{z}_B$ (axle)", frontHub + (0, 0, 1.10), SW, RebeccaPurple + smallText);

// Chassis (Body B) sitting above mount
triple chassisH = (1.10, 0.30, 0.62);
triple chassisC = mount + (0, chassisH.y, 0);
DrawBox(chassisC, chassisH, LightSteelBlue);
label("Chassis (Body B)", chassisC + (chassisH.x + 0.36, 0.08, -0.25), E, ink + text);

// Mount point p_B and suspension axis x_B pointing UP into/above the chassis
dot(mount, ink + 4.5px);
dot(mount, White + 2.3px);
triple mountLabelPos = (-chassisH.x - 0.16, mount.y + 0.06, chassisH.z);
draw((mount + (-0.07, 0.0, 0)) -- (mountLabelPos + (0.04, 0, 0)), DimGray + 0.55px);
label("$\mathbf{p}_B$ (mount)", mountLabelPos, W, ink + smallText);

draw((mount + (0, 2 * chassisH.y, 0)) -- (mount + (0, 2 * chassisH.y + 0.68, 0)), suspPen, Arrow3(arrowSize));
draw(mount -- (mount + (0, 2 * chassisH.y, 0)), suspPen + linetype(new real[] {3.5, 2.5}));
label("$\mathbf{x}_B$ (suspension)", mount + (0, 2 * chassisH.y + 0.72, 0), N, blueInk + smallText);
