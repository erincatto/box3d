settings.outformat = "svg";
settings.render = 0;
settings.prc = false;

import three;
import svg_colors;

real px = 0.75bp;

pen ink = Black;
pen blueInk = RoyalBlue;
pen edgePen = ink + 1.0px;
pen boundaryPen = FireBrick + 1.9px;
pen flatPen = SeaGreen + 2.3px;
pen concavePen = blueInk + 2.3px;
pen convexPen = Chocolate + 2.3px;
pen normalPen = blueInk + 1.8px;
pen windingPen = Chocolate + 1.5px;
pen weldCirclePen = Chocolate + 1.25px + linetype(new real[] {4.0, 2.8});
pen weldFill = Bisque + opacity(0.50);
pen text = fontsize(11pt);
pen smallText = fontsize(10pt);
pen titleText = fontsize(11.5pt);

real arrowSize = 6.2px;
// Side-front directional light so the flat, concave, and convex faces read distinctly in 3D
triple lightDirection = unit((2.2, 3.0, 2.6));
real panelUnit = 92px;

pen ShadeTri(triple a, triple b, triple c)
{
  triple n = unit(cross(b - a, c - a));
  real k = 0.70 + 0.30 * max(0.0, dot(n, lightDirection));
  return k * AliceBlue;
}

// 6 vertices of a small 4-triangle mesh:
// Left quad (p0, p1, p4, p3) is flat in y = 0.
// Right quad folds up at p5 (concave seam p1--p4) and down at p2 (convex ridge p1--p5).
triple p0 = (-1.50,  0.00,  1.10);
triple p1 = ( 0.00,  0.00,  1.10);
triple p2 = ( 1.50, -0.62,  1.10);
triple p3 = (-1.50,  0.00, -1.10);
triple p4 = ( 0.00,  0.00, -1.10);
triple p5 = ( 1.50,  0.68, -1.10);

// Four CCW triangles in back-to-front painter's order from camera (2.1, 4.1, 4.3)
triple[][] tris = {
  { p0, p4, p3 }, // T1: back-left (flat)
  { p1, p5, p4 }, // T2: back-right (tilted up toward p5)
  { p0, p1, p4 }, // T0: front-left (flat)
  { p1, p2, p5 }, // T3: front-right (tilted down toward p2)
};

frame[] panels;
string[] titles;

// Panel 1: Input triangles with CCW winding and duplicate vertices to weld
{
  currentprojection = orthographic((2.1, 4.1, 4.3), up = Y);
  triple viewDir = unit(currentprojection.camera - currentprojection.target);
  triple rightDir = unit(cross(currentprojection.up, viewDir));
  triple upDir = cross(viewDir, rightDir);

  picture pic;
  unitsize(pic, panelUnit);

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

  // Pull each triangle slightly toward its centroid to expose duplicate vertices
  real shrink = 0.105;
  triple[][] sep = new triple[tris.length][];
  for (int i = 0; i < tris.length; ++i)
  {
    triple c = (tris[i][0] + tris[i][1] + tris[i][2]) / 3.0;
    triple[] t = {
      (1 - shrink) * tris[i][0] + shrink * c,
      (1 - shrink) * tris[i][1] + shrink * c,
      (1 - shrink) * tris[i][2] + shrink * c,
    };
    sep[i] = t;

    path3 f = t[0] -- t[1] -- t[2] -- cycle;
    draw(pic, surface(f, planar = true), ShadeTri(t[0], t[1], t[2]), nolight);
    draw(pic, f, edgePen);
  }

  // Highlight weld tolerance circle around the 3 duplicate vertices meeting at p1
  triple weldCenter = (sep[2][1] + sep[1][0] + sep[3][0]) / 3.0;
  real weldR = 0.25;
  path3 wCirc = ViewCircle(weldCenter, weldR);
  draw(pic, surface(wCirc, planar = true), weldFill, nolight);
  draw(pic, wCirc, weldCirclePen);

  // Draw all duplicate vertices consistently as hollow dots
  for (int i = 0; i < sep.length; ++i)
  {
    for (int k = 0; k < 3; ++k)
    {
      dot(pic, sep[i][k], ink + 4.2px);
      dot(pic, sep[i][k], White + 1.8px);
    }
  }

  // Emphasize the 3 vertices inside the weld circle in orange
  triple[] weldVerts = { sep[2][1], sep[1][0], sep[3][0] };
  for (triple wv : weldVerts)
  {
    dot(pic, wv, Chocolate + 4.8px);
    dot(pic, wv, White + 2.0px);
  }

  triple weldLabel = p1 + (-0.06, -0.62, 0.42);
  draw(pic, (weldCenter - 1.02 * weldR * upDir) -- (weldLabel + (0, 0.08, 0)), Chocolate + 0.9px);
  label(pic, "weld", weldLabel, S, Chocolate + smallText);

  // CCW winding convention on front-left triangle T0 (index 2)
  triple v0 = sep[2][0];
  triple v1 = sep[2][1];
  triple v2 = sep[2][2];
  triple c0 = (v0 + v1 + v2) / 3.0;

  // Edge winding arrows: v0 -> v1 -> v2 -> v0
  draw(pic, v0 -- (0.56 * v1 + 0.44 * v0), ink + 1.1px, Arrow3(5.0px));
  draw(pic, v1 -- (0.56 * v2 + 0.44 * v1), ink + 1.1px, Arrow3(5.0px));
  draw(pic, v2 -- (0.56 * v0 + 0.44 * v2), ink + 1.1px, Arrow3(5.0px));

  label(pic, "$v_0$", v0 + (-0.05, 0, 0.05), SW, ink + text);
  label(pic, "$v_1$", v1 + (-0.24, 0, 0.28), S, ink + text);
  label(pic, "$v_2$", v2 + (-0.05, 0, -0.10), N, ink + text);

  // Curved CCW arc inside T0
  path3 ccwArc;
  int arcN = 32;
  real arcR = 0.27;
  for (int i = 0; i <= arcN; ++i)
  {
    real a = (35 - 280 * i / arcN) * pi / 180;
    triple q = c0 + (arcR * cos(a), 0.01, arcR * sin(a));
    ccwArc = (i == 0) ? q : ccwArc -- q;
  }
  draw(pic, ccwArc, windingPen, Arrow3(4.8px));
  label(pic, "CCW", c0 + (-0.33, 0.01, 0.26), W, Chocolate + fontsize(9.5pt));

  // Front-face normal rising from T0
  draw(pic, c0 -- (c0 + (0, 1.05, 0)), normalPen, Arrow3(arrowSize));
  dot(pic, c0, blueInk + 3.0px);
  label(pic, "$\mathbf{n}$", c0 + (0, 1.08, 0), N, blueInk + text);

  panels.push(pic.fit());
  titles.push("CCW winding \& welding");
}

// Panel 2: Welded mesh with identified boundary and internal edges
{
  currentprojection = orthographic((2.1, 4.1, 4.3), up = Y);
  picture pic;
  unitsize(pic, panelUnit);

  // Draw all 4 welded triangles in back-to-front order
  for (int i = 0; i < tris.length; ++i)
  {
    triple[] t = tris[i];
    path3 f = t[0] -- t[1] -- t[2] -- cycle;
    draw(pic, surface(f, planar = true), ShadeTri(t[0], t[1], t[2]), nolight);
  }

  // Outer boundary edges (1 incident triangle)
  path3 boundary = p0 -- p1 -- p2 -- p5 -- p4 -- p3 -- cycle;
  draw(pic, boundary, boundaryPen);

  // Identified shared internal edges (2 incident triangles)
  draw(pic, p0 -- p4, flatPen);
  draw(pic, p1 -- p4, concavePen);
  draw(pic, p1 -- p5, convexPen);

  // Single welded vertices (solid dots)
  triple[] verts = { p0, p1, p2, p3, p4, p5 };
  for (triple v : verts)
    dot(pic, v, ink + 4.5px);

  panels.push(pic.fit());
  titles.push("Welded \& identified edges");
}

// Align both panels on the same 3D world baseline
real minY = min(min(panels[0]).y, min(panels[1]).y);
real gap = 46px;
real x = 0;
for (int i = 0; i < panels.length; ++i)
{
  frame f = panels[i];
  pair lo = min(f);
  pair hi = max(f);
  add(shift(x - lo.x, -minY) * f);
  label(titles[i], (x + 0.5 * (hi.x - lo.x), -14px), S, ink + titleText);
  x += hi.x - lo.x + gap;
}

// Edge classification legend centered under both panels
real totalW = x - gap;
real legY = -48px;
real[] lx = { 0, 104px, 224px, 366px };
string[] ltxt = { "boundary", "flat internal", "concave internal", "convex internal" };
pen[] lpens = { boundaryPen, flatPen, concavePen, convexPen };
real legW = 472px;
real x0 = 0.5 * (totalW - legW);

for (int i = 0; i < ltxt.length; ++i)
{
  real sx = x0 + lx[i];
  draw((sx, legY) -- (sx + 20px, legY), lpens[i]);
  label(ltxt[i], (sx + 25px, legY), E, ink + smallText);
}
