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
pen goodPen = blueInk + 1.5px;
pen goodDashPen = blueInk + 1.2px + linetype(new real[] {4, 2.5});
pen badPen = FireBrick + 1.5px;
pen badDashPen = FireBrick + 1.1px + linetype(new real[] {4, 2.5});
pen text = fontsize(10pt);
pen titleText = fontsize(10.5pt);

triple lightDirection = unit((1, 4, 2));
real panelSize = 215px;

pen ShadeBlue(triple n, real alpha)
{
  real k = 0.78 + 0.22 * abs(dot(unit(n), lightDirection));
  return k * LightSteelBlue + opacity(alpha);
}

triple FaceNormal(path3 f)
{
  return unit(cross(point(f, 1) - point(f, 0), point(f, 2) - point(f, 0)));
}

frame[] panels;
string[] titles;

// Panel 1: 3D Convex Hull (tapered asymmetric faceted polyhedron)
{
  currentprojection = orthographic((3.2, 2.3, 4.0), up = Y);
  triple viewDir = unit(currentprojection.camera - currentprojection.target);
  picture pic;
  size(pic, panelSize, panelSize);

  // Bottom pentagon (y = -0.65) and rotated, tapered top pentagon (y = +0.65) with slight tilt
  triple[] bot;
  triple[] top;
  real[] rBot = { 0.95, 0.88, 0.92, 0.85, 0.90 };
  real[] rTop = { 0.62, 0.56, 0.68, 0.60, 0.54 };
  real[] yTop = { 0.68, 0.78, 0.62, 0.55, 0.72 };

  for (int i = 0; i < 5; ++i)
  {
    real a = 72 * i + 15;
    bot.push((rBot[i] * Cos(a), -0.65, rBot[i] * Sin(a)));
    real b = 72 * i + 30;
    top.push((rTop[i] * Cos(b), yTop[i], rTop[i] * Sin(b)));
  }

  // Construct outward-oriented faces
  path3[] faces;
  triple[] normals;

  // Bottom face (outward normal -Y)
  path3 fBot = bot[0] -- bot[1] -- bot[2] -- bot[3] -- bot[4] -- cycle;
  faces.push(fBot);
  normals.push(-Y);

  // Top face (split into planar triangles since yTop varies slightly -> genuine convex hull facets)
  triple apex = (0.04, 0.90, 0.02);
  for (int i = 0; i < 5; ++i)
  {
    int j = (i + 1) % 5;
    path3 ft = apex -- top[j] -- top[i] -- cycle;
    triple n = FaceNormal(ft);
    if (dot(n, top[i]) < 0) n = -n;
    faces.push(ft);
    normals.push(n);
  }

  // Side triangles connecting bot and top
  for (int i = 0; i < 5; ++i)
  {
    int j = (i + 1) % 5;
    path3 s1 = bot[i] -- top[i] -- bot[j] -- cycle;
    triple n1 = FaceNormal(s1);
    if (dot(n1, bot[i] + bot[j] + top[i]) < 0) n1 = -n1;
    faces.push(s1);
    normals.push(n1);

    path3 s2 = bot[j] -- top[i] -- top[j] -- cycle;
    triple n2 = FaceNormal(s2);
    if (dot(n2, bot[j] + top[i] + top[j]) < 0) n2 = -n2;
    faces.push(s2);
    normals.push(n2);
  }

  // Draw back faces first
  for (int i = 0; i < faces.length; ++i)
  {
    if (dot(normals[i], viewDir) <= 0)
    {
      draw(pic, surface(faces[i], planar = true), ShadeBlue(normals[i], 0.45), nolight);
      draw(pic, faces[i], hiddenPen);
    }
  }

  // Interior segment staying completely inside the convex hull
  triple p1 = (-0.26, -0.22, 0.18);
  triple p2 = (0.34, 0.26, -0.10);
  draw(pic, p1 -- p2, goodPen);
  dot(pic, p1, blueInk + 3.8px);
  dot(pic, p2, blueInk + 3.8px);

  // Front faces translucent so interior segment is clearly visible inside
  for (int i = 0; i < faces.length; ++i)
  {
    if (dot(normals[i], viewDir) > 0)
    {
      draw(pic, surface(faces[i], planar = true), ShadeBlue(normals[i], 0.48), nolight);
      draw(pic, faces[i], edgePen);
    }
  }

  // Re-draw interior chord subtly over translucent front faces for crisp readability
  draw(pic, p1 -- p2, goodDashPen);
  dot(pic, p1, blueInk + 3.8px);
  dot(pic, p2, blueInk + 3.8px);
  label(pic, "$p_1$", p1, SE, blueInk + text);
  label(pic, "$p_2$", p2, SE, blueInk + text);

  // Mark visible vertices
  triple[] verts = concat(bot, top);
  verts.push(apex);
  for (triple v : verts)
    dot(pic, v, ink + 2.0px);

  panels.push(pic.fit());
  titles.push("Convex hull");
}

// Panel 2: Non-convex 3D L-shaped polyhedron with a chord crossing outside
{
  currentprojection = orthographic((3.2, 2.3, 4.0), up = Y);
  triple viewDir = unit(currentprojection.camera - currentprojection.target);
  picture pic;
  size(pic, panelSize, panelSize);

  // L-shape extruded in Z from -0.5 to +0.5
  real z0 = -0.52;
  real z1 = 0.52;
  pair[] L = {
    (-0.78, -0.68),
    (0.78, -0.68),
    (0.78, -0.10),
    (-0.14, -0.10),
    (-0.14, 0.78),
    (-0.78, 0.78),
  };

  triple P(pair q, real z) { return (q.x, q.y, z); }

  path3 frontL = P(L[0], z1);
  path3 backL = P(L[0], z0);
  for (int i = 1; i < L.length; ++i)
  {
    frontL = frontL -- P(L[i], z1);
    backL = backL -- P(L[i], z0);
  }
  frontL = frontL -- cycle;
  backL = backL -- cycle;

  path3[] faces;
  triple[] normals;

  // Back face
  faces.push(backL);
  normals.push(-Z);

  // Side quads
  for (int i = 0; i < L.length; ++i)
  {
    int j = (i + 1) % L.length;
    pair e = L[j] - L[i];
    // Outward normal for CCW 2D polygon is (e.y, -e.x, 0)
    triple n = unit((e.y, -e.x, 0));
    path3 q = P(L[i], z0) -- P(L[j], z0) -- P(L[j], z1) -- P(L[i], z1) -- cycle;
    faces.push(q);
    normals.push(n);
  }

  // Front face
  faces.push(frontL);
  normals.push(Z);

  // Draw back-facing faces first
  for (int i = 0; i < faces.length; ++i)
  {
    if (dot(normals[i], viewDir) <= 0)
    {
      draw(pic, surface(faces[i], planar = true), ShadeBlue(normals[i], 0.42), nolight);
      draw(pic, faces[i], hiddenPen);
    }
  }

  // Draw the two inner notch faces (indices 3 and 4) before front face
  // Side indices: 0=bottom, 1=right-low, 2=shelf-top (+Y), 3=inner-wall (+X), 4=top (+Y), 5=left (-X)
  for (int idx : new int[] { 2, 3, 1, 4 })
  {
    if (dot(normals[idx + 1], viewDir) > 0)
    {
      draw(pic, surface(faces[idx + 1], planar = true), ShadeBlue(normals[idx + 1], 0.58), nolight);
      draw(pic, faces[idx + 1], edgePen);
    }
  }

  // Front L face
  draw(pic, surface(frontL, planar = true), ShadeBlue(Z, 0.48), nolight);
  draw(pic, frontL, edgePen);

  // Two interior points in the two arms of the L
  triple p1 = (-0.50, 0.46, 0.18);
  triple p2 = (0.48, -0.38, 0.18);

  // Exact crossings with x = -0.14 and y = -0.10
  real t1 = (-0.14 - p1.x) / (p2.x - p1.x);
  real t2 = (-0.10 - p1.y) / (p2.y - p1.y);
  triple c1 = (1 - t1) * p1 + t1 * p2;
  triple c2 = (1 - t2) * p1 + t2 * p2;

  // Inside segments dashed, outside segment bold solid red
  draw(pic, p1 -- c1, badDashPen);
  draw(pic, c2 -- p2, badDashPen);
  draw(pic, c1 -- c2, badPen);

  dot(pic, p1, FireBrick + 3.8px);
  dot(pic, p2, FireBrick + 3.8px);
  dot(pic, c1, ink + 2.6px);
  dot(pic, c2, ink + 2.6px);

  label(pic, "$p_1$", p1, W, FireBrick + text);
  label(pic, "$p_2$", p2, SE, FireBrick + text);
  triple outMid = 0.5 * (c1 + c2);
  triple outLabel = (0.36, 0.24, -0.18);
  draw(pic, outMid -- (outLabel + (-0.04, -0.02, 0)), FireBrick + 0.6px);
  label(pic, "outside", outLabel, E, FireBrick + fontsize(9pt));

  panels.push(pic.fit());
  titles.push("Non-convex");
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
